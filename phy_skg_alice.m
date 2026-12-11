%% ========================================================================
%  USRP PHY-SKG (Step 1) : 雙電腦高速 TDD 互易性驗證 —— Alice 端 (TCP Client / TDD 主控端)
%  ========================================================================
%  架構:
%    PC-A (本程式) --Ethernet--> USRP-2920 (192.168.10.2)      [Alice]
%    PC-B (phy_skg_bob.m) --Ethernet--> USRP-2920 (192.168.10.2) [Bob]
%    PC-A <====== TCP 控制 / 公開通道 (校園網路、Wi-Fi 或另一條網路線) ======> PC-B
%
%  高速切換與取樣率優化重點:
%    1. 基頻取樣率提升至 Fs = 5 MHz (100 MHz / 20，雙半頻濾波器全開，空口訊框僅 0.28 ms)
%    2. TX/RX 物件常駐鎖定 (無 release 重建) + RX BurstMode(1) 單幀即時擷取 (零殘留 buffer)
%       + 分段等速 TX (限制 USRP TX FIFO 緩衝 <= 3~4 ms，讓 WBX 硬體 ATR 毫秒級回切)
%       -> 開跑前自動做雙向 ATR 快切驗證，若硬體/驅動不支援才自動退回並行預熱 release 模式
%    3. 精簡協議 (移除 AB_READY 往返，CSI 向量改為收尾批次同步) + 阻塞式低延遲 TCP 讀取
%    4. 向量化精同步/QPSK 解調 + 節流即時繪圖，大幅提升整體通道探測取樣率 (Hz)
%
%  執行順序: 先在 PC-B 執行 phy_skg_bob.m (等待連線)，再於 PC-A 執行本程式。
%  ========================================================================

% 先釋放前一次可能殘留的 USRP 物件並卸載底層 UHD MEX，避免前次異常中斷造成 TX busy
if exist('guard_radio', 'var'), clear guard_radio; end
if exist('radio', 'var') && isstruct(radio)
    try if isfield(radio, 'tx'), stopTransmission(radio.tx); release(radio.tx); end; catch; end
    try if isfield(radio, 'rx'), release(radio.rx); end; catch; end
end
clear; close all; clc;
clear mex;

%% 1. 參數設定 (標註 [需一致] 的參數必須與 phy_skg_bob.m 相同)
cfg.exp_name        = 'nlos_move_usrp';  % ★ 每次跑前可自訂場景名稱 (會自動加進 .mat 檔名並同步給 Bob)
cfg.save_dir        = 'dataset1000';        % .mat 存檔資料夾 (留空 '' 則存在目前資料夾)

cfg.role            = 'alice';
cfg.bob_pc_ip       = '192.168.0.109';   % ★ 請改成 PC-B 在「電腦間網路」上的 IP (在 PC-B 執行 ipconfig 查詢)
% cfg.bob_pc_ip       = '192.168.50.121';   % ★ 請改成 PC-B 在「電腦間網路」上的 IP (在 PC-B 執行 ipconfig 查詢)

cfg.tcp_port        = 50000;            % [需一致] TCP 控制埠
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP (兩台電腦各自直連，可以都用預設 IP)

cfg.fc              = 925e6;            % [需一致] 載波頻率 (Hz)
cfg.Fs              = 5e6;              % [需一致] 基頻取樣率 (Hz)；建議 5e6 (100M/20) 或 2.5e6 (100M/40)
cfg.n_syms          = 12;               % [需一致] 每個探測 Frame 的 OFDM symbol 數 (12 -> 0.28 ms @ 5 MSps)
cfg.num_probes      = 1000;              % TDD 回合數 (高速模式約 20~60 Hz，200 回合約 3~10 秒)

% 天線模式 [需一致]:
%   'single_txrx' : 只在 TX/RX 埠接 1 支天線 (互易性最嚴格)
%   'dual_rx2'    : TX/RX 與 RX2 都接天線 (必定常駐免 release)
cfg.antenna_mode    = 'single_txrx';

% 切換模式 [需一致]:
%   'no_release' : (推薦) 強制全程常駐不 release，不做開跑前 ATR 測試
%   'auto'       : 優先常駐 TX/RX + Burst RX 走硬體 ATR 快切；開跑前自動驗證，失敗才退回並行 release
%   'release'    : 強制每次切換 release (仍套用並行預熱 + 高取樣率優化)
cfg.switch_mode     = 'no_release';

% 固定增益 (不可用 AGC)。兩台都是 2920，建議兩端設成一樣；若 Fs 升至 5 MHz 後 SNR 偏低可適度調高至 15~20 dB
cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

cfg.cap_timeout_s     = 1.5;            % 高速模式單向擷取逾時 (若退回 release 模式會自動放寬至 >= 6 s)
cfg.msg_timeout_s     = 15;             % 等待對方控制訊息的逾時
cfg.max_round_retries = 5;              % 每回合最多重試次數
cfg.inter_probe_s     = 0;              % 回合間額外間隔 (0 = 最高探測取樣率)
cfg.plot_interval_s   = 0.15;           % 即時圖刷新間隔 (秒)，避免每次 drawnow 拖慢取樣率
cfg.run_timestamp     = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
[cfg.save_mat_file, cfg.exp_name_clean] = skg_make_save_path(cfg.save_dir, cfg.role, cfg.exp_name, cfg.run_timestamp);

%% 2. 建立 OFDM 系統與本機 USRP
sys   = skg_system(cfg.Fs, cfg.n_syms);
radio = skg_create_radio(cfg, sys);
guard_radio = onCleanup(@() skg_release_radio(radio));

%% 3. 連線到 Bob 並交換參數
fprintf('連線至 Bob (%s:%d) ...\n', cfg.bob_pc_ip, cfg.tcp_port);
conn = tcpclient(cfg.bob_pc_ip, cfg.tcp_port, 'ConnectTimeout', 60, 'Timeout', 20);
configureTerminator(conn, "LF");

hello = struct('cmd', 'HELLO', 'fc', cfg.fc, 'Fs', cfg.Fs, 'n_syms', cfg.n_syms, ...
    'num_probes', cfg.num_probes, 'antenna_mode', cfg.antenna_mode, ...
    'switch_mode', cfg.switch_mode, 'can_keep_locked', radio.can_keep_locked, ...
    'exp_name', cfg.exp_name, 'run_timestamp', cfg.run_timestamp);
skg_send(conn, hello);
ack = skg_recv(conn, 30);
if ~skg_is_msg(ack, 'HELLO_ACK')
    error('沒有收到 Bob 的 HELLO_ACK，請確認 phy_skg_bob.m 已先執行。');
end
if ~ack.ok
    error('Bob 拒絕連線：%s', ack.reason);
end
fprintf('已與 Bob 建立連線，參數一致 (Fs = %.2f MSps, frame = %.2f ms)。\n', ...
    cfg.Fs / 1e6, sys.frame_len / cfg.Fs * 1e3);
fprintf('本次存檔路徑：%s\n', cfg.save_mat_file);

% 若任一端無法同時鎖定 TX/RX，兩端同步採用 release 模式
if ~(radio.can_keep_locked && logical(ack.can_keep_locked))
    radio = skg_set_release_mode(radio, true);
end

fprintf('\n====================================================================\n');
fprintf('  [操作提醒] 開始後請在兩支天線之間揮手 / 移動遮蔽物 / 移動天線，\n');
fprintf('             製造通道衰落，觀察雙向 RSS 是否同步起伏。\n');
fprintf('             (高速模式每回合約 15~40 ms，正常揮手即可完整追蹤衰落)\n');
fprintf('====================================================================\n');
input('兩邊都準備好後，請按 Enter 開始 TDD 探測 ... ', 's');

cap_timeout = cfg.cap_timeout_s;
if radio.release_on_switch
    cap_timeout = max(cap_timeout, 6.0);
end
cfg.effective_release_on_switch = radio.release_on_switch;

%% 4. TDD 主迴圈
N_P = cfg.num_probes;
L   = skg_log_init(N_P, numel(sys.used_sc));
hlv = skg_live_init(N_P, 'Alice');
t_exp       = tic;
t_last_plot = tic;

for p = 1:N_P
    done = false;
    for r_try = 1:cfg.max_round_retries
        skg_flush(conn);

        % ---------------- 方向 1: Alice TX -> Bob RX ----------------
        % 不等待 AB_READY：常駐模式 Bob 立即可收；release 模式雙方 TX/RX 並行 setup 省一半時間
        b_ab = skg_bank_index('AB', p);
        skg_send(conn, struct('cmd', 'AB_GO', 'p', p));
        m_ab = skg_tx_until_msg(radio, conn, sys, sys.bank(b_ab).tx_chunk, cap_timeout + 4);
        if ~skg_is_msg(m_ab, 'AB_OK', p) || ~m_ab.ok
            fprintf('  [Round %03d try %d] Bob 未抓到 A->B Frame，重試\n', p, r_try);
            continue;
        end
        t_ab = toc(t_exp);

        % ---------------- 方向 2: Bob TX -> Alice RX ----------------
        % 先送 BA_GO 再做 RX prepare：常駐模式 0 ms；release 模式與 Bob TX setup 並行重疊
        b_ba = skg_bank_index('BA', p);
        skg_send(conn, struct('cmd', 'BA_GO', 'p', p));
        skg_rx_prepare(sys, radio);
        [ok_ba, res_ba, info] = skg_capture(sys, radio, b_ba, cap_timeout);
        t_ba = toc(t_exp);

        m_ba       = skg_pack_scalar(res_ba, ok_ba);
        m_ba.cmd   = 'BA_OK';
        m_ba.p     = p;
        m_ba.dt_ms = (t_ba - t_ab) * 1e3;
        skg_send(conn, m_ba);

        if radio.release_on_switch
            release(radio.rx);
        end

        if ~ok_ba
            fprintf('  [Round %03d try %d] Alice 未抓到 B->A Frame (%s)，重試\n', ...
                p, r_try, skg_diag_str(info));
            continue;
        end

        L = skg_log_put_scalar(L, p, 'bob',   m_ab);
        L = skg_log_put_scalar(L, p, 'alice', m_ba);
        L.H_alice(:, p) = res_ba.H_est(sys.used_sc);
        L.dt_ms(p)      = m_ba.dt_ms;
        L.t_round(p)    = t_ba;
        done = true;
        break;
    end
    if ~done
        skg_send(conn, struct('cmd', 'END'));
        error('Round %d 連續 %d 次失敗，請檢查天線、距離與增益。', p, cfg.max_round_retries);
    end

    skg_print_round(L, p, N_P);
    if p == 1 || p == N_P || toc(t_last_plot) >= cfg.plot_interval_s
        skg_live_update(hlv, L, p);
        t_last_plot = tic;
    end
    if cfg.inter_probe_s > 0
        pause(cfg.inter_probe_s);
    end
end

%% 4.5 批次交換 52-Subcarrier CSI (不佔用 TDD 迴圈時間)
ok_idx = find(~isnan(L.rss_td_alice) & ~isnan(L.rss_td_bob));
if ~isempty(ok_idx)
    Ha_ok = L.H_alice(:, ok_idx);
    skg_send(conn, struct('cmd', 'CSI_SYNC', 'idx', ok_idx(:).', ...
        'H_re', round(real(Ha_ok(:)).', 6), 'H_im', round(imag(Ha_ok(:)).', 6)));
    m_csi = skg_recv(conn, 15);
    if skg_is_msg(m_csi, 'CSI_SYNC_ACK')
        n_sc = numel(sys.used_sc);
        L.H_bob(:, m_csi.idx) = reshape(complex(m_csi.H_re(:), m_csi.H_im(:)), n_sc, numel(m_csi.idx));
    end
end

skg_send(conn, struct('cmd', 'END'));
clear conn;

%% 5. 分析、畫圖與存檔
skg_final_report(L, sys, cfg);
clear guard_radio;


%% ========================================================================
%  Local Functions (Alice 與 Bob 兩份程式完全相同)
%  ========================================================================

function sys = skg_system(Fs, n_syms)
% Wi-Fi 架構 OFDM 探測訊號 + 4 組探測波形
%   bank 1/2 : A->B 方向 (奇偶回合交替)
%   bank 3/4 : B->A 方向 (奇偶回合交替)
% 不同方向/回合用不同 payload，接收端可以用相關性判斷收到的是不是「這回合、這個方向」的封包，
% 自動排除殘留舊 buffer 與自己發射漏進來的訊號。
sys.Fs          = Fs;
sys.N_FFT       = 64;
sys.N_CP        = 16;
sys.N_SYM_LEN   = sys.N_FFT + sys.N_CP;
sys.N_SYMS      = n_syms;
sys.pilot_sc    = [8, 22, 44, 58];
sys.used_sc     = [2:27, 39:64];
sys.data_sc     = setdiff(sys.used_sc, sys.pilot_sc);
sys.num_data_sc = numel(sys.data_sc);
sys.power_scale = sqrt(52/64);

S = sqrt(13/6) * [0,0,1+1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,0, ...
    0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0].';
sts_f = zeros(64, 1); sts_f(2:27) = S(28:53); sts_f(39:64) = S(1:26);
sts_t = ifft(sts_f) * sqrt(64) * sys.power_scale;
sys.sts_time = [sts_t(33:64); repmat(sts_t, 4, 1)];

L = [1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,0, ...
    1,-1,-1,1,1,-1,1,-1,1,-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,1,-1,1,1,1,1].';
lts_f = zeros(64, 1); lts_f(2:27) = L(28:53); lts_f(39:64) = L(1:26);
lts_t = ifft(lts_f) * sqrt(64) * sys.power_scale;
sys.lts_f        = lts_f;
sys.lts_t_single = lts_t;
sys.lts_mf       = flipud(conj(lts_t));                             % 預計算匹配濾波器 (加速精同步)
sys.lts_time     = [lts_t(33:64); lts_t; lts_t];

sys.preamble_len = numel(sys.sts_time) + numel(sys.lts_time);       % 448
sys.frame_len    = sys.preamble_len + sys.N_SYMS * sys.N_SYM_LEN;   % 1408 (N_SYMS = 12)
sys.pad_len      = max(320, ceil(0.22 * sys.frame_len));            % 確保靜默區 >= 30% (10th 分位穩落雜訊區)
sys.tx_cycle_len = 2 * sys.pad_len + sys.frame_len;                 % 2048 (N_SYMS = 12)

% RX 視窗與 TX 分段設計 (針對高速切換最佳化)
sys.RX_SKIP              = 512;                                     % 略過 Burst RX 啟動暫態 (~0.1 ms @ 5 MSps)
sys.rx_length            = sys.RX_SKIP + 3 * sys.tx_cycle_len;      % 6656 samples (~1.33 ms @ 5 MSps)，必含 >=2 個完整 Frame
sys.N_RX_WARM_READS_COLD = max(1, ceil(0.003 * Fs / sys.rx_length));% 僅在 release 冷啟動時丟棄前 ~3 ms

% 每次 tx() 送出 ~2.5 ms 的波形分段，搭配等速節流讓 USRP TX FIFO 最多殘留 ~3~4 ms
sys.tx_chunk_cycles = max(3, round(0.0025 * Fs / sys.tx_cycle_len));
sys.tx_chunk_s      = (sys.tx_chunk_cycles * sys.tx_cycle_len) / Fs;

seeds = [101, 202, 303, 404];
waves = cell(1, 4); bits = cell(1, 4); Xs = cell(1, 4);
for b = 1:4
    [waves{b}, bits{b}, Xs{b}] = skg_gen_qpsk_frame(sys, seeds(b));
end
common_peak = max(cellfun(@(w) max(abs(w)), waves));
tx_scale    = 0.70 / common_peak;        % 4 組波形用同一個常數縮放，發射功率完全一致
for b = 1:4
    sys.bank(b).tx_wave  = complex(waves{b} * tx_scale);
    sys.bank(b).tx_chunk = single(repmat(sys.bank(b).tx_wave, sys.tx_chunk_cycles, 1));
    sys.bank(b).tx_bits  = bits{b};
    sys.bank(b).X_data   = Xs{b};
    sys.bank(b).X_unit   = Xs{b}(:) / (norm(Xs{b}(:)) + 1e-12);     % 預正規化加速 bank 相關比對
end
end


function b = skg_bank_index(dir, p)
b = mod(p - 1, 2) + 1;
if strcmp(dir, 'BA')
    b = b + 2;
end
end


function [tx_wave, tx_bits, X_data] = skg_gen_qpsk_frame(sys, seed)
rng(seed);
tx_bits = randi([0 1], sys.num_data_sc * 2, sys.N_SYMS);
b_re    = tx_bits(1:2:end, :);
b_im    = tx_bits(2:2:end, :);
X_data  = ((2 * b_re - 1) + 1j * (1 - 2 * b_im)) / sqrt(2);         % Gray QPSK (UnitAveragePower = true)
X = zeros(sys.N_FFT, sys.N_SYMS);
X(sys.data_sc, :)  = X_data;
X(sys.pilot_sc, :) = 1;
x    = ifft(X, sys.N_FFT, 1) * sqrt(sys.N_FFT) * sys.power_scale;
x_cp = [x(end-sys.N_CP+1:end, :); x];
tx_wave = [zeros(sys.pad_len, 1); sys.sts_time; sys.lts_time; x_cp(:); zeros(sys.pad_len, 1)];
end


function radio = skg_create_radio(cfg, sys)
mcr = 100e6;   % USRP-2920 固定 100 MHz master clock
decim = mcr / cfg.Fs;
if abs(decim - round(decim)) > 1e-9 || decim < 4 || decim > 512
    error('cfg.Fs = %.3g 無法整除 USRP-2920 100 MHz 時脈 (建議 1e6, 2.5e6, 5e6, 6.25e6)。', cfg.Fs);
end
decim = round(decim);
if mod(decim, 4) ~= 0
    warning('Decimation/Interpolation = %d 不是 4 的倍數，可能產生些微 CIC 滾降；建議改用 Fs = 5e6 或 2.5e6。', decim);
end

fprintf('確認本機 USRP-2920 (%s) ...\n', cfg.usrp_ip);
chk = findsdru(cfg.usrp_ip);
if ~strcmp(chk.Status, 'Success')
    error('找不到 USRP-2920 (%s)，Status = %s。請確認網卡 IP 為 192.168.10.1/24。', ...
        cfg.usrp_ip, chk.Status);
end

radio.tx = comm.SDRuTransmitter( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_tx, ...
    'MasterClockRate',     mcr, ...
    'InterpolationFactor', decim);

% RX 啟用 BurstMode(1)：每次 rx() 抓取即時單幀並自動停止串流，
% 完全避免常駐模式下的舊 UDP buffer 堆積，並讓 WBX ATR 在 TX 結束後立刻切回 TX/RX 接收。
radio.rx = comm.SDRuReceiver( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_rx, ...
    'MasterClockRate',     mcr, ...
    'DecimationFactor',    decim, ...
    'SamplesPerFrame',     sys.rx_length, ...
    'OutputDataType',      'single', ...
    'EnableBurstMode',     true, ...
    'NumFramesInBurst',    1);

if strcmp(cfg.antenna_mode, 'single_txrx')
    rx_port = 'TX/RX';
elseif strcmp(cfg.antenna_mode, 'dual_rx2')
    rx_port = 'RX2';
else
    error('cfg.antenna_mode 必須是 ''single_txrx'' 或 ''dual_rx2''。');
end
if isprop(radio.rx, 'ReceiveAntennaPort')
    radio.rx.ReceiveAntennaPort = rx_port;
    fprintf('[天線] ReceiveAntennaPort = ''%s'' (Fs = %.2f MSps, factor = %d, BurstRX = 1)\n', ...
        rx_port, cfg.Fs / 1e6, decim);
else
    warning('此 MATLAB 版本沒有 ReceiveAntennaPort，接收固定走 RX2，請在 RX2 接天線。');
end

zero_chunk = complex(zeros(size(sys.bank(1).tx_chunk), 'single'));
if strcmp(cfg.switch_mode, 'release')
    radio.can_keep_locked   = false;
    radio.release_on_switch = true;
    try radio.tx(zero_chunk); stopTransmission(radio.tx); release(radio.tx); catch; end
    try radio.rx();           release(radio.rx);                             catch; end
    fprintf('[切換] 使用者指定 release 模式。\n');
else
    locked = false;
    last_err = '';
    for attempt = 1:3
        try
            radio.tx(zero_chunk);
            radio.rx();
            % 空讀 2 幀清空上次殘留的 UDP / USRP buffer
            for k_fl = 1:2
                radio.rx();
            end
            locked = true;
            break;
        catch ME
            last_err = ME.message;
            try stopTransmission(radio.tx); catch; end
            try release(radio.tx);          catch; end
            try release(radio.rx);          catch; end
            if attempt < 3
                fprintf('[切換] 第 %d 次鎖定 TX/RX 失敗 (%s)，等待 1 秒讓 USRP 釋放後重試 ...\n', ...
                    attempt, last_err);
                pause(1.0);
                % 重新建立物件以確保底層串流狀態乾淨
                radio.tx = comm.SDRuTransmitter( ...
                    'Platform',            'N200/N210/USRP2', ...
                    'IPAddress',           cfg.usrp_ip, ...
                    'CenterFrequency',     cfg.fc, ...
                    'Gain',                cfg.gain_tx, ...
                    'MasterClockRate',     mcr, ...
                    'InterpolationFactor', decim);
                radio.rx = comm.SDRuReceiver( ...
                    'Platform',            'N200/N210/USRP2', ...
                    'IPAddress',           cfg.usrp_ip, ...
                    'CenterFrequency',     cfg.fc, ...
                    'Gain',                cfg.gain_rx, ...
                    'MasterClockRate',     mcr, ...
                    'DecimationFactor',    decim, ...
                    'SamplesPerFrame',     sys.rx_length, ...
                    'OutputDataType',      'single', ...
                    'EnableBurstMode',     true, ...
                    'NumFramesInBurst',    1);
                if isprop(radio.rx, 'ReceiveAntennaPort')
                    radio.rx.ReceiveAntennaPort = rx_port;
                end
            end
        end
    end
    if locked
        radio.can_keep_locked   = true;
        radio.release_on_switch = false;
        fprintf('[切換] TX 與 RX 物件常駐鎖定成功 (無需 release，TX 分段 = %.2f ms，RX 視窗 = %.2f ms)。\n', ...
            sys.tx_chunk_s * 1e3, sys.rx_length / sys.Fs * 1e3);
    elseif strcmp(cfg.switch_mode, 'no_release')
        error('連續 3 次常駐鎖定 TX/RX 皆失敗 (%s)。請確認沒有其他 MATLAB/UHD 程式佔用，必要時重插 USRP 電源。', last_err);
    else
        radio.can_keep_locked   = false;
        radio.release_on_switch = true;
        fprintf('[切換] 連續 3 次無法同時鎖定 TX/RX (%s)，自動切換為並行預熱 release 模式。\n', last_err);
    end
end
end


function radio = skg_set_release_mode(radio, use_release)
radio.release_on_switch = logical(use_release);
if use_release
    try stopTransmission(radio.tx); catch; end
    try release(radio.tx);          catch; end
    try release(radio.rx);          catch; end
end
end


function skg_release_radio(radio)
try stopTransmission(radio.tx); catch; end
try release(radio.tx);          catch; end
try release(radio.rx);          catch; end
end


function msg = skg_tx_until_msg(radio, conn, sys, wave, timeout_s)
% 等速分段發射探測波，直到收到對方的控制訊息 (或逾時) 才停止
% 透過節流控制讓 USRP N210 1 MB TX SRAM 內最多僅排隊 ~2 個分段 (~5 ms)，
% 降低 OS 排程抖動造成的 TX Underrun，同時收到 ACK 後幾毫秒內即可排空管線切回接收。
msg      = [];
T_chunk  = sys.tx_chunk_s;
max_lead = 2.0 * T_chunk;
t0       = tic;
try
    radio.tx(wave);                 % 立即送出第 1 段 (若 release 模式會在此完成 setup)
    t_air_start = toc(t0);          % 扣除任何一次性 setup 時間
    sent_dur    = T_chunk;

    while conn.NumBytesAvailable == 0 && toc(t0) < timeout_s
        elapsed = toc(t0) - t_air_start;
        if (sent_dur - elapsed) < max_lead
            radio.tx(wave);
            now_el   = toc(t0) - t_air_start;
            sent_dur = max(sent_dur, now_el) + T_chunk;
        end
    end

    if conn.NumBytesAvailable > 0
        msg = skg_recv(conn, 0.5);
    end

    % 常駐模式下等待極短的剩餘 TX FIFO 排空 (~2~4 ms)，確保空口與 ATR 已完全離開 TX 狀態
    if ~radio.release_on_switch
        drain_end = t_air_start + sent_dur + 0.001;
        while toc(t0) < drain_end
        end
    end
catch ME
    try release(radio.tx); catch; end
    rethrow(ME);
end
if radio.release_on_switch
    release(radio.tx);
end
end


function skg_rx_prepare(sys, radio)
% 常駐 BurstRX 模式無需預熱 (0 ms)；僅在 release 模式冷啟動後丟棄前 ~3 ms 暫態
if radio.release_on_switch
    for k = 1:sys.N_RX_WARM_READS_COLD
        radio.rx();
    end
end
end


function [ok, res, info] = skg_capture(sys, radio, exp_b, timeout_s)
% 連續讀取 RX 視窗，直到抓到「預期 bank」的完整 Frame 或逾時
ok   = false;
res  = struct();
info = struct('n_win', 0, 'diag', struct('rx_peak', 0, 'snr_est_db', -Inf, ...
    'max_Mt', 0, 'best_rho', 0, 'best_tail', 0), 'wrong_bank', 0);
t0 = tic;
while toc(t0) < timeout_s
    rx_raw = double(radio.rx());
    info.n_win = info.n_win + 1;
    [fs_idx, dg, r_clean, p_noise] = skg_detect(sys, rx_raw);
    info.diag = dg;
    if isempty(fs_idx)
        continue;
    end
    r = skg_process_capture(sys, r_clean, p_noise, fs_idx, sys.bank(exp_b));

    % 判斷收到的是哪一組探測波 (排除舊 buffer / 自己的發射)
    y      = r.Y_final(:);
    y_norm = norm(y) + 1e-12;
    rho    = zeros(1, numel(sys.bank));
    for b = 1:numel(sys.bank)
        rho(b) = abs(sys.bank(b).X_unit' * y) / y_norm;
    end
    [~, b_best] = max(rho);
    if b_best == exp_b && rho(exp_b) > 0.35
        ok  = true;
        res = r;
        res.bank_rho = rho(exp_b);
        return;
    end
    info.wrong_bank = info.wrong_bank + 1;
end
end


function [fs_idx, diag, r, noise_floor] = skg_detect(sys, r_raw)
% 去直流 -> STS 自相關粗同步 -> LTS 精同步與品質檢查 (向量化加速版)
fs_idx = [];
r_tail = r_raw(sys.RX_SKIP : end);
r      = r_raw - mean(r_tail);

blk_pwr     = movmean(abs(r(sys.RX_SKIP : end)).^2, 256);
bp_s        = sort(blk_pwr(:));
n_bp        = numel(bp_s);
noise_floor = bp_s(max(1, round(0.10 * n_bp)));
sig_level   = bp_s(min(n_bp, round(0.90 * n_bp)));

i0 = max(1, sys.RX_SKIP - 64);
rs = r(i0 : end);
D = 16; Lw = 32;
P  = movsum(rs(1:end-D) .* conj(rs(1+D:end)), Lw);
R  = movsum(abs(rs(1+D:end)).^2, Lw);
Mt = abs(P).^2 ./ (R.^2 + 1e-12);
M_plateau = movmean(Mt, [0 127]);

off        = i0 - 1;
skip_loc   = sys.RX_SKIP - off;
max_loc    = max(skip_loc, numel(rs) - sys.frame_len);
diag.rx_peak    = max(abs(r_tail));
diag.snr_est_db = 10 * log10(max(sig_level - noise_floor, 1e-15) / (noise_floor + 1e-15));
diag.max_Mt     = max(M_plateau(skip_loc : max_loc));
diag.best_rho   = 0;
diag.best_tail  = 0;

cand = find((Mt > 0.45) & (M_plateau > 0.65) & ((R / Lw) > 3.5 * noise_floor)) + off;
cand(cand < sys.RX_SKIP | cand > numel(r) - sys.frame_len - 100) = [];

while ~isempty(cand)
    c = cand(1);
    [fs_try, rho_c, tail_c] = skg_fine_timing(sys, r, c, noise_floor);
    if rho_c > diag.best_rho
        diag.best_rho  = rho_c;
        diag.best_tail = tail_c;
    end
    if ~isempty(fs_try)
        fs_idx = fs_try;
        return;
    end
    cand(cand < c + 200) = [];
end
end


function [fs_idx, rho, tail_ratio] = skg_fine_timing(sys, r, c, noise_floor)
% 用 LTS1 + LTS2 (相距 64 點) 的向量化配對相關找唯一主峰
fs_idx = []; rho = 0; tail_ratio = 0;
N  = sys.N_FFT;
sr_start = max(1, c - 32);
sr_end   = min(c + 540, numel(r) - N);
if (sr_end - sr_start + 1) <= N
    return;
end
lc      = abs(conv(r(sr_start : sr_end + N - 1), sys.lts_mf, 'valid'));
lc_pair = lc(1:end-N) + lc(1+N:end);
[~, p]  = max(lc_pair);

l1 = (sr_start + p - 1) - 2;              % FFT 視窗往 CP 內退 2 點
fs = l1 - 32 - numel(sys.sts_time);
if fs < sys.RX_SKIP || fs + sys.frame_len - 1 > numel(r)
    return;
end

a   = r(l1 + (0:N-1));     a = a - mean(a);
b   = r(l1 + N + (0:N-1)); b = b - mean(b);
rho = abs(a' * b) / (norm(a) * norm(b) + 1e-12);

Y      = abs(fft(a, N)).^2;
spread = max(Y(sys.used_sc)) / (mean(Y(sys.used_sc)) + 1e-12);

rf         = r(fs : fs + sys.frame_len - 1);
p_pre      = mean(abs(rf(1:sys.preamble_len)).^2);
n_tail     = min(5, sys.N_SYMS) * sys.N_SYM_LEN;
p_tail     = mean(abs(rf(end - n_tail + 1 : end)).^2);
tail_ratio = p_tail / (p_pre + 1e-12);

if rho > 0.70 && spread < 18 && p_pre > 3.5 * noise_floor && tail_ratio > 0.30 && tail_ratio < 3.0
    fs_idx = fs;
end
end


function res = skg_process_capture(sys, r_clean, p_noise, fs_idx, probe)
% RSS / SNR / CFO / 通道估測 / 向量化 Gray QPSK 解調
rf      = r_clean(fs_idx : fs_idx + sys.frame_len - 1);
rf_nodc = rf - mean(rf);
res.frame_start = fs_idx;
res.rx_peak     = max(abs(rf));

p_total         = mean(abs(rf_nodc).^2);
p_sig           = max(p_total - p_noise, 0.05 * p_total);
res.rss_td_dbfs = 10 * log10(p_sig + 1e-12);
res.snr_db      = 10 * log10(p_sig / (p_noise + 1e-12));

N = sys.N_FFT; Ncp = sys.N_CP; ps = sys.power_scale; Ns = sys.N_SYMS; used = sys.used_sc;
n   = (0:numel(rf_nodc)-1).';
l1i = numel(sys.sts_time) + 32 + (1:N);
l2i = l1i + N;

w_c = angle(rf_nodc(97:240)' * rf_nodc(113:256)) / 16;
rc  = rf_nodc .* exp(-1j * w_c * n);
w_f = angle(rc(l1i)' * rc(l2i)) / 64;
w   = w_c + w_f;
res.cfo_hz = w / (2*pi) * sys.Fs;
rcorr      = rf_nodc .* exp(-1j * w * n);

Yl = (fft(rcorr(l1i), N) + fft(rcorr(l2i), N)) / 2 / (sqrt(N) * ps);
H  = zeros(N, 1);
H(used) = Yl(used) ./ sys.lts_f(used);
res.H_est      = H;
res.rss_csi_db = 10 * log10(mean(abs(H(used)).^2) + 1e-12);

pay  = reshape(rcorr(sys.preamble_len+1:end), sys.N_SYM_LEN, Ns);
Y    = fft(pay(Ncp+1:end, :), N, 1) / (sqrt(N) * ps);
Y_eq = zeros(N, Ns);
Y_eq(used, :) = Y(used, :) ./ (H(used) + 1e-12);
ph  = angle(mean(Y_eq(sys.pilot_sc, :), 1));
Y_p = Y_eq .* exp(-1j * ph);
res.Y_final = Y_p(sys.data_sc, :);

rx_bits = zeros(size(probe.tx_bits));
rx_bits(1:2:end, :) = double(real(res.Y_final) > 0);
rx_bits(2:2:end, :) = double(imag(res.Y_final) < 0);
res.ber = mean(rx_bits(:) ~= probe.tx_bits(:));
end


%% ---------------- TCP 訊息 (JSON，一行一則，阻塞式低延遲讀取) ----------------
function skg_send(conn, s)
writeline(conn, jsonencode(s));
end


function s = skg_recv(conn, timeout_s)
s = [];
if conn.NumBytesAvailable == 0
    to_val = max(0.05, timeout_s);
    if abs(conn.Timeout - to_val) > 1e-6
        conn.Timeout = to_val;
    end
    ws = warning('off', 'all');
    try
        line = readline(conn);
    catch
        line = "";
    end
    warning(ws);
else
    line = readline(conn);
end
if isempty(line) || strlength(line) == 0
    return;
end
s = jsondecode(char(line));
end


function skg_flush(conn)
while conn.NumBytesAvailable > 0
    readline(conn);
end
end


function tf = skg_is_msg(m, cmd, p)
tf = ~isempty(m) && isstruct(m) && isfield(m, 'cmd') && strcmp(m.cmd, cmd);
if tf && nargin >= 3
    tf = isfield(m, 'p') && m.p == p;
end
end


function m = skg_pack_scalar(res, ok)
m = struct('ok', logical(ok), 'rss_td', 0, 'rss_csi', 0, 'snr', 0, 'cfo', 0, ...
    'ber', 1, 'peak', 0);
if ok
    m.rss_td  = res.rss_td_dbfs;
    m.rss_csi = res.rss_csi_db;
    m.snr     = res.snr_db;
    m.cfo     = res.cfo_hz;
    m.ber     = res.ber;
    m.peak    = res.rx_peak;
end
end


function str = skg_diag_str(info)
d   = info.diag;
str = sprintf('windows=%d, wrong_bank=%d, peak=%.3f, SNR_est=%.1f dB, max_Mt=%.2f, LTS_rho=%.2f', ...
    info.n_win, info.wrong_bank, d.rx_peak, d.snr_est_db, d.max_Mt, d.best_rho);
end


%% ---------------- 紀錄、即時圖、最終報告 ----------------
function L = skg_log_init(N_P, n_sc)
names = {'rss_td', 'rss_csi', 'snr', 'cfo', 'ber', 'peak'};
for i = 1:numel(names)
    L.([names{i} '_alice']) = nan(N_P, 1);
    L.([names{i} '_bob'])   = nan(N_P, 1);
end
L.H_alice = complex(nan(n_sc, N_P));
L.H_bob   = complex(nan(n_sc, N_P));
L.dt_ms   = nan(N_P, 1);
L.t_round = nan(N_P, 1);
end


function L = skg_log_put_scalar(L, p, who, m)
L.(['rss_td_'  who])(p) = m.rss_td;
L.(['rss_csi_' who])(p) = m.rss_csi;
L.(['snr_'     who])(p) = m.snr;
L.(['cfo_'     who])(p) = m.cfo;
L.(['ber_'     who])(p) = m.ber;
L.(['peak_'    who])(p) = m.peak;
end


function skg_print_round(L, p, N_P)
warn = '';
if L.peak_alice(p) > 0.9 || L.peak_bob(p) > 0.9
    warn = ' [接收接近飽和，請調降增益]';
end
fprintf(['[Round %03d/%03d] RSS_A = %+6.2f dBFS (SNR %4.1f dB) | RSS_B = %+6.2f dBFS (SNR %4.1f dB) ' ...
         '| dt = %5.1f ms | BER (A,B) = (%.3f, %.3f)%s\n'], ...
    p, N_P, L.rss_td_alice(p), L.snr_alice(p), L.rss_td_bob(p), L.snr_bob(p), ...
    L.dt_ms(p), L.ber_alice(p), L.ber_bob(p), warn);
end


function h = skg_live_init(N_P, role)
h.fig = figure('Name', sprintf('[%s] Live TDD RSS Monitor', role), 'Position', [70 80 920 620]);
subplot(2, 1, 1);
h.raw_a = plot(1:N_P, nan(N_P, 1), 'b-o', 'LineWidth', 1.4, 'MarkerSize', 3, 'MarkerFaceColor', 'b'); hold on;
h.raw_b = plot(1:N_P, nan(N_P, 1), 'r-s', 'LineWidth', 1.4, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
grid on; xlim([1 N_P]); xlabel('Probe Index'); ylabel('RSS (dBFS)');
title(sprintf('[%s] Raw Bidirectional RSS', role));
legend('Alice RSS (B \rightarrow A)', 'Bob RSS (A \rightarrow B)', 'Location', 'best');
subplot(2, 1, 2);
h.zm_a = plot(1:N_P, nan(N_P, 1), 'b-o',  'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'b'); hold on;
h.zm_b = plot(1:N_P, nan(N_P, 1), 'r--s', 'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlim([1 N_P]); xlabel('Probe Index'); ylabel('Zero-Mean RSS (dB)');
h.ttl = title('Zero-Mean Fading Overlay');
legend('Alice (zero-mean)', 'Bob (zero-mean)', 'Location', 'best');
drawnow;
end


function skg_live_update(h, L, p)
if ~isvalid(h.fig)
    return;
end
set(h.raw_a, 'YData', L.rss_td_alice);
set(h.raw_b, 'YData', L.rss_td_bob);
a = L.rss_td_alice(1:p); b = L.rss_td_bob(1:p);
ok = ~isnan(a) & ~isnan(b);
za = nan(size(L.rss_td_alice)); zb = za;
za(1:p) = a - mean(a(ok)); zb(1:p) = b - mean(b(ok));
set(h.zm_a, 'YData', za);
set(h.zm_b, 'YData', zb);
if nnz(ok) >= 3 && std(a(ok)) > 1e-4 && std(b(ok)) > 1e-4
    C = corrcoef(a(ok), b(ok));
    dt_sub = L.dt_ms(1:p);
    dt_med = median(dt_sub(ok), 'omitnan');
    set(h.ttl, 'String', sprintf('Zero-Mean Fading Overlay (\\rho = %.4f, range = %.1f dB, med dt = %.1f ms)', ...
        C(1, 2), max(a(ok)) - min(a(ok)), dt_med));
end
drawnow limitrate;
end


function skg_final_report(L, sys, cfg)
ok = ~isnan(L.rss_td_alice) & ~isnan(L.rss_td_bob);
idx = find(ok);
N_ok = numel(idx);
if N_ok < 2
    warning('有效回合數不足，無法分析。');
    return;
end
ra = L.rss_td_alice(idx);  rb = L.rss_td_bob(idx);
ca = L.rss_csi_alice(idx); cb = L.rss_csi_bob(idx);
C1 = corrcoef(ra, rb); rho_td  = C1(1, 2);
C2 = corrcoef(ca, cb); rho_csi = C2(1, 2);
za = ra - mean(ra); zb = rb - mean(rb);
zca = ca - mean(ca); zcb = cb - mean(cb);
offset = mean(ra - rb);

t_ok = L.t_round(idx);
probe_rate_hz = NaN;
mean_round_ms = NaN;
if all(~isnan(t_ok)) && (t_ok(end) > t_ok(1))
    mean_round_ms = mean(diff(t_ok)) * 1e3;
    probe_rate_hz = (N_ok - 1) / (t_ok(end) - t_ok(1));
end

fprintf('\n==================== 通道互易性評估 (%s) ====================\n', cfg.role);
fprintf('  有效回合數                 : %d\n', N_ok);
fprintf('  基頻取樣率 Fs              : %.2f MSps (Frame = %.2f ms)\n', cfg.Fs / 1e6, sys.frame_len / cfg.Fs * 1e3);
if isfield(cfg, 'effective_release_on_switch')
    if cfg.effective_release_on_switch
        fprintf('  實際切換模式               : release 模式 (並行預熱)\n');
    else
        fprintf('  實際切換模式               : 常駐零 release (硬體 ATR / BurstRX)\n');
    end
end
fprintf('  時域 RSS 相關係數 rho_TD   : %.4f\n', rho_td);
fprintf('  CSI 平均功率相關 rho_CSI   : %.4f\n', rho_csi);
fprintf('  固定偏移 mean(A - B)       : %+.2f dB\n', offset);
fprintf('  去均值殘差 std(zA - zB)    : %.2f dB\n', std(za - zb));
fprintf('  動態範圍 Alice / Bob       : %.2f / %.2f dB\n', max(ra)-min(ra), max(rb)-min(rb));
if any(~isnan(L.dt_ms(idx)))
    dt_v = L.dt_ms(idx);
    fprintf('  雙向探測間隔 dt (中位/平均): %.1f / %.1f ms (min %.1f, max %.1f ms)\n', ...
        median(dt_v, 'omitnan'), mean(dt_v, 'omitnan'), min(dt_v), max(dt_v));
end
if ~isnan(probe_rate_hz)
    fprintf('  整體通道探測取樣率         : %.2f Hz (平均每回合 %.1f ms)\n', probe_rate_hz, mean_round_ms);
end
fprintf('  平均 BER Alice / Bob       : %.2e / %.2e\n', mean(L.ber_alice(idx)), mean(L.ber_bob(idx)));
if max(ra)-min(ra) < 1.5 && max(rb)-min(rb) < 1.5
    fprintf('  [提示] 動態範圍 < 1.5 dB，通道幾乎沒變化，相關係數沒有參考價值；請在量測時揮手或移動天線。\n');
end
fprintf('==============================================================\n');

skg_data.cfg = cfg; skg_data.log = L; skg_data.rho_td = rho_td; skg_data.rho_csi = rho_csi;
skg_data.probe_rate_hz = probe_rate_hz;
save_parent = fileparts(cfg.save_mat_file);
if ~isempty(save_parent) && ~exist(save_parent, 'dir')
    mkdir(save_parent);
end
save(cfg.save_mat_file, 'skg_data');
fprintf('已存檔：%s\n', cfg.save_mat_file);

figure('Name', sprintf('[%s] RSS Reciprocity', cfg.role), 'Position', [100 60 960 760]);
subplot(3, 1, 1);
plot(idx, ra, 'b-o', 'LineWidth', 1.4, 'MarkerSize', 3, 'MarkerFaceColor', 'b'); hold on;
plot(idx, rb, 'r-s', 'LineWidth', 1.4, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
grid on; xlabel('Probe Index'); ylabel('RSS (dBFS)');
if ~isnan(probe_rate_hz)
    title(sprintf('Raw RSS Sequences (Fs = %.1f MSps, Rate = %.1f Hz, \\Delta\\mu = %+.2f dB)', ...
        cfg.Fs/1e6, probe_rate_hz, offset));
else
    title(sprintf('Raw RSS Sequences (Fs = %.1f MSps, offset \\Delta\\mu = %+.2f dB)', ...
        cfg.Fs/1e6, offset));
end
legend('Alice (B \rightarrow A)', 'Bob (A \rightarrow B)', 'Location', 'best');
subplot(3, 1, 2);
plot(idx, za, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'b'); hold on;
plot(idx, zb, 'r--s', 'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Probe Index'); ylabel('Zero-Mean RSS (dB)');
title(sprintf('Zero-Mean RSS Overlay (\\rho_{TD} = %.4f, med dt = %.1f ms)', ...
    rho_td, median(L.dt_ms(idx), 'omitnan')));
legend('Alice', 'Bob', 'Location', 'best');
subplot(3, 1, 3);
plot(idx, zca, 'b-^', 'LineWidth', 1.3, 'MarkerSize', 3); hold on;
plot(idx, zcb, 'r--v', 'LineWidth', 1.3, 'MarkerSize', 3);
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Probe Index'); ylabel('Zero-Mean |H|^2_{avg} (dB)');
title(sprintf('52-Subcarrier Average Channel Power (\\rho_{CSI} = %.4f)', rho_csi));
legend('Alice', 'Bob', 'Location', 'best');

figure('Name', sprintf('[%s] Correlation & Subcarriers', cfg.role), 'Position', [160 100 1020 430]);
subplot(1, 2, 1);
scatter(ra, rb, 36, idx, 'filled'); hold on;
colorbar;
pf = polyfit(ra, rb, 1);
xf = linspace(min(ra), max(ra), 100);
plot(xf, polyval(pf, xf), 'k--', 'LineWidth', 1.8);
grid on; xlabel('Alice RSS (dBFS)'); ylabel('Bob RSS (dBFS)');
title(sprintf('Alice vs Bob RSS (\\rho = %.4f)', rho_td));
legend('Probes', sprintf('Linear fit (slope %.2f)', pf(1)), 'Location', 'best');

subplot(1, 2, 2);
k = sys.used_sc - 1; k(k >= 32) = k(k >= 32) - 64;
[k_s, ord] = sort(k);
last = idx(end);
Ha = 20*log10(abs(L.H_alice(ord, last)) + 1e-12); Ha = Ha - mean(Ha);
Hb = 20*log10(abs(L.H_bob(ord, last))   + 1e-12); Hb = Hb - mean(Hb);
plot(k_s, Ha, 'b-o', 'LineWidth', 1.4, 'MarkerSize', 3.5); hold on;
plot(k_s, Hb, 'r--s', 'LineWidth', 1.4, 'MarkerSize', 3.5);
grid on; xlim([-28 28]); xlabel('Subcarrier k'); ylabel('Normalized |H[k]| (dB)');
title(sprintf('Round %d Subcarrier Magnitude', last));
legend('Alice |H_{BA}[k]|', 'Bob |H_{AB}[k]|', 'Location', 'best');
end


function [save_path, tag_clean] = skg_make_save_path(save_dir, role, exp_name, ts)
% 依自訂實驗名稱與時間戳記產生不重複的 .mat 存檔路徑
tag_clean = regexprep(strtrim(char(exp_name)), '[^A-Za-z0-9_-]', '_');
tag_clean = regexprep(tag_clean, '_+', '_');
tag_clean = regexprep(tag_clean, '^_|_$', '');
if isempty(tag_clean)
    fname = sprintf('skg_%s_%s.mat', role, ts);
else
    fname = sprintf('skg_%s_%s_%s.mat', role, tag_clean, ts);
end
if ~isempty(strtrim(char(save_dir)))
    save_path = fullfile(strtrim(char(save_dir)), fname);
else
    save_path = fname;
end
end
