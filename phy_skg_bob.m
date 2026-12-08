%% ========================================================================
%  USRP PHY-SKG (Step 1) : 雙電腦 TDD 互易性驗證 —— Bob 端 (TCP Server / 依指令收發)
%  ========================================================================
%  架構:
%    PC-A (phy_skg_alice.m) --Ethernet--> USRP-2920 (192.168.10.2) [Alice]
%    PC-B (本程式)          --Ethernet--> USRP-2920 (192.168.10.2) [Bob]
%    PC-A <====== TCP 控制 / 公開通道 ======> PC-B
%
%  Bob 是被動端，依照 Alice 送來的指令動作:
%    AB_START(p) : 切到 RX、預熱後回 AB_READY，抓到 A->B Frame 後回 AB_DONE(Bob 的 RSS)
%    BA_START(p) : 切到 TX，持續發射 B->A 探測波，直到收到 BA_DONE(Alice 的 RSS)
%    END         : 結束並輸出分析圖
%
%  執行順序: 先在 PC-B 執行本程式 (等待連線)，再於 PC-A 執行 phy_skg_alice.m。
%  Windows 防火牆需允許 MATLAB 接受 TCP 連入 (第一次執行跳出視窗時按「允許」)。
%  ========================================================================

clear; close all; clc;

%% 1. 參數設定 (標註 [需一致] 的參數必須與 phy_skg_alice.m 相同)
cfg.role            = 'bob';
cfg.tcp_port        = 50000;            % [需一致] TCP 控制埠
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP

cfg.fc              = 925e6;            % [需一致]
cfg.Fs              = 1e6;              % [需一致]
cfg.n_syms          = 20;               % [需一致]
cfg.antenna_mode    = 'dual_rx2';    % [需一致] 'single_txrx' 或 'dual_rx2'

cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

cfg.cap_timeout_s   = 6;                % A->B 擷取最長等待時間
cfg.tx_timeout_s    = 12;               % B->A 發射最長時間 (要大於 Alice 的 cap_timeout_s + 切換時間)
cfg.idle_timeout_s  = 600;              % 閒置多久沒收到指令就結束
cfg.save_mat_file   = 'skg_bob_data.mat';

%% 2. 建立 OFDM 系統與本機 USRP
sys   = skg_system(cfg.Fs, cfg.n_syms);
radio = skg_create_radio(cfg, sys);
guard_radio = onCleanup(@() skg_release_radio(radio));

%% 3. 等待 Alice 連線
server = tcpserver("0.0.0.0", cfg.tcp_port, 'Timeout', 20);
configureTerminator(server, "LF");
fprintf('\nBob 等待 Alice 連線 (TCP port %d) ...\n', cfg.tcp_port);
fprintf('請在 phy_skg_alice.m 把 cfg.bob_pc_ip 設成本機在電腦間網路上的 IP (可用 ipconfig 查詢)。\n');
while ~server.Connected
    pause(0.2);
end
fprintf('Alice 已連線 (%s)。\n', server.ClientAddress);

%% 4. 指令處理主迴圈
L       = [];
hlv     = [];
N_P     = 0;
pending = struct('p', -1, 'msg', []);   % 暫存 Bob 最近一次 A->B 結果，等 BA_DONE 時配對寫入
cfg.num_probes = 0;

while true
    m = skg_recv(server, cfg.idle_timeout_s);
    if isempty(m)
        if ~server.Connected
            warning('Alice 已斷線。');
            break;
        end
        continue;
    end

    switch m.cmd
        case 'HELLO'
            reason = '';
            if abs(m.fc - cfg.fc) > 1,          reason = 'fc 不一致';           end
            if abs(m.Fs - cfg.Fs) > 1,          reason = 'Fs 不一致';           end
            if m.n_syms ~= cfg.n_syms,          reason = 'n_syms 不一致';       end
            if ~strcmp(m.antenna_mode, cfg.antenna_mode), reason = 'antenna_mode 不一致'; end
            skg_send(server, struct('cmd', 'HELLO_ACK', 'ok', isempty(reason), 'reason', reason));
            if ~isempty(reason)
                error('參數與 Alice 不一致：%s', reason);
            end
            N_P = m.num_probes;
            cfg.num_probes = N_P;
            L   = skg_log_init(N_P, numel(sys.used_sc));
            hlv = skg_live_init(N_P, 'Bob');
            fprintf('參數確認完成，共 %d 回合，等待 Alice 開始 ...\n', N_P);

        case 'AB_START'
            % ---------- A->B：Bob 接收 ----------
            p = m.p;
            if radio.release_on_switch
                try release(radio.tx); catch; end
            end
            skg_rx_prepare(sys, radio);
            skg_send(server, struct('cmd', 'AB_READY', 'p', p));

            [ok_ab, res_ab, info] = skg_capture(sys, radio, skg_bank_index('AB', p), cfg.cap_timeout_s);
            if radio.release_on_switch
                release(radio.rx);
            end
            m_ab     = skg_pack(res_ab, ok_ab, sys);
            m_ab.cmd = 'AB_DONE';
            m_ab.p   = p;
            skg_send(server, m_ab);
            if ok_ab
                pending.p   = p;
                pending.msg = m_ab;
            else
                fprintf('  [Round %02d] Bob 未抓到 A->B Frame (%s)\n', p, skg_diag_str(info));
            end

        case 'BA_START'
            % ---------- B->A：Bob 發射，直到 Alice 回 BA_DONE ----------
            p = m.p;
            if radio.release_on_switch
                try release(radio.rx); catch; end
            end
            m_ba = skg_tx_until_msg(radio, server, sys.bank(skg_bank_index('BA', p)).tx_long, cfg.tx_timeout_s);

            if skg_is_msg(m_ba, 'BA_DONE', p) && m_ba.ok && pending.p == p
                L = skg_log_put(L, p, 'bob',   pending.msg);
                L = skg_log_put(L, p, 'alice', m_ba);
                L.dt_ms(p) = m_ba.dt_ms;
                skg_print_round(L, p, N_P);
                skg_live_update(hlv, L, p);
            elseif isempty(m_ba)
                fprintf('  [Round %02d] 發射逾時，沒收到 Alice 的 BA_DONE\n', p);
            elseif skg_is_msg(m_ba, 'END')
                break;
            end

        case 'END'
            fprintf('收到 END，結束量測。\n');
            break;

        otherwise
            fprintf('  忽略未知指令：%s\n', m.cmd);
    end
end

clear server;

%% 5. 分析、畫圖與存檔
if ~isempty(L)
    skg_final_report(L, sys, cfg);
end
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
sys.lts_time     = [lts_t(33:64); lts_t; lts_t];

sys.preamble_len = numel(sys.sts_time) + numel(sys.lts_time);       % 448
sys.frame_len    = sys.preamble_len + sys.N_SYMS * sys.N_SYM_LEN;   % 2048 (N_SYMS = 20)
sys.pad_len      = 1000;
sys.tx_cycle_len = 2 * sys.pad_len + sys.frame_len;                 % 4048

scale = max(1, round(Fs / 1e6));
sys.RX_SKIP         = 2500 * scale;                                 % 避開 RX 啟動暫態
sys.rx_length       = sys.RX_SKIP + 5 * sys.tx_cycle_len;           % 每個擷取視窗至少含 4 個完整 Frame
sys.N_RX_WARM_READS = 2;
sys.tx_long_cycles  = 10 * scale;                                   % 每次 tx() 送出 10 個週期 (~40 ms)

seeds = [101, 202, 303, 404];
waves = cell(1, 4); bits = cell(1, 4); Xs = cell(1, 4);
for b = 1:4
    [waves{b}, bits{b}, Xs{b}] = skg_gen_qpsk_frame(sys, seeds(b));
end
common_peak = max(cellfun(@(w) max(abs(w)), waves));
tx_scale    = 0.70 / common_peak;        % 4 組波形用同一個常數縮放，發射功率完全一致
for b = 1:4
    sys.bank(b).tx_wave = complex(waves{b} * tx_scale);
    sys.bank(b).tx_long = repmat(sys.bank(b).tx_wave, sys.tx_long_cycles, 1);
    sys.bank(b).tx_bits = bits{b};
    sys.bank(b).X_data  = Xs{b};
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
X_data  = qammod(tx_bits, 4, 'InputType', 'bit', 'UnitAveragePower', true);
X = zeros(sys.N_FFT, sys.N_SYMS);
X(sys.data_sc, :)  = X_data;
X(sys.pilot_sc, :) = 1;
x    = ifft(X, sys.N_FFT, 1) * sqrt(sys.N_FFT) * sys.power_scale;
x_cp = [x(end-sys.N_CP+1:end, :); x];
tx_wave = [zeros(sys.pad_len, 1); sys.sts_time; sys.lts_time; x_cp(:); zeros(sys.pad_len, 1)];
end


function radio = skg_create_radio(cfg, sys)
mcr = 100e6;   % USRP-2920 固定 100 MHz master clock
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
    'InterpolationFactor', mcr / cfg.Fs);

radio.rx = comm.SDRuReceiver( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_rx, ...
    'MasterClockRate',     mcr, ...
    'DecimationFactor',    mcr / cfg.Fs, ...
    'SamplesPerFrame',     sys.rx_length, ...
    'OutputDataType',      'double');

% WBX 子板只要 TX 與 RX 同時在運作，接收就會被硬體強制切到 RX2。
% 單天線接 TX/RX 時，收發切換前必須先 release 另一個方向的物件。
if strcmp(cfg.antenna_mode, 'single_txrx')
    rx_port = 'TX/RX';
    radio.release_on_switch = true;
elseif strcmp(cfg.antenna_mode, 'dual_rx2')
    rx_port = 'RX2';
    radio.release_on_switch = false;
else
    error('cfg.antenna_mode 必須是 ''single_txrx'' 或 ''dual_rx2''。');
end
if isprop(radio.rx, 'ReceiveAntennaPort')
    radio.rx.ReceiveAntennaPort = rx_port;
    fprintf('[天線] ReceiveAntennaPort = ''%s''，切換時 release = %d\n', rx_port, radio.release_on_switch);
else
    warning('此 MATLAB 版本沒有 ReceiveAntennaPort，接收固定走 RX2，請在 RX2 接天線。');
end

radio.has_tx_repeat = skg_probe_tx_repeat(radio.tx, complex(zeros(size(sys.bank(1).tx_long))));

% 先讓 RX 跑一次，載入驅動，之後切換會比較快
radio.rx(); radio.rx();
release(radio.rx);
end


function supported = skg_probe_tx_repeat(tx_obj, warm_wave)
supported = false;
if ~ismethod(tx_obj, 'transmitRepeat')
    fprintf('[TX] 沒有 transmitRepeat，改用連續串流 tx() 模式。\n');
    try tx_obj(warm_wave); release(tx_obj); catch; end
    return;
end
try
    transmitRepeat(tx_obj, warm_wave);
    pause(0.05);
    stopTransmission(tx_obj);
    release(tx_obj);
    supported = true;
    fprintf('[TX] 支援 transmitRepeat 背景連續發射。\n');
catch ME
    try release(tx_obj); catch; end
    fprintf('[TX] transmitRepeat 無法使用 (%s)，改用連續串流 tx() 模式。\n', ME.message);
end
end


function skg_release_radio(radio)
try stopTransmission(radio.tx); catch; end
try release(radio.tx);          catch; end
try release(radio.rx);          catch; end
end


function msg = skg_tx_until_msg(radio, conn, wave, timeout_s)
% 持續發射探測波，直到收到對方的控制訊息 (或逾時) 才停止
msg = [];
try
    if radio.has_tx_repeat
        transmitRepeat(radio.tx, wave);
        msg = skg_recv(conn, timeout_s);
        stopTransmission(radio.tx);
    else
        t0 = tic;
        while conn.NumBytesAvailable == 0 && toc(t0) < timeout_s
            radio.tx(wave);            % 每次約 40 ms，tx() 依取樣率阻塞，發射連續不中斷
        end
        msg = skg_recv(conn, 2);
    end
catch ME
    try stopTransmission(radio.tx); catch; end
    try release(radio.tx);          catch; end
    rethrow(ME);
end
if radio.release_on_switch
    release(radio.tx);
end
end


function skg_rx_prepare(sys, radio)
% 啟動 (lock) RX 並丟掉前幾個視窗，讓串流與 LO 穩定 / 清掉舊 buffer
for k = 1:sys.N_RX_WARM_READS
    radio.rx();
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
    rx_raw = radio.rx();
    info.n_win = info.n_win + 1;
    [fs_idx, dg] = skg_detect(sys, rx_raw);
    info.diag = dg;
    if isempty(fs_idx)
        continue;
    end
    r = skg_process_capture(sys, rx_raw, fs_idx, sys.bank(exp_b));

    % 判斷收到的是哪一組探測波 (排除舊 buffer / 自己的發射)
    y   = r.Y_final(:);
    rho = zeros(1, numel(sys.bank));
    for b = 1:numel(sys.bank)
        xb     = sys.bank(b).X_data(:);
        rho(b) = abs(xb' * y) / (norm(xb) * norm(y) + 1e-12);
    end
    [~, b_best] = max(rho);
    if b_best == exp_b && rho(exp_b) > 0.3
        ok  = true;
        res = r;
        res.bank_rho = rho(exp_b);
        return;
    end
    info.wrong_bank = info.wrong_bank + 1;
end
end


function [fs_idx, diag] = skg_detect(sys, r_raw)
% 去直流 -> STS 自相關粗同步 -> LTS 精同步與品質檢查
fs_idx = [];
r_tail = r_raw(sys.RX_SKIP : end);
r      = r_raw - mean(r_tail);

blk_pwr     = movmean(abs(r(sys.RX_SKIP : end)).^2, 256);
noise_floor = prctile_no_toolbox(blk_pwr, 10);
sig_level   = prctile_no_toolbox(blk_pwr, 90);

D = 16; Lw = 32;
P  = movsum(r(1:end-D) .* conj(r(1+D:end)), Lw);
R  = movsum(abs(r(1+D:end)).^2, Lw);
Mt = abs(P).^2 ./ (R.^2 + 1e-12);
M_plateau = movmean(Mt, [0 127]);

diag.rx_peak    = max(abs(r_tail));
diag.snr_est_db = 10 * log10(max(sig_level - noise_floor, 1e-15) / (noise_floor + 1e-15));
diag.max_Mt     = max(M_plateau(sys.RX_SKIP : max(sys.RX_SKIP, numel(r) - sys.frame_len)));
diag.best_rho   = 0;
diag.best_tail  = 0;

cand = find((Mt > 0.45) & (M_plateau > 0.65) & ((R / Lw) > 3.5 * noise_floor));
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
% 用 LTS1 + LTS2 (相距 64 點) 的配對相關找唯一主峰
fs_idx = []; rho = 0; tail_ratio = 0;
N  = sys.N_FFT;
sr = max(1, c - 32) : min(c + 540, numel(r) - N);
if numel(sr) <= N
    return;
end
lc = zeros(numel(sr), 1);
for ii = 1:numel(sr)
    lc(ii) = abs(r(sr(ii) + (0:N-1))' * sys.lts_t_single);
end
lc_pair = lc(1:end-N) + lc(1+N:end);
[~, p]  = max(lc_pair);

l1 = sr(p) - 2;                           % FFT 視窗往 CP 內退 2 點
fs = l1 - 32 - numel(sys.sts_time);
if fs < (sys.RX_SKIP - 250) || fs + sys.frame_len - 1 > numel(r)
    return;
end

a   = r(l1 + (0:N-1));     a = a - mean(a);
b   = r(l1 + N + (0:N-1)); b = b - mean(b);
rho = abs(a' * b) / (norm(a) * norm(b) + 1e-12);

Y      = abs(fft(a, N)).^2;
spread = max(Y(sys.used_sc)) / (mean(Y(sys.used_sc)) + 1e-12);

rf         = r(fs : fs + sys.frame_len - 1);
p_pre      = mean(abs(rf(1:sys.preamble_len)).^2);
p_tail     = mean(abs(rf(end - 5*sys.N_SYM_LEN + 1 : end)).^2);
tail_ratio = p_tail / (p_pre + 1e-12);

if rho > 0.70 && spread < 18 && p_pre > 3.5 * noise_floor && tail_ratio > 0.30 && tail_ratio < 3.0
    fs_idx = fs;
end
end


function res = skg_process_capture(sys, rx_raw, fs_idx, probe)
% RSS / SNR / CFO / 通道估測 / 4-QAM 解調
r_clean = rx_raw - mean(rx_raw(sys.RX_SKIP : end));
blk_pwr = movmean(abs(r_clean(sys.RX_SKIP : end)).^2, 256);
p_noise = prctile_no_toolbox(blk_pwr, 10);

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
res.Y_final  = Y_p(sys.data_sc, :);
rx_bits      = qamdemod(res.Y_final, 4, 'OutputType', 'bit', 'UnitAveragePower', true);
[~, res.ber] = biterr(probe.tx_bits(:), rx_bits(:));
end


function val = prctile_no_toolbox(x, p)
xs  = sort(x(:));
val = xs(max(1, min(numel(xs), round(p / 100 * numel(xs)))));
end


%% ---------------- TCP 訊息 (JSON，一行一則) ----------------
function skg_send(conn, s)
writeline(conn, jsonencode(s));
end


function s = skg_recv(conn, timeout_s)
s  = [];
t0 = tic;
while conn.NumBytesAvailable == 0
    if toc(t0) > timeout_s
        return;
    end
    pause(0.002);
end
line = readline(conn);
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


function m = skg_pack(res, ok, sys)
n_sc = numel(sys.used_sc);
m = struct('ok', logical(ok), 'rss_td', 0, 'rss_csi', 0, 'snr', 0, 'cfo', 0, ...
    'ber', 1, 'peak', 0, 'H_re', zeros(1, n_sc), 'H_im', zeros(1, n_sc));
if ok
    Hu        = res.H_est(sys.used_sc);
    m.rss_td  = res.rss_td_dbfs;
    m.rss_csi = res.rss_csi_db;
    m.snr     = res.snr_db;
    m.cfo     = res.cfo_hz;
    m.ber     = res.ber;
    m.peak    = res.rx_peak;
    m.H_re    = real(Hu(:)).';
    m.H_im    = imag(Hu(:)).';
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


function L = skg_log_put(L, p, who, m)
L.(['rss_td_'  who])(p) = m.rss_td;
L.(['rss_csi_' who])(p) = m.rss_csi;
L.(['snr_'     who])(p) = m.snr;
L.(['cfo_'     who])(p) = m.cfo;
L.(['ber_'     who])(p) = m.ber;
L.(['peak_'    who])(p) = m.peak;
L.(['H_'       who])(:, p) = complex(m.H_re(:), m.H_im(:));
end


function skg_print_round(L, p, N_P)
warn = '';
if L.peak_alice(p) > 0.9 || L.peak_bob(p) > 0.9
    warn = ' [接收接近飽和，請調降增益]';
end
fprintf(['[Round %02d/%02d] RSS_A = %+6.2f dBFS (SNR %4.1f dB) | RSS_B = %+6.2f dBFS (SNR %4.1f dB) ' ...
         '| dt = %5.0f ms | BER (A,B) = (%.3f, %.3f)%s\n'], ...
    p, N_P, L.rss_td_alice(p), L.snr_alice(p), L.rss_td_bob(p), L.snr_bob(p), ...
    L.dt_ms(p), L.ber_alice(p), L.ber_bob(p), warn);
end


function h = skg_live_init(N_P, role)
h.fig = figure('Name', sprintf('[%s] Live TDD RSS Monitor', role), 'Position', [70 80 920 620]);
subplot(2, 1, 1);
h.raw_a = plot(1:N_P, nan(N_P, 1), 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
h.raw_b = plot(1:N_P, nan(N_P, 1), 'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
grid on; xlim([1 N_P]); xlabel('Probe Index'); ylabel('RSS (dBFS)');
title(sprintf('[%s] Raw Bidirectional RSS', role));
legend('Alice RSS (B \rightarrow A)', 'Bob RSS (A \rightarrow B)', 'Location', 'best');
subplot(2, 1, 2);
h.zm_a = plot(1:N_P, nan(N_P, 1), 'b-o',  'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
h.zm_b = plot(1:N_P, nan(N_P, 1), 'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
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
    set(h.ttl, 'String', sprintf('Zero-Mean Fading Overlay (\\rho = %.4f, range = %.1f dB)', ...
        C(1, 2), max(a(ok)) - min(a(ok))));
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

fprintf('\n==================== 通道互易性評估 (%s) ====================\n', cfg.role);
fprintf('  有效回合數                 : %d\n', N_ok);
fprintf('  時域 RSS 相關係數 rho_TD   : %.4f\n', rho_td);
fprintf('  CSI 平均功率相關 rho_CSI   : %.4f\n', rho_csi);
fprintf('  固定偏移 mean(A - B)       : %+.2f dB\n', offset);
fprintf('  去均值殘差 std(zA - zB)    : %.2f dB\n', std(za - zb));
fprintf('  動態範圍 Alice / Bob       : %.2f / %.2f dB\n', max(ra)-min(ra), max(rb)-min(rb));
fprintf('  平均雙向探測間隔 dt        : %.0f ms\n', mean(L.dt_ms(idx)));
fprintf('  平均 BER Alice / Bob       : %.2e / %.2e\n', mean(L.ber_alice(idx)), mean(L.ber_bob(idx)));
if max(ra)-min(ra) < 1.5 && max(rb)-min(rb) < 1.5
    fprintf('  [提示] 動態範圍 < 1.5 dB，通道幾乎沒變化，相關係數沒有參考價值；請在量測時揮手或移動天線。\n');
end
fprintf('==============================================================\n');

skg_data.cfg = cfg; skg_data.log = L; skg_data.rho_td = rho_td; skg_data.rho_csi = rho_csi;
save(cfg.save_mat_file, 'skg_data');
fprintf('已存檔：%s\n', cfg.save_mat_file);

figure('Name', sprintf('[%s] RSS Reciprocity', cfg.role), 'Position', [100 60 960 760]);
subplot(3, 1, 1);
plot(idx, ra, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
plot(idx, rb, 'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
grid on; xlabel('Probe Index'); ylabel('RSS (dBFS)');
title(sprintf('Raw RSS Sequences (offset \\Delta\\mu = %+.2f dB)', offset));
legend('Alice (B \rightarrow A)', 'Bob (A \rightarrow B)', 'Location', 'best');
subplot(3, 1, 2);
plot(idx, za, 'b-o', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
plot(idx, zb, 'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Probe Index'); ylabel('Zero-Mean RSS (dB)');
title(sprintf('Zero-Mean RSS Overlay (\\rho_{TD} = %.4f, mean dt = %.0f ms)', rho_td, mean(L.dt_ms(idx))));
legend('Alice', 'Bob', 'Location', 'best');
subplot(3, 1, 3);
plot(idx, zca, 'b-^', 'LineWidth', 1.4, 'MarkerSize', 4); hold on;
plot(idx, zcb, 'r--v', 'LineWidth', 1.4, 'MarkerSize', 4);
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Probe Index'); ylabel('Zero-Mean |H|^2_{avg} (dB)');
title(sprintf('52-Subcarrier Average Channel Power (\\rho_{CSI} = %.4f)', rho_csi));
legend('Alice', 'Bob', 'Location', 'best');

figure('Name', sprintf('[%s] Correlation & Subcarriers', cfg.role), 'Position', [160 100 1020 430]);
subplot(1, 2, 1);
scatter(ra, rb, 40, idx, 'filled'); hold on;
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
