%% ========================================================================
%  USRP PHY-SKG 系統原型 (Step 1): TDD 雙向通道探測與 RSS 互易性驗證 (v3 根因修復版)
%  ========================================================================
%  v3 解決的核心硬體與軟體 Bug:
%    1. [關鍵硬體機制 - WBX 全雙工強制切往 RX2 Bug]:
%       NI USRP-2920 內部為 WBX 子板，UHD 驅動規定：只要同一台 2920 的 SDRuTransmitter
%       與 SDRuReceiver「同時處於鎖定 (locked) 狀態」，硬體保護機制會無視
%       ReceiveAntennaPort='TX/RX'，強制把接收切到沒接天線的「RX2」埠！
%       這就是為什麼之前 B->A 訊號弱了 30 dB (-50 ~ -69 dBFS) 且一直漏抓 Frame！
%       -> 修正：單天線模式下，切換收發方向前必先 release() 反向物件，讓 2920 進入純半雙工
%          ATR_RX 模式，真正從 TX/RX 天線接收。
%    2. [背景連續發射 transmitRepeat + 預熱 RX 備援]:
%       啟用 MATLAB R2026b 支援的 transmitRepeat() 背景執行緒連續發射，搭配 5 週期長擷取窗，
%       徹底消除單執行緒先 tx() 後 rx() 造成的緩衝區耗盡斷流問題。
%    3. [雙 LTS 非同調配對峰值搜尋 lc_pair]:
%       修正單一 LTS 搜尋在視窗邊界誤判 LTS1/LTS2 導致整包被誤刪的同步 Bug。
%    4. [支援雙 2920 架構切換]:
%       只要修改 cfg.hw_mode = '2920_2920' 即可無縫改用兩台 USRP-2920！
%  ========================================================================

clear; close all; clc;

%% 1. 硬體架構與實驗參數設定
% 硬體組合選擇:
%   '2920_2901' : Alice = USRP-2920 (Ethernet), Bob = USRP-2901 (B210, USB 3.0) [預設]
%   '2920_2920' : Alice = USRP-2920 (Ethernet), Bob = USRP-2920 (Ethernet 另一 IP)
cfg.hw_mode         = '2920_2901';

% 天線接法模式:
%   'single_txrx' : 每台 USRP 只接 1 支天線於「TX/RX」埠 (空間互易性最嚴格，切換時自動 release)
%   'dual_rx2'    : 每台 USRP 在「TX/RX」與「RX2」皆接天線 (或單天線經 Splitter 分接兩埠，免 release 最快)
cfg.antenna_mode    = 'single_txrx';

% 基本通訊與探測參數
cfg.fc              = 925e6;          % 載波頻率 (Hz)
cfg.Fs              = 1e6;            % OFDM 基頻取樣率 (Hz)
cfg.num_probes      = 50;             % TDD 雙向探測回合數
cfg.n_syms          = 20;             % 每個探測 Frame 的 OFDM symbol 數 (2048 點 = 2.05 ms)
cfg.inter_probe_s   = 0.02;           % 每回合額外間隔秒數

% 裝置位址設定
cfg.ip_alice_2920   = '192.168.10.2'; % Alice USRP-2920 IP
cfg.ip_bob_2920     = '192.168.10.3'; % Bob   USRP-2920 IP (僅 hw_mode = '2920_2920' 時使用)
cfg.serial_bob_2901 = '34D9DD1';      % Bob   USRP-2901 預設序號 (hw_mode = '2920_2901' 時使用)

% 固定射頻增益設定 (關閉 AGC；修復 TX/RX 埠切換後，2920 接收強度會回升約 +30 dB，請勿設過高以免飽和)
if strcmp(cfg.hw_mode, '2920_2901')
    cfg.gain_tx_alice = 10;           % USRP-2920 TX Gain (0 ~ 31.5 dB)
    cfg.gain_rx_alice = 15;           % USRP-2920 RX Gain (0 ~ 31.5 dB)
    cfg.gain_tx_bob   = 45;           % USRP-2901 TX Gain (0 ~ 89.75 dB)
    cfg.gain_rx_bob   = 10;           % USRP-2901 RX Gain (0 ~ 76 dB)
else
    % 兩台皆為 USRP-2920，射頻前端完全對稱，可直接設相同增益！
    cfg.gain_tx_alice = 10;           % Alice USRP-2920 TX Gain (dB)
    cfg.gain_rx_alice = 15;           % Alice USRP-2920 RX Gain (dB)
    cfg.gain_tx_bob   = 10;           % Bob   USRP-2920 TX Gain (dB)
    cfg.gain_rx_bob   = 15;           % Bob   USRP-2920 RX Gain (dB)
end

cfg.save_mat_file   = 'reciprocity_data.mat';

%% 2. 建立 OFDM 探測系統參數與初始化雙 USRP 物件
sys   = skg_system(cfg.Fs, cfg.n_syms);
nodes = skg_init_radios(cfg, sys);

% 註冊 Ctrl+C 安全釋放機制，確保中斷時自動停止背景發射並 release 所有硬體控制權
cleanup_guard = onCleanup(@() skg_release_radios(nodes));

fprintf('\n====================================================================\n');
fprintf('  USRP PHY-SKG TDD 互易性驗證系統 (v3)\n');
fprintf('  Alice : %s (TX Gain = %d dB, RX Gain = %d dB)\n', ...
    nodes.alice_desc, cfg.gain_tx_alice, cfg.gain_rx_alice);
fprintf('  Bob   : %s (TX Gain = %d dB, RX Gain = %d dB)\n', ...
    nodes.bob_desc, cfg.gain_tx_bob, cfg.gain_rx_bob);
fprintf('  天線  : %s\n', cfg.antenna_mode);
fprintf('  [操作提醒] 按下 Enter 後，請持續在兩支天線中間「來回揮動手掌/課本」\n');
fprintf('             或「緩慢移動天線」，製造通道衰落以觀察雙向 RSS 同步起伏！\n');
fprintf('====================================================================\n');
input('確認天線接妥後，請按 Enter 開始 TDD 雙向通道探測 ... ', 's');

%% 3. 預先配置紀錄陣列與雙子圖即時監控視窗
N_P = cfg.num_probes;
rss_td_alice  = nan(N_P, 1);   % Alice 估測之時域去直流淨 RSS (dBFS) [B -> A]
rss_td_bob    = nan(N_P, 1);   % Bob   估測之時域去直流淨 RSS (dBFS) [A -> B]
rss_csi_alice = nan(N_P, 1);   % Alice 估測之 52 子載波平均通道功率 (dB)
rss_csi_bob   = nan(N_P, 1);   % Bob   估測之 52 子載波平均通道功率 (dB)
snr_alice_db  = nan(N_P, 1);   % Alice 接收 SNR (dB)
snr_bob_db    = nan(N_P, 1);   % Bob   接收 SNR (dB)
cfo_alice_hz  = nan(N_P, 1);   % Alice CFO (Hz)
cfo_bob_hz    = nan(N_P, 1);   % Bob   CFO (Hz)
ber_alice     = nan(N_P, 1);   % Alice 4-QAM BER
ber_bob       = nan(N_P, 1);   % Bob   4-QAM BER
turnaround_ms = nan(N_P, 1);   % A->B 與 B->A 實際通道取樣時間差 (ms)
probe_time_s  = nan(N_P, 1);   % 每回合相對時間 (s)
H_alice_hist  = complex(zeros(numel(sys.used_sc), N_P));
H_bob_hist    = complex(zeros(numel(sys.used_sc), N_P));

fig_live = figure('Name', 'Live TDD RSS Reciprocity Monitor', 'Position', [70 80 920 620]);

subplot(2, 1, 1);
h_raw_a = plot(1:N_P, rss_td_alice, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, ...
    'MarkerFaceColor', 'b', 'DisplayName', 'Alice Raw RSS (B \rightarrow A)'); hold on;
h_raw_b = plot(1:N_P, rss_td_bob,   'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, ...
    'MarkerFaceColor', 'r', 'DisplayName', 'Bob Raw RSS (A \rightarrow B)');
grid on; xlim([1 N_P]);
xlabel('Probe Index (TDD Round)');
ylabel('Raw RSS (dBFS)');
title('Live Raw Bidirectional RSS (dBFS)');
legend('Location', 'best');

subplot(2, 1, 2);
h_zm_a = plot(1:N_P, nan(N_P, 1), 'b-o', 'LineWidth', 1.6, 'MarkerSize', 4, ...
    'MarkerFaceColor', 'b', 'DisplayName', 'Alice Zero-Mean Fading (dB)'); hold on;
h_zm_b = plot(1:N_P, nan(N_P, 1), 'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, ...
    'MarkerFaceColor', 'r', 'DisplayName', 'Bob Zero-Mean Fading (dB)');
yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
grid on; xlim([1 N_P]);
xlabel('Probe Index (TDD Round)');
ylabel('Zero-Mean RSS (dB)');
h_zm_title = title('Live Zero-Mean Fading Overlay (Wave hand between antennas!)');
legend('Location', 'best');
drawnow;

%% 4. TDD 雙向輪流收發主迴圈
prev_X_bob   = [];
prev_X_alice = [];
last_pair    = struct();

t_exp_start = tic;
for p = 1:N_P
    bank_idx = mod(p - 1, 2) + 1;
    probe_wf = sys.probe_bank(bank_idx);

    [res_ab, res_ba, dt_ms] = skg_tdd_round(sys, nodes, probe_wf, prev_X_bob, prev_X_alice);

    prev_X_bob   = probe_wf.X_data;
    prev_X_alice = probe_wf.X_data;

    rss_td_bob(p)      = res_ab.rss_td_dbfs;
    rss_td_alice(p)    = res_ba.rss_td_dbfs;
    rss_csi_bob(p)     = res_ab.rss_csi_db;
    rss_csi_alice(p)   = res_ba.rss_csi_db;
    snr_bob_db(p)      = res_ab.snr_db;
    snr_alice_db(p)    = res_ba.snr_db;
    cfo_bob_hz(p)      = res_ab.cfo_hz;
    cfo_alice_hz(p)    = res_ba.cfo_hz;
    ber_bob(p)         = res_ab.ber;
    ber_alice(p)       = res_ba.ber;
    turnaround_ms(p)   = dt_ms;
    probe_time_s(p)    = toc(t_exp_start);
    H_bob_hist(:, p)   = res_ab.H_est(sys.used_sc);
    H_alice_hist(:, p) = res_ba.H_est(sys.used_sc);

    if p == N_P
        last_pair.ab = res_ab;
        last_pair.ba = res_ba;
    end

    clip_warn = '';
    if res_ab.rx_peak > 0.90 || res_ba.rx_peak > 0.90
        clip_warn = sprintf(' [飽和警告: peak=(%.2f, %.2f)，請調降 Gain!]', res_ba.rx_peak, res_ab.rx_peak);
    end

    fprintf(['[Round %02d/%02d] t=%5.2fs | RSS_A=%+6.2f dBFS (SNR=%4.1fdB), ' ...
             'RSS_B=%+6.2f dBFS (SNR=%4.1fdB) | dt=%5.0fms | win=(%d,%d)%s\n'], ...
        p, N_P, probe_time_s(p), rss_td_alice(p), snr_alice_db(p), ...
        rss_td_bob(p), snr_bob_db(p), dt_ms, res_ab.attempts, res_ba.attempts, clip_warn);

    if isvalid(fig_live)
        set(h_raw_a, 'YData', rss_td_alice);
        set(h_raw_b, 'YData', rss_td_bob);

        zm_a_cur = nan(N_P, 1);
        zm_b_cur = nan(N_P, 1);
        zm_a_cur(1:p) = rss_td_alice(1:p) - mean(rss_td_alice(1:p));
        zm_b_cur(1:p) = rss_td_bob(1:p)   - mean(rss_td_bob(1:p));
        set(h_zm_a, 'YData', zm_a_cur);
        set(h_zm_b, 'YData', zm_b_cur);

        if p >= 3 && std(zm_a_cur(1:p)) > 1e-4 && std(zm_b_cur(1:p)) > 1e-4
            C_live = corrcoef(zm_a_cur(1:p), zm_b_cur(1:p));
            set(h_zm_title, 'String', sprintf( ...
                'Live Zero-Mean Fading Overlay (Current Pearson \\rho = %.4f, Dynamic Range = %.1f dB)', ...
                C_live(1, 2), max(zm_a_cur(1:p)) - min(zm_a_cur(1:p))));
        end
        drawnow limitrate;
    end

    if cfg.inter_probe_s > 0 && p < N_P
        pause(cfg.inter_probe_s);
    end
end

%% 5. 通道互易性 (Reciprocity) 統計分析
offset_td_db     = mean(rss_td_alice - rss_td_bob);
rss_td_alice_zm  = rss_td_alice - mean(rss_td_alice);
rss_td_bob_zm    = rss_td_bob   - mean(rss_td_bob);

rss_csi_alice_zm = rss_csi_alice - mean(rss_csi_alice);
rss_csi_bob_zm   = rss_csi_bob   - mean(rss_csi_bob);

if N_P >= 2
    C_td    = corrcoef(rss_td_alice, rss_td_bob);
    rho_td  = C_td(1, 2);
    C_csi   = corrcoef(rss_csi_alice, rss_csi_bob);
    rho_csi = C_csi(1, 2);
else
    rho_td  = NaN;
    rho_csi = NaN;
end

dyn_range_a = max(rss_td_alice) - min(rss_td_alice);
dyn_range_b = max(rss_td_bob)   - min(rss_td_bob);

fprintf('\n==================== 通道互易性 (Reciprocity) 評估摘要 ====================\n');
fprintf('  1. 時域 RSS Pearson 相關係數 (rho_TD)   : %.4f\n', rho_td);
fprintf('  2. 頻域 CSI 功率相關係數     (rho_CSI)  : %.4f\n', rho_csi);
fprintf('  3. 雙向固定硬體增益差 mean(RSS_A-RSS_B) : %+.2f dB\n', offset_td_db);
fprintf('  4. 去均值後雙向殘差標準差 std(A_zm-B_zm): %.2f dB\n', std(rss_td_alice_zm - rss_td_bob_zm));
fprintf('  5. 動態衰落範圍 (Max - Min)             : Alice = %.2f dB | Bob = %.2f dB\n', dyn_range_a, dyn_range_b);
fprintf('  6. 平均 TDD 雙向切換時間差 (Turnaround) : %.1f ms\n', mean(turnaround_ms));
fprintf('  7. 平均 4-QAM 驗證 BER                  : Alice = %.2e | Bob = %.2e\n', mean(ber_alice), mean(ber_bob));
if dyn_range_a < 1.5 && dyn_range_b < 1.5
    fprintf('  [提示] 動態衰落範圍 < 1.5 dB，代表環境幾乎靜止！請於量測期間在天線間揮手遮擋。\n');
end
fprintf('===========================================================================\n');

%% 6. 儲存量測數據
skg_data.cfg           = cfg;
skg_data.probe_time_s  = probe_time_s;
skg_data.turnaround_ms = turnaround_ms;
skg_data.rss_td_alice  = rss_td_alice;
skg_data.rss_td_bob    = rss_td_bob;
skg_data.rss_csi_alice = rss_csi_alice;
skg_data.rss_csi_bob   = rss_csi_bob;
skg_data.snr_alice_db  = snr_alice_db;
skg_data.snr_bob_db    = snr_bob_db;
skg_data.cfo_alice_hz  = cfo_alice_hz;
skg_data.cfo_bob_hz    = cfo_bob_hz;
skg_data.H_alice_hist  = H_alice_hist;
skg_data.H_bob_hist    = H_bob_hist;
skg_data.rho_td        = rho_td;
skg_data.rho_csi       = rho_csi;
save(cfg.save_mat_file, 'skg_data');
fprintf('已將雙向通道量測結果儲存至 %s\n', cfg.save_mat_file);

%% 7. 繪製互易性驗證圖表
figure('Name', 'PHY-SKG Step 1: RSS Reciprocity Sequences', 'Position', [100 60 960 760]);

subplot(3, 1, 1);
plot(1:N_P, rss_td_alice, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
plot(1:N_P, rss_td_bob,   'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
grid on; xlim([1 N_P]);
xlabel('Probe Index');
ylabel('Raw RSS (dBFS)');
title(sprintf('Raw Bidirectional RSS Sequences (Hardware Offset \\Delta\\mu = %+.2f dB)', offset_td_db));
legend(['Alice: ' nodes.alice_desc ' (B \rightarrow A)'], ...
       ['Bob: '   nodes.bob_desc   ' (A \rightarrow B)'], 'Location', 'best');

subplot(3, 1, 2);
plot(probe_time_s, rss_td_alice_zm, 'b-o', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
plot(probe_time_s, rss_td_bob_zm,   'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
grid on; xlim([min(probe_time_s) max(probe_time_s) + eps]);
xlabel('Elapsed Time (s)');
ylabel('Zero-Mean RSS (dB)');
title(sprintf('Zero-Mean Time-Domain RSS Overlay (Pearson \\rho_{TD} = %.4f, Mean Turnaround = %.0f ms)', ...
    rho_td, mean(turnaround_ms)));
legend('Alice (Zero-Mean)', 'Bob (Zero-Mean)', 'Location', 'best');

subplot(3, 1, 3);
plot(1:N_P, rss_csi_alice_zm, 'b-^', 'LineWidth', 1.4, 'MarkerSize', 4); hold on;
plot(1:N_P, rss_csi_bob_zm,   'r--v', 'LineWidth', 1.4, 'MarkerSize', 4);
yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
grid on; xlim([1 N_P]);
xlabel('Probe Index');
ylabel('Zero-Mean |H|_{avg}^2 (dB)');
title(sprintf('OFDM 52-Subcarrier Average Channel Power Overlay (Pearson \\rho_{CSI} = %.4f)', rho_csi));
legend('Alice Subcarrier Power (Zero-Mean)', 'Bob Subcarrier Power (Zero-Mean)', 'Location', 'best');

figure('Name', 'PHY-SKG Step 1: Correlation & Subcarrier Diagnostics', 'Position', [160 100 1020 430]);

subplot(1, 2, 1);
scatter(rss_td_alice, rss_td_bob, 40, 1:N_P, 'filled'); hold on;
cb = colorbar; cb.Label.String = 'Probe Index';
if N_P >= 2 && std(rss_td_alice) > 1e-6
    p_fit = polyfit(rss_td_alice, rss_td_bob, 1);
    x_fit = linspace(min(rss_td_alice), max(rss_td_alice), 100);
    plot(x_fit, polyval(p_fit, x_fit), 'k--', 'LineWidth', 1.8);
    legend('Probe Samples', sprintf('Linear Fit (slope = %.2f)', p_fit(1)), 'Location', 'best');
else
    legend('Probe Samples', 'Location', 'best');
end
grid on;
xlabel('Alice Estimated RSS (dBFS)');
ylabel('Bob Estimated RSS (dBFS)');
title(sprintf('Alice vs. Bob RSS Scatter (\\rho = %.4f)', rho_td));

subplot(1, 2, 2);
k_axis   = -32:31;
used_msk = fftshift(ismember(1:sys.N_FFT, sys.used_sc));
Ha_shift = fftshift(last_pair.ba.H_est);
Hb_shift = fftshift(last_pair.ab.H_est);
Ha_db_norm = 20*log10(abs(Ha_shift(used_msk)) + 1e-12);
Hb_db_norm = 20*log10(abs(Hb_shift(used_msk)) + 1e-12);
Ha_db_norm = Ha_db_norm - mean(Ha_db_norm);
Hb_db_norm = Hb_db_norm - mean(Hb_db_norm);

plot(k_axis(used_msk), Ha_db_norm, 'b-o', 'LineWidth', 1.4, 'MarkerSize', 3.5); hold on;
plot(k_axis(used_msk), Hb_db_norm, 'r--s', 'LineWidth', 1.4, 'MarkerSize', 3.5);
grid on; xlim([-28 28]);
xlabel('Subcarrier Index k');
ylabel('Normalized |H[k]| (dB)');
title(sprintf('Last Round (#%d) Subcarrier Magnitude Reciprocity', N_P));
legend('Alice |H_{BA}[k]|', 'Bob |H_{AB}[k]|', 'Location', 'best');

clear cleanup_guard;


%% ========================================================================
%  Local Functions: OFDM 系統定義、USRP TDD 控制與訊號處理
%  ========================================================================

function sys = skg_system(FS_OFDM, N_SYMS)
sys.Fs          = FS_OFDM;
sys.N_FFT       = 64;
sys.N_CP        = 16;
sys.N_SYM_LEN   = sys.N_FFT + sys.N_CP;           % 80
sys.N_SYMS      = N_SYMS;
sys.pilot_sc    = [8, 22, 44, 58];
sys.used_sc     = [2:27, 39:64];
sys.data_sc     = setdiff(sys.used_sc, sys.pilot_sc);
sys.num_data_sc = numel(sys.data_sc);             % 48
sys.power_scale = sqrt(52/64);

% STS (288 點)
S = sqrt(13/6) * [0,0,1+1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,0, ...
    0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0].';
sts_f = zeros(64, 1); sts_f(2:27) = S(28:53); sts_f(39:64) = S(1:26);
sts_t = ifft(sts_f) * sqrt(64) * sys.power_scale;
sys.sts_time = [sts_t(33:64); repmat(sts_t, 4, 1)];

% LTS (160 點)
L = [1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,0, ...
    1,-1,-1,1,1,-1,1,-1,1,-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,1,-1,1,1,1,1].';
lts_f = zeros(64, 1); lts_f(2:27) = L(28:53); lts_f(39:64) = L(1:26);
lts_t = ifft(lts_f) * sqrt(64) * sys.power_scale;
sys.lts_f        = lts_f;
sys.lts_t_single = lts_t;
sys.lts_time     = [lts_t(33:64); lts_t; lts_t];

sys.preamble_len = numel(sys.sts_time) + numel(sys.lts_time);     % 448 點
sys.frame_len    = sys.preamble_len + sys.N_SYMS * sys.N_SYM_LEN; % 2048 點
sys.pad_len      = 1000;                                          % 前後各補 1000 個 0 (共 2000 點靜音保護區)
sys.tx_cycle_len = 2 * sys.pad_len + sys.frame_len;               % 4048 點 (4.048 ms)

% 擷取視窗涵蓋「扣掉暫態後整整 5 個週期」(保證內含 4 個完整 Frame，絕不因邊界切割漏抓！)
scale = max(1, round(FS_OFDM / 1e6));
sys.RX_SKIP         = 2500 * scale;                               % 避開 ~1.8 ms 硬體啟動暫態
sys.rx_length       = sys.RX_SKIP + 5 * sys.tx_cycle_len;         % 22,740 點 (22.74 ms)
sys.N_RX_WARM_READS = 2;                                          % 每次啟動接收先丟棄 2 個視窗讓硬體完全穩定
sys.repeat_cycles   = 10 * scale;                                 % transmitRepeat 波形長度 = 40,480 點
sys.fallback_reps   = 18 * scale;                                 % 備援模式單次 = 72,864 點 (連推 3 次 = 218.6 ms)
sys.fallback_k_push = 3;
sys.max_attempts    = 10;
sys.max_round_retries = 6;

% 預先產生奇偶交替的兩組 4-QAM 探測波形，以同一常數正規化確保發射功率嚴格相等
[w1, b1, X1] = skg_gen_qpsk_frame(sys, 101);
[w2, b2, X2] = skg_gen_qpsk_frame(sys, 202);
common_peak  = max(max(abs(w1)), max(abs(w2)));
tx_scale     = 0.70 / common_peak;

sys.probe_bank(1).tx_wave         = complex(w1 * tx_scale);
sys.probe_bank(1).tx_repeat_wave  = repmat(sys.probe_bank(1).tx_wave, sys.repeat_cycles, 1);
sys.probe_bank(1).tx_fallback_rep = repmat(sys.probe_bank(1).tx_wave, sys.fallback_reps, 1);
sys.probe_bank(1).tx_bits         = b1;
sys.probe_bank(1).X_data          = X1;

sys.probe_bank(2).tx_wave         = complex(w2 * tx_scale);
sys.probe_bank(2).tx_repeat_wave  = repmat(sys.probe_bank(2).tx_wave, sys.repeat_cycles, 1);
sys.probe_bank(2).tx_fallback_rep = repmat(sys.probe_bank(2).tx_wave, sys.fallback_reps, 1);
sys.probe_bank(2).tx_bits         = b2;
sys.probe_bank(2).X_data          = X2;
end


function [tx_wave, tx_bits, X_data] = skg_gen_qpsk_frame(sys, seed)
rng(seed);
M = 4;
k = log2(M);
tx_bits = randi([0 1], sys.num_data_sc * k, sys.N_SYMS);
X_data  = qammod(tx_bits, M, 'InputType', 'bit', 'UnitAveragePower', true);
X = zeros(sys.N_FFT, sys.N_SYMS);
X(sys.data_sc, :)  = X_data;
X(sys.pilot_sc, :) = 1;
x    = ifft(X, sys.N_FFT, 1) * sqrt(sys.N_FFT) * sys.power_scale;
x_cp = [x(end-sys.N_CP+1:end, :); x];
tx_wave = [zeros(sys.pad_len, 1); sys.sts_time; sys.lts_time; x_cp(:); zeros(sys.pad_len, 1)];
end


function nodes = skg_init_radios(cfg, sys)
mcr_2920 = 100e6;
mcr_2901 = 20e6;

fprintf('搜尋 USRP 裝置 (findsdru) ...\n');
r = findsdru();
disp(struct2table(r, 'AsArray', true));

% --- Alice: USRP-2920 ---
nodes.alice_desc = sprintf('USRP-2920 (%s)', cfg.ip_alice_2920);
nodes.alice_tx = comm.SDRuTransmitter( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.ip_alice_2920, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_tx_alice, ...
    'MasterClockRate',     mcr_2920, ...
    'InterpolationFactor', mcr_2920 / cfg.Fs);

nodes.alice_rx = comm.SDRuReceiver( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.ip_alice_2920, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_rx_alice, ...
    'MasterClockRate',     mcr_2920, ...
    'DecimationFactor',    mcr_2920 / cfg.Fs, ...
    'SamplesPerFrame',     sys.rx_length, ...
    'OutputDataType',      'double');

% --- Bob: 依 cfg.hw_mode 建立 USRP-2901 (B210) 或第二台 USRP-2920 ---
if strcmp(cfg.hw_mode, '2920_2901')
    idx_b210 = find(strcmp({r.Platform}, 'B210') & strcmp({r.Status}, 'Success'));
    if ~isempty(idx_b210)
        serial = r(idx_b210(1)).SerialNum;
    else
        serial = cfg.serial_bob_2901;
        chk = findsdru(serial);
        if ~strcmp(chk.Status, 'Success')
            error('找不到 USRP-2901 (SerialNum = %s, Status = %s)，請確認 USB 3.0 連線。', serial, chk.Status);
        end
    end
    nodes.bob_desc = sprintf('USRP-2901 (%s)', serial);

    nodes.bob_tx = comm.SDRuTransmitter( ...
        'Platform',            'B210', ...
        'SerialNum',           serial, ...
        'CenterFrequency',     cfg.fc, ...
        'Gain',                cfg.gain_tx_bob, ...
        'MasterClockRate',     mcr_2901, ...
        'InterpolationFactor', mcr_2901 / cfg.Fs);

    nodes.bob_rx = comm.SDRuReceiver( ...
        'Platform',            'B210', ...
        'SerialNum',           serial, ...
        'CenterFrequency',     cfg.fc, ...
        'Gain',                cfg.gain_rx_bob, ...
        'MasterClockRate',     mcr_2901, ...
        'DecimationFactor',    mcr_2901 / cfg.Fs, ...
        'SamplesPerFrame',     sys.rx_length, ...
        'OutputDataType',      'double');
elseif strcmp(cfg.hw_mode, '2920_2920')
    nodes.bob_desc = sprintf('USRP-2920 (%s)', cfg.ip_bob_2920);

    nodes.bob_tx = comm.SDRuTransmitter( ...
        'Platform',            'N200/N210/USRP2', ...
        'IPAddress',           cfg.ip_bob_2920, ...
        'CenterFrequency',     cfg.fc, ...
        'Gain',                cfg.gain_tx_bob, ...
        'MasterClockRate',     mcr_2920, ...
        'InterpolationFactor', mcr_2920 / cfg.Fs);

    nodes.bob_rx = comm.SDRuReceiver( ...
        'Platform',            'N200/N210/USRP2', ...
        'IPAddress',           cfg.ip_bob_2920, ...
        'CenterFrequency',     cfg.fc, ...
        'Gain',                cfg.gain_rx_bob, ...
        'MasterClockRate',     mcr_2920, ...
        'DecimationFactor',    mcr_2920 / cfg.Fs, ...
        'SamplesPerFrame',     sys.rx_length, ...
        'OutputDataType',      'double');
else
    error('不支援的 cfg.hw_mode = %s (請設為 ''2920_2901'' 或 ''2920_2920'')。', cfg.hw_mode);
end

% 設定天線埠與半雙工 release 策略
% 關鍵：WBX 子板 (USRP-2920) 若 TX 與 RX 同時鎖定會被硬體強制切到 RX2！
%       因此 single_txrx 模式必須 release_on_switch = true，才能真正從 TX/RX 埠收到訊號！
if strcmp(cfg.antenna_mode, 'single_txrx')
    target_rx_port          = 'TX/RX';
    nodes.release_on_switch = true;
else
    target_rx_port          = 'RX2';
    nodes.release_on_switch = false;
end

if isprop(nodes.alice_rx, 'ReceiveAntennaPort') && isprop(nodes.bob_rx, 'ReceiveAntennaPort')
    nodes.alice_rx.ReceiveAntennaPort = target_rx_port;
    nodes.bob_rx.ReceiveAntennaPort   = target_rx_port;
    fprintf('[天線設定] ReceiveAntennaPort = ''%s'' (半雙工切換 release = %d)。\n', ...
        target_rx_port, nodes.release_on_switch);
else
    warning('當前 MATLAB 版本無 ReceiveAntennaPort 屬性，硬體將由 RX2 埠接收，請在 TX/RX 與 RX2 皆接上天線！');
end

% 測試兩台 USRP 是否支援 R2026a+ 的 transmitRepeat 背景連續發射功能
warm_rep = complex(zeros(numel(sys.probe_bank(1).tx_repeat_wave), 1));
nodes.has_tx_repeat_a = skg_probe_tx_repeat(nodes.alice_tx, warm_rep, 'Alice');
nodes.has_tx_repeat_b = skg_probe_tx_repeat(nodes.bob_tx,   warm_rep, 'Bob');

% 確保初始狀態全部釋放乾淨，讓第一回合從純淨半雙工狀態啟動
skg_release_radios(nodes);
end


function supported = skg_probe_tx_repeat(tx_obj, warm_rep, label)
supported = false;
if ismethod(tx_obj, 'transmitRepeat')
    try
        transmitRepeat(tx_obj, warm_rep);
        pause(0.02);
        stopTransmission(tx_obj);
        release(tx_obj);
        supported = true;
        fprintf('[串流模式] %s 支援 transmitRepeat 背景連續發射！\n', label);
    catch ME
        try release(tx_obj); catch; end
        fprintf('[串流模式] %s 不支援 transmitRepeat (%s)，自動使用預熱 RX + 長波段備援模式。\n', ...
            label, ME.message);
    end
else
    fprintf('[串流模式] %s 無 transmitRepeat 方法，使用預熱 RX + 長波段備援模式。\n', label);
end
end


function skg_release_radios(nodes)
tx_fields = {'alice_tx', 'bob_tx'};
for i = 1:numel(tx_fields)
    fn = tx_fields{i};
    if isfield(nodes, fn) && ~isempty(nodes.(fn))
        try stopTransmission(nodes.(fn)); catch; end
        try release(nodes.(fn));          catch; end
    end
end
rx_fields = {'alice_rx', 'bob_rx'};
for i = 1:numel(rx_fields)
    fn = rx_fields{i};
    if isfield(nodes, fn) && ~isempty(nodes.(fn))
        try release(nodes.(fn)); catch; end
    end
end
end


function [res_ab, res_ba, turnaround_ms] = skg_tdd_round(sys, nodes, probe_wf, prev_X_bob, prev_X_alice)
for r_try = 1:sys.max_round_retries
    t_slot_ref = tic;

    % --- 方向 1: Alice TX -> Bob RX ---
    if nodes.release_on_switch
        % 確保 Alice RX 與 Bob TX 完全未鎖定，讓 Bob 進入純 ATR_RX (使用 TX/RX 天線埠)
        try release(nodes.alice_rx); catch; end
        try release(nodes.bob_tx);   catch; end
    end
    [rx_raw_b, fs_b, att_b, t_ab_s] = skg_capture_one_way( ...
        sys, nodes.alice_tx, nodes.bob_rx, nodes.has_tx_repeat_a, ...
        nodes.release_on_switch, probe_wf, t_slot_ref, 'A->B');

    % --- 方向 2: Bob TX -> Alice RX ---
    if nodes.release_on_switch
        % 關鍵：釋放 Alice TX！否則 USRP-2920 (WBX) 會強制把 Alice RX 切去空接的 RX2 埠！
        try release(nodes.alice_tx); catch; end
        try release(nodes.bob_rx);   catch; end
    end
    [rx_raw_a, fs_a, att_a, t_ba_s] = skg_capture_one_way( ...
        sys, nodes.bob_tx, nodes.alice_rx, nodes.has_tx_repeat_b, ...
        nodes.release_on_switch, probe_wf, t_slot_ref, 'B->A');

    if nodes.release_on_switch
        try release(nodes.bob_tx);   catch; end
        try release(nodes.alice_rx); catch; end
    end

    turnaround_ms = (t_ba_s - t_ab_s) * 1e3;

    % --- 擷取完成後統一在 CPU 做基頻處理 ---
    res_ab = skg_process_capture(sys, rx_raw_b, fs_b, probe_wf);
    res_ba = skg_process_capture(sys, rx_raw_a, fs_a, probe_wf);
    res_ab.attempts = att_b;
    res_ba.attempts = att_a;

    stale_b = skg_is_stale(res_ab.Y_final, probe_wf.X_data, prev_X_bob);
    stale_a = skg_is_stale(res_ba.Y_final, probe_wf.X_data, prev_X_alice);

    if ~stale_b && ~stale_a
        return;
    end
end
error('連續 %d 次 TDD 回合偵測到殘留舊 buffer 波形。', sys.max_round_retries);
end


function [rx_raw, fs_idx, win_used, t_cap_s] = skg_capture_one_way( ...
    sys, tx_obj, rx_obj, has_tx_repeat, release_after_tx, probe_wf, t_ref, dir_tag)
% 單向發射與接收擷取：
%   優先使用 transmitRepeat 背景連續發射 (發射絕不斷流，前景從容讀取 RX 直到抓到完整封包)；
%   若硬體不支援 transmitRepeat，則「先鎖定並預熱 RX 串流」再推入 218 ms 長發射波 (與 Lab 5 相同長度)。
last_diag = struct('rx_peak', 0, 'snr_est_db', -Inf, 'max_Mt', 0, 'best_rho', 0, 'best_tail', 0);

if has_tx_repeat
    % === 模式 A: R2026a+ transmitRepeat 背景連續發射 (最穩定、零斷流) ===
    transmitRepeat(tx_obj, probe_wf.tx_repeat_wave);
    try
        % 先讀取並丟棄前 N_RX_WARM_READS 個視窗，避開鎖定串流與 LO/LNA 啟動暫態
        for k = 1:sys.N_RX_WARM_READS
            rx_obj();
        end
        for win_used = 1:sys.max_attempts
            rx_raw  = rx_obj();
            t_cap_s = toc(t_ref);
            [fs_idx, last_diag] = skg_detect(sys, rx_raw);
            if ~isempty(fs_idx)
                stopTransmission(tx_obj);
                if release_after_tx
                    release(tx_obj);
                end
                return;
            end
        end
        stopTransmission(tx_obj);
        if release_after_tx
            release(tx_obj);
        end
    catch ME
        try stopTransmission(tx_obj); catch; end
        try release(tx_obj);          catch; end
        rethrow(ME);
    end
else
    % === 模式 B: 備援模式 (先預熱鎖定 RX 消除啟動延遲，再送 218 ms 連續波段) ===
    tx_rep         = probe_wf.tx_fallback_rep;
    tx_burst_dur_s = (sys.fallback_k_push * numel(tx_rep)) / sys.Fs;

    % 先在發射前鎖定並預熱 RX，避免啟動串流的 ~150 ms 延遲吃掉 TX 發射時間！
    rx_obj();

    for win_used = 1:sys.max_attempts
        t_tx = tic;
        for k = 1:sys.fallback_k_push
            tx_obj(tx_rep);
        end
        for k = 1:sys.N_RX_WARM_READS
            rx_obj();
        end
        rx_raw  = rx_obj();
        t_cap_s = toc(t_ref);
        [fs_idx, last_diag] = skg_detect(sys, rx_raw);

        % 等待本次 TX FIFO 完整排空
        rem_s = tx_burst_dur_s + 0.010 - toc(t_tx);
        if rem_s > 0
            pause(rem_s);
        end

        if ~isempty(fs_idx)
            if release_after_tx
                release(tx_obj);
            end
            return;
        end
    end
end

error(['[%s] 連續 %d 個視窗未抓到有效探測 Frame！\n' ...
       '  診斷資訊: rx_peak=%.4f, 估計SNR=%.1f dB, max(Mt)=%.2f, best_LTS_rho=%.2f, tail_ratio=%.2f\n' ...
       '  請檢查：(1) 天線是否確實接在 TX/RX 埠；(2) Gain 是否過低或過高飽和。'], ...
    dir_tag, sys.max_attempts, last_diag.rx_peak, last_diag.snr_est_db, ...
    last_diag.max_Mt, last_diag.best_rho, last_diag.best_tail);
end


function is_stale = skg_is_stale(Y_final, X_cur, X_prev)
is_stale = false;
if isempty(X_prev)
    return;
end
y        = Y_final(:);
rho_cur  = abs(X_cur(:)'  * y) / (norm(X_cur(:))  * norm(y) + 1e-12);
rho_prev = abs(X_prev(:)' * y) / (norm(X_prev(:)) * norm(y) + 1e-12);
is_stale = (rho_prev > 0.30) && (rho_prev > rho_cur);
end


function [fs_idx, diag] = skg_detect(sys, r_raw)
% 同步偵測 (去直流前處理 + 雙 LTS 非同調配對峰值搜尋 + 診斷資訊回傳)
fs_idx = [];
r_tail = r_raw(sys.RX_SKIP : end);
dc_est = mean(r_tail);
r      = r_raw - dc_est;

blk_pwr     = movmean(abs(r(sys.RX_SKIP : end)).^2, 256);
noise_floor = prctile_no_toolbox(blk_pwr, 10);
sig_peak_bl = prctile_no_toolbox(blk_pwr, 90);

D = 16; Lw = 32;
P  = movsum(r(1:end-D) .* conj(r(1+D:end)), Lw);
R  = movsum(abs(r(1+D:end)).^2, Lw);
Mt = abs(P).^2 ./ (R.^2 + 1e-12);
M_plateau = movmean(Mt, [0 127]);

diag.rx_peak    = max(abs(r_tail));
diag.snr_est_db = 10 * log10(max(sig_peak_bl - noise_floor, 1e-15) / (noise_floor + 1e-15));
diag.max_Mt     = max(M_plateau(sys.RX_SKIP : min(end, numel(r) - sys.frame_len)));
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
    % 只跳過 200 點 (而非 600 點)，絕不誤刪同一個 Frame 後段的候選點！
    cand(cand < c + 200) = [];
end
end


function [fs_idx, rho, tail_ratio] = skg_fine_timing(sys, r, c, noise_floor)
% 以「雙 LTS 間距 64 點非同調配對總和 lc_pair」精確定位 LTS1，徹底消除視窗邊界誤判 LTS1/LTS2 的 Bug！
fs_idx     = [];
rho        = 0;
tail_ratio = 0;

N        = sys.N_FFT;
sr_start = max(1, c - 32);
sr_end   = min(c + 540, numel(r) - N);
sr       = sr_start : sr_end;
if numel(sr) <= N
    return;
end

lc = zeros(numel(sr), 1);
for ii = 1:numel(sr)
    lc(ii) = abs(r(sr(ii) + (0:N-1))' * sys.lts_t_single);
end

% 同時對齊 LTS1 (位置 m) 與 LTS2 (位置 m+64)，不受 CFO 影響且具有唯一主峰！
lc_pair = lc(1 : end - N) + lc(1 + N : end);
[~, p]  = max(lc_pair);

l1 = sr(p) - 2;                      % 往前退 2 點使 FFT 視窗落在 CP 安全區內
fs = l1 - 32 - numel(sys.sts_time);

if fs < (sys.RX_SKIP - 250) || fs + sys.frame_len - 1 > numel(r)
    return;
end

% 把關 1: 雙 LTS 相關度 (去局部直流)
a   = r(l1 + (0:N-1));     a = a - mean(a);
b   = r(l1 + N + (0:N-1)); b = b - mean(b);
rho = abs(a' * b) / (norm(a) * norm(b) + 1e-12);

% 把關 2: 52 個子載波頻譜分佈檢查
Y      = abs(fft(a, N)).^2;
spread = max(Y(sys.used_sc)) / (mean(Y(sys.used_sc)) + 1e-12);

% 把關 3: 封包頭尾能量一致性檢查 (剔除半截封包)
rf         = r(fs : fs + sys.frame_len - 1);
p_pre      = mean(abs(rf(1 : sys.preamble_len)).^2);
p_tail     = mean(abs(rf(end - 5*sys.N_SYM_LEN + 1 : end)).^2);
tail_ratio = p_tail / (p_pre + 1e-12);

if (rho > 0.70) && (spread < 18) && (p_pre > 3.5 * noise_floor) && ...
   (tail_ratio > 0.30) && (tail_ratio < 3.0)
    fs_idx = fs;
end
end


function res = skg_process_capture(sys, rx_raw, fs_idx, probe_wf)
dc_est  = mean(rx_raw(sys.RX_SKIP : end));
r_clean = rx_raw - dc_est;

blk_pwr = movmean(abs(r_clean(sys.RX_SKIP : end)).^2, 256);
p_noise = prctile_no_toolbox(blk_pwr, 10);

rf              = r_clean(fs_idx : fs_idx + sys.frame_len - 1);
rf_nodc         = rf - mean(rf);
res.frame_start = fs_idx;
res.frame_end   = fs_idx + sys.frame_len - 1;
res.rx_peak     = max(abs(rf));

p_total          = mean(abs(rf_nodc).^2);
p_sig            = max(p_total - p_noise, 0.05 * p_total);
res.rss_raw_dbfs = 10 * log10(p_total + 1e-12);
res.rss_td_dbfs  = 10 * log10(p_sig + 1e-12);
res.snr_db       = 10 * log10(p_sig / (p_noise + 1e-12));

N    = sys.N_FFT;
Ncp  = sys.N_CP;
ps   = sys.power_scale;
Ns   = sys.N_SYMS;
used = sys.used_sc;
n    = (0:numel(rf_nodc)-1).';
l1i  = numel(sys.sts_time) + 32 + (1:N);
l2i  = l1i + N;

s1  = rf_nodc(97:240);
s2  = rf_nodc(97+16 : 240+16);
w_c = angle(s1' * s2) / 16;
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

ph = angle(mean(Y_eq(sys.pilot_sc, :), 1));
Y_p = Y_eq .* exp(-1j * ph);
res.Y_final  = Y_p(sys.data_sc, :);
res.rx_bits  = qamdemod(res.Y_final, 4, 'OutputType', 'bit', 'UnitAveragePower', true);
[~, res.ber] = biterr(probe_wf.tx_bits(:), res.rx_bits(:));
end


function val = prctile_no_toolbox(x, p)
xs  = sort(x(:));
idx = max(1, min(numel(xs), round((p / 100) * numel(xs))));
val = xs(idx);
end
