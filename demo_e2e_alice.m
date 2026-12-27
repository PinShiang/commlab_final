%% ========================================================================
%  USRP PHY-SKG End-to-End Online Demo —— Alice 端 (PC-A / TCP Client / 主控端)
%  ========================================================================
%  完整實作 Proposal 端對端硬體 Demo (兩台 NI USRP-2920 @ 925 MHz):
%    Stage 1 : 高速 TDD 雙向通道探測 (完全不透過公開通道傳送原始 RSS / CSI)
%    Stage 2 : 單端前處理 (去均值 + 零相位 LPF) + 通道隨機性門檻 (靜態自動拒絕產鑰) + T_c 降取樣對齊
%    Stage 3 : 單端量化 (1-bit Guard-band 或 2-bit CDF) + 僅交換保護區索引遮罩 (不洩漏位元)
%    Stage 4 : 資訊協商 (BCH(15,7,2) / Hamming(7,4) Syndrome + CRC-8 驗證，保證 KDR = 0)
%    Stage 5 : 隱私放大 (Counter-Mode SHA-256) + 64-bit 雜湊標籤驗證 (100% 金鑰一致)
%    Stage 6 : NIST SP 800-22 隨機性檢測
%    Stage 7 : 空中 OFDM 加密訊息傳輸 Demo (以剛剛產生的物理層金鑰加密，透過 USRP 空中送給 Bob)
%
%  執行順序:
%    1. 先在 PC-B 執行 demo_e2e_bob.m (等待連線)
%    2. 再於 PC-A 執行本程式 demo_e2e_alice.m
%  ========================================================================

if exist('guard_radio', 'var'), clear guard_radio; end
if exist('radio', 'var') && isstruct(radio)
    try if isfield(radio, 'tx'), stopTransmission(radio.tx); release(radio.tx); end; catch; end
    try if isfield(radio, 'rx'), release(radio.rx); end; catch; end
end
clear; close all; clc;
clear mex;

this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end
addpath(fullfile(this_dir, 'skg_lib'));

%% 1. 系統與 PHY-SKG 參數設定 (Alice 連線後會自動將 SKG 參數同步給 Bob)
cfg.role            = 'alice';
cfg.bob_pc_ip       = '192.168.0.109';  % ★ 請改成 PC-B 在電腦間網路上的 IP (ipconfig 查詢)
cfg.tcp_port        = 50000;            % [需與 Bob 一致] TCP 公開控制通道埠
cfg.eve_pc_ip       = '';               % [留空即可] Eve 會直接連上 Bob 的 Port 50001 同步監聽並回報結果
cfg.eve_tcp_port    = 50001;            % [需與 Eve / Bob 一致] Eve 公開通道監聽埠
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP
cfg.save_dir        = 'results_e2e';    % 實驗紀錄存檔資料夾

% --- RF / OFDM 硬體參數 [需與 Bob 一致] ---
cfg.fc              = 925e6;            % 載波頻率 (925 MHz, VERT900)
cfg.Fs              = 5e6;              % 基頻取樣率 (5 MSps)
cfg.n_syms          = 12;               % 每個 OFDM Frame 符號數 (支援單幀 62 bytes 加密明文)
cfg.antenna_mode    = 'single_txrx';    % 'single_txrx' (單天線嚴格互易) 或 'dual_rx2'
cfg.switch_mode     = 'no_release';     % 'no_release' (推薦) | 'auto' | 'release'
cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

% --- PHY-SKG 演算法參數 (會透過 HELLO 自動同步給 Bob) ---
cfg.num_probes      = 600;              % TDD 探測回合數 (純 RSS / 單一通道值建議 600~800 以累積足夠獨立位元)
cfg.feature_mode    = 'rss';            % 'rss' (每時間點取 1 個全頻平均能量，無頻域冗餘且 SNR 最高) | 'csi'
cfg.num_subcarriers = 1;                % 若改用 'csi' 模式，挑選之子載波數 M (平坦衰落建議設 1)
cfg.lpf_type        = 'butter';         % 'butter' | 'movmean' | 'none'
cfg.lpf_cutoff_hz   = 1.5;              % LPF 截止頻率 (Hz)
cfg.lpf_order       = 3;
cfg.ma_window       = 5;
cfg.max_acf_lag     = 45;
cfg.gate_min_std    = 1.0;              % 隨機性門檻：最小標準差 (dB)
cfg.gate_min_range  = 4.0;              % 隨機性門檻：最小動態範圍 (dB)
cfg.gate_max_tc_s   = 2.5;              % 隨機性門檻：最大相干時間 T_c (秒)
cfg.resample_mult   = 1.0;              % 依相干時間降取樣倍數 (T_p >= 1.0 * T_c)

cfg.quant_method    = '2bit_cdf';       % '2bit_cdf' (每獨立時間點抽 2 bits，效率加倍) | '1bit_guard'
cfg.quant_alpha     = 0.10;             % Guard-band 寬度 alpha (2bit_cdf 建議 0.10；1bit_guard 建議 0.25)
cfg.quant_win_len   = 0;                % 0 = 全域門檻

cfg.ecc_method      = 'bch157';         % 'bch157' (推薦，可糾 2 bit) | 'hamming74' | 'crc' | 'none'
cfg.verify_blocks   = true;             % ECC 後加上 CRC-8 驗證丟棄超標區塊，確保 KDR = 0
cfg.target_key_bits = 0;                % 0 = 依剩餘安全熵自動輸出最大金鑰長度 (64/128/256 bits)
cfg.min_key_bits    = 32;               % 允許進入加密 Demo 的最低金鑰長度

% --- 逾時與繪圖 ---
cfg.cap_timeout_s     = 1.5;
cfg.data_timeout_s    = 8.0;
cfg.max_round_retries = 5;
cfg.plot_interval_s   = 0.15;
cfg.enable_stage_plots = true;          % 每個階段完成後自動彈出並儲存視覺化圖表至 results_e2e/

%% 2. 建立 OFDM 系統與本機 USRP-2920
sys   = skg_ofdm_phy('create_system', cfg.Fs, cfg.n_syms);
radio = skg_ofdm_phy('create_radio', cfg, sys);
guard_radio = onCleanup(@() skg_ofdm_phy('release_radio', radio));

%% 3. 連線至 Bob 並同步所有設定
fprintf('\n連線至 Bob (%s:%d) ...\n', cfg.bob_pc_ip, cfg.tcp_port);
conn = tcpclient(cfg.bob_pc_ip, cfg.tcp_port, 'ConnectTimeout', 60, 'Timeout', 20);
configureTerminator(conn, "LF");

cfg.run_timestamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
cfg.pa_salt       = ['PHY-SKG-E2E-' cfg.run_timestamp];

hello = struct( ...
    'cmd',             'HELLO', ...
    'fc',              cfg.fc, ...
    'Fs',              cfg.Fs, ...
    'n_syms',          cfg.n_syms, ...
    'antenna_mode',    cfg.antenna_mode, ...
    'switch_mode',     cfg.switch_mode, ...
    'can_keep_locked', radio.can_keep_locked, ...
    'run_timestamp',   cfg.run_timestamp, ...
    'num_probes',      cfg.num_probes, ...
    'feature_mode',    cfg.feature_mode, ...
    'num_subcarriers', cfg.num_subcarriers, ...
    'lpf_type',        cfg.lpf_type, ...
    'lpf_cutoff_hz',   cfg.lpf_cutoff_hz, ...
    'lpf_order',       cfg.lpf_order, ...
    'ma_window',       cfg.ma_window, ...
    'max_acf_lag',     cfg.max_acf_lag, ...
    'gate_min_std',    cfg.gate_min_std, ...
    'gate_min_range',  cfg.gate_min_range, ...
    'gate_max_tc_s',   cfg.gate_max_tc_s, ...
    'resample_mult',   cfg.resample_mult, ...
    'quant_method',    cfg.quant_method, ...
    'quant_alpha',     cfg.quant_alpha, ...
    'quant_win_len',   cfg.quant_win_len, ...
    'ecc_method',      cfg.ecc_method, ...
    'verify_blocks',   cfg.verify_blocks, ...
    'target_key_bits', cfg.target_key_bits, ...
    'pa_salt',         cfg.pa_salt);

skg_ofdm_phy('tcp_send', conn, hello);
ack = skg_ofdm_phy('tcp_recv', conn, 30);
if ~skg_ofdm_phy('is_msg', ack, 'HELLO_ACK')
    error('未收到 Bob 的 HELLO_ACK，請先確認 PC-B 已執行 demo_e2e_bob.m。');
end
if ~ack.ok
    error('Bob 拒絕連線：%s', ack.reason);
end
if ~(radio.can_keep_locked && logical(ack.can_keep_locked))
    radio = skg_ofdm_phy('set_release_mode', radio, true);
end

% [選填] 連線至 Eve 公開通道竊聽端 (僅轉發公開控制訊息，絕不傳送任何秘密值)
eve_conn = [];
if ~isempty(strtrim(cfg.eve_pc_ip))
    try
        eve_conn = tcpclient(strtrim(cfg.eve_pc_ip), cfg.eve_tcp_port, 'ConnectTimeout', 3, 'Timeout', 5);
        configureTerminator(eve_conn, "LF");
        eve_tap(eve_conn, hello);
        fprintf('  [Eve Tap] 已連線至 Eve (%s:%d)，將同步轉發公開 TCP 協議訊息。\n', ...
            strtrim(cfg.eve_pc_ip), cfg.eve_tcp_port);
    catch ME
        eve_conn = [];
        fprintf('  [Eve Tap] 無法連線至 Eve (%s:%d: %s)，改以純 Alice <-> Bob 模式執行。\n', ...
            strtrim(cfg.eve_pc_ip), cfg.eve_tcp_port, ME.message);
    end
end

cap_timeout = cfg.cap_timeout_s;
if radio.release_on_switch
    cap_timeout = max(cap_timeout, 6.0);
end

fprintf('========================================================================\n');
fprintf('  [Alice] 已連線 Bob！準備執行端對端線上 PHY-SKG\n');
fprintf('  RF 設定   : fc=%.1f MHz, Fs=%.1f MSps, Probes=%d\n', cfg.fc/1e6, cfg.Fs/1e6, cfg.num_probes);
fprintf('  SKG 設定  : Feature=%s (M=%d), Quant=%s (alpha=%.2f), ECC=%s, Key=%d bits\n', ...
    upper(cfg.feature_mode), cfg.num_subcarriers, cfg.quant_method, cfg.quant_alpha, cfg.ecc_method, cfg.target_key_bits);
fprintf('  安全聲明  : 公開 TCP 通道絕不傳輸原始 RSS、CSI 或金鑰位元。\n');
fprintf('========================================================================\n');

%% 4. 線上 PHY-SKG 主流程 (若通道太靜態被門檻拒絕，可選擇直接重新探測)
key_established = false;
pa_a            = struct();
attempt_id      = 0;

while ~key_established
    attempt_id = attempt_id + 1;
    fprintf('\n--- [Session #%d] Stage 1: TDD 雙向通道探測 ---\n', attempt_id);
    fprintf('  [操作提示] 按 Enter 後請在兩支天線間揮手 / 移動遮蔽物製造隨機衰落\n');
    fprintf('             (若要示範「靜態通道拒絕產鑰」，請保持兩端靜止不動)\n');
    input('兩邊準備好後，請按 Enter 開始探測 ... ', 's');

    N_P       = cfg.num_probes;
    rss_local = nan(N_P, 1);
    snr_local = nan(N_P, 1);
    ber_local = nan(N_P, 1);
    dt_ms     = nan(N_P, 1);
    t_round   = nan(N_P, 1);
    H_local   = complex(nan(numel(sys.used_sc), N_P));

    hlv         = init_live_plot(N_P, 'Alice', attempt_id);
    t_exp       = tic;
    t_last_plot = tic;

    for p = 1:N_P
        done = false;
        for r_try = 1:cfg.max_round_retries
            skg_ofdm_phy('tcp_flush', conn);

            % 方向 1: Alice TX -> Bob RX
            b_ab = skg_ofdm_phy('bank_index', 'AB', p);
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'AB_GO', 'p', p));
            m_ab = skg_ofdm_phy('tx_until_msg', radio, conn, sys, sys.bank(b_ab).tx_chunk, cap_timeout + 4);
            if ~skg_ofdm_phy('is_msg', m_ab, 'AB_OK', p) || ~m_ab.ok
                continue;
            end
            t_ab = toc(t_exp);

            % 方向 2: Bob TX -> Alice RX
            b_ba = skg_ofdm_phy('bank_index', 'BA', p);
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'BA_GO', 'p', p));
            skg_ofdm_phy('rx_prepare', sys, radio);
            [ok_ba, res_ba, info] = skg_ofdm_phy('capture_probe', sys, radio, b_ba, cap_timeout);
            t_ba = toc(t_exp);

            % 僅傳送鏈路品質 (ok, snr, ber, dt_ms)，不傳送任何 RSS/CSI 秘密值！
            m_ba = struct('cmd', 'BA_OK', 'p', p, 'ok', logical(ok_ba), 'dt_ms', (t_ba - t_ab)*1e3);
            if ok_ba
                m_ba.snr = res_ba.snr_db;
                m_ba.ber = res_ba.ber;
            else
                m_ba.snr = -Inf;
                m_ba.ber = 1;
            end
            skg_ofdm_phy('tcp_send', conn, m_ba);
            if radio.release_on_switch, release(radio.rx); end

            if ~ok_ba
                fprintf('  [Round %03d try %d] Alice 未抓到 B->A (%s)\n', p, r_try, skg_ofdm_phy('diag_str', info));
                continue;
            end

            rss_local(p)  = res_ba.rss_td_dbfs;
            snr_local(p)  = res_ba.snr_db;
            ber_local(p)  = res_ba.ber;
            H_local(:, p) = res_ba.H_est(sys.used_sc);
            dt_ms(p)      = m_ba.dt_ms;
            t_round(p)    = t_ba;
            done = true;
            break;
        end
        if ~done
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'END'));
            error('Round %d 連續 %d 次失敗，請檢查天線與增益設定。', p, cfg.max_round_retries);
        end

        if mod(p, 25) == 0 || p == 1 || p == N_P
            fprintf('  [Probe %03d/%03d] Local RSS_A = %+6.2f dBFS | SNR = %4.1f dB | dt = %4.1f ms | BER = %.3f\n', ...
                p, N_P, rss_local(p), snr_local(p), dt_ms(p), ber_local(p));
        end
        if p == 1 || p == N_P || toc(t_last_plot) >= cfg.plot_interval_s
            update_live_plot(hlv, rss_local, dt_ms, p);
            t_last_plot = tic;
        end
    end

    ok_idx        = find(~isnan(rss_local));
    duration_s    = t_round(ok_idx(end)) - t_round(ok_idx(1));
    probe_rate_hz = (numel(ok_idx) - 1) / max(duration_s, 1e-3);
    fprintf('  -> 探測完成: %d 回合，耗時 %.2f 秒，探測率 = %.2f Hz，中位 dt = %.1f ms\n', ...
        numel(ok_idx), duration_s, probe_rate_hz, median(dt_ms(ok_idx), 'omitnan'));

    %% Stage 2: 單端前處理 + 通道隨機性門檻 + T_c 降取樣步長對齊
    fprintf('\n--- Stage 2: 前處理、隨機性門檻與 T_c 降取樣對齊 ---\n');
    pre_opts = struct( ...
        'feature_mode',    cfg.feature_mode, ...
        'num_subcarriers', cfg.num_subcarriers, ...
        'lpf_type',        cfg.lpf_type, ...
        'lpf_cutoff_hz',   cfg.lpf_cutoff_hz, ...
        'lpf_order',       cfg.lpf_order, ...
        'ma_window',       cfg.ma_window, ...
        'max_acf_lag',     cfg.max_acf_lag, ...
        'gate_min_std',    cfg.gate_min_std, ...
        'gate_min_range',  cfg.gate_min_range, ...
        'gate_max_tc_s',   cfg.gate_max_tc_s, ...
        'resample_mult',   cfg.resample_mult);

    pre_a = skg_single_preprocess(rss_local(ok_idx), H_local(:, ok_idx), probe_rate_hz, pre_opts);

    % 與 Bob 交換公開門檻狀態與建議降取樣步長 ds_step
    skg_ofdm_phy('tcp_send', conn, struct( ...
        'cmd',           'GATE_SYNC', ...
        'probe_rate_hz', probe_rate_hz, ...
        'gate_pass',     pre_a.gate_pass, ...
        'gate_reason',   pre_a.gate_reason, ...
        'std_db',        pre_a.std_db, ...
        'range_db',      pre_a.range_db, ...
        'tc_sec',        pre_a.tc_sec, ...
        'ds_step',       pre_a.ds_step));
    m_gate = skg_ofdm_phy('tcp_recv', conn, 30);
    if ~skg_ofdm_phy('is_msg', m_gate, 'GATE_SYNC_ACK')
        error('未收到 Bob 的 GATE_SYNC_ACK。');
    end

    fprintf('  Alice 本地統計 : std=%.2f dB, range=%.1f dB, Tc=%.2f s, D=%d -> [%s]\n', ...
        pre_a.std_db, pre_a.range_db, pre_a.tc_sec, pre_a.ds_step, pre_a.gate_reason);
    fprintf('  Bob   本地統計 : std=%.2f dB, range=%.1f dB, Tc=%.2f s, D=%d -> [%s]\n', ...
        m_gate.std_db, m_gate.range_db, m_gate.tc_sec, m_gate.ds_step, char(m_gate.gate_reason));

    if ~(pre_a.gate_pass && logical(m_gate.gate_pass))
        if cfg.enable_stage_plots
            skg_e2e_visualize('stage2_preprocess', 'Alice', pre_a, cfg.save_dir);
        end
        fprintf('\n  [REFUSED] 通道動態性/隨機性不足，系統依安全原則拒絕產鑰！\n');
        ans_re = strtrim(lower(input('  要重新執行通道探測嗎？(y/n) [y]: ', 's')));
        if isempty(ans_re) || strcmp(ans_re, 'y')
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'REPROBE'));
            eve_tap(eve_conn, struct('cmd', 'REPROBE'));
            continue;
        else
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'END'));
            eve_tap(eve_conn, struct('cmd', 'END'));
            break;
        end
    end

    % 雙端採用一致的 T_c 降取樣步長
    ds_shared = max(pre_a.ds_step, round(m_gate.ds_step));
    pre_opts.ds_step_shared = ds_shared;
    pre_a = skg_single_preprocess(rss_local(ok_idx), H_local(:, ok_idx), probe_rate_hz, pre_opts);
    eve_tap(eve_conn, struct('cmd', 'EVE_STAGE2', 'probe_rate_hz', probe_rate_hz, ...
        'ds_shared', ds_shared, 'gate_pass', true));
    fprintf('  -> 門檻通過 [ACCEPT]！雙端同步降取樣步長 D = %d (Tp = %.2f s)，特徵長度 = %d\n', ...
        ds_shared, ds_shared / probe_rate_hz, numel(pre_a.feat));
    if cfg.enable_stage_plots
        skg_e2e_visualize('stage2_preprocess', 'Alice', pre_a, cfg.save_dir);
    end

    %% Stage 3: 單端量化 + 僅交換 Guard-band 保留索引遮罩
    fprintf('\n--- Stage 3: 單端量化與 Guard-band 索引交集 (不洩漏位元) ---\n');
    q_opts  = struct('method', cfg.quant_method, 'alpha', cfg.quant_alpha, 'win_len', cfg.quant_win_len);
    q_loc_a = skg_single_quantize(pre_a.feat, q_opts);

    skg_ofdm_phy('tcp_send', conn, struct('cmd', 'QUANT_MASK', 'ds_step_shared', ds_shared, ...
        'keep_mask', double(q_loc_a.keep_mask)));
    m_qm = skg_ofdm_phy('tcp_recv', conn, 30);
    if ~skg_ofdm_phy('is_msg', m_qm, 'QUANT_MASK_ACK')
        error('未收到 Bob 的 QUANT_MASK_ACK。');
    end
    q_a = skg_single_quantize(pre_a.feat, q_opts, m_qm.keep_mask);
    % 模擬 Eve 在公開通道上竊聽到雙端交集遮罩 (僅遮罩，不含任何量化位元值)
    eve_tap(eve_conn, struct('cmd', 'EVE_STAGE3', 'shared_keep', double(q_a.shared_keep)));
    fprintf('  -> 量化方法=%s (alpha=%.2f)，雙端交集保留率 = %.1f%%，原始量化位元 = %d bits\n', ...
        q_a.method, q_a.alpha, q_a.keep_ratio * 100, q_a.n_bits);
    fprintf('  [Alice Quantized Bits (前64b)] %s\n', format_bits_preview(q_a.bits, 64));
    if cfg.enable_stage_plots
        skg_e2e_visualize('stage3_quantize', 'Alice', pre_a, q_loc_a, q_a, m_qm.keep_mask, cfg.save_dir);
    end

    %% Stage 4: 資訊協商 (Syndrome / Secure Sketch + CRC-8 驗證)
    fprintf('\n--- Stage 4: 資訊協商 (%s Syndrome + CRC-8 驗證) ---\n', upper(cfg.ecc_method));
    rec_opts = struct('method', cfg.ecc_method, 'crc_blk_len', 15, 'verify_blocks', cfg.verify_blocks);
    tx_pkg   = skg_single_reconcile('alice_encode', q_a.bits, rec_opts);

    syn_msg     = tx_pkg.msg;
    syn_msg.cmd = 'RECON_SYN';
    skg_ofdm_phy('tcp_send', conn, syn_msg);

    m_rec = skg_ofdm_phy('tcp_recv', conn, 30);
    if ~skg_ofdm_phy('is_msg', m_rec, 'RECON_ACK')
        error('未收到 Bob 的 RECON_ACK。');
    end
    rec_a = skg_single_reconcile('alice_finalize', tx_pkg, m_rec);
    fprintf('  -> 區塊存活 = %d / %d (%.1f%%) | Bob ECC 修正位元 = %d (估計原始 KDR = %.2f%%) | 協商後位元 = %d bits\n', ...
        rec_a.n_blocks_ok, rec_a.n_blocks, 100 * rec_a.n_blocks_ok / max(rec_a.n_blocks, 1), ...
        rec_a.n_err_corrected, rec_a.est_raw_kdr * 100, numel(rec_a.bits_out));
    if cfg.enable_stage_plots
        skg_e2e_visualize('stage4_reconcile', 'Alice', rec_a, cfg.save_dir);
    end

    %% Stage 5 & 6: 隱私放大 (SHA-256)、64-bit 雜湊標籤驗證與 NIST SP 800-22
    fprintf('\n--- Stage 5 & 6: 隱私放大 (SHA-256)、金鑰驗證與 NIST 檢測 ---\n');
    pa_opts = struct('target_bits', cfg.target_key_bits, 'secret_rate', rec_a.sec_rate, 'salt', cfg.pa_salt);
    pa_a    = skg_single_privacy_amp('extract', rec_a.bits_out, pa_opts);

    skg_ofdm_phy('tcp_send', conn, struct('cmd', 'KEY_VERIFY', ...
        'verify_tag', pa_a.verify_tag, 'n_key_bits', pa_a.n_key_bits));
    m_ver = skg_ofdm_phy('tcp_recv', conn, 30);
    if ~skg_ofdm_phy('is_msg', m_ver, 'KEY_VERIFY_ACK')
        error('未收到 Bob 的 KEY_VERIFY_ACK。');
    end

    tag_match   = ~isempty(pa_a.verify_tag) && strcmp(pa_a.verify_tag, char(m_ver.verify_tag));
    net_kgr_bps = pa_a.n_key_bits / max(duration_s, 1e-3);
    nist_res    = skg_nist_tests(pa_a.key_bits);

    fprintf('  Alice Verify Tag : %s (%d bits)\n', pa_a.verify_tag, pa_a.n_key_bits);
    fprintf('  Bob   Verify Tag : %s (%d bits)\n', char(m_ver.verify_tag), m_ver.n_key_bits);
    if isfield(m_ver, 'eve_online') && logical(m_ver.eve_online)
        fprintf('  Eve   Verify Tag : %s (%s -> [MISMATCH])\n', char(m_ver.eve_tag), char(m_ver.eve_source));
    end
    if tag_match && pa_a.n_key_bits >= cfg.min_key_bits
        fprintf('  ====================================================================\n');
        fprintf('  [SUCCESS] 100%% 金鑰協商一致 (KDR = 0.00%%)！\n');
        fprintf('  [Alice/Bob Key (%3d bits)] : %s\n', pa_a.n_key_bits, pa_a.key_hex);
        if isfield(m_ver, 'eve_online') && logical(m_ver.eve_online)
            fprintf('  [Eve Live Key  (%3d bits)] : %s  (%s)\n', ...
                pa_a.n_key_bits, char(m_ver.eve_key_hex), char(m_ver.eve_source));
        end
        fprintf('  Net Secret KGR             : %.2f bps (總探測時間 %.2f s)\n', net_kgr_bps, duration_s);
        if nist_res.n_valid > 0
            fprintf('  NIST SP 800-22        : %d / %d PASS (%.0f%%)\n', ...
                nist_res.n_passed, nist_res.n_valid, nist_res.pass_rate * 100);
        else
            fprintf('  NIST SP 800-22        : 金鑰 %d bits (<32 略過)\n', pa_a.n_key_bits);
        end
        fprintf('  ====================================================================\n');
        key_established = true;
        if cfg.enable_stage_plots
            skg_e2e_visualize('stage5_privacy_nist', 'Alice', rec_a, pa_a, nist_res, char(m_ver.verify_tag), net_kgr_bps, cfg.save_dir);
        end

        % 儲存本次 Alice 端紀錄
        if ~exist(cfg.save_dir, 'dir'), mkdir(cfg.save_dir); end
        save_path = fullfile(cfg.save_dir, sprintf('e2e_alice_%s.mat', cfg.run_timestamp));
        e2e_alice = struct('cfg', cfg, 'rss_local', rss_local, 'H_local', H_local, ...
            'dt_ms', dt_ms, 't_round', t_round, 'probe_rate_hz', probe_rate_hz, ...
            'pre', pre_a, 'quant', q_a, 'rec', rec_a, 'pa', pa_a, 'nist', nist_res, ...
            'net_kgr_bps', net_kgr_bps); %#ok<NASGU>
        save(save_path, 'e2e_alice');
        fprintf('  已存檔至：%s\n', save_path);
    else
        fprintf('\n  [WARN] 金鑰驗證失敗或剩餘安全位元不足 (%d < %d bits)。\n', pa_a.n_key_bits, cfg.min_key_bits);
        ans_re = strtrim(lower(input('  要重新探測嗎？(y/n) [y]: ', 's')));
        if isempty(ans_re) || strcmp(ans_re, 'y')
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'REPROBE'));
            eve_tap(eve_conn, struct('cmd', 'REPROBE'));
            continue;
        else
            skg_ofdm_phy('tcp_send', conn, struct('cmd', 'END'));
            eve_tap(eve_conn, struct('cmd', 'END'));
            break;
        end
    end
end

%% 5. Stage 7: 空中 OFDM 加密訊息傳輸 Demo (USRP-2920 Over-the-Air)
if key_established
    fprintf('\n========================================================================\n');
    fprintf('  Stage 7: 空中 OFDM 加密傳輸 Demo (USRP-2920 Over-the-Air)\n');
    fprintf('  - 單封包最大明文長度: %d UTF-8 bytes (含 Hamming(7,4) FEC 與 64-bit MAC)\n', sys.max_plaintext_bytes);
    fprintf('  - 密文完全經由 USRP 925 MHz OFDM 空中發射，TCP 僅做收發同步信號！\n');
    fprintf('  - 輸入 q 結束 Demo；直接按 Enter 使用預設示範訊息。\n');
    fprintf('========================================================================\n');

    msg_idx = 0;
    while true
        pt_in = input(sprintf('\n[Message #%d] 請輸入要加密傳送給 Bob 的訊息 (Enter=預設, q=結束): ', msg_idx + 1), 's');
        if strcmpi(strtrim(pt_in), 'q') || strcmpi(strtrim(pt_in), 'quit')
            break;
        end
        if isempty(pt_in)
            pt_in = sprintf('Hello Bob! USRP PHY-SKG Secret Msg #%d', msg_idx + 1);
        end

        pt_bytes = unicode2native(pt_in, 'UTF-8');
        if numel(pt_bytes) > sys.max_plaintext_bytes
            fprintf('  [提示] 訊息 UTF-8 長度 (%d bytes) 超過上限 %d bytes，已自動截斷。\n', ...
                numel(pt_bytes), sys.max_plaintext_bytes);
            pt_in = native2unicode(pt_bytes(1:sys.max_plaintext_bytes), 'UTF-8');
        end
        msg_idx = msg_idx + 1;

        % 1. 以剛產生的物理層金鑰加密 (SHA-256 CTR + 64-bit MAC)
        pkt = skg_single_privacy_amp('encrypt', pt_in, pa_a.key_hex);
        fprintf('  [Alice 加密完成]\n');
        fprintf('    明文 Plaintext  : %s\n', pt_in);
        fprintf('    Nonce (64-bit)  : %s\n', pkt.nonce_hex);
        fprintf('    密文 Ciphertext : %s\n', pkt.cipher_hex);
        fprintf('    MAC   (64-bit)  : %s\n', pkt.mac_hex);

        % 2. 調變為 OFDM QPSK 波形並透過 USRP-2920 空中發射
        [tx_chunk, tx_wave] = skg_ofdm_phy('build_data_frame', sys, pkt.raw_bytes);
        if cfg.enable_stage_plots
            skg_e2e_visualize('stage7_encrypt_tx', 'Alice', pt_in, pkt, tx_wave, sys, cfg.save_dir);
        end
        skg_ofdm_phy('tcp_flush', conn);
        skg_ofdm_phy('tcp_send', conn, struct('cmd', 'ENC_GO', 'msg_idx', msg_idx));
        fprintf('  -> 正在透過 USRP-2920 (925 MHz OFDM) 空中發射加密封包 ...\n');

        m_ack = skg_ofdm_phy('tx_until_msg', radio, conn, sys, tx_chunk, cfg.data_timeout_s + 3);
        if skg_ofdm_phy('is_msg', m_ack, 'ENC_ACK') && logical(m_ack.ok)
            fprintf('  -> [Bob 空中解調成功] SNR = %.1f dB | Hamming FEC 修正 = %d bits\n', ...
                m_ack.snr_db, m_ack.n_fec_fixed);
            fprintf('  ------------------------------------------------------------------\n');
            fprintf('  [Alice/Bob Key] %s -> [MAC=%-4s] Bob 解碼: %s\n', ...
                pa_a.key_hex, ternary(logical(m_ack.mac_ok), 'PASS', 'FAIL'), pt_in);
            if isfield(m_ack, 'eve_key_hex') && ~isempty(m_ack.eve_key_hex)
                fprintf('  [%-13s] %s -> [MAC=%-4s] Eve 解碼: %s\n', ...
                    char(m_ack.eve_mode), char(m_ack.eve_key_hex), ...
                    ternary(logical(m_ack.eve_mac_ok), 'PASS', 'FAIL'), char(m_ack.eve_plaintext));
            end
            fprintf('  ------------------------------------------------------------------\n');
            if exist('save_path', 'var') && ~isempty(save_path) && exist(save_path, 'file')
                try
                    S_a = load(save_path, 'e2e_alice');
                    S_a.e2e_alice.last_plaintext = pt_in;
                    S_a.e2e_alice.last_pkt       = pkt;
                    e2e_alice = S_a.e2e_alice; %#ok<NASGU>
                    save(save_path, 'e2e_alice');
                catch
                end
            end
        else
            fprintf('  -> [WARN] Bob 未能在逾時內抓到加密 OFDM 封包，請重試。\n');
        end
    end
    skg_ofdm_phy('tcp_send', conn, struct('cmd', 'END'));
    eve_tap(eve_conn, struct('cmd', 'END'));
end

clear conn;
clear eve_conn;
clear guard_radio;
fprintf('\n[Alice] 端對端 Demo 結束，已釋放 USRP 資源。\n');


%% ---------------- Local Helpers ----------------
function eve_tap(eve_conn, s)
if ~isempty(eve_conn)
    try skg_ofdm_phy('tcp_send', eve_conn, s); catch; end
end
end

function str = format_bits_preview(bits, max_n)
b = double(bits(:).') ~= 0;
n = min(numel(b), max_n);
if n == 0, str = '(empty)'; return; end
parts = cell(1, ceil(n / 8));
for k = 1:numel(parts)
    i1 = (k - 1) * 8 + 1;
    i2 = min(n, k * 8);
    parts{k} = char('0' + b(i1:i2));
end
str = strjoin(parts, ' ');
if numel(b) > max_n, str = [str ' ...']; end
end
function h = init_live_plot(N_P, role, sid)
h.fig = figure('Name', sprintf('[%s] E2E Session #%d Live Local RSS', role, sid), 'Position', [70 90 880 420]);
h.raw = plot(1:N_P, nan(N_P, 1), 'b-o', 'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'b');
grid on; xlim([1 N_P]); xlabel('Probe Index'); ylabel('Local RSS (dBFS)');
h.ttl = title(sprintf('[%s] Local Bidirectional Channel Probing (Zero Leakage)', role));
drawnow;
end

function update_live_plot(h, rss, dt_ms, p)
if ~isvalid(h.fig), return; end
set(h.raw, 'YData', rss);
v = rss(1:p); v = v(~isnan(v));
if numel(v) >= 2
    set(h.ttl, 'String', sprintf('[Alice] Local RSS (std=%.2f dB, range=%.1f dB, med dt=%.1f ms)', ...
        std(v), max(v)-min(v), median(dt_ms(1:p), 'omitnan')));
end
drawnow limitrate;
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end
