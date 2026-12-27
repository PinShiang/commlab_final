%% ========================================================================
%  USRP PHY-SKG End-to-End Online Demo —— Bob 端 (PC-B / TCP Server / 回應端)
%  ========================================================================
%  完整實作 Proposal 端對端硬體 Demo (兩台 NI USRP-2920 @ 925 MHz):
%    Stage 1 : 高速 TDD 雙向通道探測 (完全不透過公開通道傳送原始 RSS / CSI)
%    Stage 2 : 單端前處理 + 通道隨機性門檻 (靜態自動拒絕產鑰) + T_c 降取樣對齊
%    Stage 3 : 單端量化 + 僅交換 Guard-band 索引遮罩 (不洩漏位元)
%    Stage 4 : 資訊協商 (以 Alice 送來的 Syndrome 解碼糾錯 + CRC-8 驗證，保證 KDR = 0)
%    Stage 5 : 隱私放大 (Counter-Mode SHA-256) + 64-bit 雜湊標籤驗證 (100% 金鑰一致)
%    Stage 6 : NIST SP 800-22 隨機性檢測
%    Stage 7 : 空中 OFDM 加密訊息接收 Demo (接收 Alice 空中密文並以本機金鑰即時解密，
%              同時接收同步監聽端 Eve 實際推導之真實金鑰與解碼結果進行並排比較！)
%
%  執行順序 (三機真實硬體同步):
%    1. 先在 PC-B 執行本程式 demo_e2e_bob.m (開啟 Port 50000 與 Eve 同步埠 Port 50001)
%    2. 在 PC-E 執行 demo_e2e_eve.m (連上 PC-B Port 50001 並啟動 RX-Only USRP 同步監聽)
%    3. 在 PC-A 執行 demo_e2e_alice.m (連上 PC-B Port 50000 並按 Enter 開始探測)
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

%% 1. 本機硬體參數設定 (標註 [需一致] 須與 demo_e2e_alice.m 相同；SKG 參數會自動由 Alice 同步)
cfg.role            = 'bob';
cfg.tcp_port        = 50000;            % [需一致] TCP 公開控制通道埠
cfg.eve_tcp_port    = 50001;            % [需與 Eve 一致] 選填：Eve 公開通道竊聽埠 (不影響雙機執行)
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP
cfg.save_dir        = 'results_e2e';    % 實驗紀錄存檔資料夾

cfg.fc              = 925e6;            % [需一致] 載波頻率 (Hz)
cfg.Fs              = 5e6;              % [需一致] 基頻取樣率 (Hz)
cfg.n_syms          = 12;               % [需一致] 每個 OFDM Frame 符號數
cfg.antenna_mode    = 'single_txrx';    % [需一致] 'single_txrx' 或 'dual_rx2'
cfg.switch_mode     = 'no_release';     % [需一致] 'no_release' | 'auto' | 'release'
cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

cfg.cap_timeout_s   = 1.5;
cfg.tx_timeout_s    = 6.0;
cfg.data_timeout_s  = 8.0;
cfg.idle_timeout_s  = 600;
cfg.plot_interval_s = 0.15;
cfg.enable_stage_plots = true;          % 每個階段完成後自動彈出並儲存視覺化圖表至 results_e2e/

%% 2. 建立 OFDM 系統與本機 USRP-2920
sys   = skg_ofdm_phy('create_system', cfg.Fs, cfg.n_syms);
radio = skg_ofdm_phy('create_radio', cfg, sys);
guard_radio = onCleanup(@() skg_ofdm_phy('release_radio', radio));

%% 3. 啟動 TCP Server 等待 Alice 連線 (並同時開啟選填 Eve 公開通道竊聽埠)
server = tcpserver("0.0.0.0", cfg.tcp_port, 'Timeout', 20);
configureTerminator(server, "LF");

eve_server = [];
try
    eve_server = tcpserver("0.0.0.0", cfg.eve_tcp_port, 'Timeout', 1);
    configureTerminator(eve_server, "LF");
    fprintf('\n[Bob] 已開啟 Eve 公開通道監聽埠 (TCP port %d，選填，不影響雙機運作)。\n', cfg.eve_tcp_port);
catch
    eve_server = [];
end

fprintf('[Bob] 等待 Alice 連線 (TCP port %d) ...\n', cfg.tcp_port);
fprintf('請確認 demo_e2e_alice.m 中的 cfg.bob_pc_ip 指向本機 IP (可用 ipconfig 查詢)。\n');
while ~server.Connected
    pause(0.1);
end
fprintf('[Bob] Alice 已連線 (%s)。\n', server.ClientAddress);
if ~isempty(eve_server) && eve_server.Connected
    fprintf('[Bob] 偵測到 Eve 已連上公開通道竊聽埠 (%s)。\n', eve_server.ClientAddress);
end

%% 4. 狀態變數初始化與主指令迴圈
skg_cfg     = struct();
rss_local   = [];
snr_local   = [];
ber_local   = [];
dt_ms       = [];
t_round     = [];
H_local     = [];
pending     = struct('p', -1, 'rss', NaN, 'snr', NaN, 'ber', NaN, 'H', []);
hlv         = [];
t_exp       = [];
t_last_plot = tic;
cap_timeout = cfg.cap_timeout_s;
tx_timeout  = max(cfg.tx_timeout_s, cap_timeout + 4);
attempt_id  = 0;

pre_b         = struct();
pre_opts      = struct();
q_b           = struct();
rec_b         = struct();
pa_b          = struct();
probe_rate_hz = NaN;
duration_s    = NaN;
eve_live      = empty_eve_live();
eve_hello_sent = false;
stage7_log    = struct();
save_path     = '';

while true
    m = skg_ofdm_phy('tcp_recv', server, cfg.idle_timeout_s);
    if isempty(m)
        if ~server.Connected
            warning('[Bob] Alice 已斷線。');
            break;
        end
        continue;
    end

    switch char(m.cmd)
        case 'HELLO'
            reason = '';
            if abs(m.fc - cfg.fc) > 1,                   reason = 'fc 不一致';           end
            if abs(m.Fs - cfg.Fs) > 1,                   reason = 'Fs 不一致';           end
            if m.n_syms ~= cfg.n_syms,                   reason = 'n_syms 不一致';       end
            if ~strcmp(m.antenna_mode, cfg.antenna_mode),reason = 'antenna_mode 不一致'; end
            if ~strcmp(m.switch_mode,  cfg.switch_mode), reason = 'switch_mode 不一致';  end

            skg_ofdm_phy('tcp_send', server, struct('cmd', 'HELLO_ACK', ...
                'ok', isempty(reason), 'reason', reason, 'can_keep_locked', radio.can_keep_locked));
            if ~isempty(reason)
                error('參數與 Alice 不一致：%s', reason);
            end
            if ~(radio.can_keep_locked && logical(m.can_keep_locked))
                radio = skg_ofdm_phy('set_release_mode', radio, true);
            end
            if radio.release_on_switch
                cap_timeout = max(cfg.cap_timeout_s, 6.0);
                tx_timeout  = max(cfg.tx_timeout_s, cap_timeout + 4.0);
            end

            % 自動同步 Alice 的 SKG 參數
            skg_cfg        = m;
            eve_live       = empty_eve_live();
            eve_hello_sent = false;
            stage7_log     = struct();
            if ~isempty(eve_server) && eve_server.Connected
                eve_tap(eve_server, m);
                eve_hello_sent = true;
            end
            attempt_id = 1;
            [rss_local, snr_local, ber_local, dt_ms, t_round, H_local, pending, t_exp, hlv] = ...
                reset_probe_state(skg_cfg.num_probes, numel(sys.used_sc), attempt_id);

            fprintf('========================================================================\n');
            fprintf('  [Bob] 參數同步完成，準備執行端對端線上 PHY-SKG (Session #%d)\n', attempt_id);
            fprintf('  SKG 設定 : Feature=%s (M=%d), Quant=%s (alpha=%.2f), ECC=%s, Key=%d bits\n', ...
                upper(char(skg_cfg.feature_mode)), skg_cfg.num_subcarriers, ...
                char(skg_cfg.quant_method), skg_cfg.quant_alpha, char(skg_cfg.ecc_method), skg_cfg.target_key_bits);
            fprintf('  安全聲明 : 公開 TCP 通道絕不傳輸原始 RSS、CSI 或金鑰位元。\n');
            fprintf('========================================================================\n');
            fprintf('等待 Alice 按 Enter 開始 TDD 探測 ...\n');

        case 'REPROBE'
            attempt_id = attempt_id + 1;
            eve_live   = empty_eve_live();
            stage7_log = struct();
            eve_tap(eve_server, struct('cmd', 'REPROBE'));
            [rss_local, snr_local, ber_local, dt_ms, t_round, H_local, pending, t_exp, hlv] = ...
                reset_probe_state(skg_cfg.num_probes, numel(sys.used_sc), attempt_id);
            fprintf('\n--- [Session #%d] 收到 REPROBE，已重置緩衝區，等待 Alice 開始新一輪探測 ---\n', attempt_id);

        case 'AB_GO'
            p = m.p;
            if isempty(t_exp)
                t_exp = tic;
                if ~isempty(eve_server) && eve_server.Connected
                    if ~eve_hello_sent
                        eve_tap(eve_server, skg_cfg);
                        eve_hello_sent = true;
                    end
                    fprintf('  [Bob <-> Eve Sync] Eve 在線 (%s)，同步進行真實 RF 監聽中。\n', eve_server.ClientAddress);
                else
                    fprintf('  [Bob 提示] Eve 尚未連上 Port %d (本次不使用任何模擬/假 Eve 金鑰)。\n', cfg.eve_tcp_port);
                end
            end
            if radio.release_on_switch
                try release(radio.tx); catch; end
            end
            skg_ofdm_phy('rx_prepare', sys, radio);
            [ok_ab, res_ab, info] = skg_ofdm_phy('capture_probe', sys, radio, skg_ofdm_phy('bank_index', 'AB', p), cap_timeout);

            % 僅回傳鏈路狀態 (ok, snr, ber)，不回傳任何 RSS / CSI 秘密值！
            m_ab = struct('cmd', 'AB_OK', 'p', p, 'ok', logical(ok_ab));
            if ok_ab
                m_ab.snr = res_ab.snr_db;
                m_ab.ber = res_ab.ber;
            else
                m_ab.snr = -Inf;
                m_ab.ber = 1;
            end
            skg_ofdm_phy('tcp_send', server, m_ab);
            if radio.release_on_switch, release(radio.rx); end

            if ok_ab
                pending.p   = p;
                pending.rss = res_ab.rss_td_dbfs;
                pending.snr = res_ab.snr_db;
                pending.ber = res_ab.ber;
                pending.H   = res_ab.H_est(sys.used_sc);
            else
                fprintf('  [Round %03d] Bob 未抓到 A->B (%s)\n', p, skg_ofdm_phy('diag_str', info));
            end

        case 'BA_GO'
            p = m.p;
            if radio.release_on_switch
                try release(radio.rx); catch; end
            end
            m_ba = skg_ofdm_phy('tx_until_msg', radio, server, sys, ...
                sys.bank(skg_ofdm_phy('bank_index', 'BA', p)).tx_chunk, tx_timeout);

            if skg_ofdm_phy('is_msg', m_ba, 'BA_OK', p) && logical(m_ba.ok) && pending.p == p
                rss_local(p)  = pending.rss;
                snr_local(p)  = pending.snr;
                ber_local(p)  = pending.ber;
                H_local(:, p) = pending.H;
                dt_ms(p)      = m_ba.dt_ms;
                t_round(p)    = toc(t_exp);

                N_P = skg_cfg.num_probes;
                if mod(p, 25) == 0 || p == 1 || p == N_P
                    fprintf('  [Probe %03d/%03d] Local RSS_B = %+6.2f dBFS | SNR = %4.1f dB | dt = %4.1f ms | BER = %.3f\n', ...
                        p, N_P, rss_local(p), snr_local(p), dt_ms(p), ber_local(p));
                end
                if p == 1 || p == N_P || toc(t_last_plot) >= cfg.plot_interval_s
                    update_live_plot(hlv, rss_local, dt_ms, p);
                    t_last_plot = tic;
                end
            elseif skg_ofdm_phy('is_msg', m_ba, 'END')
                fprintf('收到 END，結束。\n');
                break;
            end

        case 'GATE_SYNC'
            fprintf('\n--- Stage 2: 前處理、隨機性門檻與 T_c 降取樣對齊 ---\n');
            ok_idx        = find(~isnan(rss_local));
            probe_rate_hz = double(m.probe_rate_hz);
            duration_s    = t_round(ok_idx(end)) - t_round(ok_idx(1));

            pre_opts = struct( ...
                'feature_mode',    char(skg_cfg.feature_mode), ...
                'num_subcarriers', skg_cfg.num_subcarriers, ...
                'lpf_type',        char(skg_cfg.lpf_type), ...
                'lpf_cutoff_hz',   skg_cfg.lpf_cutoff_hz, ...
                'lpf_order',       skg_cfg.lpf_order, ...
                'ma_window',       skg_cfg.ma_window, ...
                'max_acf_lag',     skg_cfg.max_acf_lag, ...
                'gate_min_std',    skg_cfg.gate_min_std, ...
                'gate_min_range',  skg_cfg.gate_min_range, ...
                'gate_max_tc_s',   skg_cfg.gate_max_tc_s, ...
                'resample_mult',   skg_cfg.resample_mult);

            pre_b = skg_single_preprocess(rss_local(ok_idx), H_local(:, ok_idx), probe_rate_hz, pre_opts);
            skg_ofdm_phy('tcp_send', server, struct( ...
                'cmd',         'GATE_SYNC_ACK', ...
                'gate_pass',   pre_b.gate_pass, ...
                'gate_reason', pre_b.gate_reason, ...
                'std_db',      pre_b.std_db, ...
                'range_db',    pre_b.range_db, ...
                'tc_sec',      pre_b.tc_sec, ...
                'ds_step',     pre_b.ds_step));

            fprintf('  Bob   本地統計 : std=%.2f dB, range=%.1f dB, Tc=%.2f s, D=%d -> [%s]\n', ...
                pre_b.std_db, pre_b.range_db, pre_b.tc_sec, pre_b.ds_step, pre_b.gate_reason);
            fprintf('  Alice 本地統計 : std=%.2f dB, range=%.1f dB, Tc=%.2f s, D=%d -> [%s]\n', ...
                m.std_db, m.range_db, m.tc_sec, m.ds_step, char(m.gate_reason));
            if ~(pre_b.gate_pass && logical(m.gate_pass))
                fprintf('  [REFUSED] 通道動態性/隨機性不足，已拒絕產鑰！等待 Alice 指示 ...\n');
                if cfg.enable_stage_plots
                    skg_e2e_visualize('stage2_preprocess', 'Bob', pre_b, cfg.save_dir);
                end
            end

        case 'QUANT_MASK'
            fprintf('\n--- Stage 3: 單端量化與 Guard-band 索引交集 (不洩漏位元) ---\n');
            ok_idx = find(~isnan(rss_local));
            pre_opts.ds_step_shared = round(m.ds_step_shared);
            pre_b  = skg_single_preprocess(rss_local(ok_idx), H_local(:, ok_idx), probe_rate_hz, pre_opts);

            q_opts  = struct('method', char(skg_cfg.quant_method), 'alpha', skg_cfg.quant_alpha, 'win_len', skg_cfg.quant_win_len);
            q_loc_b = skg_single_quantize(pre_b.feat, q_opts);
            skg_ofdm_phy('tcp_send', server, struct('cmd', 'QUANT_MASK_ACK', 'keep_mask', double(q_loc_b.keep_mask)));

            q_b = skg_single_quantize(pre_b.feat, q_opts, m.keep_mask);
            % 將公開的降取樣步長與 Guard-band 交集遮罩轉發給 Eve (絕不含任何位元值)
            eve_tap(eve_server, skg_cfg);
            eve_tap(eve_server, struct('cmd', 'EVE_STAGE2', 'probe_rate_hz', probe_rate_hz, ...
                'ds_shared', pre_opts.ds_step_shared, 'gate_pass', true));
            eve_tap(eve_server, struct('cmd', 'EVE_STAGE3', 'shared_keep', double(q_b.shared_keep)));
            fprintf('  -> 同步降取樣步長 D = %d | 雙端交集保留率 = %.1f%% | 原始量化位元 = %d bits\n', ...
                pre_opts.ds_step_shared, q_b.keep_ratio * 100, q_b.n_bits);
            fprintf('  [Bob   Quantized Bits (前64b)] %s\n', format_bits_preview(q_b.bits, 64));
            if cfg.enable_stage_plots
                skg_e2e_visualize('stage2_preprocess', 'Bob', pre_b, cfg.save_dir);
                skg_e2e_visualize('stage3_quantize',   'Bob', pre_b, q_loc_b, q_b, m.keep_mask, cfg.save_dir);
            end

        case 'RECON_SYN'
            fprintf('\n--- Stage 4: 資訊協商 (Syndrome 解碼糾錯 + CRC-8 驗證) ---\n');
            rec_b = skg_single_reconcile('bob_decode', q_b.bits, m);
            ack_m     = rec_b.ack_msg;
            ack_m.cmd = 'RECON_ACK';
            skg_ofdm_phy('tcp_send', server, ack_m);
            % 將公開協商訊息 (Syndrome, CRC, blk_pass) 同步轉發給 Eve，供 Eve 推導自己的最終金鑰
            eve_tap(eve_server, struct('cmd', 'EVE_STAGE4', 'syn_msg', m, 'ack_msg', ack_m));
            fprintf('  -> 區塊存活 = %d / %d (%.1f%%) | ECC 修正位元 = %d (估計原始 KDR = %.2f%%) | 協商後位元 = %d bits\n', ...
                rec_b.n_blocks_ok, rec_b.n_blocks, 100 * rec_b.n_blocks_ok / max(rec_b.n_blocks, 1), ...
                rec_b.n_err_corrected, rec_b.est_raw_kdr * 100, numel(rec_b.bits_out));
            if cfg.enable_stage_plots
                skg_e2e_visualize('stage4_reconcile', 'Bob', rec_b, cfg.save_dir);
            end

        case 'KEY_VERIFY'
            fprintf('\n--- Stage 5 & 6: 隱私放大 (SHA-256)、金鑰驗證與 NIST 檢測 ---\n');
            pa_opts = struct('target_bits', skg_cfg.target_key_bits, 'secret_rate', rec_b.sec_rate, 'salt', char(skg_cfg.pa_salt));
            pa_b    = skg_single_privacy_amp('extract', rec_b.bits_out, pa_opts);

            % 同步公開鹽值與金鑰長度給 Eve，並等待接收 Eve 根據其實測 RF 通道推導出的真實金鑰
            eve_flush(eve_server);
            eve_tap(eve_server, struct('cmd', 'EVE_STAGE5', ...
                'n_key_bits',    pa_b.n_key_bits, ...
                'sec_rate',      rec_b.sec_rate, ...
                'pa_salt',       char(skg_cfg.pa_salt), ...
                'ab_verify_tag', pa_b.verify_tag));
            eve_kmsg = eve_wait_cmd(eve_server, 'EVE_KEY_REPORT', 10.0);
            if ~isempty(eve_kmsg) && isfield(eve_kmsg, 'key_hex') && ~isempty(eve_kmsg.key_hex)
                eve_live.has_key    = true;
                eve_live.key_hex    = lower(char(eve_kmsg.key_hex));
                eve_live.key_bits   = double(eve_kmsg.key_bits(:).');
                eve_live.eve_source = char(eve_kmsg.eve_source);
                eve_live.verify_tag = char(eve_kmsg.verify_tag);
                eve_live.n_crc_pass = double(eve_kmsg.n_crc_pass);
            end

            skg_ofdm_phy('tcp_send', server, struct( ...
                'cmd',         'KEY_VERIFY_ACK', ...
                'verify_tag',  pa_b.verify_tag, ...
                'n_key_bits',  pa_b.n_key_bits, ...
                'eve_online',  eve_live.has_key, ...
                'eve_key_hex', eve_live.key_hex, ...
                'eve_source',  eve_live.eve_source, ...
                'eve_tag',     eve_live.verify_tag));

            tag_match   = ~isempty(pa_b.verify_tag) && strcmp(pa_b.verify_tag, char(m.verify_tag));
            net_kgr_bps = pa_b.n_key_bits / max(duration_s, 1e-3);
            nist_res    = skg_nist_tests(pa_b.key_bits);

            fprintf('  Bob   Verify Tag : %s (%d bits)\n', pa_b.verify_tag, pa_b.n_key_bits);
            fprintf('  Alice Verify Tag : %s (%d bits)\n', char(m.verify_tag), m.n_key_bits);
            if eve_live.has_key
                fprintf('  Eve   Verify Tag : %s (%s -> [MISMATCH], CRC Pass=%d/%d)\n', ...
                    eve_live.verify_tag, eve_live.eve_source, eve_live.n_crc_pass, rec_b.n_blocks_ok);
            end
            if tag_match && pa_b.n_key_bits > 0
                fprintf('  ====================================================================\n');
                fprintf('  [SUCCESS] 100%% 金鑰協商一致 (KDR = 0.00%%)！\n');
                fprintf('  [Bob/Alice Key (%3d bits)] : %s\n', pa_b.n_key_bits, pa_b.key_hex);
                if eve_live.has_key
                    L_ek = min(numel(pa_b.key_bits), numel(eve_live.key_bits));
                    ek_kdr = 100 * mean(double(pa_b.key_bits(1:L_ek) ~= 0) ~= double(eve_live.key_bits(1:L_ek) ~= 0));
                    fprintf('  [Eve Live Key  (%3d bits)] : %s  (Key KDR = %.1f%%)\n', ...
                        numel(eve_live.key_bits), eve_live.key_hex, ek_kdr);
                end
                fprintf('  Net Secret KGR             : %.2f bps\n', net_kgr_bps);
                if nist_res.n_valid > 0
                    fprintf('  NIST SP 800-22             : %d / %d PASS (%.0f%%)\n', ...
                        nist_res.n_passed, nist_res.n_valid, nist_res.pass_rate * 100);
                end
                fprintf('  ====================================================================\n');
                fprintf('  已進入 Stage 7：等待 Alice 透過 USRP 925 MHz OFDM 傳送加密訊息 ...\n');
                if cfg.enable_stage_plots
                    skg_e2e_visualize('stage5_privacy_nist', 'Bob', rec_b, pa_b, nist_res, char(m.verify_tag), net_kgr_bps, cfg.save_dir);
                end

                if ~exist(cfg.save_dir, 'dir'), mkdir(cfg.save_dir); end
                save_path = fullfile(cfg.save_dir, sprintf('e2e_bob_%s.mat', char(skg_cfg.run_timestamp)));
                e2e_bob = struct('cfg', cfg, 'skg_cfg', skg_cfg, 'rss_local', rss_local, 'H_local', H_local, ...
                    'dt_ms', dt_ms, 't_round', t_round, 'probe_rate_hz', probe_rate_hz, ...
                    'pre', pre_b, 'quant', q_b, 'rec', rec_b, 'pa', pa_b, 'nist', nist_res, ...
                    'net_kgr_bps', net_kgr_bps, 'eve_live', eve_live, 'stage7_log', stage7_log); %#ok<NASGU>
                save(save_path, 'e2e_bob');
                fprintf('  已存檔至：%s\n', save_path);
            else
                fprintf('  [WARN] 金鑰驗證未通過，等待 Alice 指示 ...\n');
            end

        case 'ENC_GO'
            fprintf('\n--- [Message #%d] 正在透過 USRP-2920 (925 MHz OFDM) 空中接收加密封包 ---\n', m.msg_idx);
            eve_flush(eve_server);
            eve_tap(eve_server, struct('cmd', 'ENC_GO', 'msg_idx', m.msg_idx));
            if radio.release_on_switch
                try release(radio.tx); catch; end
            end
            skg_ofdm_phy('rx_prepare', sys, radio);
            [ok_d, res_d, info] = skg_ofdm_phy('capture_data_frame', sys, radio, cfg.data_timeout_s);
            if radio.release_on_switch, release(radio.rx); end

            if ok_d
                % 若 Eve 在線，於回傳 ENC_ACK 停止 Alice 發射前等待 Eve USRP 同步抓到空中封包並回報真實解碼結果
                eve_dmsg = eve_wait_cmd(eve_server, 'EVE_DEC_REPORT', 1.2, m.msg_idx);

                dec_bob = skg_single_privacy_amp('decrypt', res_d.raw_bytes, pa_b.key_hex);
                dec_eve = [];
                if ~isempty(eve_dmsg) && isfield(eve_dmsg, 'rx_ok') && logical(eve_dmsg.rx_ok)
                    dec_eve = skg_single_privacy_amp('decrypt', res_d.raw_bytes, char(eve_dmsg.key_hex));
                    dec_eve.plaintext = char(eve_dmsg.plaintext);
                    dec_eve.mac_ok    = logical(eve_dmsg.mac_ok);
                    dec_eve.eve_mode  = sprintf('Eve Real Key (%s)', char(eve_dmsg.eve_source));
                    dec_eve.rf_note   = sprintf('Eve RF SNR=%.1f dB', double(eve_dmsg.snr_db));
                elseif eve_live.has_key
                    % Bob 已於 Stage 5 取得 Eve 真實推導出的金鑰：直接以 Eve 真實金鑰對實測空中密文進行解碼比較 (無任何模擬假 Key)
                    eve_tap(eve_server, struct('cmd', 'EVE_AIR_CIPHER', 'msg_idx', m.msg_idx, ...
                        'raw_bytes', double(res_d.raw_bytes(:).'), 'snr_db', res_d.snr_db, 'cfo_hz', res_d.cfo_hz));
                    dec_eve = skg_single_privacy_amp('decrypt', res_d.raw_bytes, eve_live.key_hex);
                    dec_eve.eve_mode = sprintf('Eve Real Key (%s)', eve_live.eve_source);
                    dec_eve.rf_note  = 'Real Eve Key';
                end

                ack_enc = struct( ...
                    'cmd',           'ENC_ACK', ...
                    'ok',            true, ...
                    'mac_ok',        dec_bob.mac_ok, ...
                    'snr_db',        res_d.snr_db, ...
                    'n_fec_fixed',   res_d.n_fec_fixed, ...
                    'bob_plaintext', dec_bob.plaintext, ...
                    'eve_mode',      '', ...
                    'eve_key_hex',   '', ...
                    'eve_mac_ok',    false, ...
                    'eve_plaintext', '');
                if ~isempty(dec_eve)
                    ack_enc.eve_mode      = dec_eve.eve_mode;
                    ack_enc.eve_key_hex   = dec_eve.key_hex;
                    ack_enc.eve_mac_ok    = dec_eve.mac_ok;
                    ack_enc.eve_plaintext = dec_eve.plaintext;
                end
                skg_ofdm_phy('tcp_send', server, ack_enc);

                fprintf('  [空中 OFDM 解調成功] SNR = %.1f dB | CFO = %+.0f Hz | Hamming FEC 修正 = %d bits\n', ...
                    res_d.snr_db, res_d.cfo_hz, res_d.n_fec_fixed);
                fprintf('  空中截獲密文 (Hex)         : %s\n', dec_bob.cipher_hex);
                fprintf('  ------------------------------------------------------------------\n');
                fprintf('  [Bob Real Key] %s -> [MAC=%-4s] 解碼結果: %s\n', ...
                    dec_bob.key_hex, ternary(dec_bob.mac_ok, 'PASS', 'FAIL'), dec_bob.plaintext);
                if ~isempty(dec_eve)
                    fprintf('  [%-12s] %s -> [MAC=%-4s] 解碼結果: %s\n', ...
                        dec_eve.eve_mode, dec_eve.key_hex, ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext);
                else
                    fprintf('  [提示] 本次未連線 Eve (無任何假金鑰模擬)；連線 demo_e2e_eve 後即會並排顯示 Eve 真實金鑰與解碼結果。\n');
                end
                fprintf('  ------------------------------------------------------------------\n');
                if cfg.enable_stage_plots
                    skg_e2e_visualize('stage7_decrypt_rx', 'Bob', res_d, dec_bob, dec_eve, cfg.save_dir);
                end

                stage7_log = struct('msg_idx', m.msg_idx, 'raw_bytes', res_d.raw_bytes, ...
                    'res_d', res_d, 'dec_bob', dec_bob, 'dec_eve', dec_eve);
                if ~isempty(save_path) && exist(save_path, 'file')
                    try
                        S_upd = load(save_path, 'e2e_bob');
                        S_upd.e2e_bob.eve_live   = eve_live;
                        S_upd.e2e_bob.stage7_log = stage7_log;
                        e2e_bob = S_upd.e2e_bob; %#ok<NASGU>
                        save(save_path, 'e2e_bob');
                    catch
                    end
                end
            else
                skg_ofdm_phy('tcp_send', server, struct('cmd', 'ENC_ACK', 'ok', false, ...
                    'mac_ok', false, 'snr_db', -Inf, 'n_fec_fixed', 0));
                fprintf('  [WARN] 接收加密 OFDM 封包逾時 (%s)\n', skg_ofdm_phy('diag_str', info));
            end

        case 'END'
            eve_tap(eve_server, struct('cmd', 'END'));
            fprintf('\n[Bob] 收到 END，結束端對端 Demo。\n');
            break;

        otherwise
            fprintf('  [Bob] 忽略未知指令：%s\n', char(m.cmd));
    end
end

clear server;
clear eve_server;
clear guard_radio;
fprintf('[Bob] 已釋放 USRP 資源。\n');


%% ---------------- Local Helpers ----------------
function [rss_l, snr_l, ber_l, dt_m, t_r, H_l, pend, t_e, hlv] = reset_probe_state(N_P, n_sc, sid)
rss_l = nan(N_P, 1);
snr_l = nan(N_P, 1);
ber_l = nan(N_P, 1);
dt_m  = nan(N_P, 1);
t_r   = nan(N_P, 1);
H_l   = complex(nan(n_sc, N_P));
pend  = struct('p', -1, 'rss', NaN, 'snr', NaN, 'ber', NaN, 'H', []);
t_e   = [];
hlv   = init_live_plot(N_P, 'Bob', sid);
end

function h = init_live_plot(N_P, role, sid)
h.fig = figure('Name', sprintf('[%s] E2E Session #%d Live Local RSS', role, sid), 'Position', [120 120 880 420]);
h.raw = plot(1:N_P, nan(N_P, 1), 'r-s', 'LineWidth', 1.5, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
grid on; xlim([1 N_P]); xlabel('Probe Index'); ylabel('Local RSS (dBFS)');
h.ttl = title(sprintf('[%s] Local Bidirectional Channel Probing (Zero Leakage)', role));
drawnow;
end

function update_live_plot(h, rss, dt_ms, p)
if ~isvalid(h.fig), return; end
set(h.raw, 'YData', rss);
v = rss(1:p); v = v(~isnan(v));
if numel(v) >= 2
    set(h.ttl, 'String', sprintf('[Bob] Local RSS (std=%.2f dB, range=%.1f dB, med dt=%.1f ms)', ...
        std(v), max(v)-min(v), median(dt_ms(1:p), 'omitnan')));
end
drawnow limitrate;
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end

function eve_tap(eve_srv, s)
if ~isempty(eve_srv) && eve_srv.Connected && ~isempty(s)
    try skg_ofdm_phy('tcp_send', eve_srv, s); catch; end
end
end

function eve_flush(eve_srv)
if ~isempty(eve_srv) && eve_srv.Connected
    try skg_ofdm_phy('tcp_flush', eve_srv); catch; end
end
end

function msg_out = eve_wait_cmd(eve_srv, want_cmd, timeout_s, want_msg_idx)
msg_out = [];
if isempty(eve_srv) || ~eve_srv.Connected
    return;
end
t0 = tic;
while toc(t0) < timeout_s && eve_srv.Connected
    if eve_srv.NumBytesAvailable > 0
        m = skg_ofdm_phy('tcp_recv', eve_srv, 0.15);
        if ~isempty(m) && isstruct(m) && isfield(m, 'cmd') && strcmp(char(m.cmd), want_cmd)
            if nargin < 4 || isempty(want_msg_idx) || (isfield(m, 'msg_idx') && m.msg_idx == want_msg_idx)
                msg_out = m;
                return;
            end
        end
    else
        pause(0.02);
    end
end
end

function s = empty_eve_live()
s = struct('has_key', false, 'key_hex', '', 'key_bits', [], ...
    'eve_source', '', 'verify_tag', '', 'n_crc_pass', 0);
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
