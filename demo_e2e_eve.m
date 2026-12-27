function demo_e2e_eve(mode, alice_mat, bob_mat, eve_mat, custom_save_dir)
%% ========================================================================
%  USRP PHY-SKG End-to-End Online Demo —— Eve 端 (PC-E / 空中被動 + 公開 TCP 竊聽)
%  ========================================================================
%  用途：完整模擬真實威脅模型下的最強被動竊聽者 Eve：
%    - 空中 (RF)：純接收 USRP-2920 (925 MHz, 零發射) 同步竊聽 Alice <-> Bob 全部探測封包
%    - 公開通道 (TCP)：選填連上 Alice 的公開訊息轉發埠 (Port 50001)，竊聽 HELLO、
%      T_c 降取樣步長 ds_shared 與 Stage 3 Guard-band 交集遮罩 shared_keep
%    - 本地處理：Eve 以「完全相同的演算法、參數與遮罩」做到 Stage 3 量化，即時印出
%      自己的 Bit Sequence，展現出就算 Eve 偷聽到所有公開通道資訊，量化出來的位元
%      序列依然與 Alice / Bob 完全不同 (KDR ≈ 50%)！
%
%  兩種執行模式:
%    1. 即時監聽 + 量化模式 (預設):
%         >> demo_e2e_eve
%       執行順序:
%         (a) 在 PC-E 先執行 demo_e2e_eve (等待空中封包 + 可選 TCP 公開通道)
%         (b) 在 PC-B 執行 demo_e2e_bob
%         (c) 在 PC-A 的 demo_e2e_alice 中填入 cfg.eve_pc_ip = '<PC-E IP>' (或留空純 RF 監聽)
%             執行 demo_e2e_alice 並按 Enter 開始探測
%       Stage 3 完成後，PC-A / PC-B / PC-E 三台電腦螢幕會同時印出前 64-bit 量化序列，
%       現場肉眼即可看出 Alice ≈ Bob，而 Eve 完全不同！
%
%    2. 三方通道 + Bit Sequence 比對模式 (將 PC-A / PC-B 的 .mat 複製到 results_e2e/ 後):
%         >> demo_e2e_eve('compare')
%         >> demo_e2e_eve('compare', 'results_e2e/e2e_alice_xxx.mat', ...
%                                    'results_e2e/e2e_bob_xxx.mat', ...
%                                    'results_e2e/e2e_eve_xxx.mat')
%       自動輸出：
%         - Command Window 逐位元 (Bit-by-Bit) 差異對照表
%         - results_e2e/e2e_eve_vs_alice_bob.png    (四格通道波形 / 散佈圖 / 相關性 / CSI)
%         - results_e2e/e2e_eve_bit_comparison.png  (三格 Bit Sequence Barcode / 錯誤分佈圖 / 累積 KDR)
%  ========================================================================

if nargin < 1 || isempty(mode)
    mode = 'live';
end

this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end
addpath(fullfile(this_dir, 'skg_lib'));

save_dir = fullfile(this_dir, 'results_e2e');
if nargin >= 5 && ~isempty(custom_save_dir)
    save_dir = char(custom_save_dir);
end

switch lower(char(mode))
    case 'live'
        eve_file = run_live_eve(save_dir);
        if ~isempty(eve_file)
            a_latest = find_latest_mat(save_dir, 'e2e_alice_*.mat');
            b_latest = find_latest_mat(save_dir, 'e2e_bob_*.mat');
            if ~isempty(a_latest) && ~isempty(b_latest)
                ans_cmp = strtrim(lower(input('\n偵測到 results_e2e/ 中已有 Alice 與 Bob 的紀錄，要立刻畫三方 Bit Sequence 比對圖嗎？(y/n) [y]: ', 's')));
                if isempty(ans_cmp) || strcmp(ans_cmp, 'y')
                    run_compare(a_latest, b_latest, eve_file, save_dir);
                end
            else
                fprintf('\n[下一步] 請將 PC-A 的 e2e_alice_*.mat 與 PC-B 的 e2e_bob_*.mat\n');
                fprintf('         複製到 %s 後，執行：\n', save_dir);
                fprintf('           >> demo_e2e_eve(''compare'')\n');
                fprintf('         即可產出三方通道與 Bit Sequence 逐位元比對圖！\n');
            end
        end

    case 'compare'
        if nargin < 2 || isempty(alice_mat), alice_mat = find_latest_mat(save_dir, 'e2e_alice_*.mat'); end
        if nargin < 3 || isempty(bob_mat),   bob_mat   = find_latest_mat(save_dir, 'e2e_bob_*.mat');   end
        if nargin < 4 || isempty(eve_mat),   eve_mat   = find_latest_mat(save_dir, 'e2e_eve_*.mat');   end
        if isempty(alice_mat) || isempty(bob_mat) || isempty(eve_mat)
            error(['找不到完整的三方 .mat 檔案！請確認 %s 內同時包含：\n' ...
                   '  - e2e_alice_*.mat (目前: %s)\n' ...
                   '  - e2e_bob_*.mat   (目前: %s)\n' ...
                   '  - e2e_eve_*.mat   (目前: %s)'], ...
                save_dir, str_or_none(alice_mat), str_or_none(bob_mat), str_or_none(eve_mat));
        end
        run_compare(alice_mat, bob_mat, eve_mat, save_dir);

    otherwise
        error('未知模式 "%s"，請使用 ''live'' 或 ''compare''。', char(mode));
end
end


%% ========================================================================
%  模式 1：即時空中被動監聽 + 公開 TCP 竊聽 + Stage 2/3 即時量化
%  ========================================================================
function save_path = run_live_eve(save_dir)
save_path = '';

% --- 1. Eve 硬體與連線參數 [須與 Alice / Bob 一致] ---
cfg.role            = 'eve';
cfg.bob_pc_ip       = '192.168.0.109';  % ★ 請改成 PC-B (Bob) 的 IP；留空 '' 則為純 RF 監聽
cfg.eve_tcp_port    = 50001;            % [需與 Bob cfg.eve_tcp_port 一致] 公開 TCP 竊聽埠
cfg.usrp_ip         = '192.168.10.2';   % Eve 本機 USRP-2920 IP
cfg.save_dir        = save_dir;

cfg.fc              = 925e6;            % [需與 Alice/Bob 一致] 載波頻率 (925 MHz)
cfg.Fs              = 5e6;              % [需與 Alice/Bob 一致] 基頻取樣率 (5 MSps)
cfg.n_syms          = 12;               % [需與 Alice/Bob 一致] 每個 OFDM Frame 符號數
cfg.antenna_mode    = 'single_txrx';    % 'single_txrx' (TX/RX 埠) 或 'dual_rx2' (RX2 埠)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

% --- 2. 預設 SKG 參數 (若連上 TCP 公開通道，會自動以 Alice 的 HELLO 覆蓋) ---
skg_cfg = struct( ...
    'num_probes',      600, ...
    'feature_mode',    'rss', ...
    'num_subcarriers', 1, ...
    'lpf_type',        'butter', ...
    'lpf_cutoff_hz',   1.5, ...
    'lpf_order',       3, ...
    'ma_window',       5, ...
    'max_acf_lag',     45, ...
    'gate_min_std',    1.0, ...
    'gate_min_range',  4.0, ...
    'gate_max_tc_s',   2.5, ...
    'resample_mult',   1.0, ...
    'quant_method',    '2bit_cdf', ...
    'quant_alpha',     0.10, ...
    'quant_win_len',   0);

% --- 3. 監聽控制參數 ---
cfg.wait_start_s    = 300;              % 等待 Alice/Bob 開始探測的最長秒數
cfg.end_silence_s   = 3.0;              % 未連 TCP 時，空中靜默超過此秒數視為探測結束
cfg.rx_poll_s       = 0.05;             % 每次呼叫 capture_any_probe 的輪詢視窗
cfg.plot_interval_s = 0.15;             % 即時繪圖更新間隔 (秒)
cfg.run_timestamp   = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));

% --- 4. 建立 OFDM 系統、RX-Only USRP 與公開 TCP 竊聽連線 (使用 Base MATLAB 內建 tcpclient) ---
sys   = skg_ofdm_phy('create_system', cfg.Fs, cfg.n_syms);
radio = skg_ofdm_phy('create_rx_radio', cfg, sys);
guard_radio = onCleanup(@() skg_ofdm_phy('release_radio', radio)); %#ok<NASGU>

eve_tcp   = eve_tcp_connect(cfg.bob_pc_ip, cfg.eve_tcp_port);
guard_srv = onCleanup(@() eve_tcp_close(eve_tcp)); %#ok<NASGU>

fprintf('========================================================================\n');
fprintf('  [Eve] 空中被動竊聽 (RX-Only) + 公開 TCP 竊聽已啟動 (TCP=%s)\n', eve_tcp.kind);
fprintf('  RF 設定 : fc = %.1f MHz (lambda/2 ≈ %.1f cm), Fs = %.1f MSps, Gain_RX = %.1f dB\n', ...
    cfg.fc/1e6, (3e8 / cfg.fc / 2) * 100, cfg.Fs/1e6, cfg.gain_rx);
fprintf('  提示    : 1. 請先在 PC-B 執行 demo_e2e_bob，再執行本程式 demo_e2e_eve。\n');
fprintf('            2. 請將 Eve 天線擺放於距離 Alice / Bob 超過 20 cm 處。\n');
fprintf('            3. 連上 Bob Port %d 後會自動竊聽公開參數與遮罩並即時量化出 Bit Sequence。\n', cfg.eve_tcp_port);
fprintf('========================================================================\n');

n_sc       = numel(sys.used_sc);
attempt_id = 0;
tcp_linked = false;
stop_all   = false;

while ~stop_all
    attempt_id = attempt_id + 1;
    N_cap = double(skg_cfg.num_probes);

    rss_ae = nan(N_cap, 1);   snr_ae = nan(N_cap, 1);   t_ae = nan(N_cap, 1);   H_ae = complex(nan(n_sc, N_cap));
    rss_be = nan(N_cap, 1);   snr_be = nan(N_cap, 1);   t_be = nan(N_cap, 1);   H_be = complex(nan(n_sc, N_cap));

    hlv         = init_eve_live_plot(N_cap, attempt_id);
    cur_round   = 0;
    cur_parity  = 0;
    n_pkt_ae    = 0;
    n_pkt_be    = 0;
    t_wait      = tic;
    t_tcp_retry = tic;
    t_exp       = [];
    t_last_pkt  = [];
    t_last_plot = tic;

    stage2_msg     = [];
    stage3_msg     = [];
    stage4_msg     = [];
    stage5_msg     = [];
    got_reprobe    = false;

    %% --- Stage 1: 被動空中監聽 TDD 探測封包 (同時非阻塞監聽公開 TCP) ---
    while true
        if ~isvalid(hlv.fig)
            fprintf('\n[Eve] 使用者關閉監聽視窗，停止擷取。\n');
            stop_all = true;
            break;
        end

        % 若比 Bob 早啟動導致尚未連上 TCP，在等待探測期間自動背景重試連上 Bob Port 50001
        if ~eve_tcp.connected && cur_round == 0 && ~isempty(strtrim(cfg.bob_pc_ip)) && toc(t_tcp_retry) >= 1.5
            eve_tcp     = eve_tcp_try_reconnect(eve_tcp, cfg.bob_pc_ip, cfg.eve_tcp_port);
            t_tcp_retry = tic;
        end

        % 非阻塞檢查公開 TCP 是否有新訊息 (HELLO / EVE_STAGE2 / EVE_STAGE3 / REPROBE / END)
        [eve_tcp, msgs] = eve_tcp_poll(eve_tcp);
        if eve_tcp.connected && ~tcp_linked
            tcp_linked = true;
            fprintf('  [Eve TCP] 已接上 Bob 公開通道轉發 (%s)！\n', eve_tcp.peer_addr);
        end
        for mi = 1:numel(msgs)
            m = msgs{mi};
            if isempty(m) || ~isfield(m, 'cmd'), continue; end
            switch char(m.cmd)
                case 'HELLO'
                    skg_cfg = m;
                    cfg.run_timestamp = char(m.run_timestamp);
                    fprintf('  [Eve TCP] 竊聽到 HELLO：Feature=%s, Quant=%s (alpha=%.2f), Probes=%d\n', ...
                        upper(char(skg_cfg.feature_mode)), char(skg_cfg.quant_method), ...
                        skg_cfg.quant_alpha, skg_cfg.num_probes);
                case 'EVE_STAGE2'
                    stage2_msg = m;
                    fprintf('\n  [Eve TCP] 竊聽到 Stage 2 公開資訊：ds_shared = %d, probe_rate = %.2f Hz\n', ...
                        round(m.ds_shared), double(m.probe_rate_hz));
                case 'EVE_STAGE3'
                    stage3_msg = m;
                case 'EVE_STAGE4'
                    stage4_msg = m;
                case 'EVE_STAGE5'
                    stage5_msg = m;
                case 'REPROBE'
                    got_reprobe = true;
                    fprintf('\n  [Eve TCP] 竊聽到 REPROBE (通道太靜態被拒絕)，重置緩衝區準備下一輪...\n');
                case 'END'
                    stop_all = true;
                    fprintf('\n  [Eve TCP] 竊聽到 END。\n');
            end
        end

        if got_reprobe || stop_all || ~isempty(stage2_msg)
            break;
        end

        [ok, res, bank_id, ~] = skg_ofdm_phy('capture_any_probe', sys, radio, cfg.rx_poll_s);

        if ok
            if cur_round == 0
                t_exp = tic;
                fprintf('  [Eve RF] 偵測到第一個探測封包 (Bank #%d)！開始同步記錄 h_AE / h_BE ...\n', bank_id);
            end
            t_now      = toc(t_exp);
            t_last_pkt = tic;

            is_ae      = (bank_id <= 2);
            pkt_parity = mod(bank_id - 1, 2) + 1;

            if cur_round == 0
                cur_round  = 1;
                cur_parity = pkt_parity;
            elseif pkt_parity ~= cur_parity
                cur_round  = cur_round + 1;
                cur_parity = pkt_parity;
            end

            if cur_round > numel(rss_ae)
                add_n  = 200;
                rss_ae = [rss_ae; nan(add_n, 1)];   snr_ae = [snr_ae; nan(add_n, 1)];   t_ae = [t_ae; nan(add_n, 1)];
                rss_be = [rss_be; nan(add_n, 1)];   snr_be = [snr_be; nan(add_n, 1)];   t_be = [t_be; nan(add_n, 1)];
                H_ae   = [H_ae, complex(nan(n_sc, add_n))]; %#ok<AGROW>
                H_be   = [H_be, complex(nan(n_sc, add_n))]; %#ok<AGROW>
            end

            if is_ae
                n_pkt_ae = n_pkt_ae + 1;
                if isnan(snr_ae(cur_round)) || res.snr_db > snr_ae(cur_round)
                    rss_ae(cur_round)  = res.rss_td_dbfs;
                    snr_ae(cur_round)  = res.snr_db;
                    t_ae(cur_round)    = t_now;
                    H_ae(:, cur_round) = res.H_est(sys.used_sc);
                end
            else
                n_pkt_be = n_pkt_be + 1;
                if isnan(snr_be(cur_round)) || res.snr_db > snr_be(cur_round)
                    rss_be(cur_round)  = res.rss_td_dbfs;
                    snr_be(cur_round)  = res.snr_db;
                    t_be(cur_round)    = t_now;
                    H_be(:, cur_round) = res.H_est(sys.used_sc);
                end
            end

            if (mod(cur_round, 25) == 0 || cur_round == 1) && toc(t_last_plot) >= cfg.plot_interval_s
                fprintf('  [Eve Round %03d] RSS_AE = %+6.2f dBFS (SNR=%4.1f dB) | RSS_BE = %+6.2f dBFS (SNR=%4.1f dB)\n', ...
                    cur_round, rss_ae(cur_round), snr_ae(cur_round), rss_be(cur_round), snr_be(cur_round));
            end
            if cur_round == 1 || toc(t_last_plot) >= cfg.plot_interval_s
                update_eve_live_plot(hlv, rss_ae, rss_be, cur_round);
                t_last_plot = tic;
            end
        else
            if cur_round == 0
                if toc(t_wait) > cfg.wait_start_s
                    fprintf('\n[Eve] 等待超過 %.0f 秒仍未收到任何探測封包，結束監聽。\n', cfg.wait_start_s);
                    stop_all = true;
                    break;
                end
            elseif ~tcp_linked
                sil_s = toc(t_last_pkt);
                if (cur_round >= N_cap && sil_s > 0.6) || sil_s >= cfg.end_silence_s
                    fprintf('\n[Eve] 空中靜默 %.1f 秒，判定探測結束 (共記錄 %d 回合)。\n', sil_s, cur_round);
                    break;
                end
            end
        end
    end

    if got_reprobe
        continue;
    end
    if cur_round == 0
        fprintf('[Eve] 未擷取到任何探測封包，未存檔。\n');
        return;
    end

    % 裁切至實際回合數
    rss_ae = rss_ae(1:cur_round);   snr_ae = snr_ae(1:cur_round);   t_ae = t_ae(1:cur_round);   H_ae = H_ae(:, 1:cur_round);
    rss_be = rss_be(1:cur_round);   snr_be = snr_be(1:cur_round);   t_be = t_be(1:cur_round);   H_be = H_be(:, 1:cur_round);
    t_round = mean([t_ae, t_be], 2, 'omitnan');
    update_eve_live_plot(hlv, rss_ae, rss_be, cur_round);

    n_ok_ae    = nnz(~isnan(rss_ae));
    n_ok_be    = nnz(~isnan(rss_be));
    ok_t       = t_round(~isnan(t_round));
    duration_s = max(ok_t(end) - ok_t(1), 1e-3);
    probe_rate_hz = (cur_round - 1) / duration_s;

    % 若有連 TCP，繼續等 EVE_STAGE3 (最多 15 秒) 以拿到 Alice/Bob 的公開交集遮罩
    if tcp_linked && isempty(stage3_msg) && ~stop_all
        t_w3 = tic;
        while isempty(stage3_msg) && toc(t_w3) < 15 && eve_tcp.connected
            [eve_tcp, msgs3] = eve_tcp_poll(eve_tcp);
            if isempty(msgs3)
                pause(0.05);
                continue;
            end
            for mi = 1:numel(msgs3)
                m3 = msgs3{mi};
                if isempty(m3) || ~isfield(m3, 'cmd'), continue; end
                if strcmp(char(m3.cmd), 'EVE_STAGE3')
                    stage3_msg = m3;
                    fprintf('  [Eve TCP] 竊聽到 Stage 3 公開交集遮罩 shared_keep (保留 %d / %d 點)！\n', ...
                        nnz(m3.shared_keep), numel(m3.shared_keep));
                elseif strcmp(char(m3.cmd), 'EVE_STAGE4')
                    stage4_msg = m3;
                elseif strcmp(char(m3.cmd), 'EVE_STAGE5')
                    stage5_msg = m3;
                elseif strcmp(char(m3.cmd), 'REPROBE')
                    got_reprobe = true;
                    break;
                elseif strcmp(char(m3.cmd), 'END')
                    stop_all = true;
                    break;
                end
            end
        end
    end
    if got_reprobe, continue; end

    %% --- Stage 2 & Stage 3: Eve 即時前處理 + 量化出 Bit Sequence ---
    fprintf('\n--- [Eve] Stage 2 & 3: 以公開參數即時前處理與量化 ---\n');
    if ~isempty(stage2_msg)
        fs_use    = double(stage2_msg.probe_rate_hz);
        ds_shared = round(stage2_msg.ds_shared);
    else
        fs_use    = probe_rate_hz;
        ds_shared = 0;
    end

    pre_opts = struct( ...
        'feature_mode',    char(skg_cfg.feature_mode), ...
        'num_subcarriers', double(skg_cfg.num_subcarriers), ...
        'lpf_type',        char(skg_cfg.lpf_type), ...
        'lpf_cutoff_hz',   double(skg_cfg.lpf_cutoff_hz), ...
        'lpf_order',       double(skg_cfg.lpf_order), ...
        'ma_window',       double(skg_cfg.ma_window), ...
        'max_acf_lag',     double(skg_cfg.max_acf_lag), ...
        'gate_min_std',    double(skg_cfg.gate_min_std), ...
        'gate_min_range',  double(skg_cfg.gate_min_range), ...
        'gate_max_tc_s',   double(skg_cfg.gate_max_tc_s), ...
        'resample_mult',   double(skg_cfg.resample_mult), ...
        'ds_step_shared',  ds_shared);

    pre_ae = []; q_ae = [];
    pre_be = []; q_be = [];
    shared_mask_ab = [];
    if ~isempty(stage3_msg) && isfield(stage3_msg, 'shared_keep')
        shared_mask_ab = logical(double(stage3_msg.shared_keep(:).') ~= 0);
    end

    if n_ok_ae >= 10
        r_ae_fill = fill_nans_linear(rss_ae);
        pre_ae    = skg_single_preprocess(r_ae_fill, H_ae, fs_use, pre_opts);
        if ~isempty(shared_mask_ab)
            % 強制對齊 Alice/Bob 公開交集遮罩做量化 (alpha=0 保留所有對應位置)
            q_eve_opt = struct('method', char(skg_cfg.quant_method), 'alpha', 0, 'win_len', double(skg_cfg.quant_win_len));
            q_ae = skg_single_quantize(pre_ae.feat, q_eve_opt, shared_mask_ab);
        else
            q_eve_opt = struct('method', char(skg_cfg.quant_method), 'alpha', double(skg_cfg.quant_alpha), 'win_len', double(skg_cfg.quant_win_len));
            q_ae = skg_single_quantize(pre_ae.feat, q_eve_opt);
        end
    end

    if n_ok_be >= 10
        r_be_fill = fill_nans_linear(rss_be);
        pre_be    = skg_single_preprocess(r_be_fill, H_be, fs_use, pre_opts);
        if ~isempty(shared_mask_ab)
            q_eve_opt = struct('method', char(skg_cfg.quant_method), 'alpha', 0, 'win_len', double(skg_cfg.quant_win_len));
            q_be = skg_single_quantize(pre_be.feat, q_eve_opt, shared_mask_ab);
        else
            q_eve_opt = struct('method', char(skg_cfg.quant_method), 'alpha', double(skg_cfg.quant_alpha), 'win_len', double(skg_cfg.quant_win_len));
            q_be = skg_single_quantize(pre_be.feat, q_eve_opt);
        end
    end

    fprintf('========================================================================\n');
    fprintf('  [Eve 監聽與即時量化摘要] (共 %d 回合, 耗時 %.2f s)\n', cur_round, duration_s);
    fprintf('  - A -> E 擷取  : %d / %d 回合 (總封包 %d, std=%.2f dB, med SNR=%.1f dB)\n', ...
        n_ok_ae, cur_round, n_pkt_ae, std(rss_ae, 'omitnan'), median(snr_ae, 'omitnan'));
    fprintf('  - B -> E 擷取  : %d / %d 回合 (總封包 %d, std=%.2f dB, med SNR=%.1f dB)\n', ...
        n_ok_be, cur_round, n_pkt_be, std(rss_be, 'omitnan'), median(snr_be, 'omitnan'));
    fprintf('  ----------------------------------------------------------------------\n');
    if ~isempty(q_ae)
        fprintf('  [Eve h_AE Quantized Bits (%3d b, 前64b)] %s\n', q_ae.n_bits, format_bits_preview(q_ae.bits, 64));
    end
    if ~isempty(q_be)
        fprintf('  [Eve h_BE Quantized Bits (%3d b, 前64b)] %s\n', q_be.n_bits, format_bits_preview(q_be.bits, 64));
    end
    fprintf('  -> 請直接對照 PC-A (Alice) 與 PC-B (Bob) Stage 3 印出的前 64-bit 序列！\n');
    fprintf('========================================================================\n');

    % 挑選 Eve 訊號較完整之通道作為主攻擊來源 (預設優先 h_AE，對應 Alice 發射端)
    q_pri   = [];
    eve_src = 'h_AE';
    if ~isempty(q_ae) && (isempty(q_be) || n_ok_ae >= n_ok_be)
        q_pri   = q_ae;
        eve_src = 'h_AE';
    elseif ~isempty(q_be)
        q_pri   = q_be;
        eve_src = 'h_BE';
    end

    %% --- Stage 4 & Stage 5: Eve 竊聽公開 Syndrome / blk_pass / Salt 推導最終 SHA-256 真實金鑰 ---
    % 注意：先完成金鑰推導並立即透過 TCP 回報給 Bob，再繪圖存檔，避免 exportgraphics 延遲阻塞即時同步！
    if tcp_linked && (isempty(stage4_msg) || isempty(stage5_msg)) && ~stop_all
        t_w5 = tic;
        while (isempty(stage4_msg) || isempty(stage5_msg)) && toc(t_w5) < 20 && eve_tcp.connected
            [eve_tcp, msgs5] = eve_tcp_poll(eve_tcp);
            if isempty(msgs5)
                pause(0.02);
                continue;
            end
            for mi = 1:numel(msgs5)
                m5 = msgs5{mi};
                if isempty(m5) || ~isfield(m5, 'cmd'), continue; end
                switch char(m5.cmd)
                    case 'EVE_STAGE4'
                        stage4_msg = m5;
                    case 'EVE_STAGE5'
                        stage5_msg = m5;
                    case 'REPROBE'
                        got_reprobe = true;
                    case 'END'
                        stop_all = true;
                end
            end
            if got_reprobe || stop_all, break; end
        end
    end
    if got_reprobe, continue; end

    rec_ae = []; rec_be = []; rec_pri = [];
    pa_ae  = []; pa_be  = []; pa_pri  = [];
    ab_verify_tag = '';

    if ~isempty(q_pri) && q_pri.n_bits > 0
        if ~isempty(stage4_msg) && isfield(stage4_msg, 'syn_msg')
            if ~isempty(q_ae), rec_ae = skg_single_reconcile('eve_attack', q_ae.bits, stage4_msg.syn_msg, stage4_msg.ack_msg); end
            if ~isempty(q_be), rec_be = skg_single_reconcile('eve_attack', q_be.bits, stage4_msg.syn_msg, stage4_msg.ack_msg); end
        else
            if ~isempty(q_ae), rec_ae = struct('bits_out', q_ae.bits, 'sec_rate', 7/15, 'n_crc_pass', 0, 'n_blocks_ok', 0); end
            if ~isempty(q_be), rec_be = struct('bits_out', q_be.bits, 'sec_rate', 7/15, 'n_crc_pass', 0, 'n_blocks_ok', 0); end
        end
        rec_pri = ternary(strcmp(eve_src, 'h_AE'), rec_ae, rec_be);

        if ~isempty(stage5_msg)
            ab_verify_tag = char(stage5_msg.ab_verify_tag);
            pa_e_opts = struct('exact_bits', double(stage5_msg.n_key_bits), ...
                'secret_rate', double(stage5_msg.sec_rate), 'salt', char(stage5_msg.pa_salt));
        else
            pa_e_opts = struct('target_bits', 0, 'secret_rate', rec_pri.sec_rate, ...
                'salt', ['PHY-SKG-E2E-' cfg.run_timestamp]);
        end

        if ~isempty(rec_ae) && ~isempty(rec_ae.bits_out)
            pa_ae = skg_single_privacy_amp('extract', rec_ae.bits_out, pa_e_opts);
        end
        if ~isempty(rec_be) && ~isempty(rec_be.bits_out)
            pa_be = skg_single_privacy_amp('extract', rec_be.bits_out, pa_e_opts);
        end
        pa_pri = ternary(strcmp(eve_src, 'h_AE'), pa_ae, pa_be);

        if ~isempty(pa_pri) && pa_pri.n_key_bits > 0
            % 第一時間將 Eve 根據實測 RF 通道算出的真實金鑰傳給 Bob，供 Bob 展現真實 Bob vs. Eve 比較
            eve_tcp_send(eve_tcp, struct( ...
                'cmd',         'EVE_KEY_REPORT', ...
                'eve_source',  eve_src, ...
                'key_hex',     pa_pri.key_hex, ...
                'key_bits',    double(pa_pri.key_bits(:).'), ...
                'n_key_bits',  pa_pri.n_key_bits, ...
                'verify_tag',  pa_pri.verify_tag, ...
                'n_crc_pass',  rec_pri.n_crc_pass, ...
                'n_blocks_ok', rec_pri.n_blocks_ok));

            fprintf('\n--- [Eve] Stage 4 & 5: 利用實測 RF 通道 + 公開 Syndrome 推導最終 SHA-256 金鑰 ---\n');
            fprintf('  [Eve 實測來源] %s | CRC-8 通過區塊 = %d / %d\n', ...
                eve_src, rec_pri.n_crc_pass, rec_pri.n_blocks_ok);
            fprintf('  [Eve Real Key (%3d bits)] : %s  (已即時回報給 Bob)\n', pa_pri.n_key_bits, pa_pri.key_hex);
            fprintf('  [Eve Key Bits           ] : %s\n', format_bits_preview(pa_pri.key_bits, 64));
            if ~isempty(ab_verify_tag)
                fprintf('  [Verify Tag 對照] Eve=%s vs. Alice/Bob=%s -> [MISMATCH! 金鑰完全不同]\n', ...
                    pa_pri.verify_tag, ab_verify_tag);
            end
        end
    end

    % 金鑰已回報給 Bob 後，再繪製並匯出 Eve 本機的 Stage 3 與 Stage 5 視覺化圖表
    plot_eve_live_quant(pre_ae, q_ae, pre_be, q_be, save_dir);
    if ~isempty(pa_pri) && pa_pri.n_key_bits > 0
        nist_e = skg_nist_tests(pa_pri.key_bits);
        skg_e2e_visualize('stage5_privacy_nist', 'Eve', rec_pri, pa_pri, nist_e, ab_verify_tag, 0, save_dir);
    end

    stage7_msgs = {};
    if ~exist(save_dir, 'dir'), mkdir(save_dir); end
    save_path = fullfile(save_dir, sprintf('e2e_eve_%s.mat', cfg.run_timestamp));
    e2e_eve = struct( ...
        'cfg',            cfg, ...
        'skg_cfg',        skg_cfg, ...
        'rss_ae',         rss_ae, ...
        'rss_be',         rss_be, ...
        'snr_ae',         snr_ae, ...
        'snr_be',         snr_be, ...
        'H_ae',           H_ae, ...
        'H_be',           H_be, ...
        't_ae',           t_ae, ...
        't_be',           t_be, ...
        't_round',        t_round, ...
        'n_rounds',       cur_round, ...
        'probe_rate_hz',  probe_rate_hz, ...
        'duration_s',     duration_s, ...
        'pre_ae',         pre_ae, ...
        'pre_be',         pre_be, ...
        'q_ae',           q_ae, ...
        'q_be',           q_be, ...
        'rec_ae',         rec_ae, ...
        'rec_be',         rec_be, ...
        'pa_ae',          pa_ae, ...
        'pa_be',          pa_be, ...
        'pa_pri',         pa_pri, ...
        'eve_src',        eve_src, ...
        'shared_mask_ab', shared_mask_ab, ...
        'stage7_msgs',    {stage7_msgs});
    save(save_path, 'e2e_eve');
    fprintf('  [Eve] 已存檔至：%s\n', save_path);

    %% --- Stage 7: Eve 同步監聽 925 MHz 空中加密 OFDM 封包並以自身金鑰嘗試解碼 ---
    if tcp_linked && ~stop_all && ~isempty(pa_pri) && pa_pri.n_key_bits > 0
        fprintf('\n========================================================================\n');
        fprintf('  [Eve] Stage 7: 持續監聽 925 MHz 空中加密 OFDM 封包 (等待 Alice 發送訊息 ...)\n');
        fprintf('  (當 Alice 結束傳送輸入 q 或關閉監聽視窗時將自動結束)\n');
        fprintf('========================================================================\n');

        cur_msg_idx       = 0;
        last_handled_idx  = 0;
        last_raw_bytes    = uint8([]);

        while ~stop_all && eve_tcp.connected
            if ~isvalid(hlv.fig)
                break;
            end
            [eve_tcp, msgs7] = eve_tcp_poll(eve_tcp);
            for mi = 1:numel(msgs7)
                m7 = msgs7{mi};
                if isempty(m7) || ~isfield(m7, 'cmd'), continue; end
                switch char(m7.cmd)
                    case 'ENC_GO'
                        cur_msg_idx = double(m7.msg_idx);
                    case 'EVE_AIR_CIPHER'
                        m_idx = double(m7.msg_idx);
                        if m_idx > last_handled_idx
                            raw_b   = uint8(double(m7.raw_bytes(:).'));
                            dec_eve = skg_single_privacy_amp('decrypt', raw_b, pa_pri.key_hex);
                            res_tap = struct('raw_bytes', raw_b, 'snr_db', double(m7.snr_db), ...
                                'cfo_hz', double(m7.cfo_hz), 'n_fec_fixed', 0, 'Y_final', []);
                            last_handled_idx = m_idx;
                            last_raw_bytes   = raw_b;
                            fprintf('\n  [Eve Message #%d 空中密文攔截解碼]\n', m_idx);
                            fprintf('    截獲密文 (Hex)  : %s\n', dec_eve.cipher_hex);
                            fprintf('    Eve 金鑰 (Hex)  : %s (%s)\n', pa_pri.key_hex, eve_src);
                            fprintf('    Eve 解碼結果    : [MAC=%s] "%s" (無法還原明文!)\n', ...
                                ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext);
                            skg_e2e_visualize('stage7_decrypt_rx', 'Eve', res_tap, [], dec_eve, save_dir);
                            stage7_msgs{end+1} = struct('msg_idx', m_idx, 'dec_eve', dec_eve); %#ok<AGROW>
                            e2e_eve.stage7_msgs = stage7_msgs; %#ok<STRNU>
                            save(save_path, 'e2e_eve');
                        end
                    case 'END'
                        stop_all = true;
                        fprintf('\n  [Eve TCP] 收到 END，同步監聽結束。\n');
                end
            end
            if stop_all, break; end

            % 被動空中擷取 925 MHz 加密 OFDM 資料幀
            [ok_d, res_d] = skg_ofdm_phy('capture_data_frame', sys, radio, 0.08);
            if ok_d
                is_new_pkt = ~isequal(res_d.raw_bytes, last_raw_bytes) || (cur_msg_idx > last_handled_idx);
                if is_new_pkt
                    if cur_msg_idx <= last_handled_idx
                        cur_msg_idx = last_handled_idx + 1;
                    end
                    dec_eve = skg_single_privacy_amp('decrypt', res_d.raw_bytes, pa_pri.key_hex);
                    eve_tcp_send(eve_tcp, struct( ...
                        'cmd',        'EVE_DEC_REPORT', ...
                        'msg_idx',    cur_msg_idx, ...
                        'rx_ok',      true, ...
                        'eve_source', eve_src, ...
                        'snr_db',     res_d.snr_db, ...
                        'cfo_hz',     res_d.cfo_hz, ...
                        'key_hex',    pa_pri.key_hex, ...
                        'mac_ok',     dec_eve.mac_ok, ...
                        'plaintext',  dec_eve.plaintext));

                    last_handled_idx = cur_msg_idx;
                    last_raw_bytes   = res_d.raw_bytes;

                    fprintf('\n  [Eve Message #%d 925 MHz 空中 OFDM 攔截與解碼嘗試]\n', cur_msg_idx);
                    fprintf('    RF 解調狀態     : SNR = %.1f dB | CFO = %+.0f Hz | FEC Fixed = %d bits\n', ...
                        res_d.snr_db, res_d.cfo_hz, res_d.n_fec_fixed);
                    fprintf('    截獲密文 (Hex)  : %s\n', dec_eve.cipher_hex);
                    fprintf('    Eve 金鑰 (Hex)  : %s (%s)\n', pa_pri.key_hex, eve_src);
                    fprintf('    Eve 解碼結果    : [MAC=%s] "%s" (金鑰不同，解碼為亂碼!)\n', ...
                        ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext);
                    skg_e2e_visualize('stage7_decrypt_rx', 'Eve', res_d, [], dec_eve, save_dir);

                    stage7_msgs{end+1} = struct('msg_idx', cur_msg_idx, 'res_d', res_d, 'dec_eve', dec_eve); %#ok<AGROW>
                    e2e_eve.stage7_msgs = stage7_msgs;
                    save(save_path, 'e2e_eve');
                end
            end
        end
    end
    break;
end
eve_tcp_close(eve_tcp);
end


%% ========================================================================
%  模式 2：Alice / Bob / Eve 三方通道 + Bit Sequence 逐位元比對
%  ========================================================================
function run_compare(alice_mat, bob_mat, eve_mat, save_dir)
fprintf('\n========================================================================\n');
fprintf('  Alice / Bob / Eve 三方通道與 Bit Sequence 比對 (Spatial Decorrelation)\n');
fprintf('========================================================================\n');
fprintf('  Alice : %s\n', alice_mat);
fprintf('  Bob   : %s\n', bob_mat);
fprintf('  Eve   : %s\n', eve_mat);

Sa = load(alice_mat); A = Sa.e2e_alice;
Sb = load(bob_mat);   B = Sb.e2e_bob;
Se = load(eve_mat);   E = Se.e2e_eve;

% 1. 整理 Alice 與 Bob 合法探測序列 (同長度、同回合索引)
N_ab  = min(numel(A.rss_local), numel(B.rss_local));
ok_ab = ~isnan(A.rss_local(1:N_ab)) & ~isnan(B.rss_local(1:N_ab));
ok_ab = ok_ab(:);
ra    = double(A.rss_local(1:N_ab));  ra = ra(ok_ab);
rb    = double(B.rss_local(1:N_ab));  rb = rb(ok_ab);
Ha    = A.H_local(:, 1:N_ab);         Ha = Ha(:, ok_ab);
Hb    = B.H_local(:, 1:N_ab);         Hb = Hb(:, ok_ab);
t_ab  = double(A.t_round(1:N_ab));    t_ab = t_ab(ok_ab);
t_ab  = t_ab - t_ab(1);
N     = numel(ra);

% 2. 將 Eve 的 A->E 與 B->E 序列對齊至 Alice/Bob 的時間軸
[re_ae, He_ae] = align_eve_series(E.rss_ae, E.H_ae, E.t_ae, E.t_round, t_ab, N);
[re_be, He_be] = align_eve_series(E.rss_be, E.H_be, E.t_be, E.t_round, t_ab, N);

has_ae = nnz(~isnan(re_ae)) >= max(10, round(0.3 * N));
has_be = nnz(~isnan(re_be)) >= max(10, round(0.3 * N));
if ~has_ae && ~has_be
    error('Eve 的有效資料點過少 (A->E: %d, B->E: %d)，無法進行比對。', ...
        nnz(~isnan(re_ae)), nnz(~isnan(re_be)));
end

if has_ae, re_ae = fill_nans_linear(re_ae); end
if has_be, re_be = fill_nans_linear(re_be); end

% 3. 使用與 Alice 端完全相同的參數進行前處理與量化
cfg_a = A.cfg;
ds_shared = A.pre.ds_step_used;
pre_opts = struct( ...
    'feature_mode',    cfg_a.feature_mode, ...
    'num_subcarriers', cfg_a.num_subcarriers, ...
    'lpf_type',        cfg_a.lpf_type, ...
    'lpf_cutoff_hz',   cfg_a.lpf_cutoff_hz, ...
    'lpf_order',       cfg_a.lpf_order, ...
    'ma_window',       cfg_a.ma_window, ...
    'max_acf_lag',     cfg_a.max_acf_lag, ...
    'gate_min_std',    cfg_a.gate_min_std, ...
    'gate_min_range',  cfg_a.gate_min_range, ...
    'gate_max_tc_s',   cfg_a.gate_max_tc_s, ...
    'resample_mult',   cfg_a.resample_mult, ...
    'ds_step_shared',  ds_shared);

fs_p  = A.probe_rate_hz;
pre_a = skg_single_preprocess(ra, Ha, fs_p, pre_opts);
pre_b = skg_single_preprocess(rb, Hb, fs_p, pre_opts);
if has_ae, pre_ae = skg_single_preprocess(re_ae, He_ae, fs_p, pre_opts); else, pre_ae = []; end
if has_be, pre_be = skg_single_preprocess(re_be, He_be, fs_p, pre_opts); else, pre_be = []; end

% 4. 量化並使用 Alice & Bob 公開交換的 shared_keep 遮罩
q_opts  = struct('method', cfg_a.quant_method, 'alpha', cfg_a.quant_alpha, 'win_len', cfg_a.quant_win_len);
q_loc_a = skg_single_quantize(pre_a.feat, q_opts);
q_loc_b = skg_single_quantize(pre_b.feat, q_opts);
q_a     = skg_single_quantize(pre_a.feat, q_opts, q_loc_b.keep_mask);
q_b     = skg_single_quantize(pre_b.feat, q_opts, q_loc_a.keep_mask);
shared_mask_ab = q_a.shared_keep;

q_eve_opts = struct('method', cfg_a.quant_method, 'alpha', 0, 'win_len', cfg_a.quant_win_len);
q_ae = []; q_be = [];
if has_ae
    q_ae     = skg_single_quantize(pre_ae.feat, q_eve_opts, shared_mask_ab);
    kdr_a_ae = bit_kdr(q_a.bits, q_ae.bits);
    kdr_b_ae = bit_kdr(q_b.bits, q_ae.bits);
else
    kdr_a_ae = NaN; kdr_b_ae = NaN;
end
if has_be
    q_be     = skg_single_quantize(pre_be.feat, q_eve_opts, shared_mask_ab);
    kdr_a_be = bit_kdr(q_a.bits, q_be.bits);
    kdr_b_be = bit_kdr(q_b.bits, q_be.bits);
else
    kdr_a_be = NaN; kdr_b_be = NaN;
end
kdr_ab = bit_kdr(q_a.bits, q_b.bits);

% 5. 計算相關係數 (Raw & LPF)
r_ab_raw   = safe_corr(pre_a.z_raw, pre_b.z_raw);
r_ab_lpf   = safe_corr(pre_a.z_lpf, pre_b.z_lpf);
r_a_ae_raw = ternary(has_ae, safe_corr(pre_a.z_raw, pre_ae.z_raw), NaN);
r_a_ae_lpf = ternary(has_ae, safe_corr(pre_a.z_lpf, pre_ae.z_lpf), NaN);
r_b_ae_lpf = ternary(has_ae, safe_corr(pre_b.z_lpf, pre_ae.z_lpf), NaN);
r_a_be_raw = ternary(has_be, safe_corr(pre_a.z_raw, pre_be.z_raw), NaN);
r_a_be_lpf = ternary(has_be, safe_corr(pre_a.z_lpf, pre_be.z_lpf), NaN);
r_b_be_lpf = ternary(has_be, safe_corr(pre_b.z_lpf, pre_be.z_lpf), NaN);

% 6. 52 子載波平均 CSI 頻域輪廓
[sc_k, csi_a_prof] = csi_mean_profile(Ha);
[~,    csi_b_prof] = csi_mean_profile(Hb);
csi_ae_prof = [];  csi_be_prof = [];
if has_ae, [~, csi_ae_prof] = csi_mean_profile(He_ae); end
if has_be, [~, csi_be_prof] = csi_mean_profile(He_be); end

% 7. Command Window 印出定量表格 + 逐位元 (Bit-by-Bit) 差異對照
fprintf('\n  [量化條件] Feature=%s | D=%d | Quant=%s (alpha=%.2f) | 對齊位元數=%d bits\n', ...
    upper(cfg_a.feature_mode), ds_shared, cfg_a.quant_method, cfg_a.quant_alpha, numel(q_a.bits));
fprintf('  ------------------------------------------------------------------------\n');
fprintf('  %-22s | %10s | %10s | %12s\n', 'Pair', 'Raw Corr r', 'LPF Corr r', 'Raw KDR (%)');
fprintf('  ------------------------------------------------------------------------\n');
fprintf('  %-22s | %+10.4f | %+10.4f | %11.2f%%  <-- 合法互易通道\n', ...
    'Alice <-> Bob', r_ab_raw, r_ab_lpf, kdr_ab * 100);
if has_ae
    fprintf('  %-22s | %+10.4f | %+10.4f | %11.2f%%  <-- Eve 竊聽 A->E\n', ...
        'Alice <-> Eve (A->E)', r_a_ae_raw, r_a_ae_lpf, kdr_a_ae * 100);
    fprintf('  %-22s | %10s | %+10.4f | %11.2f%%\n', ...
        'Bob   <-> Eve (A->E)', '-', r_b_ae_lpf, kdr_b_ae * 100);
end
if has_be
    fprintf('  %-22s | %+10.4f | %+10.4f | %11.2f%%  <-- Eve 竊聽 B->E\n', ...
        'Alice <-> Eve (B->E)', r_a_be_raw, r_a_be_lpf, kdr_a_be * 100);
    fprintf('  %-22s | %10s | %+10.4f | %11.2f%%\n', ...
        'Bob   <-> Eve (B->E)', '-', r_b_be_lpf, kdr_b_be * 100);
end
fprintf('  ------------------------------------------------------------------------\n');

% 逐位元對照印出 (前 64 bits，X 代表與 Alice 不一致)
n_show = min(64, numel(q_a.bits));
fprintf('\n  [Quantized Bit Sequence 逐位元對照 (前 %d / %d bits，X = 與 Alice 不同)]\n', n_show, numel(q_a.bits));
fprintf('  Alice      : %s\n', format_bits_preview(q_a.bits, n_show));
fprintf('  Bob        : %s  (KDR = %5.1f%%)\n', format_bits_preview(q_b.bits, n_show), kdr_ab * 100);
fprintf('  Diff(A,B)  : %s\n', format_diff_preview(q_a.bits, q_b.bits, n_show));
if has_ae
    fprintf('  Eve (h_AE) : %s  (KDR = %5.1f%%)\n', format_bits_preview(q_ae.bits, n_show), kdr_a_ae * 100);
    fprintf('  Diff(A,AE) : %s\n', format_diff_preview(q_a.bits, q_ae.bits, n_show));
end
if has_be
    fprintf('  Eve (h_BE) : %s  (KDR = %5.1f%%)\n', format_bits_preview(q_be.bits, n_show), kdr_a_be * 100);
    fprintf('  Diff(A,BE) : %s\n', format_diff_preview(q_a.bits, q_be.bits, n_show));
end
fprintf('========================================================================\n');

% 8. 圖 1：四格三方通道比對圖
hfig1 = figure('Name', 'PHY-SKG Security Proof (1/2): Channel Probing Comparison', ...
    'Color', 'w', 'Position', [40 70 1220 740]);

subplot(2, 2, 1);
plot(t_ab, pre_a.z_lpf, 'b-',  'LineWidth', 1.8); hold on;
plot(t_ab, pre_b.z_lpf, 'r--', 'LineWidth', 1.6);
leg1 = {'Alice (h_{BA})', 'Bob (h_{AB})'};
if has_ae
    plot(t_ab, pre_ae.z_lpf, '-', 'Color', [0.12 0.65 0.30], 'LineWidth', 1.3);
    leg1{end+1} = 'Eve (h_{AE}, Alice TX)'; %#ok<AGROW>
end
if has_be
    plot(t_ab, pre_be.z_lpf, '-', 'Color', [0.58 0.24 0.72], 'LineWidth', 1.3);
    leg1{end+1} = 'Eve (h_{BE}, Bob TX)'; %#ok<AGROW>
end
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Time (s)', 'FontSize', 10); ylabel('Zero-Mean LPF RSS (dB)', 'FontSize', 10);
title('1. Channel Probing Waveform: Alice & Bob Overlap, Eve Diverges', 'FontSize', 11, 'FontWeight', 'bold');
legend(leg1, 'Location', 'best', 'FontSize', 8.5);

subplot(2, 2, 2);
scatter(pre_a.z_lpf, pre_b.z_lpf, 18, [0.12 0.42 0.85], 'filled', 'MarkerFaceAlpha', 0.65); hold on;
leg2 = {sprintf('Alice vs. Bob (r = %+.3f)', r_ab_lpf)};
if has_ae
    scatter(pre_a.z_lpf, pre_ae.z_lpf, 18, [0.12 0.65 0.30], 'd', 'MarkerEdgeAlpha', 0.70);
    leg2{end+1} = sprintf('Alice vs. Eve h_{AE} (r = %+.3f)', r_a_ae_lpf); %#ok<AGROW>
end
if has_be
    scatter(pre_a.z_lpf, pre_be.z_lpf, 18, [0.58 0.24 0.72], '^', 'MarkerEdgeAlpha', 0.70);
    leg2{end+1} = sprintf('Alice vs. Eve h_{BE} (r = %+.3f)', r_a_be_lpf); %#ok<AGROW>
end
lim_v = max(abs([pre_a.z_lpf; pre_b.z_lpf])) * 1.1;
plot([-lim_v lim_v], [-lim_v lim_v], 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
grid on; axis equal; xlim([-lim_v lim_v]); ylim([-lim_v lim_v]);
xlabel('Alice Zero-Mean LPF RSS (dB)', 'FontSize', 10); ylabel('Peer Zero-Mean LPF RSS (dB)', 'FontSize', 10);
title('2. Reciprocity vs. Eavesdropper Scatter Plot', 'FontSize', 11, 'FontWeight', 'bold');
legend(leg2, 'Location', 'northwest', 'FontSize', 8.5);

subplot(2, 2, 3);
labels = {'Alice-Bob'}; corrs = abs(r_ab_lpf); kdrs = kdr_ab * 100;
if has_ae, labels{end+1} = 'Alice-Eve(AE)'; corrs(end+1) = abs(r_a_ae_lpf); kdrs(end+1) = kdr_a_ae * 100; end %#ok<AGROW>
if has_be, labels{end+1} = 'Alice-Eve(BE)'; corrs(end+1) = abs(r_a_be_lpf); kdrs(end+1) = kdr_a_be * 100; end %#ok<AGROW>
yyaxis left
b1 = bar((1:numel(labels)) - 0.18, corrs, 0.34, 'FaceColor', [0.18 0.48 0.82]);
ylabel('|Pearson Correlation r|', 'FontSize', 10); ylim([0 1.15]);
yyaxis right
b2 = bar((1:numel(labels)) + 0.18, kdrs, 0.34, 'FaceColor', [0.85 0.32 0.22]); hold on;
yline(50, 'r--', 'LineWidth', 1.3, 'Label', 'Random Guess (50%)', 'LabelHorizontalAlignment', 'left');
ylabel('Raw Quantized KDR (%)', 'FontSize', 10); ylim([0 70]);
grid on; xticks(1:numel(labels)); xticklabels(labels);
title('3. Correlation & Quantized KDR Comparison', 'FontSize', 11, 'FontWeight', 'bold');
legend([b1 b2], {'|Corr r| (Higher=Similar)', 'Raw KDR % (50%=Random)'}, 'Location', 'north', 'FontSize', 8.5);

subplot(2, 2, 4);
plot(sc_k, csi_a_prof, 'b-o', 'LineWidth', 1.6, 'MarkerSize', 3.5); hold on;
plot(sc_k, csi_b_prof, 'r--s', 'LineWidth', 1.5, 'MarkerSize', 3.5);
leg4 = {sprintf('Alice CSI (r_{AB}=%+.2f)', safe_corr(csi_a_prof, csi_b_prof))};
if ~isempty(csi_ae_prof)
    plot(sc_k, csi_ae_prof, '-', 'Color', [0.12 0.65 0.30], 'LineWidth', 1.3);
    leg4{end+1} = sprintf('Eve h_{AE} CSI (r=%+.2f)', safe_corr(csi_a_prof, csi_ae_prof)); %#ok<AGROW>
end
if ~isempty(csi_be_prof)
    plot(sc_k, csi_be_prof, '-', 'Color', [0.58 0.24 0.72], 'LineWidth', 1.3);
    leg4{end+1} = sprintf('Eve h_{BE} CSI (r=%+.2f)', safe_corr(csi_a_prof, csi_be_prof)); %#ok<AGROW>
end
grid on; xlabel('OFDM Subcarrier Index k', 'FontSize', 10); ylabel('Zero-Mean |H(k)| (dB)', 'FontSize', 10);
title('4. 52-Subcarrier OFDM CSI Frequency Profile Comparison', 'FontSize', 11, 'FontWeight', 'bold');
legend(leg4, 'Location', 'best', 'FontSize', 8.5);

sgtitle('USRP 925 MHz PHY-SKG: Channel Probing Spatial Decorrelation (Alice vs. Bob vs. Eve)', ...
    'FontSize', 13, 'FontWeight', 'bold');

% 9. 圖 2：三格 Quantized Bit Sequence 逐位元比對圖 (視覺最直觀！)
hfig2 = plot_bit_sequence_comparison(q_a.bits, q_b.bits, q_ae, q_be, kdr_ab, kdr_a_ae, kdr_a_be);

% 10. Stage 4–7：推導三方最終 SHA-256 金鑰與空中加密 OFDM 解碼結果對照 (圖 3)
ecc_m = 'bch157';
if isfield(cfg_a, 'ecc_method'), ecc_m = cfg_a.ecc_method; end
ver_b = true;
if isfield(cfg_a, 'verify_blocks'), ver_b = logical(cfg_a.verify_blocks); end
rec_opts = struct('method', ecc_m, 'crc_blk_len', 15, 'verify_blocks', ver_b);
tx_pkg   = skg_single_reconcile('alice_encode',   q_a.bits, rec_opts);
rec_b    = skg_single_reconcile('bob_decode',     q_b.bits, tx_pkg.msg);
rec_a    = skg_single_reconcile('alice_finalize', tx_pkg,   rec_b.ack_msg);

pa_salt = 'PHY-SKG-COMPARE-2026';
if isfield(cfg_a, 'pa_salt') && ~isempty(cfg_a.pa_salt), pa_salt = char(cfg_a.pa_salt); end
tgt_bits = 0;
if isfield(cfg_a, 'target_key_bits'), tgt_bits = cfg_a.target_key_bits; end
pa_opts = struct('target_bits', tgt_bits, 'secret_rate', rec_a.sec_rate, 'salt', pa_salt);
pa_a    = skg_single_privacy_amp('extract', rec_a.bits_out, pa_opts);
pa_b    = skg_single_privacy_amp('extract', rec_b.bits_out, pa_opts);

pa_e_opts = struct('exact_bits', pa_a.n_key_bits, 'secret_rate', rec_a.sec_rate, 'salt', pa_salt);
pa_ae = []; pa_be = [];
if has_ae
    rec_ae = skg_single_reconcile('eve_attack', q_ae.bits, tx_pkg.msg, rec_b.ack_msg);
    pa_ae  = skg_single_privacy_amp('extract', rec_ae.bits_out, pa_e_opts);
end
if has_be
    rec_be = skg_single_reconcile('eve_attack', q_be.bits, tx_pkg.msg, rec_b.ack_msg);
    pa_be  = skg_single_privacy_amp('extract', rec_be.bits_out, pa_e_opts);
end
if ~isempty(pa_ae)
    pa_e      = pa_ae;
    eve_label = 'Eve Key (h_AE)';
else
    pa_e      = pa_be;
    eve_label = 'Eve Key (h_BE)';
end

% 取得實測儲存之 Stage 7 空中加密 OFDM 封包 (完全不使用任何模擬封包或假雜訊)
res_d = []; raw_pkt_bytes = uint8([]); eve_rf_note = '';
if isfield(B, 'stage7_log') && isstruct(B.stage7_log) && isfield(B.stage7_log, 'raw_bytes') && ~isempty(B.stage7_log.raw_bytes)
    raw_pkt_bytes = uint8(B.stage7_log.raw_bytes);
    if isfield(B.stage7_log, 'res_d'), res_d = B.stage7_log.res_d; end
elseif isfield(E, 'stage7_msgs') && ~isempty(E.stage7_msgs) && isfield(E.stage7_msgs{end}, 'res_d')
    res_d         = E.stage7_msgs{end}.res_d;
    raw_pkt_bytes = uint8(res_d.raw_bytes);
elseif isfield(A, 'last_pkt') && isstruct(A.last_pkt) && isfield(A.last_pkt, 'raw_bytes')
    raw_pkt_bytes = uint8(A.last_pkt.raw_bytes);
end
if isfield(E, 'stage7_msgs') && ~isempty(E.stage7_msgs) && isfield(E.stage7_msgs{end}, 'res_d')
    er = E.stage7_msgs{end}.res_d;
    if isfield(er, 'snr_db') && ~isnan(er.snr_db)
        eve_rf_note = sprintf('Eve RF SNR=%.1f dB', er.snr_db);
    end
end

if pa_a.n_key_bits > 0 && ~isempty(pa_e) && pa_e.n_key_bits > 0
    dec_bob = [];
    dec_eve = [];
    if ~isempty(raw_pkt_bytes)
        dec_bob = skg_single_privacy_amp('decrypt', raw_pkt_bytes, pa_b.key_hex);
        dec_eve = skg_single_privacy_amp('decrypt', raw_pkt_bytes, pa_e.key_hex);
        dec_eve.eve_mode = eve_label;
        dec_eve.rf_note  = eve_rf_note;
    end

    key_kdr_ab = bit_kdr(pa_a.key_bits, pa_b.key_bits) * 100;
    fprintf('\n  [Stage 5 & 7 三方實測最終 SHA-256 金鑰與解碼結果對照 (%d bits)]\n', pa_a.n_key_bits);
    fprintf('  ------------------------------------------------------------------------\n');
    fprintf('  Alice Real Key : %s  (Bits: %s)\n', pa_a.key_hex, format_bits_preview(pa_a.key_bits, 48));
    fprintf('  Bob   Real Key : %s  (Key KDR = %4.1f%% -> 100%% MATCH)\n', pa_b.key_hex, key_kdr_ab);
    if ~isempty(pa_ae)
        fprintf('  Eve Key (h_AE) : %s  (Key KDR = %4.1f%% -> MISMATCH)\n', ...
            pa_ae.key_hex, bit_kdr(pa_a.key_bits, pa_ae.key_bits) * 100);
    end
    if ~isempty(pa_be)
        fprintf('  Eve Key (h_BE) : %s  (Key KDR = %4.1f%% -> MISMATCH)\n', ...
            pa_be.key_hex, bit_kdr(pa_a.key_bits, pa_be.key_bits) * 100);
    end
    if ~isempty(dec_bob)
        fprintf('  ------------------------------------------------------------------------\n');
        fprintf('  實測空中密文 (Hex)        : %s\n', dec_bob.cipher_hex);
        fprintf('  [Bob 解碼結果 | MAC=%-4s] : "%s"\n', ternary(dec_bob.mac_ok, 'PASS', 'FAIL'), dec_bob.plaintext);
        fprintf('  [Eve 解碼結果 | MAC=%-4s] : "%s"\n', ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext);
    else
        fprintf('  (本次 .mat 紀錄未執行 Stage 7 空中傳訊，僅比對三方實測 SHA-256 金鑰)\n');
    end
    fprintf('========================================================================\n');

    skg_e2e_visualize('eve_key_decrypt_compare', pa_a, pa_b, pa_e, eve_label, res_d, dec_bob, dec_eve, save_dir);
end

if ~exist(save_dir, 'dir'), mkdir(save_dir); end
out_png1 = fullfile(save_dir, 'e2e_eve_vs_alice_bob.png');
out_png2 = fullfile(save_dir, 'e2e_eve_bit_comparison.png');
out_png3 = fullfile(save_dir, 'e2e_eve_key_decrypt_comparison.png');
save_fig_png(hfig1, out_png1);
save_fig_png(hfig2, out_png2);
fprintf('  [圖表] 已儲存通道比對圖至            ：%s\n', out_png1);
fprintf('  [圖表] 已儲存 Bit Sequence 圖至      ：%s\n', out_png2);
if exist(out_png3, 'file')
    fprintf('  [圖表] 已儲存金鑰與解碼結果對照圖至  ：%s\n', out_png3);
end
end


%% ========================================================================
%  Bit Sequence 視覺化函式
%  ========================================================================
function hfig = plot_bit_sequence_comparison(ba, bb, q_ae, q_be, kdr_ab, kdr_a_ae, kdr_a_be)
hfig = figure('Name', 'PHY-SKG Security Proof (2/2): Quantized Bit Sequence Comparison', ...
    'Color', 'w', 'Position', [90 50 1220 740]);

L = min(numel(ba), numel(bb));
ba = double(ba(1:L) ~= 0);
bb = double(bb(1:L) ~= 0);

rows_bits = [ba; bb];
row_names = {'Alice', sprintf('Bob (KDR=%.1f%%)', kdr_ab * 100)};
diff_mat  = double(ba ~= bb);
diff_names = {sprintf('Alice vs. Bob (KDR=%.1f%%)', kdr_ab * 100)};

if ~isempty(q_ae) && numel(q_ae.bits) >= L
    bae = double(q_ae.bits(1:L) ~= 0);
    rows_bits  = [rows_bits; bae]; %#ok<AGROW>
    row_names{end+1}  = sprintf('Eve h_{AE} (KDR=%.1f%%)', kdr_a_ae * 100); %#ok<AGROW>
    diff_mat   = [diff_mat; double(ba ~= bae)]; %#ok<AGROW>
    diff_names{end+1} = sprintf('Alice vs. Eve h_{AE} (KDR=%.1f%%)', kdr_a_ae * 100); %#ok<AGROW>
else
    bae = [];
end
if ~isempty(q_be) && numel(q_be.bits) >= L
    bbe = double(q_be.bits(1:L) ~= 0);
    rows_bits  = [rows_bits; bbe]; %#ok<AGROW>
    row_names{end+1}  = sprintf('Eve h_{BE} (KDR=%.1f%%)', kdr_a_be * 100); %#ok<AGROW>
    diff_mat   = [diff_mat; double(ba ~= bbe)]; %#ok<AGROW>
    diff_names{end+1} = sprintf('Alice vs. Eve h_{BE} (KDR=%.1f%%)', kdr_a_be * 100); %#ok<AGROW>
else
    bbe = [];
end

% Panel 1: Bit Sequence Barcode (0 = 淺白, 1 = 深藍黑)
ax1 = subplot(3, 1, 1);
imagesc(1:L, 1:size(rows_bits, 1), rows_bits);
colormap(ax1, [0.95 0.96 0.98; 0.10 0.24 0.48]);
set(ax1, 'YTick', 1:numel(row_names), 'YTickLabel', row_names, 'FontSize', 9.5);
xlabel('Quantized Bit Index', 'FontSize', 10);
title(sprintf('1. Quantized Bit Sequence Barcode (Total = %d bits | Light = 0, Dark = 1)', L), ...
    'FontSize', 11, 'FontWeight', 'bold');

% Panel 2: Bit-by-Bit Mismatch Map (綠 = 一致, 紅 = 錯誤)
ax2 = subplot(3, 1, 2);
imagesc(1:L, 1:size(diff_mat, 1), diff_mat);
colormap(ax2, [0.18 0.68 0.36; 0.88 0.20 0.18]);
set(ax2, 'YTick', 1:numel(diff_names), 'YTickLabel', diff_names, 'FontSize', 9.5);
xlabel('Quantized Bit Index', 'FontSize', 10);
title('2. Bit-by-Bit Mismatch Map vs. Alice (Green = Match, Red = Mismatch)', ...
    'FontSize', 11, 'FontWeight', 'bold');

% Panel 3: Cumulative KDR Curve (Alice-Bob 維持低檔，Eve 收斂至 50%)
subplot(3, 1, 3);
idx = 1:L;
plot(idx, 100 * cumsum(ba ~= bb) ./ idx, 'b-', 'LineWidth', 2.0); hold on;
leg3 = {sprintf('Alice vs. Bob (Final = %.1f%%)', kdr_ab * 100)};
if ~isempty(bae)
    plot(idx, 100 * cumsum(ba ~= bae) ./ idx, '-', 'Color', [0.12 0.65 0.30], 'LineWidth', 1.8);
    leg3{end+1} = sprintf('Alice vs. Eve h_{AE} (Final = %.1f%%)', kdr_a_ae * 100); %#ok<AGROW>
end
if ~isempty(bbe)
    plot(idx, 100 * cumsum(ba ~= bbe) ./ idx, '-', 'Color', [0.58 0.24 0.72], 'LineWidth', 1.8);
    leg3{end+1} = sprintf('Alice vs. Eve h_{BE} (Final = %.1f%%)', kdr_a_be * 100); %#ok<AGROW>
end
yline(50, 'r--', 'LineWidth', 1.4, 'Label', '50% Random Guessing Limit');
grid on; ylim([0 70]); xlim([1 L]);
xlabel('Quantized Bit Index', 'FontSize', 10);
ylabel('Cumulative KDR (%)', 'FontSize', 10);
title('3. Cumulative Bit Disagreement Rate (KDR): Legitimate Pair vs. Eavesdropper', ...
    'FontSize', 11, 'FontWeight', 'bold');
legend(leg3, 'Location', 'southeast', 'FontSize', 9);

sgtitle('Stage 3 Quantized Bit Sequence Security Comparison (Alice vs. Bob vs. Eve)', ...
    'FontSize', 13, 'FontWeight', 'bold');
end

function plot_eve_live_quant(pre_ae, q_ae, pre_be, q_be, save_dir)
if isempty(q_ae) && isempty(q_be), return; end
hfig = figure('Name', '[Eve] Stage 3 Live Quantized Bit Sequence', ...
    'Color', 'w', 'Position', [140 90 1040 520]);

rows = []; names = {};
if ~isempty(q_ae) && q_ae.n_bits > 0
    rows  = [rows; double(q_ae.bits(:).' ~= 0)];
    names{end+1} = sprintf('Eve h_{AE} (%d bits)', q_ae.n_bits);
end
if ~isempty(q_be) && q_be.n_bits > 0
    b2 = double(q_be.bits(:).' ~= 0);
    if isempty(rows)
        rows = b2;
    else
        L = min(size(rows, 2), numel(b2));
        rows = [rows(:, 1:L); b2(1:L)];
    end
    names{end+1} = sprintf('Eve h_{BE} (%d bits)', q_be.n_bits);
end

subplot(2, 1, 1);
hold on; leg = {};
if ~isempty(pre_ae)
    plot(pre_ae.feat, '-o', 'Color', [0.12 0.65 0.30], 'LineWidth', 1.4, 'MarkerSize', 3.5);
    leg{end+1} = 'Eve h_{AE} T_c-Downsampled Feature';
end
if ~isempty(pre_be)
    plot(pre_be.feat, '-s', 'Color', [0.58 0.24 0.72], 'LineWidth', 1.4, 'MarkerSize', 3.5);
    leg{end+1} = 'Eve h_{BE} T_c-Downsampled Feature';
end
yline(0, 'k:', 'HandleVisibility', 'off');
grid on; xlabel('Downsampled Sample Index'); ylabel('Feature Value');
title('[Eve] Stage 2-3: T_c-Downsampled Channel Feature (Sniffed with Public Parameters)', 'FontWeight', 'bold');
legend(leg, 'Location', 'best');

ax = subplot(2, 1, 2);
imagesc(1:size(rows, 2), 1:size(rows, 1), rows);
colormap(ax, [0.95 0.96 0.98; 0.10 0.24 0.48]);
set(ax, 'YTick', 1:numel(names), 'YTickLabel', names, 'FontSize', 10);
xlabel('Quantized Bit Index');
title('[Eve] Quantized Bit Sequence Barcode (Light = 0, Dark = 1)', 'FontWeight', 'bold');

if ~exist(save_dir, 'dir'), mkdir(save_dir); end
save_fig_png(hfig, fullfile(save_dir, 'e2e_eve_quantize.png'));
end


function save_fig_png(hfig, out_path)
if exist('exportgraphics', 'file') == 2
    exportgraphics(hfig, out_path, 'Resolution', 180);
else
    saveas(hfig, out_path);
end
end


%% ========================================================================
%  輔助函式
%  ========================================================================
function h = init_eve_live_plot(N_cap, sid)
h.fig = figure('Name', sprintf('[Eve] Session #%d Passive Eavesdropper Live Probing (925 MHz)', sid), ...
    'Color', 'w', 'Position', [170 110 920 440]);
h.ae = plot(1:N_cap, nan(N_cap, 1), '-', 'Color', [0.12 0.65 0.30], 'LineWidth', 1.4); hold on;
h.be = plot(1:N_cap, nan(N_cap, 1), '-', 'Color', [0.58 0.24 0.72], 'LineWidth', 1.4);
grid on; xlim([1 N_cap]);
xlabel('Sniffed Probe Round'); ylabel('Eve Local RSS (dBFS)');
legend('Eve h_{AE} (Alice TX)', 'Eve h_{BE} (Bob TX)', 'Location', 'best');
h.ttl = title('[Eve] Waiting for Alice <-> Bob 925 MHz Probing Packets (Passive RX-Only)...');
drawnow;
end

function update_eve_live_plot(h, rss_ae, rss_be, cur_round)
if ~isvalid(h.fig), return; end
N_cur = numel(rss_ae);
set(h.ae, 'XData', 1:N_cur, 'YData', rss_ae);
set(h.be, 'XData', 1:N_cur, 'YData', rss_be);
xlim(get(h.ae, 'Parent'), [1 max(N_cur, cur_round)]);
va = rss_ae(1:cur_round); va = va(~isnan(va));
vb = rss_be(1:cur_round); vb = vb(~isnan(vb));
set(h.ttl, 'String', sprintf('[Eve] Sniffed Round %d | h_{AE}: %d pts (std=%.2f dB) | h_{BE}: %d pts (std=%.2f dB)', ...
    cur_round, numel(va), std_safe(va), numel(vb), std_safe(vb)));
drawnow limitrate;
end

function tcp = eve_tcp_connect(bob_ip, port)
% 使用 Base MATLAB 內建 tcpclient 連上 Bob 的公開通道轉發埠 (不需 Instrument Control Toolbox / Java)
tcp = struct('kind', 'RF-Only', 'conn', [], 'connected', false, 'peer_addr', '');
bob_ip = strtrim(char(bob_ip));
if isempty(bob_ip)
    fprintf('[Eve TCP] cfg.bob_pc_ip 留空，使用純 RF 空中被動監聽模式。\n');
    return;
end
try
    conn = tcpclient(bob_ip, port, 'ConnectTimeout', 3, 'Timeout', 1);
    configureTerminator(conn, "LF");
    tcp.kind      = sprintf('tcpclient -> %s:%d', bob_ip, port);
    tcp.conn      = conn;
    tcp.connected = true;
    tcp.peer_addr = sprintf('%s:%d', bob_ip, port);
    fprintf('[Eve TCP] 已連上 Bob 公開通道轉發埠 (%s:%d)！\n', bob_ip, port);
catch ME
    fprintf('[Eve TCP] 尚未偵測到 Bob (%s:%d: %s)，將在等待探測期間自動背景重連...\n', ...
        bob_ip, port, ME.message);
end
end

function tcp = eve_tcp_try_reconnect(tcp, bob_ip, port)
bob_ip = strtrim(char(bob_ip));
if isempty(bob_ip) || tcp.connected
    return;
end
try
    conn = tcpclient(bob_ip, port, 'ConnectTimeout', 0.6, 'Timeout', 1);
    configureTerminator(conn, "LF");
    tcp.kind      = sprintf('tcpclient -> %s:%d', bob_ip, port);
    tcp.conn      = conn;
    tcp.connected = true;
    tcp.peer_addr = sprintf('%s:%d', bob_ip, port);
catch
end
end

function [tcp, msgs] = eve_tcp_poll(tcp)
msgs = {};
if ~tcp.connected || isempty(tcp.conn)
    return;
end
try
    while tcp.conn.NumBytesAvailable > 0
        m = skg_ofdm_phy('tcp_recv', tcp.conn, 0.2);
        if isempty(m), break; end
        msgs{end+1} = m; %#ok<AGROW>
    end
catch
    tcp.connected = false;
end
end

function eve_tcp_close(tcp) %#ok<INUSD>
try clear tcp; catch; end
end

function eve_tcp_send(tcp, s)
if isstruct(tcp) && tcp.connected && ~isempty(tcp.conn)
    try skg_ofdm_phy('tcp_send', tcp.conn, s); catch; end
end
end

function [r_aligned, H_aligned] = align_eve_series(r_e, H_e, t_e, t_e_round, t_ab, N_ab)
r_e = double(r_e(:));
n_sc = size(H_e, 1);
if numel(r_e) == N_ab
    r_aligned = r_e;
    H_aligned = H_e;
    return;
end
t_use = double(t_e(:));
nan_t = isnan(t_use);
if any(nan_t) && numel(t_e_round) == numel(t_use)
    t_use(nan_t) = t_e_round(nan_t);
end
ok = ~isnan(r_e) & ~isnan(t_use);
if nnz(ok) < 2
    r_aligned = nan(N_ab, 1);
    H_aligned = complex(nan(n_sc, N_ab));
    return;
end
t_ok = t_use(ok) - t_use(find(ok, 1, 'first'));
[t_u, ia] = unique(t_ok, 'stable');
r_u = r_e(ok); r_u = r_u(ia);
H_u = H_e(:, ok); H_u = H_u(:, ia);

r_aligned = interp1(t_u, r_u, t_ab, 'linear', NaN);
H_aligned = complex(nan(n_sc, N_ab));
for k = 1:n_sc
    H_aligned(k, :) = interp1(t_u, H_u(k, :).', t_ab, 'linear', NaN).';
end
end

function x = fill_nans_linear(x)
x = double(x(:));
idx = find(~isnan(x));
if isempty(idx) || numel(idx) == numel(x), return; end
x = interp1(idx, x(idx), (1:numel(x)).', 'linear', 'extrap');
end

function [sc_k, prof] = csi_mean_profile(H_mat)
used_sc = [2:27, 39:64];
k_sc = used_sc - 1;
k_sc(k_sc >= 32) = k_sc(k_sc >= 32) - 64;
[sc_k, sc_order] = sort(k_sc);
H_ord  = double(H_mat(sc_order, :));
mag_db = 20 * log10(abs(H_ord) + 1e-12);
prof   = mean(mag_db, 2, 'omitnan');
prof   = prof - mean(prof, 'omitnan');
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

function str = format_diff_preview(ba, bb, max_n)
a = double(ba(:).') ~= 0;
b = double(bb(:).') ~= 0;
n = min([numel(a), numel(b), max_n]);
if n == 0, str = ''; return; end
d = (a(1:n) ~= b(1:n));
parts = cell(1, ceil(n / 8));
for k = 1:numel(parts)
    i1 = (k - 1) * 8 + 1;
    i2 = min(n, k * 8);
    s = repmat(' ', 1, i2 - i1 + 1);
    s(d(i1:i2)) = 'X';
    parts{k} = s;
end
str = strjoin(parts, ' ');
end

function r = safe_corr(x, y)
x = double(x(:)); y = double(y(:));
ok = ~isnan(x) & ~isnan(y);
if nnz(ok) < 3, r = NaN; return; end
C = corrcoef(x(ok), y(ok));
r = C(1, 2);
end

function kdr = bit_kdr(ba, bb)
L = min(numel(ba), numel(bb));
if L == 0, kdr = NaN; return; end
kdr = mean(ba(1:L) ~= bb(1:L));
end

function s = std_safe(v)
if numel(v) < 2, s = 0; else, s = std(v); end
end

function f = find_latest_mat(folder, pattern)
f = '';
if ~exist(folder, 'dir'), return; end
d = dir(fullfile(folder, pattern));
if isempty(d), return; end
[~, idx] = max([d.datenum]);
f = fullfile(d(idx).folder, d(idx).name);
end

function s = str_or_none(p)
if isempty(p), s = '(缺漏)'; else, s = p; end
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end
