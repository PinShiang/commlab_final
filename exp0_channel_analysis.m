%% ========================================================================
%  Offline Exp 0 : 通道特性分析 (時間變異 ACF、LPF 前後互易性、隨機性拒絕門檻)
%  ========================================================================
%  不需連接 USRP 硬體，直接讀取 dataset1000/*.mat 進行批次分析與出圖。
%
%  對應 Final Proposal.pdf — Exp 0 · Channel Properties:
%    1. Temporal variation : Static vs. Dynamic (walking / waving / moving) ACF
%    2. Channel reciprocity: Alice-Bob correlation rho_XY before & after LPF
%    3. Channel gate       : 若通道動態性不足，系統拒絕產生金鑰
%
%  輸出檔案: results/exp0/
%    - exp0_acf_comparison.png   (靜態 vs 動態 ACF 與相干時間對比)
%    - exp0_reciprocity_lpf.png  (全部 16 筆資料 LPF 前後互易性 + 波形放大對照)
%    - exp0_channel_gate.png     (通道動態性門檻決策空間: std vs T_c)
%    - exp0_results.mat          (完整數值分析結果表)
%  ========================================================================

clear; close all; clc;

% 加入共用演算法函式庫
this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end
addpath(fullfile(this_dir, 'skg_lib'));

%% 1. 參數設定
data_dir = fullfile(this_dir, 'dataset1000');
out_dir  = fullfile(this_dir, 'results', 'exp0');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% 若在 MATLAB 桌面互動執行則顯示圖窗；批次執行則離線繪製存檔
fig_vis = 'on';
if ~usejava('desktop')
    fig_vis = 'off';
end

pre_opts.lpf_type       = 'butter';   % 零相位 Butterworth LPF
pre_opts.lpf_cutoff_hz  = 1.5;        % 截止頻率 1.5 Hz (對 ~7.3 Hz 探測率保留人體移動衰落、濾除高頻熱雜訊)
pre_opts.lpf_order      = 3;
pre_opts.ma_window      = 5;          % 同時比較 5-point 移動平均 LPF
pre_opts.max_acf_lag    = 45;         % 計算到 ~6 秒的自相關函數
pre_opts.gate_min_std   = 1.0;        % 門檻 1: 標準差 >= 1.0 dB
pre_opts.gate_min_range = 4.0;        % 門檻 2: 動態範圍 >= 4.0 dB
pre_opts.gate_max_tc_s  = 2.5;        % 門檻 3: 相干時間 T_c (ACF=1/e) <= 2.5 秒

%% 2. 批次掃描 dataset1000/*.mat
files = dir(fullfile(data_dir, '*.mat'));
if isempty(files)
    error('在 %s 找不到任何 .mat 檔案。', data_dir);
end
[~, ord] = sort({files.name});
files = files(ord);
n_files = numel(files);

R = repmat(struct(), n_files, 1);

fprintf('\n=====================================================================================================================================\n');
fprintf('  Exp 0 : 通道時間變異性 (ACF)、LPF 互易性與相干時間降取樣建議 (dataset1000, 共 %d 筆)\n', n_files);
fprintf('=====================================================================================================================================\n');
fprintf('%-28s | %-7s | %5s | %6s | %6s | %6s | %4s | %6s | %6s | %6s | %s\n', ...
    'Scenario', 'Type', 'Rate', 'Std', 'Range', 'Tc(s)', 'D', 'Tp(s)', 'rhoRaw', 'rhoLPF', 'Gate');
fprintf('%s\n', repmat('-', 1, 133));

for i = 1:n_files
    fpath = fullfile(files(i).folder, files(i).name);
    ds    = skg_load_dataset(fpath);
    pre   = skg_preprocess(ds.ra, ds.rb, ds.probe_rate_hz, pre_opts);
    pre_c = skg_preprocess(ds.ca, ds.cb, ds.probe_rate_hz, pre_opts);

    R(i).label        = ds.label;
    R(i).exp_name     = ds.exp_name;
    R(i).category     = ds.category;
    R(i).N            = ds.N;
    R(i).rate_hz      = ds.probe_rate_hz;
    R(i).dt_med_ms    = median(ds.dt_ms, 'omitnan');
    R(i).snr_a        = mean(ds.snr_a, 'omitnan');
    R(i).snr_b        = mean(ds.snr_b, 'omitnan');
    R(i).std_a        = pre.std_a;
    R(i).range_a      = pre.range_a;
    R(i).tc_sec       = pre.tc_sec;
    R(i).tc_lpf_sec   = pre.tc_lpf_sec;
    R(i).tc_censored  = pre.tc_censored;
    R(i).ds_step      = pre.ds_step;
    R(i).tp_sec       = pre.tp_sec;
    R(i).n_eff        = pre.n_eff;
    R(i).rho_raw      = pre.rho_raw;
    R(i).rho_lpf      = pre.rho_lpf;
    R(i).rho_ma       = pre.rho_ma;
    R(i).rho_csi_raw  = pre_c.rho_raw;
    R(i).rho_csi_lpf  = pre_c.rho_lpf;
    R(i).resid_raw    = pre.resid_raw;
    R(i).resid_lpf    = pre.resid_lpf;
    R(i).gate_pass    = pre.gate_pass;
    R(i).gate_reason  = pre.gate_reason;
    R(i).lags_sec     = pre.lags_sec;
    R(i).acf_a        = pre.acf_a;
    R(i).t_rel        = ds.t_rel;
    R(i).za_raw       = pre.za_raw;
    R(i).zb_raw       = pre.zb_raw;
    R(i).za_lpf       = pre.za_lpf;
    R(i).zb_lpf       = pre.zb_lpf;

    tc_str = sprintf('%5.2f', pre.tc_sec);
    if pre.tc_censored, tc_str = sprintf('>%4.1f', pre.tc_sec); end

    fprintf('%-28s | %-7s | %4.1fHz| %4.2fdB| %4.1fdB| %6s | %4d | %5.2fs | %6.3f | %6.3f | %s\n', ...
        ds.label, ds.category, ds.probe_rate_hz, ...
        pre.std_a, pre.range_a, tc_str, pre.ds_step, pre.tp_sec, pre.rho_raw, pre.rho_lpf, pre.gate_reason);
end
fprintf('%s\n', repmat('=', 1, 133));

is_stat = strcmp({R.category}, 'static');
is_dyn  = strcmp({R.category}, 'dynamic');
fprintf('[統計摘要]\n');
fprintf('  靜態場景 (%d 筆): 平均 Std = %.2f dB, 平均 Tc = %.2f s, 平均 rho: %.3f -> %.3f (LPF), 通過門檻 = %d/%d\n', ...
    nnz(is_stat), mean([R(is_stat).std_a]), mean([R(is_stat).tc_sec]), ...
    mean([R(is_stat).rho_raw]), mean([R(is_stat).rho_lpf]), nnz([R(is_stat).gate_pass]), nnz(is_stat));
fprintf('  動態場景 (%d 筆): 平均 Std = %.2f dB, 平均 Tc = %.2f s, 平均 rho: %.3f -> %.3f (LPF), 通過門檻 = %d/%d\n', ...
    nnz(is_dyn), mean([R(is_dyn).std_a]), mean([R(is_dyn).tc_sec]), ...
    mean([R(is_dyn).rho_raw]), mean([R(is_dyn).rho_lpf]), nnz([R(is_dyn).gate_pass]), nnz(is_dyn));
fprintf('  整體 LPF 殘差抑制: 去均值殘差 std(zA - zB) 從 %.3f dB 降至 %.3f dB (-%.1f%%)\n\n', ...
    mean([R.resid_raw]), mean([R.resid_lpf]), (1 - mean([R.resid_lpf]) / mean([R.resid_raw])) * 100);

%% 3. 圖 1 : 時間變異性 ACF 對比 (Static vs. Dynamic)
fig1 = figure('Name', 'Exp 0 - Temporal Variation (ACF)', 'Visible', fig_vis, 'Position', [80 80 980 540]);

% 挑選具代表性的靜態與動態場景
pick_patterns = { ...
    'static_173500',            'Static (LOS)',                 [0.45 0.45 0.45], '--'; ...
    'nlos_static_183209',       'Static (NLOS)',                [0.25 0.25 0.25], ':'; ...
    'baseline_173058',          'Baseline (Quiet)',             [0.65 0.65 0.65], '-.'; ...
    'one_man_move_174514',      'Walking (1 Person)',           [0.00 0.45 0.74], '-'; ...
    'fastspinscreen_los_181734','Fast Spin Screen (LOS)',       [0.85 0.33 0.10], '-'; ...
    'move_usrp_182226',         'Move USRP (LOS)',              [0.47 0.67 0.19], '-'; ...
    'nlos_move_usrp_182725',    'Move USRP (NLOS)',             [0.49 0.18 0.56], '-'; ...
    'los_ipad_175737',          'iPad Blocker (LOS)',           [0.93 0.69 0.13], '-'};

hold on; grid on;
for k = 1:size(pick_patterns, 1)
    idx = find(strcmp({R.label}, pick_patterns{k, 1}), 1);
    if isempty(idx), continue; end
    lw = 1.8;
    if strcmp(R(idx).category, 'dynamic'), lw = 2.2; end
    plot(R(idx).lags_sec, R(idx).acf_a, 'LineStyle', pick_patterns{k, 4}, ...
        'Color', pick_patterns{k, 3}, 'LineWidth', lw, ...
        'DisplayName', sprintf('%s (\\sigma=%.2fdB, T_c=%.2fs)', pick_patterns{k, 2}, R(idx).std_a, R(idx).tc_sec));
end
yline(exp(-1), 'r--', 'LineWidth', 1.4, 'DisplayName', 'Coherence Threshold (1/e \approx 0.368)');
yline(0, 'k:', 'HandleVisibility', 'off');
xlim([0 5.5]); ylim([-0.35 1.05]);
xlabel('Time Lag \Delta t (seconds)', 'FontSize', 11);
ylabel('Autocorrelation R_X(\Delta t)', 'FontSize', 11);
title('Exp 0: Temporal Channel Variation (ACF) — Static vs. Dynamic Environments', 'FontSize', 13, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 9.5);
save_fig(fig1, fullfile(out_dir, 'exp0_acf_comparison.png'));

%% 4. 圖 2 : LPF 前後互易性比較 (全體 Bar Chart + 代表波形放大對照)
fig2 = figure('Name', 'Exp 0 - Reciprocity Before vs After LPF', 'Visible', fig_vis, 'Position', [100 60 1120 760]);

subplot(2, 1, 1);
x_idx = 1:n_files;
bar_data = [[R.rho_raw].', [R.rho_lpf].', [R.rho_ma].'];
hb = bar(x_idx, bar_data, 'grouped');
hb(1).FaceColor = [0.75 0.82 0.92];
hb(2).FaceColor = [0.00 0.45 0.74];
hb(3).FaceColor = [0.85 0.33 0.10];
grid on; ylim([0.75 1.01]);
xticks(x_idx);
xticklabels(strrep({R.label}, '_', '\_'));
xtickangle(32);
ylabel('Alice-Bob Correlation \rho_{XY}', 'FontSize', 11);
title(sprintf('Exp 0: Channel Reciprocity Before vs. After LPF (Butterworth fc=%.1f Hz, MA-5)', pre_opts.lpf_cutoff_hz), ...
    'FontSize', 12, 'FontWeight', 'bold');
legend('Raw RSS', sprintf('Butterworth LPF (%.1f Hz)', pre_opts.lpf_cutoff_hz), 'Moving Avg (W=5)', 'Location', 'southeast');

% 下圖：挑一筆動態代表場景 (nlos_move_usrp) 放大前 150 個 probes 觀察 LPF 去雜訊效果
demo_idx = find(strcmp({R.label}, 'nlos_move_usrp_182725'), 1);
if isempty(demo_idx), demo_idx = find(is_dyn, 1); end
sub_n = min(180, R(demo_idx).N);
t_sub = R(demo_idx).t_rel(1:sub_n);

subplot(2, 2, 3);
plot(t_sub, R(demo_idx).za_raw(1:sub_n), 'b-',  'LineWidth', 1.2); hold on;
plot(t_sub, R(demo_idx).zb_raw(1:sub_n), 'r--', 'LineWidth', 1.2);
grid on; xlabel('Time (s)'); ylabel('Zero-Mean RSS (dB)');
title(sprintf('Before LPF: %s (\\rho = %.4f, err std = %.2f dB)', ...
    strrep(R(demo_idx).label, '_', '\_'), R(demo_idx).rho_raw, R(demo_idx).resid_raw));
legend('Alice', 'Bob', 'Location', 'best');

subplot(2, 2, 4);
plot(t_sub, R(demo_idx).za_lpf(1:sub_n), 'b-',  'LineWidth', 1.5); hold on;
plot(t_sub, R(demo_idx).zb_lpf(1:sub_n), 'r--', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Zero-Mean LPF RSS (dB)');
title(sprintf('After LPF: %s (\\rho = %.4f, err std = %.2f dB)', ...
    strrep(R(demo_idx).label, '_', '\_'), R(demo_idx).rho_lpf, R(demo_idx).resid_lpf));
legend('Alice (LPF)', 'Bob (LPF)', 'Location', 'best');

save_fig(fig2, fullfile(out_dir, 'exp0_reciprocity_lpf.png'));

%% 5. 圖 3 : 通道動態性門檻決策空間 (Accept vs. Refuse Key Generation)
fig3 = figure('Name', 'Exp 0 - Channel Randomness Gate', 'Visible', fig_vis, 'Position', [120 100 920 520]);
hold on; grid on;

% 畫出允許產鑰的安全區 (std >= 1.0 dB 且 Tc <= 2.5 s)
x_max = max([R.std_a]) * 1.15;
y_max = max([R.tc_sec]) * 1.15;
patch([pre_opts.gate_min_std, x_max, x_max, pre_opts.gate_min_std], ...
      [0, 0, pre_opts.gate_max_tc_s, pre_opts.gate_max_tc_s], ...
      [0.88 0.97 0.88], 'EdgeColor', [0.2 0.6 0.2], 'LineStyle', '--', 'LineWidth', 1.2, ...
      'FaceAlpha', 0.5, 'DisplayName', 'Accept Region (Safe for SKG)');

pass_mask = [R.gate_pass];
scatter([R(pass_mask).std_a], [R(pass_mask).tc_sec], 85, [0.00 0.45 0.74], 'o', 'filled', ...
    'DisplayName', 'Accepted Channels (Generate Key)');
scatter([R(~pass_mask).std_a], [R(~pass_mask).tc_sec], 95, [0.85 0.20 0.20], 'x', 'LineWidth', 2.2, ...
    'DisplayName', 'Refused Channels (Low Randomness)');

% 避免鄰近點文字重疊：依 x 座標排序並對過近標籤自動微調 y 偏移
xs_all = [R.std_a];
ys_all = [R.tc_sec];
[~, x_ord] = sort(xs_all);
placed = zeros(0, 2);
for k_p = 1:n_files
    i = x_ord(k_p);
    tx = xs_all(i) + 0.08;
    ty = ys_all(i) + 0.06;
    for attempt = 1:8
        clash = any(abs(placed(:, 1) - tx) < 1.15 & abs(placed(:, 2) - ty) < 0.24);
        if ~clash, break; end
        if mod(attempt, 2) == 1
            ty = ys_all(i) + 0.06 + 0.24 * ceil(attempt / 2);
        else
            ty = max(0.08, ys_all(i) - 0.22 * (attempt / 2));
        end
    end
    placed(end+1, :) = [tx, ty]; %#ok<AGROW>
    text(tx, ty, strrep(R(i).label, '_', '\_'), 'FontSize', 7.5);
end
xline(pre_opts.gate_min_std, 'k:', 'HandleVisibility', 'off');
yline(pre_opts.gate_max_tc_s, 'k:', 'HandleVisibility', 'off');
xlim([0 x_max * 1.12]); ylim([0 y_max]);
xlabel('Channel Variation \sigma_{RSS} (dB)', 'FontSize', 11);
ylabel('Coherence Time T_c at ACF = 1/e (s)', 'FontSize', 11);
title('Exp 0: Channel Variation Gate — Refusing Static / Slowly-Varying Channels', 'FontSize', 12.5, 'FontWeight', 'bold');
legend('Location', 'northeast');
save_fig(fig3, fullfile(out_dir, 'exp0_channel_gate.png'));

%% 6. 儲存數值結果
save(fullfile(out_dir, 'exp0_results.mat'), 'R', 'pre_opts');
fprintf('Exp 0 分析完成！結果與圖表已儲存至：%s\n', out_dir);


function save_fig(hfig, out_path)
try
    exportgraphics(hfig, out_path, 'Resolution', 200);
catch
    saveas(hfig, out_path);
end
end
