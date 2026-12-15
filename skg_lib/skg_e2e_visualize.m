function hfig = skg_e2e_visualize(stage, varargin)
% SKG_E2E_VISUALIZE 端對端線上 PHY-SKG 各階段視覺化模組 (共 6 種圖表，覆蓋全部 7 階段)
%
% 用法:
%   skg_e2e_visualize('stage2_preprocess',  role, pre, save_dir, [fig_vis])
%   skg_e2e_visualize('stage3_quantize',    role, pre, q_local, q_final, peer_mask, save_dir, [fig_vis])
%   skg_e2e_visualize('stage4_reconcile',   role, rec, save_dir, [fig_vis])
%   skg_e2e_visualize('stage5_privacy_nist',role, rec, pa, nist, peer_tag, net_kgr_bps, save_dir, [fig_vis])
%   skg_e2e_visualize('stage7_encrypt_tx',  role, pt_str, pkt, tx_wave, sys, save_dir, [fig_vis])
%   skg_e2e_visualize('stage7_decrypt_rx',  role, res_d, dec_bob, dec_eve, save_dir, [fig_vis])

switch lower(stage)
    case 'stage2_preprocess'
        hfig = plot_stage2_preprocess(varargin{:});
    case 'stage3_quantize'
        hfig = plot_stage3_quantize(varargin{:});
    case 'stage4_reconcile'
        hfig = plot_stage4_reconcile(varargin{:});
    case 'stage5_privacy_nist'
        hfig = plot_stage5_privacy_nist(varargin{:});
    case 'stage7_encrypt_tx'
        hfig = plot_stage7_encrypt_tx(varargin{:});
    case 'stage7_decrypt_rx'
        hfig = plot_stage7_decrypt_rx(varargin{:});
    otherwise
        error('skg_e2e_visualize: 未知 stage "%s"', stage);
end
end


%% ========================================================================
%  Figure 1: Stage 1–2 前處理 (LPF)、ACF 相干時間、隨機性門檻與 OFDM CSI 熱圖
%  ========================================================================
function hfig = plot_stage2_preprocess(role, pre, save_dir, fig_vis)
if nargin < 3, save_dir = ''; end
if nargin < 4 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 1-2: Preprocess, ACF & Gate', role), fig_vis, [60 70 1120 720]);

N     = pre.N;
t_sec = (0:N-1).' / max(pre.probe_rate_hz, 1e-3);
D     = pre.ds_step_used;
ds_i  = 1:D:N;

% --- Panel 1: Zero-Mean Raw RSS vs LPF RSS + Tc-Downsampled Points ---
subplot(3, 1, 1);
plot(t_sec, pre.z_raw, '-', 'Color', [0.70 0.78 0.88], 'LineWidth', 1.0); hold on;
plot(t_sec, pre.z_lpf, 'b-', 'LineWidth', 1.8);
plot(t_sec(ds_i), pre.z_lpf(ds_i), 'ro', 'MarkerSize', 5, 'MarkerFaceColor', [0.90 0.22 0.18]);
yline(0, 'k:', 'HandleVisibility', 'off');
grid on;
xlabel('Time (s)', 'FontSize', 10);
ylabel('Zero-Mean RSS (dB)', 'FontSize', 10);
gate_tag = ternary(pre.gate_pass, 'ACCEPT', ['REFUSE (' pre.gate_reason ')']);
title(sprintf('[%s] Stage 1-2: Local RSS Filtering & T_c Resampling (D = %d, T_p = %.2f s) | Gate: %s', ...
    role, D, D / pre.probe_rate_hz, gate_tag), 'FontSize', 11, 'FontWeight', 'bold');
legend('Raw Zero-Mean RSS', sprintf('LPF RSS (%s, f_c=%.1f Hz)', pre.opts.lpf_type, pre.opts.lpf_cutoff_hz), ...
    sprintf('T_c-Resampled Points (%d pts)', numel(ds_i)), 'Location', 'best');

% --- Panel 2: ACF & Coherence Time Tc + Randomness Gate ---
subplot(3, 2, 3);
plot(pre.lags_sec, pre.acf_raw, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 3.5); hold on;
plot(pre.lags_sec, pre.acf_lpf, 'm--', 'LineWidth', 1.5);
yline(exp(-1), 'r--', 'LineWidth', 1.4);
xline(pre.tc_sec, 'g-.', 'LineWidth', 1.5);
xline(D / pre.probe_rate_hz, 'k:', 'LineWidth', 1.6);
grid on; ylim([-0.3 1.08]);
xlabel('Lag \Delta t (s)', 'FontSize', 10);
ylabel('ACF R(\Delta t)', 'FontSize', 10);
title(sprintf('Temporal Autocorrelation (T_c = %.2f s, std = %.2f dB, rng = %.1f dB)', ...
    pre.tc_sec, pre.std_db, pre.range_db), 'FontSize', 10.5, 'FontWeight', 'bold');
legend('Raw ACF', 'LPF ACF', '1/e Threshold', sprintf('T_c = %.2fs', pre.tc_sec), ...
    sprintf('T_p = %.2fs', D / pre.probe_rate_hz), 'Location', 'northeast', 'FontSize', 8);

% --- Panel 3: Randomness Gate 檢核表 ---
subplot(3, 2, 4);
vals   = [pre.std_db / max(pre.opts.gate_min_std, 1e-6), ...
          pre.range_db / max(pre.opts.gate_min_range, 1e-6), ...
          pre.opts.gate_max_tc_s / max(pre.tc_sec, 1e-3)];
vals_c = min(vals, 3.0);
hb = bar(1:3, vals_c, 0.55);
hb.FaceColor = 'flat';
for k = 1:3
    if vals(k) >= 1.0
        hb.CData(k, :) = [0.16 0.64 0.36];
    else
        hb.CData(k, :) = [0.85 0.25 0.22];
    end
end
hold on; yline(1.0, 'r--', 'LineWidth', 1.5);
grid on; ylim([0 3.2]);
xticks(1:3);
xticklabels({sprintf('Std\n(%.2f / %.1f dB)', pre.std_db, pre.opts.gate_min_std), ...
             sprintf('Range\n(%.1f / %.1f dB)', pre.range_db, pre.opts.gate_min_range), ...
             sprintf('Speed 1/T_c\n(T_c=%.2f / %.1fs)', pre.tc_sec, pre.opts.gate_max_tc_s)});
ylabel('Margin Ratio (>= 1.0 PASS)', 'FontSize', 9.5);
title(sprintf('Randomness Gate Check -> [%s]', ternary(pre.gate_pass, 'PASS', 'REFUSE')), ...
    'FontSize', 10.5, 'FontWeight', 'bold', ...
    'Color', ternary(pre.gate_pass, [0.10 0.50 0.25], [0.80 0.15 0.15]));

% --- Panel 4: 52-Subcarrier OFDM CSI Heatmap (或 RSS 分佈直方圖) ---
subplot(3, 1, 3);
if strcmp(pre.feature_mode, 'csi') && ~isempty(pre.z_sc_lpf)
    imagesc(t_sec, pre.sc_k, pre.z_sc_lpf);
    set(gca, 'YDir', 'normal');
    colorbar; hold on;
    for j = 1:numel(pre.sel_k)
        yline(pre.sel_k(j), 'w--', 'LineWidth', 0.9, 'Alpha', 0.75);
    end
    xlabel('Time (s)', 'FontSize', 10);
    ylabel('OFDM Subcarrier k', 'FontSize', 10);
    title(sprintf('52-Subcarrier OFDM CSI |H_{LS}(k)|_{dB} (Zero-Mean LPF) — %d Selected Subcarriers (White Lines)', ...
        numel(pre.sel_k)), 'FontSize', 10.5, 'FontWeight', 'bold');
else
    histogram(pre.z_lpf, 24, 'FaceColor', [0.22 0.52 0.80], 'EdgeColor', 'w');
    grid on;
    xlabel('Zero-Mean LPF RSS (dB)', 'FontSize', 10);
    ylabel('Count', 'FontSize', 10);
    title('Local LPF RSS Distribution (RSS Mode)', 'FontSize', 10.5, 'FontWeight', 'bold');
end

save_stage_fig(hfig, save_dir, sprintf('%s_stage2_preprocess.png', lower(role)));
end


%% ========================================================================
%  Figure 2: Stage 3 單端量化、Guard-Band 保護區與公開索引遮罩交集
%  ========================================================================
function hfig = plot_stage3_quantize(role, pre, q_local, q_final, peer_mask, save_dir, fig_vis)
if nargin < 6, save_dir = ''; end
if nargin < 7 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 3: Quantization & Guard-Band', role), fig_vis, [80 70 1120 720]);

x      = double(pre.feat(:));
N_f    = numel(x);
n_show = min(N_f, 160);   % 顯示前 160 個特徵點保持視覺清晰
idx_s  = 1:n_show;
xs     = x(idx_s);

loc_m  = logical(q_local.keep_mask(:));
if isempty(peer_mask)
    peer_m = loc_m;
else
    peer_m = logical(peer_mask(:));
end
L_m    = min([N_f, numel(loc_m), numel(peer_m)]);
loc_m  = loc_m(1:L_m);
peer_m = peer_m(1:L_m);
sh_m   = loc_m & peer_m;

% --- Panel 1: 特徵值 + Guard-Band 保護區 + 保留/丟棄點 ---
subplot(3, 1, 1);
mu_x  = mean(x);
sig_x = std(x);
alpha = q_final.alpha;

if strcmp(q_final.method, '1bit_guard')
    q_hi = mu_x + alpha * sig_x;
    q_lo = mu_x - alpha * sig_x;
    fill([1 n_show n_show 1], [q_lo q_lo q_hi q_hi], [0.95 0.86 0.65], ...
        'EdgeColor', 'none', 'FaceAlpha', 0.45); hold on;
    yline(q_hi, 'r--', 'LineWidth', 1.2);
    yline(q_lo, 'r--', 'LineWidth', 1.2);
else
    x_srt = sort(x);
    qs    = [x_srt(max(1, round(0.25*N_f))), x_srt(max(1, round(0.50*N_f))), x_srt(max(1, round(0.75*N_f)))];
    gb    = 0.5 * alpha * sig_x;
    hold on;
    for j = 1:3
        fill([1 n_show n_show 1], [qs(j)-gb qs(j)-gb qs(j)+gb qs(j)+gb], [0.95 0.86 0.65], ...
            'EdgeColor', 'none', 'FaceAlpha', 0.45);
        yline(qs(j), 'r:', 'LineWidth', 1.0);
    end
end

plot(idx_s, xs, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.9);
is_kept_sh  = sh_m(idx_s);
is_loc_drop = ~loc_m(idx_s);
is_pr_drop  = loc_m(idx_s) & ~peer_m(idx_s);

if strcmp(q_final.method, '1bit_guard')
    k1 = is_kept_sh & (xs >= mu_x);
    k0 = is_kept_sh & (xs <  mu_x);
    h1 = plot(idx_s(k1), xs(k1), 'o', 'Color', [0.10 0.58 0.30], 'MarkerFaceColor', [0.15 0.70 0.38], 'MarkerSize', 5.5);
    h0 = plot(idx_s(k0), xs(k0), 'o', 'Color', [0.12 0.42 0.78], 'MarkerFaceColor', [0.20 0.55 0.88], 'MarkerSize', 5.5);
else
    h1 = plot(idx_s(is_kept_sh), xs(is_kept_sh), 'o', 'Color', [0.10 0.58 0.30], 'MarkerFaceColor', [0.15 0.70 0.38], 'MarkerSize', 5);
    h0 = [];
end
hld = plot(idx_s(is_loc_drop), xs(is_loc_drop), 'kx', 'MarkerSize', 5.5, 'LineWidth', 1.1);
hpd = plot(idx_s(is_pr_drop),  xs(is_pr_drop),  'd', 'Color', [0.90 0.45 0.10], 'MarkerFaceColor', [0.95 0.60 0.20], 'MarkerSize', 5);

grid on; xlim([1 n_show]);
xlabel('Resampled Feature Sample Index', 'FontSize', 10);
ylabel('Normalized Feature Value', 'FontSize', 10);
title(sprintf('[%s] Stage 3: Quantization (%s, \\alpha = %.2f) — Guard-Band & Public Mask Intersection', ...
    role, strrep(q_final.method, '_', '\_'), alpha), 'FontSize', 11, 'FontWeight', 'bold');
if ~isempty(h0)
    legend([h1, h0, hld, hpd], {'Kept Bit = 1', 'Kept Bit = 0', 'Dropped (Local Guard-Band)', 'Dropped (Peer Mask)'}, ...
        'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5);
else
    legend([h1, hld, hpd], {'Kept (2-bit Gray)', 'Dropped (Local Guard-Band)', 'Dropped (Peer Mask)'}, ...
        'Location', 'northeast', 'NumColumns', 3, 'FontSize', 8.5);
end

% --- Panel 2: 公開索引遮罩交集 (Local vs Peer vs Shared) ---
subplot(3, 1, 2);
mask_mat = [double(loc_m(idx_s)).'; double(peer_m(idx_s)).'; double(sh_m(idx_s)).'];
imagesc(idx_s, 1:3, mask_mat);
colormap(gca, [0.92 0.32 0.28; 0.18 0.66 0.40]);
clim([0 1]);
yticks(1:3);
yticklabels({'Local Keep', 'Peer Keep', 'Intersection (A \cap B)'});
xlabel('Feature Sample Index (Green = Keep, Red = Drop — Zero Bit Value Leaked!)', 'FontSize', 9.5);
title(sprintf('Public Guard-Band Mask Intersection: Local=%.1f%%, Peer=%.1f%% -> Shared=%.1f%% (%d / %d samples)', ...
    mean(loc_m)*100, mean(peer_m)*100, q_final.keep_ratio*100, q_final.n_kept_samples, L_m), ...
    'FontSize', 10.5, 'FontWeight', 'bold');

% --- Panel 3: 量化後原始位元條碼 + 0/1 比例 ---
subplot(3, 4, [9 10 11]);
b_show = q_final.bits(1 : min(numel(q_final.bits), 160));
imagesc(1:numel(b_show), 1, b_show);
colormap(gca, [0.18 0.46 0.80; 0.96 0.82 0.22]);
clim([0 1]);
yticks([]);
xlabel(sprintf('First %d Quantized Raw Bits (Blue = 0, Yellow = 1) — Total = %d bits', numel(b_show), q_final.n_bits), 'FontSize', 9.5);
title('Local Quantized Raw Bitstream (Private — Never Transmitted)', 'FontSize', 10.5, 'FontWeight', 'bold');

subplot(3, 4, 12);
p1 = mean(q_final.bits == 1) * 100;
p0 = 100 - p1;
hb = bar([1 2], [p0 p1], 0.55);
hb.FaceColor = 'flat';
hb.CData(1, :) = [0.18 0.46 0.80];
hb.CData(2, :) = [0.96 0.82 0.22];
grid on; ylim([0 100]);
xticks([1 2]); xticklabels({'Bit 0', 'Bit 1'});
ylabel('Ratio (%)');
title(sprintf('0/1 Balance\n%.1f%% / %.1f%%', p0, p1), 'FontSize', 9.5, 'FontWeight', 'bold');

save_stage_fig(hfig, save_dir, sprintf('%s_stage3_quantize.png', lower(role)));
end


%% ========================================================================
%  Figure 3: Stage 4 資訊協商 (Syndrome Encode / Decode 與錯誤更正視覺化)
%  ========================================================================
function hfig = plot_stage4_reconcile(role, rec, save_dir, fig_vis)
if nargin < 3, save_dir = ''; end
if nargin < 4 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 4: Reconciliation (Encode/Decode & ECC)', role), fig_vis, [100 70 1120 680]);

n_blk = rec.n_blocks;
if n_blk == 0 || ~isfield(rec, 'X_blocks') || isempty(rec.X_blocks)
    text(0.5, 0.5, 'No reconciliation blocks available.', 'HorizontalAlignment', 'center', 'FontSize', 13);
    axis off;
    return;
end

X_blk    = rec.X_blocks;
[nb, n]  = size(X_blk);
blk_pass = logical(rec.blk_pass(:));
has_ehat = isfield(rec, 'E_hat') && ~isempty(rec.E_hat);

% --- Panel 1 (左): 區塊逐位元編解碼與錯誤修正矩陣 ---
% 狀態編碼: 0 = Dropped Block (深灰), 1 = Bit 0 (淺藍), 2 = Bit 1 (淺綠), 3 = ECC Fixed Bit Flip (亮紅!)
state_mat = X_blk + 1;   % 1 or 2
for i = 1:nb
    if ~blk_pass(i)
        state_mat(i, :) = 0;
    end
end
if has_ehat
    E_hat = rec.E_hat;
    state_mat(E_hat ~= 0) = 3;
end

subplot(2, 3, [1 2 4 5]);
imagesc(1:n, 1:nb, state_mat);
cmap = [0.35 0.35 0.38; ...   % 0: Dropped block
        0.72 0.85 0.96; ...   % 1: Bit 0 (OK)
        0.58 0.86 0.68; ...   % 2: Bit 1 (OK)
        0.92 0.20 0.18];      % 3: ECC Corrected Bit Error!
colormap(gca, cmap);
clim([0 3]);
xlabel('Bit Position Within Block (1 .. n)', 'FontSize', 10);
ylabel('Block Index (1 .. n_{blocks})', 'FontSize', 10);
if has_ehat
    title(sprintf('[%s] Stage 4: %s Syndrome Decode & Error-Correction Map\n(Light Blue=0, Green=1, RED=ECC Corrected Flip, Gray=CRC Dropped)', ...
        role, upper(rec.method)), 'FontSize', 10.5, 'FontWeight', 'bold');
else
    title(sprintf('[%s] Stage 4: %s Syndrome Encode & Block Survival Map\n(Light Blue=0, Green=1, Gray=Dropped by Peer CRC-8)', ...
        role, upper(rec.method)), 'FontSize', 10.5, 'FontWeight', 'bold');
end
grid on;

% --- Panel 2 (右上): 每個 Block 的 Syndrome (Alice) 或修正錯誤數 (Bob) ---
subplot(2, 3, 3);
if has_ehat && isfield(rec, 'n_err_per_blk')
    stem(1:nb, rec.n_err_per_blk, 'r', 'filled', 'LineWidth', 1.3, 'MarkerSize', 4.5);
    grid on; ylim([0 max(3, max(rec.n_err_per_blk) + 1)]);
    xlabel('Block Index', 'FontSize', 9.5);
    ylabel('Corrected Bits / Block', 'FontSize', 9.5);
    title(sprintf('Bob ECC Corrections per Block\n(Total Fixed = %d bits)', rec.n_err_corrected), ...
        'FontSize', 10, 'FontWeight', 'bold');
elseif isfield(rec, 'syndromes') && ~isempty(rec.syndromes)
    stem(1:numel(rec.syndromes), rec.syndromes, 'b', 'filled', 'LineWidth', 1.2, 'MarkerSize', 4);
    grid on;
    xlabel('Block Index', 'FontSize', 9.5);
    ylabel('Syndrome Value (0..2^r-1)', 'FontSize', 9.5);
    title(sprintf('Alice Public Syndromes S_A = X_A H^T\n(%d blocks transmitted)', numel(rec.syndromes)), ...
        'FontSize', 10, 'FontWeight', 'bold');
else
    axis off;
end

% --- Panel 3 (右下): 區塊存活與 KDR 歸零總覽 ---
subplot(2, 3, 6);
n_ok   = rec.n_blocks_ok;
n_drop = nb - n_ok;
if has_ehat && isfield(rec, 'n_err_per_blk')
    n_zero = nnz(blk_pass.' & (rec.n_err_per_blk == 0));
    n_fix  = nnz(blk_pass.' & (rec.n_err_per_blk > 0));
    cats   = {'0-Err', 'ECC-Fix', 'Drop'};
    vals   = [n_zero, n_fix, n_drop];
    cols   = [0.16 0.64 0.36; 0.93 0.64 0.14; 0.82 0.24 0.22];
else
    cats   = {'Total', 'Pass', 'Drop'};
    vals   = [nb, n_ok, n_drop];
    cols   = [0.22 0.50 0.80; 0.16 0.64 0.36; 0.82 0.24 0.22];
end
hb = bar(1:numel(vals), vals, 0.58);
hb.FaceColor = 'flat';
for k = 1:numel(vals), hb.CData(k, :) = cols(k, :); end
grid on; xticks(1:numel(vals)); xticklabels(cats);
ylabel('Number of Blocks', 'FontSize', 9.5);
est_kdr_str = ternary(isnan(rec.est_raw_kdr), 'N/A', sprintf('%.2f%%', rec.est_raw_kdr*100));
title(sprintf('Survival: %d/%d (%.1f%%)\nEst. Raw KDR=%s -> Final=0%%', ...
    n_ok, nb, 100*n_ok/max(nb,1), est_kdr_str), 'FontSize', 10, 'FontWeight', 'bold');

save_stage_fig(hfig, save_dir, sprintf('%s_stage4_reconcile.png', lower(role)));
end


%% ========================================================================
%  Figure 4: Stage 5–6 隱私放大 (SHA-256)、金鑰矩陣與 NIST SP 800-22
%  ========================================================================
function hfig = plot_stage5_privacy_nist(role, rec, pa, nist, peer_tag, net_kgr_bps, save_dir, fig_vis)
if nargin < 7, save_dir = ''; end
if nargin < 8 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 5-6: Privacy Amp (SHA-256) & NIST', role), fig_vis, [120 70 1120 620]);

tag_match = ~isempty(pa.verify_tag) && strcmp(pa.verify_tag, char(peer_tag));

% --- Panel 1 (左): 最終金鑰 2D 位元矩陣 + 驗證摘要 ---
subplot(1, 2, 1);
kb = pa.key_bits(:);
n_kb = numel(kb);
if n_kb > 0
    n_cols = 16;
    n_rows = ceil(n_kb / n_cols);
    pad_k  = [kb; zeros(n_rows * n_cols - n_kb, 1)];
    K_mat  = reshape(pad_k, n_cols, n_rows).';
    imagesc(1:n_cols, 1:n_rows, K_mat);
    colormap(gca, [0.10 0.16 0.28; 0.18 0.78 0.52]);
    clim([0 1]);
    axis equal tight;
    xlabel('Bit Column (1..16)', 'FontSize', 10);
    ylabel('Row', 'FontSize', 10);
    hex_disp = pa.key_hex;
    if numel(hex_disp) > 32
        hex_disp = [hex_disp(1:32) '...'];
    end
    title(sprintf('[%s] Stage 5: SHA-256 Final Secret Key (%d bits)\n%d Reconciled Bits -> %d Key Bits | Tag: %s [%s]\nKey Hex: %s', ...
        role, n_kb, numel(rec.bits_out), n_kb, pa.verify_tag, ...
        ternary(tag_match, '100% MATCH', 'MISMATCH'), hex_disp), ...
        'FontSize', 9.8, 'FontWeight', 'bold', ...
        'Color', ternary(tag_match, [0.08 0.48 0.24], [0.80 0.15 0.15]));
else
    text(0.5, 0.5, 'Key length = 0', 'HorizontalAlignment', 'center');
    axis off;
end

% --- Panel 2 (右): NIST SP 800-22 p-values ---
subplot(1, 2, 2);
if ~isempty(nist) && nist.n_valid > 0
    pv = nist.p_values(:);
    pv(isnan(pv)) = 0;
    n_t = numel(pv);
    hb  = bar(1:n_t, pv, 0.62);
    hb.FaceColor = 'flat';
    for t = 1:n_t
        if nist.passed(t)
            hb.CData(t, :) = [0.15 0.62 0.38];
        elseif nist.valid(t)
            hb.CData(t, :) = [0.85 0.28 0.24];
        else
            hb.CData(t, :) = [0.75 0.75 0.75];
        end
    end
    hold on; yline(nist.alpha, 'r--', 'LineWidth', 1.6);
    grid on; ylim([0 1.15]);
    xticks(1:n_t); xticklabels(nist.test_names); xtickangle(28);
    ylabel('NIST p-value', 'FontSize', 10);
    title(sprintf('Stage 6: NIST SP 800-22 (%d/%d PASS, %.0f%%) | Net KGR = %.2f bps', ...
        nist.n_passed, nist.n_valid, nist.pass_rate*100, net_kgr_bps), ...
        'FontSize', 10.5, 'FontWeight', 'bold');
    legend('Test p-value (Green=PASS)', sprintf('Threshold (\\alpha = %.2f)', nist.alpha), 'Location', 'north');
else
    text(0.5, 0.5, 'Insufficient key bits for NIST SP 800-22', 'HorizontalAlignment', 'center');
    axis off;
end

save_stage_fig(hfig, save_dir, sprintf('%s_stage5_privacy_nist.png', lower(role)));
end


%% ========================================================================
%  Figure 5A: Stage 7 (Alice 發射端) 明文加密 + OFDM 編碼調變波形
%  ========================================================================
function hfig = plot_stage7_encrypt_tx(role, pt_str, pkt, tx_wave, sys, save_dir, fig_vis)
if nargin < 6, save_dir = ''; end
if nargin < 7 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 7: Encrypt & OFDM TX Encode', role), fig_vis, [90 80 1120 660]);

n_pt = numel(pkt.pt_bytes);
idx  = 1:n_pt;

% --- Panel 1: 明文位元組 vs SHA-256 金鑰流 vs 密文位元組 ---
subplot(2, 1, 1);
plot(idx, double(pkt.pt_bytes),  'b-o', 'LineWidth', 1.6, 'MarkerSize', 5, 'MarkerFaceColor', 'b'); hold on;
plot(idx, double(pkt.keystream), 'g--^', 'LineWidth', 1.1, 'MarkerSize', 4);
plot(idx, double(pkt.cipher),    'r-s', 'LineWidth', 1.6, 'MarkerSize', 5, 'MarkerFaceColor', 'r');
grid on; xlim([1 max(2, n_pt)]); ylim([0 265]);
xlabel('Byte Index', 'FontSize', 10);
ylabel('Byte Value (0..255)', 'FontSize', 10);
title(sprintf('[%s] Stage 7 (TX): SHA-256 CTR Stream Encryption | Plaintext: "%s" (%d bytes)', ...
    role, sanitize_title(pt_str), n_pt), 'FontSize', 11, 'FontWeight', 'bold');
legend('Plaintext (UTF-8 Bytes)', 'SHA-256 CTR Keystream', 'Ciphertext = Plaintext \oplus Keystream', ...
    'Location', 'northeast', 'NumColumns', 3);

% --- Panel 2: 編碼後之加密 OFDM 封包時域波形 (標示 Pad / STS / LTS / Data) ---
subplot(2, 1, 2);
env   = abs(tx_wave);
t_us  = (0:numel(env)-1).' / sys.Fs * 1e6;
plot(t_us, env, 'Color', [0.12 0.45 0.78], 'LineWidth', 1.1); hold on;
t_sts1 = sys.pad_len / sys.Fs * 1e6;
t_lts1 = (sys.pad_len + numel(sys.sts_time)) / sys.Fs * 1e6;
t_dat1 = (sys.pad_len + sys.preamble_len) / sys.Fs * 1e6;
t_dat2 = (sys.pad_len + sys.frame_len) / sys.Fs * 1e6;
xline(t_sts1, 'r--', 'STS', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
xline(t_lts1, 'm--', 'LTS', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
xline(t_dat1, 'g--', 'Encrypted QPSK Data (Hamming 7,4 FEC)', 'LineWidth', 1.3, 'LabelVerticalAlignment', 'bottom');
xline(t_dat2, 'k--', 'Pad', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
grid on; xlim([0 t_us(end)]);
xlabel('Time (\mus)', 'FontSize', 10);
ylabel('|x(t)| Amplitude', 'FontSize', 10);
title(sprintf('Encoded OFDM Frame Sent Over-the-Air @ 925 MHz (Fs=%.1f MSps, Frame=%.2f ms, Cipher=%s...)', ...
    sys.Fs/1e6, sys.frame_len/sys.Fs*1e3, pkt.cipher_hex(1:min(24, numel(pkt.cipher_hex)))), ...
    'FontSize', 10.5, 'FontWeight', 'bold');

save_stage_fig(hfig, save_dir, sprintf('%s_stage7_encrypt_tx.png', lower(role)));
end


%% ========================================================================
%  Figure 5B: Stage 7 (Bob 接收端) 空中 OFDM 星座圖 + FEC 解碼 + Bob/Eve 解密對照
%  ========================================================================
function hfig = plot_stage7_decrypt_rx(role, res_d, dec_bob, dec_eve, save_dir, fig_vis)
if nargin < 5, save_dir = ''; end
if nargin < 6 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 7: OFDM RX Demod, FEC Decode & Decrypt', role), fig_vis, [130 80 1120 660]);

% --- Panel 1 (左上): 實測空中接收等化後 OFDM QPSK 星座圖 ---
subplot(2, 2, 1);
if isfield(res_d, 'Y_final') && ~isempty(res_d.Y_final)
    y = res_d.Y_final(:);
    plot(real(y), imag(y), 'b.', 'MarkerSize', 9); hold on;
    ref = [1+1j, 1-1j, -1+1j, -1-1j] / sqrt(2);
    plot(real(ref), imag(ref), 'ro', 'MarkerSize', 9, 'LineWidth', 1.8);
    xline(0, 'k:'); yline(0, 'k:');
    axis equal; grid on; xlim([-1.6 1.6]); ylim([-1.6 1.6]);
    xlabel('In-Phase (I)', 'FontSize', 10);
    ylabel('Quadrature (Q)', 'FontSize', 10);
    title(sprintf('[%s] Over-the-Air Equalized QPSK Constellation\nSNR = %.1f dB | CFO = %+.0f Hz | Hamming FEC Fixed = %d bits', ...
        role, res_d.snr_db, res_d.cfo_hz, res_d.n_fec_fixed), 'FontSize', 10, 'FontWeight', 'bold');
    legend('Received Symbols', 'Ideal QPSK', 'Location', 'northeast');
else
    axis off;
end

% --- Panel 2 (右上): 密文 vs Bob 正確解密 vs Eve 錯誤金鑰解密 (Byte 分佈) ---
subplot(2, 2, 2);
n_pt = numel(dec_bob.cipher);
idx  = 1:n_pt;
plot(idx, double(dec_bob.cipher),   'k:',  'LineWidth', 1.2); hold on;
plot(idx, double(dec_eve.pt_bytes), 'r--x', 'LineWidth', 1.1, 'MarkerSize', 4.5);
plot(idx, double(dec_bob.pt_bytes), 'g-o', 'LineWidth', 1.7, 'MarkerSize', 5, 'MarkerFaceColor', [0.15 0.70 0.35]);
grid on; xlim([1 max(2, n_pt)]); ylim([0 265]);
xlabel('Byte Index', 'FontSize', 10);
ylabel('Byte Value (0..255)', 'FontSize', 10);
title('Decryption Comparison: Bob (PHY-SKG Key) vs. Eve (Wrong Key)', 'FontSize', 10, 'FontWeight', 'bold');
legend('Over-the-Air Ciphertext', 'Eve Decrypt (Random Noise)', 'Bob Decrypt (Recovered Plaintext)', ...
    'Location', 'northeast', 'FontSize', 8.5);

% --- Panel 3 (下): 解密結果大字報展示面板 (適合現場 Demo 投影) ---
subplot(2, 1, 2);
axis off;
c_disp = dec_bob.cipher_hex;
if numel(c_disp) > 44, c_disp = [c_disp(1:44) '...']; end

rectangle('Position', [0.02 0.06 0.96 0.88], 'Curvature', 0.03, ...
    'FaceColor', [0.97 0.98 1.00], 'EdgeColor', [0.25 0.45 0.72], 'LineWidth', 1.8);
text(0.05, 0.82, 'OVER-THE-AIR ENCRYPTED OFDM DECODE & DECRYPTION SUMMARY', ...
    'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.10 0.25 0.50], 'Interpreter', 'none');
text(0.05, 0.65, sprintf('1. Intercepted Ciphertext (Hex) :  %s', c_disp), ...
    'FontSize', 10.5, 'FontName', 'FixedWidth', 'Color', [0.25 0.25 0.25], 'Interpreter', 'none');
text(0.05, 0.45, sprintf('2. [Bob PHY-SKG Key | MAC=%s] :  %s', ...
    ternary(dec_bob.mac_ok, 'PASS', 'FAIL'), dec_bob.plaintext), ...
    'FontSize', 12.5, 'FontWeight', 'bold', ...
    'Color', ternary(dec_bob.mac_ok, [0.08 0.52 0.24], [0.80 0.15 0.15]), 'Interpreter', 'none');
text(0.05, 0.23, sprintf('3. [Eve Wrong Key   | MAC=%s] :  %s', ...
    ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext), ...
    'FontSize', 11, 'FontName', 'FixedWidth', 'Color', [0.78 0.18 0.16], 'Interpreter', 'none');

save_stage_fig(hfig, save_dir, sprintf('%s_stage7_decrypt_rx.png', lower(role)));
end


%% ---------------- 輔助函式 ----------------
function hfig = make_light_fig(name_str, fig_vis, pos)
hfig = figure('Name', name_str, 'Visible', fig_vis, 'Position', pos, 'Color', 'w');
try
    theme(hfig, 'light');
catch
end
end

function v = default_vis()
if usejava('desktop')
    v = 'on';
else
    v = 'off';
end
end

function save_stage_fig(hfig, save_dir, fname)
drawnow;
if isempty(save_dir), return; end
if ~exist(save_dir, 'dir'), mkdir(save_dir); end
out_path = fullfile(save_dir, fname);
try
    exportgraphics(hfig, out_path, 'Resolution', 180);
catch
    saveas(hfig, out_path);
end
end

function s = sanitize_title(str_in)
s = strrep(char(str_in), '_', '\_');
if numel(s) > 48
    s = [s(1:48) '...'];
end
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end
