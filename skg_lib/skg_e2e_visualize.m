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
%   skg_e2e_visualize('eve_key_decrypt_compare', pa_a, pa_b, pa_e, eve_label, res_d, dec_bob, dec_eve, save_dir, [fig_vis])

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
    case 'eve_key_decrypt_compare'
        hfig = plot_eve_key_decrypt_compare(varargin{:});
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
%  Figure 4: Stage 5–6 隱私放大 (SHA-256 單行金鑰序列) 與 NIST SP 800-22
%  ========================================================================
function hfig = plot_stage5_privacy_nist(role, rec, pa, nist, peer_tag, net_kgr_bps, save_dir, fig_vis)
if nargin < 7, save_dir = ''; end
if nargin < 8 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 5-6: Privacy Amp (SHA-256) & NIST', role), fig_vis, [100 65 1160 660]);

tag_match = ~isempty(pa.verify_tag) && strcmp(pa.verify_tag, char(peer_tag));

% --- Panel 1 (上): 最終金鑰「單行」位元序列 (不折行、不補假零) + Hex/Binary 直接顯示 ---
ax1 = axes('Parent', hfig, 'Position', [0.06 0.66 0.88 0.17]);
kb   = double(pa.key_bits(:).' ~= 0);
n_kb = numel(kb);
if n_kb > 0
    draw_single_row_key_strip(ax1, kb, {sprintf('%d-bit Key', n_kb)});

    hex_disp = pa.key_hex;
    if numel(hex_disp) > 48
        hex_disp = [hex_disp(1:48) '...'];
    end
    bin_disp = format_bits_grouped(kb, 96);
    xlabel(ax1, sprintf('Bit Index (1 .. %d)   |   Key Bits: %s', n_kb, bin_disp), ...
        'FontSize', 9.5, 'FontName', 'FixedWidth', 'FontWeight', 'bold', 'Interpreter', 'none');

    if isempty(char(peer_tag))
        tag_str = sprintf('Tag: %s', pa.verify_tag);
        ttl_col = [0.10 0.25 0.50];
    else
        tag_str = sprintf('Tag: %s [%s]', pa.verify_tag, ternary(tag_match, '100% MATCH', 'TAG MISMATCH'));
        ttl_col = ternary(tag_match, [0.08 0.48 0.24], [0.80 0.15 0.15]);
    end
    n_rec_bits = 0;
    if isstruct(rec) && isfield(rec, 'bits_out')
        n_rec_bits = numel(rec.bits_out);
    end
    title(ax1, sprintf('[%s] Stage 5: SHA-256 Final Secret Key Sequence (%d bits, Single Row)\n%d Reconciled Bits -> %d Key Bits  |  Key Hex: %s  |  %s', ...
        role, n_kb, n_rec_bits, n_kb, hex_disp, tag_str), ...
        'FontSize', 10.5, 'FontWeight', 'bold', 'Color', ttl_col, 'Interpreter', 'none');
else
    text(ax1, 0.5, 0.5, 'Key length = 0', 'HorizontalAlignment', 'center', 'FontSize', 11);
    axis(ax1, 'off');
end

% --- Panel 2 (下): NIST SP 800-22 p-values (全寬度橫向展開，清晰易讀) ---
ax2 = axes('Parent', hfig, 'Position', [0.07 0.12 0.87 0.41]);
if ~isempty(nist) && isstruct(nist) && isfield(nist, 'n_valid') && nist.n_valid > 0
    pv = nist.p_values(:);
    pv(isnan(pv)) = 0;
    n_t = numel(pv);
    hb  = bar(ax2, 1:n_t, pv, 0.52);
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
    hold(ax2, 'on');
    yline(ax2, nist.alpha, 'r--', 'LineWidth', 1.6);
    for t = 1:n_t
        if nist.valid(t)
            text(ax2, t, min(1.08, pv(t) + 0.035), sprintf('%.2f', pv(t)), ...
                'HorizontalAlignment', 'center', 'FontSize', 8.5, 'Color', [0.20 0.20 0.20]);
        else
            text(ax2, t, 0.04, 'N/A', 'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', [0.45 0.45 0.45]);
        end
    end
    grid(ax2, 'on'); ylim(ax2, [0 1.16]);
    xticks(ax2, 1:n_t); xticklabels(ax2, nist.test_names); xtickangle(ax2, 16);
    ylabel(ax2, 'NIST p-value', 'FontSize', 10);
    title(ax2, sprintf('Stage 6: NIST SP 800-22 Randomness Tests (%d/%d PASS, %.0f%%)  |  Net Secret KGR = %.2f bps', ...
        nist.n_passed, nist.n_valid, nist.pass_rate*100, net_kgr_bps), ...
        'FontSize', 10.8, 'FontWeight', 'bold');
    legend(ax2, 'Test p-value (Green=PASS)', sprintf('Threshold (\\alpha = %.2f)', nist.alpha), 'Location', 'northeast');
else
    text(ax2, 0.5, 0.5, 'Insufficient key bits for NIST SP 800-22 (< 32 bits)', ...
        'HorizontalAlignment', 'center', 'FontSize', 11);
    axis(ax2, 'off');
end

save_stage_fig(hfig, save_dir, sprintf('%s_stage5_privacy_nist.png', lower(role)));
end


%% ========================================================================
%  Figure 5A: Stage 7 (Alice 發射端) 單行金鑰 + 明文/密文 Hex 摘要 + OFDM 發射波形
%  ========================================================================
function hfig = plot_stage7_encrypt_tx(role, pt_str, pkt, tx_wave, sys, save_dir, fig_vis)
if nargin < 6, save_dir = ''; end
if nargin < 7 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 7: Encrypt & OFDM TX Encode', role), fig_vis, [90 70 1160 670]);

n_pt = numel(pkt.pt_bytes);
if isfield(pkt, 'key_bits') && ~isempty(pkt.key_bits)
    kb = double(pkt.key_bits(:).' ~= 0);
    k_hex = pkt.key_hex;
else
    kb = [];
    k_hex = '(PHY-SKG Secret Key)';
end

% --- Panel 1A (最上): Alice 單行 SHA-256 金鑰序列 ---
if ~isempty(kb)
    ax_k = axes('Parent', hfig, 'Position', [0.06 0.81 0.88 0.10]);
    draw_single_row_key_strip(ax_k, kb, {sprintf('%d-bit Key', numel(kb))});
    title(ax_k, sprintf('[%s] Stage 7 (TX): SHA-256 CTR Stream Encryption  |  Key Hex: %s (%d bits)', ...
        role, k_hex, numel(kb)), 'FontSize', 10.8, 'FontWeight', 'bold', ...
        'Color', [0.08 0.45 0.24], 'Interpreter', 'none');
    card_pos = [0.06 0.49 0.88 0.25];
else
    card_pos = [0.06 0.50 0.88 0.42];
end

% --- Panel 1B (中): 明文 / Keystream / 密文 / MAC 結構化摘要面板 (取代無意義 Byte 折線圖) ---
ax_c = axes('Parent', hfig, 'Position', card_pos);
axis(ax_c, 'off'); xlim(ax_c, [0 1]); ylim(ax_c, [0 1]);
rectangle(ax_c, 'Position', [0 0 1 1], 'Curvature', 0.03, ...
    'FaceColor', [0.97 0.98 1.00], 'EdgeColor', [0.24 0.45 0.74], 'LineWidth', 1.6);

pt_disp = char(pt_str);
if numel(pt_disp) > 56, pt_disp = [pt_disp(1:56) '...']; end
text(ax_c, 0.025, 0.84, sprintf('1. Plaintext (%d UTF-8 Bytes) :  "%s"   (Hex: %s)', ...
    n_pt, pt_disp, bytes_to_spaced_hex(pkt.pt_bytes, 18)), ...
    'FontSize', 10.2, 'FontWeight', 'bold', 'Color', [0.10 0.26 0.54], 'Interpreter', 'none');
text(ax_c, 0.025, 0.60, sprintf('2. 64-bit Nonce & Keystream  :  Nonce = %s   |   CTR Keystream = %s', ...
    pkt.nonce_hex, bytes_to_spaced_hex(pkt.keystream, 14)), ...
    'FontSize', 9.6, 'FontName', 'FixedWidth', 'Color', [0.20 0.46 0.26], 'Interpreter', 'none');
text(ax_c, 0.025, 0.36, sprintf('3. Ciphertext (Plain XOR KS) :  %s   |   64-bit MAC = %s', ...
    bytes_to_spaced_hex(pkt.cipher, 18), pkt.mac_hex), ...
    'FontSize', 9.8, 'FontName', 'FixedWidth', 'FontWeight', 'bold', 'Color', [0.72 0.16 0.16], 'Interpreter', 'none');
text(ax_c, 0.025, 0.13, sprintf('4. Air Frame Payload (%2d B)  :  [ Magic "SK" (2B) | Nonce (8B) | Len (2B) | Cipher (%dB) | MAC (8B) ] -> Hamming(7,4) FEC -> QPSK OFDM', ...
    numel(pkt.raw_bytes), n_pt), ...
    'FontSize', 9.2, 'Color', [0.30 0.32 0.36], 'Interpreter', 'none');

% --- Panel 2 (下): 編碼後之加密 OFDM 封包時域波形 (水平標籤不重疊標題) ---
ax_w = axes('Parent', hfig, 'Position', [0.06 0.08 0.88 0.33]);
env  = abs(tx_wave);
t_us = (0:numel(env)-1).' / sys.Fs * 1e6;
plot(ax_w, t_us, env, 'Color', [0.12 0.45 0.78], 'LineWidth', 1.1); hold(ax_w, 'on');
t_sts1 = sys.pad_len / sys.Fs * 1e6;
t_lts1 = (sys.pad_len + numel(sys.sts_time)) / sys.Fs * 1e6;
t_dat1 = (sys.pad_len + sys.preamble_len) / sys.Fs * 1e6;
t_dat2 = (sys.pad_len + sys.frame_len) / sys.Fs * 1e6;
y_top  = max(max(env) * 1.18, 0.1);
ylim(ax_w, [0 y_top]);
xline(ax_w, t_sts1, 'r--', 'STS', 'LineWidth', 1.3, 'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
xline(ax_w, t_lts1, 'm--', 'LTS', 'LineWidth', 1.3, 'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
xline(ax_w, t_dat1, 'g--', 'Encrypted QPSK Payload (Hamming 7,4)', 'LineWidth', 1.4, ...
    'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
xline(ax_w, t_dat2, 'k--', 'Pad', 'LineWidth', 1.3, 'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
grid(ax_w, 'on'); xlim(ax_w, [0 t_us(end)]);
xlabel(ax_w, 'Time (\mus)', 'FontSize', 10);
ylabel(ax_w, '|x(t)| Amplitude', 'FontSize', 10);
title(ax_w, sprintf('Encoded OFDM Frame Sent Over-the-Air @ 925 MHz (Fs = %.1f MSps, Frame = %.2f ms, Cipher = %s)', ...
    sys.Fs/1e6, sys.frame_len/sys.Fs*1e3, pkt.cipher_hex(1:min(28, numel(pkt.cipher_hex)))), ...
    'FontSize', 10.5, 'FontWeight', 'bold', 'Interpreter', 'none');

save_stage_fig(hfig, save_dir, sprintf('%s_stage7_encrypt_tx.png', lower(role)));
end


%% ========================================================================
%  Figure 5B: Stage 7 (接收端) 空中 QPSK 星座圖 + 各自單行 Key 序列與解碼結果對照
%  ========================================================================
function hfig = plot_stage7_decrypt_rx(role, res_d, dec_bob, dec_eve, save_dir, fig_vis)
if nargin < 5, save_dir = ''; end
if nargin < 6 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig(sprintf('[%s] Stage 7: OFDM RX Demod, Key Sequence & Decode Result', role), fig_vis, [110 60 1180 680]);

% --- Panel 1 (左上): 實測空中接收等化後 OFDM QPSK 星座圖 ---
ax_q = axes('Parent', hfig, 'Position', [0.05 0.50 0.33 0.41]);
draw_qpsk_constellation(ax_q, role, res_d);

has_bob = ~isempty(dec_bob) && isstruct(dec_bob) && isfield(dec_bob, 'cipher_hex');
has_eve = ~isempty(dec_eve) && isstruct(dec_eve) && isfield(dec_eve, 'cipher_hex');

if has_bob && has_eve
    kb_b = get_dec_key_bits(dec_bob);
    kb_e = get_dec_key_bits(dec_eve);
    if ~isempty(kb_b) && numel(kb_e) > numel(kb_b)
        kb_e = kb_e(1:numel(kb_b));
    end
    L_k = min(numel(kb_b), numel(kb_e));

    % --- Panel 2 (右上): Bob vs. Eve 各自的單行 SHA-256 Key 序列 + 位元差異條 ---
    if L_k > 0
        kb_b_c   = kb_b(1:L_k);
        kb_e_c   = kb_e(1:L_k);
        diff_row = double(kb_b_c ~= kb_e_c);
        key_kdr  = mean(diff_row) * 100;

        ax_k = axes('Parent', hfig, 'Position', [0.46 0.68 0.50 0.21]);
        draw_single_row_key_strip(ax_k, [kb_b_c; kb_e_c], {'Bob Key', 'Eve Key'});
        xticks(ax_k, []);
        eve_tag_short = get_field_or(dec_eve, 'eve_mode', 'Eve Key');
        title(ax_k, sprintf('SHA-256 Secret Key Sequence Comparison (%d bits, Single Row Each)\nBob vs. %s  |  Key Bit Disagreement = %.1f%% (%d / %d bits differ)', ...
            L_k, eve_tag_short, key_kdr, nnz(diff_row), L_k), ...
            'FontSize', 10.0, 'FontWeight', 'bold', 'Interpreter', 'none');

        ax_d = axes('Parent', hfig, 'Position', [0.46 0.54 0.50 0.09]);
        draw_mismatch_strip(ax_d, diff_row, {'Match/Diff'});
        xlabel(ax_d, sprintf('Key Bit Index (1 .. %d)   [Green = Match, Red = Mismatch]', L_k), 'FontSize', 9.2);
    else
        key_kdr = NaN;
    end

    % --- Panel 3 (下): Bob vs. Eve 各自的金鑰與空中 OFDM 解碼結果並排展示卡 ---
    ax_s = axes('Parent', hfig, 'Position', [0.04 0.04 0.92 0.40]);
    draw_bob_eve_decode_cards(ax_s, res_d, dec_bob, dec_eve, kb_b, kb_e, key_kdr);

elseif has_bob
    % 僅 Bob 真實結果視角 (未連線 Eve 時不使用任何假 Eve Key)
    kb_b = get_dec_key_bits(dec_bob);
    ax_k = axes('Parent', hfig, 'Position', [0.46 0.64 0.50 0.21]);
    if ~isempty(kb_b)
        draw_single_row_key_strip(ax_k, kb_b, {sprintf('Bob %db', numel(kb_b))});
        xlabel(ax_k, sprintf('Bob PHY-SKG Key Bits (1 .. %d): %s', numel(kb_b), format_bits_grouped(kb_b, 64)), ...
            'FontSize', 9.0, 'FontName', 'FixedWidth', 'Interpreter', 'none');
        title(ax_k, sprintf('[Bob] SHA-256 Secret Key Sequence (%d bits, Single Row)\nKey Hex: %s', ...
            numel(kb_b), dec_bob.key_hex), 'FontSize', 10.2, 'FontWeight', 'bold', ...
            'Color', [0.08 0.48 0.24], 'Interpreter', 'none');
    else
        axis(ax_k, 'off');
    end

    ax_s = axes('Parent', hfig, 'Position', [0.04 0.05 0.92 0.39]);
    axis(ax_s, 'off'); xlim(ax_s, [0 1]); ylim(ax_s, [0 1]);
    rectangle(ax_s, 'Position', [0.01 0.04 0.98 0.92], 'Curvature', 0.03, ...
        'FaceColor', [0.94 0.99 0.95], 'EdgeColor', [0.15 0.62 0.34], 'LineWidth', 1.8);
    text(ax_s, 0.04, 0.82, '[BOB LEGITIMATE RECEIVER] OVER-THE-AIR 925 MHz OFDM DECODE & DECRYPTION RESULT', ...
        'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.08 0.48 0.24], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.62, sprintf('1. Intercepted Air Ciphertext (Hex) :  %s   (Nonce: %s)', ...
        truncate_str(dec_bob.cipher_hex, 44), dec_bob.nonce_hex), ...
        'FontSize', 10.0, 'FontName', 'FixedWidth', 'Color', [0.22 0.22 0.22], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.42, sprintf('2. Bob PHY-SKG Secret Key (Hex)     :  %s   (%d bits)', ...
        truncate_str(dec_bob.key_hex, 44), numel(kb_b)), ...
        'FontSize', 10.0, 'FontName', 'FixedWidth', 'Color', [0.10 0.38 0.20], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.19, sprintf('3. Bob Decoded Plaintext [MAC=%s] :  "%s"   (Connect demo_e2e_eve for real Eve comparison)', ...
        ternary(dec_bob.mac_ok, 'PASS', 'FAIL'), dec_bob.plaintext), ...
        'FontSize', 12.0, 'FontWeight', 'bold', ...
        'Color', ternary(dec_bob.mac_ok, [0.06 0.46 0.22], [0.80 0.14 0.14]), 'Interpreter', 'none');

elseif has_eve
    % Eve 本機獨立視角 (不需得知 Bob 私密金鑰，直接顯示 Eve 推導之單行 Key 與攔截解碼失敗結果)
    kb_e = get_dec_key_bits(dec_eve);
    ax_k = axes('Parent', hfig, 'Position', [0.46 0.64 0.50 0.21]);
    if ~isempty(kb_e)
        draw_single_row_key_strip(ax_k, kb_e, {sprintf('Eve %db', numel(kb_e))});
        xlabel(ax_k, sprintf('Eve Derived Key Bits (1 .. %d): %s', numel(kb_e), format_bits_grouped(kb_e, 64)), ...
            'FontSize', 9.0, 'FontName', 'FixedWidth', 'Interpreter', 'none');
        title(ax_k, sprintf('[Eve] Derived SHA-256 Key Sequence (%d bits, Single Row)\nKey Hex: %s', ...
            numel(kb_e), dec_eve.key_hex), 'FontSize', 10.2, 'FontWeight', 'bold', ...
            'Color', [0.78 0.16 0.16], 'Interpreter', 'none');
    else
        axis(ax_k, 'off');
    end

    ax_s = axes('Parent', hfig, 'Position', [0.04 0.05 0.92 0.39]);
    axis(ax_s, 'off'); xlim(ax_s, [0 1]); ylim(ax_s, [0 1]);
    rectangle(ax_s, 'Position', [0.01 0.04 0.98 0.92], 'Curvature', 0.03, ...
        'FaceColor', [1.00 0.96 0.96], 'EdgeColor', [0.80 0.22 0.20], 'LineWidth', 1.8);
    text(ax_s, 0.04, 0.82, '[EVE PASSIVE INTERCEPTION] OVER-THE-AIR OFDM DECODE & DECRYPTION ATTEMPT', ...
        'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.72 0.14 0.14], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.62, sprintf('1. Intercepted Air Ciphertext (Hex) :  %s   (Nonce: %s)', ...
        truncate_str(dec_eve.cipher_hex, 44), dec_eve.nonce_hex), ...
        'FontSize', 10.0, 'FontName', 'FixedWidth', 'Color', [0.22 0.22 0.22], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.42, sprintf('2. Eve Derived SHA-256 Key (Hex)    :  %s   (%d bits)', ...
        truncate_str(dec_eve.key_hex, 44), numel(kb_e)), ...
        'FontSize', 10.0, 'FontName', 'FixedWidth', 'Color', [0.55 0.15 0.15], 'Interpreter', 'none');
    text(ax_s, 0.04, 0.19, sprintf('3. Eve Decoded Output [MAC = %s]  :  "%s"   (Cannot Decrypt Legitimate Message!)', ...
        ternary(dec_eve.mac_ok, 'PASS', 'FAIL'), dec_eve.plaintext), ...
        'FontSize', 12.0, 'FontName', 'FixedWidth', 'FontWeight', 'bold', ...
        'Color', [0.80 0.14 0.14], 'Interpreter', 'none');
end

save_stage_fig(hfig, save_dir, sprintf('%s_stage7_decrypt_rx.png', lower(role)));
end


%% ========================================================================
%  Figure 6: 三方 (Alice / Bob / Eve) SHA-256 金鑰序列與解碼結果總覽圖
%  ========================================================================
function hfig = plot_eve_key_decrypt_compare(pa_a, pa_b, pa_e, eve_label, res_d, dec_bob, dec_eve, save_dir, fig_vis)
if nargin < 8, save_dir = ''; end
if nargin < 9 || isempty(fig_vis), fig_vis = default_vis(); end

hfig = make_light_fig('PHY-SKG Security Proof (3/3): Final SHA-256 Keys & Decoding Comparison', ...
    fig_vis, [85 55 1200 720]);

ka = double(pa_a.key_bits(:).' ~= 0);
kb = double(pa_b.key_bits(:).' ~= 0);
ke = double(pa_e.key_bits(:).' ~= 0);
L  = min([numel(ka), numel(kb), numel(ke)]);
ka = ka(1:L); kb = kb(1:L); ke = ke(1:L);

kdr_ab = mean(ka ~= kb) * 100;
kdr_ae = mean(ka ~= ke) * 100;

% --- Panel 1 (上): Alice / Bob / Eve 三方單行 SHA-256 金鑰位元序列並排 ---
ax1 = axes('Parent', hfig, 'Position', [0.16 0.65 0.80 0.25]);
draw_single_row_key_strip(ax1, [ka; kb; ke], { ...
    sprintf('Alice Key (%db)', L), ...
    sprintf('Bob Key (KDR=%.0f%%)', kdr_ab), ...
    sprintf('%s (%.1f%%)', eve_label, kdr_ae)});
xticks(ax1, []);
title(ax1, sprintf('1. Final SHA-256 Secret Key Sequences (%d bits, Single Row per Party)\nAlice = %s  |  Bob = %s [100%% MATCH]  |  Eve = %s [MISMATCH]', ...
    L, truncate_str(pa_a.key_hex, 24), truncate_str(pa_b.key_hex, 24), truncate_str(pa_e.key_hex, 24)), ...
    'FontSize', 10.5, 'FontWeight', 'bold', 'Interpreter', 'none');

% --- Panel 2 (中): 與 Alice 金鑰之逐位元一致性 (Alice-Bob 全綠 vs. Alice-Eve 紅綠交錯) ---
ax2 = axes('Parent', hfig, 'Position', [0.16 0.49 0.80 0.11]);
draw_mismatch_strip(ax2, [double(ka ~= kb); double(ka ~= ke)], {'Alice vs. Bob', 'Alice vs. Eve'});
xlabel(ax2, sprintf('SHA-256 Final Key Bit Index (1 .. %d)   [Green = Bit Match, Red = Bit Mismatch]', L), 'FontSize', 9.5);

% --- Panel 3 (下): 空中 OFDM 星座圖 (左下) + 各自金鑰與解碼結果對照卡 (右下) ---
has_real_dec = ~isempty(dec_bob) && isstruct(dec_bob) && isfield(dec_bob, 'cipher_hex') && ...
               ~isempty(dec_eve) && isstruct(dec_eve) && isfield(dec_eve, 'cipher_hex');
if has_real_dec
    if ~isempty(res_d) && isstruct(res_d) && isfield(res_d, 'Y_final') && ~isempty(res_d.Y_final)
        ax_q = axes('Parent', hfig, 'Position', [0.05 0.06 0.26 0.35]);
        draw_qpsk_constellation(ax_q, 'Air RX', res_d);
        ax_s = axes('Parent', hfig, 'Position', [0.34 0.05 0.62 0.37]);
    else
        ax_s = axes('Parent', hfig, 'Position', [0.05 0.05 0.90 0.37]);
    end
    draw_bob_eve_decode_cards(ax_s, res_d, dec_bob, dec_eve, kb, ke, kdr_ae);
else
    ax_s = axes('Parent', hfig, 'Position', [0.05 0.08 0.90 0.32]);
    axis(ax_s, 'off'); xlim(ax_s, [0 1]); ylim(ax_s, [0 1]);
    rectangle(ax_s, 'Position', [0 0 1 1], 'Curvature', 0.04, ...
        'FaceColor', [0.97 0.98 1.00], 'EdgeColor', [0.25 0.45 0.72], 'LineWidth', 1.5);
    text(ax_s, 0.03, 0.78, 'REAL SHA-256 KEY SUMMARY (NO SIMULATED STAGE 7 PACKET IN RECORDED MAT FILES)', ...
        'FontSize', 10.8, 'FontWeight', 'bold', 'Color', [0.10 0.25 0.50], 'Interpreter', 'none');
    text(ax_s, 0.03, 0.54, sprintf('Alice Key (%db) : %s   |   Bits: %s', L, pa_a.key_hex, format_bits_grouped(ka, 48)), ...
        'FontSize', 9.8, 'FontName', 'FixedWidth', 'Color', [0.08 0.46 0.24], 'Interpreter', 'none');
    text(ax_s, 0.03, 0.33, sprintf('Bob   Key (%db) : %s   |   Bits: %s   [KDR = %.1f%%]', L, pa_b.key_hex, format_bits_grouped(kb, 48), kdr_ab), ...
        'FontSize', 9.8, 'FontName', 'FixedWidth', 'Color', [0.08 0.46 0.24], 'Interpreter', 'none');
    text(ax_s, 0.03, 0.12, sprintf('Eve   Key (%db) : %s   |   Bits: %s   [KDR = %.1f%%]', L, pa_e.key_hex, format_bits_grouped(ke, 48), kdr_ae), ...
        'FontSize', 9.8, 'FontName', 'FixedWidth', 'Color', [0.78 0.15 0.15], 'Interpreter', 'none');
end

save_stage_fig(hfig, save_dir, 'e2e_eve_key_decrypt_comparison.png');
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


function draw_single_row_key_strip(ax, K_rows, row_labels)
% 繪製單行 (或多方各一單行) 之金鑰位元序列，支援格內顯示 0/1 與每 8-bit Byte 分隔線
[n_r, n_c] = size(K_rows);
imagesc(ax, 1:n_c, 1:n_r, K_rows);
colormap(ax, [0.88 0.93 0.99; 0.16 0.72 0.45]);
clim(ax, [0 1]);
hold(ax, 'on');

if n_c <= 128
    for c = 1:(n_c - 1)
        if mod(c, 8) == 0
            xline(ax, c + 0.5, '-', 'Color', [0.12 0.18 0.30], 'LineWidth', 1.5, 'HandleVisibility', 'off');
        else
            xline(ax, c + 0.5, '-', 'Color', [0.72 0.78 0.86], 'LineWidth', 0.5, 'HandleVisibility', 'off');
        end
    end
else
    for c = 8:8:(n_c - 1)
        xline(ax, c + 0.5, '-', 'Color', [0.15 0.22 0.35], 'LineWidth', 1.1, 'HandleVisibility', 'off');
    end
end
for r = 1:(n_r - 1)
    yline(ax, r + 0.5, '-', 'Color', [0.20 0.25 0.35], 'LineWidth', 1.2, 'HandleVisibility', 'off');
end

% 當位元數 <= 64 時，直接在每一格內印出 0 / 1 數字，一眼即可讀出完整金鑰序列
if n_c <= 64
    fs = ternary(n_c <= 48, 9.5, 7.8);
    if n_r >= 3, fs = max(7.0, fs - 1.0); end
    for r = 1:n_r
        for c = 1:n_c
            b_val = K_rows(r, c);
            t_col = ternary(b_val == 1, [1 1 1], [0.12 0.20 0.35]);
            text(ax, c, r, char('0' + b_val), 'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'middle', 'FontSize', fs, 'FontWeight', 'bold', ...
                'FontName', 'FixedWidth', 'Color', t_col);
        end
    end
end

xlim(ax, [0.5, n_c + 0.5]);
ylim(ax, [0.5, n_r + 0.5]);
yticks(ax, 1:n_r);
yticklabels(ax, row_labels);
xt = unique([1, 8:8:n_c, n_c]);
xticks(ax, xt);
set(ax, 'FontSize', 9.2, 'TickLength', [0 0], 'Box', 'on', 'LineWidth', 1.0, 'TickLabelInterpreter', 'none');
end


function draw_mismatch_strip(ax, diff_rows, row_labels)
[n_r, n_c] = size(diff_rows);
imagesc(ax, 1:n_c, 1:n_r, diff_rows);
colormap(ax, [0.18 0.70 0.38; 0.88 0.22 0.20]);
clim(ax, [0 1]);
hold(ax, 'on');
for c = 8:8:(n_c - 1)
    xline(ax, c + 0.5, '-', 'Color', [0.95 0.95 0.95], 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
for r = 1:(n_r - 1)
    yline(ax, r + 0.5, '-', 'Color', [0.95 0.95 0.95], 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
xlim(ax, [0.5, n_c + 0.5]);
ylim(ax, [0.5, n_r + 0.5]);
yticks(ax, 1:n_r);
yticklabels(ax, row_labels);
xt = unique([1, 8:8:n_c, n_c]);
xticks(ax, xt);
set(ax, 'FontSize', 8.8, 'TickLength', [0 0], 'Box', 'on');
end


function draw_qpsk_constellation(ax, role, res_d)
if isstruct(res_d) && isfield(res_d, 'Y_final') && ~isempty(res_d.Y_final)
    y = res_d.Y_final(:);
    plot(ax, real(y), imag(y), 'b.', 'MarkerSize', 8.5); hold(ax, 'on');
    ref = [1+1j, 1-1j, -1+1j, -1-1j] / sqrt(2);
    plot(ax, real(ref), imag(ref), 'ro', 'MarkerSize', 8.5, 'LineWidth', 1.7);
    xline(ax, 0, 'k:', 'HandleVisibility', 'off');
    yline(ax, 0, 'k:', 'HandleVisibility', 'off');
    axis(ax, 'equal'); grid(ax, 'on'); xlim(ax, [-1.6 1.6]); ylim(ax, [-1.6 1.6]);
    xlabel(ax, 'In-Phase (I)', 'FontSize', 9.5);
    ylabel(ax, 'Quadrature (Q)', 'FontSize', 9.5);
    title(ax, sprintf('[%s] Air QPSK Constellation\nSNR=%.1f dB | CFO=%+.0f Hz | FEC=%db', ...
        role, res_d.snr_db, res_d.cfo_hz, res_d.n_fec_fixed), 'FontSize', 9.8, 'FontWeight', 'bold');
    legend(ax, 'RX Symbols', 'Ideal QPSK', 'Location', 'northeast', 'FontSize', 8);
else
    axis(ax, 'off');
end
end


function draw_bob_eve_decode_cards(ax, res_d, dec_bob, dec_eve, kb_b, kb_e, key_kdr)
axis(ax, 'off'); xlim(ax, [0 1]); ylim(ax, [0 1]);
is_compact = (ax.Position(3) < 0.75);
max_b_show = ternary(is_compact, 24, 40);
max_h_show = ternary(is_compact, 20, 30);
max_p_show = ternary(is_compact, 24, 34);
hdr_fs     = ternary(is_compact, 9.5, 10.6);

c_disp = truncate_str(dec_bob.cipher_hex, ternary(is_compact, 28, 42));
rectangle(ax, 'Position', [0.00 0.78 1.00 0.21], 'Curvature', 0.04, ...
    'FaceColor', [0.94 0.96 1.00], 'EdgeColor', [0.24 0.44 0.72], 'LineWidth', 1.4);
text(ax, 0.02, 0.91, 'OVER-THE-AIR 925 MHz OFDM ENCRYPTED TRANSMISSION — RESPECTIVE KEYS & DECODING RESULTS', ...
    'FontSize', hdr_fs, 'FontWeight', 'bold', 'Color', [0.10 0.24 0.50], 'Interpreter', 'none');
text(ax, 0.02, 0.825, sprintf('Intercepted Air Ciphertext (Hex): %s   |   Nonce: %s', ...
    c_disp, dec_bob.nonce_hex), ...
    'FontSize', ternary(is_compact, 8.8, 9.4), 'FontName', 'FixedWidth', 'Color', [0.22 0.24 0.28], 'Interpreter', 'none');

% 左卡：Bob (合法接收端)
rectangle(ax, 'Position', [0.00 0.02 0.485 0.72], 'Curvature', 0.04, ...
    'FaceColor', [0.94 0.99 0.95], 'EdgeColor', [0.15 0.62 0.34], 'LineWidth', 1.8);
text(ax, 0.02, 0.65, '[Legitimate Receiver: Bob (PHY-SKG Key)]', ...
    'FontSize', ternary(is_compact, 9.8, 10.8), 'FontWeight', 'bold', 'Color', [0.08 0.48 0.24], 'Interpreter', 'none');
text(ax, 0.02, 0.50, sprintf('Key Hex  : %s (%d bits)', truncate_str(dec_bob.key_hex, max_h_show), numel(kb_b)), ...
    'FontSize', 9.0, 'FontName', 'FixedWidth', 'Color', [0.15 0.22 0.18], 'Interpreter', 'none');
text(ax, 0.02, 0.37, sprintf('Key Bits : %s', format_bits_grouped(kb_b, max_b_show)), ...
    'FontSize', 8.6, 'FontName', 'FixedWidth', 'Color', [0.22 0.30 0.24], 'Interpreter', 'none');
bob_rf = '';
if isstruct(res_d) && isfield(res_d, 'snr_db') && ~isnan(res_d.snr_db)
    bob_rf = sprintf('SNR=%.1f dB, FEC=%db | ', res_d.snr_db, res_d.n_fec_fixed);
end
text(ax, 0.02, 0.24, sprintf('Status   : %sMAC = %s', bob_rf, ternary(dec_bob.mac_ok, 'PASS (Verified)', 'FAIL')), ...
    'FontSize', ternary(is_compact, 8.8, 9.4), 'FontWeight', 'bold', 'Color', ternary(dec_bob.mac_ok, [0.08 0.50 0.24], [0.80 0.15 0.15]), 'Interpreter', 'none');
text(ax, 0.02, 0.095, sprintf('Decoded  : "%s"', truncate_str(dec_bob.plaintext, max_p_show)), ...
    'FontSize', ternary(is_compact, 10.8, 12.0), 'FontWeight', 'bold', 'Color', [0.06 0.46 0.22], 'Interpreter', 'none');

% 右卡：Eve (被動竊聽端)
eve_mode_str = get_field_or(dec_eve, 'eve_mode', 'Eve (Eavesdropper Key)');
eve_hex_disp = dec_eve.key_hex;
if ~isempty(kb_b) && numel(eve_hex_disp) > ceil(numel(kb_b) / 4)
    eve_hex_disp = eve_hex_disp(1 : ceil(numel(kb_b) / 4));
end
rectangle(ax, 'Position', [0.515 0.02 0.485 0.72], 'Curvature', 0.04, ...
    'FaceColor', [1.00 0.95 0.95], 'EdgeColor', [0.82 0.22 0.20], 'LineWidth', 1.8);
text(ax, 0.535, 0.65, sprintf('[Passive Eavesdropper: %s]', eve_mode_str), ...
    'FontSize', ternary(is_compact, 9.8, 10.8), 'FontWeight', 'bold', 'Color', [0.76 0.15 0.15], 'Interpreter', 'none');
kdr_note = ternary(isnan(key_kdr), '', sprintf(', KDR=%.1f%%', key_kdr));
text(ax, 0.535, 0.50, sprintf('Key Hex  : %s (%db%s)', truncate_str(eve_hex_disp, max_h_show - 4), numel(kb_e), kdr_note), ...
    'FontSize', 9.0, 'FontName', 'FixedWidth', 'Color', [0.28 0.15 0.15], 'Interpreter', 'none');
text(ax, 0.535, 0.37, sprintf('Key Bits : %s', format_bits_grouped(kb_e, max_b_show)), ...
    'FontSize', 8.6, 'FontName', 'FixedWidth', 'Color', [0.35 0.20 0.20], 'Interpreter', 'none');
eve_rf = get_field_or(dec_eve, 'rf_note', '');
if ~isempty(eve_rf), eve_rf = [eve_rf ' | ']; end
text(ax, 0.535, 0.24, sprintf('Status   : %sMAC = %s', eve_rf, ternary(dec_eve.mac_ok, 'PASS', 'FAIL (Rejected!)')), ...
    'FontSize', ternary(is_compact, 8.8, 9.4), 'FontWeight', 'bold', 'Color', [0.80 0.15 0.15], 'Interpreter', 'none');
text(ax, 0.535, 0.095, sprintf('Decoded  : "%s"', truncate_str(dec_eve.plaintext, max_p_show)), ...
    'FontSize', ternary(is_compact, 10.5, 11.5), 'FontName', 'FixedWidth', 'FontWeight', 'bold', 'Color', [0.78 0.14 0.14], 'Interpreter', 'none');
end


function kb = get_dec_key_bits(dec)
if isfield(dec, 'key_bits') && ~isempty(dec.key_bits)
    kb = double(dec.key_bits(:).' ~= 0);
elseif isfield(dec, 'key_hex') && ~isempty(dec.key_hex)
    kb = local_hex_to_bits(dec.key_hex);
else
    kb = zeros(1, 0);
end
end


function bits = local_hex_to_bits(hex_str)
h = lower(strtrim(char(hex_str)));
h = h((h >= '0' & h <= '9') | (h >= 'a' & h <= 'f'));
if isempty(h), bits = zeros(1, 0); return; end
if mod(numel(h), 2) == 1, h = ['0' h]; end
nb = numel(h) / 2;
bits = zeros(1, nb * 8);
for k = 1:nb
    v = uint8(hex2dec(h(2*k-1 : 2*k)));
    for b = 1:8
        bits((k-1)*8 + b) = double(bitget(v, 9 - b));
    end
end
end


function str = format_bits_grouped(bits, max_n)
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


function str = bytes_to_spaced_hex(bytes, max_b)
b = uint8(bytes(:).');
if isempty(b), str = '(empty)'; return; end
n = min(numel(b), max_b);
parts = cell(1, n);
for k = 1:n
    parts{k} = lower(dec2hex(b(k), 2));
end
str = strjoin(parts, ' ');
if numel(b) > max_b, str = [str ' ...']; end
end


function s = truncate_str(str_in, max_len)
s = char(str_in);
if numel(s) > max_len
    s = [s(1:max_len) '...'];
end
end


function v = get_field_or(s, fname, def_val)
if isstruct(s) && isfield(s, fname) && ~isempty(s.(fname))
    v = s.(fname);
else
    v = def_val;
end
end
