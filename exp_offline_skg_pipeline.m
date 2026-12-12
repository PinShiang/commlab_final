%% ========================================================================
%  Offline Full PHY-SKG Pipeline (Exp 1 + Exp 2 + Exp 3 OFDM CSI + NIST)
%  ========================================================================
%  依照 Zhang et al. (IEEE Access 2016) Fig. 4 標準流程，直接使用 dataset1000/*.mat
%  執行完整 6 階段離線 PHY-SKG：
%    Stage 1: Channel Sampling        (讀取實測雙向 RSS & 52-SC CSI, dt ≈ 11.6 ms << Tc)
%    Stage 2: Pre-Processing & Resamp (去均值 + 零相位 LPF + 隨機性門檻 + 依 Tc 降取樣 Tp >= Tc)
%    Stage 3: Quantization            (1-bit Guard-band vs. 2-bit CDF Gray-code)
%    Stage 4: Information Reconcil.   (CRC-only vs. Hamming(7,4) vs. BCH(15,7,2))
%    Stage 5: Privacy Amplification   (Counter-mode SHA-256)
%    Stage 6: Key Verification & NIST (Hash 驗證 + NIST SP 800-22 隨機性測試)
%
%  輸出檔案: results/skg_pipeline/
%    - exp1_nist_randomness.png       (三組 NIST 對照: 未降取樣 vs 依 Tc 降取樣 vs SHA-256 後)
%    - exp2_quantization_tradeoff.png (Guard-band alpha 掃描: 1-bit vs 2-bit KDR/KGR)
%    - exp2_ecc_comparison.png        (CRC vs Hamming(7,4) vs BCH(15,7,2) 糾錯與淨 KGR)
%    - exp3_csi_subcarriers.png       (52 子載波互易性與頻域相關矩陣)
%    - exp3_csi_vs_rss.png            (OFDM CSI 多子載波 vs RSS 之 KGR/KDR 比較)
%    - offline_skg_results.mat        (所有實驗數據彙整)
%  ========================================================================

clear; close all; clc;

this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end
addpath(fullfile(this_dir, 'skg_lib'));

data_dir = fullfile(this_dir, 'dataset1000');
out_dir  = fullfile(this_dir, 'results', 'skg_pipeline');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

fig_vis = 'on';
if ~usejava('desktop')
    fig_vis = 'off';
end

%% ========================================================================
%  共用基準參數設定
%  ========================================================================
pre_opts.lpf_type       = 'butter';
pre_opts.lpf_cutoff_hz  = 1.5;
pre_opts.lpf_order      = 3;
pre_opts.ma_window      = 5;
pre_opts.max_acf_lag    = 45;
pre_opts.gate_min_std   = 1.0;
pre_opts.gate_min_range = 4.0;
pre_opts.gate_max_tc_s  = 2.5;
pre_opts.resample_mult  = 1.0;        % 依相干時間做 Resampling: T_p >= 1.0 * T_c

% 基準 Pipeline (Exp 1): LPF + Tc Downsampling + 1-bit (alpha=0.25) + BCH(15,7,2) + Verify + SHA-256
q_base.method     = '1bit_guard';
q_base.alpha      = 0.25;
q_base.win_len    = 0;

rec_base.method        = 'bch157';
rec_base.verify_blocks = true;

%% 載入全部 16 筆資料並計算前處理與各自相干時間 T_c / 降取樣步長 D
files = dir(fullfile(data_dir, '*.mat'));
if isempty(files), error('找不到 dataset1000/*.mat。'); end
[~, ord] = sort({files.name});
files = files(ord);
n_files = numel(files);

DS  = cell(n_files, 1);
PRE = cell(n_files, 1);
for i = 1:n_files
    DS{i}  = skg_load_dataset(fullfile(files(i).folder, files(i).name));
    PRE{i} = skg_preprocess(DS{i}.ra, DS{i}.rb, DS{i}.probe_rate_hz, pre_opts);
end

%% ========================================================================
%  Part 1 (Exp 1) : 端對端 RSS PHY-SKG Pipeline (含 Tc Downsampling + NIST)
%  ========================================================================
fprintf('\n============================================================================================================================================\n');
fprintf('  Part 1 (Exp 1) : 端對端 RSS PHY-SKG Pipeline (LPF + Tc Resampling Tp>=Tc + 1-bit alpha=%.2f + BCH(15,7,2) + SHA-256)\n', q_base.alpha);
fprintf('============================================================================================================================================\n');
fprintf('%-26s | %-6s | %3s | %5s | %6s | %7s | %7s | %7s | %5s | %6s | %5s | %s\n', ...
    'Scenario', 'Gate', 'D', 'Tp(s)', 'RawBit', 'KDR_raw', 'KDR_ecc', 'KDR_fin', 'KeyB', 'NetKGR', 'Match', 'NIST_Raw(DS) -> Final');
fprintf('%s\n', repmat('-', 1, 140));

E1 = repmat(struct(), n_files, 1);
all_raw_nods_dyn   = [];   % 未降取樣 (D=1, 1-bit Mean) 的原始量化位元
all_raw_ds_dyn     = [];   % 依 Tc 降取樣 (Tp>=Tc, 1-bit Mean) 的原始量化位元
all_raw_ds_cdf_dyn = [];   % 依 Tc 降取樣 (Tp>=Tc, 2-bit CDF Gray) 的原始量化位元 (等機率 0/1)
all_final_ds_dyn   = [];   % 依 Tc 降取樣 + BCH + SHA-256 最終秘密金鑰

for i = 1:n_files
    ds  = DS{i};
    pre = PRE{i};

    % 對照組 (未降取樣 D=1)
    q_nods_opt = q_base;
    q_nods_opt.downsample    = 1;
    q_nods_opt.probe_rate_hz = ds.probe_rate_hz;
    q_nods = skg_quantize(pre.za_lpf, pre.zb_lpf, q_nods_opt);

    % 正式流程 (依相干時間降取樣 D = pre.ds_step, 使 Tp >= Tc)
    q_ds_opt = q_base;
    q_ds_opt.downsample    = pre.ds_step;
    q_ds_opt.probe_rate_hz = ds.probe_rate_hz;
    q   = skg_quantize(pre.za_lpf, pre.zb_lpf, q_ds_opt);

    % 額外比較組 (依相干時間降取樣 + 2-bit CDF Gray 量化，確保 0/1 比例平衡)
    q_cdf_opt = struct('method', '2bit_cdf', 'alpha', 0.15, 'downsample', pre.ds_step, 'probe_rate_hz', ds.probe_rate_hz);
    q_cdf = skg_quantize(pre.za_lpf, pre.zb_lpf, q_cdf_opt);

    rec = skg_reconcile(q.bits_a, q.bits_b, rec_base);

    pa_opts.target_bits = 0;
    pa_opts.secret_rate = rec.sec_rate;
    pa_opts.salt        = ['SKG-DS-' ds.label];
    pa  = skg_privacy_amp(rec.bits_a_out, rec.bits_b_out, pa_opts);

    nist_raw_ds = skg_nist_tests(q.bits_a);
    nist_fin_ds = skg_nist_tests(pa.key_a);

    % 真實淨安全金鑰率 (bits / 實際總量測秒數)
    net_kgr_bps = (pa.n_key_bits / max(ds.N, 1)) * ds.probe_rate_hz;

    E1(i).label        = ds.label;
    E1(i).category     = ds.category;
    E1(i).gate_pass    = pre.gate_pass;
    E1(i).gate_reason  = pre.gate_reason;
    E1(i).ds_step      = pre.ds_step;
    E1(i).tp_sec       = pre.tp_sec;
    E1(i).n_raw_nods   = q_nods.n_bits;
    E1(i).n_raw_bits   = q.n_bits;
    E1(i).kdr_raw      = q.raw_kdr;
    E1(i).kdr_ecc      = rec.kdr_ecc;
    E1(i).kdr_final    = pa.final_kdr;
    E1(i).n_key_bits   = pa.n_key_bits;
    E1(i).net_kgr_bps  = net_kgr_bps;
    E1(i).verified     = pa.verified;
    E1(i).key_match    = pa.key_match;
    E1(i).nist_raw     = nist_raw_ds;
    E1(i).nist_fin     = nist_fin_ds;

    if pre.gate_pass
        gate_str = 'ACCEPT';
        all_raw_nods_dyn   = [all_raw_nods_dyn,   q_nods.bits_a]; %#ok<AGROW>
        all_raw_ds_dyn     = [all_raw_ds_dyn,     q.bits_a];      %#ok<AGROW>
        all_raw_ds_cdf_dyn = [all_raw_ds_cdf_dyn, q_cdf.bits_a];  %#ok<AGROW>
        all_final_ds_dyn   = [all_final_ds_dyn,   pa.key_a];      %#ok<AGROW>
    else
        gate_str = 'REFUSE';
    end

    match_str = 'NO';
    if pa.verified && pa.key_match, match_str = '100%'; end

    fprintf('%-26s | %-6s | %3d | %4.2fs | %6d | %6.2f%% | %6.2f%% | %6.2f%% | %5d | %4.2fbps| %5s | %d/%d (%2.0f%%) -> %d/%d (%3.0f%%)\n', ...
        ds.label, gate_str, pre.ds_step, pre.tp_sec, q.n_bits, q.raw_kdr*100, rec.kdr_ecc*100, pa.final_kdr*100, ...
        pa.n_key_bits, net_kgr_bps, match_str, ...
        nist_raw_ds.n_passed, nist_raw_ds.n_valid, nist_raw_ds.pass_rate*100, ...
        nist_fin_ds.n_passed, nist_fin_ds.n_valid, nist_fin_ds.pass_rate*100);
end
fprintf('%s\n', repmat('=', 1, 140));

% 四組串接長序列 NIST SP 800-22 隨機性對照
nist_pool_nods   = skg_nist_tests(all_raw_nods_dyn);
nist_pool_ds     = skg_nist_tests(all_raw_ds_dyn);
nist_pool_ds_cdf = skg_nist_tests(all_raw_ds_cdf_dyn);
nist_pool_fin    = skg_nist_tests(all_final_ds_dyn);

fprintf('\n[Pooled Dynamic Channels NIST SP 800-22 Four-Way Comparison]\n');
fprintf('  1. Raw Quantized (No Downsampling, 1-bit Mean) [%4d bits]: %d / %d passed (%.1f%%)\n', ...
    nist_pool_nods.n_bits, nist_pool_nods.n_passed, nist_pool_nods.n_valid, nist_pool_nods.pass_rate*100);
fprintf('  2. Raw Quantized (Tc Resampled, 1-bit Mean)    [%4d bits]: %d / %d passed (%.1f%%)\n', ...
    nist_pool_ds.n_bits, nist_pool_ds.n_passed, nist_pool_ds.n_valid, nist_pool_ds.pass_rate*100);
fprintf('  3. Raw Quantized (Tc Resampled, 2-bit CDF)     [%4d bits]: %d / %d passed (%.1f%%)\n', ...
    nist_pool_ds_cdf.n_bits, nist_pool_ds_cdf.n_passed, nist_pool_ds_cdf.n_valid, nist_pool_ds_cdf.pass_rate*100);
fprintf('  4. Final Secret Key (Resampled + SHA-256)      [%4d bits]: %d / %d passed (%.1f%%)\n', ...
    nist_pool_fin.n_bits, nist_pool_fin.n_passed, nist_pool_fin.n_valid, nist_pool_fin.pass_rate*100);
for t = 1:numel(nist_pool_fin.test_names)
    fprintf('    %-24s : No-DS=%6.4f | Tc-1b=%6.4f | Tc-CDF=%6.4f (%4s) | SHA256=%6.4f (%4s)\n', ...
        nist_pool_fin.test_names{t}, nist_pool_nods.p_values(t), nist_pool_ds.p_values(t), ...
        nist_pool_ds_cdf.p_values(t), ternary(nist_pool_ds_cdf.passed(t), 'PASS', 'FAIL'), ...
        nist_pool_fin.p_values(t), ternary(nist_pool_fin.passed(t), 'PASS', 'FAIL'));
end

%% ========================================================================
%  Part 2 (Exp 2) : Quantization (alpha & 1-bit vs 2-bit) & ECC Trade-offs
%                   (全面套用依相干時間 T_c 降取樣 Tp >= Tc)
%  ========================================================================
dyn_indices = find([E1.gate_pass]);
if isempty(dyn_indices)
    dyn_indices = find(strcmp({E1.category}, 'dynamic'));
end
fprintf('\n============================================================================================================================================\n');
fprintf('  Part 2 (Exp 2) : Quantization Guard-band & ECC Trade-offs (含 Tc 降取樣 Tp>=Tc，平均於 %d 組動態場景)\n', numel(dyn_indices));
fprintf('============================================================================================================================================\n');

alpha_grid = 0 : 0.1 : 0.8;
n_a = numel(alpha_grid);

% --- 2A. 掃描 Guard-band alpha: 1-bit vs 2-bit CDF (Raw RSS vs LPF RSS，皆已依 Tc 降取樣) ---
E2.alpha_grid = alpha_grid;
E2.kdr_1bit_raw = zeros(1, n_a);  E2.kgr_1bit_raw = zeros(1, n_a);
E2.kdr_1bit_lpf = zeros(1, n_a);  E2.kgr_1bit_lpf = zeros(1, n_a);
E2.kdr_2bit_raw = zeros(1, n_a);  E2.kgr_2bit_raw = zeros(1, n_a);
E2.kdr_2bit_lpf = zeros(1, n_a);  E2.kgr_2bit_lpf = zeros(1, n_a);

for ai = 1:n_a
    a_val = alpha_grid(ai);
    v_kdr1r = []; v_kgr1r = []; v_kdr1l = []; v_kgr1l = [];
    v_kdr2r = []; v_kgr2r = []; v_kdr2l = []; v_kgr2l = [];

    for idx = dyn_indices
        ds = DS{idx}; pre = PRE{idx};
        D  = pre.ds_step;
        q1 = struct('method', '1bit_guard', 'alpha', a_val, 'downsample', D, 'probe_rate_hz', ds.probe_rate_hz);
        q2 = struct('method', '2bit_cdf',   'alpha', a_val, 'downsample', D, 'probe_rate_hz', ds.probe_rate_hz);

        r1r = skg_quantize(pre.za_raw, pre.zb_raw, q1);
        r1l = skg_quantize(pre.za_lpf, pre.zb_lpf, q1);
        r2r = skg_quantize(pre.za_raw, pre.zb_raw, q2);
        r2l = skg_quantize(pre.za_lpf, pre.zb_lpf, q2);

        v_kdr1r(end+1) = r1r.raw_kdr;     v_kgr1r(end+1) = r1r.raw_kgr_bps; %#ok<AGROW>
        v_kdr1l(end+1) = r1l.raw_kdr;     v_kgr1l(end+1) = r1l.raw_kgr_bps; %#ok<AGROW>
        v_kdr2r(end+1) = r2r.raw_kdr;     v_kgr2r(end+1) = r2r.raw_kgr_bps; %#ok<AGROW>
        v_kdr2l(end+1) = r2l.raw_kdr;     v_kgr2l(end+1) = r2l.raw_kgr_bps; %#ok<AGROW>
    end
    E2.kdr_1bit_raw(ai) = mean(v_kdr1r, 'omitnan'); E2.kgr_1bit_raw(ai) = mean(v_kgr1r, 'omitnan');
    E2.kdr_1bit_lpf(ai) = mean(v_kdr1l, 'omitnan'); E2.kgr_1bit_lpf(ai) = mean(v_kgr1l, 'omitnan');
    E2.kdr_2bit_raw(ai) = mean(v_kdr2r, 'omitnan'); E2.kgr_2bit_raw(ai) = mean(v_kgr2r, 'omitnan');
    E2.kdr_2bit_lpf(ai) = mean(v_kdr2l, 'omitnan'); E2.kgr_2bit_lpf(ai) = mean(v_kgr2l, 'omitnan');
end

fprintf('  [Quantization Sweep — LPF + Tc-Resampled RSS]\n');
fprintf('  alpha | 1-bit KDR | 1-bit KGR(bps) | 2-bit CDF KDR | 2-bit CDF KGR(bps)\n');
for ai = 1:n_a
    fprintf('  %5.2f |  %6.2f%%  |     %6.2f     |    %6.2f%%    |       %6.2f\n', ...
        alpha_grid(ai), E2.kdr_1bit_lpf(ai)*100, E2.kgr_1bit_lpf(ai), ...
        E2.kdr_2bit_lpf(ai)*100, E2.kgr_2bit_lpf(ai));
end

% --- 2B. 資訊協商比較: No ECC vs CRC-only vs Hamming(7,4) vs BCH(15,7,2) ---
op_configs = { ...
    '1-bit Raw (\alpha=0)',     'raw', '1bit_guard', 0.00; ...
    '1-bit LPF (\alpha=0)',     'lpf', '1bit_guard', 0.00; ...
    '2-bit Raw (\alpha=0)',     'raw', '2bit_cdf',   0.00; ...
    '2-bit LPF (\alpha=0)',     'lpf', '2bit_cdf',   0.00; ...
    '2-bit LPF (\alpha=0.15)',  'lpf', '2bit_cdf',   0.15};

ecc_methods = {'none', 'crc', 'hamming74', 'bch157'};
ecc_labels  = {'No ECC', 'CRC-8 Only', 'Hamming (7,4)', 'BCH (15,7,2)'};
n_op  = size(op_configs, 1);
n_ecc = numel(ecc_methods);

E2.op_names     = op_configs(:, 1);
E2.ecc_labels   = ecc_labels;
E2.kdr_pure_ecc = zeros(n_op, n_ecc);
E2.kdr_verified = zeros(n_op, n_ecc);
E2.net_kgr_bps  = zeros(n_op, n_ecc);
E2.blk_survival = zeros(n_op, n_ecc);

fprintf('\n  [Reconciliation Comparison (Tc-Resampled) — Pure ECC KDR / Verified KDR / Net Secret KGR (bps)]\n');
for oi = 1:n_op
    src_mode = op_configs{oi, 2};
    q_meth   = op_configs{oi, 3};
    a_val    = op_configs{oi, 4};

    for ei = 1:n_ecc
        v_kdr_e = []; v_kdr_v = []; v_net = []; v_surv = [];
        for idx = dyn_indices
            ds = DS{idx}; pre = PRE{idx};
            if strcmp(src_mode, 'raw')
                xa = pre.za_raw; xb = pre.zb_raw;
            else
                xa = pre.za_lpf; xb = pre.zb_lpf;
            end
            qo = struct('method', q_meth, 'alpha', a_val, 'downsample', pre.ds_step, 'probe_rate_hz', ds.probe_rate_hz);
            q  = skg_quantize(xa, xb, qo);

            ro = struct('method', ecc_methods{ei}, 'crc_blk_len', 15, 'verify_blocks', true);
            rec = skg_reconcile(q.bits_a, q.bits_b, ro);

            v_kdr_e(end+1) = rec.kdr_ecc;   %#ok<AGROW>
            v_kdr_v(end+1) = rec.kdr_after; %#ok<AGROW>
            v_net(end+1)   = (rec.secret_bits_est / max(ds.N, 1)) * ds.probe_rate_hz; %#ok<AGROW>
            v_surv(end+1)  = rec.n_blocks_ok / max(rec.n_blocks, 1); %#ok<AGROW>
        end
        E2.kdr_pure_ecc(oi, ei) = mean(v_kdr_e, 'omitnan');
        E2.kdr_verified(oi, ei) = mean(v_kdr_v, 'omitnan');
        E2.net_kgr_bps(oi, ei)  = mean(v_net,   'omitnan');
        E2.blk_survival(oi, ei) = mean(v_surv,  'omitnan');
    end

    fprintf('  %-24s | Raw=%5.2f%% | CRC: ver=%4.2f%% (%4.2fbps) | Ham(7,4): ecc=%4.2f%% ver=%4.2f%% (%4.2fbps) | BCH(15,7): ecc=%4.2f%% ver=%4.2f%% (%4.2fbps)\n', ...
        op_configs{oi, 1}, E2.kdr_pure_ecc(oi, 1)*100, ...
        E2.kdr_verified(oi, 2)*100, E2.net_kgr_bps(oi, 2), ...
        E2.kdr_pure_ecc(oi, 3)*100, E2.kdr_verified(oi, 3)*100, E2.net_kgr_bps(oi, 3), ...
        E2.kdr_pure_ecc(oi, 4)*100, E2.kdr_verified(oi, 4)*100, E2.net_kgr_bps(oi, 4));
end

%% ========================================================================
%  Part 3 (Exp 3 CSI) : OFDM 52-Subcarrier CSI |H_LS(k)| vs. RSS (皆含 Tc 降取樣)
%  ========================================================================
fprintf('\n============================================================================================================================================\n');
fprintf('  Part 3 (Exp 3 CSI) : OFDM LTS |H_LS(k)| 多子載波產鑰 vs. RSS (皆套用時間軸 Tc 降取樣，平均於 %d 組動態場景)\n', numel(dyn_indices));
fprintf('============================================================================================================================================\n');

M_grid = [1, 2, 4, 8, 13, 26, 52];
n_m    = numel(M_grid);

E3.M_grid       = M_grid;
E3.raw_kdr      = zeros(1, n_m);
E3.ecc_kdr      = zeros(1, n_m);
E3.fin_kdr      = zeros(1, n_m);
E3.raw_kgr_bps  = zeros(1, n_m);
E3.net_kgr_bps  = zeros(1, n_m);
E3.nist_pass_rt = zeros(1, n_m);

% 基準 RSS (同等條件: LPF + Tc 降取樣 + 1-bit alpha=0.25 + BCH(15,7,2) + SHA-256)
E3.rss_raw_kdr     = mean([E1(dyn_indices).kdr_raw]);
E3.rss_net_kgr_bps = mean([E1(dyn_indices).net_kgr_bps]);

for mi = 1:n_m
    M = M_grid(mi);
    v_rkdr = []; v_ekdr = []; v_fkdr = []; v_rkgr = []; v_nkgr = [];
    pool_csi_fin = [];

    for idx = dyn_indices
        ds  = DS{idx};
        pre = PRE{idx};
        csi_opts = struct('num_subcarriers', M, 'lpf_type', pre_opts.lpf_type, ...
            'lpf_cutoff_hz', pre_opts.lpf_cutoff_hz, 'downsample', pre.ds_step);
        csi = skg_csi_extract(ds, csi_opts);

        % 降取樣已在時間軸套用於 csi_extract，因此此處 downsample = 1
        qc = struct('method', '1bit_guard', 'alpha', 0.25, 'downsample', 1, 'probe_rate_hz', ds.probe_rate_hz);
        q  = skg_quantize(csi.feat_a, csi.feat_b, qc);
        rec = skg_reconcile(q.bits_a, q.bits_b, rec_base);
        pa  = skg_privacy_amp(rec.bits_a_out, rec.bits_b_out, ...
            struct('target_bits', 0, 'secret_rate', rec.sec_rate, 'salt', sprintf('CSI-DS-%s-M%d', ds.label, M)));

        v_rkdr(end+1) = q.raw_kdr; %#ok<AGROW>
        v_ekdr(end+1) = rec.kdr_ecc; %#ok<AGROW>
        v_fkdr(end+1) = pa.final_kdr; %#ok<AGROW>
        v_rkgr(end+1) = (q.n_bits / max(ds.N_csi, 1)) * ds.probe_rate_hz; %#ok<AGROW>
        v_nkgr(end+1) = (pa.n_key_bits / max(ds.N_csi, 1)) * ds.probe_rate_hz; %#ok<AGROW>
        pool_csi_fin  = [pool_csi_fin, pa.key_a]; %#ok<AGROW>
    end
    nt_pool = skg_nist_tests(pool_csi_fin);

    E3.raw_kdr(mi)      = mean(v_rkdr, 'omitnan');
    E3.ecc_kdr(mi)      = mean(v_ekdr, 'omitnan');
    E3.fin_kdr(mi)      = mean(v_fkdr, 'omitnan');
    E3.raw_kgr_bps(mi)  = mean(v_rkgr, 'omitnan');
    E3.net_kgr_bps(mi)  = mean(v_nkgr, 'omitnan');
    E3.nist_pass_rt(mi) = nt_pool.pass_rate;

    fprintf('  CSI M = %2d subcarriers | Raw KDR = %5.2f%% | Post-ECC = %5.2f%% | Final KDR = %4.2f%% | Raw KGR = %5.2f bps | Net KGR = %5.2f bps (%.1fx RSS) | Pooled NIST = %d/%d (%3.0f%%)\n', ...
        M, E3.raw_kdr(mi)*100, E3.ecc_kdr(mi)*100, E3.fin_kdr(mi)*100, ...
        E3.raw_kgr_bps(mi), E3.net_kgr_bps(mi), E3.net_kgr_bps(mi) / max(E3.rss_net_kgr_bps, 1e-6), ...
        nt_pool.n_passed, nt_pool.n_valid, nt_pool.pass_rate*100);
end
fprintf('  [Reference] RSS Single-Scalar Baseline (Tc-Resampled): Raw KDR = %5.2f%%, Net KGR = %5.2f bps\n', ...
    E3.rss_raw_kdr*100, E3.rss_net_kgr_bps);

% 取一筆代表動態場景 (nlos_move_usrp) 繪製子載波詳情圖
csi_demo_idx = find(strcmp({E1.label}, 'nlos_move_usrp_182725'), 1);
if isempty(csi_demo_idx), csi_demo_idx = dyn_indices(1); end
csi_demo = skg_csi_extract(DS{csi_demo_idx}, struct('num_subcarriers', 8, ...
    'lpf_type', pre_opts.lpf_type, 'lpf_cutoff_hz', pre_opts.lpf_cutoff_hz, 'downsample', PRE{csi_demo_idx}.ds_step));

%% ========================================================================
%  繪圖輸出
%  ========================================================================

% --- 圖 1 (Exp 1): 四組 NIST SP 800-22 p-value 對照 ---
fig1 = figure('Name', 'Exp 1 - NIST SP 800-22 Randomness Test (Resampling & CDF Effect)', 'Visible', fig_vis, 'Position', [70 80 1080 560]);
n_t = numel(nist_pool_fin.test_names);
bar_p = [nist_pool_nods.p_values(:), nist_pool_ds.p_values(:), nist_pool_ds_cdf.p_values(:), nist_pool_fin.p_values(:)];
hb = bar(1:n_t, bar_p, 'grouped');
hb(1).FaceColor = [0.85 0.38 0.30];
hb(2).FaceColor = [0.93 0.69 0.13];
hb(3).FaceColor = [0.22 0.55 0.82];
hb(4).FaceColor = [0.15 0.62 0.38];
hold on; grid on;
yline(0.01, 'r--', 'LineWidth', 1.6);
xticks(1:n_t); xticklabels(nist_pool_fin.test_names); xtickangle(24);
ylim([0 1.28]);
ylabel('p-value', 'FontSize', 11);
title('Exp 1: NIST SP 800-22 Randomness — Effect of T_c Resampling, CDF Quantization & SHA-256', 'FontSize', 12, 'FontWeight', 'bold');
legend( ...
    sprintf('1. Raw (No Resampling D=1, 1-bit Mean, %d b) [%d/%d PASS]', nist_pool_nods.n_bits, nist_pool_nods.n_passed, nist_pool_nods.n_valid), ...
    sprintf('2. Raw (T_c Resampled, 1-bit Mean, %d b) [%d/%d PASS]', nist_pool_ds.n_bits, nist_pool_ds.n_passed, nist_pool_ds.n_valid), ...
    sprintf('3. Raw (T_c Resampled, 2-bit CDF Gray, %d b) [%d/%d PASS]', nist_pool_ds_cdf.n_bits, nist_pool_ds_cdf.n_passed, nist_pool_ds_cdf.n_valid), ...
    sprintf('4. Final Key (T_c Resampled + BCH + SHA-256, %d b) [%d/%d PASS]', nist_pool_fin.n_bits, nist_pool_fin.n_passed, nist_pool_fin.n_valid), ...
    'NIST Pass Threshold (\alpha = 0.01)', 'Location', 'north', 'NumColumns', 2, 'FontSize', 8.8);
save_fig(fig1, fullfile(out_dir, 'exp1_nist_randomness.png'));

% --- 圖 2 (Exp 2A): Guard-band alpha 掃描 (1-bit vs 2-bit CDF, 含 Tc 降取樣) ---
fig2 = figure('Name', 'Exp 2 - Quantization Trade-off (Tc-Resampled)', 'Visible', fig_vis, 'Position', [90 70 1080 460]);

subplot(1, 2, 1);
plot(alpha_grid, E2.kdr_1bit_raw*100, 'b--o', 'LineWidth', 1.5, 'MarkerSize', 5); hold on;
plot(alpha_grid, E2.kdr_1bit_lpf*100, 'b-o',  'LineWidth', 2.0, 'MarkerSize', 6, 'MarkerFaceColor', 'b');
plot(alpha_grid, E2.kdr_2bit_raw*100, 'r--s', 'LineWidth', 1.5, 'MarkerSize', 5);
plot(alpha_grid, E2.kdr_2bit_lpf*100, 'r-s',  'LineWidth', 2.0, 'MarkerSize', 6, 'MarkerFaceColor', 'r');
grid on; xlabel('Guard-band Width \alpha', 'FontSize', 11); ylabel('Raw Key Disagreement Rate — KDR (%)', 'FontSize', 11);
title('Exp 2: KDR vs. Guard-band \alpha (T_p \geq T_c)', 'FontSize', 12, 'FontWeight', 'bold');
legend('1-bit (Raw RSS)', '1-bit (LPF RSS)', '2-bit CDF Gray (Raw RSS)', '2-bit CDF Gray (LPF RSS)', 'Location', 'northeast');

subplot(1, 2, 2);
plot(alpha_grid, E2.kgr_1bit_lpf, 'b-o', 'LineWidth', 2.0, 'MarkerSize', 6, 'MarkerFaceColor', 'b'); hold on;
plot(alpha_grid, E2.kgr_2bit_lpf, 'r-s', 'LineWidth', 2.0, 'MarkerSize', 6, 'MarkerFaceColor', 'r');
grid on; xlabel('Guard-band Width \alpha', 'FontSize', 11); ylabel('Raw Key Generation Rate — KGR (bps)', 'FontSize', 11);
title('Exp 2: KGR vs. Guard-band \alpha (LPF + T_p \geq T_c)', 'FontSize', 12, 'FontWeight', 'bold');
legend('1-bit Guard-band', '2-bit CDF (Gray-coded)', 'Location', 'northeast');

save_fig(fig2, fullfile(out_dir, 'exp2_quantization_tradeoff.png'));

% --- 圖 3 (Exp 2B): ECC Reconciliation Comparison (含 Tc 降取樣) ---
fig3 = figure('Name', 'Exp 2 - Reconciliation ECC Comparison (Tc-Resampled)', 'Visible', fig_vis, 'Position', [110 70 1120 480]);

subplot(1, 2, 1);
hb1 = bar(1:n_op, [E2.kdr_pure_ecc(:, 1), E2.kdr_pure_ecc(:, 3), E2.kdr_pure_ecc(:, 4), E2.kdr_verified(:, 4)] * 100, 'grouped');
hb1(1).FaceColor = [0.75 0.75 0.75];
hb1(2).FaceColor = [0.93 0.69 0.13];
hb1(3).FaceColor = [0.00 0.45 0.74];
hb1(4).FaceColor = [0.15 0.60 0.35];
grid on; xticks(1:n_op); xticklabels(E2.op_names); xtickangle(20);
ylim([0 max(E2.kdr_pure_ecc(:) * 100) * 1.35]);
ylabel('Key Disagreement Rate — KDR (%)', 'FontSize', 11);
title('Exp 2: KDR Reduction via Reconciliation (T_p \geq T_c)', 'FontSize', 11.5, 'FontWeight', 'bold');
legend('Before ECC (Raw)', 'Hamming (7,4) Pure', 'BCH (15,7,2) Pure', 'BCH (15,7,2) + Verify (0%)', 'Location', 'northwest');

subplot(1, 2, 2);
hb2 = bar(1:n_op, E2.net_kgr_bps(:, 2:4), 'grouped');
hb2(1).FaceColor = [0.85 0.33 0.10];
hb2(2).FaceColor = [0.93 0.69 0.13];
hb2(3).FaceColor = [0.00 0.45 0.74];
grid on; xticks(1:n_op); xticklabels(E2.op_names); xtickangle(20);
ylim([0 max(max(E2.net_kgr_bps(:, 2:4))) * 1.32]);
ylabel('Net Secret KGR at KDR = 0 (bps)', 'FontSize', 11);
title('Exp 2: Net Secret KGR (T_p \geq T_c, After Leakage)', 'FontSize', 11.5, 'FontWeight', 'bold');
legend('CRC-8 Only (Drop Bad Blocks)', 'Hamming (7,4) + Verify', 'BCH (15,7,2) + Verify', 'Location', 'northwest');

save_fig(fig3, fullfile(out_dir, 'exp2_ecc_comparison.png'));

% --- 圖 4 (Exp 3A): OFDM 52 子載波互易性與頻域相關矩陣 ---
fig4 = figure('Name', 'Exp 3 - OFDM Subcarrier Reciprocity & Correlation', 'Visible', fig_vis, 'Position', [100 80 1120 460]);

subplot(1, 2, 1);
plot(csi_demo.sc_k, csi_demo.rho_raw_sc, 'b--o', 'LineWidth', 1.3, 'MarkerSize', 4); hold on;
plot(csi_demo.sc_k, csi_demo.rho_lpf_sc, 'r-s',  'LineWidth', 1.8, 'MarkerSize', 4.5, 'MarkerFaceColor', 'r');
grid on; xlim([-27 27]); ylim([0.85 1.005]);
xlabel('OFDM Subcarrier Index k', 'FontSize', 11);
ylabel('Subcarrier Reciprocity \rho_k', 'FontSize', 11);
title(sprintf('Exp 3: Per-Subcarrier Reciprocity (%s)', strrep(DS{csi_demo_idx}.label, '_', '\_')), 'FontSize', 11.5, 'FontWeight', 'bold');
legend('Raw |H_{LS}(k)|', 'LPF |H_{LS}(k)|', 'Location', 'southwest');

subplot(1, 2, 2);
corr_abs = abs(csi_demo.sc_corr_mat);
imagesc(csi_demo.sc_k, csi_demo.sc_k, corr_abs);
axis square; colorbar;
c_lo = max(0, floor(min(corr_abs(:)) * 20) / 20);
if c_lo >= 0.99, c_lo = 0.80; end
clim([c_lo 1]);
xlabel('Subcarrier k_1', 'FontSize', 11); ylabel('Subcarrier k_2', 'FontSize', 11);
title(sprintf('Exp 3: Inter-Subcarrier |Corr| (min=%.2f, 5 MHz BW)', min(corr_abs(:))), 'FontSize', 11.5, 'FontWeight', 'bold');

save_fig(fig4, fullfile(out_dir, 'exp3_csi_subcarriers.png'));

% --- 圖 5 (Exp 3B): OFDM CSI vs RSS KGR & KDR (皆含 Tc 降取樣) ---
fig5 = figure('Name', 'Exp 3 - OFDM CSI vs RSS KGR Comparison (Tc-Resampled)', 'Visible', fig_vis, 'Position', [120 80 1050 450]);

subplot(1, 2, 1);
bar_x = 1:(n_m + 1);
kgr_vals = [E3.rss_net_kgr_bps, E3.net_kgr_bps];
hb_c = bar(bar_x, kgr_vals, 0.65);
hb_c.FaceColor = 'flat';
hb_c.CData(1, :) = [0.85 0.33 0.10];
for k = 2:(n_m + 1)
    hb_c.CData(k, :) = [0.00 0.45 0.74];
end
grid on;
x_lbls = [{'RSS'}, arrayfun(@(m) sprintf('CSI M=%d', m), M_grid, 'UniformOutput', false)];
xticks(bar_x); xticklabels(x_lbls); xtickangle(20);
ylabel('Net Secret KGR at KDR = 0 (bps)', 'FontSize', 11);
title('Exp 3: Net Secret KGR — RSS vs. OFDM CSI (T_p \geq T_c)', 'FontSize', 11.5, 'FontWeight', 'bold');

subplot(1, 2, 2);
plot(M_grid, E3.raw_kdr*100, 'b-o', 'LineWidth', 1.8, 'MarkerSize', 6, 'MarkerFaceColor', 'b'); hold on;
plot(M_grid, E3.ecc_kdr*100, 'm--s', 'LineWidth', 1.8, 'MarkerSize', 6);
plot(M_grid, E3.fin_kdr*100, 'g-^', 'LineWidth', 2.0, 'MarkerSize', 6, 'MarkerFaceColor', 'g');
yline(E3.rss_raw_kdr*100, 'r:', 'LineWidth', 1.6);
grid on; xlabel('Number of Selected OFDM Subcarriers (M)', 'FontSize', 11);
ylabel('Key Disagreement Rate — KDR (%)', 'FontSize', 11);
title('Exp 3: OFDM CSI KDR Before / After BCH (15,7,2)', 'FontSize', 11.5, 'FontWeight', 'bold');
legend('CSI Raw KDR', 'CSI Post-BCH Pure KDR', 'CSI Final Verified KDR (0%)', 'RSS Raw KDR', 'Location', 'best');

save_fig(fig5, fullfile(out_dir, 'exp3_csi_vs_rss.png'));

%% 儲存完整數據
save(fullfile(out_dir, 'offline_skg_results.mat'), 'E1', 'E2', 'E3', ...
    'nist_pool_nods', 'nist_pool_ds', 'nist_pool_ds_cdf', 'nist_pool_fin', 'pre_opts', 'q_base', 'rec_base');
fprintf('\n完整離線 PHY-SKG Pipeline (含 Tc 降取樣) 執行完畢！圖表與結果已儲存至：%s\n', out_dir);


function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end


function save_fig(hfig, out_path)
try
    exportgraphics(hfig, out_path, 'Resolution', 200);
catch
    saveas(hfig, out_path);
end
end
