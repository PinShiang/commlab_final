function csi = skg_csi_extract(ds, opts)
% SKG_CSI_EXTRACT 從 52-Subcarrier OFDM LTS 通道估測提取 CSI 振幅特徵
%
% 對應 Proposal Exp 3: Extract LTS |H_LS(k)| and compare KGR against RSS
%
% 處理流程:
%   1. 依子載波頻率順序 (-26..-1, +1..+26) 排列 H_alice 與 H_bob
%   2. 取對數振幅 |H_LS(k)|_dB = 20*log10(|H(k)| + eps)
%   3. 各子載波分別去均值與可選 LPF，計算每條子載波的互易性 rho_k 與子載波間相關矩陣
%   4. 依指定子載波數 M 均勻選取 M 條子載波並串接 (交錯時間/頻率) 作為 CSI 特徵序列
%
% 輸入:
%   ds   : skg_load_dataset 回傳之結構
%   opts : struct
%     .num_subcarriers : 選取的子載波數量 M (1..52，預設 8)
%     .lpf_type        : 'butter' | 'movmean' | 'none' (預設 'butter')
%     .lpf_cutoff_hz   : 預設 1.5 Hz
%     .ma_window       : 預設 5
%     .downsample      : 時間軸降取樣步長 D (預設 1；設為依 T_c 算出之 ds_step 以移除時間冗餘)

if nargin < 2, opts = struct(); end
opts = set_default(opts, 'num_subcarriers', 8);
opts = set_default(opts, 'lpf_type',        'butter');
opts = set_default(opts, 'lpf_cutoff_hz',   1.5);
opts = set_default(opts, 'ma_window',       5);
opts = set_default(opts, 'downsample',      1);

% 依子載波實際頻率順序排列 (52 x N_csi)
Ha_ord = ds.Ha(ds.sc_order, :);
Hb_ord = ds.Hb(ds.sc_order, :);

% 轉成 dB 振幅: 20*log10(|H_LS(k)|)
mag_a = 20 * log10(abs(Ha_ord) + 1e-12);
mag_b = 20 * log10(abs(Hb_ord) + 1e-12);

n_sc = size(mag_a, 1);
N    = size(mag_a, 2);

% 每條子載波各自做去均值與 LPF
za_sc = zeros(n_sc, N);
zb_sc = zeros(n_sc, N);
rho_raw_sc = zeros(n_sc, 1);
rho_lpf_sc = zeros(n_sc, 1);

pre_opts.lpf_type      = opts.lpf_type;
pre_opts.lpf_cutoff_hz = opts.lpf_cutoff_hz;
pre_opts.ma_window     = opts.ma_window;
pre_opts.max_acf_lag   = 10;

for k = 1:n_sc
    pk = skg_preprocess(mag_a(k, :).', mag_b(k, :).', ds.probe_rate_hz, pre_opts);
    za_sc(k, :)   = pk.za_lpf.';
    zb_sc(k, :)   = pk.zb_lpf.';
    rho_raw_sc(k) = pk.rho_raw;
    rho_lpf_sc(k) = pk.rho_lpf;
end

% 子載波間頻域相關矩陣 (觀察頻率選擇性衰落與相干頻寬)
sc_corr_mat = corrcoef(za_sc.');

% 均勻挑選 M 條子載波 (盡量拉開子載波間距以減少頻域冗餘)
M = min(n_sc, max(1, round(opts.num_subcarriers)));
if M == 1
    sel_idx = round(n_sc / 2);
else
    sel_idx = unique(round(linspace(1, n_sc, M)));
end
M = numel(sel_idx);

% 依時間軸降取樣 (T_p >= T_c)，移除相鄰探測回合間的時間冗餘
ds_step = max(1, round(opts.downsample));
xa_sel  = za_sc(sel_idx, 1:ds_step:end);
xb_sel  = zb_sc(sel_idx, 1:ds_step:end);

% 確保各子載波方差一致，避免高方差子載波主導全域門檻
for j = 1:M
    sa = std(xa_sel(j, :)); sb = std(xb_sel(j, :));
    if sa > 1e-12, xa_sel(j, :) = xa_sel(j, :) / sa; end
    if sb > 1e-12, xb_sel(j, :) = xb_sel(j, :) / sb; end
end

csi.sc_k          = ds.sc_k;
csi.mag_a_db      = mag_a;
csi.mag_b_db      = mag_b;
csi.za_sc         = za_sc;
csi.zb_sc         = zb_sc;
csi.rho_raw_sc    = rho_raw_sc;
csi.rho_lpf_sc    = rho_lpf_sc;
csi.sc_corr_mat   = sc_corr_mat;
csi.sel_idx       = sel_idx;
csi.sel_k         = ds.sc_k(sel_idx);
csi.M             = M;
csi.downsample    = ds_step;
csi.N_probes_orig = N;
csi.N_probes_ds   = size(xa_sel, 2);
csi.feat_a        = xa_sel(:);   % (M * N_probes_ds) x 1
csi.feat_b        = xb_sel(:);   % (M * N_probes_ds) x 1
csi.N_probes      = N;
csi.rho_feat      = corr_pair(csi.feat_a, csi.feat_b);
end


function r = corr_pair(x, y)
C = corrcoef(x, y);
r = C(1, 2);
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
