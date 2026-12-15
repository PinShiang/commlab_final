function pre = skg_single_preprocess(rss_vec, H_mat, probe_rate_hz, opts)
% SKG_SINGLE_PREPROCESS 單端即時通道前處理 (供兩台硬體在線獨立執行，不需對方通道資料)
%
% 功能:
%   1. 對本機 RSS 做去均值 + 零相位 LPF (Butterworth / movmean / none)
%   2. 計算 ACF、相干時間 T_c、建議降取樣步長 ds_step (使 T_p >= resample_mult * T_c)
%   3. 執行通道隨機性門檻 (Randomness Gate)：若通道過於靜態則拒絕產鑰
%   4. 提供 extract_feature(pre, ds_step_shared) 方法 (或直接輸出 pre.extract_feat)：
%      當雙端協調出共用的 ds_step_shared 後，依 feature_mode ('csi' 或 'rss') 產出本機特徵向量
%
% 輸入:
%   rss_vec       : 本機實測 RSS 序列 (N x 1 double, dBFS)
%   H_mat         : 本機 52-Subcarrier 複數 CSI 矩陣 (52 x N complex, 依 used_sc=[2:27,39:64] 順序；可為 [])
%   probe_rate_hz : 實際通道探測率 (Hz)
%   opts          : 選項 struct
%     .feature_mode    : 'csi' (預設) | 'rss'
%     .num_subcarriers : CSI 模式挑選之子載波數 M (1..52，預設 13)
%     .lpf_type        : 'butter' (預設) | 'movmean' | 'none'
%     .lpf_cutoff_hz   : 預設 1.5 Hz
%     .lpf_order       : 預設 3
%     .ma_window       : 預設 5
%     .max_acf_lag     : 預設 45
%     .gate_min_std    : 預設 1.0 dB
%     .gate_min_range  : 預設 4.0 dB
%     .gate_max_tc_s   : 預設 2.5 s
%     .resample_mult   : 預設 1.0 (T_p >= 1.0 * T_c)
%     .ds_step_shared  : 若已由雙端協調好降取樣步長 (>0)，直接依此步長產出 pre.feat

if nargin < 4, opts = struct(); end
opts = set_default(opts, 'feature_mode',    'csi');
opts = set_default(opts, 'num_subcarriers', 13);
opts = set_default(opts, 'lpf_type',        'butter');
opts = set_default(opts, 'lpf_cutoff_hz',   1.5);
opts = set_default(opts, 'lpf_order',       3);
opts = set_default(opts, 'ma_window',       5);
opts = set_default(opts, 'max_acf_lag',     45);
opts = set_default(opts, 'gate_min_std',    1.0);
opts = set_default(opts, 'gate_min_range',  4.0);
opts = set_default(opts, 'gate_max_tc_s',   2.5);
opts = set_default(opts, 'resample_mult',   1.0);
opts = set_default(opts, 'ds_step_shared',  0);

r = double(rss_vec(:));
N = numel(r);
if isnan(probe_rate_hz) || probe_rate_hz <= 0
    probe_rate_hz = 20.0;
end

% 1. 去均值與低通濾波
z_raw = r - mean(r);
z_lpf = apply_lpf(z_raw, probe_rate_hz, opts);

% 2. 時間變異性與相干時間 T_c
max_lag = min(opts.max_acf_lag, max(1, N - 2));
acf_raw = compute_acf(z_raw, max_lag);
acf_lpf = compute_acf(z_lpf, max_lag);

[lag_tc, tc_censored]         = find_coherence_lag(acf_raw, max_lag);
[lag_tc_lpf, tc_lpf_censored] = find_coherence_lag(acf_lpf, max_lag);
tc_sec     = lag_tc / probe_rate_hz;
tc_lpf_sec = lag_tc_lpf / probe_rate_hz;

ds_step = max(1, ceil(opts.resample_mult * max(lag_tc, lag_tc_lpf)));
% 避免過度降取樣導致樣本數過少 (保留至少 8 個時間點)
ds_step = min(ds_step, max(1, floor(N / 8)));
tp_sec  = ds_step / probe_rate_hz;

% 3. 通道隨機性門檻 (Randomness Gate)
std_db   = std(z_raw);
range_db = max(z_raw) - min(z_raw);

reasons = {};
if std_db < opts.gate_min_std
    reasons{end+1} = sprintf('std=%.2fdB<%.1f', std_db, opts.gate_min_std); %#ok<AGROW>
end
if range_db < opts.gate_min_range
    reasons{end+1} = sprintf('rng=%.1fdB<%.1f', range_db, opts.gate_min_range); %#ok<AGROW>
end
if tc_sec > opts.gate_max_tc_s
    reasons{end+1} = sprintf('Tc=%.2fs>%.1f', tc_sec, opts.gate_max_tc_s); %#ok<AGROW>
end

pre.N               = N;
pre.probe_rate_hz   = probe_rate_hz;
pre.z_raw           = z_raw;
pre.z_lpf           = z_lpf;
pre.std_db          = std_db;
pre.range_db        = range_db;
pre.lags            = (0:max_lag).';
pre.lags_sec        = pre.lags / probe_rate_hz;
pre.acf_raw         = acf_raw;
pre.acf_lpf         = acf_lpf;
pre.lag_tc          = lag_tc;
pre.tc_sec          = tc_sec;
pre.tc_censored     = tc_censored;
pre.lag_tc_lpf      = lag_tc_lpf;
pre.tc_lpf_sec      = tc_lpf_sec;
pre.tc_lpf_censored = tc_lpf_censored;
pre.ds_step         = ds_step;
pre.tp_sec          = tp_sec;
pre.gate_pass       = isempty(reasons);
if pre.gate_pass
    pre.gate_reason = 'PASS';
else
    pre.gate_reason = strjoin(reasons, '; ');
end
pre.feature_mode    = lower(opts.feature_mode);
pre.opts            = opts;

% 4. 若為 CSI 模式，先對 52 條子載波做順序重排、轉 dB、去均值與 LPF
pre.z_sc_lpf = [];
pre.sel_idx  = [];
pre.sel_k    = [];
pre.sc_k     = [];
if strcmp(pre.feature_mode, 'csi') && ~isempty(H_mat)
    used_sc = [2:27, 39:64];
    k_sc = used_sc - 1;
    k_sc(k_sc >= 32) = k_sc(k_sc >= 32) - 64;
    [sc_k, sc_order] = sort(k_sc);

    H_ord  = double(H_mat(sc_order, :));
    mag_db = 20 * log10(abs(H_ord) + 1e-12);
    n_sc   = size(mag_db, 1);
    N_csi  = size(mag_db, 2);

    z_sc = zeros(n_sc, N_csi);
    for k = 1:n_sc
        zk = mag_db(k, :).' - mean(mag_db(k, :));
        z_sc(k, :) = apply_lpf(zk, probe_rate_hz, opts).';
    end

    M = min(n_sc, max(1, round(opts.num_subcarriers)));
    if M == 1
        sel_idx = round(n_sc / 2);
    else
        sel_idx = unique(round(linspace(1, n_sc, M)));
    end

    pre.sc_k     = sc_k;
    pre.z_sc_lpf = z_sc;
    pre.sel_idx  = sel_idx;
    pre.sel_k    = sc_k(sel_idx);
end

% 5. 依指定步長抽取最終 1D 特徵向量 (若尚未指定則先用本機 ds_step)
use_ds = pre.ds_step;
if opts.ds_step_shared > 0
    use_ds = max(1, round(opts.ds_step_shared));
end
pre.ds_step_used = use_ds;
pre.feat = extract_feature_vec(pre, use_ds);
end


function feat = extract_feature_vec(pre, ds_step)
if strcmp(pre.feature_mode, 'csi') && ~isempty(pre.z_sc_lpf)
    x_sel = pre.z_sc_lpf(pre.sel_idx, 1:ds_step:end);
    M = size(x_sel, 1);
    for j = 1:M
        s = std(x_sel(j, :));
        if s > 1e-12
            x_sel(j, :) = x_sel(j, :) / s;
        end
    end
    feat = x_sel(:);
else
    feat = pre.z_lpf(1:ds_step:end);
end
end


function z_lpf = apply_lpf(z_raw, probe_rate_hz, opts)
N = numel(z_raw);
switch lower(opts.lpf_type)
    case 'none'
        z_lpf = z_raw;
    case 'movmean'
        w = max(1, round(opts.ma_window));
        z_lpf = movmean(z_raw, w);
    case 'butter'
        wn = min(0.85, max(0.05, opts.lpf_cutoff_hz / (probe_rate_hz / 2)));
        if exist('butter', 'file') == 2 && exist('filtfilt', 'file') == 2 && N > 3 * (opts.lpf_order + 1)
            [b_flt, a_flt] = butter(opts.lpf_order, wn, 'low');
            z_lpf = filtfilt(b_flt, a_flt, z_raw);
        else
            w = max(3, round(probe_rate_hz / max(opts.lpf_cutoff_hz, 0.1)));
            if mod(w, 2) == 0, w = w + 1; end
            z_lpf = movmean(z_raw, w);
        end
    otherwise
        error('不支援的 lpf_type: %s', opts.lpf_type);
end
end


function [lag_tc, censored] = find_coherence_lag(acf, max_lag)
idx_e = find(acf <= exp(-1), 1, 'first');
if isempty(idx_e)
    lag_tc   = max_lag;
    censored = true;
else
    if idx_e > 1
        y1 = acf(idx_e - 1); y2 = acf(idx_e);
        frac = (y1 - exp(-1)) / max(y1 - y2, 1e-12);
        lag_tc = (idx_e - 2) + frac;
    else
        lag_tc = 0;
    end
    censored = false;
end
end


function acf = compute_acf(x, max_lag)
x   = x - mean(x);
v0  = sum(x.^2);
acf = zeros(max_lag + 1, 1);
if v0 < 1e-12
    acf(:) = 1;
    return;
end
N = numel(x);
acf(1) = 1.0;
for k = 1:max_lag
    acf(k + 1) = (x(1:N-k).' * x(1+k:N)) / v0;
end
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
