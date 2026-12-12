function pre = skg_preprocess(ra, rb, probe_rate_hz, opts)
% SKG_PREPROCESS 通道前處理：去均值、低通濾波 (LPF)、ACF 時間變異分析與隨機性門檻判斷
%
% 輸入:
%   ra, rb        : Alice 與 Bob 的實測 RSS (或單一特徵) 序列 (Nx1 double)
%   probe_rate_hz : 通道探測取樣率 (Hz)
%   opts          : 選項 struct (皆有預設值)
%     .lpf_type       : 'butter' (預設，零相位 Butterworth) | 'movmean' | 'none'
%     .lpf_cutoff_hz  : Butterworth 截止頻率 (Hz)，預設 1.5 Hz (若 >= Nyquist*0.9 自動下修)
%     .lpf_order      : Butterworth 階數，預設 3
%     .ma_window      : movmean 視窗點數，預設 5
%     .max_acf_lag    : 計算 ACF 的最大 lag 點數，預設 50
%     .gate_min_std   : 允許產鑰的最小標準差 (dB)，預設 1.0 dB
%     .gate_min_range : 允許產鑰的最小動態範圍 (dB)，預設 4.0 dB
%     .gate_max_tc_s  : 允許產鑰的最大相干時間 T_c (秒，ACF=1/e)，預設 2.5 s
%     .gate_min_rho   : 參考互易性下限 (僅用於離線診斷；實務單端不可知)，預設 0.80
%
% 輸出:
%   pre : 包含去均值序列、LPF 後序列、前後相關係數、ACF、相干時間與通道門檻判斷結果

if nargin < 4, opts = struct(); end
opts = set_default(opts, 'lpf_type',       'butter');
opts = set_default(opts, 'lpf_cutoff_hz',  1.5);
opts = set_default(opts, 'lpf_order',      3);
opts = set_default(opts, 'ma_window',      5);
opts = set_default(opts, 'max_acf_lag',    50);
opts = set_default(opts, 'gate_min_std',   1.0);
opts = set_default(opts, 'gate_min_range', 4.0);
opts = set_default(opts, 'gate_max_tc_s',  2.5);
opts = set_default(opts, 'resample_mult',  1.0);   % Resampling 間隔倍數: T_p >= resample_mult * T_c

ra = double(ra(:));
rb = double(rb(:));
N  = numel(ra);

% 1. 去均值 (消除兩台 USRP 硬體增益 / RF 前端固定偏移)
za_raw = ra - mean(ra);
zb_raw = rb - mean(rb);

% 2. 低通濾波 (LPF) 抑制非互易高頻熱雜訊
switch lower(opts.lpf_type)
    case 'none'
        za_lpf = za_raw;
        zb_lpf = zb_raw;
    case 'movmean'
        w = max(1, round(opts.ma_window));
        za_lpf = movmean(za_raw, w);
        zb_lpf = movmean(zb_raw, w);
    case 'butter'
        wn = min(0.85, max(0.05, opts.lpf_cutoff_hz / (probe_rate_hz / 2)));
        if exist('butter', 'file') == 2 && exist('filtfilt', 'file') == 2 && N > 3 * (opts.lpf_order + 1)
            [b_flt, a_flt] = butter(opts.lpf_order, wn, 'low');
            za_lpf = filtfilt(b_flt, a_flt, za_raw);
            zb_lpf = filtfilt(b_flt, a_flt, zb_raw);
        else
            % 若無 Signal Processing Toolbox，退回高斯加權零相位移動平均
            w = max(3, round(probe_rate_hz / max(opts.lpf_cutoff_hz, 0.1)));
            if mod(w, 2) == 0, w = w + 1; end
            za_lpf = movmean(za_raw, w);
            zb_lpf = movmean(zb_raw, w);
        end
    otherwise
        error('不支援的 lpf_type: %s', opts.lpf_type);
end

% 同時計算 movmean(5) 供 Exp 0 比較參考
za_ma = movmean(za_raw, max(1, round(opts.ma_window)));
zb_ma = movmean(zb_raw, max(1, round(opts.ma_window)));

% 3. 互易性相關係數 rho_XY (LPF 前後)
pre.rho_raw    = safe_corr(za_raw, zb_raw);
pre.rho_lpf    = safe_corr(za_lpf, zb_lpf);
pre.rho_ma     = safe_corr(za_ma,  zb_ma);
pre.offset_db  = mean(ra - rb);
pre.resid_raw  = std(za_raw - zb_raw);
pre.resid_lpf  = std(za_lpf - zb_lpf);

% 4. 時間變異性統計與自相關函數 ACF: R_X(dt) = E[(X(t)-mu)(X(t+dt)-mu)] / sigma^2
max_lag = min(opts.max_acf_lag, N - 2);
lags    = (0:max_lag).';
acf_a   = compute_acf(za_raw, max_lag);
acf_b   = compute_acf(zb_raw, max_lag);
acf_lpf = compute_acf(za_lpf, max_lag);

% 相干時間 T_c (ACF 首次降至 1/e ≈ 0.3679 以下的延遲)
[lag_tc, tc_censored]         = find_coherence_lag(acf_a, max_lag);
[lag_tc_lpf, tc_lpf_censored] = find_coherence_lag(acf_lpf, max_lag);
tc_sec     = lag_tc / probe_rate_hz;
tc_lpf_sec = lag_tc_lpf / probe_rate_hz;

% 依 Zhang et al. (2016) Fig. 4 決定 Resampling / Downsampling 步長 D，使 T_p >= T_c
% 對「實際將送入量化的 LPF 訊號」取相干 lag 並無條件進位，確保相鄰量化點已充分去相關
ds_step = max(1, ceil(opts.resample_mult * max(lag_tc, lag_tc_lpf)));
tp_sec  = ds_step / probe_rate_hz;

% 有效獨立取樣數 (依整合自相關時間估計，僅累積到首次 <= 0)
idx_zero = find(acf_a <= 0, 1, 'first');
if isempty(idx_zero)
    tau_int = 1 + 2 * sum(max(acf_a(2:end), 0));
else
    tau_int = 1 + 2 * sum(acf_a(2:idx_zero-1));
end
n_eff = N / max(tau_int, 1);

% 5. 通道隨機性 / 動態性門檻 (單端即可獨立判斷：若通道太靜態則拒絕產鑰)
std_a   = std(za_raw);
std_b   = std(zb_raw);
range_a = max(za_raw) - min(za_raw);
range_b = max(zb_raw) - min(zb_raw);

reasons = {};
if std_a < opts.gate_min_std
    reasons{end+1} = sprintf('std=%.2fdB<%.1f', std_a, opts.gate_min_std); %#ok<AGROW>
end
if range_a < opts.gate_min_range
    reasons{end+1} = sprintf('rng=%.1fdB<%.1f', range_a, opts.gate_min_range); %#ok<AGROW>
end
if tc_sec > opts.gate_max_tc_s
    reasons{end+1} = sprintf('Tc=%.2fs>%.1f', tc_sec, opts.gate_max_tc_s); %#ok<AGROW>
end

pre.za_raw          = za_raw;
pre.zb_raw          = zb_raw;
pre.za_lpf          = za_lpf;
pre.zb_lpf          = zb_lpf;
pre.za_ma           = za_ma;
pre.zb_ma           = zb_ma;
pre.std_a           = std_a;
pre.std_b           = std_b;
pre.range_a         = range_a;
pre.range_b         = range_b;
pre.lags            = lags;
pre.lags_sec        = lags / probe_rate_hz;
pre.acf_a           = acf_a;
pre.acf_b           = acf_b;
pre.acf_lpf         = acf_lpf;
pre.lag_tc          = lag_tc;
pre.tc_sec          = tc_sec;
pre.tc_censored     = tc_censored;
pre.lag_tc_lpf      = lag_tc_lpf;
pre.tc_lpf_sec      = tc_lpf_sec;
pre.tc_lpf_censored = tc_lpf_censored;
pre.ds_step         = ds_step;
pre.tp_sec          = tp_sec;
pre.tau_int         = tau_int;
pre.n_eff           = n_eff;
pre.gate_pass       = isempty(reasons);
if pre.gate_pass
    pre.gate_reason = 'PASS';
else
    pre.gate_reason = strjoin(reasons, '; ');
end
pre.opts            = opts;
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


function r = safe_corr(x, y)
sx = std(x); sy = std(y);
if sx < 1e-12 || sy < 1e-12
    r = 0;
    return;
end
C = corrcoef(x, y);
r = C(1, 2);
end


function acf = compute_acf(x, max_lag)
x  = x - mean(x);
v0 = sum(x.^2);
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
