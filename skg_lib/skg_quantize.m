function q = skg_quantize(xa, xb, opts)
% SKG_QUANTIZE 物理層金鑰量化模組 (支援 1-bit Guard-band 與 2-bit CDF Gray-code)
%
% 兩端各自計算門檻並標記落於保護區 (guard-band) 的索引，
% 透過公開通道僅交換「保留/丟棄索引遮罩」而不洩漏 bit 值 (符合標準 PHY-SKG 協議)。
%
% 輸入:
%   xa, xb : Alice 與 Bob 前處理後的實數通道特徵序列 (Nx1 double)
%   opts   : 選項 struct
%     .method     : '1bit_guard' (預設) | '2bit_cdf'
%     .alpha      : Guard-band 寬度參數 (預設 0.25)
%                   - 1bit_guard: 門檻為 mu +/- alpha * sigma (alpha=0 表示無保護區)
%                   - 2bit_cdf  : 圍繞 25%/50%/75% 分位數的保護區半寬 (佔機率質量，建議 0 ~ 0.10；
%                                 或若 opts.cdf_alpha_mode = 'sigma' 則改用 alpha*sigma)
%     .win_len    : 區域滑動視窗長度 (0 = 全域統計，預設 0；若設如 100 可消除慢漂移)
%     .downsample : 降取樣步長 (預設 1 = 不降取樣；設 >1 可降低相鄰位元相關性)
%     .probe_rate_hz : 探測率 (Hz)，用於換算 KGR (bps)，預設 NaN
%
% 輸出:
%   q : struct 包含 bits_a, bits_b (row logical/double 0/1), keep_idx,
%       raw_kdr, keep_ratio, bits_per_sample, raw_kgr_bpp, raw_kgr_bps

if nargin < 3, opts = struct(); end
opts = set_default(opts, 'method',        '1bit_guard');
opts = set_default(opts, 'alpha',         0.25);
opts = set_default(opts, 'win_len',       0);
opts = set_default(opts, 'downsample',    1);
opts = set_default(opts, 'probe_rate_hz', NaN);

xa = double(xa(:));
xb = double(xb(:));
N_orig = numel(xa);

% 可選降取樣以降低時間相關性
ds_step = max(1, round(opts.downsample));
xa = xa(1:ds_step:end);
xb = xb(1:ds_step:end);
N  = numel(xa);

switch lower(opts.method)
    case '1bit_guard'
        [ba_all, keep_a] = quant_1bit(xa, opts.alpha, opts.win_len);
        [bb_all, keep_b] = quant_1bit(xb, opts.alpha, opts.win_len);
        keep = keep_a & keep_b;
        bits_a = ba_all(keep).';
        bits_b = bb_all(keep).';
        bps_nom = 1;

    case '2bit_cdf'
        [ba_all, keep_a] = quant_2bit_cdf(xa, opts.alpha, opts.win_len);
        [bb_all, keep_b] = quant_2bit_cdf(xb, opts.alpha, opts.win_len);
        keep = keep_a & keep_b;
        ba_k = ba_all(keep, :).';
        bb_k = bb_all(keep, :).';
        bits_a = ba_k(:).';
        bits_b = bb_k(:).';
        bps_nom = 2;

    otherwise
        error('不支援的量化方法: %s', opts.method);
end

n_bits = numel(bits_a);
if n_bits > 0
    raw_kdr = mean(bits_a ~= bits_b);
else
    raw_kdr = NaN;
end

q.method          = opts.method;
q.alpha           = opts.alpha;
q.downsample      = ds_step;
q.N_in            = N_orig;
q.N_used          = N;
q.keep_mask       = keep;
q.keep_idx        = find(keep);
q.n_kept_samples  = nnz(keep);
q.keep_ratio      = nnz(keep) / max(N, 1);
q.n_bits          = n_bits;
q.bits_a          = double(bits_a);
q.bits_b          = double(bits_b);
q.raw_kdr         = raw_kdr;
q.bits_per_sample = bps_nom;
q.raw_kgr_bpp     = n_bits / max(N_orig, 1);   % bits / original probe
if ~isnan(opts.probe_rate_hz) && opts.probe_rate_hz > 0
    q.raw_kgr_bps = q.raw_kgr_bpp * opts.probe_rate_hz;
else
    q.raw_kgr_bps = NaN;
end
end


function [bits, keep] = quant_1bit(x, alpha, win_len)
N = numel(x);
if win_len > 0 && win_len < N
    mu  = movmean(x, win_len);
    sig = movstd(x, win_len);
else
    mu  = mean(x) * ones(N, 1);
    sig = std(x)  * ones(N, 1);
end
q_hi = mu + alpha * sig;
q_lo = mu - alpha * sig;

bits = zeros(N, 1);
if alpha <= 0
    bits = double(x >= mu);
    keep = true(N, 1);
else
    is_hi = x > q_hi;
    is_lo = x < q_lo;
    bits(is_hi) = 1;
    bits(is_lo) = 0;
    keep = is_hi | is_lo;
end
end


function [bits2, keep] = quant_2bit_cdf(x, alpha, win_len)
% 等機率 2-bit CDF 量化 + Gray code 編碼:
%   區域 0 (最低 25%): [0 0]
%   區域 1 (25%~50%) : [0 1]
%   區域 2 (50%~75%) : [1 1]
%   區域 3 (最高 25%): [1 0]
% Guard-band 參數 alpha 以標準差倍數定義於 3 條分位線 (Q25, Q50, Q75) 兩側：
%   每個邊界 t_j 保留保護帶 [t_j - 0.5*alpha*sigma, t_j + 0.5*alpha*sigma]
%   讓 alpha 尺度與 1-bit (mu +/- alpha*sigma，總寬度 2*alpha*sigma) 可直接對應比較。

N = numel(x);
bits2 = zeros(N, 2);
keep  = false(N, 1);

if win_len > 0 && win_len < N
    % 分區塊套用 CDF 量化，處理非平穩慢漂移
    n_blk = ceil(N / win_len);
    for b = 1:n_blk
        i1 = (b - 1) * win_len + 1;
        i2 = min(N, b * win_len);
        [bits2(i1:i2, :), keep(i1:i2)] = quant_2bit_block(x(i1:i2), alpha);
    end
else
    [bits2, keep] = quant_2bit_block(x, alpha);
end
end


function [bits2, keep] = quant_2bit_block(x, alpha)
N   = numel(x);
xs  = sort(x);
q25 = xs(max(1, round(0.25 * N)));
q50 = xs(max(1, round(0.50 * N)));
q75 = xs(max(1, round(0.75 * N)));
sig = std(x);
gb  = 0.5 * alpha * sig;   % 單側半寬 (與 1-bit 的 alpha 同尺度)

% Gray code 映射表
gray_lut = [0 0; 0 1; 1 1; 1 0];

bits2 = zeros(N, 2);
keep  = false(N, 1);

if alpha <= 0
    lv = zeros(N, 1);
    lv(x >= q25 & x < q50) = 1;
    lv(x >= q50 & x < q75) = 2;
    lv(x >= q75)           = 3;
    bits2 = gray_lut(lv + 1, :);
    keep(:) = true;
else
    r0 = x <  (q25 - gb);
    r1 = x >  (q25 + gb) & x < (q50 - gb);
    r2 = x >  (q50 + gb) & x < (q75 - gb);
    r3 = x >  (q75 + gb);

    bits2(r0, :) = repmat(gray_lut(1, :), nnz(r0), 1);
    bits2(r1, :) = repmat(gray_lut(2, :), nnz(r1), 1);
    bits2(r2, :) = repmat(gray_lut(3, :), nnz(r2), 1);
    bits2(r3, :) = repmat(gray_lut(4, :), nnz(r3), 1);
    keep = r0 | r1 | r2 | r3;
end
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
