function q = skg_single_quantize(x, opts, peer_keep_mask)
% SKG_SINGLE_QUANTIZE 單端物理層金鑰量化模組 (線上雙機協議版，不洩漏位元值)
%
% 協議流程:
%   步驟 1 (本地量化):
%     q_local = skg_single_quantize(feat, opts);
%     -> 僅透過公開通道傳送 q_local.keep_mask (0/1 遮罩)，完全不洩漏位元值！
%   步驟 2 (交集篩選):
%     q_final = skg_single_quantize(feat, opts, peer_keep_mask);
%     -> 取 shared_keep = keep_local & peer_keep_mask，各自抽出最終量化位元 q_final.bits
%
% 支援方法 (與 skg_quantize.m 完全一致):
%   '1bit_guard' : 門檻 mu +/- alpha * sigma
%   '2bit_cdf'   : 25%/50%/75% 分位數 + Gray code + 0.5*alpha*sigma 保護帶

if nargin < 2, opts = struct(); end
opts = set_default(opts, 'method',  '1bit_guard');
opts = set_default(opts, 'alpha',   0.25);
opts = set_default(opts, 'win_len', 0);

x = double(x(:));
N = numel(x);

switch lower(opts.method)
    case '1bit_guard'
        [b_all, keep_local] = quant_1bit(x, opts.alpha, opts.win_len);
        bps_nom = 1;
    case '2bit_cdf'
        [b_all, keep_local] = quant_2bit_cdf(x, opts.alpha, opts.win_len);
        bps_nom = 2;
    otherwise
        error('不支援的量化方法: %s', opts.method);
end

if nargin >= 3 && ~isempty(peer_keep_mask)
    pk = logical(peer_keep_mask(:));
    L  = min(numel(keep_local), numel(pk));
    shared_keep = keep_local(1:L) & pk(1:L);
    b_all = b_all(1:L, :);
else
    shared_keep = keep_local;
end

if bps_nom == 1
    bits = double(b_all(shared_keep).');
else
    bk   = b_all(shared_keep, :).';
    bits = double(bk(:).');
end

q.method          = lower(opts.method);
q.alpha           = opts.alpha;
q.N_feat          = N;
q.keep_mask       = logical(keep_local(:).');   % 供公開交換之本機遮罩
q.shared_keep     = logical(shared_keep(:).');
q.n_kept_samples  = nnz(shared_keep);
q.keep_ratio      = nnz(shared_keep) / max(numel(shared_keep), 1);
q.bits_per_sample = bps_nom;
q.bits            = bits;                       % 1 x n_bits double (0/1)
q.n_bits          = numel(bits);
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
N = numel(x);
bits2 = zeros(N, 2);
keep  = false(N, 1);
if win_len > 0 && win_len < N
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
gb  = 0.5 * alpha * sig;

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
