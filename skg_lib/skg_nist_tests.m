function res = skg_nist_tests(bits, alpha_sig)
% SKG_NIST_TESTS NIST SP 800-22 核心隨機性統計檢定 (純 MATLAB，無需額外 Toolbox)
%
% 包含 8 項適用於 PHY-SKG 金鑰長度的標準 NIST SP 800-22 測項：
%   1. Frequency (Monobit)          [建議 n >= 100]
%   2. Block Frequency              [建議 n >= 100]
%   3. Runs                         [建議 n >= 100]
%   4. Longest Run of Ones in Block [建議 n >= 128]
%   5. DFT (Spectral)               [建議 n >= 100]
%   6. Serial (p1, p2)              [建議 n >= 100]
%   7. Approximate Entropy (ApEn)   [建議 n >= 100]
%   8. Cumulative Sums (Fwd & Bwd)  [建議 n >= 100]
%
% 判定標準 (NIST SP 800-22): p-value >= alpha_sig (預設 0.01) 即為 PASS。

if nargin < 2 || isempty(alpha_sig)
    alpha_sig = 0.01;
end

b = double(bits(:).') ~= 0;
n = numel(b);

names = { ...
    'Frequency (Monobit)', ...
    'Block Frequency', ...
    'Runs', ...
    'Longest Run of Ones', ...
    'DFT (Spectral)', ...
    'Serial (p1)', ...
    'Approximate Entropy', ...
    'Cumulative Sums (Fwd)', ...
    'Cumulative Sums (Bwd)'};

pvals = nan(1, numel(names));

if n >= 32
    pvals(1) = nist_monobit(b);
    pvals(2) = nist_block_freq(b);
    pvals(3) = nist_runs(b);
    if n >= 128
        pvals(4) = nist_longest_run(b);
    end
    pvals(5) = nist_dft(b);
    pvals(6) = nist_serial(b, 2);
    pvals(7) = nist_apen(b, 2);
    [pvals(8), pvals(9)] = nist_cusum(b);
end

valid   = ~isnan(pvals);
passed  = valid & (pvals >= alpha_sig);

res.n_bits     = n;
res.alpha      = alpha_sig;
res.test_names = names;
res.p_values   = pvals;
res.valid      = valid;
res.passed     = passed;
res.n_valid    = nnz(valid);
res.n_passed   = nnz(passed);
res.pass_rate  = res.n_passed / max(res.n_valid, 1);
res.all_pass   = (res.n_valid > 0) && all(passed(valid));
end


%% 1. Frequency (Monobit) Test (NIST SP 800-22 Sec. 2.1)
function p = nist_monobit(b)
n = numel(b);
S = abs(sum(2 * b - 1)) / sqrt(n);
p = erfc(S / sqrt(2));
end


%% 2. Frequency Test within a Block (NIST SP 800-22 Sec. 2.2)
function p = nist_block_freq(b)
n = numel(b);
if n >= 1280
    M = 128;
elseif n >= 200
    M = 20;
else
    M = max(8, floor(n / 8));
end
N = floor(n / M);
if N < 2
    p = NaN; return;
end
B   = reshape(b(1 : N * M), M, N);
pi_ = mean(B, 1);
chi2 = 4 * M * sum((pi_ - 0.5).^2);
p = gammainc(chi2 / 2, N / 2, 'upper');
end


%% 3. Runs Test (NIST SP 800-22 Sec. 2.3)
function p = nist_runs(b)
n  = numel(b);
pi_ = mean(b);
tau = 2 / sqrt(n);
if abs(pi_ - 0.5) >= tau
    p = 0.0;
    return;
end
Vn = 1 + sum(b(1:end-1) ~= b(2:end));
num = abs(Vn - 2 * n * pi_ * (1 - pi_));
den = 2 * sqrt(2 * n) * pi_ * (1 - pi_);
p = erfc(num / max(den, 1e-12));
end


%% 4. Longest Run of Ones in a Block (NIST SP 800-22 Sec. 2.4)
function p = nist_longest_run(b)
n = numel(b);
if n < 128
    p = NaN; return;
elseif n < 6272
    M = 8; K = 3;
    edges = [1, 2, 3, 4];     % <=1, 2, 3, >=4
    pi_k  = [0.2148, 0.3672, 0.2305, 0.1875];
else
    M = 128; K = 5;
    edges = [4, 5, 6, 7, 8, 9]; % <=4, 5, 6, 7, 8, >=9
    pi_k  = [0.1174, 0.2430, 0.2493, 0.1752, 0.1027, 0.1124];
end
N = floor(n / M);
v = zeros(1, K + 1);
for i = 1:N
    blk = b((i-1)*M + (1:M));
    max_run = 0; cur = 0;
    for j = 1:M
        if blk(j) == 1
            cur = cur + 1;
            if cur > max_run, max_run = cur; end
        else
            cur = 0;
        end
    end
    if max_run <= edges(1)
        v(1) = v(1) + 1;
    elseif max_run >= edges(end)
        v(end) = v(end) + 1;
    else
        idx = find(edges == max_run, 1);
        v(idx) = v(idx) + 1;
    end
end
chi2 = sum((v - N * pi_k).^2 ./ (N * pi_k));
p = gammainc(chi2 / 2, K / 2, 'upper');
end


%% 5. Discrete Fourier Transform (Spectral) Test (NIST SP 800-22 Sec. 2.6)
function p = nist_dft(b)
n = numel(b);
x = 2 * b - 1;
S = abs(fft(x));
M = S(1 : floor(n / 2));
T = sqrt(log(1 / 0.05) * n);
N0 = 0.95 * n / 2;
N1 = sum(M < T);
d  = (N1 - N0) / sqrt(n * 0.95 * 0.05 / 4);
p  = erfc(abs(d) / sqrt(2));
end


%% 6. Serial Test (NIST SP 800-22 Sec. 2.11, returns p_value1)
function p1 = nist_serial(b, m)
n = numel(b);
if n < 2^(m + 2)
    p1 = NaN; return;
end
psi_m  = psi2_stat(b, m);
psi_m1 = psi2_stat(b, m - 1);
dpsi   = psi_m - psi_m1;
p1     = gammainc(max(dpsi, 0) / 2, 2^(m - 2), 'upper');
end


function val = psi2_stat(b, m)
if m <= 0
    val = 0; return;
end
n = numel(b);
b_aug = [b, b(1 : m - 1)];
w = 2.^(m-1 : -1 : 0);
counts = zeros(1, 2^m);
for i = 1:n
    idx = b_aug(i : i + m - 1) * w.' + 1;
    counts(idx) = counts(idx) + 1;
end
val = (2^m / n) * sum(counts.^2) - n;
end


%% 7. Approximate Entropy Test (NIST SP 800-22 Sec. 2.12)
function p = nist_apen(b, m)
n = numel(b);
if n < 2^(m + 2)
    p = NaN; return;
end
phi_m  = apen_phi(b, m);
phi_m1 = apen_phi(b, m + 1);
apen   = phi_m - phi_m1;
chi2   = 2 * n * (log(2) - apen);
p      = gammainc(max(chi2, 0) / 2, 2^(m - 1), 'upper');
end


function phi = apen_phi(b, m)
n = numel(b);
b_aug = [b, b(1 : m - 1)];
w = 2.^(m-1 : -1 : 0);
counts = zeros(1, 2^m);
for i = 1:n
    idx = b_aug(i : i + m - 1) * w.' + 1;
    counts(idx) = counts(idx) + 1;
end
probs = counts(counts > 0) / n;
phi   = sum(probs .* log(probs));
end


%% 8. Cumulative Sums (Cusum) Test (NIST SP 800-22 Sec. 2.13)
function [p_fwd, p_bwd] = nist_cusum(b)
x = 2 * b - 1;
p_fwd = cusum_one(cumsum(x));
p_bwd = cusum_one(cumsum(fliplr(x)));
end


function p = cusum_one(S)
n = numel(S);
z = max(abs(S));
if z == 0
    p = 1.0; return;
end
k1 = ceil((-n / z + 1) / 4) : floor((n / z - 1) / 4);
s1 = sum(normcdf_std((4 * k1 + 1) * z / sqrt(n)) - normcdf_std((4 * k1 - 1) * z / sqrt(n)));

k2 = ceil((-n / z - 3) / 4) : floor((n / z - 1) / 4);
s2 = sum(normcdf_std((4 * k2 + 3) * z / sqrt(n)) - normcdf_std((4 * k2 + 1) * z / sqrt(n)));

p = max(0, min(1, 1 - s1 + s2));
end


function y = normcdf_std(x)
y = 0.5 * erfc(-x / sqrt(2));
end
