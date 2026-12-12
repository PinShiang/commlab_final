function rec = skg_reconcile(bits_a, bits_b, opts)
% SKG_RECONCILE 物理層金鑰資訊協商模組 (Information Reconciliation)
%
% 支援 Proposal Exp 2 所需的 4 種模式：
%   'none'      : 不做糾錯 (基準線)
%   'crc'       : 區塊 CRC-8 偵錯 (錯誤區塊直接丟棄，無糾錯能力)
%   'hamming74' : Hamming (7,4,1) Syndrome / Secure Sketch (每 7 bits 可糾 1 bit 錯誤)
%   'bch157'    : BCH (15,7,2) Syndrome / Secure Sketch (每 15 bits 可糾 2 bits 錯誤)
%
% 安全模型 (Syndrome / Secure Sketch):
%   - Alice 對每個 n-bit 區塊僅透過公開通道送出 (n-k)-bit syndrome s_A = x_A * H^T (mod 2)
%   - Bob 計算差值 syndrome ds = (x_B * H^T) XOR s_A = e * H^T，查表解出最小漢明權重錯誤向量 e_hat
%   - Bob 還原 x_hat = x_B XOR e_hat；若區塊內錯誤數 <= t，保證 100% 還原 x_A
%   - 若啟用 verify_blocks = true，每區塊額外做驗證 (CRC-8) 丟棄超過糾錯能力的殘留錯誤區塊，
%     確保協商後 KDR = 0 (同時記錄「純 ECC 後 KDR」與「ECC + 驗證後 KDR」供實驗比較)
%
% 輸入:
%   bits_a, bits_b : 量化後的 0/1 位元列向量
%   opts           : struct
%     .method        : 'bch157' (預設) | 'hamming74' | 'crc' | 'none'
%     .crc_blk_len   : CRC-only 模式的區塊長度 (預設 15，方便與 BCH(15,7) 同區塊比較)
%     .verify_blocks : ECC 後是否用區塊驗證丟棄超標錯誤區塊 (預設 true)

if nargin < 3, opts = struct(); end
opts = set_default(opts, 'method',        'bch157');
opts = set_default(opts, 'crc_blk_len',   15);
opts = set_default(opts, 'verify_blocks', true);

ba = double(bits_a(:).') ~= 0;
bb = double(bits_b(:).') ~= 0;
L  = min(numel(ba), numel(bb));
ba = double(ba(1:L));
bb = double(bb(1:L));

rec.method      = lower(opts.method);
rec.n_bits_in   = L;
rec.kdr_before  = mean(ba ~= bb);
if L == 0
    rec.bits_a_ecc  = []; rec.bits_b_ecc  = [];
    rec.bits_a_out  = []; rec.bits_b_out  = [];
    rec.kdr_ecc     = NaN; rec.kdr_after  = NaN;
    rec.n_blocks    = 0; rec.n_blocks_ok  = 0;
    rec.leaked_bits = 0; rec.sec_rate     = 0;
    rec.secret_bits_est = 0;
    return;
end

switch rec.method
    case 'none'
        rec.bits_a_ecc      = ba;
        rec.bits_b_ecc      = bb;
        rec.bits_a_out      = ba;
        rec.bits_b_out      = bb;
        rec.kdr_ecc         = mean(ba ~= bb);
        rec.kdr_after       = rec.kdr_ecc;
        rec.n_blocks        = 1;
        rec.n_blocks_ok     = double(rec.kdr_after == 0);
        rec.leaked_bits     = 0;
        rec.sec_rate        = 1.0;
        rec.secret_bits_est = L;

    case 'crc'
        n_blk_len = max(8, round(opts.crc_blk_len));
        n_blk     = floor(L / n_blk_len);
        keep_a = []; keep_b = [];
        n_ok = 0;
        for i = 1:n_blk
            idx = (i - 1) * n_blk_len + (1:n_blk_len);
            xa  = ba(idx);
            xb  = bb(idx);
            ca  = crc8_ccitt(xa);
            cb  = crc8_ccitt(xb);
            if ca == cb
                keep_a = [keep_a, xa]; %#ok<AGROW>
                keep_b = [keep_b, xb]; %#ok<AGROW>
                n_ok   = n_ok + 1;
            end
        end
        rec.bits_a_ecc      = ba(1 : n_blk * n_blk_len);
        rec.bits_b_ecc      = bb(1 : n_blk * n_blk_len);
        rec.bits_a_out      = keep_a;
        rec.bits_b_out      = keep_b;
        rec.kdr_ecc         = mean(rec.bits_a_ecc ~= rec.bits_b_ecc);
        rec.kdr_after       = safe_kdr(keep_a, keep_b);
        rec.n_blocks        = n_blk;
        rec.n_blocks_ok     = n_ok;
        % 每個保留區塊公開了 8-bit CRC (但 CRC-8 上限不超過區塊長度)
        crc_leak_per_blk    = min(8, n_blk_len);
        rec.leaked_bits     = n_ok * crc_leak_per_blk;
        rec.sec_rate        = max(0, (n_blk_len - crc_leak_per_blk) / n_blk_len);
        rec.secret_bits_est = max(0, numel(keep_a) - rec.leaked_bits);

    case 'hamming74'
        code = get_hamming74_code();
        rec  = run_syndrome_ecc(ba, bb, code, opts.verify_blocks, 'hamming74');

    case 'bch157'
        code = get_bch157_code();
        rec  = run_syndrome_ecc(ba, bb, code, opts.verify_blocks, 'bch157');

    otherwise
        error('不支援的協商方法: %s', opts.method);
end
end


%% ---------------- Syndrome / Secure Sketch 核心 ----------------
function rec = run_syndrome_ecc(ba, bb, code, verify_blocks, method_name)
n = code.n;
k = code.k;
r = n - k;    % syndrome 長度 (每區塊公開洩漏位元數)
L = numel(ba);
n_blk = floor(L / n);

if n_blk == 0
    rec.method = method_name; rec.n_bits_in = L; rec.kdr_before = mean(ba ~= bb);
    rec.bits_a_ecc = []; rec.bits_b_ecc = [];
    rec.bits_a_out = []; rec.bits_b_out = [];
    rec.kdr_ecc = NaN; rec.kdr_after = NaN;
    rec.n_blocks = 0; rec.n_blocks_ok = 0;
    rec.leaked_bits = 0; rec.sec_rate = k / n; rec.secret_bits_est = 0;
    return;
end

Xa = reshape(ba(1 : n_blk * n), n, n_blk).';   % n_blk x n
Xb = reshape(bb(1 : n_blk * n), n, n_blk).';   % n_blk x n

% Alice 計算並傳送 syndrome: S_A = Xa * H^T (mod 2)
Sa = mod(Xa * code.H.', 2);
Sb = mod(Xb * code.H.', 2);
dS = mod(Sa + Sb, 2);                           % n_blk x r

% 將 r-bit syndrome 轉成 1-based 查表索引
weights = 2.^(r-1 : -1 : 0).';
syn_idx = dS * weights + 1;

% Bob 查表取得錯誤向量 e_hat 並修正
E_hat = code.err_lut(syn_idx, :);               % n_blk x n
Xb_corr = mod(Xb + E_hat, 2);

% 純 ECC 協商結果 (未做區塊丟棄)
ba_ecc = reshape(Xa.', 1, []);
bb_ecc = reshape(Xb_corr.', 1, []);

% 可選區塊驗證 (CRC-8 檢查超標錯誤區塊並丟棄)
if verify_blocks
    blk_pass = false(n_blk, 1);
    for i = 1:n_blk
        blk_pass(i) = (crc8_ccitt(Xa(i, :)) == crc8_ccitt(Xb_corr(i, :)));
    end
    ba_out = reshape(Xa(blk_pass, :).', 1, []);
    bb_out = reshape(Xb_corr(blk_pass, :).', 1, []);
    n_ok   = nnz(blk_pass);
    % 若對每區塊再送驗證雜湊會多洩漏，實務上常以大區塊 (如 64~128 bit) 送一次 CRC/Hash；
    % 此處以剩餘秘密熵 k/n 估算安全輸出比例，並在 PA 階段用 SHA-256 壓縮
else
    ba_out = ba_ecc;
    bb_out = bb_ecc;
    n_ok   = n_blk;
end

rec.method          = method_name;
rec.n_bits_in       = L;
rec.kdr_before      = mean(ba ~= bb);
rec.bits_a_ecc      = ba_ecc;
rec.bits_b_ecc      = bb_ecc;
rec.bits_a_out      = ba_out;
rec.bits_b_out      = bb_out;
rec.kdr_ecc         = safe_kdr(ba_ecc, bb_ecc);
rec.kdr_after       = safe_kdr(ba_out, bb_out);
rec.n_blocks        = n_blk;
rec.n_blocks_ok     = n_ok;
rec.leaked_bits     = n_ok * r;
rec.sec_rate        = k / n;
rec.secret_bits_est = n_ok * k;
end


%% ---------------- Hamming (7,4,1) 與 BCH (15,7,2) 校驗矩陣與查表 ----------------
function code = get_hamming74_code()
persistent cached
if ~isempty(cached)
    code = cached;
    return;
end
% 標準 Hamming (7,4) 校驗矩陣 H (3x7)，每行對應 1..7 的二進位表示
H = [0 0 0 1 1 1 1; ...
     0 1 1 0 0 1 1; ...
     1 0 1 0 1 0 1];
code = build_syndrome_lut(H, 7, 4, 1);
cached = code;
end


function code = get_bch157_code()
persistent cached
if ~isempty(cached)
    code = cached;
    return;
end
% 二進位 BCH (15, 7, t=2) 生成多項式:
%   g(x) = m_1(x) * m_3(x) = (x^4 + x + 1)(x^4 + x^3 + x^2 + x + 1)
%        = x^8 + x^7 + x^6 + x^4 + 1  (次數 r = 8)
g = [1 1 1 0 1 0 0 0 1];   % 最高次在前: x^8 .. x^0
n = 15; k = 7; r = n - k;

% 建構校驗矩陣 H (8x15): 第 j 行 (j=1..15) 為 x^(n-j) mod g(x) 的餘式係數
H = zeros(r, n);
for j = 1:n
    poly = zeros(1, n);
    poly(j) = 1;           % 代表 x^(n-j)
    rem_p = gf2_rem(poly, g);
    H(:, j) = rem_p(:);
end
code = build_syndrome_lut(H, n, k, 2);
cached = code;
end


function rem_p = gf2_rem(dividend, divisor)
% GF(2) 多項式除法餘式 (最高次項在 index 1)
a = mod(dividend(:).', 2);
b = mod(divisor(:).', 2);
deg_b = numel(b) - 1;
for i = 1:(numel(a) - deg_b)
    if a(i) == 1
        a(i : i + deg_b) = xor(a(i : i + deg_b), b);
    end
end
rem_p = a(end - deg_b + 1 : end);
end


function code = build_syndrome_lut(H, n, k, t)
r = n - k;
n_syn = 2^r;
err_lut = zeros(n_syn, n);
used    = false(n_syn, 1);
weights = 2.^(r-1 : -1 : 0).';

% Weight 0
used(1) = true;

% Weight 1
if t >= 1
    for i = 1:n
        e = zeros(1, n); e(i) = 1;
        idx = mod(e * H.', 2) * weights + 1;
        if used(idx)
            error('Syndrome 碰撞 (weight 1)，請檢查 H 矩陣。');
        end
        err_lut(idx, :) = e;
        used(idx) = true;
    end
end

% Weight 2
if t >= 2
    for i = 1:n-1
        for j = i+1:n
            e = zeros(1, n); e(i) = 1; e(j) = 1;
            idx = mod(e * H.', 2) * weights + 1;
            if used(idx)
                error('Syndrome 碰撞 (weight 2)，請檢查 H 矩陣。');
            end
            err_lut(idx, :) = e;
            used(idx) = true;
        end
    end
end

code.n       = n;
code.k       = k;
code.t       = t;
code.H       = H;
code.err_lut = err_lut;
end


function c = crc8_ccitt(bits)
% CRC-8-CCITT (多項式 x^8 + x^2 + x + 1, 0x07)
reg = uint8(0);
for i = 1:numel(bits)
    msb = bitget(reg, 8);
    reg = bitshift(reg, 1);
    if xor(logical(msb), logical(bits(i)))
        reg = bitxor(reg, uint8(7));
    end
end
c = double(reg);
end


function r = safe_kdr(a, b)
if isempty(a)
    r = NaN;
else
    r = mean(a ~= b);
end
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
