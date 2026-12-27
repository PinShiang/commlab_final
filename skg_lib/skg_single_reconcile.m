function out = skg_single_reconcile(action, varargin)
% SKG_SINGLE_RECONCILE 線上雙機資訊協商模組 (Syndrome / Secure Sketch + CRC-8 驗證)
%
% 安全協議 (完全不經公開通道傳輸任何原始金鑰位元):
%   1. Alice 端呼叫:
%        tx_pkg = skg_single_reconcile('alice_encode', bits_a, opts)
%      -> 僅將 tx_pkg.msg (包含 method, n_blocks, syndromes, crcs) 透過 TCP 送給 Bob
%   2. Bob 端收到 tx_pkg.msg 後呼叫:
%        bob_res = skg_single_reconcile('bob_decode', bits_b, msg, opts)
%      -> Bob 透過 syndrome 查表修正錯誤，並以 CRC-8 驗證每區塊是否正確還原
%      -> Bob 僅將 bob_res.ack_msg (包含 blk_pass 遮罩、估計糾錯數) 透過 TCP 回傳給 Alice
%   3. Alice 端收到 bob_res.ack_msg 後呼叫:
%        alice_res = skg_single_reconcile('alice_finalize', tx_pkg, ack_msg)
%      -> 雙方僅保留 blk_pass 為真的區塊，達成 100% 一致 (KDR = 0)
%
% 支援方法: 'bch157' (預設), 'hamming74', 'crc', 'none'

switch lower(action)
    case 'alice_encode'
        bits_a = varargin{1};
        opts   = struct();
        if numel(varargin) >= 2 && ~isempty(varargin{2}), opts = varargin{2}; end
        out = alice_encode(bits_a, opts);

    case 'bob_decode'
        bits_b = varargin{1};
        msg    = varargin{2};
        opts   = struct();
        if numel(varargin) >= 3 && ~isempty(varargin{3}), opts = varargin{3}; end
        out = bob_decode(bits_b, msg, opts);

    case 'alice_finalize'
        tx_pkg  = varargin{1};
        ack_msg = varargin{2};
        out = alice_finalize(tx_pkg, ack_msg);

    case 'eve_attack'
        bits_e  = varargin{1};
        syn_msg = varargin{2};
        ack_msg = struct();
        if numel(varargin) >= 3 && ~isempty(varargin{3}), ack_msg = varargin{3}; end
        out = eve_attack(bits_e, syn_msg, ack_msg);

    otherwise
        error('未知 action: %s (應為 alice_encode / bob_decode / alice_finalize / eve_attack)', action);
end
end


%% ---------------- Alice 端: 產生 Syndrome 與 CRC-8 ----------------
function pkg = alice_encode(bits_a, opts)
opts = set_default(opts, 'method',        'bch157');
opts = set_default(opts, 'crc_blk_len',   15);
opts = set_default(opts, 'verify_blocks', true);

ba     = double(bits_a(:).') ~= 0;
ba     = double(ba);
L      = numel(ba);
method = lower(opts.method);

switch method
    case 'none'
        n_blk = double(L > 0);
        pkg.method      = method;
        pkg.n           = L;
        pkg.k           = L;
        pkg.n_blocks    = n_blk;
        pkg.X_blocks    = ba;
        pkg.sec_rate    = 1.0;
        pkg.msg         = struct('method', method, 'n_blocks', n_blk, 'n', L, ...
            'verify_blocks', false, 'syndromes', [], 'crcs', []);

    case 'crc'
        n     = max(8, round(opts.crc_blk_len));
        n_blk = floor(L / n);
        Xa    = reshape(ba(1 : n_blk * n), n, n_blk).';
        crcs  = zeros(1, n_blk);
        for i = 1:n_blk
            crcs(i) = crc8_ccitt(Xa(i, :));
        end
        crc_leak        = min(8, n);
        pkg.method      = method;
        pkg.n           = n;
        pkg.k           = max(0, n - crc_leak);
        pkg.n_blocks    = n_blk;
        pkg.X_blocks    = Xa;
        pkg.sec_rate    = max(0, (n - crc_leak) / n);
        pkg.msg         = struct('method', method, 'n_blocks', n_blk, 'n', n, ...
            'verify_blocks', true, 'syndromes', [], 'crcs', crcs);

    case {'hamming74', 'bch157'}
        if strcmp(method, 'hamming74')
            code = get_hamming74_code();
        else
            code = get_bch157_code();
        end
        n     = code.n;
        k     = code.k;
        r     = n - k;
        n_blk = floor(L / n);
        Xa    = reshape(ba(1 : n_blk * n), n, n_blk).';

        if n_blk > 0
            Sa      = mod(Xa * code.H.', 2);             % n_blk x r
            weights = 2.^(r-1 : -1 : 0).';
            syn_int = (Sa * weights).';                  % 1 x n_blk (0 .. 2^r - 1)
            crcs    = zeros(1, n_blk);
            if opts.verify_blocks
                for i = 1:n_blk
                    crcs(i) = crc8_ccitt(Xa(i, :));
                end
            end
        else
            syn_int = [];
            crcs    = [];
        end

        pkg.method      = method;
        pkg.n           = n;
        pkg.k           = k;
        pkg.n_blocks    = n_blk;
        pkg.X_blocks    = Xa;
        pkg.sec_rate    = k / n;
        pkg.msg         = struct('method', method, 'n_blocks', n_blk, 'n', n, ...
            'verify_blocks', logical(opts.verify_blocks), ...
            'syndromes', syn_int, 'crcs', crcs);

    otherwise
        error('不支援的協商方法: %s', method);
end
end


%% ---------------- Bob 端: 透過 Syndrome 糾錯與 CRC-8 驗證 ----------------
function res = bob_decode(bits_b, msg, opts)
bb     = double(bits_b(:).') ~= 0;
bb     = double(bb);
method = lower(char(msg.method));
n_blk  = double(msg.n_blocks);
n      = double(msg.n);
verify_blocks = logical(msg.verify_blocks);

if n_blk <= 0 || numel(bb) < n_blk * n
    res.method          = method;
    res.n_blocks        = 0;
    res.n_blocks_ok     = 0;
    res.bits_out        = [];
    res.blk_pass        = false(1, 0);
    res.n_err_corrected = 0;
    res.est_raw_kdr     = NaN;
    res.sec_rate        = 0;
    res.ack_msg         = struct('blk_pass', [], 'n_blocks_ok', 0, ...
        'n_err_corrected', 0, 'est_raw_kdr', -1);
    return;
end

switch method
    case 'none'
        bits_out = bb(1 : n);
        blk_pass = true(1, 1);
        res.method          = method;
        res.n_blocks        = 1;
        res.n_blocks_ok     = 1;
        res.bits_out        = bits_out;
        res.blk_pass        = blk_pass;
        res.n_err_corrected = 0;
        res.est_raw_kdr     = NaN;
        res.sec_rate        = 1.0;

    case 'crc'
        Xb       = reshape(bb(1 : n_blk * n), n, n_blk).';
        crcs_a   = double(msg.crcs(:).');
        blk_pass = false(1, n_blk);
        for i = 1:n_blk
            blk_pass(i) = (crc8_ccitt(Xb(i, :)) == crcs_a(i));
        end
        bits_out = reshape(Xb(blk_pass, :).', 1, []);
        crc_leak = min(8, n);
        res.method          = method;
        res.n_blocks        = n_blk;
        res.n_blocks_ok     = nnz(blk_pass);
        res.bits_out        = bits_out;
        res.blk_pass        = blk_pass;
        res.n_err_corrected = 0;
        res.est_raw_kdr     = NaN;
        res.sec_rate        = max(0, (n - crc_leak) / n);

    case {'hamming74', 'bch157'}
        if strcmp(method, 'hamming74')
            code = get_hamming74_code();
        else
            code = get_bch157_code();
        end
        k       = code.k;
        r       = code.n - k;
        Xb      = reshape(bb(1 : n_blk * n), n, n_blk).';
        syn_a   = double(msg.syndromes(:));           % n_blk x 1
        Sa      = int_to_bits_mat(syn_a, r);          % n_blk x r
        Sb      = mod(Xb * code.H.', 2);              % n_blk x r
        dS      = mod(Sa + Sb, 2);                    % n_blk x r
        weights = 2.^(r-1 : -1 : 0).';
        syn_idx = dS * weights + 1;

        E_hat   = code.err_lut(syn_idx, :);           % n_blk x n
        Xb_corr = mod(Xb + E_hat, 2);

        if verify_blocks
            crcs_a   = double(msg.crcs(:).');
            blk_pass = false(1, n_blk);
            for i = 1:n_blk
                blk_pass(i) = (crc8_ccitt(Xb_corr(i, :)) == crcs_a(i));
            end
        else
            blk_pass = true(1, n_blk);
        end

        bits_out = reshape(Xb_corr(blk_pass, :).', 1, []);
        n_ok     = nnz(blk_pass);
        % 僅統計通過驗證區塊中實際被 ECC 修正的位元數 (不洩漏任何金鑰值，但可估計原始 KDR)
        n_err_ok = nnz(E_hat(blk_pass, :));
        est_kdr  = n_err_ok / max(n_ok * n, 1);

        res.method          = method;
        res.n_blocks        = n_blk;
        res.n_blocks_ok     = n_ok;
        res.bits_out        = bits_out;
        res.blk_pass        = blk_pass;
        res.n_err_corrected = n_err_ok;
        res.est_raw_kdr     = est_kdr;
        res.sec_rate        = k / n;
        res.X_blocks        = Xb;
        res.X_corr          = Xb_corr;
        res.E_hat           = E_hat;
        res.n_err_per_blk   = sum(E_hat, 2).';
        res.syndromes_a     = syn_a(:).';
        res.dS_int          = (dS * weights).';

    otherwise
        error('不支援的協商方法: %s', method);
end

est_kdr_tx = res.est_raw_kdr;
if isnan(est_kdr_tx), est_kdr_tx = -1; end
res.ack_msg = struct( ...
    'blk_pass',        double(res.blk_pass(:).'), ...
    'n_blocks_ok',     res.n_blocks_ok, ...
    'n_err_corrected', res.n_err_corrected, ...
    'est_raw_kdr',     est_kdr_tx);
end


%% ---------------- Alice 端: 依 Bob 回傳之 blk_pass 保留通過區塊 ----------------
function res = alice_finalize(pkg, ack_msg)
blk_pass = logical(double(ack_msg.blk_pass(:).') ~= 0);
n_blk    = pkg.n_blocks;

if n_blk == 0 || isempty(blk_pass)
    bits_out = [];
    n_ok     = 0;
elseif strcmp(pkg.method, 'none')
    bits_out = pkg.X_blocks;
    n_ok     = double(~isempty(bits_out));
else
    L_m      = min(n_blk, numel(blk_pass));
    blk_pass = blk_pass(1:L_m);
    bits_out = reshape(pkg.X_blocks(blk_pass, :).', 1, []);
    n_ok     = nnz(blk_pass);
end

est_kdr = double(ack_msg.est_raw_kdr);
if est_kdr < 0, est_kdr = NaN; end

res.method          = pkg.method;
res.n_blocks        = n_blk;
res.n_blocks_ok     = n_ok;
res.bits_out        = bits_out;
res.blk_pass        = blk_pass;
res.n_err_corrected = double(ack_msg.n_err_corrected);
res.est_raw_kdr     = est_kdr;
res.sec_rate        = pkg.sec_rate;
res.X_blocks        = pkg.X_blocks;
res.syndromes       = pkg.msg.syndromes;
res.crcs            = pkg.msg.crcs;
end


%% ---------------- Eve 端: 利用公開 Syndrome 與 blk_pass 嘗試推導協商位元 ----------------
function res = eve_attack(bits_e, msg, ack_msg)
be            = double(bits_e(:).') ~= 0;
be            = double(be);
method        = lower(char(msg.method));
n_blk         = double(msg.n_blocks);
n             = double(msg.n);
verify_blocks = logical(msg.verify_blocks);

if n_blk <= 0 || n <= 0
    res = struct('method', method, 'n_blocks', 0, 'n_blocks_ok', 0, ...
        'bits_out', [], 'blk_pass', false(1, 0), 'n_crc_pass', 0, ...
        'crc_pass_mask', false(1, 0), 'n_err_corrected', 0, ...
        'est_raw_kdr', NaN, 'sec_rate', 0, 'X_blocks', [], 'X_corr', [], ...
        'E_hat', [], 'n_err_per_blk', []);
    return;
end

% 若 Eve 因漏封包導致位元長度略短，補零至 n_blk * n 以完成最佳猜測攻擊
if numel(be) < n_blk * n
    be = [be, zeros(1, n_blk * n - numel(be))];
end

% 取得公開通道上 Bob 回傳給 Alice 的存活區塊遮罩 blk_pass
blk_pass_ab = true(1, n_blk);
if ~isempty(ack_msg) && isstruct(ack_msg) && isfield(ack_msg, 'blk_pass') && ~isempty(ack_msg.blk_pass)
    bp = logical(double(ack_msg.blk_pass(:).') ~= 0);
    L_bp = min(n_blk, numel(bp));
    blk_pass_ab = false(1, n_blk);
    blk_pass_ab(1:L_bp) = bp(1:L_bp);
end

switch method
    case 'none'
        Xe            = be(1 : n);
        Xe_corr       = Xe;
        E_hat         = zeros(1, n);
        crc_pass_mask = false(1, 1);
        bits_out      = Xe_corr;
        sec_rate      = 1.0;

    case 'crc'
        Xe            = reshape(be(1 : n_blk * n), n, n_blk).';
        Xe_corr       = Xe;
        E_hat         = zeros(n_blk, n);
        crcs_a        = double(msg.crcs(:).');
        crc_pass_mask = false(1, n_blk);
        for i = 1:n_blk
            if i <= numel(crcs_a)
                crc_pass_mask(i) = (crc8_ccitt(Xe(i, :)) == crcs_a(i));
            end
        end
        bits_out = reshape(Xe_corr(blk_pass_ab, :).', 1, []);
        sec_rate = max(0, (n - min(8, n)) / n);

    case {'hamming74', 'bch157'}
        if strcmp(method, 'hamming74')
            code = get_hamming74_code();
        else
            code = get_bch157_code();
        end
        k       = code.k;
        r       = code.n - k;
        Xe      = reshape(be(1 : n_blk * n), n, n_blk).';
        syn_a   = double(msg.syndromes(:));
        Sa      = int_to_bits_mat(syn_a, r);
        Se      = mod(Xe * code.H.', 2);
        dS      = mod(Sa + Se, 2);
        weights = 2.^(r-1 : -1 : 0).';
        syn_idx = dS * weights + 1;

        E_hat   = code.err_lut(syn_idx, :);
        Xe_corr = mod(Xe + E_hat, 2);

        crc_pass_mask = false(1, n_blk);
        if verify_blocks && isfield(msg, 'crcs') && ~isempty(msg.crcs)
            crcs_a = double(msg.crcs(:).');
            for i = 1:min(n_blk, numel(crcs_a))
                crc_pass_mask(i) = (crc8_ccitt(Xe_corr(i, :)) == crcs_a(i));
            end
        end
        % Eve 強制保留 Alice/Bob 公開通過之相同區塊索引，以湊齊同長度位元進入 SHA-256
        bits_out = reshape(Xe_corr(blk_pass_ab, :).', 1, []);
        sec_rate = k / n;

    otherwise
        error('不支援的協商方法: %s', method);
end

n_ok     = nnz(blk_pass_ab);
n_err_ok = nnz(E_hat(blk_pass_ab, :));

res.method          = method;
res.n_blocks        = n_blk;
res.n_blocks_ok     = n_ok;
res.bits_out        = bits_out;
res.blk_pass        = blk_pass_ab;
res.n_crc_pass      = nnz(crc_pass_mask & blk_pass_ab);
res.crc_pass_mask   = crc_pass_mask;
res.n_err_corrected = n_err_ok;
res.est_raw_kdr     = n_err_ok / max(n_ok * n, 1);
res.sec_rate        = sec_rate;
res.X_blocks        = Xe;
res.X_corr          = Xe_corr;
res.E_hat           = E_hat;
res.n_err_per_blk   = sum(E_hat, 2).';
end


%% ---------------- Hamming (7,4,1) & BCH (15,7,2) 核心 ----------------
function M = int_to_bits_mat(vals, r)
n_rows = numel(vals);
M = zeros(n_rows, r);
v = uint32(vals(:));
for b = 1:r
    M(:, b) = double(bitget(v, r - b + 1));
end
end


function code = get_hamming74_code()
persistent cached
if ~isempty(cached), code = cached; return; end
H = [0 0 0 1 1 1 1; ...
     0 1 1 0 0 1 1; ...
     1 0 1 0 1 0 1];
code = build_syndrome_lut(H, 7, 4, 1);
cached = code;
end


function code = get_bch157_code()
persistent cached
if ~isempty(cached), code = cached; return; end
g = [1 1 1 0 1 0 0 0 1];
n = 15; k = 7; r = n - k;
H = zeros(r, n);
for j = 1:n
    poly = zeros(1, n); poly(j) = 1;
    rem_p = gf2_rem(poly, g);
    H(:, j) = rem_p(:);
end
code = build_syndrome_lut(H, n, k, 2);
cached = code;
end


function rem_p = gf2_rem(dividend, divisor)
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
weights = 2.^(r-1 : -1 : 0).';

if t >= 1
    for i = 1:n
        e = zeros(1, n); e(i) = 1;
        idx = mod(e * H.', 2) * weights + 1;
        err_lut(idx, :) = e;
    end
end
if t >= 2
    for i = 1:n-1
        for j = i+1:n
            e = zeros(1, n); e(i) = 1; e(j) = 1;
            idx = mod(e * H.', 2) * weights + 1;
            err_lut(idx, :) = e;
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


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
