function out = skg_single_privacy_amp(action, varargin)
% SKG_SINGLE_PRIVACY_AMP 單端隱私放大 (SHA-256)、金鑰驗證標籤與流加密/解密模組
%
% 用法:
%   1. 隱私放大 (單端產生最終金鑰 + 64-bit 驗證標籤):
%        pa = skg_single_privacy_amp('extract', bits, opts)
%      opts: .target_bits (0=自動), .secret_rate (預設 7/15), .salt (公開鹽值)
%   2. 加密明文字串 (SHA-256 CTR Stream Cipher + 64-bit MAC 驗證碼):
%        pkt = skg_single_privacy_amp('encrypt', plaintext_str, key_hex, nonce_u32)
%      回傳: pkt.raw_bytes (uint8 封包), pkt.cipher_hex, pkt.nonce_hex, pkt.mac_hex
%   3. 解密封包並驗證完整性:
%        dec = skg_single_privacy_amp('decrypt', raw_bytes, key_hex)
%      回傳: dec.ok, dec.mac_ok, dec.plaintext, dec.cipher_hex, dec.nonce_hex

switch lower(action)
    case 'extract'
        bits = varargin{1};
        opts = struct();
        if numel(varargin) >= 2 && ~isempty(varargin{2}), opts = varargin{2}; end
        out = do_extract(bits, opts);

    case 'encrypt'
        plaintext = varargin{1};
        key_hex   = varargin{2};
        nonce     = [];
        if numel(varargin) >= 3, nonce = varargin{3}; end
        out = do_encrypt(plaintext, key_hex, nonce);

    case 'decrypt'
        raw_bytes = varargin{1};
        key_hex   = varargin{2};
        out = do_decrypt(raw_bytes, key_hex);

    otherwise
        error('未知 action: %s (應為 extract / encrypt / decrypt)', action);
end
end


%% ---------------- 1. 隱私放大 (Counter-Mode SHA-256) ----------------
function pa = do_extract(bits, opts)
opts = set_default(opts, 'target_bits', 0);
opts = set_default(opts, 'secret_rate', 7/15);
opts = set_default(opts, 'salt',        'PHY-SKG-USRP-2026');

b = double(bits(:).') ~= 0;
L = numel(b);

if L == 0
    pa.key_bits   = [];
    pa.key_hex    = '';
    pa.n_key_bits = 0;
    pa.verify_tag = '';
    return;
end

if isfield(opts, 'exact_bits') && opts.exact_bits > 0
    n_out = floor(opts.exact_bits / 8) * 8;
elseif opts.target_bits > 0
    n_out = min(opts.target_bits, max(0, floor(L * opts.secret_rate / 8) * 8));
else
    n_out = floor(L * opts.secret_rate / 8) * 8;
end

if n_out <= 0
    pa.key_bits   = [];
    pa.key_hex    = '';
    pa.n_key_bits = 0;
    pa.verify_tag = '';
    return;
end

[key_bits, key_hex] = sha256_extract(b, n_out, opts.salt);
tag_full = sha256_hex(['VERIFY|' key_hex]);

pa.key_bits   = key_bits;
pa.key_hex    = key_hex;
pa.n_key_bits = n_out;
pa.verify_tag = tag_full(1:16);   % 64-bit 公開驗證標籤 (不洩漏金鑰)
end


%% ---------------- 2. SHA-256 CTR 流加密 + 64-bit MAC ----------------
% 封包格式 (raw_bytes):
%   [0..1]   Magic (2 bytes): 0x53, 0x4B ('SK')
%   [2..9]   Nonce (8 bytes): 隨機 64-bit nonce
%   [10..11] Len   (2 bytes): uint16 big-endian 密文長度 (bytes)
%   [12..12+Len-1] Ciphertext (Len bytes)
%   [12+Len..12+Len+7] MAC (8 bytes): SHA-256('MAC|' || key || nonce || len || ciphertext) 前 8 bytes
function pkt = do_encrypt(plaintext_str, key_hex, nonce_in)
pt_bytes = unicode2native(char(plaintext_str), 'UTF-8');
pt_bytes = uint8(pt_bytes(:).');
n_pt     = numel(pt_bytes);

if isempty(nonce_in)
    nonce = uint8(randi([0 255], 1, 8));
else
    nonce = uint8(nonce_in(:).');
    if numel(nonce) < 8
        nonce = [nonce, zeros(1, 8 - numel(nonce), 'uint8')];
    else
        nonce = nonce(1:8);
    end
end

ks     = generate_keystream(key_hex, nonce, n_pt);
ct     = bitxor(pt_bytes, ks);
len_hi = uint8(floor(n_pt / 256));
len_lo = uint8(mod(n_pt, 256));
hdr    = [uint8([83, 75]), nonce, len_hi, len_lo];   % 'SK' + nonce(8) + len(2)
mac    = compute_mac8(key_hex, [hdr, ct]);

pkt.raw_bytes  = [hdr, ct, mac];
pkt.pt_bytes   = pt_bytes;
pkt.keystream  = ks;
pkt.cipher     = ct;
pkt.cipher_hex = bytes_to_hex(ct);
pkt.nonce_hex  = bytes_to_hex(nonce);
pkt.mac_hex    = bytes_to_hex(mac);
pkt.n_pt_bytes = n_pt;
pkt.key_hex    = lower(strtrim(char(key_hex)));
pkt.key_bits   = hex_to_bits(pkt.key_hex);
pkt.n_key_bits = numel(pkt.key_bits);
end


%% ---------------- 3. SHA-256 CTR 流解密 + MAC 驗證 ----------------
function dec = do_decrypt(raw_bytes, key_hex)
raw = uint8(raw_bytes(:).');
dec.ok         = false;
dec.mac_ok     = false;
dec.plaintext  = '';
dec.cipher_hex = '';
dec.nonce_hex  = '';
dec.reason     = '';
dec.key_hex    = lower(strtrim(char(key_hex)));
dec.key_bits   = hex_to_bits(dec.key_hex);
dec.n_key_bits = numel(dec.key_bits);

if numel(raw) < 20   % 至少 2(magic)+8(nonce)+2(len)+0(ct)+8(mac)
    dec.reason = '封包長度不足';
    return;
end
if raw(1) ~= uint8(83) || raw(2) ~= uint8(75)
    dec.reason = 'Magic header 不符';
    return;
end

nonce = raw(3:10);
n_pt  = double(raw(11)) * 256 + double(raw(12));
if numel(raw) < 12 + n_pt + 8
    dec.reason = sprintf('封包截斷 (預期 %d bytes，實收 %d bytes)', 12 + n_pt + 8, numel(raw));
    return;
end

hdr    = raw(1:12);
ct     = raw(13 : 12 + n_pt);
mac_rx = raw(13 + n_pt : 20 + n_pt);
mac_ex = compute_mac8(key_hex, [hdr, ct]);

ks     = generate_keystream(key_hex, nonce, n_pt);
pt     = bitxor(ct, ks);

dec.nonce_hex  = bytes_to_hex(nonce);
dec.cipher_hex = bytes_to_hex(ct);
dec.cipher     = ct;
dec.keystream  = ks;
dec.pt_bytes   = pt;
dec.mac_ok     = isequal(mac_rx, mac_ex);
dec.ok         = dec.mac_ok;
if dec.mac_ok
    dec.plaintext = native2unicode(pt, 'UTF-8');
    dec.reason    = 'OK';
else
    % 即使金鑰錯誤也輸出亂碼 (供 Demo 對照 Eve 竊聽解密失敗畫面)
    printable = pt;
    printable(printable < 32 | printable > 126) = uint8('.');
    dec.plaintext = char(printable);
    dec.reason    = 'MAC 驗證失敗 (金鑰不符或封包損毀)';
end
end


%% ---------------- 密碼學底層 (純 MATLAB FIPS 180-4 SHA-256，免 Java/Toolbox) ----------------
function ks = generate_keystream(key_hex, nonce, n_bytes)
if n_bytes == 0
    ks = zeros(1, 0, 'uint8');
    return;
end
n_blk = ceil(n_bytes / 32);
buf   = zeros(1, n_blk * 32, 'uint8');
k_b   = uint8(char(key_hex));
tag_b = uint8('CTR|');
for blk = 1:n_blk
    ctr_b = typecast(swapbytes(uint32(blk)), 'uint8');
    dig   = sha256_bytes([tag_b, k_b, uint8(nonce(:).'), ctr_b]);
    buf((blk - 1) * 32 + (1:32)) = dig;
end
ks = buf(1:n_bytes);
end


function mac8 = compute_mac8(key_hex, data_bytes)
dig  = sha256_bytes([uint8('MAC|'), uint8(char(key_hex)), uint8(data_bytes(:).')]);
mac8 = dig(1:8);
end


function [key_bits, key_hex] = sha256_extract(bits, n_out, salt)
in_bytes  = bits_to_bytes(bits);
n_blocks  = ceil(n_out / 256);
all_bytes = zeros(1, n_blocks * 32, 'uint8');
salt_b    = uint8(char(salt));
for blk = 1:n_blocks
    ctr_b = typecast(swapbytes(uint32(blk)), 'uint8');
    dig   = sha256_bytes([salt_b, ctr_b, in_bytes]);
    all_bytes((blk - 1) * 32 + (1:32)) = dig;
end
n_bytes       = ceil(n_out / 8);
sel_bytes     = all_bytes(1:n_bytes);
key_bits_full = bytes_to_bits(sel_bytes);
key_bits      = key_bits_full(1:n_out);
key_hex       = bytes_to_hex(sel_bytes);
end


function hex_str = sha256_hex(str_in)
dig     = sha256_bytes(uint8(char(str_in)));
hex_str = bytes_to_hex(dig);
end


function digest = sha256_bytes(msg)
% 純 MATLAB 標準 FIPS 180-4 SHA-256 (不依賴 Java / OpenJDK)
persistent K_sha256 H0_sha256
if isempty(K_sha256)
    K_sha256 = uint32([ ...
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, ...
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, ...
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, ...
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, ...
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, ...
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, ...
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, ...
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2]);
    H0_sha256 = uint32([ ...
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, ...
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19]);
end

m       = uint8(msg(:).');
bit_len = uint64(numel(m)) * uint64(8);
pad_len = mod(55 - mod(numel(m), 64) + 64, 64);
len_b   = typecast(swapbytes(bit_len), 'uint8');
padded  = [m, uint8(128), zeros(1, pad_len, 'uint8'), len_b];

H     = H0_sha256;
n_blk = numel(padded) / 64;
W     = zeros(1, 64, 'uint32');

for blk = 1:n_blk
    chunk = padded((blk - 1) * 64 + (1:64));
    W(1:16) = swapbytes(typecast(chunk, 'uint32'));
    for t = 17:64
        s0 = bitxor(bitxor(rotr32(W(t-15), 7), rotr32(W(t-15), 18)), bitshift(W(t-15), -3));
        s1 = bitxor(bitxor(rotr32(W(t-2), 17), rotr32(W(t-2), 19)),  bitshift(W(t-2), -10));
        W(t) = add32(add32(add32(W(t-16), s0), W(t-7)), s1);
    end

    a = H(1); b = H(2); c = H(3); d = H(4);
    e = H(5); f = H(6); g = H(7); h = H(8);

    for t = 1:64
        S1    = bitxor(bitxor(rotr32(e, 6), rotr32(e, 11)), rotr32(e, 25));
        ch    = bitxor(bitand(e, f), bitand(bitcmp(e), g));
        temp1 = add32(add32(add32(add32(h, S1), ch), K_sha256(t)), W(t));
        S0    = bitxor(bitxor(rotr32(a, 2), rotr32(a, 13)), rotr32(a, 22));
        maj   = bitxor(bitxor(bitand(a, b), bitand(a, c)), bitand(b, c));
        temp2 = add32(S0, maj);

        h = g; g = f; f = e;
        e = add32(d, temp1);
        d = c; c = b; b = a;
        a = add32(temp1, temp2);
    end

    H(1) = add32(H(1), a); H(2) = add32(H(2), b);
    H(3) = add32(H(3), c); H(4) = add32(H(4), d);
    H(5) = add32(H(5), e); H(6) = add32(H(6), f);
    H(7) = add32(H(7), g); H(8) = add32(H(8), h);
end

digest = typecast(swapbytes(H), 'uint8');
end


function y = rotr32(x, n)
y = bitor(bitshift(x, -n), bitshift(x, 32 - n));
end


function y = add32(x, z)
% MATLAB uint32 加法為飽和運算，需透過 uint64 做 mod 2^32 迴繞加法
y = uint32(bitand(uint64(x) + uint64(z), uint64(0xFFFFFFFF)));
end


function hex_str = bytes_to_hex(b)
if isempty(b)
    hex_str = '';
    return;
end
hex_str = lower(reshape(dec2hex(uint8(b(:).'), 2).', 1, []));
end


function bytes = bits_to_bytes(bits)
bits  = double(bits(:).') ~= 0;
pad   = mod(8 - mod(numel(bits), 8), 8);
b_pad = [bits, zeros(1, pad)];
B     = reshape(b_pad, 8, []).';
w     = [128 64 32 16 8 4 2 1].';
bytes = uint8(B * w).';
end


function bits = bytes_to_bits(bytes)
n    = numel(bytes);
bits = zeros(1, n * 8);
for k = 1:8
    bits(k:8:end) = double(bitget(bytes, 9 - k));
end
end


function bits = hex_to_bits(hex_str)
h = lower(strtrim(char(hex_str)));
h = h((h >= '0' & h <= '9') | (h >= 'a' & h <= 'f'));
if isempty(h)
    bits = zeros(1, 0);
    return;
end
if mod(numel(h), 2) == 1
    h = ['0' h];
end
n_bytes = numel(h) / 2;
b = zeros(1, n_bytes, 'uint8');
for k = 1:n_bytes
    b(k) = uint8(hex2dec(h(2*k-1 : 2*k)));
end
bits = bytes_to_bits(b);
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
