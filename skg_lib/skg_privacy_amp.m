function pa = skg_privacy_amp(bits_a, bits_b, opts)
% SKG_PRIVACY_AMP 隱私放大 (Privacy Amplification, SHA-256) 與金鑰驗證 (Key Verification)
%
% 依據剩餘安全熵 (扣除公開協商洩漏之 syndrome 位元數)，以計數器模式 SHA-256
% (HMAC/HKDF-style: SHA256(salt || counter || reconciled_bits)) 壓縮並均勻化金鑰，
% 並產生獨立的驗證雜湊標籤 (Verification Tag) 確認雙端 100% 金鑰一致。
%
% 輸入:
%   bits_a, bits_b : 協商後的 0/1 位元列向量
%   opts           : struct
%     .target_bits : 目標輸出金鑰長度 (0 = 自動依 secret_rate * L 決定，預設 0)
%     .secret_rate : 安全熵壓縮比例 (例如 Hamming 7/4 -> 4/7, BCH 15/7 -> 7/15，預設 0.45)
%     .salt        : 公開隨機鹽值字串 (預設 'PHY-SKG-USRP-2026')
%
% 輸出:
%   pa : struct 包含 key_a, key_b (0/1 row), hex_a, hex_b, n_key_bits,
%        verify_tag_a, verify_tag_b, verified, key_match, final_kdr

if nargin < 3, opts = struct(); end
opts = set_default(opts, 'target_bits', 0);
opts = set_default(opts, 'secret_rate', 0.45);
opts = set_default(opts, 'salt',        'PHY-SKG-USRP-2026');

ba = double(bits_a(:).') ~= 0;
bb = double(bits_b(:).') ~= 0;
L  = min(numel(ba), numel(bb));

if L == 0
    pa.key_a        = [];
    pa.key_b        = [];
    pa.hex_a        = '';
    pa.hex_b        = '';
    pa.n_key_bits   = 0;
    pa.verify_tag_a = '';
    pa.verify_tag_b = '';
    pa.verified     = false;
    pa.key_match    = false;
    pa.final_kdr    = NaN;
    return;
end

if opts.target_bits > 0
    n_out = min(opts.target_bits, max(1, floor(L * opts.secret_rate)));
else
    % 自動依剩餘安全熵取整至 8-bit 倍數 (至少 8 bits，若安全熵不足則為 0)
    n_out = floor(L * opts.secret_rate / 8) * 8;
end

if n_out <= 0
    pa.key_a        = [];
    pa.key_b        = [];
    pa.hex_a        = '';
    pa.hex_b        = '';
    pa.n_key_bits   = 0;
    pa.verify_tag_a = '';
    pa.verify_tag_b = '';
    pa.verified     = false;
    pa.key_match    = false;
    pa.final_kdr    = NaN;
    return;
end

[key_a, hex_a] = sha256_extract(ba(1:L), n_out, opts.salt);
[key_b, hex_b] = sha256_extract(bb(1:L), n_out, opts.salt);

% 金鑰驗證標籤 (僅公開 Hash，不暴露金鑰本體)
tag_a = sha256_hex(['VERIFY|' hex_a]);
tag_b = sha256_hex(['VERIFY|' hex_b]);

pa.key_a        = key_a;
pa.key_b        = key_b;
pa.hex_a        = hex_a;
pa.hex_b        = hex_b;
pa.n_key_bits   = n_out;
pa.verify_tag_a = tag_a(1:16);   % 64-bit 驗證碼
pa.verify_tag_b = tag_b(1:16);
pa.verified     = strcmp(tag_a, tag_b);
pa.key_match    = isequal(key_a, key_b);
pa.final_kdr    = mean(key_a ~= key_b);
end


function [key_bits, key_hex] = sha256_extract(bits, n_out, salt)
% 將位元打包為位元組，並以 Counter-Mode SHA-256 抽取指定長度金鑰
in_bytes = bits_to_bytes(bits);
n_blocks = ceil(n_out / 256);
all_bytes = zeros(1, n_blocks * 32, 'uint8');
md = java.security.MessageDigest.getInstance('SHA-256');

salt_bytes = uint8(char(salt));
for blk = 1:n_blocks
    md.reset();
    md.update(typecast(salt_bytes, 'int8'));
    md.update(typecast(uint32(blk), 'int8'));
    md.update(typecast(in_bytes, 'int8'));
    dig = typecast(md.digest(), 'uint8');
    all_bytes((blk - 1) * 32 + (1:32)) = dig(:).';
end

n_bytes = ceil(n_out / 8);
sel_bytes = all_bytes(1:n_bytes);
key_bits_full = bytes_to_bits(sel_bytes);
key_bits = key_bits_full(1:n_out);
key_hex  = lower(reshape(dec2hex(sel_bytes, 2).', 1, []));
end


function hex_str = sha256_hex(str_in)
md = java.security.MessageDigest.getInstance('SHA-256');
md.update(typecast(uint8(char(str_in)), 'int8'));
dig = typecast(md.digest(), 'uint8');
hex_str = lower(reshape(dec2hex(dig(:).', 2).', 1, []));
end


function bytes = bits_to_bytes(bits)
bits = double(bits(:).') ~= 0;
pad  = mod(8 - mod(numel(bits), 8), 8);
b_pad = [bits, zeros(1, pad)];
B = reshape(b_pad, 8, []).';
w = [128 64 32 16 8 4 2 1].';
bytes = uint8(B * w).';
end


function bits = bytes_to_bits(bytes)
n = numel(bytes);
bits = zeros(1, n * 8);
for k = 1:8
    bits(k:8:end) = double(bitget(bytes, 9 - k));
end
end


function s = set_default(s, field, val)
if ~isfield(s, field) || isempty(s.(field))
    s.(field) = val;
end
end
