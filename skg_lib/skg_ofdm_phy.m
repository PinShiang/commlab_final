function varargout = skg_ofdm_phy(action, varargin)
% SKG_OFDM_PHY 統一 OFDM 實體層、USRP-2920 收發控制、TCP JSON 訊息與加密資料封包模組
%
% 沿用已於 USRP-2920 驗證之高速 TDD OFDM 架構 (Fs = 5 MHz, 64-FFT, 16-CP, 48 data + 4 pilot)，
% 並新增「加密資料 OFDM 封包」(含 Hamming(7,4) FEC 與擾碼) 供端對端空中加密傳輸 Demo 使用。
%
% 主要動作 (action):
%   'create_system'      : sys = skg_ofdm_phy('create_system', Fs, n_syms)
%   'bank_index'         : b   = skg_ofdm_phy('bank_index', dir, p)
%   'create_radio'       : radio = skg_ofdm_phy('create_radio', cfg, sys)
%   'create_rx_radio'    : radio = skg_ofdm_phy('create_rx_radio', cfg, sys)
%   'set_release_mode'   : radio = skg_ofdm_phy('set_release_mode', radio, use_release)
%   'release_radio'      : skg_ofdm_phy('release_radio', radio)
%   'tx_until_msg'       : msg = skg_ofdm_phy('tx_until_msg', radio, conn, sys, wave, timeout_s)
%   'rx_prepare'         : skg_ofdm_phy('rx_prepare', sys, radio)
%   'capture_probe'      : [ok, res, info] = skg_ofdm_phy('capture_probe', sys, radio, exp_b, timeout_s)
%   'capture_any_probe'  : [ok, res, bank_id, info] = skg_ofdm_phy('capture_any_probe', sys, radio, timeout_s)
%   'build_data_frame'   : [tx_chunk, tx_wave] = skg_ofdm_phy('build_data_frame', sys, raw_bytes)
%   'demod_data_wave'    : [ok, res] = skg_ofdm_phy('demod_data_wave', sys, rx_raw)
%   'capture_data_frame' : [ok, res, info] = skg_ofdm_phy('capture_data_frame', sys, radio, timeout_s)
%   'tcp_send'           : skg_ofdm_phy('tcp_send', conn, s)
%   'tcp_recv'           : s = skg_ofdm_phy('tcp_recv', conn, timeout_s)
%   'tcp_flush'          : skg_ofdm_phy('tcp_flush', conn)
%   'is_msg'             : tf = skg_ofdm_phy('is_msg', m, cmd, [p])
%   'diag_str'           : str = skg_ofdm_phy('diag_str', info)

switch lower(action)
    case 'create_system'
        varargout{1} = create_system(varargin{:});
    case 'bank_index'
        varargout{1} = bank_index(varargin{:});
    case 'create_radio'
        varargout{1} = create_radio(varargin{:});
    case 'create_rx_radio'
        varargout{1} = create_rx_radio(varargin{:});
    case 'set_release_mode'
        varargout{1} = set_release_mode(varargin{:});
    case 'release_radio'
        release_radio(varargin{:});
    case 'tx_until_msg'
        varargout{1} = tx_until_msg(varargin{:});
    case 'rx_prepare'
        rx_prepare(varargin{:});
    case 'capture_probe'
        [varargout{1:3}] = capture_probe(varargin{:});
    case 'capture_any_probe'
        [varargout{1:4}] = capture_any_probe(varargin{:});
    case 'build_data_frame'
        [varargout{1:2}] = build_data_frame(varargin{:});
    case 'demod_data_wave'
        [varargout{1:2}] = demod_data_wave(varargin{:});
    case 'capture_data_frame'
        [varargout{1:3}] = capture_data_frame(varargin{:});
    case 'tcp_send'
        tcp_send(varargin{:});
    case 'tcp_recv'
        varargout{1} = tcp_recv(varargin{:});
    case 'tcp_flush'
        tcp_flush(varargin{:});
    case 'is_msg'
        varargout{1} = is_msg(varargin{:});
    case 'diag_str'
        varargout{1} = diag_str(varargin{:});
    otherwise
        error('skg_ofdm_phy: 未知 action "%s"', action);
end
end


%% ========================================================================
%  1. OFDM 系統參數與 4 組 TDD 探測波形
%  ========================================================================
function sys = create_system(Fs, n_syms)
sys.Fs          = Fs;
sys.N_FFT       = 64;
sys.N_CP        = 16;
sys.N_SYM_LEN   = sys.N_FFT + sys.N_CP;
sys.N_SYMS      = n_syms;
sys.pilot_sc    = [8, 22, 44, 58];
sys.used_sc     = [2:27, 39:64];
sys.data_sc     = setdiff(sys.used_sc, sys.pilot_sc);
sys.num_data_sc = numel(sys.data_sc);
sys.power_scale = sqrt(52/64);

S = sqrt(13/6) * [0,0,1+1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,0, ...
    0,0,0,-1-1j,0,0,0,-1-1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0,0,1+1j,0,0].';
sts_f = zeros(64, 1); sts_f(2:27) = S(28:53); sts_f(39:64) = S(1:26);
sts_t = ifft(sts_f) * sqrt(64) * sys.power_scale;
sys.sts_time = [sts_t(33:64); repmat(sts_t, 4, 1)];

L = [1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,0, ...
    1,-1,-1,1,1,-1,1,-1,1,-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,1,-1,1,1,1,1].';
lts_f = zeros(64, 1); lts_f(2:27) = L(28:53); lts_f(39:64) = L(1:26);
lts_t = ifft(lts_f) * sqrt(64) * sys.power_scale;
sys.lts_f        = lts_f;
sys.lts_t_single = lts_t;
sys.lts_mf       = flipud(conj(lts_t));
sys.lts_time     = [lts_t(33:64); lts_t; lts_t];

sys.preamble_len = numel(sys.sts_time) + numel(sys.lts_time);
sys.frame_len    = sys.preamble_len + sys.N_SYMS * sys.N_SYM_LEN;
sys.pad_len      = max(320, ceil(0.22 * sys.frame_len));
sys.tx_cycle_len = 2 * sys.pad_len + sys.frame_len;

sys.RX_SKIP              = 512;
sys.rx_length            = sys.RX_SKIP + 3 * sys.tx_cycle_len;
sys.N_RX_WARM_READS_COLD = max(1, ceil(0.003 * Fs / sys.rx_length));

sys.tx_chunk_cycles = max(3, round(0.0025 * Fs / sys.tx_cycle_len));
sys.tx_chunk_s      = (sys.tx_chunk_cycles * sys.tx_cycle_len) / Fs;

% 單一加密資料 Frame 容量 (Hamming(7,4) FEC)
sys.raw_bits_per_frame = sys.num_data_sc * 2 * sys.N_SYMS;
sys.fec_n_blocks       = floor(sys.raw_bits_per_frame / 7);
sys.max_data_bytes     = floor((sys.fec_n_blocks * 4) / 8);    % n_syms=12 -> 82 bytes
sys.max_plaintext_bytes = max(0, sys.max_data_bytes - 20);     % 扣除 20-byte 封包標頭+MAC -> 62 bytes

% 固定擾碼序列 (資料封包專用，確保 PAPR 穩定且不與探測波形混淆)
rng(9999);
sys.data_scrambler = randi([0 1], sys.raw_bits_per_frame, 1);

seeds = [101, 202, 303, 404];
waves = cell(1, 4); bits = cell(1, 4); Xs = cell(1, 4);
for b = 1:4
    [waves{b}, bits{b}, Xs{b}] = gen_qpsk_frame(sys, seeds(b));
end
common_peak = max(cellfun(@(w) max(abs(w)), waves));
tx_scale    = 0.70 / common_peak;
sys.tx_scale = tx_scale;
for b = 1:4
    sys.bank(b).tx_wave  = complex(waves{b} * tx_scale);
    sys.bank(b).tx_chunk = single(repmat(sys.bank(b).tx_wave, sys.tx_chunk_cycles, 1));
    sys.bank(b).tx_bits  = bits{b};
    sys.bank(b).X_data   = Xs{b};
    sys.bank(b).X_unit   = Xs{b}(:) / (norm(Xs{b}(:)) + 1e-12);
end
end


function b = bank_index(dir, p)
b = mod(p - 1, 2) + 1;
if strcmp(dir, 'BA')
    b = b + 2;
end
end


function [tx_wave, tx_bits, X_data] = gen_qpsk_frame(sys, seed)
rng(seed);
tx_bits = randi([0 1], sys.num_data_sc * 2, sys.N_SYMS);
[tx_wave, X_data] = modulate_bits_to_frame(sys, tx_bits);
end


function [tx_wave, X_data] = modulate_bits_to_frame(sys, tx_bits_mat)
b_re   = tx_bits_mat(1:2:end, :);
b_im   = tx_bits_mat(2:2:end, :);
X_data = ((2 * b_re - 1) + 1j * (1 - 2 * b_im)) / sqrt(2);
X = zeros(sys.N_FFT, sys.N_SYMS);
X(sys.data_sc, :)  = X_data;
X(sys.pilot_sc, :) = 1;
x    = ifft(X, sys.N_FFT, 1) * sqrt(sys.N_FFT) * sys.power_scale;
x_cp = [x(end-sys.N_CP+1:end, :); x];
tx_wave = [zeros(sys.pad_len, 1); sys.sts_time; sys.lts_time; x_cp(:); zeros(sys.pad_len, 1)];
end


%% ========================================================================
%  2. USRP-2920 收發物件控制
%  ========================================================================
function radio = create_radio(cfg, sys)
mcr   = 100e6;
decim = mcr / cfg.Fs;
if abs(decim - round(decim)) > 1e-9 || decim < 4 || decim > 512
    error('cfg.Fs = %.3g 無法整除 USRP-2920 100 MHz 時脈 (建議 5e6 或 2.5e6)。', cfg.Fs);
end
decim = round(decim);

fprintf('確認本機 USRP-2920 (%s) ...\n', cfg.usrp_ip);
chk = findsdru(cfg.usrp_ip);
if ~strcmp(chk.Status, 'Success')
    error('找不到 USRP-2920 (%s)，Status = %s。請確認網卡 IP 為 192.168.10.1/24。', ...
        cfg.usrp_ip, chk.Status);
end

radio.tx = comm.SDRuTransmitter( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_tx, ...
    'MasterClockRate',     mcr, ...
    'InterpolationFactor', decim);

radio.rx = comm.SDRuReceiver( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_rx, ...
    'MasterClockRate',     mcr, ...
    'DecimationFactor',    decim, ...
    'SamplesPerFrame',     sys.rx_length, ...
    'OutputDataType',      'single', ...
    'EnableBurstMode',     true, ...
    'NumFramesInBurst',    1);

if strcmp(cfg.antenna_mode, 'single_txrx')
    rx_port = 'TX/RX';
elseif strcmp(cfg.antenna_mode, 'dual_rx2')
    rx_port = 'RX2';
else
    error('cfg.antenna_mode 必須是 ''single_txrx'' 或 ''dual_rx2''。');
end
if isprop(radio.rx, 'ReceiveAntennaPort')
    radio.rx.ReceiveAntennaPort = rx_port;
    fprintf('[天線] ReceiveAntennaPort = ''%s'' (Fs = %.2f MSps, factor = %d, BurstRX = 1)\n', ...
        rx_port, cfg.Fs / 1e6, decim);
else
    warning('此 MATLAB 版本沒有 ReceiveAntennaPort，接收固定走 RX2。');
end

zero_chunk = complex(zeros(size(sys.bank(1).tx_chunk), 'single'));
if strcmp(cfg.switch_mode, 'release')
    radio.can_keep_locked   = false;
    radio.release_on_switch = true;
    try radio.tx(zero_chunk); stopTransmission(radio.tx); release(radio.tx); catch; end
    try radio.rx();           release(radio.rx);                             catch; end
    fprintf('[切換] 使用者指定 release 模式。\n');
else
    locked = false;
    last_err = '';
    for attempt = 1:3
        try
            radio.tx(zero_chunk);
            radio.rx();
            for k_fl = 1:2, radio.rx(); end
            locked = true;
            break;
        catch ME
            last_err = ME.message;
            try stopTransmission(radio.tx); catch; end
            try release(radio.tx);          catch; end
            try release(radio.rx);          catch; end
            if attempt < 3
                fprintf('[切換] 第 %d 次鎖定 TX/RX 失敗 (%s)，1 秒後重試 ...\n', attempt, last_err);
                pause(1.0);
                radio.tx = comm.SDRuTransmitter('Platform', 'N200/N210/USRP2', 'IPAddress', cfg.usrp_ip, ...
                    'CenterFrequency', cfg.fc, 'Gain', cfg.gain_tx, 'MasterClockRate', mcr, 'InterpolationFactor', decim);
                radio.rx = comm.SDRuReceiver('Platform', 'N200/N210/USRP2', 'IPAddress', cfg.usrp_ip, ...
                    'CenterFrequency', cfg.fc, 'Gain', cfg.gain_rx, 'MasterClockRate', mcr, 'DecimationFactor', decim, ...
                    'SamplesPerFrame', sys.rx_length, 'OutputDataType', 'single', 'EnableBurstMode', true, 'NumFramesInBurst', 1);
                if isprop(radio.rx, 'ReceiveAntennaPort'), radio.rx.ReceiveAntennaPort = rx_port; end
            end
        end
    end
    if locked
        radio.can_keep_locked   = true;
        radio.release_on_switch = false;
        fprintf('[切換] TX 與 RX 物件常駐鎖定成功 (無需 release，TX 分段 = %.2f ms，RX 視窗 = %.2f ms)。\n', ...
            sys.tx_chunk_s * 1e3, sys.rx_length / sys.Fs * 1e3);
    elseif strcmp(cfg.switch_mode, 'no_release')
        error('連續 3 次常駐鎖定 TX/RX 皆失敗 (%s)。請確認無其他程式佔用，必要時重插 USRP 電源。', last_err);
    else
        radio.can_keep_locked   = false;
        radio.release_on_switch = true;
        fprintf('[切換] 自動切換為並行預熱 release 模式 (%s)。\n', last_err);
    end
end
end


function radio = create_rx_radio(cfg, sys)
% 純接收 USRP-2920 物件 (供被動竊聽者 Eve 使用，不啟用 TX，完全零發射)
mcr   = 100e6;
decim = mcr / cfg.Fs;
if abs(decim - round(decim)) > 1e-9 || decim < 4 || decim > 512
    error('cfg.Fs = %.3g 無法整除 USRP-2920 100 MHz 時脈 (建議 5e6 或 2.5e6)。', cfg.Fs);
end
decim = round(decim);

fprintf('確認本機 USRP-2920 (%s) [RX-Only 被動監聽] ...\n', cfg.usrp_ip);
chk = findsdru(cfg.usrp_ip);
if ~strcmp(chk.Status, 'Success')
    error('找不到 USRP-2920 (%s)，Status = %s。請確認網卡 IP 為 192.168.10.1/24。', ...
        cfg.usrp_ip, chk.Status);
end

radio.tx = [];
radio.rx = comm.SDRuReceiver( ...
    'Platform',            'N200/N210/USRP2', ...
    'IPAddress',           cfg.usrp_ip, ...
    'CenterFrequency',     cfg.fc, ...
    'Gain',                cfg.gain_rx, ...
    'MasterClockRate',     mcr, ...
    'DecimationFactor',    decim, ...
    'SamplesPerFrame',     sys.rx_length, ...
    'OutputDataType',      'single', ...
    'EnableBurstMode',     true, ...
    'NumFramesInBurst',    1);

if strcmp(cfg.antenna_mode, 'single_txrx')
    rx_port = 'TX/RX';
elseif strcmp(cfg.antenna_mode, 'dual_rx2')
    rx_port = 'RX2';
else
    error('cfg.antenna_mode 必須是 ''single_txrx'' 或 ''dual_rx2''。');
end
if isprop(radio.rx, 'ReceiveAntennaPort')
    radio.rx.ReceiveAntennaPort = rx_port;
    fprintf('[天線] RX-Only ReceiveAntennaPort = ''%s'' (Fs = %.2f MSps, factor = %d)\n', ...
        rx_port, cfg.Fs / 1e6, decim);
else
    warning('此 MATLAB 版本沒有 ReceiveAntennaPort，接收固定走 RX2。');
end

% 預熱接收緩衝區
for k_fl = 1:3
    radio.rx();
end
radio.can_keep_locked   = true;
radio.release_on_switch = false;
end


function radio = set_release_mode(radio, use_release)
radio.release_on_switch = logical(use_release);
if use_release
    try if isfield(radio, 'tx') && ~isempty(radio.tx), stopTransmission(radio.tx); release(radio.tx); end; catch; end
    try if isfield(radio, 'rx') && ~isempty(radio.rx), release(radio.rx); end; catch; end
end
end


function release_radio(radio)
try if isfield(radio, 'tx') && ~isempty(radio.tx), stopTransmission(radio.tx); release(radio.tx); end; catch; end
try if isfield(radio, 'rx') && ~isempty(radio.rx), release(radio.rx); end; catch; end
end


function msg = tx_until_msg(radio, conn, sys, wave, timeout_s)
msg      = [];
T_chunk  = sys.tx_chunk_s;
max_lead = 2.0 * T_chunk;
t0       = tic;
try
    radio.tx(wave);
    t_air_start = toc(t0);
    sent_dur    = T_chunk;

    while conn.NumBytesAvailable == 0 && toc(t0) < timeout_s
        elapsed = toc(t0) - t_air_start;
        if (sent_dur - elapsed) < max_lead
            radio.tx(wave);
            now_el   = toc(t0) - t_air_start;
            sent_dur = max(sent_dur, now_el) + T_chunk;
        end
    end

    if conn.NumBytesAvailable > 0
        msg = tcp_recv(conn, 0.5);
    end

    if ~radio.release_on_switch
        drain_end = t_air_start + sent_dur + 0.001;
        while toc(t0) < drain_end
        end
    end
catch ME
    try release(radio.tx); catch; end
    rethrow(ME);
end
if radio.release_on_switch
    release(radio.tx);
end
end


function rx_prepare(sys, radio)
if radio.release_on_switch
    for k = 1:sys.N_RX_WARM_READS_COLD
        radio.rx();
    end
end
end


%% ========================================================================
%  3. TDD 探測封包擷取與解調
%  ========================================================================
function [ok, res, info] = capture_probe(sys, radio, exp_b, timeout_s)
ok   = false;
res  = struct();
info = struct('n_win', 0, 'diag', struct('rx_peak', 0, 'snr_est_db', -Inf, ...
    'max_Mt', 0, 'best_rho', 0, 'best_tail', 0), 'wrong_bank', 0);
t0 = tic;
while toc(t0) < timeout_s
    rx_raw = double(radio.rx());
    info.n_win = info.n_win + 1;
    [fs_idx, dg, r_clean, p_noise] = detect_frame(sys, rx_raw);
    info.diag = dg;
    if isempty(fs_idx)
        continue;
    end
    r = process_ofdm_frame(sys, r_clean, p_noise, fs_idx);

    y      = r.Y_final(:);
    y_norm = norm(y) + 1e-12;
    rho    = zeros(1, numel(sys.bank));
    for b = 1:numel(sys.bank)
        rho(b) = abs(sys.bank(b).X_unit' * y) / y_norm;
    end
    [~, b_best] = max(rho);
    if b_best == exp_b && rho(exp_b) > 0.35
        r.ber      = mean(r.rx_bits(:) ~= sys.bank(exp_b).tx_bits(:));
        r.bank_rho = rho(exp_b);
        ok  = true;
        res = r;
        return;
    end
    info.wrong_bank = info.wrong_bank + 1;
end
end


function [ok, res, bank_id, info] = capture_any_probe(sys, radio, timeout_s)
% 被動監聽任意方向之 TDD 探測封包 (回傳 bank_id: 1/2 = Alice->Bob, 3/4 = Bob->Alice)
ok      = false;
res     = struct();
bank_id = 0;
info    = struct('n_win', 0, 'diag', struct('rx_peak', 0, 'snr_est_db', -Inf, ...
    'max_Mt', 0, 'best_rho', 0, 'best_tail', 0), 'wrong_bank', 0);
t0 = tic;
while toc(t0) < timeout_s
    rx_raw = double(radio.rx());
    info.n_win = info.n_win + 1;
    [fs_idx, dg, r_clean, p_noise] = detect_frame(sys, rx_raw);
    info.diag = dg;
    if isempty(fs_idx)
        continue;
    end
    r = process_ofdm_frame(sys, r_clean, p_noise, fs_idx);

    y      = r.Y_final(:);
    y_norm = norm(y) + 1e-12;
    rho    = zeros(1, numel(sys.bank));
    for b = 1:numel(sys.bank)
        rho(b) = abs(sys.bank(b).X_unit' * y) / y_norm;
    end
    [rho_max, b_best] = max(rho);
    if rho_max > 0.35
        r.ber      = mean(r.rx_bits(:) ~= sys.bank(b_best).tx_bits(:));
        r.bank_rho = rho_max;
        ok      = true;
        res     = r;
        bank_id = b_best;
        return;
    end
    info.wrong_bank = info.wrong_bank + 1;
end
end


%% ========================================================================
%  4. 加密資料 OFDM 封包編碼 (Hamming(7,4) FEC + 擾碼) 與空中擷取解碼
%  ========================================================================
function [tx_chunk, tx_wave] = build_data_frame(sys, raw_bytes)
raw = uint8(raw_bytes(:).');
if numel(raw) > sys.max_data_bytes
    error('加密封包長度 %d bytes 超過單一 OFDM Frame 上限 (%d bytes)。', numel(raw), sys.max_data_bytes);
end
% 補零至 max_data_bytes -> 轉位元 -> Hamming(7,4) 編碼 -> 擾碼 -> QPSK OFDM
padded    = [raw, zeros(1, sys.max_data_bytes - numel(raw), 'uint8')];
info_bits = bytes_to_bits(padded);
coded     = hamming74_encode(info_bits, sys.fec_n_blocks);
tx_bits_v = zeros(sys.raw_bits_per_frame, 1);
tx_bits_v(1:numel(coded)) = coded(:);
tx_bits_v = double(xor(tx_bits_v ~= 0, sys.data_scrambler ~= 0));

tx_bits_mat = reshape(tx_bits_v, sys.num_data_sc * 2, sys.N_SYMS);
[wave_raw, ~] = modulate_bits_to_frame(sys, tx_bits_mat);
peak = max(abs(wave_raw));
if peak > 1e-12
    tx_wave = complex(wave_raw * (0.70 / peak));
else
    tx_wave = complex(wave_raw);
end
tx_chunk = single(repmat(tx_wave, sys.tx_chunk_cycles, 1));
end


function [ok, res] = demod_data_wave(sys, rx_raw)
ok  = false;
res = struct('raw_bytes', uint8([]), 'snr_db', NaN, 'cfo_hz', NaN, 'n_fec_fixed', 0);
[fs_idx, ~, r_clean, p_noise] = detect_frame(sys, double(rx_raw));
if isempty(fs_idx)
    return;
end
r = process_ofdm_frame(sys, r_clean, p_noise, fs_idx);
rx_bits_v = double(xor(r.rx_bits(:) ~= 0, sys.data_scrambler ~= 0));
[info_bits, n_fixed] = hamming74_decode(rx_bits_v(1 : sys.fec_n_blocks * 7), sys.fec_n_blocks);
raw_bytes = bits_to_bytes(info_bits(1 : sys.max_data_bytes * 8));

% 檢查加密封包 Magic ('SK') 與長度欄位合理性
if numel(raw_bytes) >= 20 && raw_bytes(1) == uint8(83) && raw_bytes(2) == uint8(75)
    n_pt = double(raw_bytes(11)) * 256 + double(raw_bytes(12));
    if (12 + n_pt + 8) <= numel(raw_bytes)
        ok = true;
        res.raw_bytes   = raw_bytes(1 : 12 + n_pt + 8);
        res.snr_db      = r.snr_db;
        res.cfo_hz      = r.cfo_hz;
        res.rss_td_dbfs = r.rss_td_dbfs;
        res.n_fec_fixed = n_fixed;
        res.Y_final     = r.Y_final;
    end
end
end


function [ok, res, info] = capture_data_frame(sys, radio, timeout_s)
ok   = false;
res  = struct();
info = struct('n_win', 0, 'diag', struct('rx_peak', 0, 'snr_est_db', -Inf, ...
    'max_Mt', 0, 'best_rho', 0, 'best_tail', 0), 'wrong_bank', 0);
t0 = tic;
while toc(t0) < timeout_s
    rx_raw = double(radio.rx());
    info.n_win = info.n_win + 1;
    [fs_idx, dg, r_clean, p_noise] = detect_frame(sys, rx_raw);
    info.diag = dg;
    if isempty(fs_idx)
        continue;
    end
    r = process_ofdm_frame(sys, r_clean, p_noise, fs_idx);
    rx_bits_v = double(xor(r.rx_bits(:) ~= 0, sys.data_scrambler ~= 0));
    [info_bits, n_fixed] = hamming74_decode(rx_bits_v(1 : sys.fec_n_blocks * 7), sys.fec_n_blocks);
    raw_bytes = bits_to_bytes(info_bits(1 : sys.max_data_bytes * 8));

    if numel(raw_bytes) >= 20 && raw_bytes(1) == uint8(83) && raw_bytes(2) == uint8(75)
        n_pt = double(raw_bytes(11)) * 256 + double(raw_bytes(12));
        if (12 + n_pt + 8) <= numel(raw_bytes)
            ok = true;
            res.raw_bytes   = raw_bytes(1 : 12 + n_pt + 8);
            res.snr_db      = r.snr_db;
            res.cfo_hz      = r.cfo_hz;
            res.rss_td_dbfs = r.rss_td_dbfs;
            res.n_fec_fixed = n_fixed;
            res.Y_final     = r.Y_final;
            return;
        end
    end
    info.wrong_bank = info.wrong_bank + 1;
end
end


%% ========================================================================
%  5. OFDM 同步與解調核心 (與 phy_skg_alice.m / bob.m 相同)
%  ========================================================================
function [fs_idx, diag, r, noise_floor] = detect_frame(sys, r_raw)
fs_idx = [];
r_tail = r_raw(sys.RX_SKIP : end);
r      = r_raw - mean(r_tail);

blk_pwr     = movmean(abs(r(sys.RX_SKIP : end)).^2, 256);
bp_s        = sort(blk_pwr(:));
n_bp        = numel(bp_s);
noise_floor = bp_s(max(1, round(0.10 * n_bp)));
sig_level   = bp_s(min(n_bp, round(0.90 * n_bp)));

i0 = max(1, sys.RX_SKIP - 64);
rs = r(i0 : end);
D = 16; Lw = 32;
P  = movsum(rs(1:end-D) .* conj(rs(1+D:end)), Lw);
R  = movsum(abs(rs(1+D:end)).^2, Lw);
Mt = abs(P).^2 ./ (R.^2 + 1e-12);
M_plateau = movmean(Mt, [0 127]);

off        = i0 - 1;
skip_loc   = sys.RX_SKIP - off;
max_loc    = max(skip_loc, numel(rs) - sys.frame_len);
diag.rx_peak    = max(abs(r_tail));
diag.snr_est_db = 10 * log10(max(sig_level - noise_floor, 1e-15) / (noise_floor + 1e-15));
diag.max_Mt     = max(M_plateau(skip_loc : max_loc));
diag.best_rho   = 0;
diag.best_tail  = 0;

cand = find((Mt > 0.45) & (M_plateau > 0.65) & ((R / Lw) > 3.5 * noise_floor)) + off;
cand(cand < sys.RX_SKIP | cand > numel(r) - sys.frame_len - 100) = [];

while ~isempty(cand)
    c = cand(1);
    [fs_try, rho_c, tail_c] = fine_timing(sys, r, c, noise_floor);
    if rho_c > diag.best_rho
        diag.best_rho  = rho_c;
        diag.best_tail = tail_c;
    end
    if ~isempty(fs_try)
        fs_idx = fs_try;
        return;
    end
    cand(cand < c + 200) = [];
end
end


function [fs_idx, rho, tail_ratio] = fine_timing(sys, r, c, noise_floor)
fs_idx = []; rho = 0; tail_ratio = 0;
N  = sys.N_FFT;
sr_start = max(1, c - 32);
sr_end   = min(c + 540, numel(r) - N);
if (sr_end - sr_start + 1) <= N, return; end
lc      = abs(conv(r(sr_start : sr_end + N - 1), sys.lts_mf, 'valid'));
lc_pair = lc(1:end-N) + lc(1+N:end);
[~, p]  = max(lc_pair);

l1 = (sr_start + p - 1) - 2;
fs = l1 - 32 - numel(sys.sts_time);
if fs < sys.RX_SKIP || fs + sys.frame_len - 1 > numel(r), return; end

a   = r(l1 + (0:N-1));     a = a - mean(a);
b   = r(l1 + N + (0:N-1)); b = b - mean(b);
rho = abs(a' * b) / (norm(a) * norm(b) + 1e-12);

Y      = abs(fft(a, N)).^2;
spread = max(Y(sys.used_sc)) / (mean(Y(sys.used_sc)) + 1e-12);

rf         = r(fs : fs + sys.frame_len - 1);
p_pre      = mean(abs(rf(1:sys.preamble_len)).^2);
n_tail     = min(5, sys.N_SYMS) * sys.N_SYM_LEN;
p_tail     = mean(abs(rf(end - n_tail + 1 : end)).^2);
tail_ratio = p_tail / (p_pre + 1e-12);

if rho > 0.70 && spread < 18 && p_pre > 3.5 * noise_floor && tail_ratio > 0.30 && tail_ratio < 3.0
    fs_idx = fs;
end
end


function res = process_ofdm_frame(sys, r_clean, p_noise, fs_idx)
rf      = r_clean(fs_idx : fs_idx + sys.frame_len - 1);
rf_nodc = rf - mean(rf);
res.frame_start = fs_idx;
res.rx_peak     = max(abs(rf));

p_total         = mean(abs(rf_nodc).^2);
p_sig           = max(p_total - p_noise, 0.05 * p_total);
res.rss_td_dbfs = 10 * log10(p_sig + 1e-12);
res.snr_db      = 10 * log10(p_sig / (p_noise + 1e-12));

N = sys.N_FFT; Ncp = sys.N_CP; ps = sys.power_scale; Ns = sys.N_SYMS; used = sys.used_sc;
n   = (0:numel(rf_nodc)-1).';
l1i = numel(sys.sts_time) + 32 + (1:N);
l2i = l1i + N;

w_c = angle(rf_nodc(97:240)' * rf_nodc(113:256)) / 16;
rc  = rf_nodc .* exp(-1j * w_c * n);
w_f = angle(rc(l1i)' * rc(l2i)) / 64;
w   = w_c + w_f;
res.cfo_hz = w / (2*pi) * sys.Fs;
rcorr      = rf_nodc .* exp(-1j * w * n);

Yl = (fft(rcorr(l1i), N) + fft(rcorr(l2i), N)) / 2 / (sqrt(N) * ps);
H  = zeros(N, 1);
H(used) = Yl(used) ./ sys.lts_f(used);
res.H_est      = H;
res.rss_csi_db = 10 * log10(mean(abs(H(used)).^2) + 1e-12);

pay  = reshape(rcorr(sys.preamble_len+1:end), sys.N_SYM_LEN, Ns);
Y    = fft(pay(Ncp+1:end, :), N, 1) / (sqrt(N) * ps);
Y_eq = zeros(N, Ns);
Y_eq(used, :) = Y(used, :) ./ (H(used) + 1e-12);
ph  = angle(mean(Y_eq(sys.pilot_sc, :), 1));
Y_p = Y_eq .* exp(-1j * ph);
res.Y_final = Y_p(sys.data_sc, :);

rx_bits = zeros(sys.num_data_sc * 2, Ns);
rx_bits(1:2:end, :) = double(real(res.Y_final) > 0);
rx_bits(2:2:end, :) = double(imag(res.Y_final) < 0);
res.rx_bits = rx_bits;
end


%% ========================================================================
%  6. Hamming(7,4) FEC (供加密資料 OFDM 封包抗雜訊)
%  ========================================================================
function coded = hamming74_encode(bits, n_blk)
% Systematic Hamming(7,4): [d1 d2 d3 d4 p1 p2 p3]
G = [1 0 0 0 1 1 0; ...
     0 1 0 0 1 0 1; ...
     0 0 1 0 0 1 1; ...
     0 0 0 1 1 1 1];
b = double(bits(:).') ~= 0;
if numel(b) < n_blk * 4
    b = [b, zeros(1, n_blk * 4 - numel(b))];
end
D = reshape(b(1 : n_blk * 4), 4, n_blk).';
C = mod(D * G, 2);
coded = reshape(C.', 1, []);
end


function [info_bits, n_fixed] = hamming74_decode(coded_bits, n_blk)
H = [1 1 0 1 1 0 0; ...
     1 0 1 1 0 1 0; ...
     0 1 1 1 0 0 1];
% Syndrome 1..7 -> 對應單 bit 錯誤位置 (依 H 各行)
syn_to_pos = zeros(1, 7);
for col = 1:7
    s_val = H(1, col) * 4 + H(2, col) * 2 + H(3, col);
    syn_to_pos(s_val) = col;
end

C = reshape(double(coded_bits(1 : n_blk * 7) ~= 0), 7, n_blk).';
S = mod(C * H.', 2);
s_idx = S(:, 1) * 4 + S(:, 2) * 2 + S(:, 3);
n_fixed = 0;
for i = 1:n_blk
    if s_idx(i) > 0
        pos = syn_to_pos(s_idx(i));
        C(i, pos) = 1 - C(i, pos);
        n_fixed = n_fixed + 1;
    end
end
info_bits = reshape(C(:, 1:4).', 1, []);
end


function bits = bytes_to_bits(bytes)
n    = numel(bytes);
bits = zeros(1, n * 8);
for k = 1:8
    bits(k:8:end) = double(bitget(uint8(bytes), 9 - k));
end
end


function bytes = bits_to_bytes(bits)
b   = double(bits(:).') ~= 0;
pad = mod(8 - mod(numel(b), 8), 8);
b   = [b, zeros(1, pad)];
B   = reshape(b, 8, []).';
w   = [128 64 32 16 8 4 2 1].';
bytes = uint8(B * w).';
end


%% ========================================================================
%  7. TCP JSON 通訊輔助函式
%  ========================================================================
function tcp_send(conn, s)
writeline(conn, jsonencode(s));
end


function s = tcp_recv(conn, timeout_s)
s = [];
if conn.NumBytesAvailable == 0
    to_val = max(0.05, timeout_s);
    if abs(conn.Timeout - to_val) > 1e-6
        conn.Timeout = to_val;
    end
    ws = warning('off', 'all');
    try
        line = readline(conn);
    catch
        line = "";
    end
    warning(ws);
else
    line = readline(conn);
end
if isempty(line) || strlength(line) == 0
    return;
end
s = jsondecode(char(line));
end


function tcp_flush(conn)
while conn.NumBytesAvailable > 0
    readline(conn);
end
end


function tf = is_msg(m, cmd, p)
tf = ~isempty(m) && isstruct(m) && isfield(m, 'cmd') && strcmp(m.cmd, cmd);
if tf && nargin >= 3
    tf = isfield(m, 'p') && m.p == p;
end
end


function str = diag_str(info)
d   = info.diag;
str = sprintf('windows=%d, wrong_bank=%d, peak=%.3f, SNR_est=%.1f dB, max_Mt=%.2f, LTS_rho=%.2f', ...
    info.n_win, info.wrong_bank, d.rx_peak, d.snr_est_db, d.max_Mt, d.best_rho);
end
