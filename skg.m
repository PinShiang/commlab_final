classdef skg
%SKG  PHY-SKG 共用函式庫 (Alice 與 Bob 共用同一份，避免兩份程式分歧)
%
%  v2 (branch opt/fast-tdd) 為了壓縮雙向探測間隔 dt 做的改動:
%    1. 只支援 dual_rx2：TX 物件走 TX/RX 埠、RX 物件走 RX2 埠，兩者全程不 release。
%    2. RX「保溫」：等待 TCP 訊息時持續讀 RX 視窗 (wait_msg_hot)，buffer 永遠是即時資料，
%       需要擷取時不必再預熱。
%    3. 每回合、每次重試、每個方向都用唯一的探測 payload (seed 由 dir/p/k 決定)，
%       舊 buffer 或自己發射漏進來的訊號一律用相關性濾掉。
%    4. RX 視窗從 ~22.7k 點縮小到 RX_SKIP + 2 個 TX 週期 (~8.3k 點 = 8.3 ms)。
%    5. 量測「實體 dt」：兩個被採用的 Frame 實際到達的時間差 (以 sample index 修正)。
%    6. QPSK 調變/解調改成自己實作，DSP 部分不再需要 Communications Toolbox
%       (只剩 USRP 物件需要)，可以用 skg_selftest.m 在沒有硬體的電腦上離線驗證。

methods (Static)

%% ======================= OFDM 系統與探測波形 =======================
function sys = system(Fs, n_syms, rx_cycles)
    if nargin < 3
        rx_cycles = 2;
    end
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

    Lt = [1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,1,1,-1,-1,1,1,-1,1,-1,1,1,1,1,0, ...
        1,-1,-1,1,1,-1,1,-1,1,-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,1,-1,1,1,1,1].';
    lts_f = zeros(64, 1); lts_f(2:27) = Lt(28:53); lts_f(39:64) = Lt(1:26);
    lts_t = ifft(lts_f) * sqrt(64) * sys.power_scale;
    sys.lts_f        = lts_f;
    sys.lts_t_single = lts_t;
    sys.lts_time     = [lts_t(33:64); lts_t; lts_t];

    sys.preamble_len = numel(sys.sts_time) + numel(sys.lts_time);       % 448
    sys.frame_len    = sys.preamble_len + sys.N_SYMS * sys.N_SYM_LEN;   % 2048 (N_SYMS = 20)
    sys.pad_len      = 1000;
    sys.tx_cycle_len = 2 * sys.pad_len + sys.frame_len;                 % 4048

    % RX 全程常駐，不再有啟動暫態，只留一小段給 DC / 雜訊估計。
    % 視窗 = RX_SKIP + rx_cycles 個 TX 週期，rx_cycles = 2 時保證視窗內至少有一個完整 Frame。
    sys.RX_SKIP         = 200;
    sys.rx_length       = sys.RX_SKIP + rx_cycles * sys.tx_cycle_len;
    sys.win_s           = sys.rx_length / Fs;
    sys.tx_long_cycles  = 10;    % transmitRepeat 用 (背景重複發射)
    sys.tx_short_cycles = 2;     % tx() 串流模式用 (每次呼叫 ~8 ms)

    % 所有探測波共用同一個固定縮放常數 -> 平均發射功率完全一致 (QPSK 每個 payload 平均功率相同)
    pk = 0;
    for s = 1:32
        w  = skg.gen_frame(sys, 9e6 + s);
        pk = max(pk, max(abs(w)));
    end
    sys.tx_scale = 0.70 / pk;
end


function pr = probe(sys, dir, p, k)
% 第 p 回合、第 k 次嘗試、dir 方向 ('AB' 或 'BA') 的唯一探測波。兩端用同樣的 seed 規則各自產生。
    d    = 1 + strcmp(dir, 'BA');
    seed = d * 1e6 + p * 100 + k;
    [w, pr.tx_bits, pr.X_data] = skg.gen_frame(sys, seed);
    w = w * sys.tx_scale;
    a = abs(w);
    c = a > 0.95;                               % 少見的高峰值直接限幅，避免 DAC 飽和
    w(c) = 0.95 * w(c) ./ a(c);
    pr.seed     = seed;
    pr.tx_wave  = complex(w);
    pr.tx_long  = repmat(pr.tx_wave, sys.tx_long_cycles, 1);
    pr.tx_short = repmat(pr.tx_wave, sys.tx_short_cycles, 1);
end


function [tx_wave, tx_bits, X_data] = gen_frame(sys, seed)
    rs      = RandStream('mt19937ar', 'Seed', seed);   % 獨立亂數串流，不影響全域 rng
    tx_bits = randi(rs, [0 1], sys.num_data_sc * 2, sys.N_SYMS);
    X_data  = skg.qpsk_mod(tx_bits);
    X = zeros(sys.N_FFT, sys.N_SYMS);
    X(sys.data_sc, :)  = X_data;
    X(sys.pilot_sc, :) = 1;
    x    = ifft(X, sys.N_FFT, 1) * sqrt(sys.N_FFT) * sys.power_scale;
    x_cp = [x(end-sys.N_CP+1:end, :); x];
    tx_wave = [zeros(sys.pad_len, 1); sys.sts_time; sys.lts_time; x_cp(:); zeros(sys.pad_len, 1)];
end


function X = qpsk_mod(bits)
% Gray QPSK，單位平均功率。每欄每 2 bit 一個 symbol (第 1 bit -> I，第 2 bit -> Q)
    b1 = bits(1:2:end, :);
    b2 = bits(2:2:end, :);
    X  = ((2*b1 - 1) + 1j*(1 - 2*b2)) / sqrt(2);
end


function bits = qpsk_demod(Y)
    bits = zeros(2*size(Y, 1), size(Y, 2));
    bits(1:2:end, :) = real(Y) > 0;
    bits(2:2:end, :) = imag(Y) < 0;
end


%% ======================= USRP 硬體 =======================
function radio = create_radio(cfg, sys)
    if ~strcmp(cfg.antenna_mode, 'dual_rx2')
        error('v2 只支援 cfg.antenna_mode = ''dual_rx2'' (TX/RX 發射、RX2 接收)。');
    end
    if ~exist('findsdru', 'file')
        error('找不到 findsdru：此 MATLAB 沒有安裝 USRP Radio Support Package。');
    end
    mcr = 100e6;   % USRP-2920 固定 100 MHz master clock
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
        'InterpolationFactor', mcr / cfg.Fs);

    radio.rx = comm.SDRuReceiver( ...
        'Platform',            'N200/N210/USRP2', ...
        'IPAddress',           cfg.usrp_ip, ...
        'CenterFrequency',     cfg.fc, ...
        'Gain',                cfg.gain_rx, ...
        'MasterClockRate',     mcr, ...
        'DecimationFactor',    mcr / cfg.Fs, ...
        'SamplesPerFrame',     sys.rx_length, ...
        'OutputDataType',      'double');

    if isprop(radio.rx, 'ReceiveAntennaPort')
        radio.rx.ReceiveAntennaPort = 'RX2';
    end
    fprintf('[天線] dual_rx2：TX 走 TX/RX，RX 走 RX2，收發物件全程不 release。\n');

    % 先鎖定 RX (之後全程常駐)，順便確認 step 能不能回傳資料長度
    try
        [~, ~] = radio.rx();
        radio.rx_nout = 2;
    catch
        radio.rx_nout = 1;
        radio.rx();
    end

    % 選 TX 方式，並在 RX 已鎖定的情況下量測 transmitRepeat 啟動 / 停止時間
    wave0 = complex(zeros(sys.tx_long_cycles * sys.tx_cycle_len, 1));
    radio.has_tx_repeat = false;
    radio.tx_start_ms   = NaN;
    radio.tx_stop_ms    = NaN;
    radio.Fs            = cfg.Fs;     % TX 節流用
    if any(strcmp(cfg.tx_method, {'auto', 'repeat'})) && ismethod(radio.tx, 'transmitRepeat')
        try
            ts = zeros(1, 3); tp = zeros(1, 3);
            for i = 1:3
                t = tic; transmitRepeat(radio.tx, wave0); ts(i) = toc(t) * 1e3;
                pause(0.02);
                t = tic; stopTransmission(radio.tx);      tp(i) = toc(t) * 1e3;
            end
            radio.has_tx_repeat = true;
            radio.tx_start_ms   = median(ts);
            radio.tx_stop_ms    = median(tp);
        catch ME
            try stopTransmission(radio.tx); catch; end
            fprintf('[TX] transmitRepeat 無法使用 (%s)。\n', ME.message);
        end
    end
    if strcmp(cfg.tx_method, 'repeat') && ~radio.has_tx_repeat
        error('cfg.tx_method = ''repeat''，但 transmitRepeat 無法使用。');
    end
    if radio.has_tx_repeat
        fprintf('[TX] transmitRepeat 背景發射：啟動 %.1f ms，停止 %.1f ms (中位數)\n', ...
            radio.tx_start_ms, radio.tx_stop_ms);
    else
        % 實測：第一次 tx() 要 ~2.6 s 建立串流 (只有一次)，之後每次 tx() < 3 ms。
        % 所以開機時先送一段零把 TX 鎖定，之後整個實驗 TX 物件都不 release。
        t = tic;
        radio.tx(complex(zeros(sys.tx_short_cycles * sys.tx_cycle_len, 1)));
        radio.tx_start_ms = toc(t) * 1e3;
        fprintf('[TX] tx() 串流模式 (每次 %d 個週期，與 RX 讀取交錯)，TX 鎖定耗時 %.0f ms。\n', ...
            sys.tx_short_cycles, radio.tx_start_ms);
    end
    % TX 建立期間 RX buffer 累積了好幾秒的舊資料，讀到變成即時資料為止
    n = skg.drain(radio, sys, 10);
    fprintf('[RX] 清掉 %d 個舊視窗，RX 已是即時資料。\n', n);
end


function release_radio(radio)
    try stopTransmission(radio.tx); catch; end
    try release(radio.tx);          catch; end
    try release(radio.rx);          catch; end
end


function [x, ok] = rx_read(radio)
    if radio.rx_nout == 2
        [x, len] = radio.rx();
        ok = double(len) == numel(x);
    else
        x  = radio.rx();
        ok = true;
    end
end


function n = drain(radio, sys, max_s)
% 把 RX buffer 裡累積的舊資料讀光：舊資料會立刻回傳，讀到「需要等待」就代表已經是即時資料
    n  = 0;
    t0 = tic;
    while toc(t0) < max_s
        t = tic;
        skg.rx_read(radio);
        n = n + 1;
        if toc(t) > 0.6 * sys.win_s
            return;
        end
    end
end


function rx_drop(radio, n)
    for i = 1:n
        skg.rx_read(radio);
    end
end


function stream_wave = tx_start(radio, pr)
% transmitRepeat 模式：背景開始發射，回傳 []。串流模式：回傳每次要 tx() 的波形
    if radio.has_tx_repeat
        transmitRepeat(radio.tx, pr.tx_long);
        stream_wave = [];
    else
        stream_wave = pr.tx_short;
    end
end


function tx_stop(radio)
    if radio.has_tx_repeat
        try stopTransmission(radio.tx); catch; end
    end
end


function [m, t_seen, n_win] = wait_msg_hot(radio, conn, timeout_s, stream_wave, t_ref)
% 等待下一則 TCP 訊息，同時持續讀 RX (保溫)；串流模式下也會持續 tx() 探測波。
% TX 節流：上一段還沒播完就不再塞新的，USRP TX 佇列最多只有 1 段 (~8 ms)。
% 沒節流時 tx() 會立刻返回，佇列越堆越多，停止後還會繼續發射 ~60 ms (實測 dt 被拖到 ~72 ms)。
% 段與段之間有空檔沒關係：每段都含完整的 Frame 與靜默區。
    m = []; t_seen = NaN; n_win = 0;
    t0 = tic;
    if ~isempty(stream_wave)
        chunk_s = numel(stream_wave) / radio.Fs;
        sent_s  = 0;                 % 已送出的波形結束時間 (相對 t0)
    end
    while toc(t0) < timeout_s
        if conn.NumBytesAvailable > 0
            t_seen = toc(t_ref);
            m = skg.recv(conn, 2);
            return;
        end
        if ~isempty(stream_wave) && sent_s - toc(t0) <= 0.001
            radio.tx(stream_wave);
            sent_s = max(sent_s, toc(t0)) + chunk_s;
        end
        skg.rx_read(radio);
        n_win = n_win + 1;
    end
end


function [ok, res, info] = capture(sys, radio, pr, timeout_s, t_ref)
% 連續讀 RX 視窗，直到抓到「這個探測波」(pr) 的完整 Frame 或逾時。
% info.t_frame : Frame 起點的估計時間 (相對於 t_ref，秒)
    ok   = false;
    res  = struct();
    info = struct('n_win', 0, 'wrong', 0, 'short', 0, 't_frame', NaN, ...
        'diag', struct('rx_peak', 0, 'snr_est_db', -Inf, 'max_Mt', 0, 'best_rho', 0, 'best_tail', 0));
    x  = pr.X_data(:);
    nx = norm(x);
    t0 = tic;
    while toc(t0) < timeout_s
        [rx_raw, len_ok] = skg.rx_read(radio);
        t_read = toc(t_ref);
        info.n_win = info.n_win + 1;
        if ~len_ok
            info.short = info.short + 1;
            continue;
        end
        [fs_idx, dg] = skg.detect(sys, rx_raw);
        info.diag = dg;
        if isempty(fs_idx)
            continue;
        end
        r   = skg.process_capture(sys, rx_raw, fs_idx, pr);
        y   = r.Y_final(:);
        rho = abs(x' * y) / (nx * norm(y) + 1e-12);
        if rho > 0.5                         % 不同 payload 的相關約 0.03，正確封包約 0.9 以上
            ok  = true;
            res = r;
            res.bank_rho = rho;
            info.t_frame = t_read - (numel(rx_raw) - fs_idx + 1) / sys.Fs;
            return;
        end
        info.wrong = info.wrong + 1;
    end
end


%% ======================= 同步與解調 =======================
function [fs_idx, diag] = detect(sys, r_raw)
% 去直流 -> STS 自相關粗同步 -> LTS 精同步與品質檢查
    fs_idx = [];
    r_tail = r_raw(sys.RX_SKIP : end);
    r      = r_raw - mean(r_tail);

    blk_pwr     = movmean(abs(r(sys.RX_SKIP : end)).^2, 256);
    noise_floor = skg.prctile(blk_pwr(1:16:end), 10);
    sig_level   = skg.prctile(blk_pwr(1:16:end), 90);

    D = 16; Lw = 32;
    P  = movsum(r(1:end-D) .* conj(r(1+D:end)), Lw);
    R  = movsum(abs(r(1+D:end)).^2, Lw);
    Mt = abs(P).^2 ./ (R.^2 + 1e-12);
    M_plateau = movmean(Mt, [0 127]);

    diag.rx_peak    = max(abs(r_tail));
    diag.snr_est_db = 10 * log10(max(sig_level - noise_floor, 1e-15) / (noise_floor + 1e-15));
    diag.max_Mt     = max(M_plateau(sys.RX_SKIP : max(sys.RX_SKIP, numel(r) - sys.frame_len)));
    diag.best_rho   = 0;
    diag.best_tail  = 0;

    cand = find((Mt > 0.45) & (M_plateau > 0.65) & ((R / Lw) > 3.5 * noise_floor));
    cand(cand < sys.RX_SKIP | cand > numel(r) - sys.frame_len - 100) = [];

    while ~isempty(cand)
        c = cand(1);
        [fs_try, rho_c, tail_c] = skg.fine_timing(sys, r, c, noise_floor);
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
% 用 LTS1 + LTS2 (相距 64 點) 的配對相關找唯一主峰
    fs_idx = []; rho = 0; tail_ratio = 0;
    N  = sys.N_FFT;
    sr = max(1, c - 32) : min(c + 540, numel(r) - N);
    if numel(sr) <= N
        return;
    end
    % lc(ii) = |r(sr(ii) + (0:N-1))' * lts|，用一次 conv 算完 (比逐點迴圈快很多)
    seg = r(sr(1) : sr(end) + N - 1);
    lc  = abs(conv(conj(seg), flipud(sys.lts_t_single), 'valid'));
    lc_pair = lc(1:end-N) + lc(1+N:end);
    [~, p]  = max(lc_pair);

    l1 = sr(p) - 2;                           % FFT 視窗往 CP 內退 2 點
    fs = l1 - 32 - numel(sys.sts_time);
    if fs < 1 || fs + sys.frame_len - 1 > numel(r)
        return;
    end

    a   = r(l1 + (0:N-1));     a = a - mean(a);
    b   = r(l1 + N + (0:N-1)); b = b - mean(b);
    rho = abs(a' * b) / (norm(a) * norm(b) + 1e-12);

    Y      = abs(fft(a, N)).^2;
    spread = max(Y(sys.used_sc)) / (mean(Y(sys.used_sc)) + 1e-12);

    rf         = r(fs : fs + sys.frame_len - 1);
    p_pre      = mean(abs(rf(1:sys.preamble_len)).^2);
    p_tail     = mean(abs(rf(end - 5*sys.N_SYM_LEN + 1 : end)).^2);
    tail_ratio = p_tail / (p_pre + 1e-12);

    if rho > 0.70 && spread < 18 && p_pre > 3.5 * noise_floor && tail_ratio > 0.30 && tail_ratio < 3.0
        fs_idx = fs;
    end
end


function res = process_capture(sys, rx_raw, fs_idx, pr)
% RSS / SNR / CFO / 通道估測 / QPSK 解調
    r_clean = rx_raw - mean(rx_raw(sys.RX_SKIP : end));
    blk_pwr = movmean(abs(r_clean(sys.RX_SKIP : end)).^2, 256);
    p_noise = skg.prctile(blk_pwr(1:16:end), 10);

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
    rx_bits     = skg.qpsk_demod(res.Y_final);
    res.ber     = mean(rx_bits(:) ~= pr.tx_bits(:));
end


function val = prctile(x, p)
    xs  = sort(x(:));
    val = xs(max(1, min(numel(xs), round(p / 100 * numel(xs)))));
end


%% ======================= TCP 訊息 (JSON，一行一則) =======================
function send(conn, s)
    writeline(conn, jsonencode(s));
end


function s = recv(conn, timeout_s)
    s  = [];
    t0 = tic;
    while conn.NumBytesAvailable == 0
        if toc(t0) > timeout_s
            return;
        end
        pause(0.001);
    end
    line = readline(conn);
    if isempty(line) || strlength(line) == 0
        return;
    end
    s = jsondecode(char(line));
end


function flush(conn)
    while conn.NumBytesAvailable > 0
        readline(conn);
    end
end


function tf = is_msg(m, cmd, p, k)
    tf = ~isempty(m) && isstruct(m) && isfield(m, 'cmd') && strcmp(m.cmd, cmd);
    if tf && nargin >= 3
        tf = isfield(m, 'p') && m.p == p;
    end
    if tf && nargin >= 4
        tf = isfield(m, 'k') && m.k == k;
    end
end


function m = pack(res, ok, sys)
    n_sc = numel(sys.used_sc);
    m = struct('ok', logical(ok), 'rss_td', 0, 'rss_csi', 0, 'snr', 0, 'cfo', 0, ...
        'ber', 1, 'peak', 0, 'H_re', zeros(1, n_sc), 'H_im', zeros(1, n_sc));
    if ok
        Hu        = res.H_est(sys.used_sc);
        m.rss_td  = res.rss_td_dbfs;
        m.rss_csi = res.rss_csi_db;
        m.snr     = res.snr_db;
        m.cfo     = res.cfo_hz;
        m.ber     = res.ber;
        m.peak    = res.rx_peak;
        m.H_re    = real(Hu(:)).';
        m.H_im    = imag(Hu(:)).';
    end
end


function str = diag_str(info)
    d   = info.diag;
    str = sprintf(['windows=%d, short=%d, wrong=%d, peak=%.3f, SNR_est=%.1f dB, ' ...
        'max_Mt=%.2f, LTS_rho=%.2f'], info.n_win, info.short, info.wrong, ...
        d.rx_peak, d.snr_est_db, d.max_Mt, d.best_rho);
end


%% ======================= 紀錄、即時圖、最終報告 =======================
function L = log_init(N_P, n_sc)
    names = {'rss_td', 'rss_csi', 'snr', 'cfo', 'ber', 'peak'};
    for i = 1:numel(names)
        L.([names{i} '_alice']) = nan(N_P, 1);
        L.([names{i} '_bob'])   = nan(N_P, 1);
    end
    L.H_alice = complex(nan(n_sc, N_P));
    L.H_bob   = complex(nan(n_sc, N_P));
    % 時間量測 (ms)
    %   dt_ms       : 實體雙向探測間隔 (A->B Frame 到達 Bob ~ B->A Frame 到達 Alice)
    %   ab_wait_ms  : Alice 開始發射 -> 看到 Bob 的 AB_DONE
    %   tx_stop_ms  : Alice stopTransmission 花費
    %   ba_cap_ms   : Alice 停止發射 -> 抓到 B->A Frame
    %   round_ms    : 整個回合 (成功那次嘗試)
    %   age_ms      : Bob 抓到 Frame -> 送出 AB_DONE
    %   bob_cap_ms  : Bob 收到 AB_START -> 抓到 A->B Frame
    %   bob_txs_ms  : Bob 啟動 B->A 發射的花費
    tn = {'dt_ms', 'ab_wait_ms', 'tx_stop_ms', 'ba_cap_ms', 'round_ms', 'age_ms', ...
          'bob_cap_ms', 'bob_txs_ms', 'n_try', 'n_win_ab', 'n_win_ba', 't_round'};
    for i = 1:numel(tn)
        L.(tn{i}) = nan(N_P, 1);
    end
end


function L = log_put(L, p, who, m)
    L.(['rss_td_'  who])(p) = m.rss_td;
    L.(['rss_csi_' who])(p) = m.rss_csi;
    L.(['snr_'     who])(p) = m.snr;
    L.(['cfo_'     who])(p) = m.cfo;
    L.(['ber_'     who])(p) = m.ber;
    L.(['peak_'    who])(p) = m.peak;
    L.(['H_'       who])(:, p) = complex(m.H_re(:), m.H_im(:));
end


function print_round(L, p, N_P)
    warn = '';
    if L.peak_alice(p) > 0.9 || L.peak_bob(p) > 0.9
        warn = ' [接收接近飽和，請調降增益]';
    end
    fprintf(['[Round %02d/%02d] RSS_A = %+6.2f dBFS (SNR %4.1f) | RSS_B = %+6.2f dBFS (SNR %4.1f) ' ...
             '| dt = %6.1f ms | try %d | BER (A,B) = (%.3f, %.3f)%s\n'], ...
        p, N_P, L.rss_td_alice(p), L.snr_alice(p), L.rss_td_bob(p), L.snr_bob(p), ...
        L.dt_ms(p), L.n_try(p), L.ber_alice(p), L.ber_bob(p), warn);
end


function h = live_init(N_P, role)
    h.fig = figure('Name', sprintf('[%s] Live TDD RSS Monitor', role), 'Position', [70 80 920 620]);
    subplot(2, 1, 1);
    h.raw_a = plot(1:N_P, nan(N_P, 1), 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
    h.raw_b = plot(1:N_P, nan(N_P, 1), 'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    grid on; xlim([1 max(N_P, 2)]); xlabel('Probe Index'); ylabel('RSS (dBFS)');
    title(sprintf('[%s] Raw Bidirectional RSS', role));
    legend('Alice RSS (B \rightarrow A)', 'Bob RSS (A \rightarrow B)', 'Location', 'best');
    subplot(2, 1, 2);
    h.zm_a = plot(1:N_P, nan(N_P, 1), 'b-o',  'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
    h.zm_b = plot(1:N_P, nan(N_P, 1), 'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    yline(0, 'k:', 'HandleVisibility', 'off');
    grid on; xlim([1 max(N_P, 2)]); xlabel('Probe Index'); ylabel('Zero-Mean RSS (dB)');
    h.ttl = title('Zero-Mean Fading Overlay');
    legend('Alice (zero-mean)', 'Bob (zero-mean)', 'Location', 'best');
    drawnow;
end


function live_update(h, L, p)
    if isempty(h) || ~isvalid(h.fig)
        return;
    end
    set(h.raw_a, 'YData', L.rss_td_alice);
    set(h.raw_b, 'YData', L.rss_td_bob);
    a = L.rss_td_alice(1:p); b = L.rss_td_bob(1:p);
    ok = ~isnan(a) & ~isnan(b);
    if ~any(ok)
        return;
    end
    za = nan(size(L.rss_td_alice)); zb = za;
    za(1:p) = a - mean(a(ok)); zb(1:p) = b - mean(b(ok));
    set(h.zm_a, 'YData', za);
    set(h.zm_b, 'YData', zb);
    if nnz(ok) >= 3 && std(a(ok)) > 1e-4 && std(b(ok)) > 1e-4
        C = corrcoef(a(ok), b(ok));
        set(h.ttl, 'String', sprintf('Zero-Mean Fading Overlay (\\rho = %.4f, range = %.1f dB, median dt = %.0f ms)', ...
            C(1, 2), max(a(ok)) - min(a(ok)), median(L.dt_ms(ok), 'omitnan')));
    end
    drawnow limitrate;
end


function final_report(L, sys, cfg, radio)
    ok  = ~isnan(L.rss_td_alice) & ~isnan(L.rss_td_bob);
    idx = find(ok);
    N_ok = numel(idx);
    if N_ok < 2
        warning('有效回合數不足，無法分析。');
        return;
    end
    ra = L.rss_td_alice(idx);  rb = L.rss_td_bob(idx);
    ca = L.rss_csi_alice(idx); cb = L.rss_csi_bob(idx);
    C1 = corrcoef(ra, rb); rho_td  = C1(1, 2);
    C2 = corrcoef(ca, cb); rho_csi = C2(1, 2);
    za = ra - mean(ra); zb = rb - mean(rb);
    zca = ca - mean(ca); zcb = cb - mean(cb);
    offset = mean(ra - rb);
    md = @(v) median(v(idx), 'omitnan');

    fprintf('\n==================== 通道互易性評估 (%s) ====================\n', cfg.role);
    fprintf('  有效回合數                 : %d / %d (平均嘗試 %.2f 次)\n', N_ok, numel(ok), mean(L.n_try(idx), 'omitnan'));
    fprintf('  時域 RSS 相關係數 rho_TD   : %.4f\n', rho_td);
    fprintf('  CSI 平均功率相關 rho_CSI   : %.4f\n', rho_csi);
    fprintf('  固定偏移 mean(A - B)       : %+.2f dB\n', offset);
    fprintf('  去均值殘差 std(zA - zB)    : %.2f dB\n', std(za - zb));
    fprintf('  動態範圍 Alice / Bob       : %.2f / %.2f dB\n', max(ra)-min(ra), max(rb)-min(rb));
    fprintf('  平均 BER Alice / Bob       : %.2e / %.2e\n', mean(L.ber_alice(idx)), mean(L.ber_bob(idx)));
    fprintf('  ---------------- 時間 (中位數，ms) ----------------\n');
    fprintf('  實體 dt (A->B 到 B->A Frame)  : %7.1f   (min %.1f / max %.1f)\n', ...
        md(L.dt_ms), min(L.dt_ms(idx)), max(L.dt_ms(idx)));
    fprintf('  整個回合                      : %7.1f\n', md(L.round_ms));
    fprintf('  Alice 發射 -> 收到 AB_DONE    : %7.1f\n', md(L.ab_wait_ms));
    fprintf('    Bob AB_START -> 抓到 Frame  : %7.1f\n', md(L.bob_cap_ms));
    fprintf('    Bob 抓到 Frame -> AB_DONE   : %7.1f\n', md(L.age_ms));
    fprintf('  Alice stopTransmission        : %7.1f\n', md(L.tx_stop_ms));
    fprintf('  Bob 啟動 B->A 發射            : %7.1f\n', md(L.bob_txs_ms));
    fprintf('  Alice 停止發射 -> 抓到 Frame  : %7.1f   (平均讀 %.1f 個視窗)\n', md(L.ba_cap_ms), mean(L.n_win_ba(idx), 'omitnan'));
    if nargin >= 4 && ~isempty(radio)
        fprintf('  [開機量測] TX 啟動 %.1f ms (repeat 模式每次都要；stream 模式只有開機一次)\n', radio.tx_start_ms);
    end
    fprintf('  RX 視窗長度                   : %d 點 = %.1f ms\n', sys.rx_length, sys.win_s * 1e3);
    if max(ra)-min(ra) < 1.5 && max(rb)-min(rb) < 1.5
        fprintf('  [提示] 動態範圍 < 1.5 dB，通道幾乎沒變化，相關係數沒有參考價值；請在量測時揮手或移動天線。\n');
    end
    fprintf('==============================================================\n');

    skg_data.cfg = cfg; skg_data.log = L; skg_data.rho_td = rho_td; skg_data.rho_csi = rho_csi;
    skg_data.sys_rx_length = sys.rx_length;
    if nargin >= 4 && ~isempty(radio)
        skg_data.tx_start_ms = radio.tx_start_ms;
        skg_data.tx_stop_ms  = radio.tx_stop_ms;
        skg_data.has_tx_repeat = radio.has_tx_repeat;
    end
    save(cfg.save_mat_file, 'skg_data');
    fprintf('已存檔：%s\n', cfg.save_mat_file);

    f1 = figure('Name', sprintf('[%s] RSS Reciprocity', cfg.role), 'Position', [100 60 960 760]);
    subplot(3, 1, 1);
    plot(idx, ra, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
    plot(idx, rb, 'r-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    grid on; xlabel('Probe Index'); ylabel('RSS (dBFS)');
    title(sprintf('Raw RSS Sequences (offset \\Delta\\mu = %+.2f dB)', offset));
    legend('Alice (B \rightarrow A)', 'Bob (A \rightarrow B)', 'Location', 'best');
    subplot(3, 1, 2);
    plot(idx, za, 'b-o', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'b'); hold on;
    plot(idx, zb, 'r--s', 'LineWidth', 1.6, 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    yline(0, 'k:', 'HandleVisibility', 'off');
    grid on; xlabel('Probe Index'); ylabel('Zero-Mean RSS (dB)');
    title(sprintf('Zero-Mean RSS Overlay (\\rho_{TD} = %.4f, median dt = %.1f ms)', rho_td, md(L.dt_ms)));
    legend('Alice', 'Bob', 'Location', 'best');
    subplot(3, 1, 3);
    plot(idx, zca, 'b-^', 'LineWidth', 1.4, 'MarkerSize', 4); hold on;
    plot(idx, zcb, 'r--v', 'LineWidth', 1.4, 'MarkerSize', 4);
    yline(0, 'k:', 'HandleVisibility', 'off');
    grid on; xlabel('Probe Index'); ylabel('Zero-Mean |H|^2_{avg} (dB)');
    title(sprintf('52-Subcarrier Average Channel Power (\\rho_{CSI} = %.4f)', rho_csi));
    legend('Alice', 'Bob', 'Location', 'best');

    f2 = figure('Name', sprintf('[%s] Correlation & Subcarriers', cfg.role), 'Position', [160 100 1020 430]);
    subplot(1, 2, 1);
    scatter(ra, rb, 40, idx, 'filled'); hold on;
    colorbar;
    pf = polyfit(ra, rb, 1);
    xf = linspace(min(ra), max(ra), 100);
    plot(xf, polyval(pf, xf), 'k--', 'LineWidth', 1.8);
    grid on; xlabel('Alice RSS (dBFS)'); ylabel('Bob RSS (dBFS)');
    title(sprintf('Alice vs Bob RSS (\\rho = %.4f)', rho_td));
    legend('Probes', sprintf('Linear fit (slope %.2f)', pf(1)), 'Location', 'best');
    subplot(1, 2, 2);
    k = sys.used_sc - 1; k(k >= 32) = k(k >= 32) - 64;
    [k_s, ord] = sort(k);
    last = idx(end);
    Ha = 20*log10(abs(L.H_alice(ord, last)) + 1e-12); Ha = Ha - mean(Ha);
    Hb = 20*log10(abs(L.H_bob(ord, last))   + 1e-12); Hb = Hb - mean(Hb);
    plot(k_s, Ha, 'b-o', 'LineWidth', 1.4, 'MarkerSize', 3.5); hold on;
    plot(k_s, Hb, 'r--s', 'LineWidth', 1.4, 'MarkerSize', 3.5);
    grid on; xlim([-28 28]); xlabel('Subcarrier k'); ylabel('Normalized |H[k]| (dB)');
    title(sprintf('Round %d Subcarrier Magnitude', last));
    legend('Alice |H_{BA}[k]|', 'Bob |H_{AB}[k]|', 'Location', 'best');

    f3 = figure('Name', sprintf('[%s] Timing', cfg.role), 'Position', [200 140 960 420]);
    plot(idx, L.dt_ms(idx), 'k-o', 'LineWidth', 1.6, 'MarkerFaceColor', 'k'); hold on;
    plot(idx, L.ab_wait_ms(idx), 'b-^', 'LineWidth', 1.2);
    plot(idx, L.ba_cap_ms(idx), 'r-v', 'LineWidth', 1.2);
    plot(idx, L.round_ms(idx), 'g-s', 'LineWidth', 1.2);
    grid on; xlabel('Probe Index'); ylabel('ms');
    title(sprintf('Timing per Round (median dt = %.1f ms)', md(L.dt_ms)));
    legend('dt (physical)', 'Alice TX \rightarrow AB\_DONE', 'Alice stop \rightarrow BA frame', ...
        'Round total', 'Location', 'best');

    if isfield(cfg, 'fig_dir') && ~isempty(cfg.fig_dir)
        if ~exist(cfg.fig_dir, 'dir')
            mkdir(cfg.fig_dir);
        end
        exportgraphics(f1, fullfile(cfg.fig_dir, [cfg.role '_rss.png']));
        exportgraphics(f2, fullfile(cfg.fig_dir, [cfg.role '_scatter.png']));
        exportgraphics(f3, fullfile(cfg.fig_dir, [cfg.role '_timing.png']));
        fprintf('圖已輸出到資料夾：%s\n', cfg.fig_dir);
    end
end

end
end
