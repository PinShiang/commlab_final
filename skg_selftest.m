%% skg_selftest.m —— 不需要 USRP / Communications Toolbox 的離線自我測試
%  用模擬通道 (多徑 + CFO + DC + 雜訊) 驗證 skg.m 的同步、解調、RSS 與探測波辨識。
%  兩台電腦 pull 之後可以先跑這支，確認 skg.m 版本正確。

clear; clc;
rng(1);
sys  = skg.system(1e6, 20, 2);
pass = true;
fprintf('RX 視窗 %d 點 (%.1f ms)，TX 週期 %d 點，Frame %d 點\n', ...
    sys.rx_length, sys.win_s*1e3, sys.tx_cycle_len, sys.frame_len);

%% 1. QPSK 調變 / 解調
b = randi([0 1], 96, 20);
ok1 = isequal(skg.qpsk_demod(skg.qpsk_mod(b)), b) && abs(mean(abs(skg.qpsk_mod(b(:))).^2) - 1) < 1e-12;
pass = report('QPSK 調變/解調互逆、單位功率', ok1) && pass;

%% 2. 每個 (方向, p, k) 的 payload 都不同，而且兩端產生的一模一樣
pa = skg.probe(sys, 'AB', 7, 1);
same = skg.probe(sys, 'AB', 7, 1);
others = {skg.probe(sys, 'BA', 7, 1), skg.probe(sys, 'AB', 7, 2), skg.probe(sys, 'AB', 8, 1), skg.probe(sys, 'AB', 9, 1)};
xc = cellfun(@(o) abs(pa.X_data(:)' * o.X_data(:)) / (norm(pa.X_data(:)) * norm(o.X_data(:))), others);
pass = report(sprintf('payload 可重現且互不相關 (max cross-rho = %.3f)', max(xc)), ...
    isequal(pa.tx_wave, same.tx_wave) && max(xc) < 0.15) && pass;
pass = report(sprintf('發射峰值 <= 0.95 (%.3f)', max(abs(pa.tx_wave))), max(abs(pa.tx_wave)) <= 0.95 + 1e-12) && pass;

%% 3. 模擬通道：任何時間偏移都要抓得到，BER = 0，RSS 穩定
h1  = 0.05 * [1, 0.35*exp(1j*1.1), 0.1*exp(-1j*0.4)];   % 3-tap 多徑
fails = 0; ber = []; rss = []; rho_ok = [];
for off = 0:97:sys.tx_cycle_len-1
    w = sim_window(sys, pa.tx_wave, h1, off, 25);
    [fs, ~] = skg.detect(sys, w);
    if isempty(fs)
        fails = fails + 1;
        continue;
    end
    r = skg.process_capture(sys, w, fs, pa);
    ber(end+1)    = r.ber;                                                         %#ok<SAGROW>
    rss(end+1)    = r.rss_td_dbfs;                                                 %#ok<SAGROW>
    rho_ok(end+1) = abs(pa.X_data(:)' * r.Y_final(:)) / (norm(pa.X_data(:)) * norm(r.Y_final(:))); %#ok<SAGROW>
end
n_off = numel(0:97:sys.tx_cycle_len-1);
pass = report(sprintf('任意偏移皆偵測到 Frame (%d/%d)', n_off - fails, n_off), fails == 0) && pass;
pass = report(sprintf('BER 全為 0 (max %.4f)', max(ber)), max(ber) == 0) && pass;
pass = report(sprintf('RSS 穩定 (std %.3f dB)', std(rss)), std(rss) < 0.3) && pass;
pass = report(sprintf('正確 payload 相關 >= 0.9 (min %.3f)', min(rho_ok)), min(rho_ok) >= 0.9) && pass;

%% 4. RSS 能追蹤通道增益變化 (-10 dB)
w_a = sim_window(sys, pa.tx_wave, h1,          1234, 25);
w_b = sim_window(sys, pa.tx_wave, h1 / sqrt(10), 1234, 25);
ra = skg.process_capture(sys, w_a, skg.detect(sys, w_a), pa).rss_td_dbfs;
rb = skg.process_capture(sys, w_b, skg.detect(sys, w_b), pa).rss_td_dbfs;
pass = report(sprintf('通道降 10 dB -> RSS 差 %.2f dB', ra - rb), abs((ra - rb) - 10) < 0.7) && pass;

%% 5. capture()：只接受「這次」的探測波，拒絕舊的 / 自己的
radio.rx_nout = 1;
radio.rx = @() sim_window(sys, pa.tx_wave, h1, randi(sys.tx_cycle_len), 25);
[ok_r, res, info] = skg.capture(sys, radio, pa, 0.5, tic);
pass = report(sprintf('capture 抓到正確探測波 (rho %.3f, %d 個視窗)', res.bank_rho, info.n_win), ok_r) && pass;
[ok_w, ~, info_w] = skg.capture(sys, radio, others{2}, 0.3, tic);
pass = report(sprintf('capture 拒絕錯誤探測波 (wrong = %d)', info_w.wrong), ~ok_w && info_w.wrong > 0) && pass;

%% 6. 處理速度：每個視窗的偵測 + 解調時間要遠小於視窗長度，RX 才跟得上
w = sim_window(sys, pa.tx_wave, h1, 500, 25);
t = tic;
for i = 1:20
    fs = skg.detect(sys, w);
    skg.process_capture(sys, w, fs, pa);
end
t_proc = toc(t) / 20 * 1e3;
fprintf('  (參考) 每個視窗處理時間 %.2f ms，視窗長度 %.1f ms\n', t_proc, sys.win_s*1e3);

fprintf('\n%s\n', ternary(pass, '=== 全部通過 ===', '=== 有項目失敗 ==='));


%% ---------------- helpers ----------------
function w = sim_window(sys, tx_wave, h, off, snr_db)
% 連續重複發射 -> 多徑 -> CFO -> DC -> 雜訊，從時間偏移 off 擷取一個 RX 視窗
    n_rep = ceil((off + sys.rx_length) / numel(tx_wave)) + 1;
    s = filter(h, 1, repmat(tx_wave, n_rep, 1));
    s = s(off + (1:sys.rx_length));
    n = (0:numel(s)-1).';
    s = s .* exp(1j * (2*pi*350/sys.Fs * n + 0.7));
    p_sig = mean(abs(s(abs(s) > 0)).^2);
    s = s + sqrt(p_sig / 10^(snr_db/10) / 2) * (randn(size(s)) + 1j*randn(size(s)));
    w = s + (0.002 - 0.001j);
end

function ok = report(name, ok)
    fprintf('  [%s] %s\n', ternary(ok, 'PASS', 'FAIL'), name);
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
