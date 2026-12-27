%% ========================================================================
%  USRP PHY-SKG 端對端全步驟視覺化腳本 (demo_e2e_plot_steps.m)
%  ========================================================================
%  不需連接實體 USRP，即可使用實測 dataset1000/*.mat 重現完整的線上雙機流程，
%  並一次繪製並儲存每一個重要步驟的視覺化圖表至 results_e2e/step_plots/：
%    1. stage2_preprocess.png   : 通道前處理 (LPF)、ACF 相干時間 T_c、隨機性門檻、52-SC CSI 熱圖
%    2. stage3_quantize.png     : 單端量化、Guard-Band 保護區、公開索引遮罩交集、量化位元條碼
%    3. stage4_reconcile.png    : BCH(15,7,2) Syndrome 編碼/解碼、逐區塊錯誤修正熱圖與 KDR 歸零
%    4. stage5_privacy_nist.png : Counter-Mode SHA-256 金鑰矩陣、64-bit 驗證碼與 NIST SP 800-22
%    5. stage7_encrypt_tx.png   : Alice 明文/金鑰流/密文位元組比較與編碼後加密 OFDM 時域封包
%    6. stage7_decrypt_rx.png   : Bob 空中接收 OFDM QPSK 星座圖、Hamming FEC 解碼與 Bob/Eve 解密對照
%  ========================================================================

clear; close all; clc;

this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end
addpath(fullfile(this_dir, 'skg_lib'));

out_dir = fullfile(this_dir, 'results_e2e', 'step_plots');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

fig_vis = 'on';
if ~usejava('desktop'), fig_vis = 'off'; end

%% 1. 載入一筆實測動態通道資料 (可自由更換為 dataset1000/ 下任一檔案)
mat_file = fullfile(this_dir, 'dataset1000', 'skg_alice_one_man_move_20261211_175316.mat');
if ~exist(mat_file, 'file')
    fl = dir(fullfile(this_dir, 'dataset1000', '*.mat'));
    mat_file = fullfile(fl(1).folder, fl(1).name);
end
ds    = skg_load_dataset(mat_file);
N_use = min(400, ds.N_csi);
ra = ds.ra(1:N_use);      rb = ds.rb(1:N_use);
Ha = ds.Ha(:, 1:N_use);   Hb = ds.Hb(:, 1:N_use);
duration_s = ds.t_rel(N_use) - ds.t_rel(1);

fprintf('載入實測資料: %s (%d probes, %.2f Hz)\n', ds.label, N_use, ds.probe_rate_hz);

%% 2. Stage 1–2: 單端前處理 + 隨機性門檻 + T_c 降取樣對齊
pre_opts = struct( ...
    'feature_mode',    'csi', ...
    'num_subcarriers', 13, ...
    'lpf_type',        'butter', ...
    'lpf_cutoff_hz',   1.5, ...
    'lpf_order',       3, ...
    'ma_window',       5, ...
    'max_acf_lag',     45, ...
    'gate_min_std',    1.0, ...
    'gate_min_range',  4.0, ...
    'gate_max_tc_s',   2.5, ...
    'resample_mult',   1.0);

pre_a1 = skg_single_preprocess(ra, Ha, ds.probe_rate_hz, pre_opts);
pre_b1 = skg_single_preprocess(rb, Hb, ds.probe_rate_hz, pre_opts);
ds_shared = max(pre_a1.ds_step, pre_b1.ds_step);
pre_opts.ds_step_shared = ds_shared;
pre_a = skg_single_preprocess(ra, Ha, ds.probe_rate_hz, pre_opts);
pre_b = skg_single_preprocess(rb, Hb, ds.probe_rate_hz, pre_opts);

skg_e2e_visualize('stage2_preprocess', 'Alice', pre_a, out_dir, fig_vis);

%% 3. Stage 3: 單端量化 + 公開 Guard-Band 索引遮罩交集
% 若使用 2bit_cdf (alpha=0.10) 可同時展示真實少量位元不一致由 BCH(15,7,2) 修正之效果；
% 也可改成 '1bit_guard' (alpha=0.25)
q_opts  = struct('method', '2bit_cdf', 'alpha', 0.10, 'win_len', 0);
q_loc_a = skg_single_quantize(pre_a.feat, q_opts);
q_loc_b = skg_single_quantize(pre_b.feat, q_opts);

q_a = skg_single_quantize(pre_a.feat, q_opts, q_loc_b.keep_mask);
q_b = skg_single_quantize(pre_b.feat, q_opts, q_loc_a.keep_mask);

skg_e2e_visualize('stage3_quantize', 'Alice', pre_a, q_loc_a, q_a, q_loc_b.keep_mask, out_dir, fig_vis);

%% 4. Stage 4: 資訊協商 (BCH(15,7,2) Syndrome Encode / Decode & Error Correction)
rec_opts = struct('method', 'bch157', 'verify_blocks', true);
tx_pkg   = skg_single_reconcile('alice_encode', q_a.bits, rec_opts);
rec_b    = skg_single_reconcile('bob_decode',   q_b.bits, tx_pkg.msg);
rec_a    = skg_single_reconcile('alice_finalize', tx_pkg, rec_b.ack_msg);

skg_e2e_visualize('stage4_reconcile', 'Alice', rec_a, out_dir, fig_vis);
skg_e2e_visualize('stage4_reconcile', 'Bob',   rec_b, out_dir, fig_vis);

%% 5. Stage 5–6: 隱私放大 (SHA-256)、64-bit 驗證標籤與 NIST SP 800-22 (含 Eve 同步監聽推導金鑰)
pa_opts = struct('target_bits', 64, 'secret_rate', rec_a.sec_rate, 'salt', 'DEMO-PLOT-2026');
pa_a    = skg_single_privacy_amp('extract', rec_a.bits_out, pa_opts);
pa_b    = skg_single_privacy_amp('extract', rec_b.bits_out, pa_opts);
nist_a  = skg_nist_tests(pa_a.key_bits);
net_kgr = pa_a.n_key_bits / max(duration_s, 1e-3);

% 模擬位於 > lambda/2 處同步監聽的被動竊聽者 Eve (竊聽到相同公開遮罩、Syndrome、blk_pass 與 Salt)
rng(42);
re_sim  = mean(ra) + std(ra) * randn(size(ra));
He_sim  = (randn(size(Ha)) + 1j * randn(size(Ha))) / sqrt(2) * mean(abs(Ha(:)));
pre_e   = skg_single_preprocess(re_sim, He_sim, ds.probe_rate_hz, pre_opts);
q_e_opt = struct('method', q_opts.method, 'alpha', 0, 'win_len', q_opts.win_len);
q_e     = skg_single_quantize(pre_e.feat, q_e_opt, q_a.shared_keep);
rec_e   = skg_single_reconcile('eve_attack', q_e.bits, tx_pkg.msg, rec_b.ack_msg);
pa_e    = skg_single_privacy_amp('extract', rec_e.bits_out, ...
    struct('exact_bits', pa_a.n_key_bits, 'secret_rate', rec_a.sec_rate, 'salt', 'DEMO-PLOT-2026'));

skg_e2e_visualize('stage5_privacy_nist', 'Alice', rec_a, pa_a, nist_a, pa_b.verify_tag, net_kgr, out_dir, fig_vis);

%% 6. Stage 7: 空中 OFDM 加密編碼、傳輸、解調、FEC 解碼與 Bob/Eve 各自金鑰解碼對照
sys    = skg_ofdm_phy('create_system', 5e6, 12);
pt_str = 'Hello Bob! USRP PHY-SKG Secret Message OK!';
pkt    = skg_single_privacy_amp('encrypt', pt_str, pa_a.key_hex);
[~, tx_wave] = skg_ofdm_phy('build_data_frame', sys, pkt.raw_bytes);

skg_e2e_visualize('stage7_encrypt_tx', 'Alice', pt_str, pkt, tx_wave, sys, out_dir, fig_vis);

% 模擬實際空口通道 (16 dB SNR + 2.2 kHz CFO + 隨機起始偏移)
rng(77);
rx_sim = repmat(tx_wave, 4, 1);
rx_sim = [zeros(650, 1); rx_sim];
rx_sim = rx_sim(1 : sys.rx_length);
n_idx  = (0 : numel(rx_sim)-1).';
rx_sim = rx_sim .* exp(1j * (2*pi * 2200 / sys.Fs * n_idx + 0.45));
sig_p  = mean(abs(rx_sim).^2);
rx_sim = rx_sim + sqrt(sig_p / (10^(16/10)) / 2) * (randn(size(rx_sim)) + 1j * randn(size(rx_sim)));

[ok_d, res_d] = skg_ofdm_phy('demod_data_wave', sys, rx_sim);
assert(ok_d, 'OFDM 加密封包解調失敗');
dec_bob = skg_single_privacy_amp('decrypt', res_d.raw_bytes, pa_b.key_hex);
dec_eve = skg_single_privacy_amp('decrypt', res_d.raw_bytes, pa_e.key_hex);
dec_eve.eve_mode = 'Eve Sync Key (h_AE)';

skg_e2e_visualize('stage7_decrypt_rx', 'Bob', res_d, dec_bob, dec_eve, out_dir, fig_vis);
skg_e2e_visualize('eve_key_decrypt_compare', pa_a, pa_b, pa_e, 'Eve Key (h_AE)', res_d, dec_bob, dec_eve, out_dir, fig_vis);

fprintf('\n====================================================================\n');
fprintf('  所有端對端步驟視覺化圖表已產生並儲存至:\n  %s\n', out_dir);
fprintf('  - alice_stage2_preprocess.png   (前處理 LPF / ACF / Gate / CSI)\n');
fprintf('  - alice_stage3_quantize.png     (量化 / Guard-Band / 遮罩交集)\n');
fprintf('  - alice_stage4_reconcile.png    (Alice Syndrome 編碼與區塊存活)\n');
fprintf('  - bob_stage4_reconcile.png      (Bob Syndrome 解碼與紅點糾錯圖)\n');
fprintf('  - alice_stage5_privacy_nist.png (SHA-256 金鑰矩陣與 NIST 檢測)\n');
fprintf('  - alice_stage7_encrypt_tx.png   (明文加密與 OFDM 編碼發射波形)\n');
fprintf('  - bob_stage7_decrypt_rx.png     (空中 QPSK 星座圖與 Bob/Eve 解密)\n');
fprintf('====================================================================\n');
