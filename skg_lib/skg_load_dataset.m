function ds = skg_load_dataset(mat_path)
% SKG_LOAD_DATASET 讀取 phy_skg_alice.m / bob.m 產生的 .mat 通道資料並清理 NaN
%
% 用法:
%   ds = skg_load_dataset('dataset1000/skg_alice_one_man_move_20261211_175316.mat');

S = load(mat_path, 'skg_data');
if ~isfield(S, 'skg_data')
    error('檔案 %s 內找不到 skg_data 結構。', mat_path);
end
d   = S.skg_data;
L   = d.log;
cfg = d.cfg;

[~, fname, ~] = fileparts(mat_path);

% 清理雙端同時有效的 RSS 回合
ok_rss = ~isnan(L.rss_td_alice(:)) & ~isnan(L.rss_td_bob(:));
idx_rss = find(ok_rss);

% 清理雙端同時有效的 52-Subcarrier CSI 回合
ok_csi = ok_rss & all(~isnan(L.H_alice), 1).' & all(~isnan(L.H_bob), 1).';

ds.file_path = mat_path;
ds.file_name = fname;
ds.cfg       = cfg;

% 優先從檔名解析場景名稱 (因實驗後可能手動重新命名 .mat 檔以修正場景標籤)
% 檔名格式: skg_<role>_<exp_tag>_<YYYYMMDD>_<HHMMSS>
m_tok = regexp(fname, '^skg_(?:alice|bob)_(.+?)_(\d{8})_(\d{6})$', 'tokens', 'once');
if ~isempty(m_tok)
    exp_tag   = m_tok{1};
    time_tag  = m_tok{3};
    ds.label  = sprintf('%s_%s', exp_tag, time_tag);
else
    if isfield(cfg, 'exp_name_clean') && ~isempty(cfg.exp_name_clean)
        exp_tag = char(cfg.exp_name_clean);
    elseif isfield(cfg, 'exp_name') && ~isempty(cfg.exp_name)
        exp_tag = char(cfg.exp_name);
    else
        exp_tag = fname;
    end
    tok = regexp(fname, '(\d{6})$', 'tokens', 'once');
    if ~isempty(tok)
        ds.label = sprintf('%s_%s', exp_tag, tok{1});
    else
        ds.label = exp_tag;
    end
end
ds.exp_name = exp_tag;

low_name = lower(exp_tag);
if contains(low_name, 'static') || contains(low_name, 'baseline')
    ds.category = 'static';
else
    ds.category = 'dynamic';
end

% 時域 RSS 與 CSI 平均功率 (僅保留有效回合)
ds.idx_rss       = idx_rss;
ds.N             = numel(idx_rss);
ds.ra            = double(L.rss_td_alice(idx_rss));
ds.rb            = double(L.rss_td_bob(idx_rss));
ds.ca            = double(L.rss_csi_alice(idx_rss));
ds.cb            = double(L.rss_csi_bob(idx_rss));
ds.snr_a         = double(L.snr_alice(idx_rss));
ds.snr_b         = double(L.snr_bob(idx_rss));
ds.ber_a         = double(L.ber_alice(idx_rss));
ds.ber_b         = double(L.ber_bob(idx_rss));
ds.dt_ms         = double(L.dt_ms(idx_rss));
ds.t_round       = double(L.t_round(idx_rss));
ds.t_rel         = ds.t_round - ds.t_round(1);

% 探測取樣率 (Hz)
if isfield(d, 'probe_rate_hz') && ~isnan(d.probe_rate_hz) && d.probe_rate_hz > 0
    ds.probe_rate_hz = double(d.probe_rate_hz);
elseif ds.N >= 2 && ds.t_rel(end) > 0
    ds.probe_rate_hz = (ds.N - 1) / ds.t_rel(end);
else
    ds.probe_rate_hz = 7.0;
end
ds.duration_s = ds.t_rel(end);

% 完整 52-Subcarrier 複數 CSI (僅保留雙端皆無 NaN 的回合)
ds.ok_csi_mask = ok_csi(idx_rss);
ds.Ha          = double(L.H_alice(:, ok_csi));
ds.Hb          = double(L.H_bob(:, ok_csi));
ds.N_csi       = size(ds.Ha, 2);
ds.t_csi       = double(L.t_round(ok_csi)) - ds.t_round(1);
ds.n_sc        = size(ds.Ha, 1);

% 802.11a 有效子載波編號 [-26..-1, 1..26]
used_sc = [2:27, 39:64];
k = used_sc - 1;
k(k >= 32) = k(k >= 32) - 64;
[ds.sc_k, ds.sc_order] = sort(k);
end
