%% ========================================================================
%  USRP PHY-SKG (Step 1, v2 fast-TDD) : 雙電腦 TDD 互易性驗證 —— Alice 端 (TCP Client / 主控端)
%  ========================================================================
%  架構:
%    PC-A (本程式) --Ethernet--> USRP-2920 (192.168.10.2)      [Alice]
%    PC-B (phy_skg_bob.m) --Ethernet--> USRP-2920 (192.168.10.2) [Bob]
%    PC-A <====== TCP 控制 / 公開通道 ======> PC-B
%    共用函式都在 skg.m (兩台電腦都要 pull 到同一版)
%
%  天線 (dual_rx2)：TX 走 TX/RX 埠、RX 走 RX2 埠，物件全程不 release。
%    ★ 建議每台只接 1 支天線，經 power splitter 同時接到 TX/RX 與 RX2，
%      這樣 A->B 與 B->A 走的是同一對天線，互易性才成立。
%
%  每回合流程 (第 p 回合第 k 次嘗試，探測波 payload 由 (方向, p, k) 決定，每次都不同):
%    1. Alice 送 AB_START(p,k)，立刻開始發射 A->B 探測波，並一邊讀 RX 保溫一邊等訊息
%    2. Bob (RX 一直保溫中) 抓到 A->B Frame -> 回 AB_DONE(Bob 的 RSS, age) -> 立刻開始發射 B->A
%    3. Alice 收到 AB_DONE -> 停止發射 -> 丟 1 個視窗 -> 擷取 B->A Frame
%    4. Alice 送 BA_DONE(Alice 的 RSS, dt)，Bob 停止發射
%    -> 相比 v1 少了 AB_READY / BA_START 兩次往返，也沒有任何 release / RX 預熱
%
%  執行順序: 先在 PC-B 執行 phy_skg_bob.m (等待連線)，再於 PC-A 執行本程式。
%  ========================================================================

clear; close all; clc;

%% 1. 參數設定 (標註 [需一致] 的參數必須與 phy_skg_bob.m 相同)
cfg.role            = 'alice';
cfg.bob_pc_ip       = '192.168.0.109';  % ★ PC-B 在「電腦間網路」上的 IP (在 PC-B 執行 ipconfig 查詢)
cfg.tcp_port        = 50000;            % [需一致] TCP 控制埠
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP

cfg.fc              = 925e6;            % [需一致] 載波頻率 (Hz)
cfg.Fs              = 1e6;              % [需一致] 基頻取樣率 (Hz)
cfg.n_syms          = 20;               % [需一致] 每個探測 Frame 的 OFDM symbol 數
cfg.num_probes      = 50;               % TDD 回合數 (Bob 會自動採用這個值)
cfg.antenna_mode    = 'dual_rx2';       % [需一致] v2 只支援 dual_rx2

% 發射方式: 'auto' (有 transmitRepeat 就用) | 'repeat' (強制 transmitRepeat) | 'stream' (強制 tx() 串流)
cfg.tx_method       = 'stream';         % [建議一致] 'stream' (tx() 串流，預設) | 'repeat' (transmitRepeat，實測每次啟動 ~2.7 s，很慢) | 'auto'
cfg.rx_cycles       = 2;                % RX 視窗 = 200 + rx_cycles * 4048 點 (2 -> 8.3 ms)

% 固定增益 (不可用 AGC)，讓 RSS 落在約 -35 ~ -20 dBFS
cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

cfg.ab_timeout_s      = 5;              % 開始發射後等 Bob 的 AB_DONE (要大於 Bob 的 cap_timeout_s)
cfg.cap_timeout_s     = 3;              % B->A 擷取最長等待 (要小於 Bob 的 tx_timeout_s)
cfg.max_round_retries = 5;              % 每回合最多嘗試次數
cfg.n_drop_after_stop = 1;              % 停止發射後丟掉幾個 RX 視窗 (避免視窗裡還混著自己的發射)
cfg.inter_probe_s     = 0;              % 回合間額外間隔
cfg.wait_for_enter    = true;           % false: 不等 Enter，倒數 countdown_s 秒後自動開始
cfg.countdown_s       = 5;
cfg.save_mat_file     = 'skg_alice_data.mat';
cfg.fig_dir           = 'results_alice';

%% 2. 建立 OFDM 系統與本機 USRP
sys   = skg.system(cfg.Fs, cfg.n_syms, cfg.rx_cycles);
radio = skg.create_radio(cfg, sys);
guard_radio = onCleanup(@() skg.release_radio(radio));

%% 3. 連線到 Bob 並交換參數
fprintf('連線至 Bob (%s:%d) ...\n', cfg.bob_pc_ip, cfg.tcp_port);
conn = tcpclient(cfg.bob_pc_ip, cfg.tcp_port, 'ConnectTimeout', 60, 'Timeout', 20);
configureTerminator(conn, "LF");

hello = struct('cmd', 'HELLO', 'proto', 2, 'fc', cfg.fc, 'Fs', cfg.Fs, 'n_syms', cfg.n_syms, ...
    'num_probes', cfg.num_probes, 'antenna_mode', cfg.antenna_mode);
skg.send(conn, hello);
ack = skg.recv(conn, 30);
if ~skg.is_msg(ack, 'HELLO_ACK')
    error('沒有收到 Bob 的 HELLO_ACK，請確認 PC-B 已先執行「同一版 (v2)」的 phy_skg_bob.m。');
end
if ~ack.ok
    error('Bob 拒絕連線：%s', ack.reason);
end
fprintf('已與 Bob 建立連線，參數一致。\n');

fprintf('\n====================================================================\n');
fprintf('  [操作提醒] 開始後請在兩支天線之間「緩慢揮手 / 移動遮蔽物 / 移動天線」，\n');
fprintf('             製造通道衰落，觀察雙向 RSS 是否同步起伏。\n');
fprintf('====================================================================\n');
if cfg.wait_for_enter
    input('兩邊都準備好後，請按 Enter 開始 TDD 探測 ... ', 's');
else
    for c = cfg.countdown_s:-1:1
        fprintf('%d ... ', c); pause(1);
    end
    fprintf('開始！\n');
end

%% 4. TDD 主迴圈
N_P   = cfg.num_probes;
L     = skg.log_init(N_P, numel(sys.used_sc));
hlv   = skg.live_init(N_P, 'Alice');
t_ref = tic;
skg.drain(radio, sys, 2);

for p = 1:N_P
    done = false;
    for k = 1:cfg.max_round_retries
        skg.flush(conn);
        pr_ab = skg.probe(sys, 'AB', p, k);
        pr_ba = skg.probe(sys, 'BA', p, k);

        % ---------------- 方向 1: Alice TX -> Bob RX ----------------
        % 回合之間 (印出/畫圖/TCP) 沒讀 RX，先把累積的舊資料清掉，之後的時間戳才是即時的
        skg.drain(radio, sys, 0.5);
        skg.send(conn, struct('cmd', 'AB_START', 'p', p, 'k', k));
        t1 = toc(t_ref);
        stream_wave = skg.tx_start(radio, pr_ab);
        [m_ab, t_seen, n_win_ab] = skg.wait_msg_hot(radio, conn, cfg.ab_timeout_s, stream_wave, t_ref);
        t2 = toc(t_ref);
        skg.tx_stop(radio);
        t3 = toc(t_ref);
        if ~skg.is_msg(m_ab, 'AB_DONE', p, k) || ~m_ab.ok
            fprintf('  [Round %02d try %d] Bob 未抓到 A->B Frame (或逾時)，重試\n', p, k);
            continue;
        end

        % ---------------- 方向 2: Bob TX -> Alice RX ----------------
        % Bob 送出 AB_DONE 後已經自己開始發射，Alice 不需要再送 BA_START
        skg.rx_drop(radio, cfg.n_drop_after_stop);
        [ok_ba, res_ba, info] = skg.capture(sys, radio, pr_ba, cfg.cap_timeout_s, t_ref);
        t4 = toc(t_ref);

        % 實體 dt：Bob 抓到的 A->B Frame 時間 = Alice 看到 AB_DONE 的時間 - Bob 回報的 age
        % (會多算 TCP 單程延遲與最多 1 個 RX 視窗的輪詢延遲，約 1 ~ 10 ms)
        t_ab_frame = t_seen - m_ab.age_ms / 1e3;
        dt_ms      = (info.t_frame - t_ab_frame) * 1e3;

        m_ba       = skg.pack(res_ba, ok_ba, sys);
        m_ba.cmd   = 'BA_DONE';
        m_ba.p     = p;
        m_ba.k     = k;
        m_ba.dt_ms = dt_ms;
        skg.send(conn, m_ba);

        if ~ok_ba
            fprintf('  [Round %02d try %d] Alice 未抓到 B->A Frame (%s)，重試\n', p, k, skg.diag_str(info));
            continue;
        end

        L = skg.log_put(L, p, 'bob',   m_ab);
        L = skg.log_put(L, p, 'alice', m_ba);
        L.dt_ms(p)      = dt_ms;
        L.ab_wait_ms(p) = (t_seen - t1) * 1e3;
        L.tx_stop_ms(p) = (t3 - t2) * 1e3;
        L.ba_cap_ms(p)  = (t4 - t3) * 1e3;
        L.round_ms(p)   = (t4 - t1) * 1e3;
        L.age_ms(p)     = m_ab.age_ms;
        L.bob_cap_ms(p) = m_ab.cap_ms;
        L.n_try(p)      = k;
        L.n_win_ab(p)   = n_win_ab;
        L.n_win_ba(p)   = info.n_win;
        L.t_round(p)    = t4;
        done = true;
        break;
    end
    if ~done
        skg.send(conn, struct('cmd', 'END'));
        error('Round %d 連續 %d 次失敗，請檢查天線、距離與增益。', p, cfg.max_round_retries);
    end

    skg.print_round(L, p, N_P);
    skg.live_update(hlv, L, p);
    if cfg.inter_probe_s > 0
        pause(cfg.inter_probe_s);
    end
end

%% 5. 結束，取回 Bob 端的發射啟動時間
skg.send(conn, struct('cmd', 'END'));
bye = skg.recv(conn, 5);
if skg.is_msg(bye, 'BYE') && isfield(bye, 'txs_ms') && isnumeric(bye.txs_ms) && numel(bye.txs_ms) == N_P
    L.bob_txs_ms = double(bye.txs_ms(:));
end
clear conn;

%% 6. 分析、畫圖與存檔
skg.final_report(L, sys, cfg, radio);
clear guard_radio;
