%% ========================================================================
%  USRP PHY-SKG (Step 1, v2 fast-TDD) : 雙電腦 TDD 互易性驗證 —— Bob 端 (TCP Server / 依指令收發)
%  ========================================================================
%  架構:
%    PC-A (phy_skg_alice.m) --Ethernet--> USRP-2920 (192.168.10.2) [Alice]
%    PC-B (本程式)          --Ethernet--> USRP-2920 (192.168.10.2) [Bob]
%    PC-A <====== TCP 控制 / 公開通道 ======> PC-B
%    共用函式都在 skg.m (兩台電腦都要 pull 到同一版)
%
%  Bob 是被動端，閒置時持續讀 RX 保溫，依 Alice 的指令動作:
%    AB_START(p,k) : 擷取 A->B Frame -> 回 AB_DONE(Bob 的 RSS, age, cap_ms)
%                    -> 成功的話「立刻」開始發射 B->A 探測波，直到收到 BA_DONE(p,k)
%    END           : 回 BYE(Bob 端發射啟動時間)，結束並輸出分析圖
%
%  執行順序: 先在 PC-B 執行本程式 (等待連線)，再於 PC-A 執行 phy_skg_alice.m。
%  Windows 防火牆需允許 MATLAB 接受 TCP 連入 (第一次執行跳出視窗時按「允許」)。
%  ========================================================================

clear; close all; clc;

%% 1. 參數設定 (標註 [需一致] 的參數必須與 phy_skg_alice.m 相同)
cfg.role            = 'bob';
cfg.tcp_port        = 50000;            % [需一致] TCP 控制埠
cfg.usrp_ip         = '192.168.10.2';   % 本機 USRP-2920 IP

cfg.fc              = 925e6;            % [需一致]
cfg.Fs              = 1e6;              % [需一致]
cfg.n_syms          = 20;               % [需一致]
cfg.antenna_mode    = 'dual_rx2';       % [需一致] v2 只支援 dual_rx2

cfg.tx_method       = 'stream';         % [建議一致] 'stream' (tx() 串流，預設) | 'repeat' (transmitRepeat，實測每次啟動 ~2.7 s，很慢) | 'auto'
cfg.rx_cycles       = 2;                % RX 視窗 = 200 + rx_cycles * 4048 點

cfg.gain_tx         = 10;               % USRP-2920 TX Gain (0 ~ 31.5 dB)
cfg.gain_rx         = 10;               % USRP-2920 RX Gain (0 ~ 31.5 dB)

cfg.cap_timeout_s   = 4;                % A->B 擷取最長等待 (要小於 Alice 的 ab_timeout_s)
cfg.tx_timeout_s    = 6;                % B->A 最長發射時間 (要大於 Alice 的 cap_timeout_s)
cfg.idle_timeout_s  = 600;              % 閒置多久沒收到指令就結束
cfg.save_mat_file   = 'skg_bob_data.mat';
cfg.fig_dir         = 'results_bob';

%% 2. 建立 OFDM 系統與本機 USRP
sys   = skg.system(cfg.Fs, cfg.n_syms, cfg.rx_cycles);
radio = skg.create_radio(cfg, sys);
guard_radio = onCleanup(@() skg.release_radio(radio));

%% 3. 等待 Alice 連線
server = tcpserver("0.0.0.0", cfg.tcp_port, 'Timeout', 20);
configureTerminator(server, "LF");
fprintf('\nBob 等待 Alice 連線 (TCP port %d) ...\n', cfg.tcp_port);
fprintf('請在 phy_skg_alice.m 把 cfg.bob_pc_ip 設成本機在電腦間網路上的 IP (可用 ipconfig 查詢)。\n');
while ~server.Connected
    pause(0.2);
end
fprintf('Alice 已連線 (%s)。\n', server.ClientAddress);
skg.drain(radio, sys, 2);      % 等連線期間 RX buffer 累積的舊資料先清掉

%% 4. 指令處理主迴圈
L       = [];
hlv     = [];
N_P     = 0;
pending = struct('p', -1, 'k', -1, 'msg', [], 'txs_ms', NaN);   % 最近一次 A->B 結果，等 BA_DONE 時配對寫入
cfg.num_probes = 0;
t_ref   = tic;
m_next  = [];          % 發射中途收到的「非 BA_DONE」訊息，留給下一圈處理

while true
    if isempty(m_next)
        m = skg.wait_msg_hot(radio, server, cfg.idle_timeout_s, [], t_ref);
    else
        m = m_next;
        m_next = [];
    end
    if isempty(m)
        if ~server.Connected
            warning('Alice 已斷線。');
            break;
        end
        continue;
    end

    switch m.cmd
        case 'HELLO'
            reason = '';
            if ~isfield(m, 'proto') || m.proto ~= 2, reason = 'Alice 不是 v2 版程式'; end
            if abs(m.fc - cfg.fc) > 1,          reason = 'fc 不一致';           end
            if abs(m.Fs - cfg.Fs) > 1,          reason = 'Fs 不一致';           end
            if m.n_syms ~= cfg.n_syms,          reason = 'n_syms 不一致';       end
            if ~strcmp(m.antenna_mode, cfg.antenna_mode), reason = 'antenna_mode 不一致'; end
            skg.send(server, struct('cmd', 'HELLO_ACK', 'ok', isempty(reason), 'reason', reason));
            if ~isempty(reason)
                error('參數與 Alice 不一致：%s', reason);
            end
            N_P = m.num_probes;
            cfg.num_probes = N_P;
            L   = skg.log_init(N_P, numel(sys.used_sc));
            hlv = skg.live_init(N_P, 'Bob');
            fprintf('參數確認完成，共 %d 回合，等待 Alice 開始 ...\n', N_P);

        case 'AB_START'
            % ---------- A->B：Bob 接收 (RX 一直在保溫，不需要預熱) ----------
            p = m.p; k = m.k;
            skg.drain(radio, sys, 0.5);   % 上一回合印出/畫圖期間累積的舊資料先清掉 (時間戳才準)
            t_a   = toc(t_ref);
            pr_ab = skg.probe(sys, 'AB', p, k);
            pr_ba = skg.probe(sys, 'BA', p, k);
            [ok_ab, res_ab, info] = skg.capture(sys, radio, pr_ab, cfg.cap_timeout_s, t_ref);

            m_ab        = skg.pack(res_ab, ok_ab, sys);
            m_ab.cmd    = 'AB_DONE';
            m_ab.p      = p;
            m_ab.k      = k;
            m_ab.cap_ms = 0;
            m_ab.age_ms = 0;
            if ok_ab
                m_ab.cap_ms = (info.t_frame - t_a) * 1e3;
                m_ab.age_ms = (toc(t_ref) - info.t_frame) * 1e3;   % Frame 到達 -> 送出訊息
            end
            skg.send(server, m_ab);
            if ~ok_ab
                fprintf('  [Round %02d try %d] Bob 未抓到 A->B Frame (%s)\n', p, k, skg.diag_str(info));
                continue;
            end

            % ---------- B->A：立刻發射，直到 Alice 回 BA_DONE ----------
            t_b = tic;
            stream_wave = skg.tx_start(radio, pr_ba);
            txs_ms = toc(t_b) * 1e3;
            pending = struct('p', p, 'k', k, 'msg', m_ab, 'txs_ms', txs_ms);
            m_ba = skg.wait_msg_hot(radio, server, cfg.tx_timeout_s, stream_wave, t_ref);
            skg.tx_stop(radio);

            if skg.is_msg(m_ba, 'BA_DONE', p, k)
                if m_ba.ok
                    L = skg.log_put(L, p, 'bob',   pending.msg);
                    L = skg.log_put(L, p, 'alice', m_ba);
                    L.dt_ms(p)      = m_ba.dt_ms;
                    L.age_ms(p)     = pending.msg.age_ms;
                    L.bob_cap_ms(p) = pending.msg.cap_ms;
                    L.bob_txs_ms(p) = pending.txs_ms;
                    L.n_try(p)      = k;
                    L.n_win_ab(p)   = info.n_win;
                    skg.print_round(L, p, N_P);
                    skg.live_update(hlv, L, p);
                else
                    fprintf('  [Round %02d try %d] Alice 未抓到 B->A Frame\n', p, k);
                end
            elseif isempty(m_ba)
                fprintf('  [Round %02d try %d] 發射逾時，沒收到 Alice 的 BA_DONE\n', p, k);
            else
                m_next = m_ba;     % 例如 Alice 已經放棄這次、送來下一個 AB_START 或 END
            end

        case 'END'
            fprintf('收到 END，結束量測。\n');
            txs = nan(max(N_P, 1), 1);
            if ~isempty(L)
                txs = L.bob_txs_ms;
            end
            skg.send(server, struct('cmd', 'BYE', 'txs_ms', txs(:).'));
            pause(0.5);
            break;

        case 'BA_DONE'
            % 已經不在發射中 (例如發射逾時後才收到)，忽略

        otherwise
            fprintf('  忽略未知指令：%s\n', m.cmd);
    end
end

clear server;

%% 5. 分析、畫圖與存檔
if ~isempty(L)
    skg.final_report(L, sys, cfg, radio);
end
clear guard_radio;
