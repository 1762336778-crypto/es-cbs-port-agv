function [D, C] = th_conflict(cfg, map, paths, opt)
% TH_CONFLICT  时空冲突检测与约束生成（正文 §4.3.1；算法 4-2）
%
%   三类冲突（定义 4.1~4.3）：
%     vertex  顶点：‖p_i(t) - p_j(t)‖₂ ≤ d_safe
%     edge    边  ：p_i(t)=p_j(t+1) 且 p_j(t)=p_i(t+1)（同一时段内对穿）
%     follow  跟随：同向（位移方向夹角 < π/8）且间距 ≤ d_follow
%
%   约束生成（定义 4.5 的三元组，此处展平为 th_ban_filter 需要的 (cell,t1,t2) 记录）：
%     vertex → 禁入对方单元，时间窗 [t, t]
%     edge   → 禁入对方相邻两个单元，时间窗 [t, t+Δt]
%     follow → 只对【后车】生成：禁入前车当前单元，时间窗 [t, t+Δt_lag]
%              （给前车加"不得进入后车位置"的约束在物理上无效，故该侧返回空，
%                由调用方按 4.3.2 的分支策略跳过）
%
% 输入
%   cfg, map   配置与地图
%   paths      1×N cell，每项为 th_astar 返回结构（需含 xy / ttrace / success）
%   opt        可选覆盖：.d_safe .d_follow .dt_lag .dt .dt_st .join_gap
%
% 输出
%   D   冲突数组（按时刻升序），字段 i, j, t, type, lin
%   C   结构体 .first（最早冲突在 D 中的序号，0 = 无冲突）
%             .Ci .Cj（给双方生成的约束，无约束侧为空）
%             .occ（各车占用序列，供 4.3.3 动作决策复用）

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'d_safe'),    opt.d_safe    = cfg.cbs.d_safe;   end
    if ~isfield(opt,'d_follow'),  opt.d_follow  = cfg.cbs.d_follow; end
    if ~isfield(opt,'dt_lag'),    opt.dt_lag    = cfg.cbs.dt_lag;   end
    if ~isfield(opt,'dt'),        opt.dt        = cfg.cbs.dt;       end
    % ★ 2026-10-16 修复：opt.dt_st = 低层时空 A* 的时间片宽度。约束时间窗若窄于一个
    %   时间片，低层（按基元边界累计时刻 + th_prim_occ 模板判禁入）与 th_occ（按
    %   cfg.cbs.dt 插值采样判禁入）两套口径不一致，车辆会"掠过"被禁单元：实测给 car1
    %   加 ban 后返回的解与不加 ban 逐位相同（E/T/nwait 全同）且仍违反该 ban，上层
    %   只能反复展开同一节点（N=4 的 cbs 跑出 657 节点 / 600 s 超时）。缺省取 opt.dt，
    %   保证不传该字段的旧调用者（如 th_cbs.m）行为逐位不变。
    if ~isfield(opt,'dt_st'),     opt.dt_st     = opt.dt;           end
    if ~isfield(opt,'join_gap'),  opt.join_gap  = 2*opt.dt;         end

    N = numel(paths);

    % ---- 1) 各车时空占用序列（式4-14 的时刻分桶即建立在此之上）----
    occ = cell(1, N);
    for i = 1:N
        occ{i} = th_occ(cfg, map, paths{i}, opt.dt);
    end

    % ---- 2) 三类冲突检测（按时刻分桶，桶内两两比较）----
    D = struct('i',{}, 'j',{}, 't',{}, 'type',{}, 'lin',{});
    for i = 1:N-1
        for j = i+1:N
            oi = occ{i}; oj = occ{j};
            if isempty(oi.t) || isempty(oj.t), continue; end
            K = min(numel(oi.t), numel(oj.t));
            for k = 1:K
                dij = hypot(oi.x(k)-oj.x(k), oi.y(k)-oj.y(k));
                if dij <= opt.d_safe
                    D(end+1) = mkc(i, j, oi.t(k), 'vertex', oi.lin(k)); %#ok<AGROW>
                end
                if k < K
                    ci = [oi.lin(k), oi.lin(k+1)];
                    cj = [oj.lin(k), oj.lin(k+1)];
                    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
                    opp = norm(ui) > 1e-9 && norm(uj) > 1e-9 && (ui*uj') < -cos(pi/8);
                    if opp && any(ismember(ci, cj))
                        D(end+1) = mkc(i, j, oi.t(k), 'edge', oi.lin(k)); %#ok<AGROW>
                    end
                    useFollow = true;
                    if isfield(opt,'use_follow') && ~opt.use_follow, useFollow = false; end
                    if useFollow && dij > opt.d_safe && dij <= opt.d_follow && same_dir(oi, oj, k)
                        D(end+1) = mkc(i, j, oi.t(k), 'follow', oi.lin(k)); %#ok<AGROW>
                    end
                end
            end
        end
    end

    % ---- 3) 合并同类型连续冲突段（同一对车、时刻相邻者视为一段）----
    if ~isempty(D)
        keep = true(1, numel(D));
        for q = 2:numel(D)
            if strcmp(D(q).type, D(q-1).type) && D(q).i == D(q-1).i && D(q).j == D(q-1).j && ...
               (D(q).t - D(q-1).t) <= opt.join_gap + 1e-9
                keep(q) = false;
            end
        end
        D = D(keep);
        [~, ord] = sort([D.t]);
        D = D(ord);
    end

    % ---- 4) 对最早冲突生成双方约束 ----
    C = struct('first', 0, 'Ci', [], 'Cj', [], 'occ', {occ});
    if isempty(D), return; end
    C.first = 1;
    dc = D(1);
    oi = occ{dc.i}; oj = occ{dc.j};
    k = find(abs(oi.t - dc.t) < opt.dt/2, 1);
    if isempty(k), k = 1; end
    kp = min(k+1, numel(oj.lin));

    % ★★ 2026-10-19 修正（对齐标准 CBS 的约束粒度）：
    %   标准 CBS（Sharon 2015）对顶点冲突只禁「冲突发生的那一个时间步」。
    %   本实现先前把窗宽放宽到 max(opt.dt, opt.dt_st) = 2.0 s ⇒ 实际禁入 [t-2, t+2]
    %   共 4 秒、2 个低层时间片，比标准 CBS 强一个量级。后果是低层被逼大幅绕行，
    %   绕行又撞上第三方车辆形成新冲突 —— 实测 N=4 的 cbs 跑到 1451 节点 / 600 s 超时。
    %   现收回标准语义：窗宽 = 冲突采样步长 opt.dt。
    %   低层"掠过"被禁格的风险由上层 violates_ban（th_cbs_st.m）兜底复查，
    %   违反约束的子节点一律丢弃，不再用"加宽窗"这种治标的办法。
    % ★ 2026-10-19 二次修正：窗宽必须 ≥ 低层时间片，否则约束落进片内被跳过（实证见下）。
    %   实测：tw=0.2 时 CBB/ES-CBS 的子节点能耗恒等于根节点（5.1110 MJ 一字不变），
    %   说明低层对约束毫无反应，分支全部空转（N=4 cbs 跑 402 节点仍不收敛）。
    %   标准 CBS 用单时刻约束，是因为它的时间是离散步；本实现低层是 dt_st=2.0 s 的
    %   时间片，窗宽必须至少覆盖一个片才能被低层看见。
    tw = max(opt.dt, opt.dt_st);

    switch dc.type
        case 'vertex'
            % 【修正 2026-10-08】原实现禁入"对方当前所在单元"，但被约束车在该时刻并不
            % 位于对方单元 —— 冲突双方是在【相邻单元】擦肩（连续距离 <= d_safe 而单元编号
            % 不同），于是该约束恒被满足：低层搜索不会拒绝任何基元，重规划原样返回同一条
            % 路径，冲突原地不动，上层只能反复展开同一节点直至跑满时限。
            % 当时改为禁入【各自】所在单元，理由是"被约束车必然违反，分支一定推进"。
            %
            % ★★ 2026-10-19【再次修正 —— 上一版会造成死循环】：
            %   实测（N=4 / cbs，日志 results/diag_cbs.log）：连续 30 轮报的是【同一个】
            %   vertex 冲突（i=1 j=3 lin=1502 t=23.60，一字不变），且
            %     · nBan(car1) 恒为 0 —— car1 侧的子节点每轮都被上层 violates_ban 丢弃；
            %     · nBan(car3) 从 1 涨到 29，冲突原地不动；
            %   600 s 内空转 1844 个节点后超时。
            %   根因：本函数的 vertex 判据是【连续距离 <= d_safe】，两车可在相邻单元擦肩
            %   （car1 在 1502、car3 在 1503）。而"禁各自所在单元"对车是【必然违反】的
            %   —— 它本来就要经过自己的位置：低层要么返回一个仍违反约束的解（被丢弃、
            %   分支死亡），要么被迫绕开自己的必经格（常常无解）。两车各自绕开自己那一格
            %   之后仍然在相邻位置相遇，所以约束再堆也消不掉冲突。
            %
            %   现改为【禁对方所在单元】，与经典 CBS 严格同构：
            %     · 同格冲突（oj.lin == oi.lin，即标准 CBS 情形）→ 双方禁同一格，与原版一致；
            %     · 相邻格冲突（连续空间特有）→ car i 禁 car j 的格、car j 禁 car i 的格，
            %       语义是"两车不得互相侵入对方当前占据的单元"，
            %       对双方都非空、且都可满足（错开时刻或绕行即可），分支能真正推进。
            %   时间窗仍为 [t-dt, t+dt]（见上方 tw 说明），避免"晚一个采样步即满足"的琐碎解。
            % ★ 2026-10-25【第三次修正】：本判据是"连续距离 ≤ d_safe"，两车常在【相邻单元】
            %   擦肩（如 car1 在 1493、car2 在 1494）。此时"禁对方单元"对双方都是【天然满足】的
            %   （各自根本不经过对方格子）→ 低层原样返回旧路径 → 冲突一字不动、T 不增 →
            %   CBS 无限空转（实测 ICBS 在 N=2 上同一条冲突重复 3000 次）。
            %   现改为：双方都禁【两个单元】，即把"冲突区域"整体封掉一个时间窗。
            %   这样被约束车必须提前或推后通过该区域（或绕行），代价必然上升，分支才真正推进。
            t1w = max(0, dc.t - tw);  t2w = dc.t + tw;
            C.Ci = [mkban(oi.lin(k), t1w, t2w), mkban(oj.lin(k), t1w, t2w)];
            C.Cj = [mkban(oi.lin(k), t1w, t2w), mkban(oj.lin(k), t1w, t2w)];
        case 'edge'
            C.Ci = [mkban(oj.lin(k), dc.t, dc.t + tw), ...
                    mkban(oj.lin(kp), dc.t, dc.t + tw)];
            C.Cj = [mkban(oi.lin(k), dc.t, dc.t + tw), ...
                    mkban(oi.lin(kp), dc.t, dc.t + tw)];
        case 'follow'
            % 只对后车（沿共同行进方向更靠后者）生成；此处对称生成后由调用方择一
            twf = max(opt.dt_lag, opt.dt_st);
            C.Ci = mkban(oj.lin(k), dc.t, dc.t + twf);
            C.Cj = mkban(oi.lin(k), dc.t, dc.t + twf);
            C.rear = rear_of(oi, oj, k, dc.i, dc.j);
    end
end

% ================= 局部函数 =================

% 占用序列由 th_occ.m 统一提供（本地不再重复实现）

function b = mkban(lin, t1, t2)
% 构造一条 th_ban_filter 格式的禁入记录
    b = struct('cell', lin, 't1', t1, 't2', t2);
end

function tf = same_dir(oi, oj, k)
% 两车在 k 点是否同向行驶（位移方向夹角 < π/8）
    tf = false;
    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
    if norm(ui) < 1e-9 || norm(uj) < 1e-9, return; end
    tf = (ui * uj') > cos(pi/8);
end

function q = rear_of(oi, oj, k, i, j)
% 返回后车编号（沿二者共同行进方向投影较小者）
    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
    u  = ui + uj;  nu = norm(u);
    if nu < 1e-9, q = i; return; end
    u = u / nu;
    pi_ = oi.x(k)*u(1) + oi.y(k)*u(2);
    pj_ = oj.x(k)*u(1) + oj.y(k)*u(2);
    if pi_ <= pj_, q = i; else, q = j; end
end

function s = mkc(i, j, t, type, lin)
    s = struct('i', i, 'j', j, 't', t, 'type', type, 'lin', lin);
end
