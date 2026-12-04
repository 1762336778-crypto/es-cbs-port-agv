function res = th_astar_t(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_T  时空 A*（第 4 章补充实验用低层求解器，与 th_astar.m 同基座）
%
% 与 th_astar.m（路径级）的唯一区别在【状态定义】：
%   th_astar  : 状态 (r,c,θ)，累计时刻 tacc 只是附属量、不参与去重
%               ⇒ 先到者胜：到达同一 (r,c,θ) 的较晚路径被丢弃
%               ⇒ 外部时空约束（opt.ban）一旦挡住较早时刻，搜索没有"等一下再来"的选项
%   th_astar_t: 状态 (r,c,θ,k)，k 为离散时间片索引
%               ⇒ 同一格子上的不同时刻是不同状态，并额外提供"原地等待一个时间片"的动作
%
% 其余全部沿用第 3 章口径，保证与 th_astar 同基座：
%   同一基元库 th_primitives / th_primitives_batch
%   同一代价  th_cost / th_cost_batch（UTEC，含地形修正 + 坡度 + 降级代价 + TARI 惩罚）
%   同一安全判据（附着 式2-29 / 侧翻 式2-26,2-27 / 半速降级 式2-28）
%   同一障碍扫掠 cells_blocked、同一几何兜底 bfs_path
%   返回结构与 th_astar 逐字段一致（xy/vtrace/atrace/ttrace/E_total/eta_max/
%   T_total/expanded/degraded/fallback/success/nprim），因此 th_cbs 的 run_ct /
%   run_greedy / run_indep 可无差别调用。
%
% 等待动作的物理口径：
%   等待时车辆保持位姿不变、处于停车状态，代价记 0（停车不产生行驶能耗；
%   起步/停车的动能差代价由上层 th_cbs 的 yield_cost 单独计入，避免重复计算）。
%   等待动作每片推进 dt 秒，时间片数与 dt 由调用方给定。
%
% 输入
%   cfg, map, start_rc, goal_rc, S  —— 同 th_astar
%   opt
%     .w_h         启发权重（默认 1，可采纳）
%     .cost_mode   'utec'（默认）/ 'geom' / 'simple'
%     .safety      true/false，是否启用 TARI/附着约束
%     .degrade     true/false，是否允许半速降级档
%     .ban         外部时空禁入集合（绝对时刻），字段 cell/t1/t2
%     .t_off       本车出发时刻(s)：把 ban 平移到本车相对时间基准
%     .t0          同 t_off（二者给其一即可）
%     .dt          时间片长度(s)，默认 cfg.cbs.dt
%     .t_horizon   时间片覆盖的秒数上限，默认 600
%     .wait_max    单次连续等待的最长时间片数，默认 20
%     .max_expand  扩展上限
%     .verbose
%
% 输出 res 同 th_astar；res.expanded 为本搜索展开的状态数，
%      res.degraded 为因安全约束降档的基元次数，res.nwait 为本路径使用的等待片数。

    if nargin < 6, opt = struct(); end
    if ~isfield(opt,'max_expand'), opt.max_expand = cfg.solver.max_expand; end
    if ~isfield(opt,'verbose'),    opt.verbose    = false; end
    if ~isfield(opt,'max_wall'),   opt.max_wall   = 0; end   % >0 时到点中止并返回 timeout
    t_start = tic;
    if ~isfield(opt,'w_h'),        opt.w_h        = 1.0; end
    if ~isfield(opt,'cost_mode') || isempty(opt.cost_mode), opt.cost_mode = 'utec'; end
    if ~isfield(opt,'safety'),   opt.safety   = true; end
    if ~isfield(opt,'degrade'),  opt.degrade  = true; end
    if ~isfield(opt,'ban'),      opt.ban      = []; end
    % 状态时间片粒度 dt 与 th_astar 的累计时刻口径无关：它只决定「时空状态」的
    % 时间分辨率与最小等待单位。cfg.cbs.dt（0.2 s）是冲突采样的粒度，直接拿来做
    % 状态时间片会让状态数放大 5 倍以上，故此处独立取值，默认 1.0 s。
    if ~isfield(opt,'dt') || isempty(opt.dt), opt.dt = 1.0; end
    % 时间片上界：只覆盖「单车名义行程 + 最大等待量」，不是全程时限
    if ~isfield(opt,'t_horizon') || isempty(opt.t_horizon), opt.t_horizon = 120; end
    if ~isfield(opt,'wait_max') || isempty(opt.wait_max), opt.wait_max = 20; end
    % 等待片的极小正代价（J）：仅用于保证搜索有限，相对全程能耗可忽略
    if ~isfield(opt,'wait_eps') || isempty(opt.wait_eps), opt.wait_eps = 1e-3; end
    % 出发时刻：t_off 与 t0 同义，谁给用谁
    t_off = 0;
    if isfield(opt,'t_off') && ~isempty(opt.t_off), t_off = opt.t_off; end
    if isfield(opt,'t0')    && ~isempty(opt.t0),    t_off = opt.t0;    end

    % ---- ban 时间基准平移（与 th_astar 逐位一致）----
    if t_off ~= 0 && ~isempty(opt.ban)
        for ib = 1:numel(opt.ban)
            opt.ban(ib).t1 = opt.ban(ib).t1 - t_off;
            opt.ban(ib).t2 = opt.ban(ib).t2 - t_off;
        end
    end
    if ~isempty(opt.ban), opt.ban = th_ban_prep(map, opt.ban); end

    d = map.d; NR = map.NR; NC = map.NC; na = cfg.prim.num_angles; ar = cfg.prim.angle_res;
    g_acc = cfg.agv.g;
    m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mu_r = cfg.agv.mu_roll; eta_d = cfg.agv.eta_drive;
    dt  = opt.dt;

    rotS = 1.0;
    if isfield(cfg.agv, 'omega_rot') && numel(cfg.agv.omega_rot) >= 3
        rotS = cfg.agv.omega_rot(min(max(S,0),2)+1) / cfg.agv.omega_max;
    end
    prims = th_primitives(cfg, struct('rot_scale', rotS));
    % ★ 2026-10-25：geom 也构建批量基元。旧版 geom 时 Bh 为空 → 每个扩展要逐条
    %   调 th_cost（8 航向 × 28 基元 ≈ 224 次），单次低层慢 10~30 倍，
    %   这正是 CBS/ICBS 在 600 s 内全部超时的直接原因。
    Bh = cell(1, na);
    for hb = 1:na, Bh{hb} = th_primitives_batch(cfg, {prims{hb}}); end

    x0 = start_rc(2)*d; y0 = start_rc(1)*d;
    xg = goal_rc(2)*d;  yg = goal_rc(1)*d;
    h0 = mod(round(atan2(yg - y0, xg - x0)/ar), na) + 1;

    dfield = bfs_field(map.obstacle, goal_rc(1), goal_rc(2));
    if ~isfinite(dfield(start_rc(1), start_rc(2))), res = fail_res(); return; end
    % ★ 2026-10-25 修复：启发式必须与 cost_mode 同量纲。
    %   旧实现无论代价模式一律取满载能耗下界（J/m），而 geom 模式的代价是米（m），
    %   h 比 g 大约 7000 倍 ⇒ f≈h ⇒ 退化为贪婪搜索：路径不最短、且在地形遮挡处
    %   大量同 h 节点（箱区走廊）导致扩展爆炸。CBS/ICBS/贪心/逐车独立用的都是 geom，
    %   因此它们的"超时"与"高能耗"很大程度是本 bug 造成的。
    switch lower(opt.cost_mode)
        case 'geom'
            e_min = 1;                                          % 代价为米，下界 1 m/m
        case 'simple'
            e_min = mu_r * cfg.agv.mass_empty * g_acc / eta_d;   % 空载能耗下界
        otherwise
            e_min = mu_r * m * g_acc / eta_d;                    % UTEC：带载能耗下界
    end
    hval   = opt.w_h * e_min * (d/sqrt(2)) * dfield;    % 只含空间下界 ⇒ 时间维不贡献 ⇒ 可采纳
    hval(~isfinite(hval)) = inf;

    % ---- 时空状态空间：线性索引 lin = r + (c-1)*NR + (h-1)*NR*NC + (k-1)*NR*NC*na ----
    NK = max(2, ceil(opt.t_horizon / dt) + 1);
    NS = NR*NC*na;
    Ntot = NS * NK;
    gcost = inf(1, Ntot);               % 必须 double：single+double 会被 MATLAB 降级成
                                        % single，在 1e6 量级的 g 上会抹掉 1e-6 级差值，
                                        % 使启发式比较失效（曾导致起点即被误判为重复扩展）
    par   = zeros(1, Ntot, 'int32');    % 父状态线性索引
    pact  = zeros(1, Ntot, 'int16');    % 动作：0=起点 / -1=等待 / >0=基元序号
    pph   = zeros(1, Ntot, 'int16');    % 该基元所属的航向列表
    posx  = nan(1, Ntot, 'single');     % 该状态的终点位姿（父状态的终点即本状态的起点）
    posy  = nan(1, Ntot, 'single');
    done  = false(1, Ntot);
    % ---- 支配剪枝辅助（dm 版新增）：按 (r,c,θ) 记录已扩展状态的最优 (g,k) 双键 ----
    gmin_ns = inf(1, NS);
    kmin_ns = inf(1, NS);

    k0 = max(1, min(NK, round(t_off/dt) + 1));
    lin0 = start_rc(1) + (start_rc(2)-1)*NR + (h0-1)*NR*NC + (k0-1)*NS;
    gcost(lin0) = 0; posx(lin0) = x0; posy(lin0) = y0;

    % 开放表：预分配 + 计数缩容。不能用 oL(last)=[] 缩容 —— 时空状态数比路径级高两三个
    % 数量级，数组每次 pop 都整体拷贝会让整个搜索退化成 O(n^2)（实测 N=2 单车 45 min 不返回）。
    cap = 1024;
    oL = zeros(cap,1); oF = zeros(cap,1); oG = zeros(cap,1); oT = zeros(cap,1);
    nq = 1; oL(1) = lin0; oF(1) = double(hval(start_rc(1), start_rc(2))); ...
    oG(1) = 0; oT(1) = t_off;
    expanded = 0; n_deg = 0; n_wait = 0; found = false; glin = 0;
    if opt.verbose
        fprintf(['[astar_t] init lin0=%d Ntot=%d NK=%d NS=%d hval0=%.4f ' ...
                 'e_min=%.4f dfield0=%.1f t_off=%.3f dt=%.3f\n'], ...
                lin0, Ntot, NK, NS, hval(start_rc(1),start_rc(2)), ...
                e_min, dfield(start_rc(1),start_rc(2)), t_off, dt);
    end

    while nq > 0
        [~, kk] = min(oF(1:nq));
        li = oL(kk); fk = oF(kk); gk = oG(kk); tk = oT(kk);
        oL(kk) = oL(nq); oF(kk) = oF(nq); oG(kk) = oG(nq); oT(kk) = oT(nq);
        nq = nq - 1;
        if opt.verbose && expanded < 3
            fprintf('[astar_t] pop li=%d fk=%.6g\n', li, fk);
        end

        if ~isscalar(li) || ~isfinite(li) || li < 1 || li > Ntot, continue; end
        if done(li), continue; end
        % 反算 (r,c,h,k)
        tmp = li - 1;
        r = mod(tmp, NR) + 1; tmp = floor(tmp / NR);
        c = mod(tmp, NC) + 1; tmp = floor(tmp / NC);
        hh = mod(tmp, na) + 1;
        k  = floor(tmp / na) + 1;
        if r == goal_rc(1) && c == goal_rc(2), found = true; glin = li; break; end
        if opt.verbose && expanded < 3
            fprintf('[astar_t] cmp fk=%.17g sum=%.17g diff=%.3g\n', ...
                    fk, gcost(li)+hval(r,c), fk - (gcost(li)+hval(r,c)));
        end
        % ---- 支配剪枝（dm 版新增）----
        % 支配定义：A=(r,c,θ,gA,kA) 支配 B=(r,c,θ,gB,kB) ⟺ gA ≤ gB 且 kA ≤ kB。
        % 物理依据：同一 (r,c,θ) 上「能耗不更高、到达不更晚」的状态，其可行后续集不劣
        %（A 若需推迟，可在被禁入的格子上以 wait_eps = 1e-3 J 的代价等待，相对全程
        % 1e6 J 量级可忽略）。它消除的正是路径级 th_astar「先到者胜」在时空版里被 k
        % 维复制出的冗余副本，不改变代价口径与启发口径。
        ns = r + (c-1)*NR + (hh-1)*NR*NC;
        gm = gmin_ns(ns); km = kmin_ns(ns);
        % 等待状态豁免：由「原地等待」产生的状态（pact=-1）其 g 必然比同格最早到达者
        % 大 wait_eps，按纯 (g,k) 支配会被立刻剪掉 —— 但「等待」正是时空低层区别于
        % 路径级低层的唯一手段，剪掉它等于把时间维作废。故豁免：等待状态一律允许扩展，
        % 且不参与 (g,k) 支配记录；它派生出的运动后继仍照常受支配剪枝约束。
        isWait = (double(pact(li)) == -1);
        if ~isWait && (gk > gm + 1e-9 || (gk > gm - 1e-9 && k >= km))
            if opt.verbose, fprintf('[astar_t] DOMINATED li=%d g=%.6g k=%d (gm=%.6g km=%d)\n', li, gk, k, gm, km); end
            continue;
        end
        if ~isWait
            if gk < gm - 1e-9
                gmin_ns(ns) = gk; kmin_ns(ns) = k;
            else
                kmin_ns(ns) = min(km, k);
            end
        end
        if fk > gcost(li) + hval(r,c) + 1e-6
            if opt.verbose, fprintf('[astar_t] PRUNE li=%d\n', li); end
            continue;
        end
        done(li) = true; expanded = expanded + 1;
        if opt.verbose && mod(expanded, 200) == 0
            fprintf('[astar_t] exp=%d q=%d g=%.6g wall=%.1fs\n', ...
                    expanded, nq, gk, toc(t_start));
        end
        if opt.max_wall > 0 && toc(t_start) > opt.max_wall
            if opt.verbose, fprintf('[astar_t] TIMEOUT wall=%.1fs exp=%d\n', toc(t_start), expanded); end
            res = fail_res();
            res.fallback = false; res.success = false;
            res.expanded = expanded; res.degraded = n_deg; res.nwait = n_wait;
            res.timeout = true;
            return;
        end
        if expanded > opt.max_expand
            if opt.verbose, fprintf('[astar_t] BREAK max_expand=%d\n', opt.max_expand); end
            break;
        end

        xc = double(posx(li)); yc = double(posy(li));
        if ~isfinite(xc) || ~isfinite(yc), continue; end
        tc = tk - t_off;                      % 本车相对时间基准的累计时刻

        % ============ 动作一：原地等待（事件驱动） ============
        % 等待只在该格当前被判为禁入时生成，且一次直接跨到该格「最早可进入」的
        % 时刻（连续重叠的窗口一并跨过）。这样每个 (r,c,θ) 上出现的 k 取值个数
        % 只与"被挡次数"同阶，而不是与时间片总数同阶 —— 这是时空状态数可控的关键；
        % 逐步等待（每次只推进 dt）会让状态数放大百倍以上，不可用。
        if ~isempty(opt.ban) && ~isWait
            [rB, cB] = rc_of(xc, yc, d, NR, NC);
            % 停车不产生行驶能耗，故等待代价仅取极小正数 wait_eps（默认 1e-3 J，
            % 相对全程 1e6 J 量级可忽略），否则 g 不增会使等价状态无限重复入队。
            tRel = ban_free_after(opt.ban, rB, cB, NR, tc);
            % 等待必须真正跨到下一个时间片（kw > k）。
            % 若禁入窗在「当前片之内」就闭合（例：dt=2.0、窗 [0,0.2] → tRel=0.200001），
            % 则 round(tRel/dt)+1 恰等于当前片 k：新状态与当前状态同格同片，
            % gw = gk + wait_eps 不可能优于 gcost(li)，该等待动作被静默丢弃。
            % 后果是车辆无法表达「在被禁格（尤其是起点）延迟到下一片再出发」——
            % 这正是同起点车队实例下低层只扩展 1 个状态、直接走几何兜底、
            % CBS/ICBS 在 N>=4 全部失败的直接原因。此处「至少推迟一整片」的粒度
            % 与 th_astar_st 的 first_free_time（按 dt 步长试探最早可行出发时刻）同口径。
            kw   = max(1, min(NK, round(tRel/dt) + 1));
            if kw <= k
                kw   = min(NK, k + 1);
                tRel = (kw - 1) * dt;
            end
            gw   = gk + opt.wait_eps;
            liw  = r + (c-1)*NR + (hh-1)*NR*NC + (kw-1)*NS;
            if tRel > tc + 1e-9 && gw < gcost(liw) - 1e-9
                gcost(liw) = gw;
                par(liw) = int32(li);  pact(liw) = int16(-1); pph(liw) = int16(hh);
                posx(liw) = single(xc); posy(liw) = single(yc);
                if nq >= cap
                    cap = cap * 2;
                    oL(cap,1) = 0; oF(cap,1) = 0; oG(cap,1) = 0; oT(cap,1) = 0;
                end
                nq = nq + 1;
                oL(nq) = liw; oG(nq) = gw; oF(nq) = gw + hval(r,c); oT(nq) = tRel;
            end
        end

        % ============ 动作二：本航向下的全部运动基元 ============
        [cost, ok, nr, nc, nh, deg, use_i, pex, pey, Tper] = ...
            eval_heading_t(cfg, map, prims{hh}, xc, yc, S, d, NR, NC, na, opt, Bh, hh, dt);
        n_deg = n_deg + sum(deg(ok));
        if ~isempty(opt.ban)
            % 与 th_astar.m:108 完全同一实现、同一语义（逐占用采样点比对窗口）
            ok = th_ban_filter(cfg, map, opt.ban, prims{hh}, use_i, ok, xc, yc, tc);
        end
        idx = find(ok);
        for ii = 1:numel(idx)
            i2 = idx(ii);
            tarr = tc + Tper(i2);                      % 到达时刻（相对基准）
            ka = max(1, min(NK, round(tarr/dt) + 1));
            lia = nr(i2) + (nc(i2)-1)*NR + (nh(i2)-1)*NR*NC + (ka-1)*NS;
            ng = gk + cost(i2);
            if ng < gcost(lia) - 1e-9
                gcost(lia) = ng;
                par(lia) = int32(li); pact(lia) = int16(use_i(i2)); pph(lia) = int16(hh);
                posx(lia) = single(pex(i2)); posy(lia) = single(pey(i2));
                if nq >= cap
                    cap = cap * 2;
                    oL(cap,1) = 0; oF(cap,1) = 0; oG(cap,1) = 0; oT(cap,1) = 0;
                end
                nq = nq + 1;
                oL(nq) = lia; oG(nq) = ng; oF(nq) = ng + hval(nr(i2), nc(i2)); oT(nq) = tarr;
            end
        end
    end

    if ~found
        [xy, okf] = bfs_path(map.obstacle, start_rc, goal_rc, d);
        res = fail_res();
        res.fallback = true; res.success = okf; res.xy = xy;
        res.expanded = expanded; res.degraded = n_deg; res.nwait = n_wait;
        return;
    end

    % ---- 回溯：收集 (r,c,h,k,动作) ----
    chain = zeros(0,5);
    li = glin; guard = 0;
    while li ~= lin0 && guard < Ntot
        guard = guard + 1;
        tmp = li - 1;
        rr = mod(tmp, NR) + 1; tmp = floor(tmp / NR);
        cc = mod(tmp, NC) + 1; tmp = floor(tmp / NC);
        hh2 = mod(tmp, na) + 1; kk2 = floor(tmp / na) + 1;
        act = double(pact(li)); ph = double(pph(li));
        chain = [rr cc hh2 act ph; chain]; %#ok<AGROW>
        li = double(par(li));
        if li == 0, break; end
    end

    % ---- 展开为几何/速度/加速度/时刻序列 ----
    xy = [x0 y0]; vv = []; at = []; ttv = []; E_tot = 0; E_phys = 0; eta_max = 0; T_tot = 0;
    for i = 1:size(chain,1)
        act = chain(i,4); hp = chain(i,5);
        if act < 0
            % 等待片：位置不变，追加一个重复点
            if isempty(xy), px = x0; py = y0; else, px = xy(end,1); py = xy(end,2); end
            xy = [xy; px py]; %#ok<AGROW>
            if isempty(vv), vv = 0; end
            vv = [vv; 0]; %#ok<AGROW>
            if isempty(at), at = 0; end
            at = [at; 0]; %#ok<AGROW>
            ttv = [ttv; T_tot + dt]; %#ok<AGROW>
            T_tot = T_tot + dt; n_wait = n_wait + 1;
            continue;
        end
        if act == 0, continue; end       % 起点项
        p  = prims{hp}(act);
        if isempty(xy), px = x0; py = y0; else, px = xy(end,1); py = xy(end,2); end
        [Et, io] = th_cost(cfg, map, p, px, py, S);
        xy = [xy; p.traj(:,1:2) + [px py]]; %#ok<AGROW>
        if isempty(vv), vv = p.v; end
        vv = [vv; repmat(p.v, size(p.traj,1), 1)]; %#ok<AGROW>
        if isempty(at), at = abs(p.v * p.omega); end
        at = [at; repmat(abs(p.v * p.omega), size(p.traj,1), 1)]; %#ok<AGROW>
        E_tot = E_tot + Et; E_phys = E_phys + io.E_phys; eta_max = max(eta_max, io.eta_max);
        ttv = [ttv; T_tot + linspace(0, p.T, size(p.traj,1))']; %#ok<AGROW>
        T_tot = T_tot + p.T;
    end

    res = struct('xy', xy, 'vtrace', vv, 'atrace', at, 'ttrace', [0; ttv], ...
                 'E_total', E_tot, 'E_phys', E_phys, 'eta_max', eta_max, 'T_total', T_tot, ...
                 'expanded', expanded, 'degraded', n_deg, 'fallback', false, ...
                 'success', true, 'nprim', size(chain,1), 'nwait', n_wait);
end

% ================= 单航向下全部基元的批量代价与可行性（含到达时刻） =================
function [cost, ok, nr, nc, nh, deg, use_i, pex, pey, Tper] = ...
        eval_heading_t(cfg, map, plist, x0, y0, S, d, NR, NC, na, opt, Bh, hh, dt)
    n = numel(plist);
    cost = inf(n,1); ok = false(n,1); deg = false(n,1);
    nr = zeros(n,1); nc = zeros(n,1); nh = zeros(n,1);
    use_i = zeros(n,1); pex = zeros(n,1); pey = zeros(n,1); Tper = zeros(n,1);
    visited = false(n,1);
    UB = []; FB = [];
    if ~isempty(Bh) && hh <= numel(Bh) && ~isempty(Bh{hh})
        Rb = th_cost_batch(cfg, map, Bh{hh}, x0, y0, S, opt.cost_mode);
        if numel(Rb.E) == n          % 长度不符时退回逐个判定，避免索引越界
            UB = Rb.E;
            if opt.safety, FB = Rb.feasible; else, FB = ~Rb.bad; end
            if ~opt.degrade
                for qq = 1:numel(plist)
                    if plist(qq).speed_scale < 0.9, FB(qq) = false; end
                end
            end
        end
    end
    for ii = 1:n
        if visited(ii), continue; end
        p = plist(ii);
        twin = 0;
        for jj = ii+1:n
            if abs(plist(jj).L - p.L) < 1e-9 && abs(plist(jj).dtheta - p.dtheta) < 1e-9 && ...
               plist(jj).speed_scale < p.speed_scale - 1e-9
                twin = jj; break;
            end
        end
        if ~isempty(FB)
            if FB(ii)
                k_use = ii; was_deg = false; Et = UB(ii);
            elseif twin > 0 && opt.safety && opt.degrade && FB(twin)
                k_use = twin; was_deg = true; Et = UB(twin);
            else
                k_use = 0;
            end
        else
            [k_use, was_deg, Et] = pick_feasible(cfg, map, plist, ii, twin, x0, y0, S, opt);
        end
        if k_use == 0, continue; end
        visited(k_use) = true;
        pu = plist(k_use);
        pe = pu.pose_end;
        ex = pe(1) + x0; ey = pe(2) + y0;
        r2 = round(ey/d); c2 = round(ex/d);
        h2 = mod(round(pe(3)/(pi/4)), na) + 1;
        if r2 < 1 || r2 > NR || c2 < 1 || c2 > NC, continue; end
        if isempty(FB) && cells_blocked(map, pu, x0, y0), continue; end
        ok(ii) = true; cost(ii) = Et; nr(ii) = r2; nc(ii) = c2; nh(ii) = h2;
        deg(ii) = was_deg; use_i(ii) = k_use; pex(ii) = ex; pey(ii) = ey;
        Tper(ii) = pu.T;                       % 该基元耗时（推进几个时间片由调用方折算）
    end
end

function [k_use, was_deg, Et_use] = pick_feasible(cfg, map, plist, i_norm, i_half, x0, y0, S, opt)
    k_use = 0; was_deg = false; Et_use = inf;
    if ~cells_blocked(map, plist(i_norm), x0, y0)
        [Et, ok] = cost_of(cfg, map, plist(i_norm), x0, y0, S, opt);
        if ok, k_use = i_norm; Et_use = Et; return; end
    end
    if i_half > 0 && opt.safety
        if ~cells_blocked(map, plist(i_half), x0, y0)
            [Et2, ok2] = cost_of(cfg, map, plist(i_half), x0, y0, S, opt);
            if ok2, k_use = i_half; was_deg = true; Et_use = Et2; return; end
        end
    end
end

function [E, ok] = cost_of(cfg, map, prim, x0, y0, S, opt)
    switch lower(opt.cost_mode)
        case 'geom'
            E = prim.L; ok = true;
        case 'simple'
            g = cfg.agv.g; m = cfg.agv.mass_empty;
            XY = prim.traj(:, 1:2) + [x0, y0];
            ds = [0; sqrt(sum(diff(XY).^2, 2))];
            rc = round(XY / map.d);
            rc(:,1) = min(max(rc(:,1), 1), map.NC);
            rc(:,2) = min(max(rc(:,2), 1), map.NR);
            lin = rc(:,2) + (rc(:,1) - 1) * map.NR;
            th = map.slope_lon(lin); hh = map.elevation(lin);
            E_roll = sum(cfg.agv.mu_roll * m * g * cos(th) / cfg.agv.eta_drive .* ds);
            dh = [0; diff(hh)]; eg = m * g * dh;
            eg(eg < 0) = (1 - cfg.agv.eta_regen) * eg(eg < 0);
            E = E_roll + sum(eg); ok = true;
        otherwise
            [E, io] = th_cost(cfg, map, prim, x0, y0, S);
            if opt.safety, ok = io.feasible; else, ok = true; end
    end
end

function tf = cells_blocked(map, p, x0, y0)
    NR = map.NR; NC = map.NC; ob = map.obstacle; d = map.d;
    rE = round((p.traj(end,2) + y0)/d); cE = round((p.traj(end,1) + x0)/d);
    if rE < 1 || rE > NR || cE < 1 || cE > NC, tf = true; return; end
    if ob(rE, cE), tf = true; return; end
    rr = round((p.traj(:,2) + y0)/d);
    cc = round((p.traj(:,1) + x0)/d);
    if any(rr < 1) || any(rr > NR) || any(cc < 1) || any(cc > NC), tf = true; return; end
    lin = rr + (cc - 1)*NR;
    tf = any(ob(lin));
end

function [r, c] = rc_of(x, y, d, NR, NC)
    r = min(max(round(y/d), 1), NR);
    c = min(max(round(x/d), 1), NC);
end

function tRel = ban_free_after(ban, r, c, NR, t_from)
% 该单元从 t_from 起「最早可进入」的相对时刻；若 t_from 已可用则原样返回。
% 连续重叠的禁入窗口会被一并跨过（最多回溯 64 层，足够覆盖实际约束规模）。
% 字段与 th_ban_prep 的输出一致：ptr(nCell+1) / t1 / t2 / nCell / K；
% 单元线性索引口径与 th_astar / th_prim_occ 一致：lin = r + (c-1)*NR。
    tRel = t_from;
    if isempty(ban) || ~isstruct(ban) || ~isfield(ban, 'ptr'), return; end
    nCell = double(ban.nCell);
    lin = r + (c-1)*NR;
    if lin < 1 || lin > nCell, return; end
    i1 = double(ban.ptr(lin)) + 1; i2 = double(ban.ptr(lin+1));
    if i1 > i2, return; end
    w1 = ban.t1(i1:i2); w2 = ban.t2(i1:i2);
    for it = 1:64
        hit = (tRel >= w1 - 1e-9) & (tRel <= w2 + 1e-9);
        if ~any(hit), break; end
        tRel = max(w2(hit)) + 1e-6;
    end
end

function dist = bfs_field(obstacle, r0, c0)
    [NR, NC] = size(obstacle);
    dist = inf(NR, NC);
    if obstacle(r0,c0), return; end
    dist(r0,c0) = 0; q = [r0 c0]; head = 1;
    nb = [1 0; -1 0; 0 1; 0 -1];
    while head <= size(q,1)
        r = q(head,1); c = q(head,2); head = head + 1;
        for k = 1:4
            r2 = r + nb(k,1); c2 = c + nb(k,2);
            if r2<1||r2>NR||c2<1||c2>NC, continue; end
            if obstacle(r2,c2) || isfinite(dist(r2,c2)), continue; end
            dist(r2,c2) = dist(r,c) + 1; q(end+1,:) = [r2 c2]; %#ok<AGROW>
        end
    end
end

function [xy, ok] = bfs_path(obstacle, s_rc, g_rc, d)
    dist = bfs_field(obstacle, g_rc(1), g_rc(2));
    ok = isfinite(dist(s_rc(1), s_rc(2)));
    xy = [s_rc(2)*d s_rc(1)*d];
    if ~ok, return; end
    r = s_rc(1); c = s_rc(2); guard = 0;
    nb = [1 0; -1 0; 0 1; 0 -1];
    while ~(r == g_rc(1) && c == g_rc(2)) && guard < numel(dist)
        guard = guard + 1; best = dist(r,c); nr = r; nc = c;
        for k = 1:4
            r2 = r + nb(k,1); c2 = c + nb(k,2);
            if r2<1||r2>size(dist,1)||c2<1||c2>size(dist,2), continue; end
            if dist(r2,c2) < best, best = dist(r2,c2); nr = r2; nc = c2; end
        end
        if nr == r && nc == c, break; end
        r = nr; c = nc; xy(end+1,:) = [c*d r*d]; %#ok<AGROW>
    end
end

function res = fail_res()
    res = struct('xy', [], 'vtrace', [], 'atrace', [], 'E_total', NaN, 'eta_max', NaN, ...
                 'T_total', NaN, 'expanded', 0, 'degraded', 0, 'fallback', true, ...
                 'success', false, 'nprim', 0, 'nwait', 0);
end
