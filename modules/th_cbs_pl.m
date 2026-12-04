function res = th_cbs(cfg, map, fleet, opt)
% TH_CBS  小论文提出的算法 ES-CBS 的实现（v1.1，2026-11-14）
%
% ★ 基座说明：低层 = 大论文第 3 章的 ES-A*（th_astar，运动基元 + UTEC 能耗 + TARI/附着
%   判据 + 半速降级）。小论文不改变低层，只在高层加入让行算子与动态优先级。
%
% ★ 与"大论文代码"的唯一实质差别（也是论文 §4.3.3 三步准则的落地）：
%   大论文把让行写成"成功即 continue、原地重入、不分叉"的快捷路径，导致约束树从不展开；
%   本文把让行实现为【与两条改道分支并列的候选子节点】：
%     ① 可行性筛选：制动距离（th_can_yield / th_yield_plan）+ 等待时长 ≤ 任务时限 max_wait
%     ② 代价比较：让行子节点与两条分支子节点同时进 openList，由 f 择优（搜索自己选）
%     ③ 回退：让行不可行或被淘汰时，分支照常存在；都不可行则该冲突无解，节点自然死亡
%
% ★ 目标函数
%   f = g + E_yield + w_T·T_sum + β0·ΔE_ref·ρ(k)
%     g        各车路径 UTEC 之和（含 TARI 惩罚项）
%     E_yield  让行起停动能差之和（th_yield_cost）
%     w_T      时间折算系数（J/s）；w_T=0 退化为纯能耗口径
%     T_sum    Σ 各车行程时间（s）
%     ρ(k)     被约束车的归一化 DPCR 优先级 ∈[0,1]
%     ΔE_ref   满载车一次起停代价（尺度归一，使 β0 无量纲）
%   大论文原式 β0·g·prio(k) 中 β0·g 可达 1e5~1e6 J，比要比较的 E_yield（~6.5e3 J）
%   大两个数量级，实际压死了目标项，故本文改为以 ΔE_ref 为尺度。
%
% 模式
%   'indep' / 'greedy'            基线：无协同 / 优先级顺序贪心
%   'pbs'                         基线：优先级搜索（非 CBS 族）
%   'cbs'                         基线：对称分支（不含等待动作，同大论文口径）
%   'icbs'                        基线：CBS + bypass
%   'escbs'                       本文：CBS + 让行算子 + 优先级偏置
%   'escbs_noyield' / '_nobias'   消融：关让行 / 关偏置
%   'escbs_lowside'               消融：只约束低优先级一侧
%
%   可选 opt.allowYield 把让行开放给任意方法（同基座对齐臂，审计 A1）；
%   默认按模式给定，cbs/icbs 不开——这与大论文口径一致，须在论文中明确说明。
%
% 输出
%   res.success .paths .E_total(目标) .E_phys(物理能量) .E_yield .T_sum .makespan
%       .nodes .n_branch .n_conflict .n_yield(选中) .n_yield_gen(生成) .time .timeout

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'mode') || isempty(opt.mode), opt.mode = 'escbs'; end
    if ~isfield(opt,'max_nodes') || isempty(opt.max_nodes), opt.max_nodes = cfg.cbs.max_nodes; end
    if ~isfield(opt,'max_time')  || isempty(opt.max_time),  opt.max_time  = cfg.cbs.max_time;  end
    if ~isfield(opt,'beta0')     || isempty(opt.beta0),     opt.beta0     = cfg.cbs.beta0;     end
    if ~isfield(opt,'w_T')       || isempty(opt.w_T),       opt.w_T       = cfg.cbs.w_T;       end
    if ~isfield(opt,'max_wait')  || isempty(opt.max_wait),  opt.max_wait  = cfg.cbs.max_wait;  end
    if ~isfield(opt,'max_yield') || isempty(opt.max_yield), opt.max_yield = cfg.cbs.max_yield; end
    if ~isfield(opt,'max_wait_tot') || isempty(opt.max_wait_tot), opt.max_wait_tot = cfg.cbs.max_wait_tot; end
    if ~isfield(opt,'tau_detour') || isempty(opt.tau_detour), opt.tau_detour = cfg.cbs.tau_detour; end

    N = numel(fleet);
    if ~isfield(opt,'t0') || isempty(opt.t0), opt.t0 = zeros(1, N); end
    optL = struct('w_h', cfg.solver.w_h, 'cost_mode', 'utec', 'safety', true, 't0', opt.t0);
    optC = struct('d_safe', cfg.cbs.d_safe, 'd_follow', cfg.cbs.d_follow, ...
                  'dt_lag', cfg.cbs.dt_lag, 'dt', cfg.cbs.dt);

    % ---- 方法开关 ----
    fl = method_flags(opt.mode);
    for f = {'allowYield','useBias','bypass'}
        if isfield(opt, f{1}) && ~isempty(opt.(f{1})), fl.(f{1}) = logical(opt.(f{1})); end
    end
    if isfield(opt,'branch') && ~isempty(opt.branch), fl.branch = opt.branch; end
    opt.fl = fl;

    t0c = tic;
    switch lower(opt.mode)
        case 'indep',  R = run_indep(cfg, map, fleet, optL, optC, N);
        case 'greedy', R = run_greedy(cfg, map, fleet, optL, optC, N, opt.max_time);
        case 'pbs',    R = run_pbs(cfg, map, fleet, optL, optC, N, opt);
        otherwise,     R = run_ct(cfg, map, fleet, opt, optL, optC, N);
    end
    res = R;
    res.mode  = lower(opt.mode);
    res.N     = N;
    res.time  = toc(t0c);
    res.flags = fl;
end

% ==================== 方法开关 ====================
function fl = method_flags(mode)
    fl = struct('allowYield', false, 'useBias', false, 'bypass', false, 'branch', 'symmetric');
    switch lower(mode)
        case {'indep','greedy','pbs','cbs'}
            % 无额外开关
        case 'icbs'
            fl.bypass = true;
        case 'escbs'
            fl.allowYield = true;  fl.useBias = true;
        case 'escbs_noyield'
            fl.useBias = true;
        case 'escbs_nobias'
            fl.allowYield = true;
        case 'escbs_lowside'
            fl.allowYield = true;  fl.useBias = true;  fl.branch = 'lowside';
        otherwise
            error('th_cbs:mode', '未知模式：%s', mode);
    end
end

% ==================== 模式一：逐车独立 ====================
function R = run_indep(cfg, map, fleet, optL, optC, N)
    paths = cell(1,N);
    for i = 1:N
        r = th_astar(cfg, map, fleet(i).src, fleet(i).goal, fleet(i).S, optL);
        if ~usable(r), R = failres(); return; end
        if optL.t0(i) > 0, r = th_hold(r, 0, optL.t0(i)); end
        paths{i} = r;
    end
    [D, ~] = th_conflict(cfg, map, paths, optC);
    R = packres(isempty(D), paths, D, 1, 0, 0, 0, false);
end

% ==================== 模式二：优先级贪心 ====================
function R = run_greedy(cfg, map, fleet, optL, optC, N, maxTime)
    if nargin < 7 || isempty(maxTime), maxTime = cfg.cbs.max_time; end
    tStart = tic;
    [~, Q] = th_priority(cfg, fleet);
    paths = cell(1,N);
    bans  = repmat({struct('cell',{},'t1',{},'t2',{})}, 1, N);
    for q = 1:N
        if toc(tStart) > maxTime
            R = failres(true);  R.nodes = q - 1;  return;
        end
        k = Q(q);
        o = optL;  o.ban = bans{k};  o.t_off = optL.t0(k);
        r = th_astar(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
        if ~usable(r), R = failres(); return; end
        if o.t0(k) > 0, r = th_hold(r, 0, o.t0(k)); end
        paths{k} = r;
        b = th_occ2ban(th_occ(cfg, map, r, cfg.cbs.dt), cfg.cbs.dt, ...
                       cfg.cbs.d_safe / cfg.agv.v_max);
        if ~isempty(b)
            for q2 = q+1:N
                j = Q(q2);
                bans{j} = [bans{j}, b];
            end
        end
    end
    [D, ~] = th_conflict(cfg, map, paths, optC);
    R = packres(isempty(D), paths, D, N, 0, 0, 0, false);
end

% ==================== 模式三：PBS ====================
function R = run_pbs(cfg, map, fleet, optL, optC, N, opt)
    [p0, ~] = th_priority(cfg, fleet);
    [~, ord] = sort(p0, 'descend');
    node = struct('ord', ord, 'f', 0);
    openList = node;  nNodes = 1;  nConf = 0;
    tStart = tic;
    while ~isempty(openList)
        if toc(tStart) > opt.max_time
            R = failres(true);  R.nodes = nNodes;  R.n_conflict = nConf;  return;
        end
        [~, bi] = min([openList.f]);
        cur = openList(bi);  openList(bi) = [];

        paths = cell(1,N);
        bans  = repmat({struct('cell',{},'t1',{},'t2',{})}, 1, N);
        feas = true;
        for q = 1:N
            k = cur.ord(q);
            o = optL;  o.ban = bans{k};  o.t_off = optL.t0(k);
            r = th_astar(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
            if ~usable(r), feas = false; break; end
            if o.t0(k) > 0, r = th_hold(r, 0, o.t0(k)); end
            paths{k} = r;
            b = th_occ2ban(th_occ(cfg, map, r, cfg.cbs.dt), cfg.cbs.dt, ...
                           cfg.cbs.d_safe / cfg.agv.v_max);
            if ~isempty(b)
                for q2 = q+1:N
                    j = cur.ord(q2);
                    bans{j} = [bans{j}, b];
                end
            end
        end
        if ~feas, continue; end
        [D, ~] = th_conflict(cfg, map, paths, optC);
        if isempty(D)
            R = packres(true, paths, D, nNodes, 0, 0, 0, false);
            R.n_conflict = nConf;
            return;
        end
        nConf = nConf + 1;
        dc = D(1);
        if nNodes > opt.max_nodes, R = failres();  R.nodes = nNodes;  return; end
        nNodes = nNodes + 1;
        for q = 1:2
            if q == 1, a = dc.i; b2 = dc.j; else, a = dc.j; b2 = dc.i; end
            ia = find(cur.ord == a, 1);  ib = find(cur.ord == b2, 1);
            if isempty(ia) || isempty(ib) || ia < ib, continue; end
            ord2 = cur.ord;  ord2([ia ib]) = ord2([ib ia]);
            child = struct('ord', ord2, 'f', cur.f + 1);
            openList(end+1) = child; %#ok<AGROW>
        end
    end
    R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;
end

% ==================== 模式四：约束树 ====================
function R = run_ct(cfg, map, fleet, opt, optL, optC, N)
    fl = opt.fl;

    if isfield(opt,'prio') && ~isempty(opt.prio)
        prio = opt.prio(:)';
    else
        [prio, ~] = th_priority(cfg, fleet);
    end
    rho    = norm01(prio);
    dE_ref = th_yield_cost(cfg, max([fleet.S]));
    opt.dE_ref = dE_ref;

    % ---- 根节点 ----
    paths = cell(1,N);
    for i = 1:N
        r = th_astar(cfg, map, fleet(i).src, fleet(i).goal, fleet(i).S, optL);
        if ~usable(r), R = failres(); return; end
        if optL.t0(i) > 0, r = th_hold(r, 0, optL.t0(i)); end
        paths{i} = r;
    end
    emptyBan = struct('cell',{},'t1',{},'t2',{});
    g0 = sumE(paths);  T0 = sumT(paths);
    node = struct('C', {repmat({emptyBan}, 1, N)}, 'paths', {paths}, ...
                  'g', g0, 'E_yield', 0, 'T_sum', T0, ...
                  'f', node_f(g0, 0, T0, 0, opt), ...
                  'yielded', {{}}, 'nYchain', 0, 'fromYield', false, ...
                  'wait', zeros(1,N), 'ncP', 0, ...
                  'pending', false, 'pend', struct('k', 0, 'Cadd', {{}}, 'Cnew', {{}}));

    openList = node;
    nNodes = 1;  nConf = 0;  nYieldSel = 0;  nYieldGen = 0;  nBranchEval = 0;  tPop = 0;
    gYielded = struct('i',{},'j',{},'t',{},'type',{},'lin',{});   % 全局已让行冲突签名
    tStart = tic;

    while ~isempty(openList)
        if toc(tStart) > opt.max_time
            R = failres(true);
            R.nodes = nNodes;  R.n_conflict = nConf;  R.n_yield = nYieldSel;
            R.n_yield_gen = nYieldGen;  R.n_branch = nBranchEval;
            return;
        end
        % ---- 惰性分支：f = inf 的节点只有在没有更优候选时才被材料化 ----
        %   这样"让行优先、改道回退"是搜索的自然结果，而不是写死的规则：
        %   让行子节点带真实 f 参与竞争；分支子节点先挂起，等让行都不行时才付出 A* 代价。
        fin = [openList.f];  fin(~isfinite(fin)) = inf;
        if all(isinf(fin))
            bi = 1;                                  % 只剩挂起节点：取最早入队的
        else
            [~, bi] = min(fin);
        end
        cur = openList(bi);  openList(bi) = [];
        if isfield(opt,'dbg') && opt.dbg && tPop < 40
            fprintf('[dbg pop] #%d f=%.3g pend=%d fromY=%d nOpen=%d nConf=%d\n', ...
                tPop, cur.f, cur.pending, cur.fromYield, numel(openList), nConf);
        end
        tPop = tPop + 1;

        if cur.pending                              % ---- 材料化一个改道分支 ----
            nBranchEval = nBranchEval + 1;
            k = cur.pend.k;  Cadd = cur.pend.Cadd;  Cnew = cur.pend.Cnew;
            o = optL;  o.ban = Cnew{k};  o.t_off = optL.t0(k);
            r2 = th_astar(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
            if ~usable(r2), continue; end
            % ★ 复查：低层是否真的满足了本次新增的禁入约束。
            %   时间窗窄于低层时间片时，低层会返回"原样旧路径"，上层看不到进展，
            %   只能反复展开同一节点（实测会出现同一节点被反复材料化、冲突数不降）。
            if violates_ban(cfg, map, r2, Cadd, optC.dt), continue; end
            if optL.t0(k) > 0, r2 = th_hold(r2, 0, optL.t0(k)); end
            dg = r2.E_total - cur.paths{k}.E_total;
            if fl.bypass && dg <= 1e-9
                cur.C{k} = Cnew{k};
                cur.paths{k} = r2;
                cur.g = sumE(cur.paths);
                cur.T_sum = sumT(cur.paths);
                cur.f = node_f(cur.g, cur.E_yield, cur.T_sum, 0, opt);
                cur.pending = false;
                openList(end+1) = cur; %#ok<AGROW>
                continue;
            end
            paths2 = cur.paths;  paths2{k} = r2;
            cur.paths = paths2;  cur.C = Cnew;
            cur.g = cur.g + dg;
            cur.T_sum = sumT(paths2);
            cur.f = node_f(cur.g, cur.E_yield, cur.T_sum, rho(k), opt);
            cur.pending = false;
            openList(end+1) = cur; %#ok<AGROW>
            continue;
        end

        if cur.fromYield, nYieldSel = nYieldSel + 1; end

        [D, Cc] = th_conflict(cfg, map, cur.paths, optC);
        if isfield(opt,'dbg') && opt.dbg && tPop < 80
            fprintf('[dbg conf] #%d D=%2d parent=%2d d=%+d f=%.3g pend=%d fromY=%d\n', ...
                tPop-1, numel(D), cur.ncP, numel(D)-cur.ncP, cur.f, cur.pending, cur.fromYield);
        end
        if isempty(D)
            R = packres(true, cur.paths, D, nNodes, nYieldSel, nYieldGen, nBranchEval, false);
            R.E_yield = cur.E_yield;  R.T_sum = cur.T_sum;
            R.n_conflict = nConf;
            return;
        end
        nConf = nConf + 1;
        dc = D(1);

        % ---------- 动作①：让行（候选，非快捷路径）----------
        % 允许同一冲突重复让行（不再按签名去重）：签名去重会让"等一次不够"的冲突直接死掉，
        % 每多等一次都受 max_wait 与 max_yield 约束，不会无限循环。
        if fl.allowYield && cur.nYchain < opt.max_yield && ~sig_in_list(gYielded, dc)
            okAny = false;
            for kk = 1:2
                [ych, okY, solved] = make_yield_child(cfg, map, cur, dc, prio, fleet, opt, kk, optC);
                if okY
                    if solved
                        % 让行后冲突已清零：直接作为解返回（首次可行解，不强求最优）
                        nYieldGen = nYieldGen + 1;  nYieldSel = nYieldSel + 1;
                        R = packres(true, ych.paths, [], nNodes, nYieldSel, nYieldGen, nBranchEval, false);
                        R.E_yield = ych.E_yield;  R.T_sum = ych.T_sum;
                        R.n_conflict = nConf;
                        return;
                    end
                    ych.ncP = numel(D);
                    openList(end+1) = ych; %#ok<AGROW>
                    nYieldGen = nYieldGen + 1;
                    okAny = true;
                end
            end
            if okAny, gYielded(end+1) = sig_of(dc); end %#ok<AGROW>
        end

        % ---------- 动作②③：改道（对称分支；挂起、按需材料化）----------
        if nNodes + 2 > opt.max_nodes
            R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;
            R.n_yield = nYieldSel;  R.n_yield_gen = nYieldGen;  R.n_branch = nBranchEval;
            return;
        end
        pairs = {dc.i, Cc.Ci; dc.j, Cc.Cj};
        if strcmpi(fl.branch, 'lowside')
            kLow = dc.i;  if prio(dc.j) < prio(dc.i), kLow = dc.j; end
            if kLow == dc.i, pairs = pairs(1,:); else, pairs = pairs(2,:); end
        end
        for q = 1:size(pairs,1)
            k    = pairs{q,1};
            Cadd = pairs{q,2};
            if isempty(Cadd), continue; end
            nNodes = nNodes + 1;

            Cnew = cur.C;  Cnew{k} = [Cnew{k}, Cadd];
            child = cur;
            child.C       = Cnew;
            % 改道分支的 f 用【估计值】参与排序（不是 inf）：
            %   f_est = 父 f + w_T·τ_detour + ΔE_ref
            % 否则它永远排在让行后面，搜索只会无限让行、从不算改道的账。
            child.f       = cur.f + opt.w_T * opt.tau_detour + opt.dE_ref;
            child.pending = true;
            child.fromYield = false;
            child.ncP     = numel(D);
            child.pend    = struct('k', k, 'Cadd', {Cadd}, 'Cnew', {Cnew});
            openList(end+1) = child; %#ok<AGROW>
        end
    end
    R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;
    R.n_yield = nYieldSel;  R.n_yield_gen = nYieldGen;  R.n_branch = nBranchEval;
end

% ==================== 让行子节点 ====================
function [child, ok, solved] = make_yield_child(cfg, map, cur, dc, prio, fleet, opt, side, optC)
% side=1：让低优先级一方等；side=2：让高优先级一方等（两边都作为候选，由 f 择优）
% solved：让行后冲突已清零（可直接作为解返回）
    child = cur;  ok = false;  solved = false;
    if nargin < 8 || isempty(side), side = 1; end

    kLow = dc.i;  kHigh = dc.j;
    if prio(dc.j) < prio(dc.i), kLow = dc.j;  kHigh = dc.i; end
    if side == 1, kY = kLow; else, kY = kHigh; end

    occY = th_occ(cfg, map, cur.paths{kY},      cfg.cbs.dt);
    occO = th_occ(cfg, map, cur.paths{other(kY,dc)}, cfg.cbs.dt);
    % ★ 用 4 参数口径（不传冲突时刻）：实测同一冲突下 5 参数给出更短的等待
    %   （2.10 s vs 2.90 s），在连续距离判据（d_safe = 3 m）下不足以错开，
    %   会让同一冲突反复出现。论文口径取保守值。
    [tStop, dtHold] = th_yield_delay(cfg, occY, occO, dc.lin);
    % ★ 对穿/擦肩冲突：只错开"对方占用该格"的时间不够。
    %   edge（交换）冲突实测要等 26~53 s 才能清干净（D_after=0），
    %   vertex 冲突同样是"隔壁格再相遇"的滑移链（D_after 恒为 1）。
    %   统一改为按【共用单元段】计算：等到对方离开全部共用单元之后再走，
    %   与 th_yield_delay 的单元口径取较大者。等待代价由 f 里的 w_T·T 定价，
    %   不会因为"等得久"就无脑选它。
    cY = unique(occY.lin(isfinite(occY.lin)));
    cO = unique(occO.lin(isfinite(occO.lin)));
    common = intersect(cY, cO);
    if ~isempty(common)
        tOut = max(occO.t(ismember(occO.lin, common)));
        kY0  = find(ismember(occY.lin, common), 1);
        if ~isempty(kY0)
            dtSeg = (tOut - occY.t(kY0)) + cfg.cbs.dt_lag;
            if dtSeg > dtHold
                dtHold = dtSeg;  tStop = max(0, occY.t(kY0) - dtSeg);
            end
        end
    end
    if dtHold <= 0, return; end
    [t2, dt2, ~] = th_yield_plan(cfg, occY, tStop, dtHold, dc.t);
    if dt2 <= 0, return; end
    if dt2 > opt.max_wait, return; end       % 单次让行 ≤ 任务时限（论文 §4.3.3 第一步）
    % ★ 累计让行上限：每台车的累计停等不得超过作业节拍允许的时间。
    %   没有这条闸门时，让行会一路"追着冲突跑"（实测 1200+ 次仍不收敛，
    %   因为让行只平移时间、永远产生新的相遇），约束树永远轮不到改道分支。
    if cur.wait(kY) + dt2 > opt.max_wait_tot, return; end

    % ★ 让行后必须【真的把这个冲突消掉】，否则只是一次无效等待：
    %   实测同一条冲突反复出现（D=1 → 让行 → D=1，Δ=0），每次只错开 2 s，
    %   被连续距离判据（d_safe=3 m）判为没让开。这里按 2 倍递增试等待时长，
    %   直到该冲突签名消失；都不行就判让行无解，交给改道分支。
    dtTry = dt2;  accepted = false;
    while dtTry <= opt.max_wait + 1e-9
        if cur.wait(kY) + dtTry > opt.max_wait_tot, break; end
        pathsT = cur.paths;  pathsT{kY} = th_hold(cur.paths{kY}, t2, dtTry);
        [DT, ~] = th_conflict(cfg, map, pathsT, optC);
        if ~conf_still(DT, dc)
            child.paths   = pathsT;
            dt2 = dtTry;  accepted = true;
            break;
        end
        dtTry = dtTry * 2;
    end
    if ~accepted, ok = false; return; end
    if isempty(DT), solved = true; else, solved = (numel(DT) == 0); end
    if isfield(opt,'dbg') && opt.dbg
        fprintf('[dbg yl] %s lin=%d t=%.1f | kY=%d | tStop=%.2f dtHold=%.2f | 采用 dt2=%.2f | D_after=%d\n', ...
            dc.type, dc.lin, dc.t, kY, tStop, dtHold, dt2, numel(DT));
    end

    child.E_yield = cur.E_yield + th_yield_cost(cfg, fleet(kY).S);
    child.g       = sumE(child.paths);
    child.T_sum   = sumT(child.paths);
    child.f       = node_f(child.g, child.E_yield, child.T_sum, 0, opt);
    child.yielded = [cur.yielded, {sig_of(dc)}];
    child.nYchain = cur.nYchain + 1;
    child.fromYield = true;
    child.wait = cur.wait;  child.wait(kY) = cur.wait(kY) + dt2;
    ok = true;
end

function tf = conf_still(D, dc)
% 指定签名（i/j/type/lin）的冲突是否仍存在于 D 中
    tf = false;
    for m = 1:numel(D)
        if D(m).i == dc.i && D(m).j == dc.j && strcmp(D(m).type, dc.type) && D(m).lin == dc.lin
            tf = true; return;
        end
    end
end

function k2 = other(k, dc)
    if k == dc.i, k2 = dc.j; else, k2 = dc.i; end
end

% ==================== 目标函数 ====================
function f = node_f(g, E_yield, T_sum, rho_k, opt)
    f = g + E_yield + opt.w_T * T_sum + opt.beta0 * opt.dE_ref * rho_k;
end

% ==================== 工具 ====================
function E = sumE(paths)
    E = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'E_total') && ~isnan(paths{i}.E_total)
            E = E + paths{i}.E_total;
        end
    end
end

function E = sumEphys(paths)
    E = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'E_phys') && ~isnan(paths{i}.E_phys)
            E = E + paths{i}.E_phys;
        end
    end
end

function T = sumT(paths)
    T = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'T_total') && ~isnan(paths{i}.T_total)
            T = T + paths{i}.T_total;
        end
    end
end

function r = norm01(x)
    lo = min(x);  hi = max(x);
    if hi - lo < 1e-12, r = zeros(size(x)); return; end
    r = (x - lo) / (hi - lo);
end

function tf = violates_ban(cfg, map, r, ban, dt)
% 复查低层解是否满足本次新增的禁入约束（口径与 th_conflict 自洽）
    tf = false;
    if isempty(ban) || ~isstruct(ban), return; end
    if ~isstruct(r) || ~isfield(r,'success') || ~r.success, return; end
    if ~isfield(r,'ttrace') || isempty(r.ttrace), return; end
    occ = th_occ(cfg, map, r, dt);
    if isempty(occ.t), return; end
    for m = 1:numel(ban)
        b = ban(m);
        if ~isfield(b,'cell') || isempty(b.cell), continue; end
        hit = (occ.lin == double(b.cell)) & (occ.t >= b.t1 - 1e-9) & (occ.t <= b.t2 + 1e-9);
        if any(hit(:)), tf = true; return; end
    end
end

function tf = sig_in_list(list, c)
% 全局已让行签名查重（同一冲突签名在整个求解中最多让行一次）
    tf = false;
    for m = 1:numel(list)
        if list(m).i == c.i && list(m).j == c.j && ...
           strcmp(list(m).type, c.type) && list(m).lin == c.lin
            tf = true; return;
        end
    end
end

function s = sig_of(c)
    s = struct('i', c.i, 'j', c.j, 't', c.t, 'type', c.type, 'lin', c.lin);
end

function tf = sig_in(list, c)
    tf = false;
    for m = 1:numel(list)
        if list{m}.i == c.i && list{m}.j == c.j && ...
           strcmp(list{m}.type, c.type) && list{m}.lin == c.lin
            tf = true; return;
        end
    end
end

function R = packres(success, paths, D, nodes, nYield, nYieldGen, nBranch, isTimeout)
    E  = sumE(paths);  Ep = sumEphys(paths);  T = sumT(paths);
    mk = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'ttrace') && ~isempty(paths{i}.ttrace)
            mk = max(mk, paths{i}.ttrace(end));
        end
    end
    R = struct('success', success, 'paths', {paths}, ...
               'E_total', E, 'E_phys', Ep, 'E_yield', 0, ...
               'T_sum', T, 'makespan', mk, ...
               'nodes', nodes, 'n_branch', nBranch, 'n_conflict', numel(D), ...
               'n_yield', nYield, 'n_yield_gen', nYieldGen, ...
               'timeout', isTimeout);
end

function R = failres(isTimeout)
    if nargin < 1, isTimeout = false; end
    R = struct('success', false, 'paths', {{}}, 'E_total', inf, 'E_phys', inf, ...
               'E_yield', inf, 'T_sum', inf, 'makespan', inf, ...
               'nodes', 0, 'n_branch', 0, 'n_conflict', 0, ...
               'n_yield', 0, 'n_yield_gen', 0, 'timeout', isTimeout);
end

function tf = usable(r)
    tf = isfield(r,'success') && r.success && isfield(r,'E_total') && ~isnan(r.E_total);
end
