function res = th_cbs_st_bypass(cfg, map, fleet, opt)
% TH_CBS_ST_PRIOFIX  车队协同路径规划（时空基座版）—— 【优先级来源可切换】实验臂
%
% ★★ 本文件是 th_cbs_st_dir.m 的【纯副本】，唯一改动：
%      优先级来源由写死的 th_priority(DPCR) 改为按 opt.prioMode 分派：
%        'dpcr'   （缺省）= 现行为：th_priority(cfg,fleet) 的 DPCR 归一化优先级
%        'fixed'  = 固定优先级：AGV 编号升序排队，p(k) = (N-k)/(N-1)，在 [0,1] 上均匀
%        'random' = 随机优先级：rng(opt.prioSeed) 下随机置换，档位仍为 [0,1] 均匀
%    th_priority.m / th_cbs_st_dir.m / th_conflict_dir.m / th_astar_grid_exact.m
%    一律未改；d_cross 仍由调用方运行时注入 cfg.cbs.d_cross。
%    自检口径：prioMode='dpcr' 时与 th_cbs_st_dir 逐位相同（成功位 / E_phys / nodes 全同）。
%
% ★★ 本文件是 th_cbs_st_exact.m 的【纯副本】，唯一改动：
%      冲突检测 th_conflict  ->  th_conflict_dir（方向感知：非平行几何用 d_cross = 9.0 m）。
%    其余（低层 th_astar_grid_exact / 约束树 / DPCR 优先级 / 让行 / ECBS focal /
%    预算口径）逐字未动；th_cbs_st_exact.m 与 th_conflict.m 均未修改。
%    d_cross 由调用方在运行时注入 cfg.cbs.d_cross，本文件不写死、也不读 th_config.m。
%
% ---- 以下为原文件头注（保留，便于逐项对照口径）----
%   低层：th_astar_grid  ->  th_astar_grid_exact（去掉 max(es,0) 截断的精确最短路）。
%
%   与 th_cbs.m 的关系：高层结构（五方法 / 约束树 / DPCR 优先级 / 排序键）完全一致，
%   **只换一样东西**：
%     低层  : th_astar（路径级 ES-A*，不能等待）
%          → th_astar_t_dm（时空 A*，状态 (r,c,theta,k) + 原地等待，同一 UTEC 代价）
%
%   ★ 2026-10-19 修复（口径回归）：早期版本曾把排序键由「车队总 UTEC」改成
%     「车队总到达时刻 SOC = sum T_total_i」，属换基座时夹带的目标替换，与第 4 章
%     式(4-19) f(N')=g(N')+β·Σp_k 不一致（g 即车队总 UTEC，定义 4.7），已改回。
%     两种目标在本问题上的差别是实质性的：让行只平移时刻、不改变路径与能耗，
%     故在 UTEC 目标下其代价≈0；而在时间目标下让行要付出全部等待时长，
%     正好抹掉 ES-CBS 的唯一优势。
%
%   为什么要换（供论文表述用）：
%     路径级低层对 CBS 系列等于被剥掉了最经典的消解手段 —— 时空禁入约束
%     只能逼车绕行，车辆无法「在冲突点前等一下再走」。于是原 §4.5.2/§4.5.3
%     里五种方法实际比的是「有没有让行」，而不是「谁的分支策略更好」。
%     换成时空低层后，五种方法都具备等待能力，差异只剩高层消解策略本身。
%
%   本文件为【新增文件】，不改动 th_cbs.m —— 后者保留为路径级基座的对照臂。
%
%   五种方法模式：
%     'indep'   逐车独立规划：各车直接取单车最早到达路径，不消解冲突（基线）
%     'greedy'  优先级贪心：按 DPCR 优先级依次规划，后车整体避让前车时空占用，不回溯
%     'cbs'     经典 CBS：对称分支，排序键 = 车队总到达时刻
%     'icbs'    ICBS：经典 CBS + bypass（加约束后代价不增则吸收约束、不分支）
%     'escbs'   本文：DPCR 非对称分支 + 让行算子（与分支候选同尺竞价）
%
%   关于让行：时空低层已自带等待，故本文件中让行的语义是【高层主动指定一次的
%   时间平移】——它与「对冲突双方各加一条空间约束」并列作为候选入 openList，
%   由统一排序键选择，不再是一条抢先锁死的快捷路径。让行的代价天然是时间：
%   等待 dt2 秒即令该车到达时刻后移 dt2 秒。
%
% 输入
%   cfg, map
%   fleet  1xN 结构体数组：.src [r c]、.goal [r c]、.S 载荷
%   opt    .mode（默认 'escbs'）、.max_nodes、.max_time（s）、.beta0
%          .t0（各车出发时刻 s）、.dt_st（等待步长 s，默认 1.0）、.max_wait（单次最大等待 s）
%
% 输出
%   res.success / .paths / .E_total / .T_total / .nodes / .n_conflict
%   / .n_yield / .timeout / .time / .mode / .N

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'mode'),      opt.mode      = 'escbs'; end
    if ~isfield(opt,'max_nodes'), opt.max_nodes = cfg.cbs.max_nodes; end
    if ~isfield(opt,'max_time'),  opt.max_time  = cfg.cbs.max_time;  end
    if ~isfield(opt,'beta0'),     opt.beta0     = cfg.cbs.beta0; end
    if ~isfield(opt,'dt_st')    || isempty(opt.dt_st),    opt.dt_st    = 2.0; end
    if ~isfield(opt,'max_wait') || isempty(opt.max_wait), opt.max_wait = 600; end
    if ~isfield(opt,'t_horizon')|| isempty(opt.t_horizon),opt.t_horizon= 300; end
    if ~isfield(opt,'max_wall') || isempty(opt.max_wall), opt.max_wall = 120; end
    if ~isfield(opt,'w_h')      || isempty(opt.w_h),      opt.w_h      = cfg.solver.w_h; end
    if ~isfield(opt,'w_T')      || isempty(opt.w_T),      opt.w_T      = cfg.cbs.w_T; end
    if ~isfield(opt,'same_cost')|| isempty(opt.same_cost),opt.same_cost= true; end

    N = numel(fleet);
    if ~isfield(opt,'t0') || isempty(opt.t0), opt.t0 = zeros(1, N); end
    optL = struct('safety', true, 'degrade', true, 'verbose', false, ...
                  'dt', opt.dt_st, 'max_wait', opt.max_wait, ...
                  't_horizon', opt.t_horizon, 'max_wall', opt.max_wall, 'w_h', opt.w_h, ...
                  'useES', strcmpi(opt.mode,'escbs'), ...
                  'same_cost', getfield_def(opt, 'same_cost', true), ...
                  'method', getfield_def(opt, 'low', 'grid'), ...
                  'dbg', (isfield(opt,'dbg') && opt.dbg));
    optC = struct('d_safe', cfg.cbs.d_safe, 'd_follow', cfg.cbs.d_follow, ...
                  'dt_lag', cfg.cbs.dt_lag, 'dt', cfg.cbs.dt, 'dt_st', opt.dt_st);

    t0c = tic;
    switch lower(opt.mode)
        case 'indep',  R = run_indep(cfg, map, fleet, optL, optC, N, opt.t0);
        case 'greedy', R = run_greedy(cfg, map, fleet, optL, optC, N, opt.max_time, opt.t0);
        case 'pbs',    R = run_pbs(cfg, map, fleet, optL, optC, N, opt);
        otherwise,     R = run_ct(cfg, map, fleet, opt, optL, optC, N);
    end
    res = R;
    res.mode = lower(opt.mode);
    res.N    = N;
    res.time = toc(t0c);
end

% ==================== 低层统一入口（按方法分派口径）====================
function r = low(cfg, map, src, goal, S, o)
    % ★ 2026-10-25：支持纯网格低层（标准臂）。ES-CBS 的高层机制可原样跑在网格上，
    %   从而与 CBS/ICBS/PBS 在同一低层口径下比较（差异只剩高层策略）。
    if isfield(o,'method') && strcmpi(o.method,'grid')
        bn = struct('cell',{},'t1',{},'t2',{});
        if isfield(o,'ban') && ~isempty(o.ban), bn = o.ban; end
        tOff = 0; if isfield(o,'t_off') && ~isempty(o.t_off), tOff = o.t_off; end
        dtg = 1.0; if isfield(o,'dt') && ~isempty(o.dt), dtg = o.dt; end
        cmG = 'energy'; if isfield(o,'cost_mode') && ~isempty(o.cost_mode), cmG = o.cost_mode; end
        lmG = cfg.solver.lam_E; if isfield(o,'lam') && ~isempty(o.lam), lmG = o.lam; end
        og = struct('ban', bn, 't_off', tOff, 'wait_step', dtg, ...
                    'cost_mode', cmG, 'lam', lmG, ...
                    'max_expand', 200000, 'max_wall', 60, 't_horizon', 600, ...
                    'ban_margin', dtg);
        r = th_astar_grid_exact(cfg, map, src, goal, S, og);
        return;
    end
    % ★ 2026-11-12（小论文版，对应 R2 / R3 / R7 的「同代价基线」要求）
    %   默认【全部方法共用同一低层代价口径】：UTEC 能耗 + TARI/附着安全判据 + 半速降级。
    %   差异只剩高层协同策略本身 —— 这正是审稿人要求的可比性。
    %   置 opt.same_cost = false 才退回旧的不公平口径（基线用几何代价），仅用于复现旧数据。
    sameCost = true;
    if isfield(o,'same_cost') && ~isempty(o.same_cost), sameCost = logical(o.same_cost); end
    if sameCost
        cm = 'utec';   sf = true;    dg = true;
    elseif isfield(o,'useES') && o.useES
        cm = 'utec';   sf = true;    dg = true;
    else
        cm = 'geom';   sf = false;   dg = false;
    end
    o2 = struct('w_h', o.w_h, 'cost_mode', cm, ...
                'safety', sf, 'degrade', dg, 'verbose', o.verbose, ...
                'max_expand', cfg.solver.max_expand, 'dt', o.dt, ...
                't_horizon', o.t_horizon, 'wait_max', 20, ...
                't_off', o.t_off, 'max_wall', o.max_wall);
    if isfield(o, 'ban') && ~isempty(o.ban), o2.ban = o.ban; end
    r = th_astar_t_dm(cfg, map, src, goal, S, o2);

    % ★ 统一【报告】口径：基线方法的搜索代价是基元长度（m），必须按同一物理模型
    %   th_path_energy 重算为能耗（J），否则能耗列与 ES-A* 口径（本身即 J）不可比。
    %   搜索口径各用各的原始算法，报告口径统一 —— 两者分开是本设计的关键。
    if (isfield(o,'useES') && ~o.useES) && isfield(r,'success') && r.success             && isfield(r,'xy') && ~isempty(r.xy)
        r.E_total = th_path_energy(cfg, map, r.xy, S);
    end
end

% ==================== 模式一：逐车独立（基线）====================
function R = run_indep(cfg, map, fleet, optL, optC, N, t0)
    paths = cell(1,N);  E = 0;  T = 0;
    for i = 1:N
        o = optL;  o.t_off = t0(i);
        r = low(cfg, map, fleet(i).src, fleet(i).goal, fleet(i).S, o);
        if ~usable(r), R = failres(); return; end
        if t0(i) > 0, r = th_hold(r, 0, t0(i)); end   % 出发间隔 = 起点等待
        paths{i} = r;  E = E + r.E_total;  T = T + r.T_total;
    end
    [D, ~] = th_conflict_dir(cfg, map, paths, optC);
    R = struct('success', isempty(D), 'paths', {paths}, 'E_total', E, ...
               'E_phys', sum_ephys(paths), 'T_total', T, 'makespan', max_T(paths), ...
               'nodes', 1, 'n_branch', 0, 'n_conflict', numel(D), 'n_yield', 0, ...
               'n_yield_gen', 0, 'n_low', 0, 'timeout', false);
end

% ==================== 模式二：优先级贪心（不回溯）====================
function R = run_greedy(cfg, map, fleet, optL, optC, N, maxTime, t0)
    if nargin < 7 || isempty(maxTime), maxTime = cfg.cbs.max_time; end
    tStart = tic;
    [~, Q] = th_priority(cfg, fleet);
    paths = cell(1,N);
    bans  = repmat({struct('cell',{},'t1',{},'t2',{})}, 1, N);
    E = 0;  T = 0;
    for q = 1:N
        if toc(tStart) > maxTime
            R = failres(true);  R.nodes = q - 1;  return;
        end
        k = Q(q);
        o = optL;  o.ban = bans{k};  o.t_off = t0(k);
        r = low(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
        if isfield(optL,'dbg') && optL.dbg
            nw = -1; if isfield(r,'nwait'), nw = r.nwait; end
            tmo = -1; if isfield(r,'timeout'), tmo = r.timeout; end
            fb = -1; if isfield(r,'fallback'), fb = r.fallback; end
            ne = -1; if isfield(r,'expanded'), ne = r.expanded; end
            fprintf('[dbg greedy] q=%d k=%d ok=%d E=%g T=%g exp=%d nwait=%d fb=%d to=%d nban=%d\n', ...
                q, k, r.success, r.E_total, r.T_total, ne, nw, fb, tmo, numel(o.ban));
        end
        if ~usable(r), R = failres(); R.nodes = q - 1; R.dbg_q = q; R.dbg_k = k; return; end
        if t0(k) > 0, r = th_hold(r, 0, t0(k)); end
        paths{k} = r;  E = E + r.E_total;  T = T + r.T_total;
        b = th_occ2ban(th_occ(cfg, map, r, cfg.cbs.dt), cfg.cbs.dt, ...
                       cfg.cbs.d_safe / cfg.agv.v_max);
        if ~isempty(b)
            for q2 = q+1:N
                j = Q(q2);
                bans{j} = [bans{j}, b];
            end
        end
    end
    [D, ~] = th_conflict_dir(cfg, map, paths, optC);
    R = struct('success', isempty(D), 'paths', {paths}, 'E_total', E, ...
               'E_phys', sum_ephys(paths), 'T_total', T, 'makespan', max_T(paths), ...
               'nodes', N, 'n_branch', 0, 'n_conflict', numel(D), 'n_yield', 0, ...
               'n_yield_gen', 0, 'n_low', 0, 'timeout', false);
end

% ==================== 模式三~五：约束树搜索（时间基座）====================
function R = run_ct(cfg, map, fleet, opt, optL, optC, N)
    isE = strcmpi(opt.mode, 'escbs');
    % ★ 2026-11-12（小论文版）：让行与优先级偏置拆成两个可独立开关的消融臂
    useYield = isE;  useBias = isE;
    if isfield(opt,'allowYield') && ~isempty(opt.allowYield), useYield = logical(opt.allowYield); end
    if isfield(opt,'useBias')    && ~isempty(opt.useBias),    useBias    = logical(opt.useBias);    end
    if ~isfield(opt,'w_T') || isempty(opt.w_T), opt.w_T = cfg.cbs.w_T; end
    dE_ref = th_yield_cost(cfg, max([fleet.S]));   % 偏置的参考尺度（满载一次起停代价）
    if ~isfield(opt,'w_sub'), opt.w_sub = 1.2; end   % ECBS focal 宽度
    isI = strcmpi(opt.mode, 'icbs');
    dt  = cfg.cbs.dt;
    t0  = opt.t0;

    % ---- 优先级来源（本文件唯一的实质改动）----
    %   'dpcr'   : 现行为（th_priority 的四要素加权，式 4-9~4-13）
    %   'fixed'  : 固定先验 —— 编号升序排队，与载重/SOC/进度全部脱钩
    %   'random' : 每种子一个随机全序（rng 固定，可复现），档位与 fixed 同为均匀
    prioMode = 'dpcr';
    if isfield(opt,'prioMode') && ~isempty(opt.prioMode), prioMode = lower(char(opt.prioMode)); end
    prio = ones(1,N);
    switch prioMode
        case 'dpcr'
            if isE || useBias, [prio, ~] = th_priority(cfg, fleet); end
        case 'fixed'
            prio = fixed_prio(N);
        case 'random'
            sd = 0;
            if isfield(opt,'prioSeed') && ~isempty(opt.prioSeed), sd = opt.prioSeed; end
            prio = random_prio(N, sd);
        otherwise
            error('th_cbs_st_priofix:prioMode', '未知 prioMode：%s', prioMode);
    end
    if isfield(optL,'dbg') && optL.dbg
        pp = arrayfun(@(v) sprintf('%.4f',v), prio, 'UniformOutput', false);
        fprintf('[dbg prio] N=%d  mode=%s  p = [%s]\n', N, prioMode, strjoin(pp, ' '));
    end

    % ---- 根节点：各车独立最早到达规划（含各车出发时刻）----
    paths = cell(1,N);  E = 0;  T = 0;
    for i = 1:N
        o = optL;  o.t_off = t0(i);
        r = low(cfg, map, fleet(i).src, fleet(i).goal, fleet(i).S, o);
        if ~usable(r), R = failres(); return; end
        if t0(i) > 0, r = th_hold(r, 0, t0(i)); end
        paths{i} = r;  E = E + r.E_total;  T = T + r.T_total;
    end
    emptyBan = struct('cell',{},'t1',{},'t2',{});
    [D0,~] = th_conflict_dir(cfg, map, paths, optC);
    node = struct('C', {repmat({emptyBan}, 1, N)}, 'paths', {paths}, ...
                  'E', E, 'T', T, 'yieldT', 0, 'f', E + opt.w_T*T, 'nc', numel(D0));

    openList = node;
    nNodes = 1;  nConf = 0;  nYield = 0;
    if isfield(optL,'dbg') && optL.dbg && isE
        fprintf('[dbg scale] 根节点 E=%.6f MJ；式(4-19) 偏置 beta0*E=%.6f MJ，占 E 的 %.1f%%\n', ...
            E/1e6, opt.beta0*E/1e6, 100*opt.beta0);
    end
    yielded = struct('i',{},'j',{},'t',{},'type',{},'lin',{});
    nLow = N;
    dbgCnt = 0;                  % 诊断：已处理的冲突轮次计数
    tStart = tic;

    while ~isempty(openList)
        if toc(tStart) > opt.max_time
            R = failres(true);
            R.nodes = nNodes;  R.n_conflict = nConf;  R.n_yield = nYield;  R.n_low = nLow;
            return;
        end
        if isE && numel(openList) > 1
            % ECBS focal：代价 <= w_sub 倍下界的候选内，先按冲突数、再按代价
            fAll = [openList.f];  LB = min(fAll);
            inFocal = find(fAll <= opt.w_sub * LB + 1e-9);
            ncAll = [openList.nc];
            ncF = ncAll(inFocal);  fF = fAll(inFocal);
            cand = find(ncF <= min(ncF));
            [~, k2] = min(fF(cand));
            bi = inFocal(cand(k2));
        else
            [~, bi] = min([openList.f]);
        end
        cur = openList(bi);  openList(bi) = [];

        [D, Cc] = th_conflict_dir(cfg, map, cur.paths, optC);
        if isempty(D)
            R = struct('success', true, 'paths', {cur.paths}, ...
                       'E_total', cur.E, 'E_phys', sum_ephys(cur.paths), ...
                       'T_total', cur.T, 'makespan', max_T(cur.paths), ...
                       'nodes', nNodes, 'n_conflict', nConf, 'n_yield', nYield, ...
                       'n_yield_gen', nYield, 'n_branch', nNodes-1, ...
                       'n_low', nLow, 'timeout', false);
            return;
        end
        nConf = nConf + 1;
        dbgCnt = dbgCnt + 1;
        dc = D(1);
        if isfield(optL,'dbg') && optL.dbg && dbgCnt <= 30
            fprintf('[dbg ct] #%d CONFLICT i=%d j=%d type=%s lin=%d t=%.2f | nOpen=%d | nBan(i)=%d nBan(j)=%d\n', ...
                dbgCnt, dc.i, dc.j, dc.type, dc.lin, dc.t, numel(openList), ...
                numel(cur.C{dc.i}), numel(cur.C{dc.j}));
        end

        % ============================================================
        % 候选一：让行（高层主动指定一次时间平移；与分支候选同尺竞价）
        %   时空低层已自带等待，此处让行的价值在于【保证收敛】：它只改动
        %   低优先级车的时间轨迹、不产生新的空间绕行，因此不会把冲突转移到
        %   别处。它不再是一条抢先锁死的快捷路径，而是 openList 的一个候选。
        % ============================================================
        if useYield && nYield < 50 && ~sig_in(yielded, dc)
            kLow = dc.i;  kHigh = dc.j;
            if prio(dc.j) < prio(dc.i), kLow = dc.j;  kHigh = dc.i; end
            occL = th_occ(cfg, map, cur.paths{kLow},  dt);
            occH = th_occ(cfg, map, cur.paths{kHigh}, dt);
            % ★ 2026-10-19：传入冲突时刻 dc.t —— 让行时长必须按"本次冲突"定位，
            %   否则两个口径都会退化为"首次经过该单元"的历史时刻，算出负值 ⇒ 让行不生成。
            [tStop, dtHold] = th_yield_delay(cfg, occL, occH, dc.lin, dc.t);
            ok = false;
            if dtHold > 0
                [t2, dt2, ok] = th_yield_plan(cfg, occL, tStop, dtHold, dc.t);
            end
            if isfield(optL,'dbg') && optL.dbg && dbgCnt <= 20
                dTy_ = 0; if ok, dTy_ = dt2; end
                fprintf('[dbg yl] #%d %s lin=%d t=%.2f | kLow=car%d(p=%.4f) kHigh=car%d(p=%.4f) | tStop=%.3f dtHold=%.3f ok=%d dt2=%.3f\n', ...
                    dbgCnt, dc.type, dc.lin, dc.t, kLow, prio(kLow), kHigh, prio(kHigh), tStop, dtHold, ok, dTy_);
                if ok
                    fprintf('        fY = E %.4f + b0*E*p %.4f = %.4f MJ   (T +%.2f s)\n', ...
                        cur.E/1e6, opt.beta0*cur.E*prio(kLow)/1e6, ...
                        (cur.E + opt.beta0*cur.E*prio(kLow))/1e6, dTy_);
                end
            end
            if ok
                pathsY = cur.paths;
                pathsY{kLow} = th_hold(pathsY{kLow}, t2, dt2);
                % 让行是纯时间平移：里程与能耗不变，只有该车到达时刻后移 dt2
                dTy = dt2;
                % 排序键按式(4-19) 的能耗口径：f = g + β·Σp_k，g 为车队总 UTEC。
                % 时空低层下等待不产生行驶能耗（见 th_astar_t_dm 头注），故 fY 只含偏置项。
                fY  = cur.E + opt.w_T*(cur.T + dTy) + useBias * opt.beta0 * dE_ref * prio(kLow);
                [Dy,~] = th_conflict_dir(cfg, map, pathsY, optC);
                childY = struct('C', {cur.C}, 'paths', {pathsY}, ...
                    'E', cur.E, 'T', cur.T + dTy, 'yieldT', cur.yieldT + dTy, 'f', fY, 'nc', numel(Dy));
                openList(end+1) = childY; %#ok<AGROW>
                yielded(end+1) = dc; %#ok<AGROW>
                nYield = nYield + 1;
            end
        end

        % ============================================================
        % 候选二/三：对称分裂 —— 对冲突双方各加一条时空禁入约束
        % ============================================================
        nNodes = nNodes + 1;
        if nNodes > opt.max_nodes
            R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;  R.n_yield = nYield;
            return;
        end

        pairs = {dc.i, Cc.Ci; dc.j, Cc.Cj};
        % 消融 C：只约束低优先级一侧（旧稿所谓"非对称分支"的真实含义）
        if isfield(opt,'branch') && strcmpi(opt.branch,'lowside')
            kLow = dc.i;  if prio(dc.j) < prio(dc.i), kLow = dc.j; end
            if kLow == dc.i, pairs = pairs(1,:); else, pairs = pairs(2,:); end
        end
        for q = 1:size(pairs,1)
            k    = pairs{q,1};
            Cadd = pairs{q,2};
            if isempty(Cadd), continue; end        % 跟随冲突对前车无约束

            Cnew = cur.C;  Cnew{k} = [Cnew{k}, Cadd];
            o = optL;  o.ban = Cnew{k};  o.t_off = t0(k);
            r2 = low(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
            nLow = nLow + 1;
            if isfield(optL,'dbg') && optL.dbg
                nw = -1; if isfield(r2,'nwait'), nw = r2.nwait; end
                tmo = 0; if isfield(r2,'timeout'), tmo = r2.timeout; end
                fb = 0; if isfield(r2,'fallback'), fb = r2.fallback; end
                ne = -1; if isfield(r2,'expanded'), ne = r2.expanded; end
                c1 = NaN; c2 = NaN;
                if ~isempty(Cadd), c1 = double(Cadd(1).cell); c2 = double(Cadd(1).t2); end
                fprintf('[dbg ct] q=%d k=%d ok=%d E=%g T=%g exp=%d nwait=%d fb=%d to=%d nCadd=%d cell=%g t2=%g\n', ...
                    q, k, r2.success, r2.E_total, r2.T_total, ne, nw, fb, tmo, numel(Cadd), c1, c2);
            end
            if ~usable(r2), continue; end
            % ★ 2026-10-16 修复：usable() 只查 success 与有限性，不查解是否真满足
            %   本次下发的禁入约束。约束时间窗一旦窄于低层时间片，低层会返回「原样
            %   的旧路径」（实测 car1 加 ban 后 E/T/nwait 与不加 ban 逐位相同），上层
            %   看不到任何进展，只能反复展开同一节点直至跑满时限。此处强制复查，
            %   违反者按【不可用】丢弃 —— 宁可该分支无解使 CBS 如实报失败，也不自欺。
            if violates_ban(cfg, map, r2, Cadd, optC.dt), continue; end
            if t0(k) > 0, r2 = th_hold(r2, 0, t0(k)); end
            T2 = cur.T - cur.paths{k}.T_total + r2.T_total;
            E2 = cur.E - cur.paths{k}.E_total + r2.E_total;

            % ICBS bypass：加约束后代价不增 ⇒ 直接吸收约束，不产生分支
            % ★ 2026-10-25 修复：ICBS 的 bypass 判据应与 CBS 的目标函数同口径。
            %   旧版用 T_total（时间）判定、却用 E（能耗）排序，等于两个目标混用；
            %   文献中 bypass 的含义是"新约束不增加代价 ⇒ 可直接吸收、不必分支"，
            %   代价即本节的排序键 f（车队总 UTEC）。
            if (isI || isE) && r2.E_total <= cur.paths{k}.E_total + 1e-9
                cur.C{k} = Cnew{k};
                cur.paths{k} = r2;
                cur.T = T2;  cur.E = E2;  cur.f = E2 + opt.w_T*T2;
                openList(end+1) = cur; %#ok<AGROW>
                break;
            end

            paths2 = cur.paths;  paths2{k} = r2;
            if useBias
                % 目标：f = E + w_T·T + β0·ΔE_ref·ρ(k)
                %   旧式 β0·cur.E·prio(k) 中 β0·E 可达 1e5~1e6 J，比它要比较的
                %   yield_cost（~6.5e3 J）大两个数量级，等于用偏置压死目标项（审计 §3）。
                f2 = E2 + opt.w_T*T2 + opt.beta0 * dE_ref * prio(k);
            else
                f2 = E2 + opt.w_T*T2;
            end
            if isfield(optL,'dbg') && optL.dbg && dbgCnt <= 20
                fprintf('        [bf] q=%d car%d(p=%.4f) f2 = E2 %.4f + bias %.4f = %.4f MJ\n', ...
                    q, k, prio(k), E2/1e6, (f2-E2)/1e6, f2/1e6);
            end
            [Dc2,~] = th_conflict_dir(cfg, map, paths2, optC);
            child = struct('C', {Cnew}, 'paths', {paths2}, ...
                           'E', E2, 'T', T2, 'yieldT', cur.yieldT, 'f', f2, 'nc', numel(Dc2));
            openList(end+1) = child; %#ok<AGROW>
        end
    end
    R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;  R.n_yield = nYield;  R.n_low = nLow;
end

function v = getfield_def(s, f, d)
    if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

% ==================== 模式：PBS（优先级搜索，非 CBS 族基线）====================
function R = run_pbs(cfg, map, fleet, optL, optC, N, opt)
%   PBS：节点 = 一个全序（谁先走）。节点内按该顺序逐车规划，后车避让前车。
%   冲突 (i,j) 时分支为"i 先于 j"与"j 先于 i"两种全序（调换后仍需与全序一致）。
%   与 CBS 的差别：搜索的是优先级偏序，不是时空约束集合；节点内的失败不回溯到约束层。
    [p0, ~] = th_priority(cfg, fleet);
    [~, ord] = sort(p0, 'descend');
    t0 = opt.t0;
    node = struct('ord', ord, 'f', 0);
    openList = node;  nNodes = 1;  nConf = 0;  nLow = 0;
    tStart = tic;
    while ~isempty(openList)
        if toc(tStart) > opt.max_time
            R = failres(true);  R.nodes = nNodes;  R.n_conflict = nConf;  return;
        end
        [~, bi] = min([openList.f]);
        cur = openList(bi);  openList(bi) = [];

        paths = cell(1,N);
        bans  = repmat({struct('cell',{},'t1',{},'t2',{})}, 1, N);
        E = 0;  T = 0;  feas = true;
        for q = 1:N
            k = cur.ord(q);
            o = optL;  o.ban = bans{k};  o.t_off = t0(k);
            r = low(cfg, map, fleet(k).src, fleet(k).goal, fleet(k).S, o);
            if ~usable(r), feas = false; break; end
            if t0(k) > 0, r = th_hold(r, 0, t0(k)); end
            paths{k} = r;  E = E + r.E_total;  T = T + r.T_total;  nLow = nLow + 1;
            b = th_occ2ban(th_occ(cfg, map, r, cfg.cbs.dt), cfg.cbs.dt, ...
                           cfg.cbs.d_safe / cfg.agv.v_max);
            if ~isempty(b)
                for q2 = q+1:N
                    j = cur.ord(q2);
                    bans{j} = [bans{j}, b];
                end
            end
        end
        if ~feas, continue; end                       % 该全序不可行，节点死亡
        [D, ~] = th_conflict_dir(cfg, map, paths, optC);
        if isempty(D)
            R = struct('success', true, 'paths', {paths}, ...
                       'E_total', E, 'E_phys', sum_ephys(paths), ...
                       'T_total', T, 'makespan', max_T(paths), ...
                       'nodes', nNodes, 'n_conflict', nConf, 'n_yield', 0, ...
                       'n_yield_gen', 0, 'n_branch', nNodes-1, ...
                       'n_low', nLow, 'timeout', false);
            return;
        end
        nConf = nConf + 1;
        dc = D(1);
        if nNodes > opt.max_nodes, R = failres();  R.nodes = nNodes;  return; end
        nNodes = nNodes + 1;
        for q = 1:2
            if q == 1, a = dc.i; b2 = dc.j; else, a = dc.j; b2 = dc.i; end
            ia = find(cur.ord == a, 1);  ib = find(cur.ord == b2, 1);
            if isempty(ia) || isempty(ib) || ia < ib, continue; end   % 该顺序已含于节点
            ord2 = cur.ord;  ord2([ia ib]) = ord2([ib ia]);
            child = struct('ord', ord2, 'f', E + opt.w_T*T);          % 父节点代价作下界
            openList(end+1) = child; %#ok<AGROW>
        end
    end
    R = failres();  R.nodes = nNodes;  R.n_conflict = nConf;
end

% ==================== 辅助：汇总 ====================
function E = sum_ephys(paths)
    E = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'E_phys') && ~isnan(paths{i}.E_phys)
            E = E + paths{i}.E_phys;
        end
    end
end

function mk = max_T(paths)
    mk = 0;
    for i = 1:numel(paths)
        if isstruct(paths{i}) && isfield(paths{i},'ttrace') && ~isempty(paths{i}.ttrace)
            mk = max(mk, paths{i}.ttrace(end));
        end
    end
end

function tf = sig_in(list, c)
% 冲突签名（i/j/type/lin）是否已在"已让行"清单中 —— 同一冲突最多让行一次
    tf = false;
    for m = 1:numel(list)
        if list(m).i == c.i && list(m).j == c.j && ...
           strcmp(list(m).type, c.type) && list(m).lin == c.lin
            tf = true; return;
        end
    end
end

function R = failres(isTimeout)
    if nargin < 1, isTimeout = false; end
    R = struct('success', false, 'paths', {{}}, 'E_total', inf, 'E_phys', inf, ...
               'T_total', inf, 'makespan', inf, ...
               'nodes', 0, 'n_conflict', 0, 'n_yield', 0, 'n_yield_gen', 0, ...
               'n_branch', 0, 'n_low', 0, 'timeout', isTimeout);
end

function tf = violates_ban(cfg, map, r, ban, dt)
% 复查低层返回的解是否真的满足本次新增的禁入约束。
%   判据口径与冲突检测完全自洽：同样用 th_occ 把解重采样成 (时刻, 单元) 序列，
%   逐条检查是否存在「时刻落在 [t1,t2] 且单元 == cell」的采样点。
%   出发前的位置在 th_occ 里被置 NaN（尚未进入路网），NaN 参与比较恒为 false，
%   故无需额外处理。win/dt 与 th_conflict 一致（都是 cfg.cbs.dt），保证两边可复现。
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

function tf = usable(r)
% 几何兜底路径会返回 success=true 但 E_total=NaN，上层必须按【不可用】处理，
% 否则 NaN 会顺着 T2 = cur.T - ... 污染整棵约束树的排序键。
    tf = isfield(r,'success') && r.success && isfield(r,'E_total') && ~isnan(r.E_total) ...
         && isfield(r,'T_total') && isfinite(r.T_total);
end

% ==================== 优先级来源（本文件新增）====================
function p = fixed_prio(N)
% 固定优先级：AGV 编号升序排队（1 号车最高），在 [0,1] 上均匀分布。
%   与 DPCR 的唯一区别是"不看载重/电量/进度"，因此它是回答
%   "载重车不让行是不是规则直接推出来的" 这一质疑的对照臂。
    if N <= 1
        p = 1;
    else
        p = (N - (1:N)) / (N - 1);      % 车1 → 1，车N → 0
    end
end

function p = random_prio(N, seed)
% 随机优先级：每种子一个随机全序，档位与 fixed 相同（[0,1] 均匀），可复现。
    if N <= 1
        p = 1; return;
    end
    rng(seed, 'twister');
    perm = randperm(N);
    p = zeros(1, N);
    p(perm) = (N - (1:N)) / (N - 1);
end

