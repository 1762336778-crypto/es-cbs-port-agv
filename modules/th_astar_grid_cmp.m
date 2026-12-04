function res = th_astar_grid_cmp(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_GRID_CMP  网格低层（4 邻域）—— 四档代价开关版本（表 VII / 表 IX 重跑专用）
%
% ★ 本文件是 th_astar_grid.m 的【独立副本】，只新增可选的代价档开关，
%   目的是不动既有文件（多机 87/90 那批结果依赖 th_astar_grid.m 的缺省行为）。
%   opt.cost_terms = 'D'（缺省）时与本目录 th_astar_grid.m 的能源代价档逐项一致：
%   相同的 ErollCell、相同的坡度项与 η_regen 折叠、相同的 max(es,0)、相同的 λ、
%   相同的 hUnit = 0、相同的 tie-break —— 结果可由 run_cmp_tables.m 的自检行核对。
%
%   ★ 与本目录既有实现的唯一非语义差异：堆容量按需翻倍（原文件 cap = 4*NR*NC+8 固定），
%     只防越界，不改变扩展顺序，故不影响任何结果。
%
% ---- 四档代价（opt.cost_terms）----
%   'A' 纯路径长度       step = 1                     （等价最短步数；即表 VI 的 Baseline）
%   'B' 仅电机能耗       step = mf*μr*m*g*d/ηd        （不含地形修正 score、不含坡度；
%                                                      平地基值，逐格恒定 ⇒ 与 A 同一最短路）
%   'C' 电机 + 坡度      step = max(mf*μr*m*g*cosθ_L*d/ηd + m*g*Δh , 0)，Δh<0 时先折 η_regen
%                        （仍不含地形修正 score；即表 VI 的 Model-B，本实现按任务要求含再生回收）
%   'D' 完整 UTEC        step = max(mf*(1+C/K)*μr*m*g*cosθ_L*d/ηd + m*g*Δh , 0)，Δh<0 时先折 η_regen
%                        （地形修正 + 坡度 + 再生；＝ th_astar_grid.m 缺省行为）
%
%   注意：A 与 B 的逐格代价都是常数，二者最短路必然相同（B 只是在 A 的最短路上乘一个常数），
%   因此两档的路径长度与 E_phys 会完全重合。这是模型本身的性质，不是实现问题；
%   run_cmp_tables.m 在日志里显式记录该事实。
%
% ---- 后验物理能量（E_phys）----
%   opt.eval_map 指定后验评估用的地图（缺省 = 规划用的 map）。
%   表 IX 需要"用被改写的 score 规划、用完整物理模型评估"的口径，
%   故调用方应传入完整 AHP 地图，否则 No-Terrain 支会被评估模型一起抹平地形，
%   比较不再是同一物理口径。
%
% 输入
%   opt.ban / opt.t_off / opt.ban_margin / opt.max_expand / opt.max_wall / opt.t_horizon
%   opt.lam 时间折算（J/s，缺省 0）
%   opt.cost_terms 'A'|'B'|'C'|'D'（也接受小写与 'length'/'motor'/'motor_slope'/'utec'）
%   opt.eval_map 后验能量评估地图（缺省 = map）
% 输出
%   res.xy / ttrace / L(路径长度 m) / E_phys(J) / E_total(=E_phys) / T_total / tier /
%   nstep / expanded / success / timeout / J_total(搜索内部代价) / time / aux(能量分解)

    if nargin < 6, opt = struct(); end
    if ~isfield(opt,'ban') || isempty(opt.ban), opt.ban = struct('cell',{},'t1',{},'t2',{}); end
    if ~isfield(opt,'t_off') || isempty(opt.t_off), opt.t_off = 0; end
    if ~isfield(opt,'max_expand') || isempty(opt.max_expand), opt.max_expand = 200000; end
    if ~isfield(opt,'max_wall') || isempty(opt.max_wall), opt.max_wall = 120; end
    if ~isfield(opt,'t_horizon') || isempty(opt.t_horizon), opt.t_horizon = 600; end
    if ~isfield(opt,'ban_margin') || isempty(opt.ban_margin), opt.ban_margin = 0; end
    if ~isfield(opt,'lam') || isempty(opt.lam), opt.lam = 0; end
    if ~isfield(opt,'cost_terms') || isempty(opt.cost_terms), opt.cost_terms = 'D'; end
    if ~isfield(opt,'eval_map') || isempty(opt.eval_map), opt.eval_map = map; end

    [tier, tierName] = norm_tier(opt.cost_terms);

    NR = map.NR; NC = map.NC; d = map.d;
    tStep = d / cfg.agv.v_max;
    g0 = cfg.agv.g;

    % ---- 每格单步电机能耗（进入该格的滚动阻力能量，J）----
    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    cosl = cos(map.slope_lon(:));
    ErollD = mf * (1 + map.score(:) / cfg.terrain.K) .* ...
             (cfg.agv.mu_roll * m * g0 * cosl / cfg.agv.eta_drive) * d;   % D 档（原式）
    ErollC = mf * (1 + 0 * map.score(:)) .* ...
             (cfg.agv.mu_roll * m * g0 * cosl / cfg.agv.eta_drive) * d;   % C 档（去 score）
    ErollB = mf * (1 + 0) * (cfg.agv.mu_roll * m * g0 * 1 / cfg.agv.eta_drive) * d;  % B 档（平地标量）
    Hcell = map.elevation(:);

    % ---- ban 预处理（平移 + 膨胀）----
    ban = opt.ban;
    if opt.ban_margin > 0 && ~isempty(ban)
        for b = 1:numel(ban)
            ban(b).t1 = ban(b).t1 - opt.ban_margin;
            ban(b).t2 = ban(b).t2 + opt.ban_margin;
        end
    end
    if opt.t_off ~= 0 && ~isempty(ban)
        for b = 1:numel(ban)
            ban(b).t1 = ban(b).t1 - opt.t_off;
            ban(b).t2 = ban(b).t2 - opt.t_off;
        end
    end
    bCell = zeros(1,numel(ban));  bT1 = zeros(1,numel(ban));  bT2 = zeros(1,numel(ban));
    for b = 1:numel(ban)
        bCell(b) = double(ban(b).cell);  bT1(b) = ban(b).t1;  bT2(b) = ban(b).t2;
    end

    s1 = start_rc(1); s2 = start_rc(2);  g1 = goal_rc(1); g2 = goal_rc(2);
    if map.obstacle(s1,s2) || map.obstacle(g1,g2)
        res = fail_res(); return;
    end

    % ---- 到目标的 BFS 步数下界（四档一律 hUnit = 0：与既有能耗档一致，且免去可采纳性争论）----
    dist = inf(NR,NC);  dist(g1,g2) = 0;
    qr = zeros(NR*NC,1); qc = zeros(NR*NC,1); qh = 1; qt = 1;
    qr(1) = g1; qc(1) = g2;
    dr4 = [-1 1 0 0]; dc4 = [0 0 -1 1];
    while qh <= qt
        r = qr(qh); c = qc(qh); qh = qh + 1;
        for k = 1:4
            rr = r + dr4(k); cc = c + dc4(k);
            if rr<1||rr>NR||cc<1||cc>NC, continue; end
            if map.obstacle(rr,cc) || dist(rr,cc) < inf, continue; end
            dist(rr,cc) = dist(r,c) + 1;
            qt = qt + 1; qr(qt) = rr; qc(qt) = cc;
        end
    end
    if ~isfinite(dist(s1,s2))
        res = fail_res(); return;
    end
    hUnit = 0;

    % ---- 搜索：状态 (r,c)；g = 累计代价；t = 到达时刻 ----
    best = inf(NR,NC);  best(s1,s2) = 0;
    tarr = inf(NR,NC);  tarr(s1,s2) = 0;
    par  = zeros(NR,NC);
    closed = false(NR,NC);
    cap = 4*NR*NC + 8;
    H = zeros(cap,4);  nq = 1;                       % [f g t lin]
    H(1,:) = [hUnit*dist(s1,s2), 0, 0, s1 + (s2-1)*NR];
    expanded = 0; found = false; tStart = tic;
    lamT = opt.lam * tStep;

    while nq > 0
        cur = H(1,:);  H(1,:) = H(nq,:);  nq = nq - 1;
        i = 1;
        while true
            l = 2*i; rr_ = l+1; sm = i;
            if l  <= nq && less_key(H(l,:),  H(sm,:)), sm = l;  end
            if rr_ <= nq && less_key(H(rr_,:), H(sm,:)), sm = rr_; end
            if sm == i, break; end
            tmp = H(i,:); H(i,:) = H(sm,:); H(sm,:) = tmp;
            i = sm;
        end
        gc = cur(2); tc = cur(3); lin = cur(4);
        r = mod(lin-1, NR) + 1;  c = floor((lin-1)/NR) + 1;
        if gc > best(r,c) + 1e-9, continue; end
        if closed(r,c), continue; end
        closed(r,c) = true;  expanded = expanded + 1;
        if expanded > opt.max_expand || toc(tStart) > opt.max_wall, break; end
        if r == g1 && c == g2, found = true; break; end

        for k = 1:4
            rr = r + dr4(k); cc = c + dc4(k);
            if rr<1||rr>NR||cc<1||cc>NC, continue; end
            if map.obstacle(rr,cc), continue; end
            tn = tc + tStep;
            if tn > opt.t_horizon, continue; end
            lin2 = rr + (cc-1)*NR;
            if is_banned(bCell, bT1, bT2, lin2, tc, tn), continue; end

            switch tier
                case 1                       % A：纯路径长度
                    step = 1 + lamT;
                case 2                       % B：仅电机能耗（平地标量）
                    step = ErollB + lamT;
                case 3                       % C：电机 + 坡度（含再生）
                    es = ErollC(lin2) + g0 * m * (Hcell(lin2) - Hcell(lin));
                    if es < 0, es = cfg.agv.eta_regen * es; end
                    step = max(es, 0) + lamT;
                otherwise                    % D：完整 UTEC（＝既有缺省行为）
                    es = ErollD(lin2) + g0 * m * (Hcell(lin2) - Hcell(lin));
                    if es < 0, es = cfg.agv.eta_regen * es; end
                    step = max(es, 0) + lamT;
            end
            gn = gc + step;
            if gn < best(rr,cc) - 1e-9
                best(rr,cc) = gn;  tarr(rr,cc) = tn;  par(rr,cc) = lin;
                if nq + 1 > cap
                    H = [H; zeros(cap,4)];  cap = 2 * cap;
                end
                nq = nq + 1;  H(nq,:) = [gn + hUnit*dist(rr,cc), gn, tn, lin2];
                i = nq;
                while i > 1
                    p_ = floor(i/2);
                    if ~less_key(H(i,:), H(p_,:)), break; end
                    tmp = H(i,:); H(i,:) = H(p_,:); H(p_,:) = tmp;
                    i = p_;
                end
            end
        end
    end

    if ~found
        res = fail_res();  res.expanded = expanded;  res.tier = tierName;
        res.timeout = (expanded > opt.max_expand) || (toc(tStart) > opt.max_wall);
        res.time = toc(tStart);
        return;
    end

    % ---- 回溯（父指针必须相邻，断裂即判失败）----
    chain = zeros(NR*NC, 2);  nch = 0;
    r = g1; c = g2;  guard = 0;
    while ~(r == s1 && c == s2)
        nch = nch + 1;  chain(nch,:) = [r c];
        p = par(r,c);
        if p <= 0, res = fail_res(); res.trunc = true; res.tier = tierName; return; end
        pr = mod(p-1, NR) + 1;  pc = floor((p-1)/NR) + 1;
        if abs(pr - r) + abs(pc - c) ~= 1
            res = fail_res(); res.trunc = true; res.tier = tierName; return;
        end
        r = pr; c = pc;
        guard = guard + 1;
        if guard > NR*NC, res = fail_res(); res.trunc = true; res.tier = tierName; return; end
    end
    chain = flipud(chain(1:nch,:));

    xy = [s2*d, s1*d;  chain(:,2)*d, chain(:,1)*d];
    tt = (0:size(xy,1)-1)' * tStep;
    [Eph, aux] = th_path_energy(cfg, opt.eval_map, xy, S);   % 统一口径的后验物理能量
    res = struct('xy', xy, 'ttrace', tt, 'T_total', tt(end), ...
                 'E_total', Eph, 'E_phys', Eph, 'L', aux.L, ...
                 'expanded', expanded, 'nwait', 0, 'success', true, ...
                 'timeout', false, 'fallback', false, 'nprim', size(chain,1), ...
                 'nstep', size(chain,1), 'J_total', best(g1,g2), ...
                 'tier', tierName, 'time', toc(tStart), 'trunc', false, 'aux', aux);
end

% ==================== 局部函数 ====================
function [code, name] = norm_tier(t)
% 代价档归一：接受 'A'..'D' / 小写 / 1..4 / 语义名
    if isnumeric(t)
        code = round(double(t));
        if code < 1 || code > 4, error('th_astar_grid_cmp:tier', 'cost_terms 数值须为 1..4'); end
    else
        s = lower(strtrim(char(t)));
        switch s
            case {'a','1','length','geom','baseline','path_length'},       code = 1;
            case {'b','2','motor','motor_only','energy'},                  code = 2;
            case {'c','3','motor_slope','motor+slope','slope'},            code = 3;
            case {'d','4','utec','full','full_utec','ahp'},                code = 4;
            otherwise, error('th_astar_grid_cmp:tier', 'cost_terms 不认识：%s', s);
        end
    end
    names = {'A: path length', 'B: motor only', 'C: motor+slope', 'D: full UTEC'};
    name = names{code};
end

function tf = less_key(a, b)
    if a(1) < b(1) - 1e-12, tf = true; return; end
    if a(1) > b(1) + 1e-12, tf = false; return; end
    if a(2) < b(2) - 1e-12, tf = true; return; end
    if a(2) > b(2) + 1e-12, tf = false; return; end
    tf = a(3) < b(3) - 1e-12;
end

function tf = is_banned(bCell, bT1, bT2, lin, t1, t2)
    tf = false;
    for b = 1:numel(bCell)
        if bCell(b) == lin && (t1 <= bT2(b) + 1e-9) && (t2 >= bT1(b) - 1e-9)
            tf = true; return;
        end
    end
end

function res = fail_res()
    res = struct('xy', [], 'ttrace', [], 'E_total', NaN, 'E_phys', NaN, 'T_total', NaN, ...
                 'L', NaN, 'expanded', 0, 'nwait', 0, 'success', false, 'timeout', false, ...
                 'fallback', true, 'nprim', 0, 'trunc', false, 'J_total', NaN, ...
                 'nstep', 0, 'tier', '', 'time', 0, 'aux', struct());
end
