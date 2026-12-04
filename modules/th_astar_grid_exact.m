function res = th_astar_grid_exact(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_GRID_EXACT  网格低层（4 邻域）——【精确最短路】版本，不截断负的下坡项
%
% 与 th_astar_grid.m / th_astar_grid_cmp.m 的差别只在"搜索目标"：
%   旧版为保非负边权把单步能耗截成 max(es,0)，于是搜索最小化的不是 E_phys；
%   本版边权 = th_path_energy 的逐格增量，含负的下坡再生项，**不截断**。
%
% 负权怎么处理（不用 Bellman-Ford，用解析势函数做 Johnson 重整）：
%   边权 w(u→v) = Eroll(v) + fold(m*g*Δh)，fold(x) = x (x>=0) / eta_regen*x (x<0)
%   取势 φ(v) = m*g*h(v)，则重整权 w'(u→v) = w + φ(u) - φ(v)：
%     · 上坡（Δh>=0）：w' = Eroll(v)                       ≥ 0
%     · 下坡（Δh<0）： w' = Eroll(v) + (1-η)·m·g·|Δh|       ≥ 0
%   ⇒ 全部 w' 非负，Dijkstra 直接可用；最优路径与真实边权下一致，
%     真实距离 = d'(s→t) - φ(s) + φ(t)。
%
% 无负环：任一相邻对的往返权 w(u→v)+w(v→u) = Eroll(u)+Eroll(v)+（上行 Δh·(1-η)）> 0，
%   代码里逐对核对并把最小裕度写进 res.neg_cycle_margin（理论上恒 > 0）。
%
% 其余（ban / t_horizon / 障碍 / 回溯 / 后验能量）与 th_astar_grid.m 完全相同的处理方式。
%
% 输出：res.xy / ttrace / L / E_phys / J_exact（真实累计边权）/ J_red / tier / nstep /
%       expanded / success / time / neg_cycle_margin / aux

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

    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    cosl = cos(map.slope_lon(:));
    ErollD = mf * (1 + map.score(:) / cfg.terrain.K) .* ...
             (cfg.agv.mu_roll * m * g0 * cosl / cfg.agv.eta_drive) * d;
    ErollC = mf * (1 + 0 * map.score(:)) .* ...
             (cfg.agv.mu_roll * m * g0 * cosl / cfg.agv.eta_drive) * d;
    ErollB = mf * (1 + 0) * (cfg.agv.mu_roll * m * g0 * 1 / cfg.agv.eta_drive) * d;
    Hcell  = map.elevation(:);
    mg     = m * g0;
    eta    = cfg.agv.eta_regen;
    lamT   = opt.lam * tStep;

    % ---- 势函数（只有含坡度项的 C/D 档需要）----
    usePhi = (tier == 3) || (tier == 4);
    if usePhi, phi = mg * Hcell; else, phi = zeros(NR*NC, 1); end

    % ---- 负环核对：任一相邻对的往返权必须 > 0 ----
    Ev = select_roll(tier, ErollD, ErollC, ErollB);
    E2 = reshape(Ev, NR, NC);
    H2 = reshape(Hcell, NR, NC);
    minMargin = inf;
    wAB = E2(:,2:end) + foldmg(H2(:,2:end) - H2(:,1:end-1), mg, eta);
    wBA = E2(:,1:end-1) + foldmg(H2(:,1:end-1) - H2(:,2:end), mg, eta);
    minMargin = min(minMargin, min(wAB(:) + wBA(:)));
    wAB = E2(2:end,:) + foldmg(H2(2:end,:) - H2(1:end-1,:), mg, eta);
    wBA = E2(1:end-1,:) + foldmg(H2(1:end-1,:) - H2(2:end,:), mg, eta);
    minMargin = min(minMargin, min(wAB(:) + wBA(:)));
    if ~(minMargin > 0)
        error('th_astar_grid_exact:negcycle', '检测到非正环（最小往返权 %.3g）', minMargin);
    end

    % ---- ban 预处理 ----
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
        res = fail_res(); res.tier = tierName; res.neg_cycle_margin = minMargin; return;
    end

    % ---- 可达性 BFS（顺带给出到目标的步数，仅用于诊断）----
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
        res = fail_res(); res.tier = tierName; res.neg_cycle_margin = minMargin; return;
    end

    % ---- Dijkstra（在重整后的非负权 w' 上，hUnit = 0）----
    best = inf(NR,NC);  best(s1,s2) = 0;
    tarr = inf(NR,NC);  tarr(s1,s2) = 0;
    par  = zeros(NR,NC);
    closed = false(NR,NC);
    cap = 4*NR*NC + 8;
    Hheap = zeros(cap,3);  nq = 1;                   % [g_red lin t_arr]
    Hheap(1,:) = [0, s1 + (s2-1)*NR, 0];
    expanded = 0; found = false; tStart = tic;

    while nq > 0
        cur = Hheap(1,:);  Hheap(1,:) = Hheap(nq,:);  nq = nq - 1;
        i = 1;
        while true
            l = 2*i; rr_ = l+1; sm = i;
            if l  <= nq && less_key(Hheap(l,:),  Hheap(sm,:)), sm = l;  end
            if rr_ <= nq && less_key(Hheap(rr_,:), Hheap(sm,:)), sm = rr_; end
            if sm == i, break; end
            tmp = Hheap(i,:); Hheap(i,:) = Hheap(sm,:); Hheap(sm,:) = tmp;
            i = sm;
        end
        gc = cur(1); lin = cur(2);
        r = mod(lin-1, NR) + 1;  c = floor((lin-1)/NR) + 1;
        if gc > best(r,c) + 1e-9, continue; end
        if closed(r,c), continue; end
        closed(r,c) = true;  expanded = expanded + 1;
        if expanded > opt.max_expand || toc(tStart) > opt.max_wall, break; end
        if r == g1 && c == g2, found = true; break; end

        tc = tarr(r,c);
        for k = 1:4
            rr = r + dr4(k); cc = c + dc4(k);
            if rr<1||rr>NR||cc<1||cc>NC, continue; end
            if map.obstacle(rr,cc), continue; end
            tn = tc + tStep;
            if tn > opt.t_horizon, continue; end
            lin2 = rr + (cc-1)*NR;
            if is_banned(bCell, bT1, bT2, lin2, tc, tn), continue; end

            w = step_cost(tier, lin, lin2, ErollD, ErollC, ErollB, Hcell, mg, eta, lamT);
            wred = w + phi(lin) - phi(lin2);
            if wred < 0, wred = 0; end               % 数值零；理论上恒 >= 0
            gn = gc + wred;
            if gn < best(rr,cc) - 1e-9
                best(rr,cc) = gn;  par(rr,cc) = lin;  tarr(rr,cc) = tn;
                if nq + 1 > cap
                    Hheap = [Hheap; zeros(cap,3)];  cap = 2*cap;
                end
                nq = nq + 1;  Hheap(nq,:) = [gn, lin2, tn];
                i = nq;
                while i > 1
                    p_ = floor(i/2);
                    if ~less_key(Hheap(i,:), Hheap(p_,:)), break; end
                    tmp = Hheap(i,:); Hheap(i,:) = Hheap(p_,:); Hheap(p_,:) = tmp;
                    i = p_;
                end
            end
        end
    end

    if ~found
        res = fail_res();  res.expanded = expanded;  res.tier = tierName;
        res.timeout = (expanded > opt.max_expand) || (toc(tStart) > opt.max_wall);
        res.time = toc(tStart);  res.neg_cycle_margin = minMargin;
        return;
    end

    % ---- 回溯 ----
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

    % ---- 真实累计边权（未截断）----
    linPath = [s1 + (s2-1)*NR; chain(:,1) + (chain(:,2)-1)*NR];
    Jexact = 0;
    for i = 2:numel(linPath)
        Jexact = Jexact + step_cost(tier, linPath(i-1), linPath(i), ...
                    ErollD, ErollC, ErollB, Hcell, mg, eta, lamT);
    end

    [Eph, aux] = th_path_energy(cfg, opt.eval_map, xy, S);
    res = struct('xy', xy, 'ttrace', tt, 'T_total', tt(end), ...
                 'E_total', Eph, 'E_phys', Eph, 'L', aux.L, ...
                 'expanded', expanded, 'nwait', 0, 'success', true, ...
                 'timeout', false, 'fallback', false, 'nprim', size(chain,1), ...
                 'nstep', size(chain,1), 'J_exact', Jexact, ...
                 'J_red', best(g1,g2), 'tier', tierName, 'time', toc(tStart), ...
                 'trunc', false, 'neg_cycle_margin', minMargin, 'aux', aux);
end

% ==================== 局部函数 ====================
function w = step_cost(tier, i, j, ErollD, ErollC, ErollB, H, mg, eta, lamT)
    switch tier
        case 1
            w = 1 + lamT;
        case 2
            w = ErollB + lamT;
        case 3
            dh = H(j) - H(i);
            if dh < 0, dh = eta*dh; end
            w = ErollC(j) + mg*dh + lamT;
        otherwise
            dh = H(j) - H(i);
            if dh < 0, dh = eta*dh; end
            w = ErollD(j) + mg*dh + lamT;
    end
end

function v = select_roll(tier, ErollD, ErollC, ErollB)
    switch tier
        case 1, v = ones(size(ErollD));
        case 2, v = ErollB * ones(size(ErollD));
        case 3, v = ErollC;
        otherwise, v = ErollD;
    end
end

function y = foldmg(dh, mg, eta)
    y = mg * dh;
    y(y < 0) = eta * y(y < 0);
end

function [code, name] = norm_tier(t)
    if isnumeric(t)
        code = round(double(t));
        if code < 1 || code > 4, error('th_astar_grid_exact:tier', 'cost_terms 数值须为 1..4'); end
    else
        s = lower(strtrim(char(t)));
        switch s
            case {'a','1','length','geom','baseline','path_length'},  code = 1;
            case {'b','2','motor','motor_only','energy'},             code = 2;
            case {'c','3','motor_slope','motor+slope','slope'},       code = 3;
            case {'d','4','utec','full','full_utec','ahp'},           code = 4;
            otherwise, error('th_astar_grid_exact:tier', 'cost_terms 不认识：%s', s);
        end
    end
    names = {'A: path length', 'B: motor only', 'C: motor+slope', 'D: full UTEC'};
    name = names{code};
end

function tf = less_key(a, b)
    if a(1) < b(1) - 1e-12, tf = true; return; end
    if a(1) > b(1) + 1e-12, tf = false; return; end
    tf = a(2) < b(2);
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
                 'fallback', true, 'nprim', 0, 'trunc', false, 'J_exact', NaN, 'J_red', NaN, ...
                 'nstep', 0, 'tier', '', 'time', 0, 'neg_cycle_margin', NaN, 'aux', struct());
end
