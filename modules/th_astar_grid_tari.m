function res = th_astar_grid_tari(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_GRID_TARI  网格低层（4 邻域）＋ TARI 软惩罚
%
% 与 th_astar_grid.m 的唯一差别：在单步代价中可选地叠加 TARI 侧翻惩罚。
%   opt.w_tari = 0（默认）→ 与 th_astar_grid.m 逐位一致
%   opt.w_tari > 0       → g += w_tari*((eta-Q)/(1-Q))^k * E_roll(cell)
%
% TARI 口径与 th_cost.m 第 ④ 段完全一致（网格无曲率 ⇒ 离心项 a_lat = 0）：
%   eta(r,c) = 2*hcg*tan(th_lat) / (Ttr*cos(th_lon))，cos(th_lon) 下界 0.2
%   hcg      = cfg.agv.h_cg0 + S*cfg.agv.dh_cg
%   Q        = cfg.safety.Q，k = cfg.safety.k_tari
%   E_roll   = 该格滚动阻力能量（与搜索用同一 ErollCell）
%
% 输出额外字段：max_tari（路径峰值）、n_exceed（超阈格数）、eta_path（逐格 TARI）
%
% 注：加入非负惩罚后，最优物理能量只能相等或更高 —— 这正是论文表 VIII 必须
%     报告"以能耗换安全"的原因。

    if nargin < 6, opt = struct(); end
    if ~isfield(opt,'w_tari')    || isempty(opt.w_tari),    opt.w_tari = 0; end
    if ~isfield(opt,'safety')    || isempty(opt.safety),    opt.safety = true; end
    if ~isfield(opt,'ban')       || isempty(opt.ban),       opt.ban = struct('cell',{},'t1',{},'t2',{}); end
    if ~isfield(opt,'t_off')     || isempty(opt.t_off),     opt.t_off = 0; end
    if ~isfield(opt,'max_expand')|| isempty(opt.max_expand),opt.max_expand = 200000; end
    if ~isfield(opt,'max_wall')  || isempty(opt.max_wall),  opt.max_wall = 120; end
    if ~isfield(opt,'t_horizon') || isempty(opt.t_horizon), opt.t_horizon = 600; end
    if ~isfield(opt,'lam')       || isempty(opt.lam),       opt.lam = 0; end

    NR = map.NR; NC = map.NC; d = map.d;
    tStep = d / cfg.agv.v_max;
    g0 = cfg.agv.g;

    % ---- 每格单步能耗（进入该格的 UTEC 能量，J）----
    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    ErollCell = mf * (1 + map.score(:) / cfg.terrain.K) .* ...
                (cfg.agv.mu_roll * m * g0 * cos(map.slope_lon(:)) / cfg.agv.eta_drive) * d;
    Hcell = map.elevation(:);

    % ---- 每格 TARI 与惩罚 ----
    hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
    Ttr = cfg.agv.track;
    Q   = cfg.safety.Q;
    cl  = cos(map.slope_lon(:));  cl(cl < 0.2) = 0.2;
    etaCell = 2 * hcg * tan(map.slope_lat(:)) ./ (Ttr * cl);
    if opt.safety && opt.w_tari > 0
        penCell = zeros(NR*NC, 1);
        ov = etaCell > Q;
        penCell(ov) = opt.w_tari * ((etaCell(ov) - Q) / (1 - Q)).^cfg.safety.k_tari .* ErollCell(ov);
    else
        penCell = zeros(NR*NC, 1);
    end

    % ---- ban 预处理 ----
    ban = opt.ban;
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

    % ---- 到目标的 BFS 步数下界（能耗代价下坡可为负，hUnit 取 0 保证可采纳）----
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

    % ---- 搜索 ----
    best = inf(NR,NC);  best(s1,s2) = 0;
    tarr = inf(NR,NC);  tarr(s1,s2) = 0;
    par  = zeros(NR,NC);
    closed = false(NR,NC);
    cap = 4*NR*NC + 8;
    H = zeros(cap,4);  nq = 1;
    H(1,:) = [hUnit*dist(s1,s2), 0, 0, s1 + (s2-1)*NR];
    expanded = 0; found = false; tStart = tic;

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

            es = ErollCell(lin2) + g0 * m * (Hcell(lin2) - Hcell(lin));
            if es < 0, es = cfg.agv.eta_regen * es; end
            step = max(es, 0) + opt.lam * tStep + penCell(lin2);
            gn = gc + step;
            if gn < best(rr,cc) - 1e-9
                best(rr,cc) = gn;  tarr(rr,cc) = tn;  par(rr,cc) = lin;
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
        res = fail_res();  res.expanded = expanded;
        res.timeout = (expanded > opt.max_expand) || (toc(tStart) > opt.max_wall);
        return;
    end

    % ---- 回溯（父指针必须相邻）----
    chain = zeros(NR*NC, 2);  nch = 0;
    r = g1; c = g2;  guard = 0;
    while ~(r == s1 && c == s2)
        nch = nch + 1;  chain(nch,:) = [r c];
        p = par(r,c);
        if p <= 0, res = fail_res(); res.trunc = true; return; end
        pr = mod(p-1, NR) + 1;  pc = floor((p-1)/NR) + 1;
        if abs(pr - r) + abs(pc - c) ~= 1
            res = fail_res(); res.trunc = true; return;
        end
        r = pr; c = pc;
        guard = guard + 1;
        if guard > NR*NC, res = fail_res(); res.trunc = true; return; end
    end
    chain = flipud(chain(1:nch,:));

    eta_path = etaCell(g2 + (chain(:,2)-1)*NR);   % 不含起点格的 TARI
    xy = [s2*d, s1*d;  chain(:,2)*d, chain(:,1)*d];
    tt = (0:size(xy,1)-1)' * tStep;
    [Eph, aux] = th_path_energy(cfg, map, xy, S);
    res = struct('xy', xy, 'ttrace', tt, 'T_total', tt(end), ...
                 'E_total', Eph, 'E_phys', Eph, 'L', aux.L, ...
                 'max_tari', max([eta_path; 0]), 'n_exceed', sum(eta_path > Q), ...
                 'eta_path', eta_path, 'expanded', expanded, 'success', true, ...
                 'timeout', false, 'nprim', size(chain,1), 'J_total', best(g1,g2), ...
                 'time', toc(tStart));
end

% ==================== 局部函数 ====================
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
                 'L', NaN, 'max_tari', NaN, 'n_exceed', NaN, 'eta_path', [], ...
                 'expanded', 0, 'success', false, 'timeout', false, 'trunc', false, ...
                 'nprim', 0, 'J_total', NaN, 'time', 0);
end
