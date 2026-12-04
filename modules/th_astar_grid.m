function res = th_astar_grid(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_GRID  网格低层（4 邻域）—— 小论文版
%
% ★ 代价口径（2026-11-14 修正）：默认【能耗最优】，不是时间最优。
%     g 累加 = 单步 UTEC 能量（滚动阻力×地形修正 + 坡度净能量，下坡按 η_regen 回收）
%     时间 t 单独跟踪：只用于禁入判据、时间上限与并列打破（tie-break）
%     opt.lam > 0 时改为 g = 能耗 + λ·时间（J/s），默认 λ = 0（论文目标就是车队能耗）
%     下降段能量为负，为满足最短路非负边权，搜索用 max(E_step,0)；真实能量按
%     th_path_energy 后验重算并随解返回（E_phys）。
%
% ★ 为什么不用运动基元时空 A*：实测 132×120 图单车 90 s 展开 1.3~1.8 万节点仍不收敛
%   （每基元要生成轨迹并逐点采样地形，单次扩展比网格贵约 1000 倍）。网格口径下
%   同一辆车 0.1 s 解出，因此多车实验用网格；运动基元 ES-A*（th_astar）留作单车规划。
%
% 输入
%   opt.ban 时空禁入 struct('cell','t1','t2')；opt.t_off 出发时刻；opt.ban_margin 窗口膨胀
%   opt.cost_mode 'energy'(默认) | 'time'；opt.lam 时间折算系数(J/s)
%   opt.max_expand / opt.max_wall / opt.t_horizon
% 输出
%   res.xy / ttrace / E_phys(物理能量,J) / T_total / E_total(=E_phys) / expanded / success

    if nargin < 6, opt = struct(); end
    if ~isfield(opt,'ban') || isempty(opt.ban), opt.ban = struct('cell',{},'t1',{},'t2',{}); end
    if ~isfield(opt,'t_off') || isempty(opt.t_off), opt.t_off = 0; end
    if ~isfield(opt,'max_expand') || isempty(opt.max_expand), opt.max_expand = 200000; end
    if ~isfield(opt,'max_wall') || isempty(opt.max_wall), opt.max_wall = 120; end
    if ~isfield(opt,'t_horizon') || isempty(opt.t_horizon), opt.t_horizon = 600; end
    if ~isfield(opt,'ban_margin') || isempty(opt.ban_margin), opt.ban_margin = 0; end
    if ~isfield(opt,'cost_mode') || isempty(opt.cost_mode), opt.cost_mode = 'energy'; end
    if ~isfield(opt,'lam') || isempty(opt.lam), opt.lam = 0; end

    NR = map.NR; NC = map.NC; d = map.d;
    tStep = d / cfg.agv.v_max;
    useE  = strcmpi(opt.cost_mode, 'energy');

    % ---- 每格单步能耗（进入该格的 UTEC 能量，J）----
    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    g0 = cfg.agv.g;
    ErollCell = mf * (1 + map.score(:) / cfg.terrain.K) .* ...
                (cfg.agv.mu_roll * m * g0 * cos(map.slope_lon(:)) / cfg.agv.eta_drive) * d;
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

    % ---- 到目标的 BFS 步数下界与启发 ----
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
    if useE
        hUnit = 0;                       % 能耗代价下坡可为负，取 0 保证启发可采纳（退化为 Dijkstra）
    else
        hUnit = tStep + opt.lam * tStep;
    end

    % ---- 搜索：状态 (r,c)；g = 累计代价；t = 到达时刻 ----
    best = inf(NR,NC);  best(s1,s2) = 0;
    tarr = inf(NR,NC);  tarr(s1,s2) = 0;
    par  = zeros(NR,NC);
    closed = false(NR,NC);
    cap = 4*NR*NC + 8;
    H = zeros(cap,4);  nq = 1;                       % [f g t lin]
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

            if useE
                es = ErollCell(lin2) + g0 * m * (Hcell(lin2) - Hcell(lin));
                if es < 0, es = cfg.agv.eta_regen * es; end   % 下坡只回收 η 比例
                step = max(es, 0) + opt.lam * tStep;
            else
                step = tStep + opt.lam * tStep;
            end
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

    % ---- 回溯（父指针必须相邻，断裂即判失败）----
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

    xy = [s2*d, s1*d;  chain(:,2)*d, chain(:,1)*d];
    tt = (0:size(xy,1)-1)' * tStep;
    Eph = th_path_energy(cfg, map, xy, S);      % 统一口径的后验物理能量
    res = struct('xy', xy, 'ttrace', tt, 'T_total', tt(end), ...
                 'E_total', Eph, 'E_phys', Eph, ...
                 'expanded', expanded, 'nwait', 0, 'success', true, ...
                 'timeout', false, 'fallback', false, 'nprim', size(chain,1), ...
                 'J_total', best(g1,g2));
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
                 'expanded', 0, 'nwait', 0, 'success', false, 'timeout', false, ...
                 'fallback', true, 'nprim', 0, 'trunc', false, 'J_total', NaN);
end
