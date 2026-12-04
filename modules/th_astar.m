function res = th_astar(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR  能量-安全协同搜索（ES-A*，第 3 章低层求解器）
%
% 关键设计：状态为连续位姿 (x,y,θ)，按 (r,c,航向) 分箱去重；**真实位姿随分箱一同存储**
%   （posx/posy），扩展与绘制都使用真实位姿，因此"可行性检查"与"输出轨迹"完全一致
%   —— 修掉了早期版本"用单元中心检查、用真实位姿输出"导致的穿箱bug。
%
% 代价：th_cost 口径（地形修正基元能耗 + 坡度项(下坡截零) + 降级代价 + TARI 惩罚）
% 约束：附着（式2-29）+ 侧翻（式2-26/2-27）；不通过先试半速档（式2-28 降级），再剔除
% 回退：全部基元不可用时用 BFS 兜底路径（§3.4.1）
% 启发：h = w_h * e_min * (d/√2) * d_BFS（w_h=1 时可采纳，见 §3.4.2）

    if nargin < 6, opt = struct(); end
    if ~isfield(opt, 'max_expand'), opt.max_expand = cfg.solver.max_expand; end
    if ~isfield(opt, 'verbose'),    opt.verbose = false; end
    if ~isfield(opt, 'w_h'),        opt.w_h = 1.0; end
if ~isfield(opt, 'cost_mode') || isempty(opt.cost_mode), opt.cost_mode = 'utec'; end
if ~isfield(opt, 'safety'), opt.safety = true; end        % false = 关闭 TARI/附着约束（对照用）
if ~isfield(opt, 'degrade'), opt.degrade = true; end      % false = 硬约束（超阈即剔除，无半速降级档）
% ---- 第 4 章新增项：默认不启用，不传时行为与第 3 章逐位一致 ----
if ~isfield(opt, 'ban'), opt.ban = []; end                % 外部时空约束集合（式4-18），字段 cell/t1/t2
% ★ 时间基准对齐（2026-10-08 修）：opt.ban 的时间窗按【绝对时刻】给出（各车路径已含出发时刻 t0），
%   而本函数 tacc 从 0 起算 —— 传入 opt.t_off 后把窗口平移到该车的相对时间基准。
%   必须在 th_ban_prep 之前执行（预处理后不再是 struct 数组）。
%   不传 t_off 时行为与旧版逐位一致（t_off = 0 退化为无平移）。
if isfield(opt,'t_off') && ~isempty(opt.t_off) && opt.t_off ~= 0 && ~isempty(opt.ban)
    for ib = 1:numel(opt.ban)
        opt.ban(ib).t1 = opt.ban(ib).t1 - opt.t_off;
        opt.ban(ib).t2 = opt.ban(ib).t2 - opt.t_off;
    end
end
% ★ 第 4 章性能改造：把禁入记录预处理成"按单元分桶"的 CSR 索引（th_ban_prep）。
%   只建一次索引供整个搜索过程复用 —— 判定语义与逐条线性扫描逐位相同。
if ~isempty(opt.ban), opt.ban = th_ban_prep(map, opt.ban); end

    d = map.d; NR = map.NR; NC = map.NC; na = cfg.prim.num_angles; ar = cfg.prim.angle_res;
    g_acc = cfg.agv.g;
    m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mu_r = cfg.agv.mu_roll; eta_d = cfg.agv.eta_drive;

    rotS = 1.0;
    if isfield(cfg.agv, 'omega_rot') && numel(cfg.agv.omega_rot) >= 3
        rotS = cfg.agv.omega_rot(min(max(S,0),2)+1) / cfg.agv.omega_max;
    end
    prims = th_primitives(cfg, struct('rot_scale', rotS));
if strcmpi(opt.cost_mode, 'utec') || strcmpi(opt.cost_mode, 'simple')
    Bh = cell(1, na);
    for hb = 1:na, Bh{hb} = th_primitives_batch(cfg, {prims{hb}}); end
else
    Bh = {};
end

    x0 = start_rc(2)*d; y0 = start_rc(1)*d;
    xg = goal_rc(2)*d;  yg = goal_rc(1)*d;
    h0 = mod(round(atan2(yg - y0, xg - x0)/ar), na) + 1;

    dfield = bfs_field(map.obstacle, goal_rc(1), goal_rc(2));
    % ★ 2026-11-19 修正（R7-4 / 自检发现）：
    %   原实现把所有 cost_mode 的 e_min 都取成滚阻（单位 N），
    %   于是 geom 模式（代价单位是 m）的启发式比真实代价大 4 个数量级，
    %   搜索退化为贪心、返回非最短路（实测 639.6 m，而可行解有 541 m）。
    %   现按量纲分支：geom 的每格最小代价 = d/sqrt(2) 米；能量口径仍取滚阻功。
    switch lower(opt.cost_mode)
        case 'geom'
            e_min = 1.0;                        % 代价单位 = 米
        otherwise
            e_min = mu_r * m * g_acc / eta_d;   % 代价单位 = 焦耳
    end
    hval   = opt.w_h * e_min * (d/sqrt(2)) * dfield;
    hval(~isfinite(hval)) = inf;
    if ~isfinite(dfield(start_rc(1), start_rc(2))), res = fail_res(); return; end

    gcost = inf(NR, NC, na);
    posx  = nan(NR, NC, na);          % 该分箱的位姿（终点，用于扩展检查）
    posy  = nan(NR, NC, na);
    stx   = nan(NR, NC, na);          % 该分箱被创建时的起点位姿（用于轨迹重建）
    sty   = nan(NR, NC, na);
    parr = zeros(NR, NC, na, 'int16'); parc = zeros(NR, NC, na, 'int16');
    parh = zeros(NR, NC, na, 'int16'); parp = zeros(NR, NC, na, 'int16');
    done = false(NR, NC, na);
    tacc  = nan(NR, NC, na);         % 累计时刻(s)：仅供第4章时空约束检查（opt.ban 为空时不读不写）

    or_ = zeros(0,1); oc_ = zeros(0,1); oh_ = zeros(0,1); of_ = zeros(0,1); og_ = zeros(0,1);
    gcost(start_rc(1), start_rc(2), h0) = 0;
    tacc(start_rc(1), start_rc(2), h0) = 0;
    posx(start_rc(1), start_rc(2), h0) = x0;
    posy(start_rc(1), start_rc(2), h0) = y0;
    stx(start_rc(1), start_rc(2), h0) = x0;
    sty(start_rc(1), start_rc(2), h0) = y0;
    or_(1) = start_rc(1); oc_(1) = start_rc(2); oh_(1) = h0; og_(1) = 0;
    of_(1) = hval(start_rc(1), start_rc(2));

    expanded = 0; n_deg = 0; found = false; gr = 0; gc = 0; gh = 0;
    while ~isempty(of_)
        [~, k] = min(of_);
        r = or_(k); c = oc_(k); hh = oh_(k); fk = of_(k); gk = og_(k);
        last = numel(of_);
        or_(k) = or_(last); oc_(k) = oc_(last); oh_(k) = oh_(last);
        of_(k) = of_(last); og_(k) = og_(last);
        or_(last) = []; oc_(last) = []; oh_(last) = []; of_(last) = []; og_(last) = [];

        if ~isscalar(r) || ~isfinite(r) || r < 1 || r > NR || r ~= round(r) || ...
           ~isscalar(c) || ~isfinite(c) || c < 1 || c > NC || c ~= round(c) || ...
           ~isscalar(hh) || ~isfinite(hh) || hh < 1 || hh > na || hh ~= round(hh)
            continue;
        end
        if fk > gcost(r,c,hh) + hval(r,c) + 1e-6, continue; end
        if r == goal_rc(1) && c == goal_rc(2), found = true; gr = r; gc = c; gh = hh; break; end
        if done(r,c,hh), continue; end
        done(r,c,hh) = true; expanded = expanded + 1;
        if expanded > opt.max_expand, break; end

        xc = posx(r,c,hh); yc = posy(r,c,hh);
        if ~isfinite(xc) || ~isfinite(yc), continue; end
        tc = tacc(r,c,hh);                       % 当前状态累计时刻（第4章用；无约束时不影响结果）

        [cost, ok, nr, nc, nh, deg, use_i, pex, pey] = ...
            eval_heading(cfg, map, prims{hh}, xc, yc, S, d, NR, NC, na, opt, Bh, hh);
        n_deg = n_deg + sum(deg(ok));
        % ---- 第4章：外部时空约束过滤（opt.ban 为空时整段跳过，行为与第3章一致）----
        if ~isempty(opt.ban)
            ok = th_ban_filter(cfg, map, opt.ban, prims{hh}, use_i, ok, xc, yc, tc);
        end
        if opt.verbose
            fprintf('  exp %5d: cell(%3d,%3d) h=%d  pose(%.1f,%.1f)  ok=%2d/%2d  open=%d  g=%.1f kJ\n', ...
                expanded, r, c, hh, xc, yc, sum(ok), numel(ok), numel(of_), gk/1000);
        end
        idx = find(ok);
        for ii = 1:numel(idx)
            i2 = idx(ii);
            ng = gk + cost(i2);
            if ng < gcost(nr(i2), nc(i2), nh(i2)) - 1e-9
                gcost(nr(i2), nc(i2), nh(i2)) = ng;
                tacc(nr(i2), nc(i2), nh(i2)) = tc + prims{hh}(use_i(i2)).T;
                parr(nr(i2), nc(i2), nh(i2)) = int16(r);
                parc(nr(i2), nc(i2), nh(i2)) = int16(c);
                parh(nr(i2), nc(i2), nh(i2)) = int16(hh);
                parp(nr(i2), nc(i2), nh(i2)) = int16(use_i(i2));
                posx(nr(i2), nc(i2), nh(i2)) = pex(i2);
                posy(nr(i2), nc(i2), nh(i2)) = pey(i2);
                stx(nr(i2), nc(i2), nh(i2)) = xc;      % 检查时用的起点 = 重建时用的起点
                sty(nr(i2), nc(i2), nh(i2)) = yc;
                or_(end+1,1) = nr(i2); oc_(end+1,1) = nc(i2); oh_(end+1,1) = nh(i2); %#ok<AGROW>
                og_(end+1,1) = ng; of_(end+1,1) = ng + hval(nr(i2), nc(i2)); %#ok<AGROW>
            end
        end
    end

    if ~found
        [xy, okf] = bfs_path(map.obstacle, start_rc, goal_rc, d);
        res = fail_res();
        res.fallback = true; res.success = okf; res.xy = xy;
    res.vtrace = []; res.atrace = [];
        res.expanded = expanded; res.degraded = n_deg;
        return;
    end

    chain = [];
    rr = gr; cc = gc; hhh = gh;
    while ~(rr == start_rc(1) && cc == start_rc(2) && hhh == h0)
        pp = parp(rr,cc,hhh);
        if pp == 0, break; end
        chain = [int16([rr cc hhh pp parh(rr,cc,hhh)]); chain]; %#ok<AGROW>   % 末列 = 父节点航向（基元所属列表）
        rr2 = parr(rr,cc,hhh); cc2 = parc(rr,cc,hhh); hh2 = parh(rr,cc,hhh);
        rr = double(rr2); cc = double(cc2); hhh = double(hh2);
    end

    xy = [x0 y0]; vv = []; at = []; ttv = []; E_tot = 0; E_phys_tot = 0; eta_max = 0; T_tot = 0;
    for i = 1:size(chain,1)
        rn = double(chain(i,1)); cn = double(chain(i,2)); hn = double(chain(i,3));
        hp = double(chain(i,5));                      % 该基元来自“父节点航向”的列表
        pr = prims{hp};
        p = pr(double(chain(i,4)));
        px = stx(rn,cn,hn); py = sty(rn,cn,hn);      % 用创建时刻的起点位姿
        if ~isfinite(px) || ~isfinite(py), px = x0; py = y0; end
        [Et, io] = th_cost(cfg, map, p, px, py, S);
        xy = [xy; p.traj(:,1:2) + [px py]]; %#ok<AGROW>
        if isempty(vv), vv = p.v * ones(1,1); end
        vv = [vv; repmat(p.v, size(p.traj,1), 1)]; %#ok<AGROW>   % 逐点实际速度（含降级档）
        if isempty(at), at = abs(p.v * p.omega); end   % 起点补一个值，保证与 xy 等长
        at = [at; repmat(abs(p.v * p.omega), size(p.traj,1), 1)]; %#ok<AGROW>  % 逐点横向加速度
        E_tot = E_tot + Et; E_phys_tot = E_phys_tot + io.E_phys; eta_max = max(eta_max, io.eta_max);
        ttv = [ttv; T_tot + linspace(0, p.T, size(p.traj,1))']; %#ok<AGROW>  % 第4章：逐点绝对时刻(s)
        T_tot = T_tot + p.T;
    end

    % E_total = 优化目标（含 TARI 惩罚）；E_phys = 物理能量（可外部核对，用于论文报告）
    res = struct('xy', xy, 'vtrace', vv, 'atrace', at, 'ttrace', [0; ttv], ...
                 'E_total', E_tot, 'E_phys', E_phys_tot, 'eta_max', eta_max, 'T_total', T_tot, ...
                 'expanded', expanded, 'degraded', n_deg, 'fallback', false, 'success', true, ...
                 'nprim', size(chain,1));
end

% ================= 单航向下全部基元的批量代价与可行性 =================
function [cost, ok, nr, nc, nh, deg, use_i, pex, pey] = eval_heading(cfg, map, plist, x0, y0, S, d, NR, NC, na, opt, Bh, hh)
    n = numel(plist);
    cost = inf(n,1); ok = false(n,1); deg = false(n,1);
    nr = zeros(n,1); nc = zeros(n,1); nh = zeros(n,1);
    use_i = zeros(n,1); pex = zeros(n,1); pey = zeros(n,1);
    visited = false(n,1);
    % ---- 批量预计算：一次算出本航向全部基元的代价与可行性（含障碍判定）----
    UB = []; FB = [];
    if ~isempty(Bh) && hh <= numel(Bh) && ~isempty(Bh{hh})
        Rb = th_cost_batch(cfg, map, Bh{hh}, x0, y0, S, opt.cost_mode);
        UB = Rb.E;
        if opt.safety, FB = Rb.feasible; else, FB = ~Rb.bad; end
        if ~opt.degrade
            % 硬约束模式（对照实验用）：半速降级档整条禁用，只保留巡航档基元。
            % 关键：过滤必须在【候选集层面】——半速档基元本就作为独立条目存在于 plist 中，
            % 若只在"孪生回退"处禁止，搜索会直接选用这些条目，等于降级仍然生效（曾经的 bug）。
            for qq = 1:numel(plist)
                if plist(qq).speed_scale < 0.9, FB(qq) = false; end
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
            % 批量路径：巡航档优先，半速档兜底（§3.2.2 降级）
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
    end
end

function [k_use, was_deg, Et_use] = pick_feasible(cfg, map, plist, i_norm, i_half, x0, y0, S, opt)
    % 先试巡航档；不通过再试半速档（式(2-28) 降级）；都不通过返回 0（方向剔除）
    k_use = 0; was_deg = false; Et_use = inf;
    % 先做廉价的障碍扫掠判定，再算昂贵的代价（可省掉大量无效代价计算）
    if ~cells_blocked(map, plist(i_norm), x0, y0)
        [Et, ok] = cost_of(cfg, map, plist(i_norm), x0, y0, S, opt);
        if ok, k_use = i_norm; Et_use = Et; return; end
    end
    if i_half > 0 && opt.safety        % 仅开启安全机制时才启用半速降级档
        if ~cells_blocked(map, plist(i_half), x0, y0)
            [Et2, ok2] = cost_of(cfg, map, plist(i_half), x0, y0, S, opt);
            if ok2, k_use = i_half; was_deg = true; Et_use = Et2; return; end
        end
    end
end

function [E, ok] = cost_of(cfg, map, prim, x0, y0, S, opt)
% COST_OF 按代价模式返回单基元代价与可行性（对照实验用，同一搜索框架内切换）
%   'utec'   : 完整 UTEC（th_cost），含 TARI/附着硬判据（受 opt.safety 控制）
%   'geom'   : 几何长度代价（等价于"有运动基元但不建能耗模型"）
%   'simple' : 滚动阻力（不含地形修正与载荷耦合）+ 坡度（不含重力回收的正负区分）
switch lower(opt.cost_mode)
    case 'geom'
        E = prim.L; ok = true;
    case 'simple'
        g = cfg.agv.g; m = cfg.agv.mass_empty;              % 不含载荷耦合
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
    % 轨迹扫掠单元是否碰到箱垛（含起点）
    % 优化：先查终点格（1 次索引即可排除多数基元），再查整条轨迹；线性索引手工计算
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
    res = struct('xy', [], 'vtrace', [], 'atrace', [], 'E_total', NaN, 'E_phys', NaN, ...
                 'ttrace', [], 'eta_max', NaN, 'T_total', NaN, ...
                 'expanded', 0, 'degraded', 0, 'fallback', true, 'success', false, 'nprim', 0);
end