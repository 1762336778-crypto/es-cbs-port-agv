function res = th_astar_st(cfg, map, start_rc, goal_rc, S, opt)
% TH_ASTAR_ST  时空 A*（标准 CBS 的低层求解器，第四章实验补充新增）
%
% 与 th_astar（ES-A*）的区别——**只换搜索目标，问题定义完全一致**：
%   th_astar   : 代价 = UTEC 能耗；时间只是顺带量；"等待"由高层让行提供
%   th_astar_st: 代价 = 到达时刻；能耗只是顺带量；"等待"由低层自带
% 共用项（= 这道题本身）：同一地图、同一运动基元库、同一 UTEC 口径 th_cost、
%   同一可行性判据（附着 + 侧翻/TARI + 半速降级）、同一时空禁入约束 opt.ban。
%
% 状态：(r,c,航向) —— 与 th_astar 同为空间状态，**不引入时间维**。
%   支配剪枝：同一空间状态到达时刻越早越优（早到状态可模拟晚到状态的一切后续
%   行为，等待开销不超过），故每格只需保留最早到达时刻。
%   代价：搜完后按 th_astar 同一段重建代码逐基元调 th_cost 累加（后验），
%   因此 CBS 的能耗与 ES-CBS 落在同一口径上。

    if nargin < 6, opt = struct(); end
    if ~isfield(opt, 'max_expand'), opt.max_expand = cfg.solver.max_expand; end
    if ~isfield(opt, 'verbose'),    opt.verbose = false; end
    if ~isfield(opt, 'safety'),     opt.safety = true; end
    if ~isfield(opt, 'degrade'),    opt.degrade = true; end
    if ~isfield(opt, 'ban'),        opt.ban = []; end
    if ~isfield(opt, 'dt') || isempty(opt.dt), opt.dt = 1.0; end        % 等待步长(s)
    if ~isfield(opt, 'max_wait') || isempty(opt.max_wait), opt.max_wait = 600; end  % 单次最大等待(s)

    % ---- 与 th_astar 一致的 ban 预处理（含 t_off 平移）----
    if isfield(opt,'t_off') && ~isempty(opt.t_off) && opt.t_off ~= 0 && ~isempty(opt.ban)
        for ib = 1:numel(opt.ban)
            opt.ban(ib).t1 = opt.ban(ib).t1 - opt.t_off;
            opt.ban(ib).t2 = opt.ban(ib).t2 - opt.t_off;
        end
    end
    if ~isempty(opt.ban), opt.ban = th_ban_prep(map, opt.ban); end

    d = map.d; NR = map.NR; NC = map.NC; na = cfg.prim.num_angles; ar = cfg.prim.angle_res;

    prims = th_primitives(cfg);
    Bh = cell(1, na);
    for hb = 1:na, Bh{hb} = th_primitives_batch(cfg, {prims{hb}}); end

    x0 = start_rc(2)*d; y0 = start_rc(1)*d;
    xg = goal_rc(2)*d;  yg = goal_rc(1)*d;
    h0 = mod(round(atan2(yg - y0, xg - x0)/ar), na) + 1;

    % ---- 时间下界启发：走到目标最少要几步 × 最短基元时长 ----
    T_min = inf;
    for hb = 1:na
        for q = 1:numel(prims{hb})
            if prims{hb}(q).T > 1e-9, T_min = min(T_min, prims{hb}(q).T); end
        end
    end
    if ~isfinite(T_min) || T_min <= 0, T_min = 1e-3; end
    dfield = bfs_field(map.obstacle, goal_rc(1), goal_rc(2));
    hval = dfield * T_min;
    hval(~isfinite(hval)) = inf;
    if ~isfinite(dfield(start_rc(1), start_rc(2))), res = fail_res(); return; end

    % ---- 状态表（三维空间状态；gcost 存【到达时刻】）----
    gcost = inf(NR, NC, na);
    tdep  = nan(NR, NC, na);          % 进入该状态时的出发时刻（重建 ttrace 用）
    posx  = nan(NR, NC, na); posy = nan(NR, NC, na);
    stx   = nan(NR, NC, na); sty  = nan(NR, NC, na);
    parr = zeros(NR, NC, na, 'int16'); parc = zeros(NR, NC, na, 'int16');
    parh = zeros(NR, NC, na, 'int16'); parp = zeros(NR, NC, na, 'int16');
    done = false(NR, NC, na);

    % ---- 开放表：预分配 + 计数缩容（避免 oL(last)=[] 的 O(n^2) 拷贝）----
    cap = 4096;
    or_ = zeros(cap,1); oc_ = zeros(cap,1); oh_ = zeros(cap,1);
    of_ = zeros(cap,1); og_ = zeros(cap,1);
    nq = 1;
    or_(1) = start_rc(1); oc_(1) = start_rc(2); oh_(1) = h0;
    og_(1) = 0; of_(1) = hval(start_rc(1), start_rc(2));

    gcost(start_rc(1), start_rc(2), h0) = 0;
    tdep(start_rc(1), start_rc(2), h0) = 0;
    posx(start_rc(1), start_rc(2), h0) = x0; posy(start_rc(1), start_rc(2), h0) = y0;
    stx(start_rc(1), start_rc(2), h0) = x0;  sty(start_rc(1), start_rc(2), h0) = y0;

    expanded = 0; n_deg = 0; found = false; gr = 0; gc = 0; gh = 0;
    n_wait = 0;

    while nq >= 1
        [~, k] = min(of_(1:nq));
        r = or_(k); c = oc_(k); hh = oh_(k); fk = of_(k); gk = og_(k);
        or_(k) = or_(nq); oc_(k) = oc_(nq); oh_(k) = oh_(nq); of_(k) = of_(nq); og_(k) = og_(nq);
        nq = nq - 1;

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
        tc = gcost(r,c,hh);                     % 当前时刻就是 g

        [~, ok, nr, nc, nh, deg, use_i, pex, pey] = ...
            eval_heading(cfg, map, prims{hh}, xc, yc, S, d, NR, NC, na, opt, Bh, hh);
        n_deg = n_deg + sum(deg(ok));

        if opt.verbose
            fprintf('  exp %5d: cell(%3d,%3d) h=%d t=%.1f s  ok=%2d/%2d  open=%d\n', ...
                expanded, r, c, hh, tc, sum(ok), numel(ok), nq);
        end

        idx = find(ok);
        for ii = 1:numel(idx)
            i2 = idx(ii);
            pu = prims{hh}(use_i(i2));
            t_dep = tc;
            if ~isempty(opt.ban)
                t_dep = first_free_time(cfg, map, opt.ban, pu, xc, yc, tc, opt.dt, opt.max_wait);
                if ~isfinite(t_dep), continue; end
            end
            if t_dep > tc + 1e-9, n_wait = n_wait + 1; end
            t_arr = t_dep + pu.T;
            if t_arr < gcost(nr(i2), nc(i2), nh(i2)) - 1e-9
                gcost(nr(i2), nc(i2), nh(i2)) = t_arr;
                tdep(nr(i2), nc(i2), nh(i2))  = t_dep;
                parr(nr(i2), nc(i2), nh(i2)) = int16(r);
                parc(nr(i2), nc(i2), nh(i2)) = int16(c);
                parh(nr(i2), nc(i2), nh(i2)) = int16(hh);
                parp(nr(i2), nc(i2), nh(i2)) = int16(use_i(i2));
                posx(nr(i2), nc(i2), nh(i2)) = pex(i2);
                posy(nr(i2), nc(i2), nh(i2)) = pey(i2);
                stx(nr(i2), nc(i2), nh(i2))  = xc;
                sty(nr(i2), nc(i2), nh(i2))  = yc;
                if nq + 1 > cap
                    cap = cap * 2;
                    or_(cap,1) = 0; oc_(cap,1) = 0; oh_(cap,1) = 0; of_(cap,1) = 0; og_(cap,1) = 0;
                end
                nq = nq + 1;
                or_(nq) = nr(i2); oc_(nq) = nc(i2); oh_(nq) = nh(i2);
                og_(nq) = t_arr;  of_(nq) = t_arr + hval(nr(i2), nc(i2));
            end
        end
    end

    if ~found
        [xy, okf] = bfs_path(map.obstacle, start_rc, goal_rc, d);
        res = fail_res();
        res.fallback = true; res.success = okf; res.xy = xy;
        res.vtrace = []; res.atrace = [];
        res.expanded = expanded; res.degraded = n_deg; res.n_wait = n_wait;
        return;
    end

    % ---- 重建：与 th_astar.m 的 L144-175 同一套代码（保证能耗口径一致）----
    chain = [];
    rr = gr; cc = gc; hhh = gh;
    while ~(rr == start_rc(1) && cc == start_rc(2) && hhh == h0)
        pp = parp(rr,cc,hhh);
        if pp == 0, break; end
        chain = [int16([rr cc hhh pp parh(rr,cc,hhh)]); chain]; %#ok<AGROW>
        rr2 = parr(rr,cc,hhh); cc2 = parc(rr,cc,hhh); hh2 = parh(rr,cc,hhh);
        rr = double(rr2); cc = double(cc2); hhh = double(hh2);
    end

    xy = [x0 y0]; vv = []; at = []; ttv = []; E_tot = 0; eta_max = 0; T_tot = 0;
    for i = 1:size(chain,1)
        rn = double(chain(i,1)); cn = double(chain(i,2)); hn = double(chain(i,3));
        hp = double(chain(i,5));
        pr = prims{hp};
        p = pr(double(chain(i,4)));
        px = stx(rn,cn,hn); py = sty(rn,cn,hn);
        if ~isfinite(px) || ~isfinite(py), px = x0; py = y0; end
        td = tdep(rn,cn,hn);
        if ~isfinite(td), td = T_tot; end
        idle = td - T_tot;                     % 本段前的等待时长（重建时空隙）
        if idle > 1e-9
            xy = [xy; x0*0 + px, y0*0 + py]; %#ok<AGROW>   % 停车点（原地不动）
            vv = [vv; 0]; at = [at; 0]; %#ok<AGROW>
            ttv = [ttv; td]; %#ok<AGROW>
        end
        [Et, io] = th_cost(cfg, map, p, px, py, S);
        xy = [xy; p.traj(:,1:2) + [px py]]; %#ok<AGROW>
        if isempty(vv), vv = p.v * ones(1,1); end
        vv = [vv; repmat(p.v, size(p.traj,1), 1)]; %#ok<AGROW>
        if isempty(at), at = abs(p.v * p.omega); end
        at = [at; repmat(abs(p.v * p.omega), size(p.traj,1), 1)]; %#ok<AGROW>
        E_tot = E_tot + Et; eta_max = max(eta_max, io.eta_max);
        ttv = [ttv; td + linspace(0, p.T, size(p.traj,1))']; %#ok<AGROW>
        T_tot = td + p.T;
    end

    res = struct('xy', xy, 'vtrace', vv, 'atrace', at, 'ttrace', [0; ttv], ...
                 'E_total', E_tot, 'eta_max', eta_max, 'T_total', T_tot, ...
                 'expanded', expanded, 'degraded', n_deg, 'fallback', false, 'success', true, ...
                 'nprim', size(chain,1), 'n_wait', n_wait);
end

% ================= 最早可行出发时刻（低层自带的“等待”）=================
function t = first_free_time(cfg, map, ban, p, x0, y0, t0, dt, max_wait)
% 从 t0 开始按 dt 步长试探，返回使该基元全程避开禁入窗的最早出发时刻；
% 整个窗口内都不可行则返回 inf（该方向/该时刻不可用）。
    t = inf;
    nstep = floor(max_wait / dt + 1e-9);
    for m = 0:nstep
        tc = t0 + m*dt;
        if th_ban_filter(cfg, map, ban, p, 1, true, x0, y0, tc)
            t = tc; return;
        end
    end
end

% ================= 单航向下全部基元的可行性与代价（照抄 th_astar）=================
function [cost, ok, nr, nc, nh, deg, use_i, pex, pey] = eval_heading(cfg, map, plist, x0, y0, S, d, NR, NC, na, opt, Bh, hh)
    n = numel(plist);
    cost = inf(n,1); ok = false(n,1); deg = false(n,1);
    nr = zeros(n,1); nc = zeros(n,1); nh = zeros(n,1);
    use_i = zeros(n,1); pex = zeros(n,1); pey = zeros(n,1);
    visited = false(n,1);
    UB = []; FB = [];
    if ~isempty(Bh) && hh <= numel(Bh) && ~isempty(Bh{hh})
        Rb = th_cost_batch(cfg, map, Bh{hh}, x0, y0, S, 'utec');
        UB = Rb.E;
        if opt.safety, FB = Rb.feasible; else, FB = ~Rb.bad; end
        if ~opt.degrade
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
    [E, io] = th_cost(cfg, map, prim, x0, y0, S);
    if isfield(io,'feasible'), ok = io.feasible; else, ok = ~io.bad; end
    if ~opt.safety, ok = true; end
end

function blk = cells_blocked(map, prim, x0, y0)
    P = prim.traj(:,1:2) + [x0 y0];
    rr = round(P(:,2)/map.d); cc = round(P(:,1)/map.d);
    rr = min(max(rr,1), map.NR); cc = min(max(cc,1), map.NC);
    blk = any(map.obstacle(sub2ind([map.NR map.NC], rr, cc)));
end

function F = bfs_field(obst, r0, c0)
    [NR, NC] = size(obst);
    F = inf(NR, NC);
    if obst(r0,c0), return; end
    F(r0,c0) = 0;
    q = zeros(NR*NC, 1); qr = zeros(NR*NC,1); qc = zeros(NR*NC,1);
    q(1) = 4; qr(1) = r0; qc(1) = c0;
    head = 1; tail = 1;
    dirs = [1 0; -1 0; 0 1; 0 -1; 1 1; 1 -1; -1 1; -1 -1];
    while head <= tail
        rr = qr(head); cc = qc(head); head = head + 1;
        for t = 1:8
            r2 = rr + dirs(t,1); c2 = cc + dirs(t,2);
            if r2 < 1 || r2 > NR || c2 < 1 || c2 > NC, continue; end
            if obst(r2,c2) || isfinite(F(r2,c2)), continue; end
            F(r2,c2) = F(rr,cc) + 1;
            tail = tail + 1; qr(tail) = r2; qc(tail) = c2;
        end
    end
    q = q; %#ok<NASGU>
end

function [xy, ok] = bfs_path(obst, start_rc, goal_rc, d)
    F = bfs_field(obst, goal_rc(1), goal_rc(2));
    r = start_rc(1); c = start_rc(2);
    xy = [c*d r*d];
    ok = isfinite(F(r,c));
    if ~ok, return; end
    dirs = [1 0; -1 0; 0 1; 0 -1; 1 1; 1 -1; -1 1; -1 -1];
    guard = 0;
    while ~(r == goal_rc(1) && c == goal_rc(2)) && guard < numel(obst)
        guard = guard + 1;
        best = inf; br = r; bc = c;
        for t = 1:8
            r2 = r + dirs(t,1); c2 = c + dirs(t,2);
            if r2 < 1 || r2 > size(obst,1) || c2 < 1 || c2 > size(obst,2), continue; end
            if F(r2,c2) < best, best = F(r2,c2); br = r2; bc = c2; end
        end
        if ~isfinite(best), ok = false; return; end
        r = br; c = bc;
        xy = [xy; c*d r*d]; %#ok<AGROW>
    end
end

function res = fail_res()
    res = struct('xy', [], 'vtrace', [], 'atrace', [], 'ttrace', [], ...
                 'E_total', NaN, 'eta_max', NaN, 'T_total', NaN, ...
                 'expanded', 0, 'degraded', 0, 'fallback', true, 'success', false, ...
                 'nprim', 0, 'n_wait', 0);
end
