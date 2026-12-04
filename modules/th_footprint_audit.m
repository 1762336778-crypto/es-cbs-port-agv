function [S, P] = th_footprint_audit(cfg, tracks, opt)
% TH_FOOTPRINT_AUDIT  车体轮廓（footprint）后验复核器 —— 独立的第三方审计，不进规划器
%
%   用途（审稿人 7-4 / 审稿人 4-3）：
%     现有规划器的冲突模型是【点距近似】：顶点冲突判据 ‖p_i(t)-p_j(t)‖₂ ≤ d_safe，
%     跟驰冲突判据 同向 且 ‖·‖₂ ≤ d_follow。它把车当成一个点，不含车体轮廓。
%     本函数把每台车当成【有向矩形】（长 L、宽 W），用分离轴定理（SAT）在连续时间上
%     逐对复核规划解，从而独立地回答："点距模型认为无冲突的解，车体之间真的没碰上吗？"
%
%   ★ 本函数只读 paths，不产生任何约束、不修改任何规划器文件。footprint 尺寸由调用方
%     通过 cfg.footprint（运行时注入）或 opt.L / opt.W 给出，th_config.m 未作任何改动。
%
%   几何模型
%     车体 = 有向矩形 OBB：中心 = 轨迹点，朝向 = 相邻轨迹点的运动方向（atan2(dy,dx)；
%     停等段位移为零，沿用最近一次非零位移的方向）。
%     相交判据 = SAT：两条矩形的 4 条面法线（各 2 条）上若存在一条轴使投影区间无交，
%     则两矩形分离；全部 4 条轴都有交 ⇒ 相交。对凸集这是精确判据。
%     分离距离 = 分离时的【精确欧氏最小距离】：先算 max_k(gap_k) 作下界（任一方向上
%     的投影间隙恒 ≤ 欧氏距离），再只对可能改进下界的样本算顶点-棱精确距离
%     （4×4×2 = 32 组点-线段），顶点对顶点、棱对棱两类最近特征都覆盖。
%     相交时置 0。注：只用 max_k(gap_k) 会在"顶点对顶点"配置下低估距离（实测最多
%     0.37 m），故必须做这一步精确化。
%     穿透深度 = min_k |gap_k|，即分离所需的【最小平移距离 MTD】（对凸多边形，
%     MTD 必沿某条面法线取得，取各面法线所需平移的最小者）。
%
%   时间模型
%     以 cfg.cbs.dt（=0.2 s）为基准步长，取窗口内 0.2 s 的整数倍节点，再把每段等分为
%     opt.sub 份（缺省 10 ⇒ 0.02 s），即在相邻采样之间做线性插值，得到连续时间检查网格。
%     位置一律由轨迹 (t,x,y) 线性插值，停等段自然保持不动。
%
%   两种时间口径（解决"到达后还算不算占路"的分歧）
%     opt.tEnd = 'own'       两车都只在各自 [出发, 到达] 内参与比较（与 th_conflict 一致）
%              = 'makespan'  先到的车原地留守至车队完工时刻（保守口径：停在交接位的车
%                            仍占着车体位，后车经过时照样要复核）
%
%   建模假设（写进报告时必须一并声明）
%     A1 朝向瞬时有效：路口转向表现为矩形瞬时旋转 90°，不含转弯扫掠区。
%        因此本审计给出的是【重叠量的下界】—— 计入转弯扫掠只会让重叠更多，不会更少。
%     A2 车体为刚体矩形，不含后视镜/挂接等外凸件。
%     A3 车型同构（全部车同一 L×W）。
%
% 输入
%   cfg      配置（读取 cfg.cbs.dt；可选 cfg.footprint.length/.width）
%   tracks   1×N cell，每项为
%               · th_astar 系列返回的结构（需含 .xy 与 .ttrace），或
%               · Np×3 数值矩阵 [t x y]，或
%               · Np×2 数值矩阵 [x y]（按 opt.dt 等间隔赋时间，仅用于快速试算）
%   opt      .L .W（车体长宽 m，优先于 cfg.footprint）
%            .dt（基准步长 s，缺省 cfg.cbs.dt）；.sub（每 dt 细分份数，缺省 10）
%            .tol（SAT 判相交容差，缺省 1e-9）；.tEnd（'own' | 'makespan'）
%            .vEps（判"运动/静止"的速度阈值 m/s，缺省 0.1）
%
% 输出
%   S   解级汇总：nPairs / nCmp / nOverlap / minSep / depth / dcMaxOverlap /
%       nOvStatic（至少一方静止的重叠对数）/ firstOverlapT / lastOverlapT …
%   P   1×(N(N-1)/2) 车对级明细：i, j, comparable, minSep, overlap, tFirst, tLast,
%       ovDur, nOv, depth, minCenter, dcMaxOverlap, spd1, spd2, ovMovingFrac,
%       nSamples, tMinSep
%
% 参见：run_fp_paths.m（重跑并落盘 paths）、run_footprint_audit.m（汇总出表）

    if nargin < 3 || isempty(opt), opt = struct(); end

    [Lb, Wb] = fp_dims(cfg, opt);
    if ~isfield(opt,'dt')   || isempty(opt.dt),   opt.dt   = cfg.cbs.dt; end
    if ~isfield(opt,'sub')  || isempty(opt.sub),  opt.sub  = 10; end
    if ~isfield(opt,'tol')  || isempty(opt.tol),  opt.tol  = 1e-9; end
    if ~isfield(opt,'tEnd') || isempty(opt.tEnd), opt.tEnd = 'own'; end
    if ~isfield(opt,'vEps') || isempty(opt.vEps), opt.vEps = 0.1; end

    dt  = opt.dt;
    sub = max(1, round(opt.sub));
    hl  = Lb / 2;
    hw  = Wb / 2;
    dtf = dt / sub;

    N = numel(tracks);
    TRK = cell(1, N);  HED = cell(1, N);  SPD = cell(1, N);  okv = false(1, N);
    for i = 1:N
        TRK{i} = as_track(tracks{i}, dt);
        if ~isempty(TRK{i}) && size(TRK{i},1) >= 2
            [HED{i}, SPD{i}] = seg_kin(TRK{i});
            okv(i) = true;
        end
    end

    % ---- 'makespan'：先到的车原地留守至车队完工时刻（位置不变，补一个终点时刻）----
    if strcmpi(opt.tEnd, 'makespan')
        tEndAll = 0;
        for i = 1:N
            if okv(i), tEndAll = max(tEndAll, TRK{i}(end,1)); end
        end
        for i = 1:N
            if okv(i) && TRK{i}(end,1) < tEndAll - 1e-9
                TRK{i} = [TRK{i}; tEndAll, TRK{i}(end,2), TRK{i}(end,3)];
                [HED{i}, SPD{i}] = seg_kin(TRK{i});
            end
        end
    end

    % ---- 逐对复核 ----
    P = repmat(mkpair(0,0), 1, 0);
    for i = 1:N-1
        for j = i+1:N
            q = mkpair(i, j);
            if ~(okv(i) && okv(j))
                P(end+1) = q; %#ok<AGROW>
                continue;
            end
            t1 = TRK{i}(:,1);  t2 = TRK{j}(:,1);
            tS = max(t1(1), t2(1));
            tE = min(t1(end), t2(end));
            if ~(tE > tS + 1e-9)
                P(end+1) = q; %#ok<AGROW>       % 两车在时间上不共存
                continue;
            end

            tf = fine_grid(tS, tE, dt, sub);
            x1 = interp1(t1, TRK{i}(:,2), tf, 'linear');
            y1 = interp1(t1, TRK{i}(:,3), tf, 'linear');
            x2 = interp1(t2, TRK{j}(:,2), tf, 'linear');
            y2 = interp1(t2, TRK{j}(:,3), tf, 'linear');

            b1 = bin_idx(tf, t1);  b2 = bin_idx(tf, t2);
            a1 = HED{i}(b1);       a2 = HED{j}(b2);
            w1 = SPD{i}(b1);       w2 = SPD{j}(b2);

            [sep, depth] = obb_pair(x1, y1, a1, x2, y2, a2, hl, hw, opt.tol);
            dc   = hypot(x1 - x2, y1 - y2);
            isOv = sep <= opt.tol;

            q.comparable = true;
            q.nSamples   = numel(tf);
            [q.minSep, kmin] = min(sep);
            q.tMinSep    = tf(kmin);
            q.minCenter  = min(dc);
            q.overlap    = any(isOv);
            if q.overlap
                kov = find(isOv);
                q.nOv    = numel(kov);
                q.tFirst = tf(kov(1));
                q.tLast  = tf(kov(end));
                q.ovDur  = (kov(end) - kov(1)) * dtf;
                q.depth  = max(depth(kov));
                q.dcMaxOverlap = max(dc(kov));
                q.spd1 = w1(kov(1));
                q.spd2 = w2(kov(1));
                q.ovMovingFrac = mean(w1(kov) > opt.vEps & w2(kov) > opt.vEps);
                q.static = (w1(kov(1)) <= opt.vEps) || (w2(kov(1)) <= opt.vEps);
                % 车头夹角（0=同向，180=迎头），用于判定重叠的几何机制
                q.dAng = abs(mod(a1(kov(1)) - a2(kov(1)) + pi, 2*pi) - pi) * 180/pi;
            end
            P(end+1) = q; %#ok<AGROW>
        end
    end

    % ---- 解级汇总 ----
    cmp = [P.comparable];
    S = struct('nCars', N, 'nPairs', numel(P), 'nCmp', sum(cmp), ...
               'nOverlap', sum([P(cmp).overlap]), 'nOvStatic', sum([P(cmp).static]), ...
               'L', Lb, 'W', Wb, 'dt', dt, 'dtFine', dtf, 'tEnd', opt.tEnd, ...
               'minSep', NaN, 'minSepIJ', [NaN NaN], 'tMinSep', NaN, ...
               'depth', 0, 'minCenter', NaN, 'dcMaxOverlap', NaN, ...
               'nOvSamples', 0, 'ovDurTotal', 0, 'firstOverlapT', NaN, 'lastOverlapT', NaN);
    if any(cmp)
        Q = P(cmp);
        [S.minSep, kb] = min([Q.minSep]);
        S.minSepIJ  = [Q(kb).i, Q(kb).j];
        S.tMinSep   = Q(kb).tMinSep;
        S.depth     = max([Q.depth]);
        S.minCenter = min([Q.minCenter]);
        nov = [Q.overlap];
        if any(nov)
            R = Q(nov);
            S.dcMaxOverlap   = max([R.dcMaxOverlap]);
            S.firstOverlapT  = min([R.tFirst]);
            S.lastOverlapT   = max([R.tLast]);
            S.nOvSamples     = sum([R.nOv]);
            S.ovDurTotal     = sum([R.ovDur]);
        end
    end
    S.anyOverlap = S.nOverlap > 0;
end

% ==================== 局部函数 ====================

function q = mkpair(i, j)
    q = struct('i', i, 'j', j, 'comparable', false, 'minSep', NaN, ...
               'overlap', false, 'tFirst', NaN, 'tLast', NaN, 'ovDur', 0, 'nOv', 0, ...
               'depth', 0, 'minCenter', NaN, 'dcMaxOverlap', NaN, ...
               'spd1', NaN, 'spd2', NaN, 'ovMovingFrac', NaN, 'static', false, ...
               'dAng', NaN, 'nSamples', 0, 'tMinSep', NaN);
end

function [Lb, Wb] = fp_dims(cfg, opt)
% 车体长宽：opt.L/.W 优先，其次 cfg.footprint.length/.width；
% 都没有时给 8.0 × 3.0 m（双箱 68 t 重载 AGV 的典型外形，假设值 —— 见报告 §尺寸依据）
    Lb = 8.0;  Wb = 3.0;
    if isfield(cfg,'footprint')
        if isfield(cfg.footprint,'length') && ~isempty(cfg.footprint.length)
            Lb = cfg.footprint.length;
        end
        if isfield(cfg.footprint,'width') && ~isempty(cfg.footprint.width)
            Wb = cfg.footprint.width;
        end
    end
    if isfield(opt,'L') && ~isempty(opt.L), Lb = opt.L; end
    if isfield(opt,'W') && ~isempty(opt.W), Wb = opt.W; end
end

function trk = as_track(p, dt)
% 统一成 [t x y]（严格单调时刻，已删重合时刻）
    trk = [];
    if isstruct(p)
        if isfield(p,'xy') && isfield(p,'ttrace') && ~isempty(p.xy) && ...
                numel(p.ttrace) == size(p.xy,1) && numel(p.ttrace) >= 2
            trk = [p.ttrace(:), p.xy(:,1), p.xy(:,2)];
        end
    elseif isnumeric(p) && size(p,2) >= 3
        trk = p(:, 1:3);
    elseif isnumeric(p) && size(p,2) == 2 && size(p,1) >= 2
        trk = [(0:size(p,1)-1)' * dt, p(:,1), p(:,2)];
    end
    if isempty(trk), return; end
    trk = double(trk);
    trk = trk(all(isfinite(trk), 2), :);
    if size(trk,1) < 2, trk = []; return; end
    [~, ia] = unique(trk(:,1), 'first');
    trk = trk(sort(ia), :);
    if size(trk,1) < 2, trk = []; end
end

function [ang, spd] = seg_kin(trk)
% 逐段朝向与速度（段 = 相邻轨迹点）；零位移段沿用最近一次非零位移的方向
    dx = diff(trk(:,2));  dy = diff(trk(:,3));  dt = diff(trk(:,1));
    Ls = hypot(dx, dy);
    ang = atan2(dy, dx);
    spd = Ls ./ max(dt, 1e-12);
    valid = Ls > 1e-9;
    if ~any(valid)
        ang(:) = 0;  return;
    end
    last = NaN;
    for k = 1:numel(ang)
        if valid(k)
            last = ang(k);
        elseif ~isnan(last)
            ang(k) = last;
        end
    end
    if any(isnan(ang))
        fv = find(valid, 1, 'first');
        ang(1:fv-1) = ang(fv);
    end
end

function b = bin_idx(tf, te)
% tf 中各时刻所属的轨迹"段"编号（te 严格递增）
    b = discretize(tf, te);
    b(isnan(b)) = 1;
    b = min(max(b, 1), numel(te) - 1);
end

function tf = fine_grid(tS, tE, dt, sub)
% 0.2 s 基准节点 + 段内等分（相邻采样之间线性插值 ⇒ 连续时间检查）
    base = (ceil(tS/dt - 1e-9):1:floor(tE/dt + 1e-9))' * dt;
    base = unique([tS; base(base > tS + 1e-9 & base < tE - 1e-9); tE]);
    if numel(base) < 2
        tf = [tS; tE];  return;
    end
    n = numel(base);
    tf = zeros((n-1)*sub + 1, 1);
    k = 0;
    for q = 1:n-1
        seg = linspace(base(q), base(q+1), sub + 1);
        seg(end) = [];
        tf(k + (1:sub)) = seg(:);
        k = k + sub;
    end
    tf(k+1) = base(end);
end

function [sep, depth] = obb_pair(x1, y1, a1, x2, y2, a2, hl, hw, tol)
% 两组有向矩形逐时刻：SAT 判相交 + 分离时取精确欧氏距离 + 相交时给 MTD
    c1 = cos(a1);  s1 = sin(a1);
    c2 = cos(a2);  s2 = sin(a2);

    X1 = [x1 + hl*c1 - hw*s1, x1 - hl*c1 - hw*s1, x1 - hl*c1 + hw*s1, x1 + hl*c1 + hw*s1];
    Y1 = [y1 + hl*s1 + hw*c1, y1 - hl*s1 + hw*c1, y1 - hl*s1 - hw*c1, y1 + hl*s1 - hw*c1];
    X2 = [x2 + hl*c2 - hw*s2, x2 - hl*c2 - hw*s2, x2 - hl*c2 + hw*s2, x2 + hl*c2 + hw*s2];
    Y2 = [y2 + hl*s2 + hw*c2, y2 - hl*s2 + hw*c2, y2 - hl*s2 - hw*c2, y2 + hl*s2 - hw*c2];

    AX = [c1, -s1, c2, -s2];
    AY = [s1,  c1, s2,  c2];

    gmax = -inf(numel(x1), 1);
    for k = 1:4
        p1 = X1 .* AX(:,k) + Y1 .* AY(:,k);
        p2 = X2 .* AX(:,k) + Y2 .* AY(:,k);
        g  = max(min(p2,[],2) - max(p1,[],2), min(p1,[],2) - max(p2,[],2));
        gmax = max(gmax, g);
    end

    isOv = gmax <= tol;
    sep  = gmax;                    % 未精确化的样本保留 SAT 下界（恒 ≤ 真值）
    sep(isOv) = 0;
    depth = max(-gmax, 0);          % MTD = min_k |gap_k| = -max_k gap_k
    depth(~isOv) = 0;
    depth(depth == 0) = 0;          % 把 IEEE 负零归一为 +0（否则报告里出现 -0.00）

    % ---- 分离样本：按下界升序，只对可能改进当前最小值的样本算精确距离 ----
    idx = find(~isOv);
    if ~isempty(idx)
        [gs, ord] = sort(gmax(idx));
        idx = idx(ord);
        best = inf;  k0 = 1;
        while k0 <= numel(idx)
            if gs(k0) >= best, break; end        % 余下样本的下界已不小于已知最小值
            k1  = min(k0 + 255, numel(idx));
            sel = idx(k0:k1);
            sel = sel(gmax(sel) < best);
            if ~isempty(sel)
                dv = exact_dist(X1, Y1, X2, Y2, sel);
                sep(sel) = dv;
                best = min(best, min(dv));
            end
            k0 = k1 + 1;
        end
    end
end

function d = exact_dist(X1, Y1, X2, Y2, sel)
% 顶点-棱精确最小距离（32 组点-线段），sel 为样本索引
    d = inf(numel(sel), 1);
    for dir = 1:2
        if dir == 1, PX = X1(sel,:); PY = Y1(sel,:); QX = X2(sel,:); QY = Y2(sel,:);
        else,        PX = X2(sel,:); PY = Y2(sel,:); QX = X1(sel,:); QY = Y1(sel,:);
        end
        for kc = 1:4
            px = PX(:,kc);  py = PY(:,kc);
            for ke = 1:4
                ke2 = mod(ke, 4) + 1;
                d = min(d, pt_seg(px, py, QX(:,ke), QY(:,ke), QX(:,ke2), QY(:,ke2)));
            end
        end
    end
end

function d = pt_seg(px, py, ax, ay, bx, by)
% 点到线段的欧氏距离（向量化）
    vx = bx - ax;  vy = by - ay;
    wx = px - ax;  wy = py - ay;
    vv = vx.*vx + vy.*vy;
    t = zeros(size(px));
    ok = vv > 1e-18;
    t(ok) = (wx(ok).*vx(ok) + wy(ok).*vy(ok)) ./ vv(ok);
    t = min(max(t, 0), 1);
    d = hypot(px - (ax + t.*vx), py - (ay + t.*vy));
end
