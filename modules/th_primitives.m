function [prims, info] = th_primitives(cfg, opt)
% TH_PRIMITIVES  离散运动基元库（大论文 §3.2.1 口径）
%
% 三类基元（与正文 §3.2.1 第(2)点一致）：
%   ① 直行      Δθ = 0，沿当前航向直线运动，位移 L
%   ② 转向      Δθ ≠ 0 且存在位移，几何形式为"纯圆弧"或"直线段 + 圆弧段"
%   ③ 原地转向  d ≈ 0 而 Δθ ≠ 0（差速底盘独有能力）
%
% 反解（正文 §3.2.1 第(3)点三情形）：
%   情形 1  纯直行    : v = L/Tp, ω = 0
%   情形 2  原地转向  : v = 0,  ω = Δθ/Tp
%   情形 3  直线+圆弧 : 先以 v 直行 tl，再以 ω = ±v/R 走弧段，总时长 Tp = (Ls + R|Δθ|)/v
%
% 逐基元执行时长：Tp 由几何与速度/角速度上限反解
%   Tp = max( L_path / v , |Δθ| / ω )，并校验 v ≤ v_max、ω ≤ ω_max
%   —— 这是对正文"固定时长 T"的必要修正（见核对脚本 th_prim_check.m 的结论）
%
% 速度档：sc = 1（正常档）/ 0.5（半速降级档）。半速档几何轨迹不变、时长加倍、速度减半。
%
% 输出：
%   prims{h}  第 h 个航向（1..8）的基元结构体数组
%   info      全库统计与不可行基元清单（绝不静默丢弃）

    if nargin < 2, opt = struct(); end
    if ~isfield(opt, 'speed_scales'), opt.speed_scales = cfg.prim.speed_scales; end
    if ~isfield(opt, 'v_max'),        opt.v_max = cfg.agv.v_max; end
    if ~isfield(opt, 'omega_max'),    opt.omega_max = cfg.agv.omega_max; end
    if ~isfield(opt, 'rot_scale'),    opt.rot_scale = 1; end
    if ~isfield(opt, 'footprint_r'),  opt.footprint_r = 1.5; end   % 车身半宽余量 (m)

    d   = cfg.map.cell_size;
    dt  = cfg.prim.dt;
    na  = cfg.prim.num_angles;
    ar  = cfg.prim.angle_res;

    % ---------- 目标基元表（在航向坐标系下定义）----------
    % kind: 'straight' | 'arc' | 'comb' | 'inplace'
    % Ls=直线段长度(m)  R=圆弧半径(m)  dth=航向变化(rad)
    tg = {
        'straight', 1*d,        0,       0
        'straight', 2*d,        0,       0
        'arc',      0,         12,      +ar
        'arc',      0,          6,      +ar
        'arc',      0,         12,      -ar
        'arc',      0,          6,      -ar
        'comb',     1*d,        6,      +ar
        'comb',     1*d,        6,      -ar
        'inplace',  0,          0,      +ar
        'inplace',  0,          0,      -ar
        'inplace',  0,          0,    +2*ar
        'inplace',  0,          0,    -2*ar
        'inplace',  0,          0,    +4*ar
        'inplace',  0,          0,    -4*ar
    };

    prims = cell(na, 1);
    rejected = struct('heading', {}, 'kind', {}, 'L', {}, 'dth', {}, 'v', {}, 'omega', {}, 'sc', {}, 'reason', {});
    total = 0; n_rej = 0;

    for h = 1:na
        th0 = (h-1)*ar;
        ct = cos(th0); st = sin(th0);
        list = struct([]);
        id = 0;

        for ti = 1:size(tg, 1)
            kind = tg{ti, 1}; Ls0 = tg{ti, 2}; R0 = tg{ti, 3}; dth = tg{ti, 4};

            for si = 1:numel(opt.speed_scales)
                sc = opt.speed_scales(si);
                v_lim = opt.v_max * sc;
                w_lim = opt.omega_max * sc;
                v = 0; w = 0; tl = 0; L = 0; Tp = 0; R = 0; ok = true; reason = '';

                switch kind
                    case 'straight'
                        v = v_lim; w = 0; tl = 0; R = Inf;
                        L  = Ls0;
                        Tp = L / v;
                    case 'arc'
                        R  = R0; w = v_lim / R; v = v_lim;
                        L  = R * abs(dth);
                        Tp = L / v; tl = 0;
                        if abs(w) > w_lim + 1e-9, ok = false; reason = 'ω 超上限'; end
                    case 'comb'
                        R  = R0; v = v_lim; w = v_lim / R;
                        L  = Ls0 + R * abs(dth);
                        Tp = L / v; tl = Ls0 / v;
                        if abs(w) > w_lim + 1e-9, ok = false; reason = 'ω 超上限'; end
                    case 'inplace'
                        R = 0; v = 0; w = sign(dth) * w_lim * opt.rot_scale;
                        L = 0; Tp = abs(dth) / abs(w); tl = 0;
                end

                if v > v_lim + 1e-9, ok = false; reason = 'v 超上限'; end
                if Tp <= 0, ok = false; reason = '时长非正'; end

                if ~ok
                    n_rej = n_rej + 1;
                    rejected(n_rej) = struct('heading', h, 'kind', kind, 'L', L, 'dth', dth, ...
                        'v', v, 'omega', w, 'sc', sc, 'reason', reason);
                    continue;
                end

                % ---------- 数值仿真轨迹（航向坐标系）----------
                N  = max(2, round(Tp / dt) + 1);
                tt = linspace(0, Tp, N)';
                x = zeros(N,1); y = zeros(N,1); th = zeros(N,1);
                th(1) = 0;
                for k = 2:N
                    t_prev = tt(k-1);
                    if t_prev < tl
                        x(k) = x(k-1) + v*cos(th(k-1))*dt;
                        y(k) = y(k-1) + v*sin(th(k-1))*dt;
                        th(k) = th(k-1);
                    else
                        th(k) = th(k-1) + w*dt;
                        x(k) = x(k-1) + v*cos(th(k))*dt;
                        y(k) = y(k-1) + v*sin(th(k))*dt;
                    end
                end
                % 修正终点（消除数值积分残差）
                if strcmp(kind, 'inplace')
                    x(end) = 0; y(end) = 0;
                end
                th_end = dth;

                % 世界坐标（旋转 th0）
                xw = ct*x - st*y; yw = st*x + ct*y;
                traj = [xw, yw, th + th0];

                % 轨迹经过的栅格单元（含车身半宽余量）
                cells = swept_cells(xw, yw, cfg.map.cell_size, opt.footprint_r);

                id = id + 1;
                list(id).id        = id;
                list(id).heading   = h;
                list(id).kind      = kind;
                list(id).dtheta    = dth;
                list(id).R         = R;
                list(id).L         = L;            % 轨迹弧长 (m)
                list(id).T         = Tp;           % 执行时长 (s)
                list(id).v         = v;
                list(id).omega     = w;
                list(id).tl        = tl;
                list(id).speed_scale = sc;
                list(id).a_lat     = abs(v * w);   % 离心加速度 v*ω
                list(id).traj      = traj;
                list(id).pose_end  = [xw(end), yw(end), th0 + th_end];
                list(id).cells     = cells;
            end
        end

        prims{h} = list;
        total = total + numel(list);
    end

    info.num_headings = na;
    info.total        = total;
    info.rejected     = rejected;
    info.n_rejected   = n_rej;
    info.v_max        = opt.v_max;
    info.omega_max    = opt.omega_max;
end

% ---------------- 轨迹扫过的栅格单元（车身半宽近似）----------------
function cells = swept_cells(xw, yw, d, r)
    k = unique(round([xw/d, yw/d]), 'rows', 'stable');
    cells = zeros(0, 2);
    nr = max(1, ceil(r/d));
    for i = 1:size(k, 1)
        for dr = -nr:nr
            for dc = -nr:nr
                cells(end+1, :) = [k(i,1)+dr, k(i,2)+dc]; %#ok<AGROW>
            end
        end
    end
    cells = unique(cells, 'rows');
end
