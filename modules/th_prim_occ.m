function [cell_lin, trel] = th_prim_occ(cfg, map, p, x0, y0, dt)
% TH_PRIM_OCC  基元占用模板（正文 §4.3.1(2)，式(4-15)）
%
%   把一个运动基元展开为「依次压过哪些单元 + 各自在什么相对时刻」，
%   供时空一致性检查（式4-18）与三类冲突检测（算法 4-2）查表使用。
%
%   ★ 基元的执行时长【不是常数】：th_primitives 按 Tp = max(L/v, |dθ|/ω)
%     逐基元反解（半速档几何不变、时长加倍），因此模板必须按各基元自带的
%     traj 与 T 生成，不能用 cfg.prim.T 统一处理。
%
%   采样方式：轨迹点 traj（N×3：x,y,θ）在时长 T 内等间隔，
%     按长度 dt 的时间片归并，每片取其中间采样点所在单元，
%     时间片数为 ceil(T/dt)。
%
% 输入
%   cfg       th_config()（提供 dt 缺省值）
%   map       th_port_map() 输出（提供 d / NR / NC，与 th_astar 同口径）
%   p         单个基元（th_primitives 输出的一项，含 traj 与 T）
%   x0, y0    基元起点的世界坐标（m）
%   dt        时间片长度（s），缺省 cfg.cbs.dt
%
% 输出
%   cell_lin  1×m 绝对单元线性索引（lin = (c-1)*NR + r，与 th_astar 同口径）
%   trel      1×m 相对时刻（s），自基元起点计

    if nargin < 6 || isempty(dt), dt = cfg.cbs.dt; end
    d = map.d; NR = map.NR; NC = map.NC;

    tr = p.traj;  T = p.T;  n = size(tr,1);
    if n < 2 || ~isfinite(T) || T <= 0
        cell_lin = [];  trel = [];  return;
    end

    xs = tr(:,1) + x0;   ys = tr(:,2) + y0;
    ts = linspace(0, T, n)';

    rs = round(ys/d);  cs = round(xs/d);
    ok = rs >= 1 & rs <= NR & cs >= 1 & cs <= NC;

    nb  = max(1, ceil(T/dt - 1e-9));
    bin = min(nb, floor(ts/dt) + 1);            % 每个采样点所属时间片

    cell_lin = zeros(1,nb);  trel = zeros(1,nb);  m = 0;
    for b = 1:nb
        sel = find(bin == b & ok);
        if isempty(sel), continue; end            % 该片无合法采样点 -> 跳过（不产出非法单元）
        k = sel(max(1, round(numel(sel)/2)));     % 取该片中间采样点
        m = m + 1;
        cell_lin(m) = (cs(k)-1)*NR + rs(k);
        trel(m)     = ts(k);
    end
    cell_lin = cell_lin(1:m);  trel = trel(1:m);
end
