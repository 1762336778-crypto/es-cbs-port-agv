function res = th_astar_ref(map, cfg, Sr, Sc, Gr, Gc, mode)
% TH_ASTAR_REF 对照算法：二维栅格 A*（8 邻域）
%   mode='geom' : 代价 = 几何距离（经典 A*-L）
%   mode='utec' : 代价 = 逐格 UTEC 近似（滚动阻力 + 上坡，A*-S）
% 说明：本函数仅用于第 3 章对照实验，不参与本文方法。
NR = map.NR; NC = map.NC; d = map.d;
g = inf(NR, NC); pr = zeros(NR, NC); pc = zeros(NR, NC); seen = false(NR, NC);
g(Sr, Sc) = 0;
open = [Sr Sc 0];
nb = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
m = cfg.agv.mass_empty; gg = cfg.agv.g;
e_min = m * gg * cfg.agv.mu_roll * d;          % 单位距离能耗下界（用于启发式）
expanded = 0; ok = false;
while ~isempty(open)
    [~, k] = min(open(:,3));
    cur = open(k,:); open(k,:) = [];
    r = cur(1); c = cur(2);
    if seen(r, c), continue; end
    seen(r, c) = true;
    if r == Gr && c == Gc, ok = true; break; end
    expanded = expanded + 1;
    for t = 1:8
        r2 = r + nb(t,1); c2 = c + nb(t,2);
        if r2 < 1 || r2 > NR || c2 < 1 || c2 > NC, continue; end
        if map.obstacle(r2, c2), continue; end
        if nb(t,1) ~= 0 && nb(t,2) ~= 0, step = d*sqrt(2); else, step = d; end
        if strcmpi(mode, 'geom')
            cc = step;
        else
            fac = 1 + map.score(r2, c2) / cfg.terrain.K;
            e_roll = fac * m * gg * cfg.agv.mu_roll * step;
            dh = map.elevation(r2, c2) - map.elevation(r, c);
            e_slope = m * gg * max(dh, 0);
            cc = e_roll + e_slope;
        end
        ng = g(r, c) + cc;
        if ng < g(r2, c2)
            g(r2, c2) = ng; pr(r2, c2) = r; pc(r2, c2) = c;
            h = e_min * hypot(r2 - Gr, c2 - Gc) * d;
            open = [open; r2 c2 ng + h];
        end
    end
end
if ok
    rr = Gr; ccc = Gc; path = [Gr Gc];
    while ~(rr == Sr && ccc == Sc)
        r0 = pr(rr, ccc); c0 = pc(rr, ccc);
        path(end+1, :) = [r0 c0];
        rr = r0; ccc = c0;
    end
    path = flipud(path);
    xy = [(path(:,2) - 0.5)*d, (path(:,1) - 0.5)*d];
    res = struct('success', true, 'xy', xy, 'cost', g(Gr, Gc), 'expanded', expanded);
else
    res = struct('success', false, 'xy', zeros(0,2), 'cost', NaN, 'expanded', expanded);
end
end