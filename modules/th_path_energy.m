function [E, aux] = th_path_energy(cfg, map, xy, S, v_cruise)
% TH_PATH_ENERGY 统一口径的能量评估（用于公平比较任意折线/基元路径）
%   与 th_cost 同一物理模型：地形修正滚动阻力 + 坡度（含下坡回收）+ 动能差
%   不含 TARI 惩罚项（安全性由 th_path_audit 单独判定）
% 输入：xy 为 N×2 世界坐标折线；S 载荷；v_cruise 巡航速度（默认 cfg.agv.v_max）
if nargin < 5 || isempty(v_cruise), v_cruise = cfg.agv.v_max; end
g = cfg.agv.g; d = map.d; NR = map.NR; NC = map.NC;
m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
mf = 1 + cfg.payload.alpha_L * S;
E_terr = 0; E_slope = 0; L = 0;
for k = 1:size(xy,1)-1
    p1 = xy(k,:); p2 = xy(k+1,:);
    seg = norm(p2 - p1); L = L + seg;
    n = max(2, ceil(seg / (d/2)));
    xs = linspace(p1(1), p2(1), n); ys = linspace(p1(2), p2(2), n);
    for j = 1:n-1
        ds = hypot(xs(j+1)-xs(j), ys(j+1)-ys(j));
        c1 = max(1, min(NC, round(xs(j)/d)));   r1 = max(1, min(NR, round(ys(j)/d)));
        c2 = max(1, min(NC, round(xs(j+1)/d))); r2 = max(1, min(NR, round(ys(j+1)/d)));
        th_lon = map.slope_lon(r2, c2);
        fac = mf * (1 + map.score(r2, c2) / cfg.terrain.K);
        E_terr = E_terr + fac * cfg.agv.mu_roll * m * g * cos(th_lon) / cfg.agv.eta_drive * ds;
        dh = map.elevation(r2, c2) - map.elevation(r1, c1);
        eg = m * g * dh;
        if eg < 0, eg = cfg.agv.eta_regen * eg; end   % ★ 修订：只回收 eta 比例（原 (1-eta) 方向相反）
        E_slope = E_slope + eg;
    end
end
E_accel = 0.5 * m * (v_cruise - cfg.agv.v_max)^2 / cfg.agv.kappa_n;
E = E_terr + E_slope + E_accel;
aux = struct('L', L, 'E_terrain', E_terr, 'E_slope', E_slope, 'E_accel', E_accel, ...
             'unit', E / max(L, eps), 'm', m, 'm_f', mf);
end