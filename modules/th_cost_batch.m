function R = th_cost_batch(cfg, map, B, x0, y0, S, mode)
% TH_COST_BATCH 批量计算 B 中全部基元的 UTEC 代价与安全判据（一次向量化，按基元分组归约）
% 与 th_cost 逐条计算在数学上完全等价（用于加速搜索，不改变机理）
%
% ★ 2026-11-12 修订（与 th_cost 同步）：
%   ① 下坡再生制动符号修正：E_g(neg) = eta_regen*E_g(neg)（旧版为 (1-eta_regen)*…，方向相反）
%   ② 输出分离 E_phys（物理能量）与 E_pen（TARI 惩罚）；R.E 仍为目标值 = E_phys + E_pen
if nargin < 7 || isempty(mode), mode = 'utec'; end
g = cfg.agv.g; d = map.d; NR = map.NR; NC = map.NC;
m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
mf  = 1 + cfg.payload.alpha_L * S;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
K   = cfg.terrain.K;  Q = cfg.safety.Q;
n   = B.n;

XY = B.traj + [x0, y0];
rc = round(XY / d);
inb = rc(:,1) >= 1 & rc(:,1) <= NC & rc(:,2) >= 1 & rc(:,2) <= NR;
rc(:,1) = min(max(rc(:,1), 1), NC);
rc(:,2) = min(max(rc(:,2), 1), NR);
lin = rc(:,2) + (rc(:,1) - 1) * NR;
obs = map.obstacle(lin);
bad_pt  = ~inb | obs;
bad_prm = accumarray(B.gid, double(bad_pt), [n 1], @max) > 0;

hh = map.elevation(lin); th_lon = map.slope_lon(lin);
th_lat = map.slope_lat(lin); muv = map.friction(lin); Cv = map.score(lin);

dXY = [0 0; diff(XY)];
step = sqrt(sum(dXY.^2, 2)) .* B.scl(B.gid);   % 按各基元的弧长缩放系数还原
step(B.first) = 0;                              % 基元首点不跨基元差分
if strcmpi(mode, 'geom')
    Egeom = accumarray(B.gid, step, [n 1]);
    R = struct('E', Egeom, 'E_phys', Egeom, 'E_pen', zeros(n,1), ...
               'feasible', ~bad_prm, 'eta_max', zeros(n,1), ...
               'margin', inf(n,1), 'bad', bad_prm, 'E_base', Egeom, ...
               'E_terr', Egeom, 'E_slope', zeros(n,1), 'E_accel', zeros(n,1), 'E_TARI', zeros(n,1));
    return;
end

mUse = m; mfUse = mf; isSimple = strcmpi(mode, 'simple');
if isSimple, mUse = cfg.agv.mass_empty; mfUse = 1; end     % simple: 不含载荷耦合
e_roll = (cfg.agv.mu_roll * mUse * g * cos(th_lon) / cfg.agv.eta_drive) .* step;
E_base = accumarray(B.gid, e_roll, [n 1]);
if isSimple
    E_terr = E_base;                                        % simple: 不含地形修正
else
    E_terr = accumarray(B.gid, mfUse * (1 + Cv / K) .* e_roll, [n 1]);
end

dh = [0; diff(hh)]; dh(B.first) = 0;
eg = mUse * g * dh;
eg(eg < 0) = cfg.agv.eta_regen * eg(eg < 0);                % ★ 修订：只回收 eta 比例
E_slope = accumarray(B.gid, eg, [n 1]);

cos_lon = max(cos(th_lon), 0.2);
eta = 2 * hcg * (g * tan(th_lat) + B.a_lat) ./ (cfg.agv.track * g .* cos_lon);
eta_max = accumarray(B.gid, eta, [n 1], @max);

Fx = m * g * (cfg.agv.mu_roll * cos(th_lon) + sin(th_lon));
Fy = m * B.a_lat;
Fz = m * g * cos_lon;
mgn = muv .* Fz - hypot(Fx, Fy);
margin_min = accumarray(B.gid, mgn, [n 1], @min);

E_accel = 0.5 * mUse * (B.v - cfg.agv.v_max).^2 / cfg.agv.kappa_n;
E_TARI = zeros(n, 1);
if ~strcmpi(mode, 'simple')
    if isfield(cfg.safety, 'risk_mode') && cfg.safety.risk_mode
        E_TARI = cfg.safety.w_tari * (max(eta_max, 0) / Q).^cfg.safety.k_tari .* E_base;
    else
        over = eta_max > Q;
        if any(over)
            E_TARI(over) = cfg.safety.w_tari * ((eta_max(over) - Q) / (1 - Q)).^cfg.safety.k_tari .* E_base(over);
        end
    end
end

E_phys = E_terr + E_slope + E_accel;      % 物理能量（可外部核对）
E_pen  = E_TARI;                          % 安全惩罚（非物理）
E      = E_phys + E_pen;                  % 搜索目标

if strcmpi(mode, 'simple')
    feasible = ~bad_prm;
else
    feasible = (~bad_prm) & (eta_max <= Q) & (margin_min >= 0);
end
R = struct('E', E, 'E_phys', E_phys, 'E_pen', E_pen, ...
           'feasible', feasible, 'eta_max', eta_max, ...
           'margin', margin_min, 'bad', bad_prm, 'E_base', E_base, ...
           'E_terr', E_terr, 'E_slope', E_slope, 'E_accel', E_accel, 'E_TARI', E_TARI);
end
