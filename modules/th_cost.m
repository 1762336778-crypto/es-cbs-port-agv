function [E_obj, info] = th_cost(cfg, map, prim, x0, y0, S)
% TH_COST  单条基元的 UTEC 代价与安全判据（小论文版 v1.0）
%
% 输入：cfg / map（th_port_map 输出）/ prim（th_primitives 输出的一条基元）
%       (x0,y0) 基元起点世界坐标（prim.traj 已含航向旋转，此处只做平移）
%       S 载荷状态（0=空载 / 1=单箱 / 2=双箱）
% 输出：E_obj  优化目标（= E_phys + E_pen），供搜索使用
%       info   各项分解与判据，其中 E_phys / E_pen 必须【分开报告】
%
% 代价口径：
%   E_terrain = Σ m_f*(1 + C_terrain/K) * (mu_r*m*g*cos(theta_lon)/eta_d) * ds   [滚动阻力]
%   E_slope   = Σ  m*g*dh (dh>=0) 或 eta_regen*m*g*dh (dh<0)                     [坡度净能量]
%   E_accel   = 0.5*m*(v - v_cruise)^2 / kappa_n                                 [降级代价]
%   E_TARI    = w_tari*((eta_max - Q)/(1-Q))^k * E_base,  (eta_max > Q)          [侧翻惩罚]
%
% ★ 2026-11-12 修订（对应 R7-2 / R8-6）：下坡再生制动的符号
%   旧写法 E_g(neg) = (1-eta_regen)*E_g(neg) 使 eta 越大、抵扣越小，
%   等价于把 eta_regen 当成了"损失比例"，与"回收效率"的定义相反。
%   正确物理：下坡时重力势能释放 |E_g|，其中 eta 比例被回收，其余由制动器耗散，
%   故净能量 = -eta*|E_g| = eta*E_g（E_g<0）。即：
%       E_g(neg) = eta_regen * E_g(neg)
%   实测影响：下坡段抵扣从 70% 降到 30%，含坡地形上的路径能耗整体上升，
%   所有涉及能耗的表格与图必须据此重算。
%
% ★ 2026-11-12 修订（对应 R7-5 / R4-2）：物理能量与惩罚项分离
%   E_phys = E_terrain + E_slope + E_accel   —— 可被外部模型核对的物理量
%   E_pen  = E_TARI                          —— 优化用的人为安全惩罚，不是能耗
%   论文中报告"能耗"一律用 E_phys；E_obj 只用于说明搜索在优化什么。
%
% 安全判据：
%   侧翻：式(2-26) TARI 逐点，取峰值 eta_max 与 Q=0.8（式(2-27)）比较
%   附着：式(2-29) sqrt(Fx^2+Fy^2) <= mu*Fz，返回最小裕度

    g = cfg.agv.g;
    m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    m_f = 1 + cfg.payload.alpha_L * S;
    hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
    Ttr = cfg.agv.track;
    K   = cfg.terrain.K;
    Q   = cfg.safety.Q;

    XY = prim.traj(:, 1:2) + [x0, y0];
    N  = size(XY, 1);

    % ---- 轨迹抽稀（0.02 s -> 约 0.10 s 一个计算点，步长按原始总长等比缩放）----
    Kdec = 5;
    if N > 12
        idx = unique([1:Kdec:N, N])';
    else
        idx = (1:N)';
    end
    Lraw  = sum(sqrt(sum(diff(XY).^2, 2)));
    XYf   = XY(idx, :);
    Ldec  = sum(sqrt(sum(diff(XYf).^2, 2)));
    scl   = 1;
    if Ldec > 0, scl = Lraw / Ldec; end
    XY = XYf;
    N  = size(XY, 1);

    % ---- 单元索引与地形量 ----
    rc = round(XY / map.d);
    rc(:,1) = min(max(rc(:,1), 1), map.NC);
    rc(:,2) = min(max(rc(:,2), 1), map.NR);
    lin = rc(:,2) + (rc(:,1) - 1) * map.NR;      % 手工线性索引（避免 sub2ind 调用开销）
    hh     = map.elevation(lin);
    th_lon = map.slope_lon(lin);
    th_lat = map.slope_lat(lin);
    muv    = map.friction(lin);
    Cv     = map.score(lin);

    % ---- 步长、速度、离心加速度 ----
    ds = [0; sqrt(sum(diff(XY).^2, 2))] * scl;      % 缩放回原始弧长
    if N > 1 && prim.tl < prim.T
        is_arc = ((0:N-1)' * (prim.T/(N-1))) > prim.tl;   % 弧段才有离心加速度
    else
        is_arc = false(N,1);
    end
    a_lat = abs(prim.v * prim.omega) * double(is_arc);

    % ---- ① 滚动阻力基元能耗与地形修正 ----
    e_roll_step = (cfg.agv.mu_roll * m * g * cos(th_lon) / cfg.agv.eta_drive) .* ds;
    E_base    = sum(e_roll_step);
    E_terrain = sum(m_f * (1 + Cv / K) .* e_roll_step);

    % ---- ② 坡度项（重力势能，含下坡回收）----
    dh = [0; diff(hh)];
    E_g = m * g * dh;
    neg = E_g < 0;
    E_g(neg) = cfg.agv.eta_regen * E_g(neg);       % ★ 修订：只回收 eta 比例，不再是 (1-eta)
    E_slope = sum(E_g);

    % ---- ③ 速度偏差（降级）代价 ----
    E_accel = 0.5 * m * (prim.v - cfg.agv.v_max)^2 / cfg.agv.kappa_n;

    % ---- ④ TARI 侧翻判据 ----
    cos_lon = cos(th_lon);
    cos_lon(cos_lon < 0.2) = 0.2;            % 数值保护
    eta = 2 * hcg * (g * tan(th_lat) + a_lat) ./ (Ttr * g .* cos_lon);
    eta_max = max(eta);
    if isfield(cfg.safety, 'risk_mode') && cfg.safety.risk_mode
        % risk_mode：全程连续风险代价。eta=0 -> 0；eta=Q -> w_tari*E_base；超阈自然重罚。
        E_TARI = cfg.safety.w_tari * (max(eta_max, 0) / Q)^cfg.safety.k_tari * E_base;
    elseif eta_max > Q
        E_TARI = cfg.safety.w_tari * ((eta_max - Q) / (1 - Q))^cfg.safety.k_tari * E_base;
    else
        E_TARI = 0;
    end

    % ---- ⑤ 附着校核（式(2-29)）----
    Fx = m * g * (cfg.agv.mu_roll * cos(th_lon) + sin(th_lon));   % 纵向需求（式(3-3) 的合力）
    Fy = m * a_lat;                                              % 横向需求
    Fz = m * g * cos(th_lon);
    margin = muv .* Fz - sqrt(Fx.^2 + Fy.^2);                    % 附着裕度 (N)
    margin_min = min(margin);

    % ---- ⑥ 目标分解：物理能量 / 安全惩罚 ----
    E_phys = E_terrain + E_slope + E_accel;      % 可外部核对的物理能量
    E_pen  = E_TARI;                             % 优化用惩罚项（非物理）
    E_obj  = E_phys + E_pen;                     % 搜索实际最小化的量

    info.E_phys = E_phys;   info.E_pen = E_pen;
    info.E_terrain = E_terrain; info.E_base = E_base;
    info.E_slope = E_slope; info.E_accel = E_accel; info.E_TARI = E_TARI;
    info.eta_max = eta_max; info.attach_margin = margin_min;
    info.mu_min = min(muv); info.C_max = max(Cv);
    info.hcg = hcg; info.m = m; info.m_f = m_f;
    info.tari_ok   = eta_max <= Q;                  % 侧翻判据是否通过
    info.attach_ok = margin_min >= 0;               % 附着判据是否通过
    info.feasible  = info.tari_ok && info.attach_ok;
end
