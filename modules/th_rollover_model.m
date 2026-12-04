function out = th_rollover_model(cfg, map, xy, S, opt)
%TH_ROLLOVER_MODEL  刚体横向载荷转移（lateral load transfer）独立侧翻模型
%
% 用途：与式(2-26) TARI 做独立对照（R3-2 / R7-3 / R8-4 / R8-10）。
% ★ 本文件与 modules/th_path_audit.m 的 TARI 表达式**没有任何共享代码**：
%   不调用它、不复制它的表达式；模型由下面这份侧倾平面刚体受力推导独立得到。
%
% ------------------------------------------------------------------
% 推导（准静态，侧倾平面二维，取外侧轮接地线为矩心）
% ------------------------------------------------------------------
% 1) 整车拆成簧上质量 m_s 与簧下质量 m_u，各有自己的重心高度 h_s、h_u：
%        m = m_s + m_u,        m_u = chi_u * m          （chi_u 为簧下质量比例）
%        m*h_cg = m_u*h_u + m_s*h_s                      （h_cg 为整车重心高度）
% 2) 横向有效加速度（车身系内的横向惯性力/单位质量）：
%        a_y = a_lat + g*sin(theta_lat)
%    theta_lat 为横向地面坡度角；横向坡上的重力分量与离心加速度同一方向叠加。
% 3) 载荷转移沿三条互相独立的路径汇入左右轮荷差 dFz = Fz_outer - Fz_inner：
%    （下式每项都已含因子 2：以【外侧轮接地线】为矩心，单侧轮荷增量为 h*F/T，
%      而轮荷差 = 两侧增量之和）
%        (i)   簧下惯性力直接经轮毂/轮胎传地      dFz_u = 2*m_u*a_y*h_u / T
%        (ii)  簧上惯性力经悬架导向杆件在侧倾中心高度处传递
%                                                dFz_g = 2*m_s*a_y*h_rc / T
%        (iii) 簧上横向力对侧倾轴取矩产生侧倾角 phi，再由悬架弹簧/稳定杆以
%              "弹性项"形式传地：M_phi = m_s*a_y*(h_s - h_rc)，故
%                                                dFz_e = 2*M_phi / T = 2*K_phi*phi / T
%              （K_phi 为整车侧倾刚度，phi = M_phi/K_phi 由弹簧力矩平衡反解）
% 4) 侧倾使簧上重心横向偏移 (h_s - h_rc)*sin(phi)，重力竖向分量
%    m_s*g*cos(theta_lon) 在该偏移上再形成一个二阶力矩，贡献
%                                                dFz_r = 2*m_s*g*cos(theta_lon)*(h_s-h_rc)*sin(phi) / T
%    （这一项 TARI 没有：TARI 把重力矩算在未侧倾的重心上）
% 5) 纵向坡度使法向总载荷降到 N_tot = m*g*cos(theta_lon)。两个载荷转移率：
%        LTR   = dFz / (m*g)                  —— 相对"平地静态总重"（任务指定定义）
%        LTR_n = dFz / (m*g*cos(theta_lon))   —— 相对真实法向载荷，LTR_n >= 1 即内侧轮离地
%
% ------------------------------------------------------------------
% 与 TARI 的关系（解析）
% ------------------------------------------------------------------
% 由恒等式 m*h_cg = m_u*h_u + m_s*h_s，
%        dFz_u + dFz_g + dFz_e = 2*(m*h_cg)*(a_lat + g*sin(theta_lat)) / T
% 即一阶项与 TARI 的 a_lat 项**解析恒等**（TARI = 2*h_cg*(g*tan+a_lat)/(T*g*cos)）。
% 两模型的差别只剩三处，且都可定量：
%   ① tan(theta_lat) -> sin(theta_lat)                          （比值 cos(theta_lat)）
%   ② 归一化分母 m*g -> m*g*cos(theta_lon)                       （比值 cos(theta_lon)）
%   ③ 二阶项 dFz_r（侧倾后重心横移的重力矩），TARI 无此项
% 等价性数值验证见 runs/dynamics_check.md 第 0 节（退化条件 |LTR_n - TARI| = 0）。
%
% 输入
%   cfg / map   th_config / th_port_map 产物
%   xy          N×2 世界坐标（可为密采样折线；原地转向造成的重复点会自动合并）
%   S           载荷状态（0/1/2）
%   opt         .a_lat   N×1 逐点横向加速度（给定时不再用曲率反算）
%               .vtrace N×1 逐点速度（无 a_lat 时用 a_lat = v^2*kappa 反算）
%               .kappa   N×1 曲率（仅报告用，缺省自算）
%               .model   'full'（默认，含二阶侧倾项）| 'rigid'（只留一阶项）
%               .h_rc .chi_u .h_u .K_phi  覆盖新增参数
% 输出（逐点，长度 N）
%   .s .a_lat .kappa .mu .th_lat .th_lon
%   .dFz .dFz_u .dFz_g .dFz_e .dFz_r    载荷转移及其三/四条路径分量 (N)
%   .phi_deg                             侧倾角 (deg)
%   .LTR .LTR_n .LTR_n1 .LTR_n2          两个转移率与一阶/二阶分解
%   .Fz_in .Fz_out                       内/外侧轮法向载荷 (N)
%   .amax_lat = mu*g                     附着决定的横向加速度上限 (m/s^2)
%   .P                                   参数记录（含取值依据）
%   .selfcheck                           三条路径之和与 m*h_cg*a_y/T 的最大相对偏差
%   标量：LTR_max LTR_n_max LTR_n1_max n_liftoff n_lat_over s_at_max 等
%
% 参见 runs/dynamics_check.md

    if nargin < 5 || isempty(opt), opt = struct(); end
    if ~isfield(opt, 'model') || isempty(opt.model), opt.model = 'full'; end

    P = model_params(cfg, S, opt);
    N = size(xy, 1);
    if N < 1, out = struct('ok', false); return; end

    % ---------- 逐点地形量 ----------
    d = map.d;
    cc = min(max(round(xy(:,1)/d), 1), map.NC);
    rr = min(max(round(xy(:,2)/d), 1), map.NR);
    lin = rr + (cc - 1) * map.NR;
    th_lon = map.slope_lon(lin);
    th_lat = map.slope_lat(lin);
    muv    = map.friction(lin);
    cos_lon = max(cos(th_lon), 0.2);          % 与既有代码同样的数值保护下限

    % ---------- 曲率（独立估计器：等距重采样 + 三点外接圆）----------
    [kap, kinfo] = curvature_estimate(xy);
    if isfield(opt, 'kappa') && ~isempty(opt.kappa) && numel(opt.kappa) == N
        kap = opt.kappa(:);
    end

    % ---------- 横向加速度 ----------
    if isfield(opt, 'a_lat') && ~isempty(opt.a_lat) && numel(opt.a_lat) == N
        a_lat = opt.a_lat(:);
    else
        if isfield(opt, 'vtrace') && ~isempty(opt.vtrace) && numel(opt.vtrace) == N
            v = opt.vtrace(:);
        else
            v = cfg.agv.v_max * ones(N, 1);
        end
        a_lat = v.^2 .* kap;
    end

    % ---------- ① 横向有效加速度（含横向坡重力分量）----------
    ay = a_lat + P.g * sin(th_lat);

    % ---------- ② 侧倾角：簧上横向力对侧倾轴取矩 / 侧倾刚度 ----------
    M_phi = P.m_s * ay * (P.h_s - P.h_rc);
    phi   = M_phi / P.K_phi;

    % ---------- ③ 三条一阶路径 + 一条二阶路径（均为左右轮荷差 Fz_out - Fz_in）----------
    % ★ 因子 2：以【外侧轮接地线】为矩心做力矩平衡，得到单侧轮荷增量 h*F/T，
    %   而轮荷差是两侧之和，故每一项都要乘 2。缺了它 LTR 会正好小一半。
    K2 = 2;
    dFz_u = K2 * P.m_u * ay * P.h_u / P.tr;                  % 簧下惯性力
    dFz_g = K2 * P.m_s * ay * P.h_rc / P.tr;                 % 簧上经侧倾中心（几何项）
    dFz_e = K2 * P.K_phi * phi / P.tr;                       % 侧倾刚度弹性项（= M_phi/T 的 2 倍）
    dFz_r = K2 * P.m_s * P.g * cos_lon .* (P.h_s - P.h_rc) .* sin(phi) / P.tr;   % 二阶：侧倾重心横移
    if strcmpi(opt.model, 'rigid')
        dFz_r = zeros(N, 1);
    end
    dFz1 = dFz_u + dFz_g + dFz_e;
    dFz  = dFz1 + dFz_r;

    % ---------- ④ 两条载荷转移率 ----------
    Ntot   = P.m * P.g * cos_lon;              % 真实法向总载荷
    LTR    = dFz / (P.m * P.g);                % 任务指定：相对静态总重
    LTR_n  = dFz ./ Ntot;                      % 归一化：>=1 即离地
    LTR_n1 = dFz1 ./ Ntot;
    LTR_n2 = dFz_r ./ Ntot;

    % ---------- ⑤ 自检：三条一阶路径之和必须等于 2*m*h_cg*ay/T ----------
    ref = K2 * P.m * P.h_cg * ay / P.tr;
    sc_ = max(abs(dFz1 - ref)) / max(max(abs(ref)), eps);

    % ---------- 输出 ----------
    s = [0; cumsum(sqrt(sum(diff(xy).^2, 2)))];
    out = struct();
    out.ok = true;
    out.N = N;
    out.s = s;
    out.a_lat = a_lat;
    out.kappa = kap;
    out.kappa_info = kinfo;
    out.mu = muv;
    out.th_lat = th_lat;
    out.th_lon = th_lon;
    out.phi_deg = rad2deg(phi);
    out.dFz = dFz;  out.dFz_u = dFz_u;  out.dFz_g = dFz_g;  out.dFz_e = dFz_e;  out.dFz_r = dFz_r;
    out.LTR = LTR;  out.LTR_n = LTR_n;  out.LTR_n1 = LTR_n1;  out.LTR_n2 = LTR_n2;
    out.Fz_in  = (Ntot - dFz) / 2;
    out.Fz_out = (Ntot + dFz) / 2;
    out.amax_lat = muv * P.g;
    out.selfcheck = sc_;
    out.P = P;

    [out.LTR_max, i1] = max(LTR);
    [out.LTR_n_max, i2] = max(LTR_n);
    out.LTR_n1_max = max(LTR_n1);
    out.LTR_n2_at_max = LTR_n2(i2);
    out.s_at_max = s(i2);
    out.i_at_max = i2;
    out.n_liftoff = sum(LTR_n >= 1);            % 真实离地（法向载荷耗尽）
    out.n_liftoff_plain = sum(LTR >= 1);        % 按任务定义口径
    out.n_lat_over = sum(a_lat > out.amax_lat);  % a_lat > mu*g 的点数
    out.Fz_in_min = min(out.Fz_in);
end

% ==================== 参数与取值依据 ====================
function P = model_params(cfg, S, opt)
    g   = cfg.agv.g;
    m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;

    P = struct();
    P.g = g;  P.S = S;  P.m = m;  P.h_cg = hcg;
    P.tr = cfg.agv.track;                     % 2.50 m（既有参数）

    % ---- 新增参数，全部可在 opt 里覆盖 ----
    P.chi_u = getopt_(opt, 'chi_u', 0.15);
    %   簧下质量比例 chi_u：重型商用车/刚性桥 AGV 的典型区间 0.12~0.20，
    %   取中值 0.15。依据：车轮+轮毂+驱动电机+桥壳占总质量的一成半量级。
    P.h_u = getopt_(opt, 'h_u', cfg.agv.wheel_radius);
    %   簧下重心高度 h_u：簧下质量主要是车轮与桥，其重心近似在轮心高度，
    %   取 cfg.agv.wheel_radius = 0.40 m（既有参数，不新造数）。
    P.h_rc = getopt_(opt, 'h_rc', 0.55);
    %   侧倾中心高度 h_rc：任务书建议值 0.55 m，取之。依据：大型轮式底盘
    %   （大直径轮胎 + 低车架 + 前后刚性桥）的侧倾中心典型在 0.4~0.8 m，
    %   取中值略偏下 0.55 m。★ 这是典型值（typical），不是本平台实测值。
    P.K_phi = getopt_(opt, 'K_phi', 5.5e6);
    %   整车侧倾刚度 K_phi：5.5e6 N*m/rad。依据：由侧倾梯度反推 ——
    %   满载 S=2 时 m=68 t、m_s=57.8 t、h_s-h_rc≈1.14 m，M_phi(g) = 6.49e5 N*m，
    %   若侧倾梯度落在重型车辆典型的 5~8 deg/g，则 K_phi = M_phi/(0.087~0.140)
    %   = 4.6e6~7.4e6，取 5.5e6（对应侧倾梯度 6.8 deg/g）。

    P.m_u = P.chi_u * m;
    P.m_s = m - P.m_u;
    P.h_s = (m * hcg - P.m_u * P.h_u) / P.m_s;   % 由质量加权恒等式反解
    P.m_f = 1 + cfg.payload.alpha_L * S;
    P.roll_grad_deg_per_g = rad2deg(P.m_s * P.g * (P.h_s - P.h_rc) / P.K_phi);
end

function v = getopt_(s, f, dflt)
    if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = dflt; end
end

% ==================== 独立曲率估计器 ====================
function [kap, info] = curvature_estimate(xy)
% 与 th_path_audit.m 的三点外接圆实现不同：
%   ① 先把"原地转向"造成的连续重复点合并（否则相邻三点退化、曲率不可算）；
%   ② 在合并后的折线上按 5 deg 转角阈值切成"无拐点"的连续段；
%   ③ 段内用固定弧长延迟 L（≈0.5 m）的三点外接圆求曲率，避免浮点噪声主导；
%   ④ 段首/段尾各 L 点无三点可用，用最近的已算值延拓（保守，不置 0）。
    N = size(xy, 1);
    kap = zeros(N, 1);
    info = struct('M', N, 'n_corner', 0, 'runlen', [], 'L', []);
    if N < 3, return; end

    % ① 合并连续重复点
    step = sqrt(sum(diff(xy).^2, 2));
    same = [false; step < 1e-9];
    gid  = cumsum(~same);                 % 1..M，同一位置共用一个编号
    M    = gid(end);
    if M < 3, return; end
    P = zeros(M, 2);
    P(gid, :) = xy;                       % 重复点位置相同，取最后一个即可

    % ② 拐点检测（原地转向点：转角 ~45 deg；圆弧每点仅 1 deg 量级）
    dd   = diff(P);
    ang  = atan2(dd(:,2), dd(:,1));
    turn = [0; abs(wrap_pi_(diff(ang))); 0];
    corner = turn > 0.05;                 % 5 deg
    runid  = cumsum(corner);
    stp    = [sqrt(sum(diff(P).^2, 2)); 0];   % 合并后相邻点间距（长度 M）

    % ③ 段内三点外接圆
    kapM = zeros(M, 1);
    done = false(M, 1);
    ur = unique(runid)';
    for k = ur
        ii = find(runid == k);
        if numel(ii) < 5, continue; end
        L = round(0.25 / max(median(stp(ii(1:end-1))), eps));   % 弧长延迟约 0.25 m
        L = max(1, min(L, floor((numel(ii) - 1) / 2)));
        j0 = ii(1) + L;  j1 = ii(end) - L;
        if j1 <= j0, continue; end
        idx = (j0:j1)';
        A = sqrt(sum((P(idx,:) - P(idx-L,:)).^2, 2));
        B = sqrt(sum((P(idx+L,:) - P(idx,:)).^2, 2));
        C = sqrt(sum((P(idx+L,:) - P(idx-L,:)).^2, 2));
        s2 = (A + B + C) / 2;
        ar = sqrt(max(s2.*(s2-A).*(s2-B).*(s2-C), 0));
        kk = 4 * ar ./ (A .* B .* C + eps);
        kapM(idx) = kk;
        done(idx) = true;
        % ④ 段首尾延拓
        kapM(ii(1):j0-1) = kk(1);
        kapM(j1+1:ii(end)) = kk(end);
        done(ii) = true;
        info.L(end+1) = L;                    %#ok<AGROW>
    end

    % 把未算到的点（短段、纯拐点）置 0
    kapM(~done) = 0;
    % ⑤ 曲率不连续点（切点、原地转向点）取 ±1 采样点邻域最大值。
    %    这些位置上 κ 本身不连续（0 -> 1/R），任何三点估计必然二义；
    %    对安全校核而言宁可多报不可少报，故统一取邻域最大。
    kapM = max(max(kapM, [0; kapM(1:end-1)]), [kapM(2:end); 0]);
    kap = kapM(gid);
    info.M = M;
    info.n_corner = sum(corner);
    info.runlen = runid;
end

function a = wrap_pi_(a)
    a = mod(a + pi, 2*pi) - pi;
end
