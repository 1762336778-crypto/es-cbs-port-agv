function cfg = th_config()
% TH_CONFIG  大论文统一参数配置 —— 单一真源（新代码副本 matlab_thesis，th_ 前缀）
%
% 地图布局依据：图 2-3 集装箱码头布局图（前沿作业区 / 水平运输区 / 缓冲交接区 /
%   集装箱堆场区 四条带）+ 洋山四期实测尺度（陆域纵深 396.5 m、作业线垂直于码头、
%   箱区间 AGV 通道 10~20 m）。
% 公式依据：式(2-1) 高程场；(2-2)(2-3) 坡度；(2-4)~(2-8) AHP；(2-26) TARI；
%   (2-27) Q=0.8；(2-28) 惩罚项；(2-31)~(2-35) UTEC。
% 速度域依据：ZPMC 无人集装箱 AGV 实测最大 6 m/s（厂内重载 AGV 仅 0.5~2 m/s）。

    %% ===== 地图网格（方案 A：全纵深 396 m）=====
    cfg.map.rows      = 132;      % 行 = 纵深 y
    cfg.map.cols      = 120;      % 列 = 岸线方向 x
    cfg.map.cell_size = 3.0;      % → 360 m × 396 m
    cfg.map.seed      = 7;
    cfg.map.layout    = 'standard';

    %% ===== 四条带（行号，自上而下与图 2-3 一致）=====
    cfg.band.quay      = [1 12];     % 前沿作业区 36 m（岸桥下 AGV 交接带）
    cfg.band.transport = [13 42];    % 水平运输区 90 m（AGV 主通道网）
    cfg.band.handover  = [43 52];    % 缓冲交接区 30 m（AGV↔堆场交接位）
    cfg.band.yard      = [53 132];   % 集装箱堆场区 240 m（箱区阵列）

    %% ===== 箱区阵列 =====
    cfg.yard.n_blocks  = 8;
    cfg.yard.blk_cols  = 9;          % 每箱区宽 27 m
    cfg.yard.n_rows    = 3;
    cfg.yard.blk_rows  = 24;         % 每箱区长 72 m（27 m x 72 m）
    cfg.yard.road_rows = 4;          % 箱区纵向道路 12 m
    cfg.yard.lane_cols = 5;          % 箱区间通道 15 m
    cfg.yard.margin    = [7 6];
    cfg.yard.lane_rel  = [4 6];      % 箱区内部 AGV 交接车道（块内相对列 4~6，宽 9 m）
    cfg.yard.fill      = 1.0;   % 箱区整块不可通行

    %% ===== 站点 =====
    % S1~S5：前沿作业区岸桥下交接位（取货）
    cfg.zones.S_rows  = [3 6];
    cfg.zones.S_cols  = [16 40 64 88 112];
    cfg.zones.half_w  = 1;
    % D1~D6：集装箱堆场区【箱区内部交接车道】上的交接位（送货/取货）
    % 字段：block_row（第几排箱区）block_col（第几个箱区）depth（沿纵深的位置比例）
    cfg.zones.D_zones = struct( ...
        'name',      {'D1','D2','D3','D4','D5','D6'}, ...
        'block_row', {1, 1, 1, 2, 2, 3}, ...
        'block_col', {1, 4, 7, 2, 5, 8}, ...
        'depth',     {0.55, 0.70, 0.45, 0.60, 0.50, 0.65});

    %% ===== 时间与离散化 =====
    cfg.prim.T            = 1.0;
    cfg.prim.dt           = 0.02;
    cfg.prim.num_angles   = 8;
    cfg.prim.angle_res    = pi/4;
    cfg.prim.speed_scales = [1.0 0.5];

    %% ===== AGV 物理参数 =====
    cfg.agv.mass_empty   = 18000;
    cfg.agv.mass_cont    = 25000;
    cfg.agv.h_cg0        = 1.20;
    cfg.agv.dh_cg        = 0.15;
    cfg.agv.track        = 2.50;
    cfg.agv.wheel_base   = 2.50;
    cfg.agv.wheel_radius = 0.40;
    cfg.agv.v_max        = 6.0;
    cfg.agv.v_half       = 3.0;
    cfg.agv.omega_max    = 1.0;
    % ★ 2026-10-26：原地转向角速度上限（rad/s），按载荷 S=0/1/2 分档
    cfg.agv.omega_rot    = [0.40 0.25 0.14];
    cfg.agv.a_max        = 0.8;
    cfg.agv.a_brake      = 1.50;     % 紧急制动减速度（m/s²）：供 §4.3.3 让行可行性判据使用
                                     % 注意与 a_max（驱动加速度上限）区分——制动减速度可显著更大
    cfg.agv.mu_roll      = 0.015;
    cfg.agv.eta_drive    = 0.90;
    cfg.agv.eta_regen    = 0.30;
    cfg.agv.kappa_n      = 50;
    cfg.agv.g            = 9.81;

    %% ===== 安全（TARI）=====
    cfg.safety.Q      = 0.8;
    cfg.safety.w_tari = 4.0;   % 安全权重 λ：由表3-7 敏感性分析确定
                               % （六个候选值中唯一使空载/单箱/双箱平均能耗均不劣于 λ=0 的取值）
    cfg.safety.k_tari = 4;

    %% ===== 地形与 AHP =====
    cfg.terrain.K        = 5.0;
    cfg.terrain.k1       = 3;
    cfg.terrain.k2       = 3;
    cfg.terrain.w        = [0.400 0.400 0.200];
    cfg.terrain.amp      = [0.15 0.11 0.08];
    cfg.terrain.lambda   = [30 25 20];
    cfg.terrain.noise    = 0.06;
    cfg.terrain.mu0      = 0.80;
    cfg.terrain.H0       = 0.85;
    cfg.terrain.Cb_free  = 0.55;
    cfg.terrain.Cb_yard  = 0.75;
    cfg.terrain.Cb_stn   = 0.50;

    %% ===== 严重劣化斑块（平底坑 + 陡边）=====
    cfg.patch.n          = 6;
    cfg.patch.radius     = [2 4];
    cfg.patch.ramp       = 1.5;
    cfg.patch.slope_deg  = [8 12];
    cfg.patch.mu         = [0.35 0.50];
    cfg.patch.hard       = [0.30 0.45];
    cfg.patch.keepout    = 3;

    %% ===== 作业循环任务（单车完整任务链）=====
    % 循环：起始位 home → 取货点 picks{1} → 取货点 picks{2} → 卸货点 drop → 返回 home
    % pay 为各段载荷状态：空载去取货 → 装 1 箱 → 装 2 箱 → 空载返回
    cfg.task.home  = 'S1';
    cfg.task.picks = {'D1', 'D2'};
    cfg.task.drop  = 'S3';
    cfg.task.pay   = [0 1 2 0];
    cfg.task.w_h   = 1.5;                 % 规划启发式权重（快速模式）

    %% ===== 车队（第 4 章多车协同用；第 3 章单车规划取其中一辆）=====
    cfg.fleet.n_agvs  = 4;                       % AGV 数量（1~10）
    cfg.fleet.pay     = [0 1 2 0];               % 各段载荷：去取货/装1箱/装2箱/空载返回
    % 逐车任务链：home(S 序号) → pickA(D 序号) → pickB(D 序号) → drop(S 序号)
    cfg.fleet.home_S  = [1 2 3 4 5 1 2 3 4 5];
    cfg.fleet.pickA_D = [1 3 5 2 4 6 1 3 5 2];
    cfg.fleet.pickB_D = [2 4 6 3 5 1 4 6 1 3];
    cfg.fleet.drop_S  = [3 1 2 5 4 3 5 1 2 4];
    cfg.fleet.battery = [0.95 0.70 0.55 0.80 0.90 0.60 0.75 0.85 0.50 0.65];
    cfg.fleet.color   = [0.85 0.20 0.10; 0.10 0.35 0.85; 0.10 0.65 0.30; 0.95 0.55 0.05; ...
                         0.55 0.20 0.75; 0.05 0.65 0.75; 0.85 0.15 0.60; 0.75 0.70 0.05; ...
                         0.55 0.35 0.15; 0.35 0.35 0.35];

    %% ===== 载荷工况 =====
    cfg.payload.S_list  = [0 1 2];
    cfg.payload.alpha_L = 0.30;

    %% ===== 第 4 章 DPCR 动态优先级（算法 4-1；式(4-9)~(4-13)）=====
    cfg.dpcr.w      = [0.40 0.25 0.15 0.20];  % [载荷 电量 进度 紧急度] 权重，归一化 Σ=1；
                                               % AHP 标定（与 §2.1.3 C_terrain 同法），待 4.5.1 敏感性复核
    cfg.dpcr.gamma  = [1.00 2.99 5.67];        % 实测载荷能耗因子 γ̂(S)，S=0/1/2，来自 §3.5.3 实测；
                                               % 理论外推 m·m_f 为 [1.000 3.106 6.044]，实测偏低
                                               % 3.9%/6.3% —— 优先级一律用实测值，不用理论值
    cfg.dpcr.SOC_hi = 0.90;                    % 满充上限（式4-10）
    cfg.dpcr.SOC_lo = 0.20;                    % 低电量阈值（式4-10）

    %% ===== 第 4 章 ES-CBS 协同搜索（算法 4-2 / 4-3）=====
    cfg.cbs.dt        = 0.20;                              % 时间离散步长 Δt（s）：冲突检测与基元占用模板的分辨率
    cfg.cbs.d_safe    = 3.0;                               % 顶点冲突安全距离（m）= 1 个栅格边长；待 4.5.1 标定
    cfg.cbs.d_follow  = 9.0;                               % 跟驰安全间距（m），按双箱最不利载荷标定；待 4.5.1 标定
    cfg.cbs.d_brake_ref = cfg.agv.v_max^2/(2*cfg.agv.a_brake); % 满速（6 m/s）下的参考制动距离 = 12.0 m；
                                               % 实际判据调用 th_brake_dist(cfg,v)，随当前车速变化（§4.3.3）
    cfg.cbs.dt_lag    = 1.5;                               % 跟驰冲突滞后时间窗 Δt_lag（s）≈ d_follow/v_max
    cfg.cbs.beta0     = 1.0;                               % 优先级偏置系数 β0（无量纲）。
                                                           % ★ 2026-11-12 改口径：目标中该项为
                                                           %   β0·ΔE_ref·ρ(k)，ΔE_ref = 满载一次起停代价（~24.5 kJ），
                                                           %   ρ(k)∈[0,1] 为被约束车的归一化优先级。
                                                           %   旧口径 β0·g·prio 中 β0·g 可达 1e5~1e6 J，比要比较的
                                                           %   yield_cost（~6.5e3 J）大两个数量级，等于压死了目标项。
                                                           %   敏感性扫描建议 β0 ∈ {0, 0.5, 1, 2}。
    cfg.cbs.w_T       = 0;                                 % 时间折算系数（J/s）。
                                                           % ★ 论文目标 = 车队能耗，因此默认 w_T = 0：
                                                           %   时间不进目标，仅由 max_wait_tot 作为硬约束控制。
                                                           %   置 >0 可把完工时间纳入权衡（敏感性实验用）。
    cfg.cbs.max_wait  = 600;                               % 单次让行的等待时长上限（s）。
                                                           %   论文 §4.3.3 第一步的可行性判据 = 制动距离 + 不超任务时限；
                                                           %   此处以任务时限 600 s 为上限（旧版无上限，让行永不失败）。
    cfg.cbs.max_yield = 50;                                % 单次求解内让行链的最大累计次数（防让行-新冲突无限迭代）
    cfg.cbs.max_wait_tot = 60;                             % 单车累计让行上限（s）：作业节拍约束。
                                                           %   没有这条，让行会一路追着冲突跑（实测 1200+ 次不收敛），
                                                           %   约束树永远轮不到改道分支。
    cfg.cbs.tau_detour = 10;                               % 改道的时间增量估计（s）：仅用于给【挂起】的改道分支
                                                           %   一个参与排序的估计代价 f_est = f + w_T·τ + ΔE_ref。
                                                           %   没有它，改道分支永远排在让行之后，搜索只会无限让行。
    cfg.cbs.max_nodes = 2000;                              % 约束树展开节点上限（超过判不可行，防死循环）
    cfg.cbs.max_time  = 600;                               % 单次求解时限（s）：超过即判不可行
                                                           % （对照方法在窄通道对穿场景下可能长时间不收敛）
    cfg.cbs.t_max     = 1000;                              % 时空路径最大时间步数（1000 × 0.2 s = 200 s）

    %% ===== 求解器 =====
    cfg.solver.w_h        = 0.5;      % 规划启发式权重。hval 忽略坡度负项(下坡回收)，
                                  % 并非严格可采纳启发式；实测 w_h=1.0 会被 w_h=0.5 超越，
                                  % 故取 0.5 以逼近最优（扩展数约 +15%，耗时约 +13%）。
                                  % 论文写法：明确声明为【加权 A*，非可采纳】，不宣称最优性。
cfg.solver.max_expand = 400000;
    cfg.solver.tie_eps    = 1e-6;
    cfg.solver.lam_E      = 1e-5;     % 低层目标 g = t + λ·E 的能耗时间折算系数（s/J）。
                                      % 依据：单格 3 m、双箱 43 t 的滚动阻力能耗约 21 kJ，
                                      %   而单格时间 0.5 s ⇒ λ = 1e-5 时能耗项约 0.21 s，与时间项同量级。
                                      % λ = 0 退化为纯时间最优（旧口径）；λ 越大越偏向低能耗路线。
                                      % 全部对比方法共用同一 λ（同代价原则）。

    %% ===== 小论文版：重启数标定（替代原 PSO 代理）=====
    %  R = 优先级更新（重启）轮数。由 escbs_calib_interval.m 在标定场景上逐档实测选定，
    %  运行时固定，不再由代理模型现算（对应 R7-6 ③④、R8-8）。
    cfg.escbs.N_update = 1;                                % 缺省重启数（标定后写入，例如 3）
    cfg.escbs.R_grid   = [1 2 3 4 5 6 8 10 12 15 20];      % 标定候选（整数，1~50 内可取更密）
    cfg.escbs.calib_file = 'calib\interval_table.mat';      % 标定结果落盘位置
end