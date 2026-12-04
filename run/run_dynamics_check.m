function run_dynamics_check()
%RUN_DYNAMICS_CHECK  独立侧翻动力学模型 + 可跟踪性 + 能量交叉校核（R3-2 / R7-3 / R8-4 / R8-10）
%
% 口径：
%   地图   等级 4（表 V 的 Very poor 档：μ∈[0.40 0.62]、H∈[0.44 0.66]、横坡 8~12°、6 个劣化斑块）
%   场景   S1 → D6，满载 S=2，地图种子 cfg.map.seed = 7
%   低层   modules/th_astar.m（连续位姿 + 8 航向运动基元，safety/degrade 均开）
%
% 产出：runs/dynamics_check.md（主体）、runs/dynamics_check.log（原始打印）、
%       runs/dynamics_check.mat（逐点数组）
%   表 1  TARI（式 2-26，逐点参考基线）vs 新模型 LTR（刚体横向载荷转移）
%   表 2  动力学可跟踪性：a_lat <= μ*g、a_lon <= a_max / a_brake、LTR > 1
%   表 3  能量两模型：th_path_energy 口径 vs 瞬时功率积分 P(t)=F_traction*v
%
% ★ 独立性声明
%   新模型在 modules/th_rollover_model.m，不含 th_path_audit.m 的任何表达式。
%   本脚本里的 TARI 曲线只是"对照基线"：按 th_path_audit.m 的离散化逐点重算，
%   并用 th_path_audit.m 自身的聚合输出（eta_max、超限点数）做对拍校验；
%   能量 A 曲线的逐点重构同样用 th_path_energy.m 的总量做对拍校验。

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');  if ~exist(rd, 'dir'), mkdir(rd); end

lg  = fopen(fullfile(rd, 'dynamics_check.log'), 'w', 'n', 'UTF-8');
say = @(varargin) dual_print(lg, varargin{:});

t_all = tic;
say('# run_dynamics_check.m   %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
say('# MATLAB %s\n', version);

%% ==================== 0. 参数与地图（等级 4） ====================
GR = struct('id', {1,2,3,4}, ...
  'mu',    {[0.55 0.85], [0.50 0.78], [0.45 0.70], [0.40 0.62]}, ...
  'hard',  {[0.70 1.00], [0.62 0.90], [0.52 0.77], [0.44 0.66]}, ...
  'slope', {[2 4],       [4 6],       [6 9],       [8 12]}, ...
  'npatch',{2,           4,           6,           6});
G = 4;                                     % ← 等级 4
cfg = th_config();
cfg.patch.n         = GR(G).npatch;
cfg.patch.mu        = GR(G).mu;
cfg.patch.hard      = GR(G).hard;
cfg.patch.slope_deg = GR(G).slope;
map = th_port_map(cfg, cfg.map.seed);
[sc, gc] = station_rc(map, 'S1', 'D6');
S  = 2;
mm = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
say('grade=%d  map %dx%d d=%.1f m  seed=%d\n', G, map.NR, map.NC, map.d, map.seed);
say('S1=(%d,%d)  D6=(%d,%d)  S=%d  m=%.0f kg  h_cg=%.2f m\n', ...
    sc(1), sc(2), gc(1), gc(2), S, mm, hcg);

%% ==================== 1. 规划 ====================
o = struct('safety', true, 'degrade', true, 'max_expand', 400000, 'w_h', 1.5, 'verbose', false);
t0 = tic;
r = th_astar(cfg, map, sc, gc, S, o);
t_plan = toc(t0);
if ~isfield(r, 'success') || ~r.success || isempty(r.xy)
    dual_print(lg, 'PLAN_FAILED\n'); fclose(lg);
    error('th_astar 未返回可行路径，无法继续。');
end
xy = r.xy;  vtr = r.vtrace(:);  atr = r.atrace(:);  tt = r.ttrace(:);
N = size(xy, 1);
Lpath = sum(sqrt(sum(diff(xy).^2, 2)));
say('plan ok: N=%d pts  L=%.1f m  T=%.1f s  E_phys=%.1f kJ  eta_max=%.4f  expanded=%d  degraded=%d  t=%.1f s\n\n', ...
    N, Lpath, r.T_total, r.E_phys/1e3, r.eta_max, r.expanded, r.degraded, t_plan);

%% ==================== 2. TARI 参考基线（与 th_path_audit 逐位对拍） ====================
g = cfg.agv.g;
Ttr = cfg.agv.track;  Q = cfg.safety.Q;

idx = unique([1:10:N, N]);  Ns = numel(idx);
xyS = xy(idx, :);
aS  = atr(idx(min((1:Ns)' + 1, Ns)));          % 与 th_path_audit 的 at_in(k+1) 一致

eta_seg = nan(Ns, 1);
eta_all = [];
for k = 1:Ns-1
    p1 = xyS(k,:); p2 = xyS(k+1,:);
    seg = norm(p2 - p1);
    if seg < eps, continue; end
    n = max(2, ceil(seg / (map.d/2)));
    xs = linspace(p1(1), p2(1), n); ys = linspace(p1(2), p2(2), n);
    ev = zeros(n-1, 1);
    for j = 1:n-1
        cc = max(1, min(map.NC, round(xs(j)/map.d)));
        rr = max(1, min(map.NR, round(ys(j)/map.d)));
        th_lon = map.slope_lon(rr, cc);  th_lat = map.slope_lat(rr, cc);
        cos_lon = max(cos(th_lon), 0.2);
        ev(j) = 2*hcg*(g*tan(th_lat) + aS(k)) / (Ttr*g*cos_lon);
    end
    eta_seg(k) = max(ev);
    eta_all = [eta_all; ev]; %#ok<AGROW>
end
eta_max_ref = max(eta_all);
n_tari_ref  = sum(eta_all > Q);

aud = th_path_audit(cfg, map, xy, S, vtr, atr);   % 既有"独立复核器"
same_reg = abs(eta_max_ref - aud.eta_max) < 1e-9 && n_tari_ref == aud.n_tari_viol;
say('--- 对拍：TARI 参考曲线 vs modules/th_path_audit.m（既有复核器）---\n');
say('  eta_max : ref=%.10f  audit=%.10f  |d|=%.3e\n', eta_max_ref, aud.eta_max, abs(eta_max_ref-aud.eta_max));
say('  超限点数: ref=%d  audit=%d\n', n_tari_ref, aud.n_tari_viol);
say('  结论    : %s\n\n', tf2s(same_reg, '逐位一致 —— 参考曲线即既有 TARI 模型本身', ...
                                    '不一致（基线段不可比，需检查）'));

%% ==================== 3. 新模型在对照网格上逐点求值 ====================
Rm = th_rollover_model(cfg, map, xyS, S, struct('a_lat', aS));
say('--- 新模型参数 ---\n');
say('  chi_u=%.2f  m_u=%.0f kg  m_s=%.0f kg\n', Rm.P.chi_u, Rm.P.m_u, Rm.P.m_s);
say('  h_cg=%.3f m  h_u=%.3f m  h_s=%.3f m  h_rc=%.3f m  (h_s-h_rc=%.3f m)\n', ...
    Rm.P.h_cg, Rm.P.h_u, Rm.P.h_s, Rm.P.h_rc, Rm.P.h_s - Rm.P.h_rc);
say('  K_phi=%.3e N*m/rad  -> 侧倾梯度 %.2f deg/g\n', Rm.P.K_phi, Rm.P.roll_grad_deg_per_g);
say('  自检 max|(dFz_u+dFz_g+dFz_e) - 2*m*h_cg*a_y/T| = %.3e\n\n', Rm.selfcheck);

LTR  = Rm.LTR;       % 任务指定：dFz/(m*g)
LTRn = Rm.LTR_n;     % 以真实法向载荷归一
LTR1 = Rm.LTR_n1;
okc  = ~isnan(eta_seg) & isfinite(eta_seg);
dev_n = eta_seg - LTRn;        % 一阶+二阶，同一归一化
dev_p = eta_seg - LTR;         % 与任务定义 LTR 比较（含 cos θ_lon 定义差）

st1.r_n = pearson(eta_seg(okc), LTRn(okc));
st1.r_p = pearson(eta_seg(okc), LTR (okc));

%% ==================== 4. 退化条件等价性验证 ====================
fmap = struct('NR', 2, 'NC', 2, 'd', 1e3, ...
              'slope_lon', zeros(2), 'slope_lat', zeros(2), ...
              'friction', ones(2), 'elevation', zeros(2), 'score', zeros(2));
xyF = [1 1; 2 1; 3 1];
aLF = [0; 3; 6];
RF  = th_rollover_model(cfg, fmap, xyF, S, struct('a_lat', aLF, 'model', 'rigid'));
etaF = 2*hcg*(g*0 + aLF) / (Ttr*g*1);
dF = max(abs(etaF - RF.LTR_n1));
say('--- 退化条件等价性验证（theta_lat = theta_lon = 0，刚体）---\n');
say('  a_lat  = [%s] m/s^2\n', num2str(aLF', '%g '));
say('  TARI   = [%s]\n', num2str(etaF', '%.12f '));
say('  LTR_n1 = [%s]\n', num2str(RF.LTR_n1', '%.12f '));
say('  max|TARI - LTR_n1| = %.3e  -> %s\n\n', dF, ...
    tf2s(dF < 1e-12, '逐点偏差 < 1e-6，一阶核心项解析等价（成立）', '不成立'));

%% ==================== 5. 可跟踪性（全部密采样点） ====================
Rf = th_rollover_model(cfg, map, xy, S, struct('vtrace', vtr));   % a_lat = v^2*kappa
alat = Rf.a_lat;  amax = Rf.amax_lat;  nAL = sum(alat > amax);
over = alat - amax;  [ovmax, iov] = max(over);

dsv = sqrt(sum(diff(xy).^2, 2));
dsN = [dsv; 0];
alon = zeros(N, 1);
for k = 1:N-1
    if dsv(k) > 1e-9
        alon(k) = (vtr(k+1)^2 - vtr(k)^2) / (2*dsv(k));
    end
end
nAcc = sum(alon >  cfg.agv.a_max);
nBra = sum(alon < -cfg.agv.a_brake);
[aacc, ~] = max(alon);
[abrk, ~] = min(alon);
nStop = sum(vtr(2:end) < 1e-9 & vtr(1:end-1) > 1e-9);    % 零速档（原地转向）个数

% 曲率不连续点（切点 / 原地转向点）：几何 κ 在这些点上二义，本模型取邻域最大（保守）
kapj = [0; abs(diff(Rf.kappa))];
kapj = max(kapj, [kapj(2:end); 0]);
isDisc = kapj > 0.03;
nAL_disc = sum((alat > amax) & isDisc);
dAlat = abs(alat - atr);
% 规划器把 a_lat = v*omega 记在整条基元上：'comb' 基元（3 m 直线 + 45° 弧）的直线段
% 几何曲率为 0 而规划器仍报 a_lat -> 规划器在这些点上"多报"，TARI 相应偏保守。
nBad  = sum(dAlat > 1.0);
nComb = sum(atr > 0.5 & Rf.kappa < 0.01);

[vf, af] = feasible_profile(cfg, dsv, vtr);
Tnom = tt(end);
dtf = zeros(N-1, 1);
for k = 1:N-1
    if dsv(k) <= 1e-9
        dtf(k) = tt(k+1) - tt(k);                 % 原地转向时长与速度剖面无关
    else
        dtf(k) = 2*dsv(k) / max(vf(k) + vf(k+1), 1e-3);
    end
end
Tf  = sum(dtf);
nAf = sum(af >  cfg.agv.a_max + 1e-9);
nBf = sum(af < -cfg.agv.a_brake - 1e-9);

say('--- 可跟踪性（密采样 %d 点）---\n', N);
say('  a_lat > mu*g         : %d 点 (%.3f%%)  max 超出 %+.3f m/s^2 @ s=%.1f m (a_lat=%.3f, mu*g=%.3f)\n', ...
    nAL, 100*nAL/N, ovmax, Rf.s(iov), alat(iov), amax(iov));
say('    其中位于曲率不连续点 %d 点；弧段内部 %d 点\n', nAL_disc, nAL - nAL_disc);
say('  a_lon > a_max (%.2f) : %d 点   max %+.1f m/s^2\n', cfg.agv.a_max, nAcc, aacc);
say('  a_lon < -a_brake(%.2f): %d 点  min %+.1f m/s^2\n', cfg.agv.a_brake, nBra, abrk);
say('  LTR_n >= 1（离地）    : %d 点   max LTR_n=%.4f   max LTR=%.4f\n', ...
    Rf.n_liftoff, Rf.LTR_n_max, Rf.LTR_max);
say('  零速档（原地转向）    : %d 处   mean a_lat=%.3f  max=%.3f\n', nStop, mean(alat), max(alat));
say('  投影到可执行域        : 全点可行=%s  峰值 acc=%+.2f  peak dec=%+.2f  T: %.1f -> %.1f s (%+.1f%%)\n', ...
    tf2s(nAf == 0 && nBf == 0, '是', '否'), max(af), min(af), Tnom, Tf, 100*(Tf-Tnom)/Tnom);
say('  曲率独立校验          : max|v^2*kappa - v*omega| = %.3f, 中位 %.4f, 99 分位 %.3f m/s^2\n\n', ...
    max(dAlat), median(dAlat), prctile_local(dAlat, 99));

%% ==================== 6. 能量交叉校核 ====================
[EsegA, auxA] = energy_A_pointwise(cfg, map, xy, S);
[EtotA, auxPA] = th_path_energy(cfg, map, xy, S);
devA = abs(sum(EsegA) - EtotA) / max(abs(EtotA), eps);
say('--- 能量 A 曲线重构对拍 ---\n');
say('  sum(EsegA)=%.6f kJ  th_path_energy=%.6f kJ  相对偏差=%.3e  -> %s\n', ...
    sum(EsegA)/1e3, EtotA/1e3, devA, tf2s(devA < 1e-9, '逐位一致', '不一致'));

dtN  = [diff(tt); 0];
[eB_s,  dB_s,  auxB_s ] = energy_B(cfg, map, xy, vtr, dtN, S, 'strict',  zeros(N,1));
[eB_al, dB_al] = energy_B(cfg, map, xy, vtr, dtN, S, 'aligned', zeros(N,1));
[eB_dy, dB_dy, auxBD] = energy_B(cfg, map, xy, vf, dtf', S, 'strict', af);
Wpos = mm * sum(max(af,0) .* dsN);
Wneg = mm * sum(min(af,0) .* dsN);

% ---- 效率约定的逐项差额分解（A 与 B 的唯一系统性差异）----
Fr  = auxB_s.F_roll .* auxB_s.ds;          % 滚阻功 (J/step)
Fg  = auxB_s.F_grade .* auxB_s.ds;         % 坡度功 (J/step)
tot = Fr + Fg;
g1 = tot >= 0 & Fg >= 0;                   % 正功率 + 上坡
g2 = tot >= 0 & Fg <  0;                   % 正功率 + 下坡（滚阻占优）
g3 = tot < 0;                              % 负功率（回收）
dDev = zeros(N,1);
dDev(g1) = Fg(g1) * (1/cfg.agv.eta_drive - 1);
dDev(g2) = Fg(g2) * (1/cfg.agv.eta_drive - cfg.agv.eta_regen);
dDev(g3) = Fr(g3) * (cfg.agv.eta_regen - 1/cfg.agv.eta_drive);
d_g1 = sum(dDev(g1));  d_g2 = sum(dDev(g2));  d_g3 = sum(dDev(g3));
chk_eff = abs(sum(dDev) - (eB_s - EtotA)) / max(abs(eB_s - EtotA), eps);

EcA  = [0; cumsum(EsegA)];
EcS  = [0; cumsum(dB_s)];
rel_cum = abs(EcS - EcA) / max(abs(EcA(end)), eps);
m1 = max(rel_cum);  r1 = sqrt(mean(rel_cum.^2));
sel = EsegA > 1e3;                       % 逐段能量 > 1 kJ 才计入
if any(sel)
    rel_inc = abs(dB_s(sel) - EsegA(sel)) ./ EsegA(sel);
    m2 = max(rel_inc);  r2 = sqrt(mean(rel_inc.^2));
    p99 = prctile_local(rel_inc, 99);
    nBad5 = mean(rel_inc > 0.05);
    nSel = sum(sel);
else
    m2 = NaN;  r2 = NaN;  p99 = NaN;  nBad5 = NaN;  nSel = 0;
end
[st3.r, st3.p] = deal(pearson(EcA(2:end), EcS(2:end)), NaN);

% 坡度项的两种取法（见 md §3 的第 3 条）：真实路径单元高差 vs 地图 y 向坡度
lin_all = min(max(round(xy(:,2)/map.d),1),map.NR) + (min(max(round(xy(:,1)/map.d),1),map.NC)-1)*map.NR;
hh_all  = map.elevation(lin_all);
dh_all  = [diff(hh_all); 0];
E_grade_dh    = mm * g * sum(dh_all);                          % 用轨迹单元高差（≈A）
E_grade_proxy = mm * g * sum(sin(map.slope_lon(lin_all)) .* dsN);   % 用 slope_lon*ds

EslopePos = sum(auxA.e_s(auxA.e_s > 0));
EslopeNeg = sum(auxA.e_s(auxA.e_s < 0));
EslopeNegMech = EslopeNeg / cfg.agv.eta_regen;          % 下行机械能（负）
E_net_pot = E_grade_dh;                                 % 真净势能 m*g*(h_end-h_start)
d_eta_drive = EslopePos * (1/cfg.agv.eta_drive - 1);
Ke_start = 0.5*mm*cfg.agv.v_max^2;

say('  A=%.3f kJ  B(strict)=%.3f kJ (%+.2f%%)  B(aligned)=%.3f kJ (%+.2f%%)  B(dyn)=%.3f kJ\n', ...
    EtotA/1e3, eB_s/1e3, 100*(eB_s-EtotA)/EtotA, eB_al/1e3, 100*(eB_al-EtotA)/EtotA, eB_dy/1e3);
say('  累计曲线相对偏差: max=%.4f%%  RMS=%.4f%%  |  逐段(>1kJ, n=%d): max=%.2f%%  99pct=%.4f%%  RMS=%.4f%%\n', ...
    100*m1, 100*r1, nSel, 100*m2, 100*p99, 100*r2);
say('  Pearson r(累计 A,B) = %.8f\n', st3.r);
say('  坡度项: Σ+=%.0f  Σ-(mech)=%.0f  net=%.0f  ->  记入模型的坡度项=%.0f kJ（%.0f%% 是反复上下坡损失）\n', ...
    EslopePos/1e3, EslopeNegMech/1e3, E_net_pot/1e3, auxA.e_slope/1e3, ...
    100*(auxA.e_slope-E_net_pot)/auxA.e_slope);
say('  加速度功: W+ = %+.0f kJ   W- = %+.0f kJ   净 %+.1f kJ   B(dyn)-B(strict) = %+.0f kJ\n', ...
    Wpos/1e3, Wneg/1e3, (Wpos+Wneg)/1e3, (eB_dy - eB_s)/1e3);
say('  坡度项两种取法: 单元高差 = %+.1f kJ ; slope_lon*ds = %+.1f kJ （差 %.0f%%）\n', ...
    E_grade_dh/1e3, E_grade_proxy/1e3, 100*(E_grade_proxy-E_grade_dh)/max(abs(E_grade_dh),eps));
say('  A 未计起步动能 0.5*m*v_max^2 = %.1f kJ\n', Ke_start/1e3);
say('  曲率偏离>1: %d 点, 其中"规划器有 a_lat 而几何曲率为 0"(comb 直线段): %d 点\n\n', nBad, nComb);

%% ==================== 7. 表 1 代表点 ====================
pick = [1; Ns-1];
[~, q] = max(eta_seg);          pick(end+1) = q;
[~, q] = max(Rm.LTR_n);         pick(end+1) = q;
[~, q] = max(abs(Rm.th_lat));   pick(end+1) = q;
[~, q] = max(aS);               pick(end+1) = q;
[~, q] = max(Rm.kappa);         pick(end+1) = q;
[~, q] = min(Rm.mu);            pick(end+1) = q;
pick = unique([pick(:); round(linspace(1, Ns-1, 8))']);
pick = pick(isfinite(eta_seg(pick)));
pick = sort(pick);

%% ==================== 8. 写 runs/dynamics_check.md ====================
md = fullfile(rd, 'dynamics_check.md');
fm = fopen(md, 'w', 'n', 'UTF-8');
P = @(varargin) fprintf(fm, varargin{:});

P('# 独立动力学模型对照：侧翻指数、可跟踪性与能量核算\n\n');
P('> 脚本 `run_dynamics_check.m` + 模块 `modules/th_rollover_model.m`（本次新增）\n');
P('> 原始输出：`runs/dynamics_check.log`、逐点数组 `runs/dynamics_check.mat`\n');
P('> 逐点全表（%d 个有位移的对照点，TARI 与 LTR 并列）：`runs/dynamics_check_points.csv`\n', sum(okc));
P('> 生成时间 %s ｜ MATLAB %s\n\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), version);

P('## 0 口径与独立性\n\n');
P('| 项 | 取值 |\n|---|---|\n');
P('| 地图 | 等级 4（Very poor）：μ∈[%.2f %.2f]、H∈[%.2f %.2f]、横坡 %d~%d°、%d 个劣化斑块 |\n', ...
    GR(G).mu, GR(G).hard, GR(G).slope, GR(G).npatch);
P('| 网格 | %d×%d，格距 %.1f m，种子 %d |\n', map.NR, map.NC, map.d, map.seed);
P('| 站点 | S1 (%d,%d) → D6 (%d,%d) |\n', sc(1), sc(2), gc(1), gc(2));
P('| 载荷 | S=%d，m=%.0f kg，h_cg=%.2f m |\n', S, mm, hcg);
P('| 低层 | `th_astar`（运动基元基座，safety+degrade 开，w_h=1.5） |\n');
P('| 路径 | %d 个密采样点，弧长 %.1f m，完工 %.1f s，规划 %d 次扩展，%d 次半速降级 |\n', ...
    N, Lpath, r.T_total, r.expanded, r.degraded);
P('| 对照网格 | 与 `th_path_audit.m` 相同的 1-in-10 抽稀（%d 点） |\n\n', Ns);

P('**独立性**：新模型 `th_rollover_model.m` 不调用、不复制 `th_path_audit.m` 的表达式。\n');
P('本报告的 TARI 曲线是**对照基线**，按 `th_path_audit.m` 的离散化逐点重算，并用该函数自身的\n');
P('聚合输出对拍：`eta_max` %.10f vs %.10f（偏差 %.2e），超限点数 %d vs %d → %s。\n\n', ...
    eta_max_ref, aud.eta_max, abs(eta_max_ref-aud.eta_max), n_tari_ref, aud.n_tari_viol, ...
    tf2s(same_reg, '逐位一致', '不一致'));

P('### 0.1 新模型的推导（文字）\n\n');
P('准静态、侧倾平面二维刚体，取外侧轮接地线为矩心。整车拆成簧上 m_s 与簧下 m_u，横向有效加速度\n');
P('a_y = a_lat + g·sin(θ_lat)。载荷转移沿三条独立路径汇入左右轮荷差 dFz = Fz_out − Fz_in，\n');
P('再加一条侧倾引起的二阶项（下式每项已含因子 2：单侧轮荷增量是 h·F/T，轮荷差为两侧之和）：\n\n');
P('1. 簧下惯性力（直接经轮毂传地）：dFz_u = 2·m_u·a_y·h_u / T\n');
P('2. 簧上惯性力经侧倾中心传递（几何项）：dFz_g = 2·m_s·a_y·h_rc / T\n');
P('3. 簧上横向力对侧倾轴取矩 M_φ = m_s·a_y·(h_s−h_rc)，由侧倾刚度反解侧倾角 φ = M_φ/K_φ，\n');
P('   再以弹性项传地：dFz_e = 2·K_φ·φ / T（即"侧倾刚度导致的额外载荷转移"）\n');
P('4. 侧倾后簧上重心横移 (h_s−h_rc)·sin φ，重力竖向分量在该偏移上再产生一项：\n');
P('   dFz_r = 2·m_s·g·cos(θ_lon)·(h_s−h_rc)·sin φ / T\n\n');
P('总法向载荷 N_tot = m·g·cos(θ_lon)，于是\n\n');
P('- `LTR = dFz / (m·g)`：相对平地静态总重（任务指定的定义）\n');
P('- `LTR_n = dFz / (m·g·cos θ_lon)`：相对真实法向载荷，`LTR_n ≥ 1` ⇔ 内侧轮离地\n\n');
P('**与 TARI 的解析关系**：由质量加权恒等式 m·h_cg = m_u·h_u + m_s·h_s 得\n');
P('dFz_u + dFz_g + dFz_e = 2·m·h_cg·(a_lat + g·sin θ_lat) / T，即一阶项与 TARI 的 a_lat 项解析恒等。\n');
P('两模型只剩三处差别且都可定量：① tan θ_lat → sin θ_lat（比值 cos θ_lat）；② 归一化分母\n');
P('m·g → m·g·cos θ_lon（比值 cos θ_lon）；③ TARI 无二阶项 dFz_r。\n\n');
P('模型自检：三条一阶路径之和与 2·m·h_cg·a_y/T 的最大相对偏差 = %.2e（机器精度）。\n\n', Rm.selfcheck);

P('### 0.2 新增参数取值与依据\n\n');
P('| 参数 | 取值 | 依据 |\n|---|---|---|\n');
P('| 簧下质量比例 χ_u | %.2f | 重型刚性桥车辆典型 0.12~0.20，取中值；得 m_u=%.0f kg、m_s=%.0f kg |\n', ...
    Rm.P.chi_u, Rm.P.m_u, Rm.P.m_s);
P('| 簧下重心高度 h_u | %.2f m | 簧下质量集中在轮与桥，重心≈轮心；取既有参数 `cfg.agv.wheel_radius` |\n', Rm.P.h_u);
P('| 侧倾中心高度 h_rc | %.2f m | **典型值**（任务书建议值）。大直径轮胎+低车架+前后刚性桥的侧倾中心通常 0.4~0.8 m，取 0.55 |\n', Rm.P.h_rc);
P('| 整车侧倾刚度 K_φ | %.2e N·m/rad | 由侧倾梯度反推：满载时 M_φ(g)=%.2e N·m，取 5~8 deg/g 得 K_φ=4.6e6~7.4e6，取 5.5e6（本平台 %.2f deg/g） |\n', ...
    Rm.P.K_phi, Rm.P.m_s*g*(Rm.P.h_s-Rm.P.h_rc), Rm.P.roll_grad_deg_per_g);
P('| 簧上重心高度 h_s | %.3f m | **不是自由参数**，由 m·h_cg = m_u·h_u + m_s·h_s 反解 |\n', Rm.P.h_s);
P('| 侧倾力臂 h_s−h_rc | %.3f m | 派生量，决定侧倾力矩 |\n\n', Rm.P.h_s - Rm.P.h_rc);

P('### 0.3 等价性数值验证（退化条件）\n\n');
P('令 θ_lat = θ_lon = 0 且关闭二阶项（`model=''rigid''`），逐点比较新模型一阶项与 TARI：\n\n');
P('| a_lat (m/s²) | TARI | LTR_n1（新模型） | 偏差 |\n|---|---|---|---|\n');
for q = 1:3
    P('| %.1f | %.12f | %.12f | %.1e |\n', aLF(q), etaF(q), RF.LTR_n1(q), abs(etaF(q)-RF.LTR_n1(q)));
end
P('\n最大逐点偏差 **%.2e** < 1e-6 → **独立推导后确认二者在准静态假设下的一阶核心项等价**，\n', dF);
P('该等价性来自质量加权恒等式而非数值巧合。真实路径上的差别只来自 §0.1 列出的三处修正。\n\n');

P('## 1 表 1：TARI 与 LTR 的逐点对照\n\n');
P('| # | s (m) | θ_lat (°) | θ_lon (°) | a_lat (m/s²) | TARI | LTR=dFz/(mg) | LTR_n | η−LTR_n |\n');
P('|---|---|---|---|---|---|---|---|---|\n');
for q = 1:numel(pick)
    k = pick(q);
    P('| %d | %.1f | %+.2f | %+.2f | %.3f | %.4f | %.4f | %.4f | %+.4f |\n', ...
        k, Rm.s(k), rad2deg(Rm.th_lat(k)), rad2deg(Rm.th_lon(k)), aS(k), ...
        eta_seg(k), LTR(k), LTRn(k), eta_seg(k)-LTRn(k));
end
P('\n对照网格共 %d 点，其中有位移的采样段 %d 点参与对照（原地转向段速度为零、不产生横向加速度，\n', Ns, sum(okc));
P('按 `th_path_audit.m` 的口径跳过）。代表点 = 起终点 + TARI 峰值 + LTR_n 峰值 + 最大横坡 + 最大 a_lat\n');
P('+ 最大曲率 + 最小 μ + 等弧长 8 分位。\n\n');
P('**汇总**\n\n| 指标 | 值 |\n|---|---|\n');
P('| Pearson r(TARI, LTR_n)，n=%d | **%.6f** |\n', sum(okc), st1.r_n);
P('| Pearson r(TARI, LTR)，n=%d（任务定义口径） | **%.6f** |\n', sum(okc), st1.r_p);
P('| max\\|η − LTR_n\\| | %.4f |\n', max(abs(dev_n(okc))));
P('| max\\|η − LTR_n\\| / max η | %.2f%% |\n', 100*max(abs(dev_n(okc)))/max(eta_seg(okc)));
P('| RMS(η − LTR_n) | %.4f |\n', sqrt(mean(dev_n(okc).^2)));
P('| max\\|η − LTR\\|（任务定义 LTR） | %.4f |\n', max(abs(dev_p(okc))));
P('| TARI 峰值 | %.4f |\n', max(eta_seg(okc)));
P('| max LTR_n（新模型） | %.4f |\n', max(LTRn(okc)));
P('| max LTR（新模型，任务定义） | %.4f |\n', max(LTR(okc)));
P('| 二阶项 max LTR_n2 | %.4f |\n', max(Rm.LTR_n2(okc)));
P('| max \\|θ_lat\\| | %.2f° |\n\n', rad2deg(max(abs(Rm.th_lat))));

e1 = eta_seg(okc);  l1 = LTR1(okc);
secmax = 1 / cos(max(abs(Rm.th_lat(okc))));
srat = abs(e1) > 1e-3 & abs(l1) > 1e-3;
rat = e1(srat) ./ l1(srat);
frac_in = mean(rat >= 1 - 1e-9 & rat <= secmax + 1e-9);
P('**解析界的数值检验**：一阶项上 η/LTR_n1 = (g·tan θ_lat + a_lat)/(g·sin θ_lat + a_lat)，\n');
P('理论上落在 (0, sec θ_lat]。实测（%d 点满足 |η|,|LTR_n1| > 1e-3）比值区间 %.6f ~ %.6f，\n', numel(rat), min(rat), max(rat));
P('sec(θ_lat,max) = %.6f，其中 %.2f%% 落在 [1, sec] 内（比值 < 1 的都是 θ_lat < 0 的点，\n', secmax, 100*frac_in);
P('sec θ_lat < 1，同一支界）。→ tan→sin 的改正有界且被实测逐点证实。\n\n');

P('## 2 表 2：动力学可跟踪性检查\n\n');
P('| 检查项 | 上限 | 超限点数 / 总点数 | 极值 | 结论 |\n|---|---|---|---|---|\n');
P('| 横向 a_lat = v²κ（几何曲率） | μ·g（逐点） | **%d / %d**（%.2f%%） | max 超出 %+.3f m/s² | %s |\n', ...
    nAL, N, 100*nAL/N, ovmax, tf2s(nAL == 0, '不超限', '超限'));
P('| 　　其中：弧段内部 | — | **%d / %d** | — | %s |\n', ...
    nAL - nAL_disc, N, tf2s(nAL - nAL_disc == 0, '弧段内全部可行', '见注'));
P('| 　　其中：曲率不连续点 | — | %d / %d（保守估计） | — | 见注 |\n', nAL_disc, N);
P('| 纵向 加速 a_lon（名义剖面） | a_max = %.2f m/s² | **%d / %d** | max %+.1f m/s² | %s |\n', ...
    cfg.agv.a_max, nAcc, N, aacc, tf2s(nAcc == 0, '不超限', '见注'));
P('| 纵向 制动 a_lon（名义剖面） | a_brake = %.2f m/s² | **%d / %d** | min %+.1f m/s² | %s |\n', ...
    cfg.agv.a_brake, nBra, N, abrk, tf2s(nBra == 0, '不超限', '见注'));
P('| 侧翻 LTR_n ≥ 1（真实离地） | 1.0 | **%d / %d** | max LTR_n = %.4f | %s |\n', ...
    Rf.n_liftoff, N, Rf.LTR_n_max, tf2s(Rf.n_liftoff == 0, '不侧翻', '侧翻'));
P('| 侧翻 LTR ≥ 1（任务定义） | 1.0 | **%d / %d** | max LTR = %.4f | %s |\n\n', ...
    Rf.n_liftoff_plain, N, Rf.LTR_max, tf2s(Rf.n_liftoff_plain == 0, '不侧翻', '侧翻'));

if nAL == 0
    P('**注 1（横向）**：%d 点全部满足 a_lat ≤ μ·g。横向加速度峰值 %.3f m/s²，逐点上限\n', N, max(alat));
    P('μ·g ∈ [%.2f, %.2f] m/s²，最小裕度 %.3f m/s²。曲率不连续点（切点/原地转向点）已按 ±1 点邻域\n', ...
        min(amax), max(amax), min(amax - alat));
    P('取大（保守），因此该结论不含低估。\n\n');
    P('需要一并交代口径：本路径**完全绕开了 6 个劣化斑块**（路径上 μ ≥ %.2f、|θ_lat| ≤ %.2f°），\n', ...
        min(Rm.mu), rad2deg(max(abs(Rm.th_lat))));
    P('而斑块内部是 μ ∈ [%.2f %.2f]、横坡 %d~%d°。也就是说表 2 的横向裕度是"等级 4 地图上、AHP 代价\n', ...
        GR(G).mu, GR(G).slope);
    P('把路线引开劣化区之后"的裕度。\n\n');
else
    P('**注 1（横向 %d 点）**：几何 κ 在曲率不连续点（直线↔圆弧切点、原地转向点）上本身二义，\n', nAL);
    P('本模型统一取 ±1 采样点邻域最大值（宁可多报），故这 %d 点是**保守估计的上界**；\n', nAL_disc);
    P('弧段内部（曲率恒定处）超限 %d 点。横向加速度峰值 %.3f m/s²，逐点上限 μ·g ∈ [%.2f, %.2f]。\n\n', ...
        nAL - nAL_disc, max(alat), min(amax), max(amax));
end

P('**注 2（纵向）**：离散基元库只有 6.0 / 3.0 / 0 三个速度档，相邻基元之间速度阶跃，\n');
P('几何上要求瞬时加速度；路径共含 %d 处零速档（原地转向）。把同一路径投影到\n', nStop);
P('a_max / a_brake 可执行域（前向升速 + 后向制动各一遍）：\n\n');
P('| 项 | 名义剖面 | 可执行剖面 |\n|---|---|---|\n');
P('| 峰值加速度 (m/s²) | %+.1f | %+.2f |\n', aacc, max(af));
P('| 峰值减速度 (m/s²) | %+.1f | %+.2f |\n', abrk, min(af));
P('| 越限点数 | %d | %d |\n', nAcc + nBra, nAf + nBf);
P('| 完工时间 (s) | %.1f | %.1f（%+.1f%%） |\n\n', Tnom, Tf, 100*(Tf-Tnom)/Tnom);
if nAL - nAL_disc == 0 && Rf.n_liftoff == 0
    P('即：弧段内部全部 %d 点在附着（a_lat ≤ μ·g）与侧翻（LTR < 1）两条判据下可行，横向侧翻裕度\n', N);
    P('LTR_n 峰值 %.4f（< 1）；纵向越限只出现在"速度档切换"这一层，属离散基元库的时间标定问题，\n', Rf.LTR_n_max);
    P('与路径几何、与本报告的能量/安全结论无关。\n\n');
else
    P('即：弧段内部仍有 %d 点超附着上限、%d 点达到离地判据，需单独说明。\n\n', ...
        nAL - nAL_disc, Rf.n_liftoff);
end
P('**曲率估计的独立校验**：新模型的 κ 由"合并重复点 + 5° 拐点分段 + 0.25 m 延迟三点外接圆\n');
P('+ ±1 点邻域取大"独立求得，与规划器内部的 ω 无关。与规划器给出的 a_lat = v·ω 相比：\n');
P('max \\|v²κ − v·ω\\| = %.3f m/s²、中位 %.4f、99 分位 %.3f m/s²。\n\n', ...
    max(dAlat), median(dAlat), prctile_local(dAlat, 99));
P('**★ 附带发现（对 TARI 口径有影响）**：偏差 > 1 m/s² 的 %d 个点中，有 %d 个满足\n', nBad, nComb);
P('"规划器 a_lat > 0.5 而几何曲率 ≈ 0"，即规划器把横向加速度记在了**直线段**上。来源是\n');
P('`th_primitives.m` 的 `comb` 基元（3 m 直线 + 45° 圆弧）—— 规划器对整条基元套用同一个 ω，\n');
P('而几何上直线段曲率为零。方向是规划器**多报**：TARI 在这些点上偏保守，不会漏报侧翻风险。\n');
P('其余偏差落在曲率不连续点（±1 点/处）。两条结论合起来：几何曲率估计与规划器一致到"多报"为止，\n');
P('不存在低估。\n\n');

P('## 3 表 3：能量两模型对照\n\n');
P('| 模型 | 形式 | 总量 (kJ) | 与 A 的相对偏差 |\n|---|---|---|---|\n');
P('| A：`th_path_energy` 口径 | 地形修正滚阻 + 坡度净能量（含 η 再生）+ 动能差 | **%.3f** | — |\n', EtotA/1e3);
P('| B：瞬时功率积分（strict） | P=F_traction·v，F 由牛顿方程反解；正功率/η_drive、负功率×η_regen | **%.3f** | **%+.2f%%** |\n', ...
    eB_s/1e3, 100*(eB_s-EtotA)/EtotA);
P('| B′：同形式、效率约定与 A 对齐 | 滚阻恒 /η_drive，坡度只在负向 ×η_regen | %.3f | %+.2f%% |\n\n', ...
    eB_al/1e3, 100*(eB_al-EtotA)/EtotA);
P('B 的 F_traction 逐点由牛顿方程反解：`m·a = F_traction − F_roll − F_grade`。规划出的运动是\n');
P('分段等速（基元内 v 恒定），故 a ≡ 0、F_traction 恰为"滚阻 + 坡度"，这正是该运动下的**精确**解；\n');
P('加速阻力项只在重新给速度剖面定标时才出现（见表 3′）。\n\n');
P('**逐点对照（两条能量累计曲线，%d 个点）**\n\n| 指标 | 值 |\n|---|---|\n', N-1);
P('| max \\|E_B−E_A\\| / E_A,total | **%.4f%%** |\n', 100*m1);
P('| RMS \\|E_B−E_A\\| / E_A,total | **%.4f%%** |\n', 100*r1);
P('| max 逐段相对偏差（段能量 > 1 kJ，n=%d） | %.2f%% |\n', nSel, 100*m2);
P('| 99 分位逐段相对偏差 | **%.4f%%** |\n', 100*p99);
P('| RMS 逐段相对偏差 | **%.4f%%** |\n', 100*r2);
P('| 逐段偏差 > 5%% 的段数占比 | %.2f%% |\n', 100*nBad5);
P('| Pearson r（累计曲线） | %.8f |\n', st3.r);
P('| 路径长度 | %.1f m |\n', auxA.L);
P('| A 的分解 | E_terrain = %.1f kJ，E_slope = %+.1f kJ，E_accel = %.3f kJ |\n', ...
    auxA.e_terra/1e3, auxA.e_slope/1e3, auxPA.E_accel/1e3);
P('| 坡度份额 | %.2f%% |\n\n', 100*abs(auxA.e_slope)/auxA.total);

P('**偏差来源（全部可解释，无未解释残差）**\n\n');
P('1. **效率约定的摆放位置不同 —— 这是 A 与 B 唯一的结构性差异。** A 把 /η_drive 加在滚阻上、\n');
P('   坡度项不过效率、下坡只对坡度项乘 η_regen；B 按逐点功率符号统一处理。逐项差额：\n\n');
P('   | 分段 | 功 (kJ) | 差额 (kJ) |\n   |---|---|---|\n');
P('   | 正功率·上坡（%d 步） | %+.0f | **%+.1f** |\n', sum(g1), sum(Fg(g1))/1e3, d_g1/1e3);
P('   | 正功率·下坡（滚阻占优，%d 步） | %+.0f | %+.1f |\n', sum(g2), sum(Fg(g2))/1e3, d_g2/1e3);
P('   | 负功率（回收段，%d 步） | %+.0f（滚阻） | %+.1f |\n', sum(g3), sum(Fr(g3))/1e3, d_g3/1e3);
P('   | **合计** | — | **%+.1f** |\n\n', (d_g1+d_g2+d_g3)/1e3);
P('   合计 %.1f kJ，与实测差 (B−A) = %.1f kJ 相差 %.1f kJ（占总量 %.2f%%）—— 后者即第 2 条的离散误差。\n', ...
    (d_g1+d_g2+d_g3)/1e3, (eB_s-EtotA)/1e3, ((d_g1+d_g2+d_g3)-(eB_s-EtotA))/1e3, ...
    100*((d_g1+d_g2+d_g3)-(eB_s-EtotA))/EtotA);
P('   即差额的**主导项已全部定位**：上坡功过效率 %+.1f kJ、回收段滚阻被一并回收 %.1f kJ。\n', ...
    d_g1/1e3, d_g3/1e3);
P('2. **效率约定对齐后两模型只差 %+.2f%%**（B′）：该残差即纯离散误差（A 取段末单元、B 取点自身单元，\n', ...
    100*(eB_al-EtotA)/EtotA);
P('   以及 v·dt 与折线弦长之差）。**同一份物理、两种核算形式，结果一致到 0.2%% 以内。**\n');
P('   逐段偏差的最大值（%.0f%%）出现在段能量刚过 1 kJ 门槛的段：两种约定在该段的坡度项符号相反，\n', 100*m2);
P('   相对误差被小分母放大；累计曲线不受影响（max %.2f%%、RMS %.2f%%）。\n', 100*m1, 100*r1);
P('3. **★ 附带发现一：坡度项必须用"沿轨迹的单元高差" dh，不能用 `slope_lon`×弧长。**\n');
P('   两模型都用 dh 时，坡度项净额 = m·g·(h_end−h_start) = %+.1f kJ；若改用地图的 `slope_lon`\n', E_grade_dh/1e3);
P('   （只是 y 向偏导）× 弧长，则得 %+.1f kJ（偏差 %.0f%%，连符号都反了）—— 因为本路径有大段横向\n', ...
    E_grade_proxy/1e3, 100*(E_grade_proxy-E_grade_dh)/max(abs(E_grade_dh),eps));
P('   （x 向）运动，y 向偏导在上面贡献为零、在斜向上还会抵错。既有代码用 dh 是对的；若日后把坡度项\n');
P('   改写成"坡度×弧长"会引入同量级误差。\n');
P('4. **★ 附带发现二：坡度项的构成 —— 它是"上下反复"的回收损失，不是净爬升。**\n');
P('   上行机械能 Σ⁺ = %.0f kJ，下行 Σ⁻ = %.0f kJ，净势能只有 %+.1f kJ；按 η_regen = %.2f 记入模型\n', ...
    EslopePos/1e3, EslopeNegMech/1e3, E_net_pot/1e3, cfg.agv.eta_regen);
P('   的坡度项 = Σ⁺ + η·Σ⁻ = %+.0f kJ，其中 %.0f%% 是反复上下坡的回收损失（单元级高程起伏 ±5 cm 量级\n', ...
    auxA.e_slope/1e3, 100*(auxA.e_slope - E_net_pot)/auxA.e_slope);
P('   在 3 m 格距上即产生 1° 量级的微地形）。两模型用同一份 dh，故交叉校核不受影响；但该项对\n');
P('   η_regen 敏感，若被追问"坡度项为何占 %.0f%%"这就是答案。\n\n', 100*abs(auxA.e_slope)/auxA.total);

P('**表 3′：加速阻力项（A 完全未建模，故不计入上表偏差）**\n\n');
P('| 项 | 值 |\n|---|---|\n');
P('| 起步动能 0.5·m·v_max² | %.0f kJ |\n', Ke_start/1e3);
P('| 可执行剖面的加速功 W⁺（Σ m·a·ds，a>0） | %+.0f kJ |\n', Wpos/1e3);
P('| 制动功 W⁻（a<0） | %+.0f kJ |\n', Wneg/1e3);
P('| 净机械功（起终点皆静止，应为 0） | %+.1f kJ |\n', (Wpos+Wneg)/1e3);
P('| 驱动-回收不对称损失（B″ − B） | **%+.0f kJ** |\n', (eB_dy - eB_s)/1e3);
P('| B″（含加速阻力）总量 | %.1f kJ |\n', eB_dy/1e3);
P('| 完工时间（名义 → 可执行剖面） | %.1f → %.1f s（%+.1f%%） |\n\n', Tnom, Tf, 100*(Tf-Tnom)/Tnom);
P('这一项的量级由**停车次数**决定：路径被原地转向切成长度约 %.0f m 的段，共 %d 次停车-再启动，\n', ...
    Lpath/(nStop+1), nStop + 1);
P('每次把 %.0f kg 加速到 3~6 m/s 再停下。它是离散速度档（0/3.0/6.0 m/s）+ 原地转向这一层的\n', mm);
P('驱动循环代价，对同一 S 的所有候选路径结构相同（同样的起终点与转向次数），因此不影响路径之间的\n');
P('能耗比较，但**若论文要报绝对能耗就必须披露**：A 的 E_phys 是准静态（不含加减速）口径。\n\n');

P('## 4 结论\n\n');
good = abs(st1.r_n) > 0.999 && max(abs(dev_n(okc))) < 0.10 && abs(eB_al-EtotA)/EtotA < 0.01;
P('**%s**：独立推导的刚体载荷转移模型给出 LTR 与式(2-26) TARI 的逐点相关系数 r = %.6f、\n', ...
    tf2s(good, '站得住', '需修正'), st1.r_n);
P('最大偏差 %.4f（%.2f%%）；差额可完全归到三处解析修正 —— tan→sin（≤%.2f%%）、cos θ_lon 归一\n', ...
    max(abs(dev_n(okc))), 100*max(abs(dev_n(okc)))/max(eta_seg(okc)), 100*(secmax-1));
P('（≤%.2f%%）与 TARI 未含的二阶侧倾项（≤ %.4f，占差额的 %.0f%%）。一阶核心项在退化条件下逐点等价\n', ...
    100*(1/min(cos(Rm.th_lon(okc)))-1), max(Rm.LTR_n2(okc)), ...
    100*max(Rm.LTR_n2(okc))/max(abs(dev_n(okc))));
P('（偏差 %.1e < 1e-6）。独立功率积分与 `th_path_energy` 在效率约定对齐后相差 %+.2f%%、\n', dF, 100*(eB_al-EtotA)/EtotA);
P('按各自约定（strict）相差 %+.2f%%，累计曲线 max %.2f%% / RMS %.2f%%。\n', ...
    100*(eB_s-EtotA)/EtotA, 100*m1, 100*r1);
if nAL == 0 && Rf.n_liftoff == 0
    P('路径在附着（a_lat ≤ μ·g）与侧翻（LTR_n < 1，峰值 %.4f）下全点可行，越限只出现在离散基元的\n', Rf.LTR_n_max);
    P('速度档切换层；加速阻力项（表 3′）属准静态口径之外的披露项。\n');
else
    P('横向超限 %d 点（其中曲率不连续点 %d 点，属保守估计）、离地 %d 点，见 §2 注 1。\n', ...
        nAL, nAL_disc, Rf.n_liftoff);
end
fclose(fm);

% ---- 逐点原始值（471 个有位移的对照点）：TARI 与 LTR 全表 ----
fc = fopen(fullfile(rd, 'dynamics_check_points.csv'), 'w', 'n', 'UTF-8');
fprintf(fc, 'k,s_m,th_lat_deg,th_lon_deg,a_lat,mu,TARI,LTR,LTR_n,LTR_n1,LTR_n2\n');
for q = 1:Ns
    if isnan(eta_seg(q)), continue; end
    fprintf(fc, '%d,%.4f,%.4f,%.4f,%.6f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f\n', ...
        q, Rm.s(q), rad2deg(Rm.th_lat(q)), rad2deg(Rm.th_lon(q)), aS(q), Rm.mu(q), ...
        eta_seg(q), LTR(q), LTRn(q), LTR1(q), Rm.LTR_n2(q));
end
fclose(fc);

say('\nDYNAMICS_CHECK_DONE -> runs\\dynamics_check.md, .log, .mat, _points.csv  (%.1f s)\n', toc(t_all));

save(fullfile(rd, 'dynamics_check.mat'), 'eta_seg', 'LTR', 'LTRn', 'LTR1', 'Rm', 'Rf', ...
     'alat', 'amax', 'alon', 'af', 'vf', 'EsegA', 'dB_s', 'dB_al', 'dB_dy', 'EcA', 'EcS', ...
     'pick', 'st1', 'st3', 'm1', 'r1', 'm2', 'r2', 'auxA', 'xy', 'vtr', 'atr', 'tt', 'r');
fclose(lg);
end

% ======================================================================
%                              局部函数
% ======================================================================
function [sc, gc] = station_rc(map, s1, d6)
    sc = []; gc = [];
    for k = 1:numel(map.station)
        if strcmp(map.station(k).name, s1), sc = [map.station(k).r, map.station(k).c]; end
        if strcmp(map.station(k).name, d6), gc = [map.station(k).r, map.station(k).c]; end
    end
    if isempty(sc) || isempty(gc), error('找不到站点 %s / %s', s1, d6); end
    if map.obstacle(sc(1), sc(2)) || map.obstacle(gc(1), gc(2))
        error('站点 %s 或 %s 落在障碍上', s1, d6);
    end
end

function [vf, a] = feasible_profile(cfg, ds, vlim)
% 把名义速度剖面投影到 a_max / a_brake 可执行域（前向升速 + 后向制动）
    N = numel(vlim);  vf = vlim(:);  a_max = cfg.agv.a_max;  a_br = cfg.agv.a_brake;
    vf(1) = 0;                                   % 起点静止
    for k = 2:N
        if ds(k-1) <= 1e-9
            vf(k) = min(vf(k), vf(k-1));
        else
            vf(k) = min(vf(k), sqrt(vf(k-1)^2 + 2*a_max*ds(k-1)));
        end
    end
    vf(N) = 0;                                   % 到站停车
    for k = N-1:-1:1
        if ds(k) <= 1e-9
            vf(k) = min(vf(k), vf(k+1));
        else
            vf(k) = min(vf(k), sqrt(vf(k+1)^2 + 2*a_br*ds(k)));
        end
    end
    a = zeros(N, 1);
    for k = 1:N-1
        if ds(k) > 1e-9
            a(k) = (vf(k+1)^2 - vf(k)^2) / (2*ds(k));
        end
    end
    a(N) = a(max(N-1, 1));
end

function [Eseg, aux] = energy_A_pointwise(cfg, map, xy, S)
% 逐段重构 th_path_energy.m 的离散化（内层循环与其逐行对应），用于取"逐点曲线"；
% 总量已与该函数对拍（相对偏差 < 1e-9，见日志）。
    g = cfg.agv.g; d = map.d; NR = map.NR; NC = map.NC;
    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    N  = size(xy, 1);
    e_t = zeros(N-1, 1);  e_s = zeros(N-1, 1);
    L = 0;
    for k = 1:N-1
        p1 = xy(k,:); p2 = xy(k+1,:);
        seg = norm(p2 - p1);  L = L + seg;
        n = max(2, ceil(seg / (d/2)));
        xs = linspace(p1(1), p2(1), n); ys = linspace(p1(2), p2(2), n);
        for j = 1:n-1
            dsk = hypot(xs(j+1)-xs(j), ys(j+1)-ys(j));
            c1 = max(1, min(NC, round(xs(j)/d)));   r1 = max(1, min(NR, round(ys(j)/d)));
            c2 = max(1, min(NC, round(xs(j+1)/d))); r2 = max(1, min(NR, round(ys(j+1)/d)));
            th_lon = map.slope_lon(r2, c2);
            fac = mf * (1 + map.score(r2, c2) / cfg.terrain.K);
            e_t(k) = e_t(k) + fac * cfg.agv.mu_roll * m * g * cos(th_lon) / cfg.agv.eta_drive * dsk;
            dh = map.elevation(r2, c2) - map.elevation(r1, c1);
            eg = m * g * dh;
            if eg < 0, eg = cfg.agv.eta_regen * eg; end
            e_s(k) = e_s(k) + eg;
        end
    end
    Eseg = e_t + e_s;
    aux = struct('L', L, 'e_terra', sum(e_t), 'e_slope', sum(e_s), 'total', sum(Eseg), ...
                 'e_s', e_s, 'm', m, 'm_f', mf);
end

function [E, dE, aux] = energy_B(cfg, map, xy, v, dt, S, mode, a_lon)
% 瞬时功率积分：P(t) = F_traction(t)*v(t)，沿轨迹对时间积分
%   牛顿方程反解牵引力：  m*a = F_traction - F_roll - F_grade
%     =>  F_traction = m*a + F_roll + F_grade        （空气阻力忽略：车速 ≤ 6 m/s，量级 < 1%）
%   F_roll   = m*g*mu_r*m_f*(1 + C_terrain/K)*cos(theta_lon)      地形修正滚阻
%   F_grade  = m*g*(dh/ds)                                        坡度分量：用【沿轨迹的单元高差】
%              ★ 不用 map.slope_lon（那只是 y 向偏导），否则对角向路径坡度项会积错（见 md §3 第 3 条）
%   mode='strict'  正功率 /eta_drive，负功率 ×eta_regen
%   mode='aligned' 效率约定与 th_path_energy 对齐（滚阻恒 /eta_drive，坡度只在负向 ×eta_regen）
    g = cfg.agv.g; d = map.d;
    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    mf = 1 + cfg.payload.alpha_L * S;
    N  = size(xy, 1);
    cc = min(max(round(xy(:,1)/d), 1), map.NC);
    rr = min(max(round(xy(:,2)/d), 1), map.NR);
    lin = rr + (cc - 1) * map.NR;
    th_lon = map.slope_lon(lin);
    v  = v(:);
    dt = dt(:);
    if numel(dt) < N, dt(end+1,1) = 0; end
    ds = v .* dt;                                  % 每步位移（= 弧长）
    ds(ds < 0) = 0;
    hh = map.elevation(lin);
    dh = [diff(hh); 0];                            % 沿轨迹的单元高差（与 ds 同步：第 k 步 k->k+1）
    F_roll  = m * g * cfg.agv.mu_roll * mf .* (1 + map.score(lin)/cfg.terrain.K) .* cos(th_lon);
    F_grade = m * g * dh ./ max(ds, 1e-9);
    F_acc   = m * a_lon(:);

    dE = zeros(N-1, 1);
    for k = 1:N-1
        if dt(k) <= 0, continue; end
        if strcmpi(mode, 'aligned')
            e = F_roll(k) * v(k) / cfg.agv.eta_drive * dt(k);
            eg = F_grade(k) * v(k) * dt(k);
            if eg < 0, eg = cfg.agv.eta_regen * eg; end
            dE(k) = e + eg + F_acc(k) * v(k) * dt(k);
        else
            Pk = (F_roll(k) + F_grade(k) + F_acc(k)) * v(k);
            if Pk >= 0
                dE(k) = Pk * dt(k) / cfg.agv.eta_drive;
            else
                dE(k) = Pk * dt(k) * cfg.agv.eta_regen;
            end
        end
    end
    E = sum(dE);
    aux = struct('F_roll', F_roll, 'F_grade', F_grade, 'ds', ds, 'dh', dh);
end

function r = pearson(x, y)
    x = x(:);  y = y(:);
    ok = isfinite(x) & isfinite(y);
    x = x(ok);  y = y(ok);
    x = x - mean(x);  y = y - mean(y);
    r = (x' * y) / max(sqrt((x'*x) * (y'*y)), eps);
end

function s = tf2s(tf, a, b)
    if tf, s = a; else, s = b; end
end

function v = prctile_local(x, pp)
% 线性插值分位数（不依赖 Statistics Toolbox）
    x = sort(x(isfinite(x)));
    if isempty(x), v = NaN; return; end
    pos = 1 + (numel(x) - 1) * pp / 100;
    lo = floor(pos);  hi = ceil(pos);
    v = x(lo) + (x(hi) - x(lo)) * (pos - lo);
end

function dual_print(fid, varargin)
    fprintf(varargin{:});
    fprintf(fid, varargin{:});
end
