function a = th_path_audit_v2(cfg, map, xy, S, vtrace, atrace, opt)
% TH_PATH_AUDIT_V2  逐点态 TARI / 附着后验审计（v1 的两处接缝缺陷已修）
%
% 与 modules/th_path_audit.m（v1，不改）的差别只有三处：
%
%  【缺陷 1：前视】v1 把整条路径每 10 点抽 1（≈1.2 m），每个子区间统一用【终点】的
%    a_lat 计费。子区间跨过「直线→急转」的基元接缝时，直线最后 ~1.2 m 的坡上位置
%    会被记上后一个基元的离心加速度 —— 实测出现「峰值格内 25–308 个原始点 a_lat 全为 0，
%    却被按 a_lat=6.00 计费」的幻影越阈。
%    v2：**不做抽稀、不做区间归属**，先逐原始点算 η（见下），需要加密时按【区间起点】的
%    a_lat 在区间内线性插值 —— 即 a_lat 的归属方向由"终点"改为"起点"，与运动基元的
%    阶跃输入语义一致（ω 在基元开始时施加）。
%
%  【缺陷 2：arc 首点】th_astar 导出 atrace 时给整条基元（含首点）赋 |v·ω|；
%    而 th_cost / th_cost_batch 的 is_arc = (t > tl)，arc 的 tl = 0 ⇒ **首点 a_lat 记 0**；
%    comb 的直线前缀（t <= tl）同样记 0，但 atrace 在那里也是 |v·ω|。
%    v2 用【几何航向变化】判定"该点是否真的在转"（直线上航向逐点完全不变），
%    两种接缝约定由 opt.junction 控制：
%      'planner' （默认）—— 基元首点 a_lat 记 0：与 th_cost 完全一致，
%                            用于与规划器判据对表（本文件同时返回 eta_cost 做验收）
%      'physical'        —— 基元首点按其 |v·ω| 计：更保守（该基元从第一秒就在转）
%    两种约定下，comb 的直线前缀都按 0 计（航向不变 ⇒ 没有离心加速度）。
%
%  【基元边界】由 xy 的重复点判定：th_astar 在拼接每个基元时必然把「上一基元末点」
%    再写一遍（traj 首点为 0，加平移后与上一行完全相同），故相邻两点逐位相等即基元边界。
%
% 输入与 v1 一致：cfg / map / xy / S / [vtrace] / [atrace] / [opt]
%   opt.junction : 'planner'（默认）| 'physical'
%   opt.dsub     : 段内加密步长 (m)，默认 0.5；当路径点距更粗时按区间起点 a_lat 插值
%
% 输出（结构体）：
%   eta_max / n_tari_viol / attach_margin_min / n_attach_viol / feasible   —— 与 v1 同名同义
%   eta_max_phys / n_tari_viol_phys      —— 'physical' 约定下的读数
%   eta_cost                             —— 按 th_cost 的抽稀规则（每基元每 5 点 + 末点）复算的
%                                           峰值，用于与 th_astar 的 res.eta_max 对表（验收 < 1e-3）
%   n_prim / n_junction_viol             —— 基元数 / 落在基元首点的越阈点数
%   pk_r / pk_c / pk_alat / pk_slat / pk_icode —— 峰值点位置、a_lat、坡度、点号
%   mode                                 —— 实际使用的 a_lat 来源：'atrace' | 'geom'
%
% 只读 cfg / map；不修改任何既有模块。

if nargin < 6, atrace = []; end
if nargin < 7 || isempty(opt), opt = struct(); end
if ~isfield(opt, 'junction') || isempty(opt.junction), opt.junction = 'planner'; end
if ~isfield(opt, 'dsub') || isempty(opt.dsub), opt.dsub = 0.5; end

g    = cfg.agv.g;
d    = map.d;  NR = map.NR;  NC = map.NC;
m    = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
hcg  = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
Q    = cfg.safety.Q;

N = size(xy, 1);
a = struct('eta_max', NaN, 'n_tari_viol', 0, 'attach_margin_min', NaN, 'n_attach_viol', 0, ...
           'feasible', false, 'eta_max_phys', NaN, 'n_tari_viol_phys', 0, 'eta_cost', NaN, ...
           'n_prim', 0, 'n_junction_viol', 0, 'pk_r', NaN, 'pk_c', NaN, 'pk_alat', NaN, ...
           'pk_slat', NaN, 'pk_icode', NaN, 'mode', 'atrace', 'Q', Q);
if N < 2, return; end

% ---------- 1) 基元边界（重复点）----------
dup = [false; all(abs(diff(xy)) < 1e-12, 2)];
b   = find(dup);                 % 每个新基元的首点（第一个基元首点 = 1）
primStart = false(N, 1);
primStart(1) = true;
primStart(b)  = true;
primStart     = primStart(:);
nPrim = sum(primStart);

% ---------- 2) 速度与横向加速度（逐点）----------
vt = [];
if nargin >= 5 && ~isempty(vtrace) && numel(vtrace) == N, vt = vtrace(:); end
at = [];
if ~isempty(atrace) && numel(atrace) == N, at = atrace(:); end
mode = 'atrace';
if isempty(at)
    mode = 'geom';
    at = zeros(N, 1);            % 由几何曲率在下面补
end

% 逐段位移方向（航向）；零位移段沿用下一段
segdx = [diff(xy(:,1)); 0];
segdy = [diff(xy(:,2)); 0];
segL  = hypot(segdx, segdy);
hd    = atan2(segdy, segdx);
for i = N-1:-1:1
    if segL(i) <= 1e-12, hd(i) = hd(min(i+1, N-1)); end
end
% 该点是否"真的在转"：本段航向与上一段不同（直线上逐位相同 ⇒ 差为 0）
turn = false(N, 1);
for i = 2:N-1
    if segL(i) <= 1e-12 || segL(i-1) <= 1e-12, continue; end
    dh = wrap_pi(hd(i) - hd(i-1));
    turn(i) = abs(dh) > 1e-9;
end

if strcmp(mode, 'geom')
    % 几何曲率：三点外接圆，窗口取 ±K 点（与 v1 的抽稀等效，但不改采样位置）
    K = 5;  KMAX = 1/6;
    for i = 1:N
        i1 = max(1, i-K);  i2 = min(N, i+K);
        if i1 == i || i2 == i, continue; end
        A = norm(xy(i1,:) - xy(i,:)); B = norm(xy(i,:) - xy(i2,:));
        C = norm(xy(i1,:) - xy(i2,:));
        s2 = (A+B+C)/2;
        ar = sqrt(max(s2*(s2-A)*(s2-B)*(s2-C), 0));
        kap = min(4*ar/(A*B*C + eps), KMAX);
        v = cfg.agv.v_max;
        if ~isempty(vt), v = max(vt(i), eps); end
        at(i) = v^2 * kap;
    end
end

% comb 的直线前缀：航向不变 ⇒ 即使 atrace 给了 |v·ω| 也按 0 计
atEff = at;
atEff(~turn) = 0;
atEff(1) = 0;                    % 首点没有"前一段"，不计离心项（与 v1/v2 一致）
% 基元首点的两种约定
atPlanner = atEff;
atPlanner(primStart) = 0;        % 与 th_cost 的 is_arc 首项 = 假 一致
atPhys    = atEff;               % 首点保留 |v·ω|

% ---------- 3) 逐点 η（不抽稀、不做区间归属）----------
lin  = cell_lin(xy, d, NR, NC);
slon = map.slope_lon(lin);
slat = map.slope_lat(lin);
muv  = map.friction(lin);
cos_lon = max(cos(slon), 0.2);

if isempty(vt), vv = cfg.agv.v_max * ones(N,1); else, vv = vt; end

[eta, mg] = eta_of(cfg, S, slat, slon, atEff, muv, g, hcg, vv);
a.eta_max_phys     = max(eta);
a.n_tari_viol_phys = sum(eta > Q);

etaP = eta_of(cfg, S, slat, slon, atPlanner, muv, g, hcg, vv);
a.n_tari_viol = sum(etaP > Q);
a.n_junction_viol = sum(etaP > Q & primStart);
[a.eta_max, i0] = max(etaP);
a.pk_r = mod(lin(i0)-1, NR) + 1;
a.pk_c = floor((lin(i0)-1)/NR) + 1;
a.pk_alat = atPlanner(i0);
a.pk_slat = slat(i0);
a.pk_icode = i0;

if strcmpi(opt.junction, 'physical')
    % 主读数改用 physical 约定（保守口径）；eta_max / n_tari_viol 同步换成 physical 的
    a.eta_max     = a.eta_max_phys;
    a.n_tari_viol = a.n_tari_viol_phys;
end

% ---------- 4) 附着裕度（逐点）与区间加密 ----------
margin = muv .* (m * g * cos_lon) - hypot(m * g * (cfg.agv.mu_roll * cos_lon + sin(slon)), m * atEff);
a.attach_margin_min = min(margin);
a.n_attach_viol     = sum(margin < 0);

% 区间加密：点距 > opt.dsub 时按【区间起点】的 a_lat 在段内插值，逐子样点取格
if a.eta_max < Q && a.eta_max_phys < Q
    [etaS, ~] = sub_sample_peak(cfg, map, xy, S, atEff, slat, slon, muv, vv, opt.dsub);
    if etaS > a.eta_max_phys, a.eta_max_phys = etaS; end
end

% ---------- 5) 与 th_cost 同口径的复算（验收用）----------
a.eta_cost = cost_like_peak(slat, slon, atPlanner, g, hcg, cfg.agv.track, primStart, N);

a.feasible = (a.eta_max <= Q) && (a.attach_margin_min >= 0);
a.n_prim = nPrim;
a.mode = mode;
end

% ======================================================================
function [eta, margin] = eta_of(cfg, S, slat, slon, alat, muv, g, hcg, v)
m = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
cos_lon = max(cos(slon), 0.2);
eta = 2 * hcg * (g * tan(slat) + alat) ./ (cfg.agv.track * g .* cos_lon);
Fx = m * g * (cfg.agv.mu_roll * cos_lon + sin(slon));
Fy = m * alat;
Fz = m * g * cos_lon;
margin = muv .* Fz - hypot(Fx, Fy);
end

function lin = cell_lin(xy, d, NR, NC)
cc = min(max(round(xy(:,1)/d), 1), NC);
rr = min(max(round(xy(:,2)/d), 1), NR);
lin = rr + (cc - 1) * NR;
end

% ---------- 与 th_cost 同口径：每基元每 5 个原始点抽 1 + 末点，取峰值 ----------
function e = cost_like_peak(slat, slon, alat, g, hcg, Ttr, primStart, N)
e = 0;
idx0 = find(primStart);
for k = 1:numel(idx0)
    i1 = idx0(k);
    if k < numel(idx0), i2 = idx0(k+1) - 1; else, i2 = N; end
    n0 = i2 - i1 + 1;
    if n0 < 1, continue; end
    rel = unique([1:5:n0, n0]);
    ii  = i1 + rel - 1;
    cos_lon = max(cos(slon(ii)), 0.2);
    eta = 2 * hcg * (g * tan(slat(ii)) + alat(ii)) ./ (Ttr * g .* cos_lon);
    e = max(e, max(eta));
end
end

% ---------- 段内加密：只对"点距 > dsub"的段，按起点 a_lat 插值取格 ----------
function [pk, ipk] = sub_sample_peak(cfg, map, xy, S, alat, ~, ~, ~, ~, dsub)
g = cfg.agv.g; m = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
d = map.d; NR = map.NR; NC = map.NC;
pk = 0; ipk = NaN;
N = size(xy,1);
for i = 1:N-1
    seg = norm(xy(i+1,:) - xy(i,:));
    if seg <= dsub, continue; end
    nn = ceil(seg / dsub);
    xs = linspace(xy(i,1), xy(i+1,1), nn+1);
    ys = linspace(xy(i,2), xy(i+1,2), nn+1);
    cc = min(max(round(xs/d), 1), NC);
    rr = min(max(round(ys/d), 1), NR);
    lin = rr + (cc - 1) * NR;
    slon = map.slope_lon(lin); slat = map.slope_lat(lin);
    cos_lon = max(cos(slon), 0.2);
    eta = 2 * hcg * (g * tan(slat) + alat(i)) ./ (cfg.agv.track * g .* cos_lon);
    [em, j] = max(eta);
    if em > pk, pk = em; ipk = i + (j-1)/nn; end
end
end

function y = wrap_pi(x)
y = mod(x + pi, 2*pi) - pi;
end
