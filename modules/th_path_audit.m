function a = th_path_audit(cfg, map, xy, S, vtrace, atrace)
%   vtrace 可选：与 xy 等长的逐点实际速度（含半速降级档）。缺省时按 v_max 审计。
% TH_PATH_AUDIT 对路径做附着与 TARI 校核，统计违例（§3.5.2 第④点要求的可执行性验证）
%   逐点计算 TARI（式 2-26，曲率由折线转角估计）与附着裕度（式 2-29）
g = cfg.agv.g; d = map.d; NR = map.NR; NC = map.NC;
m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
Q = cfg.safety.Q;
% 轨迹为密采样（点间距约数厘米），相邻三点受浮点噪声主导，曲率不可用；
% 故按固定步数抽稀（每 10 点取 1 ≈ 0.2 s）：既降噪，又不会像"距离阈值抽稀"那样跳过折线拐点。
vt = []; at_in = [];
if nargin >= 5 && ~isempty(vtrace) && numel(vtrace) == size(xy, 1), vt = vtrace(:); end
if nargin >= 6 && ~isempty(atrace) && numel(atrace) == size(xy, 1), at_in = atrace(:); end
if size(xy, 1) > 30
    idx = unique([1:10:size(xy, 1), size(xy, 1)]);
    xy = xy(idx, :);
    if ~isempty(vt), vt = vt(idx); end
    if ~isempty(at_in), at_in = at_in(idx); end
end
Rmin = 6;      % 运动基元库中的最小转弯半径（m）；曲率上限 1/Rmin
KMAX = 1 / Rmin;
eta_max = 0; n_tari = 0; n_att = 0; margin_min = inf;
N = size(xy, 1);
for k = 1:N-1
    p1 = xy(k,:); p2 = xy(k+1,:);
    seg = norm(p2 - p1);
    if seg < eps, continue; end
    if isempty(vt)
        v = cfg.agv.v_max;
    else
        v = vt(min(k+1, numel(vt)));
    end
    if k >= 2 && k <= N - 2               % 三点外接圆曲率 kappa = 4A/(abc)，对噪声稳健
        A = norm(xy(k-1,:) - xy(k,:));
        B = norm(xy(k,:) - xy(k+1,:));
        C = norm(xy(k-1,:) - xy(k+1,:));
        s2 = (A + B + C) / 2;
        ar = sqrt(max(s2*(s2-A)*(s2-B)*(s2-C), 0));
        kap = min(4 * ar / (A * B * C + eps), KMAX);   % 物理钳制：曲率不超过 1/最小转弯半径
    else
        kap = 0;
    end
    n = max(2, ceil(seg / (d/2)));
    xs = linspace(p1(1), p2(1), n); ys = linspace(p1(2), p2(2), n);
    for j = 1:n-1
        c = max(1, min(NC, round(xs(j)/d))); r = max(1, min(NR, round(ys(j)/d)));
        th_lon = map.slope_lon(r, c); th_lat = map.slope_lat(r, c);
        muv = map.friction(r, c);
        cos_lon = max(cos(th_lon), 0.2);
        if ~isempty(at_in)
            a_lat = at_in(min(k+1, numel(at_in)));   % 规划器给出的实际横向加速度
        else
            a_lat = v^2 * kap;
        end
        eta = 2 * hcg * (g * tan(th_lat) + a_lat) / (cfg.agv.track * g * cos_lon);
        if eta > eta_max, eta_max = eta; end
        if eta > Q, n_tari = n_tari + 1; end
        Fx = m * g * (cfg.agv.mu_roll * cos(th_lon) + sin(th_lon));
        Fy = m * a_lat;
        Fz = m * g * cos_lon;
        mgn = muv * Fz - hypot(Fx, Fy);
        if mgn < margin_min, margin_min = mgn; end
        if mgn < 0, n_att = n_att + 1; end
    end
end
a = struct('eta_max', eta_max, 'n_tari_viol', n_tari, 'attach_margin_min', margin_min, ...
    'n_attach_viol', n_att, 'feasible', (eta_max <= Q) && (margin_min >= 0), 'Q', Q);
end