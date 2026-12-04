function export_case6_fig()
% EXPORT_CASE6_FIG  为图 23 / 图 24 导出案例数据（**不改任何既有模块**）
%
% 现状：论文里的图 23、图 24 还是原稿旧图——
%   图 23 画的是「四个地面等级」，正文说的是「四个功能区」；
%   图 24 的 TARI 在 0.45~0.50，而 Table XIV 写 0.136~0.333，对不上。
%
% 本脚本取 runs/case6.mat 的 **P**（主实例，mid gap=8 s；与 Table XIV 逐位一致：
% 19791.1 kJ / 85.0 s / nodes=9 / n_yield=4），做两件事：
%   ① 导出地图（障碍、AHP 分数、功能区）与 6 条路径 -> case6_fig_map.mat
%   ② 用与 modules/th_path_audit.m **完全相同的算术**逐点重算 TARI 与速度
%      -> case6_fig_trace.csv（agv, s_m, eta, v_ms）
%
% 只写 runs\ 下的两个新文件，不碰任何既有 .m / .mat。

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

cfg = th_config();
cfg.cbs.d_cross = 9.0;
map = th_port_map(cfg, 7);

L = load(fullfile(rd, 'case6.mat'));
assert(isfield(L, 'P'), 'case6.mat 缺少 P');
r = L.P.r;
S6 = [0 1 2 1 0 2];

fprintf('case6 P: E=%.1f kJ  makespan=%.1f s  nodes=%d  n_yield=%d\n', ...
        r.E_phys/1e3, r.makespan, r.nodes, r.n_yield);

g = cfg.agv.g; d = map.d; NR = map.NR; NC = map.NC;
Q = cfg.safety.Q;
Rmin = 6; KMAX = 1 / Rmin;

% ---------------- ① 地图 + 路径 ----------------
obst = double(map.obstacle);
sc   = map.score;
zone = map.zone;
XY   = cell(1, numel(r.paths));
Ecar = zeros(1, numel(r.paths));
for a = 1:numel(r.paths)
    XY{a} = r.paths{a}.xy;
    Ecar(a) = r.paths{a}.E_phys / 1e3;      % kJ
end
save(fullfile(rd, 'case6_fig_map.mat'), 'obst', 'sc', 'zone', 'd', 'NR', 'NC', 'XY', 'Ecar');
fprintf('地图 %dx%d  d=%.2f  m；路径 %d 条\n', NR, NC, d, numel(XY));

% ---------------- ② 逐点 TARI 与速度 ----------------
pf = fullfile(rd, 'case6_fig_trace.csv');
fa = fopen(pf, 'w');
fprintf(fa, 'agv,s_m,eta,v_ms\n');

pk = zeros(1, numel(r.paths));   % 逐车峰值 TARI（用于与 Table XIV 对账）
for a = 1:numel(r.paths)
    xy = r.paths{a}.xy;  tt = r.paths{a}.ttrace;
    S = S6(a);
    m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;

    % 与 th_path_audit 相同的抽稀：每 10 点取 1，并保留末点
    if size(xy, 1) > 30
        idx = unique([1:10:size(xy, 1), size(xy, 1)]);
        xy = xy(idx, :);  tt = tt(idx);
    end
    N = size(xy, 1);
    s = 0;
    for k = 1:N-1
        p1 = xy(k, :); p2 = xy(k+1, :);
        seg = norm(p2 - p1);
        if seg < eps, continue; end
        dtk = tt(k+1) - tt(k);
        v_act = seg / max(dtk, eps);        % 实际速度（m/s，仅作面板 c 用）
        % ★ TARI 审计口径：该低层不返回逐点速度，th_path_audit 缺省按 v_max 满速
        %   审计（case6_final.md：「按满速审计即最保守档」）。用实测速度会低估 eta。
        v = cfg.agv.v_max;
        if k >= 2 && k <= N - 2
            A = norm(xy(k-1,:) - xy(k,:));
            B = norm(xy(k,:) - xy(k+1,:));
            C = norm(xy(k-1,:) - xy(k+1,:));
            s2 = (A + B + C) / 2;
            ar = sqrt(max(s2*(s2-A)*(s2-B)*(s2-C), 0));
            kap = min(4 * ar / (A * B * C + eps), KMAX);
        else
            kap = 0;
        end
        n  = max(2, ceil(seg / (d/2)));
        xs = linspace(p1(1), p2(1), n); ys = linspace(p1(2), p2(2), n);
        for j = 1:n-1
            c  = max(1, min(NC, round(xs(j) / d)));
            rr = max(1, min(NR, round(ys(j) / d)));
            th_lon = map.slope_lon(rr, c);
            th_lat = map.slope_lat(rr, c);
            cos_lon = max(cos(th_lon), 0.2);
            a_lat = v^2 * kap;
            eta = 2 * hcg * (g * tan(th_lat) + a_lat) / (cfg.agv.track * g * cos_lon);
            s = s + seg / (n - 1);
            fprintf(fa, '%d,%.4f,%.6f,%.4f\n', a, s, eta, v_act);
            if eta > pk(a), pk(a) = eta; end
        end
    end
end
fclose(fa);

fprintf('逐车峰值 TARI: ');
fprintf('%.4f ', pk);
fprintf('\n');
fprintf('（Table XIV 记 0.3328 / 0.1358 / 0.2104 / 0.2279 / 0.2988 / 0.1939）\n');
fprintf('EXPORT_CASE6_FIG_DONE\n');
end
