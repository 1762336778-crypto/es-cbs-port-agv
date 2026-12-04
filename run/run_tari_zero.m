function run_tari_zero(jobIdx, nJobs)
% RUN_TARI_ZERO  三条"降越阈"方案对照（答 R8-5「软 vs 硬约束」）
%
% 场景与口径：**完全复用 run_tari_band.m**——
%   ① 种子集 = 30 个互质数（与表 VIII 逐位相同）
%   ② 名义路线直接读 runs/_tari_band/route_<seed>.mat（由 run_tari_band.m 以
%      cfg.patch.n = 0 → th_astar(safety=false, w_h=1.5, max_expand=200000) 算出并落盘）
%   ③ 劣化带 = 名义路线经过的格集合（bandR = 0），**只改 map.slope_lat**
%   ④ 只跑最严的两档 20° / 25°
%   ⑤ S = 2（满载双箱）、S1→D6、w_h = 1.5、max_expand = 200000、Q = 0.80 一律不动
%
% 三臂（基线另由 runs/_tari_band 的 on 臂提供，见 run_tari_zero_report.m）：
%   A 硬约束      safety=true, degrade=false —— 超阈基元直接剔除，无半速兜底
%                 （th_astar 自带开关 opt.degrade，在候选集层面禁用 speed_scale<0.9）
%   B 三档速度    cfg.prim.speed_scales = [1.0 0.5 0.25]，其余同基线
%   C 坡上禁转    th_astar_cturn.m（th_astar 的副本）：|map.slope_lat| > 15° 的格子上
%                 只放行 |dtheta| = 0 的直线基元
%
% 不改 th_astar.m / th_primitives.m / th_cost.m / th_config.m。
%
% 用法（最多 3 路并行）：
%   matlab -sd <代码目录> -batch "run_tari_zero(1,3)"
%   matlab -sd <代码目录> -batch "run_tari_zero(2,3)"
%   matlab -sd <代码目录> -batch "run_tari_zero(3,3)"
%   matlab -sd <代码目录> -batch "run_tari_zero_report"

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end

SEEDS  = seeds50();   % 2026-11-30：由 30 种子扩到 50，与全稿口径统一
LEVELS = [20 25];
ARMS   = {'A', 'B', 'C'};

S0     = 2;
WH     = 1.5;
MEXP   = 200000;
CTURN  = deg2rad(15);      % C 臂的禁转坡度阈值

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_tari_zero');
bd = fullfile(rd, '_tari_band');
if ~exist(rd, 'dir'), mkdir(rd); end
if ~exist(od, 'dir'), mkdir(od); end

% ---------------- 作业清单 ----------------
JOBS = struct('seed', {}, 'lev', {}, 'arm', {});
for is = 1:numel(SEEDS)
    for k = 1:numel(LEVELS)
        for ia = 1:numel(ARMS)
            JOBS(end+1) = struct('seed', SEEDS(is), 'lev', LEVELS(k), 'arm', ARMS{ia}); %#ok<AGROW>
        end
    end
end
mine = jobIdx:nJobs:numel(JOBS);
done = read_done(od);

pf = fullfile(od, sprintf('part_%02d.txt', jobIdx));
fa = fopen(pf, 'a', 'n', 'UTF-8');
if fa < 0, error('cannot open %s', pf); end
fprintf(fa, '# part %d/%d | matlab=%s | %d jobs of %d | started %s\n', ...
        jobIdx, nJobs, version, numel(mine), numel(JOBS), datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fprintf(fa, ['# SCHEMA seed lev arm ok fb bfs expanded eta nviol T E L degraded ' ...
             'nEnter nBand pkInBand pkALat pkSlat tc\n']);
fclose(fa);
fprintf('worker %d/%d : %d jobs of %d | arms=%s | levels=%s\n', ...
        jobIdx, nJobs, numel(mine), numel(JOBS), strjoin(ARMS, '/'), mat2str(LEVELS));

cacheSeed = -1; map0 = []; nm = []; sc0 = []; gc0 = [];
cacheLev  = -1; mapB = []; band = []; nBand = 0;

for ij = mine
    J  = JOBS(ij);
    jk = sprintf('%d|%d|%s', J.seed, J.lev, J.arm);
    if any(strcmp(done, jk))
        fprintf('  [%3d/%3d] seed=%-4d %2d %s already done -> skip\n', ij, numel(JOBS), J.seed, J.lev, J.arm);
        continue;
    end

    % ---- 地图与名义路线（按 seed 缓存）----
    if cacheSeed ~= J.seed
        cfgP  = th_config();
        cfgP.patch.n = 0;
        map0  = th_port_map(cfgP, J.seed);
        [sc0, gc0] = pick_stations(map0);
        nm    = load_nom(bd, J.seed);
        cacheSeed = J.seed; cacheLev = -1;
        if isempty(nm), error('nominal route missing for seed %d (run run_tari_band first)', J.seed); end
    end

    % ---- 带图（按 seed × lev 缓存）----
    if cacheLev ~= J.lev
        band = false(map0.NR, map0.NC);
        band(nm.routeLin) = true;
        band = band & ~map0.obstacle;
        nBand = sum(band(:));
        mapB = map0;
        mapB.slope_lat(band) = deg2rad(J.lev);
        cacheLev = J.lev;
    end

    % ---- 臂配置 ----
    cfgL = th_config();
    solver = @th_astar;
    o = struct('safety', true, 'max_expand', MEXP, 'w_h', WH, 'verbose', false);
    switch J.arm
        case 'A'
            o.degrade = false;                        % 无半速兜底：超阈即剔除
        case 'B'
            cfgL.prim.speed_scales = [1.0 0.5 0.25];  % 三档速度
        case 'C'
            solver = @th_astar_cturn;
            o.ban_turn_slope = CTURN;                 % 坡上禁转（>15° 只许直线）
        otherwise
            error('unknown arm %s', J.arm);
    end

    t0 = tic;
    r  = solver(cfgL, mapB, sc0, gc0, S0, o);
    tc = toc(t0);

    ok   = isfield(r, 'success') && r.success;
    fb   = isfield(r, 'fallback') && r.fallback;
    expd = r.expanded;
    if ~ok || fb || isempty(r.xy) || size(r.xy, 1) < 2
        % 兜底/未解出：bfs=1 表示拓扑上仍有路（问题在安全约束），bfs=0 表示根本无路
        write_row(pf, J, 0, double(fb), double(ok), expd, nan(1, 11), tc);
        fprintf('  [%3d/%3d] seed=%-4d %2d %s FAILED (ok=%d fb=%d exp=%d t=%.1f s)\n', ...
                ij, numel(JOBS), J.seed, J.lev, J.arm, ok, fb, expd, tc);
        continue;
    end

    aud = th_path_audit(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace);
    dg  = audit_diag(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace);
    Lp  = sum(sqrt(sum(diff(r.xy).^2, 2)));
    nEnter = count_in(r.xy, map0, band);

    pkInBand = NaN; pkALat = NaN; pkSlat = NaN;
    if abs(dg.eta - aud.eta_max) < 1e-9
        pkInBand = double(band(dg.pr, dg.pc));
        pkALat   = dg.pa;
        pkSlat   = rad2deg(dg.ps);
    end

    write_row(pf, J, 1, 0, 1, expd, ...
        [aud.eta_max, aud.n_tari_viol, r.T_total, r.E_phys, Lp, r.degraded, ...
         nEnter, nBand, pkInBand, pkALat, pkSlat], tc);

    fprintf(['  [%3d/%3d] seed=%-4d %2d %s eta=%.4f nexc=%d L=%.1f E=%.1f kJ T=%.1f ' ...
             'deg=%d exp=%d t=%.1fs%s\n'], ...
            ij, numel(JOBS), J.seed, J.lev, J.arm, aud.eta_max, aud.n_tari_viol, ...
            Lp, r.E_phys/1e3, r.T_total, r.degraded, expd, tc, ...
            ternary(aud.n_tari_viol > 0, '  <== 越阈', ''));
end
fprintf('part %d/%d done -> %s\n', jobIdx, nJobs, pf);
end

% ======================================================================
function write_row(pf, J, ok, fb, bfs, expd, v, tc)
% v = [eta nviol T E L degraded nEnter nBand pkInBand pkALat pkSlat]（11 项）
fa = fopen(pf, 'a', 'n', 'UTF-8');
fprintf(fa, 'Z\t%d\t%d\t%s\t%d\t%d\t%d\t%d', J.seed, J.lev, J.arm, ok, fb, bfs, expd);
fprintf(fa, '\t%.10g', v);
fprintf(fa, '\t%.10g\n', tc);
fclose(fa);
end

function nm = load_nom(bd, seed)
f = fullfile(bd, sprintf('route_%03d.mat', seed));
nm = [];
if exist(f, 'file') == 2
    S = load(f, 'nm');
    nm = S.nm;
end
end

function [sc, gc] = pick_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
if ~isempty(sc), sc = freeify(map, sc); end
if ~isempty(gc), gc = freeify(map, gc); end
end

function rc = freeify(map, rc)
if ~map.obstacle(rc(1), rc(2)), return; end
NR = map.NR; NC = map.NC; bestd = inf; out = rc;
for dr = -8:8
    for dc = -8:8
        rr = rc(1)+dr; cc = rc(2)+dc;
        if rr<1||rr>NR||cc<1||cc>NC, continue; end
        if map.obstacle(rr,cc), continue; end
        dd = dr^2 + dc^2;
        if dd < bestd, bestd = dd; out = [rr cc]; end
    end
end
rc = out;
end

function n = count_in(xy, map, band)
rc = round(xy / map.d);
rc(:,1) = min(max(rc(:,1), 1), map.NC);
rc(:,2) = min(max(rc(:,2), 1), map.NR);
lin = unique(rc(:,2) + (rc(:,1) - 1) * map.NR);
n = sum(band(lin));
end

% ==================== 与 th_path_audit 同步的 argmax 诊断 ====================
function d = audit_diag(cfg, map, xy, S, vtrace, atrace)
d = struct('eta', NaN, 'pr', NaN, 'pc', NaN, 'pa', NaN, 'ps', NaN);
g = cfg.agv.g; dd = map.d; NR = map.NR; NC = map.NC;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
vt = []; at_in = [];
if nargin >= 5 && ~isempty(vtrace) && numel(vtrace) == size(xy,1), vt = vtrace(:); end
if nargin >= 6 && ~isempty(atrace) && numel(atrace) == size(xy,1), at_in = atrace(:); end
if size(xy,1) > 30
    idx = unique([1:10:size(xy,1), size(xy,1)]);
    xy = xy(idx,:);
    if ~isempty(vt), vt = vt(idx); end
    if ~isempty(at_in), at_in = at_in(idx); end
end
Rmin = 6; KMAX = 1/Rmin;
eta_max = 0; best = [NaN NaN NaN NaN];
N = size(xy,1);
for k = 1:N-1
    p1 = xy(k,:); p2 = xy(k+1,:);
    seg = norm(p2 - p1);
    if seg < eps, continue; end
    if isempty(vt), v = cfg.agv.v_max; else, v = vt(min(k+1, numel(vt))); end
    if k >= 2 && k <= N-2
        A = norm(xy(k-1,:) - xy(k,:)); B = norm(xy(k,:) - xy(k+1,:));
        C = norm(xy(k-1,:) - xy(k+1,:));
        s2 = (A + B + C)/2;
        ar = sqrt(max(s2*(s2-A)*(s2-B)*(s2-C), 0));
        kap = min(4*ar/(A*B*C + eps), KMAX);
    else
        kap = 0;
    end
    nn = max(2, ceil(seg/(dd/2)));
    xs = linspace(p1(1), p2(1), nn); ys = linspace(p1(2), p2(2), nn);
    for j = 1:nn-1
        c = max(1, min(NC, round(xs(j)/dd))); r = max(1, min(NR, round(ys(j)/dd)));
        th_lon = map.slope_lon(r,c); th_lat = map.slope_lat(r,c);
        cos_lon = max(cos(th_lon), 0.2);
        if ~isempty(at_in), a_lat = at_in(min(k+1, numel(at_in))); else, a_lat = v^2*kap; end
        e = 2*hcg*(g*tan(th_lat) + a_lat)/(cfg.agv.track*g*cos_lon);
        if e > eta_max, eta_max = e; best = [r c a_lat th_lat]; end
    end
end
d.eta = eta_max; d.pr = best(1); d.pc = best(2); d.pa = best(3); d.ps = best(4);
end

% ==================== 已完成作业（断点续跑 / 多 worker 去重）====================
function done = read_done(od)
done = {};
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    lines = regexp(fileread(fullfile(od, fs(i).name)), '\r?\n', 'split');
    for j = 1:numel(lines)
        L = lines{j};
        if numel(L) > 2 && strncmp(L, 'Z', 1)
            p = strsplit(L, sprintf('\t'));
            if numel(p) >= 4
                done{end+1} = sprintf('%s|%s|%s', p{2}, p{3}, p{4}); %#ok<AGROW>
            end
        end
    end
end
done = unique(done);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
