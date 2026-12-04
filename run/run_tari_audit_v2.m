function run_tari_audit_v2(part)
% RUN_TARI_AUDIT_V2  用 modules/th_path_audit_v2.m 重审既有路径（只审计，不重规划）
%
% part = 1 验收（必须用新解：th_astar 内部的 res.eta_max 就是 th_cost 的峰值）
%        2 名义路线 × 5 档（runs/_tari_band/route_*.mat，= 表 VIII 的"关*"臂，150 槽）
%        3 case6（逐车峰值）
%        4 多机主表（runs/fp_paths_s0*.mat）
%        0 全部（默认）
%
% 只写 runs\_tari_audit_v2\*.tsv 与终端输出；不改任何既有模块、不改任何既有数据。

if nargin < 1 || isempty(part), part = 0; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd  = fullfile(here, 'runs');
od  = fullfile(rd, '_tari_audit_v2');
bd  = fullfile(rd, '_tari_band');
if ~exist(od, 'dir'), mkdir(od); end

SEEDS  = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
          103 107 109 113 127 131 137 139 149 151];
LEVELS = [20 25];
LEV5   = [8 12 16 20 25];
S0 = 2;

if any(part == [0 1])
    try, part1_validate(od, SEEDS, LEVELS, S0);
    catch ME, fprintf('part1 FAILED: %s\n', ME.message); end
end
if any(part == [0 2])
    try, part2_routes(od, SEEDS, LEV5, S0, bd);
    catch ME, fprintf('part2 FAILED: %s\n', ME.message); end
end
if any(part == [0 3])
    try, part3_case6(od);
    catch ME, fprintf('part3 FAILED: %s\n', ME.message); end
end
if any(part == [0 4])
    try, part4_fp(od);
    catch ME, fprintf('part4 FAILED: %s\n', ME.message); end
end
fprintf('AUDIT_V2_DONE\n');
end

% ======================================================================
% 1) 验收：v2 的 eta_cost 必须等于 th_astar 内部 th_cost 给出的 res.eta_max
% ======================================================================
function part1_validate(od, SEEDS, LEVELS, S0)
pf = fullfile(od, 'validate.tsv');
fa = fopen(pf, 'w', 'n', 'UTF-8');
fprintf(fa, 'seed\tlev\teta_cost_thcost\teta_v2_cost\td_cost\tetA1\tetA2\tnviol_v1\tnviol_v2\tetA2_phys\tnviol_phys\tnprim\n');
fclose(fa);
cfg0 = th_config(); cfg0.patch.n = 0;
n = 0;
for s = SEEDS(1:4)
    map0 = th_port_map(cfg0, s);
    [sc, gc] = pick_stations(map0);
    Sn = load(fullfile(fileparts(od), '_tari_band', sprintf('route_%03d.mat', s)), 'nm');
    nm = Sn.nm;
    for lev = LEVELS
        band = false(map0.NR, map0.NC); band(nm.routeLin) = true; band = band & ~map0.obstacle;
        mapB = map0; mapB.slope_lat(band) = deg2rad(lev);
        cfgL = th_config();
        o = struct('safety', true, 'max_expand', 200000, 'w_h', 1.5, 'verbose', false);
        r = th_astar(cfgL, mapB, sc, gc, S0, o);
        if ~(r.success && ~r.fallback), continue; end
        A  = th_path_audit(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace);
        V2 = th_path_audit_v2(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace, ...
                              struct('junction', 'planner'));
        V2h = th_path_audit_v2(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace, ...
                               struct('junction', 'physical'));
        d = V2.eta_cost - r.eta_max;
        fprintf('%4d %2d  thcost=%.6f  v2cost=%.6f  d=%+.2e | v1=%.4f v2=%.4f (nv %d/%d) | v2phys=%.4f (nv %d) | nprim=%d\n', ...
            s, lev, r.eta_max, V2.eta_cost, d, A.eta_max, V2.eta_max, ...
            A.n_tari_viol, V2.n_tari_viol, V2h.eta_max, V2h.n_tari_viol, V2.n_prim);
        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, '%d\t%d\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%d\t%d\t%.10g\t%d\t%d\n', ...
            s, lev, r.eta_max, V2.eta_cost, d, A.eta_max, V2.eta_max, ...
            A.n_tari_viol, V2.n_tari_viol, V2h.eta_max, V2h.n_tari_viol, V2.n_prim);
        fclose(fa);
        n = n + 1;
    end
end
fprintf('part1: %d 条验收记录 -> %s\n', n, pf);
end

% ======================================================================
% 2) 名义路线 × 5 档（表 VIII 的"关*"臂）
% ======================================================================
function part2_routes(od, SEEDS, LEV5, S0, bd)
pf = fullfile(od, 'routes.tsv');
fa = fopen(pf, 'w', 'n', 'UTF-8');
fprintf(fa, 'seed\tlev\teta_v1\tnviol_v1\teta_v2p\tnviol_v2p\teta_v2h\tnviol_v2h\tnprim\tnjunc_viol\tpk_r\tpk_c\tpk_alat\n');
fclose(fa);
cfg0 = th_config(); cfg0.patch.n = 0;
n = 0;
for s = SEEDS
    map0 = th_port_map(cfg0, s);
    Sn = load(fullfile(bd, sprintf('route_%03d.mat', s)), 'nm'); nm = Sn.nm;
    for lev = LEV5
        band = false(map0.NR, map0.NC); band(nm.routeLin) = true; band = band & ~map0.obstacle;
        mapB = map0; mapB.slope_lat(band) = deg2rad(lev);
        cfgL = th_config();
        A  = th_path_audit(cfgL, mapB, nm.xy, S0, nm.vtrace, nm.atrace);
        V2 = th_path_audit_v2(cfgL, mapB, nm.xy, S0, nm.vtrace, nm.atrace, ...
                              struct('junction', 'planner'));
        V2h = th_path_audit_v2(cfgL, mapB, nm.xy, S0, nm.vtrace, nm.atrace, ...
                               struct('junction', 'physical'));
        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, '%d\t%d\t%.10g\t%d\t%.10g\t%d\t%.10g\t%d\t%d\t%d\t%.10g\t%.10g\t%.10g\n', ...
            s, lev, A.eta_max, A.n_tari_viol, V2.eta_max, V2.n_tari_viol, ...
            V2h.eta_max, V2h.n_tari_viol, V2.n_prim, V2.n_junction_viol, ...
            V2.pk_r, V2.pk_c, V2.pk_alat);
        fclose(fa);
        n = n + 1;
    end
    fprintf('  route seed=%d done (%d 槽)\n', s, n);
end
fprintf('part2: %d 槽 -> %s\n', n, pf);
end

% ======================================================================
% 3) case6：逐车峰值
% ======================================================================
function part3_case6(od)
pf = fullfile(od, 'case6.tsv');
fa = fopen(pf, 'w', 'n', 'UTF-8');
fprintf(fa, 'case\tcar\tS\teta_v1\tnviol_v1\teta_v2p\teta_v2h\tnpts\tmode\n');
fclose(fa);
f = fullfile(fileparts(od), 'case6.mat');
if exist(f, 'file') ~= 2
    fprintf('part3: case6.mat 不存在，跳过\n'); return;
end
D = load(f);
cfg = th_config(); cfg.cbs.d_cross = 9.0;
map = th_port_map(cfg, D.SEED);
names = fieldnames(D);
fprintf('part3: case6.mat 字段 = %s\n', strjoin(names', ', '));
% 逐车路径：优先 P.tide.fleet(i).xy，其次 P.CAR(i).xy
n = 0;
for tag = {'P', 'C'}
    if ~isfield(D, tag{1}), continue; end
    P = D.(tag{1});
    paths = find_car_paths(P);
    if isempty(paths)
        fprintf('part3: %s 里没有找到逐车 xy（只有汇总量）\n', tag{1});
        continue;
    end
    for i = 1:numel(paths)
        xy = paths{i};
        if size(xy, 1) < 2, continue; end
        S = 0;
        if isfield(P, 'S6') && numel(P.S6) >= i, S = P.S6(i); end
        A  = th_path_audit(cfg, map, xy, S);
        V2 = th_path_audit_v2(cfg, map, xy, S, [], []);
        V2h = th_path_audit_v2(cfg, map, xy, S, [], [], struct('junction', 'physical'));
        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, '%s\t%d\t%d\t%.10g\t%d\t%.10g\t%.10g\t%d\t%s\n', ...
            tag{1}, i, S, A.eta_max, A.n_tari_viol, V2.eta_max, V2h.eta_max, size(xy,1), V2.mode);
        fclose(fa);
        n = n + 1;
    end
end
fprintf('part3: %d 条逐车记录 -> %s\n', n, pf);
end

function paths = find_car_paths(P)
paths = {};
cands = {};
if isfield(P, 'tide') && isfield(P.tide, 'fleet')
    for i = 1:numel(P.tide.fleet)
        if isfield(P.tide.fleet, 'xy'), cands{end+1} = P.tide.fleet(i).xy; end %#ok<AGROW>
    end
end
if isempty(cands) && isfield(P, 'CAR')
    for i = 1:numel(P.CAR)
        if isfield(P.CAR, 'xy'), cands{end+1} = P.CAR(i).xy; end %#ok<AGROW>
    end
end
for i = 1:numel(cands)
    if isnumeric(cands{i}) && size(cands{i},2) == 2 && size(cands{i},1) >= 2
        paths{end+1} = cands{i}; %#ok<AGROW>
    end
end
end

% ======================================================================
% 4) 多机主表：fp_paths_s0*.mat
% ======================================================================
function part4_fp(od)
pf = fullfile(od, 'fp.tsv');
fa = fopen(pf, 'w', 'n', 'UTF-8');
fprintf(fa, 'seed\tlevel\tN\tmode\tcar\teta_v1\tnviol_v1\teta_v2p\teta_v2h\tnpts\n');
fclose(fa);
rd = fileparts(od);
fl = dir(fullfile(rd, 'fp_paths_*.mat'));
fl = fl(~contains({fl.name}, 'smoke'));
if isempty(fl), fprintf('part4: 无 fp_paths_*.mat，跳过\n'); return; end
cfg = th_config();
nRec = 0; nCar = 0; mapCacheSeed = -1; map = [];
for f = 1:numel(fl)
    d = load(fullfile(rd, fl(f).name), 'PS', 'PXY', 'PTT');
    for k = 1:numel(d.PS)
        r = d.PS(k);
        if ~isfield(r, 'success') || ~r.success, continue; end
        nRec = nRec + 1;
        if mapCacheSeed ~= r.seed
            map = th_port_map(cfg, r.seed);      % 与主表同口径：默认 cfg 造图
            mapCacheSeed = r.seed;
        end
        P = as_cell(d.PXY{k}); T = as_cell(d.PTT{k});
        for i = 1:numel(P)
            xy = P{i};
            if ~isnumeric(xy) || size(xy,1) < 2, continue; end
            v = speed_of(xy, getcell(T, i), cfg.agv.v_max);
            A  = th_path_audit(cfg, map, xy, 0, v, []);
            V2 = th_path_audit_v2(cfg, map, xy, 0, v, [], struct('junction', 'planner'));
            V2h = th_path_audit_v2(cfg, map, xy, 0, v, [], struct('junction', 'physical'));
            fa = fopen(pf, 'a', 'n', 'UTF-8');
            fprintf(fa, '%d\t%s\t%d\t%s\t%d\t%.10g\t%d\t%.10g\t%.10g\t%d\n', ...
                r.seed, r.level, r.N, r.mode, i, A.eta_max, A.n_tari_viol, ...
                V2.eta_max, V2h.eta_max, size(xy,1));
            fclose(fa);
            nCar = nCar + 1;
        end
    end
    fprintf('  fp %s done（累计 %d 记录 / %d 车条）\n', fl(f).name, nRec, nCar);
end
fprintf('part4: %d 记录 / %d 车条 -> %s\n', nRec, nCar, pf);
end

function c = as_cell(x)
if iscell(x), c = x; else, c = {x}; end
end

function y = getcell(c, i)
y = [];
if isempty(c), return; end
if numel(c) >= i, y = c{i}; end
end

function v = speed_of(xy, tt, vmax)
n = size(xy,1);
v = vmax * ones(n,1);
if isempty(tt) || numel(tt) ~= n, return; end
tt = tt(:);
dt = diff(tt);
ds = sqrt(sum(diff(xy).^2, 2));
vv = ds ./ max(dt, eps);
v = [vv; vv(end)];
v(~isfinite(v) | v <= 0) = vmax;
end

% ====================== 站点（与 run_tari_band.m 同口径）======================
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