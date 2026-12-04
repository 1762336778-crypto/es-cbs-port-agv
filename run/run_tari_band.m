function run_tari_band(jobIdx, nJobs, seedsIn, levelsIn, bandR)
% RUN_TARI_BAND  表 VIII 重做：把横坡劣化带铺在【实际规划路线】上，再扫严酷度
%
% 口径（与 runs/table79_coverage.md 的"路线锚定"做法同源，只是劣化的是 slope_lat 而非 μ/H/Cb）：
%   ① 名义路线：cfg.patch.n = 0（干净图，无斑块）→ th_astar（运动基元基座）
%      S = 2（满载双箱）、S1→D6、safety = false、w_h = 1.5、max_expand = 200000
%   ② 劣化带 = 名义路线经过的格集合（bandR = 0 时）或它的 Chebyshev 半径 bandR 膨胀
%      **只改 map.slope_lat**（统一取 +严酷度，见报告"符号选择"节）；高程 / μ / H / score 一概不动
%   ③ 五档 severity = 8 / 12 / 16 / 20 / 25 度
%   ④ 三臂：
%        'off'  = safety = false（w_tari 保留 cfg 缺省 4，与 tari_table.md / 表 VIII 同口径）
%        'on'   = safety = true （硬约束 + 半速降级）
%        'off0' = safety = false 且 w_tari = 0（**严格关**：只有 off0 才是"完全不理会 TARI"的对照）
%       ★ 数学事实：slope_lat 在规划器里只进 E_TARI（th_cost / th_cost_batch 第 27 行），
%         因此 off0 臂的搜索与劣化带完全无关 ⇒ 路径与名义路线逐位相同。
%         故 off0 只做【验证】：在最高档跑一遍，与名义路线逐位比对；其余档由名义路线审计得到。
%   ⑤ 每种子一张干净图；种子集固定为 30 个互质数
%
% 逐作业落盘（TSV）、stride 分片、可断点续跑；3 路并行安全（名义路线缓存按 seed 幂等）。
%
% 用法（最多 3 路并行，单次求解约 50~140 s）：
%   matlab -sd <代码目录> -batch "run_tari_band(1,3)"
%   ...
%   matlab -sd <代码目录> -batch "run_tari_band_report"
%
% 只写 runs\，不改任何既有模块（th_astar / th_port_map / th_config / th_path_audit 一行未动）。

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end

SEEDS_ALL = seeds50();   % 统一固定种子集：前30个与旧30种子集逐位相同
LEV_ALL   = [8 12 16 20 25];
if nargin >= 3 && ~isempty(seedsIn),  SEEDS = seedsIn;  else, SEEDS = SEEDS_ALL;  end
if nargin >= 4 && ~isempty(levelsIn), LEVELS = levelsIn; else, LEVELS = LEV_ALL; end
if nargin < 5 || isempty(bandR), bandR = 0; end

S0   = 2;      % 满载双箱
WH   = 1.5;    % cfg.task.w_h
MEXP = 200000;
WT0  = 0.0;    % 严格关臂的 w_tari

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_tari_band');
if ~exist(rd, 'dir'), mkdir(rd); end
if ~exist(od, 'dir'), mkdir(od); end

% ---------------- 作业清单：330 = 300（off/on）+ 30（off0 验证，只跑最高档）----------------
JOBS = struct('seed', {}, 'lev', {}, 'arm', {});
for is = 1:numel(SEEDS)
    for k = 1:numel(LEVELS)
        JOBS(end+1) = struct('seed', SEEDS(is), 'lev', LEVELS(k), 'arm', 'off'); %#ok<AGROW>
        JOBS(end+1) = struct('seed', SEEDS(is), 'lev', LEVELS(k), 'arm', 'on');  %#ok<AGROW>
    end
    JOBS(end+1) = struct('seed', SEEDS(is), 'lev', max(LEVELS), 'arm', 'off0');  %#ok<AGROW>
end

mine = jobIdx:nJobs:numel(JOBS);
done = read_done(od, bandR);

pf = fullfile(od, sprintf('part_%02d.txt', jobIdx));
fa = fopen(pf, 'a', 'n', 'UTF-8');
if fa < 0, error('cannot open %s', pf); end
fprintf(fa, '# part %d/%d | matlab=%s | %d jobs of %d | bandR=%d | started %s\n', ...
        jobIdx, nJobs, version, numel(mine), numel(JOBS), bandR, datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fclose(fa);
fprintf('worker %d/%d : %d jobs of %d | bandR=%d | seeds=%d levels=%s\n', ...
        jobIdx, nJobs, numel(mine), numel(JOBS), bandR, numel(SEEDS), mat2str(LEVELS));

cacheSeed = -1; map0 = []; sc0 = []; gc0 = []; nom = [];

for ij = mine
    J  = JOBS(ij);
    jk = key_of(J.seed, J.lev, J.arm, bandR);
    if any(strcmp(done, jk))
        fprintf('  [%3d/%3d] seed=%-4d %2d deg %-4s already done -> skip\n', ...
                ij, numel(JOBS), J.seed, J.lev, J.arm);
        continue;
    end

    % ---- 名义路线（按 seed 缓存；文件存在则直接读，跨 worker 幂等）----
    if ~mf_exists(od, J.seed)
        if cacheSeed ~= J.seed
            [cfgP, m0, s0, g0] = clean_map(J.seed);
            t0 = tic;
            o = struct('safety', false, 'max_expand', MEXP, 'w_h', WH, 'verbose', false);
            rn = th_astar(cfgP, m0, s0, g0, S0, o);
            tcn = toc(t0);
            if ~rn.success || rn.fallback
                fprintf('  [%3d/%3d] seed=%-4d NOMINAL FAILED (success=%d fallback=%d)\n', ...
                        ij, numel(JOBS), J.seed, rn.success, rn.fallback);
                continue;
            end
            nm = nom_rec(cfgP, m0, rn, S0, tcn);
            save_nom(od, J.seed, nm);
            cacheSeed = J.seed; map0 = m0; sc0 = s0; gc0 = g0; nom = nm;
            fprintf('  [%3d/%3d] seed=%-4d NOMINAL ok  L=%.1f m  E=%.1f kJ  eta=%.4f  cells=%d  t=%.1f s\n', ...
                    ij, numel(JOBS), J.seed, nm.L, nm.E/1e3, nm.eta, nm.ncells, tcn);
        end
    else
        if cacheSeed ~= J.seed
            [cfgP, m0, s0, g0] = clean_map(J.seed);
            nm = load_nom(od, J.seed);
            cacheSeed = J.seed; map0 = m0; sc0 = s0; gc0 = g0; nom = nm;
        end
    end
    if isempty(nom), error('nominal missing for seed %d', J.seed); end

    % ---- 带图 ----
    band = false(map0.NR, map0.NC);
    band(nom.routeLin) = true;
    if bandR > 0, band = dilate_mask(band, bandR); end
    band = band & ~map0.obstacle;             % 只在可通行格上施加
    nBand = sum(band(:));

    mapB = map0;
    mapB.slope_lat(band) = deg2rad(J.lev);    % ★ 只改横向坡度，统一正向

    % ---- REF：名义路线（不重规划）在带图上的后验审计 ----
    audR = th_path_audit(th_config(), mapB, nom.xy, S0, nom.vtrace, nom.atrace);
    [dR, dRok] = audit_diag(th_config(), mapB, nom.xy, S0, nom.vtrace, nom.atrace);
    nEnterR = count_enter(nom.xy, map0, band);
    fa = fopen(pf, 'a', 'n', 'UTF-8');
    fprintf(fa, 'REF\t%d\t%d\t%d\t%.10g\t%.10g\t%d\t%.10g\t%.10g\n', ...
            J.seed, J.lev, bandR, audR.eta_max, audR.n_tari_viol, nEnterR, ...
            nom.E, nom.T);
    fclose(fa);

    if strcmp(J.arm, 'ref'), continue; end          % 仅写 REF 的伪作业（未使用）

    % ---- 求解 ----
    cfgL = th_config();
    if strcmp(J.arm, 'off0'), cfgL.safety.w_tari = WT0; end
    safety = ~strcmp(J.arm, 'off') && ~strcmp(J.arm, 'off0');

    o = struct('safety', safety, 'max_expand', MEXP, 'w_h', WH, 'verbose', false);
    t0 = tic;
    r = th_astar(cfgL, mapB, sc0, gc0, S0, o);
    tc = toc(t0);

    ok = isfield(r, 'success') && r.success;
    fb = isfield(r, 'fallback') && r.fallback;
    if ~ok || fb || isempty(r.xy) || size(r.xy, 1) < 2
        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, 'RUN\t%d\t%d\t%s\t%d\t0\t%d\t%s\n', J.seed, J.lev, J.arm, bandR, double(fb), ...
                repmat('NaN\t', 1, 14));
        fclose(fa);
        fprintf('  [%3d/%3d] seed=%-4d %2d %-4s FAILED (ok=%d fb=%d t=%.1f s)\n', ...
                ij, numel(JOBS), J.seed, J.lev, J.arm, ok, fb, tc);
        continue;
    end

    aud = th_path_audit(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace);
    [dg, dgok] = audit_diag(cfgL, mapB, r.xy, S0, r.vtrace, r.atrace);
    Lp = sum(sqrt(sum(diff(r.xy).^2, 2)));
    nEnter = count_enter(r.xy, map0, band);

    % 与名义路线逐位比对（只对 off0 有意义；用来证明 off0 ⇔ 名义路线）
    same = 0;
    if strcmp(J.arm, 'off0')
        same = double(size(r.xy, 1) == size(nom.xy, 1) && ...
                      max(abs(r.xy(:) - nom.xy(:))) < 1e-9 && ...
                      abs(r.E_phys - nom.E) < 1e-6 && abs(r.T_total - nom.T) < 1e-9);
    end

    pkInBand = 0; pkALat = NaN; pkSlat = NaN;
    if dgok
        pkInBand = double(band(dg.pr, dg.pc));
        pkALat = dg.pa;  pkSlat = rad2deg(dg.ps);
    end
    if ~dgok || abs(dg.eta - aud.eta_max) > 1e-9
        fprintf('  [!] diag audit mismatch seed=%d lev=%d arm=%s (%.3g vs %.3g)\n', ...
                J.seed, J.lev, J.arm, dg.eta, aud.eta_max);
        pkInBand = NaN; pkALat = NaN; pkSlat = NaN;
    end

    fa = fopen(pf, 'a', 'n', 'UTF-8');
    fprintf(fa, ['RUN\t%d\t%d\t%s\t%d\t1\t0\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%d\t%d\t%.10g' ...
                 '\t%d\t%d\t%d\t%.10g\t%.10g\t%d\n'], ...
            J.seed, J.lev, J.arm, bandR, aud.eta_max, aud.n_tari_viol, r.T_total, r.E_phys, ...
            Lp, r.degraded, r.expanded, tc, nEnter, nBand, pkInBand, pkALat, pkSlat, same);
    fclose(fa);

    fprintf('  [%3d/%3d] seed=%-4d %2d %-4s eta=%.4f (ref %.4f) nexc=%d L=%.1f E=%.1f kJ T=%.1f deg=%d in/band=%d/%d t=%.1fs%s\n', ...
            ij, numel(JOBS), J.seed, J.lev, J.arm, aud.eta_max, audR.eta_max, aud.n_tari_viol, ...
            Lp, r.E_phys/1e3, r.T_total, r.degraded, nEnter, nBand, tc, ...
            ternary(strcmp(J.arm,'off0'), sprintf(' | identical=%d', same), ''));
end
fprintf('part %d/%d done -> %s\n', jobIdx, nJobs, pf);
end

% ======================================================================
function [cfgP, map0, sc0, gc0] = clean_map(seed)
cfgP = th_config();
cfgP.patch.n = 0;                      % ★ 干净图：不放任何劣化斑块
map0 = th_port_map(cfgP, seed);
[sc0, gc0] = pick_stations(map0);
end

function nm = nom_rec(cfg, map, r, S, tc)
xy = r.xy;
rc = round(xy / map.d);
rc(:,1) = min(max(rc(:,1), 1), map.NC);
rc(:,2) = min(max(rc(:,2), 1), map.NR);
lin = unique(rc(:,2) + (rc(:,1) - 1) * map.NR);
aud = th_path_audit(cfg, map, xy, S, r.vtrace, r.atrace);
L = sum(sqrt(sum(diff(xy).^2, 2)));
nm = struct('xy', xy, 'vtrace', r.vtrace, 'atrace', r.atrace, 'routeLin', lin, ...
            'ncells', numel(lin), 'eta', aud.eta_max, 'nexc', aud.n_tari_viol, ...
            'L', L, 'E', r.E_phys, 'T', r.T_total, 'deg', r.degraded, ...
            'exp', r.expanded, 'tc', tc);
end

function f = nom_file(od, seed)
f = fullfile(od, sprintf('route_%03d.mat', seed));
end

function tf = mf_exists(od, seed)
tf = exist(nom_file(od, seed), 'file') == 2;
end

function save_nom(od, seed, nm)
f = nom_file(od, seed);
tmp = [f '.tmp'];
save(tmp, 'nm', '-v7');
movefile(tmp, f, 'f');
fa = fopen(fullfile(od, 'nominal.txt'), 'a', 'n', 'UTF-8');
fprintf(fa, 'NOM\t%d\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%d\t%d\t%d\n', ...
        seed, nm.eta, nm.nexc, nm.T, nm.E, nm.L, nm.ncells, nm.deg, nm.exp);
fclose(fa);
end

function nm = load_nom(od, seed)
S = load(nom_file(od, seed), 'nm');
nm = S.nm;
end

function n = count_enter(xy, map, band)
rc = round(xy / map.d);
rc(:,1) = min(max(rc(:,1), 1), map.NC);
rc(:,2) = min(max(rc(:,2), 1), map.NR);
lin = unique(rc(:,2) + (rc(:,1) - 1) * map.NR);
n = sum(band(lin));
end

% ==================== 与 th_path_audit 同步的 argmax 诊断 ====================
function [d, ok] = audit_diag(cfg, map, xy, S, vtrace, atrace)
% 逐点复制 th_path_audit 的抽稀/曲率/TARI 规则，额外返回峰值点的位置与局部分量。
% 只作诊断用；正式数值一律取 th_path_audit 的返回值（本函数结果必须与之逐位相符）。
d = struct('eta', NaN, 'n', 0, 'pr', NaN, 'pc', NaN, 'pa', NaN, 'ps', NaN);
ok = false;
g = cfg.agv.g; dd = map.d; NR = map.NR; NC = map.NC;
m   = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
hcg = cfg.agv.h_cg0 + S * cfg.agv.dh_cg;
Q = cfg.safety.Q;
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
eta_max = 0; n_tari = 0; best = [NaN NaN NaN NaN];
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
        if e > eta_max
            eta_max = e;
            best = [r c a_lat th_lat];
        end
        if e > Q, n_tari = n_tari + 1; end
    end
end
d.eta = eta_max; d.n = n_tari;
d.pr = best(1); d.pc = best(2); d.pa = best(3); d.ps = best(4);
ok = true;
end

function band = dilate_mask(mask, R)
band = mask;
if R <= 0, return; end
NR = size(mask,1); NC = size(mask,2);
for dr = -R:R
    for dc = -R:R
        sh = false(NR, NC);
        r1 = max(1, 1+dr); r2 = min(NR, NR+dr);
        c1 = max(1, 1+dc); c2 = min(NC, NC+dc);
        sh(r1:r2, c1:c2) = mask(r1-dr:r2-dr, c1-dc:c2-dc);
        band = band | sh;
    end
end
end

% ==================== 已完成作业（断点续跑 / 多 worker 去重）====================
function done = read_done(od, bandR)
done = {};
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    lines = regexp(fileread(fullfile(od, fs(i).name)), '\r?\n', 'split');
    for j = 1:numel(lines)
        L = lines{j};
        if numel(L) > 4 && strncmp(L, 'RUN', 3)
            p = strsplit(L, sprintf('\t'));
            if numel(p) >= 5 && str2double(p{5}) == bandR
                done{end+1} = sprintf('%s|%s|%s|r%s', p{2}, p{3}, p{4}, p{5}); %#ok<AGROW>
            end
        end
    end
end
done = unique(done);
end

function k = key_of(seed, lev, arm, bandR)
k = sprintf('%d|%d|%s|r%d', seed, lev, arm, bandR);
end

% ==================== 工具 ====================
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

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
