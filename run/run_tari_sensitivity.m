function run_tari_sensitivity(jobIdx, nJobs, seedIn)
% RUN_TARI_SENSITIVITY  TARI 参数敏感性（答 R2-2 / R8-4）—— 并行 worker
%
% 基座：th_astar（运动基元库，含弧段 ⇒ 有离心加速度 a_lat = v·ω；TARI 唯一会激活的低层）
% 地图：等级 4（斑块 μ[0.40,0.62]、H[0.44,0.66]、斑块坡度 8–12°、6 个斑块），地图种子固定 7
% 基准：满载 S=2、站点对 S1→D6
%
% 六个扫描（一律在脚本内临时覆盖 cfg，不动 th_config.m 的任何缺省值）：
%   A1 车速     cfg.agv.v_max ∈ {3,4,5,6,8}（同时置 v_half = v_max/2）
%   A2 重心高度 cfg.agv.h_cg0   ∈ {0.9,1.05,1.20,1.35,1.50}
%   A3 轮距     cfg.agv.track   ∈ {1.8,2.2,2.5,2.8,3.2}
%   A4 载重     S ∈ {0,1,2}（直接作参数传）
%   A5 基准摩擦 cfg.terrain.mu0 ∈ {0.60,0.70,0.80,0.90}（斑块仍按等级 4）
%   A6 斑块坡度 cfg.patch.slope_deg ∈ {[4 8],[6 10],[8 12],[12 16]}
%
% 每个扫描点跑两臂：
%   关 = opt.safety = false （无 Q 判据、无半速降档；与 runs/tari_table.md 的 No-TARI 同一口径）
%   开 = opt.safety = true  （Q=0.8 硬判据 + 半速降档 + cfg.safety.w_tari 惩罚）
% 另跑第三臂「严格关」（safety=false 且 w_tari=0，惩罚也清零）只写进 log/报告附录作稳健性脚注。
%
% 并行用法（单次求解约 50~115 s，故按作业切片并行；结果逐行追加，可断点续跑）：
%   for k=1:16, matlab -batch "run_tari_sensitivity(k,16)" & end
%   matlab -batch "run_tari_sens_report"        % 合并 → runs\tari_sensitivity.md
% 串行用法：matlab -batch "run_tari_sensitivity"
%
% 只写 runs\，不写 draft\。

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end
if nargin < 3 || isempty(seedIn), seedIn = 7; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_tari_sens_s', sprintf('%03d', seedIn));
if ~exist(rd, 'dir'), mkdir(rd); end
if ~exist(od, 'dir'), mkdir(od); end

SEED = seedIn;  S0 = 2;  WH = 1.5;  MEXP = 200000;

cfg0 = th_config();
cfg0.patch.n         = 6;
cfg0.patch.mu        = [0.40 0.62];
cfg0.patch.hard      = [0.44 0.66];
cfg0.patch.slope_deg = [8 12];

[JOBS, SC] = build_jobs();
mine = jobIdx:nJobs:numel(JOBS);
done = read_done(od);

pf = fullfile(od, sprintf('part_%02d.txt', jobIdx));
fa = fopen(pf, 'a', 'n', 'UTF-8');
if fa < 0, error('cannot open %s', pf); end
fprintf(fa, '# part %d/%d | matlab=%s | started %s\n', jobIdx, nJobs, version, ...
        datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fclose(fa);

fprintf('worker %d/%d : %d jobs of %d\n', jobIdx, nJobs, numel(mine), numel(JOBS));

% ---- 逐扫描点缓存 cfg / map / 站点（同一次调用内复用）----
cacheKey = {}; cacheMap = {}; cacheCfg = {}; cacheSC = {}; cacheGC = {};

for ij = mine
    J  = JOBS(ij);
    SCk = SC(strcmp({SC.key}, J.scan));
    v  = SCk.vals{J.vi};
    jk = sprintf('%s|%d|%s', J.scan, J.vi, J.arm);
    if any(strcmp(done, jk))
        fprintf('  [%3d/%3d] %s already done -> skip\n', ij, numel(JOBS), jk);
        continue;
    end
    ck = sprintf('%s#%d', J.scan, J.vi);
    ip = find(strcmp(cacheKey, ck), 1);
    if isempty(ip)
        [cfg, S] = apply_scan(cfg0, J.scan, v, S0);
        map = th_port_map(cfg, SEED);
        [sc, gc] = pick_stations(map);
        [prims, pinfo] = th_primitives(cfg);
        nR6 = 0;
        for h = 1:numel(prims)
            for q = 1:numel(prims{h})
                if isfinite(prims{h}(q).R) && abs(prims{h}(q).R - 6) < 1e-9, nR6 = nR6 + 1; end
            end
        end
        % 记录基元库规模（每点一次即可；collector 去重）
        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, 'LIB\t%s\t%d\t%d\t%d\t%d\t%d\n', J.scan, J.vi, S, pinfo.total, pinfo.n_rejected, nR6);
        fclose(fa);
        cacheKey{end+1} = ck; cacheMap{end+1} = map; cacheCfg{end+1} = cfg;
        cacheSC{end+1} = sc; cacheGC{end+1} = gc;
        ip = numel(cacheKey);
    end
    map = cacheMap{ip};  cfg = cacheCfg{ip};
    sc = cacheSC{ip};    gc = cacheGC{ip};
    S  = J.S;

    switch J.arm
        case 'off',  safety = false; w_t = [];
        case 'on',   safety = true;  w_t = [];
        case 'off0', safety = false; w_t = 0;
    end
    a = solve_arm(cfg, map, sc, gc, S, safety, w_t, WH, MEXP);
    fa = fopen(pf, 'a', 'n', 'UTF-8');
    fprintf(fa, 'RUN\t%s\t%d\t%d\t%s\t%d\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\n', ...
            J.scan, J.vi, S, J.arm, a.ok, a.eta, a.eta_aud, a.T, a.E, a.deg, a.exp, a.tc, a.nexc);
    fclose(fa);
    fprintf('  [%3d/%3d] %s=%s S=%d arm=%-4s ok=%d eta=%.4f T=%.1f E=%.1f kJ t=%.1f s\n', ...
            ij, numel(JOBS), J.scan, fmtval(v), S, J.arm, a.ok, a.eta, a.T, a.E/1e3, a.tc);
end
fprintf('part %d done -> %s\n', jobIdx, pf);
end

% ==================== 作业清单 ====================
function [JOBS, SC] = build_jobs()
SC(1).key = 'v_max'; SC(1).lab = '车速 v_{max}';   SC(1).unit = 'm/s'; SC(1).base = 6;
SC(1).vals = {3, 6, 8};
SC(2).key = 'h_cg0'; SC(2).lab = '重心高度 h_{cg0}'; SC(2).unit = 'm'; SC(2).base = 1.20;
SC(2).vals = {0.90, 1.20, 1.50};
SC(3).key = 'track'; SC(3).lab = '轮距 T_{track}';  SC(3).unit = 'm'; SC(3).base = 2.50;
SC(3).vals = {1.8, 2.5, 3.2};
SC(4).key = 'S';     SC(4).lab = '载荷状态 S';      SC(4).unit = '-'; SC(4).base = 2;
SC(4).vals = {0, 1, 2};
SC(5).key = 'mu0';   SC(5).lab = '基准摩擦 \mu_0';  SC(5).unit = '-'; SC(5).base = 0.80;
SC(5).vals = {0.60, 0.80, 0.90};
SC(6).key = 'slope'; SC(6).lab = '斑块坡度';        SC(6).unit = 'deg'; SC(6).base = [8 12];
SC(6).vals = {[4 8], [8 12], [12 16]};

JOBS = struct('scan', {}, 'vi', {}, 'S', {}, 'arm', {});
for is = 1:numel(SC)
    for iv = 1:numel(SC(is).vals)
        S = 2;
        if strcmp(SC(is).key, 'S'), S = SC(is).vals{iv}; end
        for a = {'off', 'on'}
            JOBS(end+1) = struct('scan', SC(is).key, 'vi', iv, 'S', S, 'arm', a{1}); %#ok<AGROW>
        end
    end
end
end

% ==================== 已完成作业清单（断点续跑 / 多 worker 去重）====================
function done = read_done(od)
done = {};
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    txt = fileread(fullfile(od, fs(i).name));
    lines = regexp(txt, '\r?\n', 'split');
    for j = 1:numel(lines)
        L = lines{j};
        if numel(L) > 4 && strncmp(L, 'RUN', 3)
            p = strsplit(L, sprintf('\t'));
            if numel(p) >= 5
                done{end+1} = sprintf('%s|%s|%s', p{2}, p{3}, p{5}); %#ok<AGROW>
            end
        end
    end
end
end

% ==================== 单臂求解 ====================
function a = solve_arm(cfg, map, sc, gc, S, safety, w_tari, WH, MEXP)
cfgL = cfg;
if ~isempty(w_tari), cfgL.safety.w_tari = w_tari; end
o = struct('safety', safety, 'max_expand', MEXP, 'w_h', WH, 'verbose', false);
t0 = tic;
r = th_astar(cfgL, map, sc, gc, S, o);
a.tc = toc(t0);
a.ok = isfield(r, 'success') && r.success;
if ~a.ok
    a.eta = NaN; a.eta_aud = NaN; a.T = NaN; a.E = NaN; a.deg = NaN; a.nexc = NaN;
    a.exp = 0; if isfield(r, 'expanded'), a.exp = r.expanded; end
    return;
end
aud = th_path_audit(cfgL, map, r.xy, S, gf(r, 'vtrace', []), gf(r, 'atrace', []));
a.eta = r.eta_max;  a.eta_aud = aud.eta_max;  a.nexc = aud.n_tari_viol;
a.T = r.T_total;  a.E = r.E_phys;  a.deg = r.degraded;  a.exp = r.expanded;
end

function x = gf(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), x = s.(f); else, x = d; end
end

% ==================== 工具 ====================
function [cfg, S] = apply_scan(cfg0, key, v, Sbase)
cfg = cfg0;  S = Sbase;
switch key
    case 'v_max'
        cfg.agv.v_max = v;  cfg.agv.v_half = v/2;
    case 'h_cg0'
        cfg.agv.h_cg0 = v;
    case 'track'
        cfg.agv.track = v;
    case 'S'
        S = v;
    case 'mu0'
        cfg.terrain.mu0 = v;
    case 'slope'
        cfg.patch.slope_deg = v;
    otherwise
        error('unknown scan %s', key);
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

function s = fmtval(v)
if ischar(v), s = v; return; end
if numel(v) == 1
    s = sprintf('%g', v);
else
    s = sprintf('%g-%g', v(1), v(2));
end
end
