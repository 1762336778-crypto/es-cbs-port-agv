function run_fp_audit_dir()
% RUN_FP_AUDIT_DIR  对【方向感知判据】的新结果做 footprint 后验复核（口径 A）
%
%   输入：runs\dir_*.mat（run_multiseed30_dir 产出，含成功解的 paths）
%   复核器：modules\th_footprint_audit.m —— 8.0 × 3.0 m 有向矩形，SAT，
%           0.2 s 基准 + 段内细分 10 份（0.02 s）连续时间，tEnd = 'own'（口径 A，
%           与 th_conflict 一致：两车只在各自 [出发, 到达] 内比较）
%   对照：runs\footprint_audit.mat（旧判据的复核结果，同尺寸同口径）
%
%   本脚本只读 paths，不改任何规划器文件，也不改 th_footprint_audit.m。
%
% 输出
%   runs\fp_fix_audit.mat         RES（解级）/ PRS（车对级）
%   runs\fp_fix_audit_pairs.csv   逐车对明细
%   runs\fp_fix_audit.md          复核报告（表 D 的原始出处）
%
% 用法：matlab -batch "cd('<repo>'); run_fp_audit_dir"

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

cfg = th_config();
METHODS = {'cbs', 'icbs', 'pbs', 'escbs'};
LBL     = {'CBS', 'ICBS', 'PBS', 'ES-CBS'};
CELLS   = {'low', 4; 'mid', 8; 'low', 12};

% ==================== 1) 载入新结果（去重）====================
fl = dir(fullfile(rd, 'dir_*.mat'));
if isempty(fl), error('run_fp_audit_dir: 找不到 runs\dir_*.mat'); end

ALL = repmat(blank_rec(), 1, 0);  AXY = {};  ATT = {};
seen = containers.Map('KeyType', 'char', 'ValueType', 'logical');
nDup = 0;  nf = 0;
for f = 1:numel(fl)
    try
        d = load(fullfile(rd, fl(f).name), 'PS', 'PXY', 'PTT');
    catch
        continue;                     % 非本脚本产出的 dir_*.mat（如 dir_criterion_val.mat）跳过
    end
    if ~isfield(d, 'PS') || isempty(d.PS), continue; end
    nf = nf + 1;
    for k = 1:numel(d.PS)
        r = d.PS(k);
        key = sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode);
        if isKey(seen, key), nDup = nDup + 1; continue; end
        seen(key) = true;
        ALL(end+1) = r;         %#ok<AGROW>
        AXY{end+1} = d.PXY{k};  %#ok<AGROW>
        ATT{end+1} = d.PTT{k};  %#ok<AGROW>
    end
end
fprintf('载入 %d 条记录（去重跳过 %d），来自 %d 个 mat 文件\n', numel(ALL), nDup, nf);
if numel(ALL) < 360
    warning('记录数 %d < 360：重跑尚未覆盖全部 30 种子', numel(ALL));
end

% ==================== 2) 逐解复核（口径 A）====================
L0 = 8.0;  W0 = 3.0;  DTHR = 0.1;
RES = repmat(res_rec(), 1, 0);
PRS = repmat(pair_rec(), 1, 0);
nBad = 0;  nDone = 0;
tA = tic;
for k = 1:numel(ALL)
    r = ALL(k);
    if ~r.success
        RES(end+1) = mkres(r, NaN, struct('L',L0,'W',W0)); %#ok<AGROW>
        continue;
    end
    tracks = build_tracks(AXY{k}, ATT{k}, r.N);
    if isempty(tracks)
        nBad = nBad + 1;
        RES(end+1) = mkres(r, NaN, struct('L',L0,'W',W0)); %#ok<AGROW>
        continue;
    end
    [S, P] = th_footprint_audit(cfg, tracks, struct('L', L0, 'W', W0, 'sub', 10, 'tEnd', 'own'));
    RES(end+1) = mkres(r, S.minSep, S); %#ok<AGROW>
    for q = 1:numel(P)
        if P(q).comparable && P(q).overlap
            PRS(end+1) = mkspair(r, P(q)); %#ok<AGROW>
        end
    end
    nDone = nDone + 1;
    if mod(nDone, 20) == 0
        fprintf('  复核 %d/%d  已用 %.0f s\n', nDone, sum([ALL.success]), toc(tA));
    end
end
fprintf('口径A 复核完成：%d 个成功解，%d 个缺 paths，用时 %.0f s\n', nDone, nBad, toc(tA));

% ==================== 3) 旧结果（对照）====================
OLD = struct('nSucc', NaN, 'nClean', NaN, 'nOvPairs', NaN, 'nPairs', NaN, ...
             'nSolDeep', NaN, 'nDeepPairs', NaN, 'nSolAny', NaN, 'ok', false);
fo = fullfile(rd, 'footprint_audit.mat');
if exist(fo, 'file')
    O = load(fo, 'RES', 'PRS');
    om = [O.RES.success];
    OLD.nSucc    = sum(om);
    OLD.nClean   = sum(om & [O.RES.nOverlap] == 0);
    OLD.nOvPairs = sum([O.RES.nOverlap]);
    OLD.nPairs   = sum([O.RES.nCmp]);
    if ~isempty(O.PRS)
        de = [O.PRS.depth] >= DTHR;
        keys = arrayfun(@(p) sprintf('%d|%s|%d|%s', p.seed, p.level, p.N, p.mode), O.PRS, ...
                        'UniformOutput', false);
        OLD.nDeepPairs = sum(de);
        OLD.nSolAny    = numel(unique(keys));
        OLD.nSolDeep   = numel(unique(keys(de)));
    end
    OLD.ok = true;
end

% ==================== 4) 新结果汇总 ====================
nSucc  = sum([RES.success]);
okSep  = [RES.success] & ~isnan([RES.minSep]);
nClean = sum(okSep & [RES.nOverlap] == 0);
nOvP   = sum([RES.nOverlap]);
nP     = sum([RES.nCmp]);
isDeep = false(1, numel(PRS));
if ~isempty(PRS)
    isDeep = [PRS.depth] >= DTHR;
    ke = arrayfun(@(p) sprintf('%d|%s|%d|%s', p.seed, p.level, p.N, p.mode), PRS, ...
                  'UniformOutput', false);
    nSolAny  = numel(unique(ke));
    nSolDeep = numel(unique(ke(isDeep))); %#ok<NASGU>
else
    nSolAny = 0;  nSolDeep = 0;
end

% ==================== 5) 写 md ====================
md = fullfile(rd, 'fp_fix_audit.md');
fid = fopen(md, 'w', 'n', 'UTF-8');
w = @(varargin) fprintf(fid, varargin{:});

w('# footprint 后验复核 —— 方向感知判据（d_cross = 9.0 m）新结果\n\n');
w('- 生成时间：%s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
w('- 输入：`runs\\dir_*.mat`（%d 条记录，去重跳过 %d；30 种子 × 3 工况 × 4 方法 = 360）\n', numel(ALL), nDup);
w('- 复核器：`modules\\th_footprint_audit.m`（SAT + 连续时间插值，只读 paths，不进规划器）\n');
w('- 车体：**%.1f m × %.1f m** 有向矩形；基准步长 %.2f s，段内细分 10 份（%.3f s）；**口径 A**（tEnd = own）\n', ...
  L0, W0, cfg.cbs.dt, cfg.cbs.dt/10);
w('- 成功解：**%d/%d**；其中缺 paths 的 %d 个（应为 0）\n\n', nSucc, numel(ALL), nBad);

w('## 0 结论摘要\n\n');
w('1. %d 个成功解里，**%d 个（%.1f%%）** 仍存在至少一对车体矩形相交，累计 **%d 对**（可比车对 %d 的 %.2f%%）。\n', ...
  nSucc, nSucc - nClean, 100*(nSucc-nClean)/max(nSucc,1), nOvP, nP, 100*nOvP/max(nP,1));
w('2. 其中含**真实车体插入（MTD ≥ %.1f m）**的是 **%d 个解 / %d 对车**。\n', DTHR, nSolDeep, sum(isDeep));
if OLD.ok
    w('3. 对照旧判据（同尺寸同口径，`runs\\footprint_audit.mat`）：含相交解 **%d/%d（%.1f%%）→ %d/%d（%.1f%%）**；\n', ...
      OLD.nSucc-OLD.nClean, OLD.nSucc, 100*(OLD.nSucc-OLD.nClean)/max(OLD.nSucc,1), ...
      nSucc-nClean, nSucc, 100*(nSucc-nClean)/max(nSucc,1));
    w('   重叠对 **%d → %d**；真实插入解 **%d（%.1f%%）→ %d（%.1f%%）**、真实插入对 **%d → %d**。\n\n', ...
      OLD.nOvPairs, nOvP, OLD.nSolDeep, 100*OLD.nSolDeep/max(OLD.nSucc,1), ...
      nSolDeep, 100*nSolDeep/max(nSucc,1), OLD.nDeepPairs, sum(isDeep));
end

w('## 1 表 D 逐方法（%.1f × %.1f m，口径 A）\n\n', L0, W0);
w('| 方法 | 成功解 | 无重叠解 | 重叠对数 | 可比车对 | 真实插入对 | 真插涉及解 | 解级含相交率 |\n');
w('|---|---|---|---|---|---|---|---|\n');
for m = 1:numel(METHODS)
    x = agg(RES, METHODS{m});
    [ndp, nds] = deep_by_method(PRS, METHODS{m}, DTHR);
    w('| %s | %d | %d | %d | %d | %d | %d | %.1f%% |\n', LBL{m}, x.nSucc, x.nClean, ...
      x.nOvPairs, x.nPairs, ndp, nds, 100*(x.nSucc-x.nClean)/max(x.nSucc,1));
end
x = agg(RES, '');
w('| **合计** | **%d** | **%d** | **%d** | **%d** | **%d** | **%d** | **%.1f%%** |\n\n', ...
  x.nSucc, x.nClean, x.nOvPairs, x.nPairs, sum(isDeep), nSolDeep, ...
  100*(x.nSucc-x.nClean)/max(x.nSucc,1));

w('## 2 按工况拆分\n\n');
w('| 工况 | N | 方法 | 成功解 | 无重叠解 | 重叠对 | 真实插入对 |\n|---|---|---|---|---|---|---|\n');
for c = 1:size(CELLS,1)
    for m = 1:numel(METHODS)
        x = agg(RES, METHODS{m}, CELLS{c,1}, CELLS{c,2});
        ndp = deep_by_method(PRS, METHODS{m}, DTHR, CELLS{c,1}, CELLS{c,2});
        w('| %s | %d | %s | %d | %d | %d | %d |\n', CELLS{c,1}, CELLS{c,2}, LBL{m}, ...
          x.nSucc, x.nClean, x.nOvPairs, ndp);
    end
    x = agg(RES, '', CELLS{c,1}, CELLS{c,2});
    w('| %s | %d | **小计** | **%d** | **%d** | **%d** | — |\n', ...
      CELLS{c,1}, CELLS{c,2}, x.nSucc, x.nClean, x.nOvPairs);
end
w('\n');

if ~isempty(PRS)
    w('## 3 残余重叠的形状（%d 起）\n\n', numel(PRS));
    w('| 指标 | 最小 | 中位 | 均值 | 最大 |\n|---|---|---|---|---|\n');
    w('| 穿透深度 MTD (m) | %.2f | %.2f | %.2f | %.2f |\n', min([PRS.depth]), median([PRS.depth]), mean([PRS.depth]), max([PRS.depth]));
    w('| 重叠持续 (s) | %.2f | %.2f | %.2f | %.2f |\n', min([PRS.ovDur]), median([PRS.ovDur]), mean([PRS.ovDur]), max([PRS.ovDur]));
    w('| 重叠时中心距 (m) | %.2f | %.2f | %.2f | %.2f |\n\n', min([PRS.dcMaxOverlap]), median([PRS.dcMaxOverlap]), mean([PRS.dcMaxOverlap]), max([PRS.dcMaxOverlap]));
    da = [PRS.dAng];
    bins = [0 30; 30 75; 75 105; 105 181];
    lbl = {'同向 0–30°', '斜交 30–75°', '垂直 75–105°', '迎头 105–180°'};
    w('| 夹角区间 | 起数 | 平均穿透 (m) | 平均重叠中心距 (m) |\n|---|---|---|---|\n');
    for b = 1:size(bins,1)
        sel = da >= bins(b,1) & da < bins(b,2);
        if any(sel)
            w('| %s | %d | %.2f | %.2f |\n', lbl{b}, sum(sel), mean([PRS(sel).depth]), mean([PRS(sel).dcMaxOverlap]));
        else
            w('| %s | 0 | — | — |\n', lbl{b});
        end
    end
    w('\n- 重叠时中心距 > d_cross(9.0 m) 的：%d/%d（判据采样分辨率漏检）\n', ...
      sum([PRS.dcMaxOverlap] > cfg.cbs.d_safe*3), numel(PRS));
    w('- 重叠时中心距 ≤ 9.0 m 的：%d/%d（0.2 s 采样间隔内的瞬时侵入）\n\n', ...
      sum([PRS.dcMaxOverlap] <= 9.0), numel(PRS));
end

w('## 4 复现性核对\n\n');
w('- 每条成功解的 paths 车数应等于 N：%d 个成功解中缺 paths 的 %d 个。\n', nSucc, nBad);
w('- 复核只读 paths，不向规划器回注任何约束；5 个冻结文件的 SHA256 见 `runs\\fp_fix_results.md` §0。\n');
fclose(fid);
fprintf('写出 %s\n', md);

% CSV
cf = fullfile(rd, 'fp_fix_audit_pairs.csv');
fid = fopen(cf, 'w', 'n', 'UTF-8');
fprintf(fid, 'seed,level,N,mode,car_i,car_j,minSep_m,depth_m,tFirst_s,tLast_s,ovDur_s,minCenter_m,dcMaxOverlap_m,spd1_mps,spd2_mps,dAng_deg,static\n');
for q = 1:numel(PRS)
    p = PRS(q);
    fprintf(fid, '%d,%s,%d,%s,%d,%d,%.6f,%.6f,%.4f,%.4f,%.4f,%.6f,%.6f,%.4f,%.4f,%.1f,%d\n', ...
        p.seed, p.level, p.N, p.mode, p.i, p.j, p.minSep, p.depth, p.tFirst, p.tLast, ...
        p.ovDur, p.minCenter, p.dcMaxOverlap, p.spd1, p.spd2, p.dAng, p.static);
end
fclose(fid);
fprintf('写出 %s\n', cf);

save(fullfile(rd, 'fp_fix_audit.mat'), 'RES', 'PRS', 'OLD', 'L0', 'W0', 'DTHR', '-v7');
fprintf('写出 runs\\fp_fix_audit.mat\nFP_FIX_AUDIT_DONE\n');
end

% ==================== 局部函数 ====================
function t = build_tracks(xy, tt, N)
    t = cell(1, N);
    for i = 1:N
        if i > numel(xy) || isempty(xy{i}) || numel(tt{i}) ~= size(xy{i},1)
            t = {};  return;
        end
        t{i} = [tt{i}(:), xy{i}(:,1), xy{i}(:,2)];
    end
    if numel(xy) < N, t = {}; end
end

function r = mkres(s, minSep, S)
    r = res_rec();
    r.seed = s.seed;  r.level = s.level;  r.N = s.N;  r.mode = s.mode;
    r.success = s.success;  r.E_phys = s.E_phys;  r.minSep = minSep;
    if isstruct(S) && isfield(S,'nPairs')
        r.nPairs = S.nPairs;  r.nCmp = S.nCmp;  r.nOverlap = S.nOverlap;
        r.depth = S.depth;  r.dcMaxOverlap = S.dcMaxOverlap;
        r.nOvStatic = S.nOvStatic;  r.firstOverlapT = S.firstOverlapT;
        r.minCenter = S.minCenter;
    end
end

function p = mkspair(r, q)
    p = pair_rec();
    p.seed = r.seed;  p.level = r.level;  p.N = r.N;  p.mode = r.mode;
    p.i = q.i;  p.j = q.j;  p.minSep = q.minSep;  p.depth = q.depth;
    p.tFirst = q.tFirst;  p.tLast = q.tLast;  p.ovDur = q.ovDur;
    p.minCenter = q.minCenter;  p.dcMaxOverlap = q.dcMaxOverlap;
    p.spd1 = q.spd1;  p.spd2 = q.spd2;  p.static = q.static;  p.dAng = q.dAng;
end

function r = blank_rec()
    r = struct('seed',0,'level','','N',0,'mode','','success',false,'E_phys',NaN, ...
               'T_total',NaN,'makespan',NaN,'nodes',0,'n_conf',0,'n_yield',0, ...
               'time',0,'timeout',false,'nPaths',0);
end

function r = res_rec()
    r = struct('seed',0,'level','','N',0,'mode','','success',false,'E_phys',NaN, ...
               'minSep',NaN,'nPairs',0,'nCmp',0,'nOverlap',0,'depth',0, ...
               'dcMaxOverlap',NaN,'nOvStatic',0,'firstOverlapT',NaN,'minCenter',NaN);
end

function p = pair_rec()
    p = struct('seed',0,'level','','N',0,'mode','','i',0,'j',0,'minSep',NaN, ...
               'depth',0,'tFirst',NaN,'tLast',NaN,'ovDur',0,'minCenter',NaN, ...
               'dcMaxOverlap',NaN,'spd1',NaN,'spd2',NaN,'static',false,'dAng',NaN);
end

function x = agg(RES, method, level, N)
    x = struct('nSucc',0,'nClean',0,'nOvPairs',0,'nPairs',0);
    sel = [RES.success];
    if ~isempty(method), sel = sel & strcmp({RES.mode}, method); end
    if nargin >= 3 && ~isempty(level)
        sel = sel & strcmp({RES.level}, level) & ([RES.N] == N);
    end
    if ~any(sel), return; end
    Q = RES(sel);
    msk = ~isnan([Q.minSep]);
    x.nSucc = numel(Q);
    x.nClean = sum([Q.nOverlap] == 0 & msk);
    x.nOvPairs = sum([Q.nOverlap]);
    x.nPairs = sum([Q.nCmp]);
end

function [nPairs, nSol] = deep_by_method(PRS, method, DTHR, level, N)
    nPairs = 0;  nSol = 0;
    if isempty(PRS), return; end
    sel = strcmp({PRS.mode}, method);
    if nargin >= 4 && ~isempty(level)
        sel = sel & strcmp({PRS.level}, level) & ([PRS.N] == N);
    end
    if ~any(sel), return; end
    Q = PRS(sel);
    de = [Q.depth] >= DTHR;
    nPairs = sum(de);
    if any(de)
        ke = arrayfun(@(p) sprintf('%d|%s|%d|%s', p.seed, p.level, p.N, p.mode), Q(de), ...
                      'UniformOutput', false);
        nSol = numel(unique(ke));
    end
end
