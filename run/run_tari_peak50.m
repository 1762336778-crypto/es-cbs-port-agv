function run_tari_peak50()
% RUN_TARI_PEAK50  50 种子多机主表：全部成功解的 TARI 峰值后验审计（physical 口径）
%
% 只审计、不重规划；不改 th_astar / th_cost / th_config / th_path_audit。
% 审计器：modules\th_path_audit_v2.m（facts-tari-zero 交付，修掉 v1 的两处接缝缺陷）
%
% 三个读数（同一批解，同一条路径）：
%   * physical —— 基元首点按 |v·ω| 计入（后验保守），**结论用它**
%   * planner  —— 基元首点计 0，与 th_cost / 规划判据一致，仅用于对表
%   * v1       —— 旧审计器 modules\th_path_audit.m，用于量化低估幅度
%
% 路径来源：runs\dir50_*.mat 的 PXY/PTT（成功解逐车 xy 与 ttrace，运行时落盘）
% 载荷 S：按 (seed, level, N) 重建 th_tide_gen 的 fleet(k).S（确定性，与规划时同一批）
% 点距：多机主表为 3.0 m 栅格 → 路径点距 3.0 m（不是 1.2 m；1.2 m 是单车运动基元的采样）
% 注：PXY 只存 xy/ttrace，未存 atrace ⇒ 审计走 geom 分支（mode='geom'），报告须注明
%
% 输出：runs\tari_peak_50seeds.md、runs\tari_peak_50seeds.mat
%
% 用法：matlab -batch "cd('<repo>'); run_tari_peak50"

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
rd = fullfile(here,'runs');

cfg = th_config();
cfg.cbs.d_cross = 9.0;
CELLS   = {'low',4; 'mid',8; 'low',12};
METHODS = {'cbs','icbs','pbs','escbs'};
LBL     = {'CBS','ICBS','PBS','ES-CBS'};
Q = cfg.safety.Q;

%% ---- 1) 合并 dir50_*.mat（含 paths），按 key 去重 ----
fl = dir(fullfile(rd,'dir50_*.mat'));
ALL = [];  AXY = {};  ATT = {};
seen = containers.Map('KeyType','char','ValueType','logical');
nf = 0;
for f = 1:numel(fl)
    try
        d = load(fullfile(rd, fl(f).name), 'PS','PXY','PTT');
    catch
        continue;
    end
    if ~isfield(d,'PS') || isempty(d.PS), continue; end
    nf = nf + 1;
    for k = 1:numel(d.PS)
        r = d.PS(k);
        key = sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode);
        if isKey(seen,key), continue; end
        seen(key) = true;
        if isempty(ALL), ALL = r; else, ALL(end+1) = r; end %#ok<AGROW>
        AXY{numel(ALL)} = d.PXY{k}; %#ok<AGROW>
        ATT{numel(ALL)} = d.PTT{k}; %#ok<AGROW>
    end
end
fprintf('合并 %d 条记录（来自 %d 个 mat），成功 %d 条\n', numel(ALL), nf, sum([ALL.success]));
if numel(ALL) < 600
    warning('记录数 %d < 600：50 种子批次尚未跑满', numel(ALL));
end

%% ---- 2) 逐解审计 ----
SOL = struct('seed',{},'level',{},'N',{},'mode',{},'nCars',{}, ...
             'pk_phys',{},'pk_plan',{},'pk_v1',{}, ...
             'nViol_phys',{},'nViol_v1',{},'nPts',{},'modeAudit',{});
CAR = struct('seed',{},'level',{},'N',{},'mode',{},'car',{},'S',{}, ...
             'phys',{},'plan',{},'v1',{},'viol_phys',{},'viol_v1',{});
cache = containers.Map('KeyType','char','ValueType','any');   % seed|level|N -> {map, Ss}
tA = tic; nDone = 0; nMiss = 0;
for k = 1:numel(ALL)
    r = ALL(k);
    if ~r.success, continue; end
    P = AXY{k};
    if isempty(P) || ~iscell(P), nMiss = nMiss + 1; continue; end
    ck = sprintf('%d|%s|%d', r.seed, r.level, r.N);
    if ~isKey(cache, ck)
        m = th_port_map(cfg, r.seed);
        tide = th_tide_gen(cfg, m, r.level, r.N, struct('spreadSrc', true));
        Ss = [tide.fleet.S];
        cache(ck) = {m, Ss};
    end
    cc = cache(ck);  m = cc{1};  Ss = cc{2};

    pkP = NaN; pkL = NaN; pk1 = NaN; nvP = 0; nv1 = 0; npTot = 0; nC = 0; md = '';
    for q = 1:numel(P)
        xy = P{q};
        if isempty(xy) || size(xy,1) < 2, continue; end
        S = 0;  if q <= numel(Ss), S = Ss(q); end
        aP = th_path_audit_v2(cfg, m, xy, S, [], [], struct('junction','physical'));
        aL = th_path_audit_v2(cfg, m, xy, S, [], [], struct('junction','planner'));
        a1 = th_path_audit(cfg, m, xy, S);
        pkP = maxnan(pkP, aP.eta_max_phys);
        pkL = maxnan(pkL, aL.eta_max);
        pk1 = maxnan(pk1, a1.eta_max);
        nvP = nvP + aP.n_tari_viol_phys;
        nv1 = nv1 + a1.n_tari_viol;
        npTot = npTot + numel(xy);
        nC = nC + 1;
        md = aP.mode;
        CAR(end+1) = struct('seed',r.seed,'level',r.level,'N',r.N,'mode',r.mode, ...
            'car',q,'S',S,'phys',aP.eta_max_phys,'plan',aL.eta_max,'v1',a1.eta_max, ...
            'viol_phys',aP.n_tari_viol_phys,'viol_v1',a1.n_tari_viol); %#ok<AGROW>
    end
    if nC == 0, nMiss = nMiss + 1; continue; end
    SOL(end+1) = struct('seed',r.seed,'level',r.level,'N',r.N,'mode',r.mode, ...
        'nCars',nC,'pk_phys',pkP,'pk_plan',pkL,'pk_v1',pk1, ...
        'nViol_phys',nvP,'nViol_v1',nv1,'nPts',npTot,'modeAudit',md); %#ok<AGROW>
    nDone = nDone + 1;
    if mod(nDone,20) == 0, fprintf('  审计 %d 个解，已用 %.0f s\n', nDone, toc(tA)); end
end
fprintf('审计完成：%d 个解（缺 paths %d 个），用车 %d 条，用时 %.0f s\n', ...
        nDone, nMiss, numel(CAR), toc(tA));

save(fullfile(rd,'tari_peak_50seeds.mat'), 'SOL','CAR','Q','tA');

%% ---- 3) 统计与报告 ----
pk  = [SOL.pk_phys];  pk = pk(isfinite(pk));
pkL = [SOL.pk_plan];  pkL = pkL(isfinite(pkL));
pk1 = [SOL.pk_v1];    pk1 = pk1(isfinite(pk1));
carp = [CAR.phys];  carp = carp(isfinite(carp));
car1 = [CAR.v1];    car1 = car1(isfinite(car1));

fo = fopen(fullfile(rd,'tari_peak_50seeds.md'),'w','n','UTF-8');
w = @(varargin) fprintf(fo, varargin{:});
w('# 50 种子多机主表：成功解的 TARI 峰值后验审计（physical 口径）\n\n');
w('- 生成：`run_tari_peak50.m`（%s）\n', datestr(now,'yyyy-mm-dd HH:MM:SS'));
w('- 审计器：`modules/th_path_audit_v2.m`（修掉 v1 的两处接缝缺陷：前视伪影把转弯离心力记到直线末段、arc 首点 `atrace` 记 |v·ω| 而 `is_arc` 记 0）\n');
w('- 路径来源：`runs/dir50_*.mat` 的 `PXY/PTT`（**成功解逐车 xy 与 ttrace，规划时逐记录落盘**）\n');
w('- 解的峰值 = 该解内**各车峰值的最大**；`nViol` = 逐点越阈计数之和\n');
w('- 判据：`Q = %.2f`（`cfg.safety.Q`，未改）\n', Q);
w('- **只审计、不重规划**；未改 `th_astar.m` / `th_cost.m` / `th_config.m` / `th_path_audit.m`\n\n');
w('> **路径点距**：多机主表是 3.0 m 栅格（`cfg.map.cell_size = 3.0`），路径点距即 3.0 m —— 不是 1.2 m。\n');
w('> 1.2 m 是单车运动基元（`th_astar`）的段内采样；多机主表走网格低层（4 邻域 + 等待），点距 = 格距。\n');
w('> `PXY` 未存 `atrace`，故审计走 **`mode = ''geom''`** 分支（按几何航向变化定 `a_lat`），报告按此口径读。\n\n');

w('## 1. 峰值 TARI 分布（解级，n = %d）\n\n', numel(pk));
w('| 口径 | n | 均值 ± sd | 最小 | P25 | 中位 | P75 | 最大 | > Q 的解数 |\n|---|---|---|---|---|---|---|---|---|\n');
w('| **physical（结论用）** | %d | **%.4f ± %.4f** | %.4f | %.4f | %.4f | %.4f | **%.4f** | **%d / %d** |\n', ...
  numel(pk), mean(pk), std(pk), min(pk), prc(pk,25), prc(pk,50), prc(pk,75), max(pk), sum(pk > Q), numel(pk));
w('| planner（对表用） | %d | %.4f ± %.4f | %.4f | %.4f | %.4f | %.4f | %.4f | %d / %d |\n', ...
  numel(pkL), mean(pkL), std(pkL), min(pkL), prc(pkL,25), prc(pkL,50), prc(pkL,75), max(pkL), sum(pkL > Q), numel(pkL));
w('| v1（旧，低估） | %d | %.4f ± %.4f | %.4f | %.4f | %.4f | %.4f | %.4f | %d / %d |\n\n', ...
  numel(pk1), mean(pk1), std(pk1), min(pk1), prc(pk1,25), prc(pk1,50), prc(pk1,75), max(pk1), sum(pk1 > Q), numel(pk1));

w('## 2. 按方法拆（physical）\n\n');
w('| 方法 | 解数 | 均值 ± sd | 最小 | 中位 | 最大 | > Q | 越阈点数 |\n|---|---|---|---|---|---|---|---|\n');
for im = 1:numel(METHODS)
    ix = strcmp({SOL.mode}, METHODS{im});
    v = [SOL(ix).pk_phys];  v = v(isfinite(v));
    nv = sum([SOL(ix).nViol_phys]);
    if isempty(v)
        w('| %s | 0 | — | — | — | — | — | — |\n', LBL{im});
    else
        w('| %s | %d | %.4f ± %.4f | %.4f | %.4f | %.4f | %d | %d |\n', ...
          LBL{im}, numel(v), mean(v), std(v), min(v), prc(v,50), max(v), sum(v > Q), nv);
    end
end
w('\n');
w('| 方法 | 工况 | 解数 | 均值 ± sd | 最大 |\n|---|---|---|---|---|\n');
for im = 1:numel(METHODS)
    for ic = 1:size(CELLS,1)
        ix = strcmp({SOL.mode}, METHODS{im}) & strcmp({SOL.level}, CELLS{ic,1}) & [SOL.N] == CELLS{ic,2};
        v = [SOL(ix).pk_phys];  v = v(isfinite(v));
        if isempty(v), continue; end
        w('| %s | %s N=%d | %d | %.4f ± %.4f | %.4f |\n', LBL{im}, CELLS{ic,1}, CELLS{ic,2}, ...
          numel(v), mean(v), std(v), max(v));
    end
end
w('\n');

w('## 3. 与旧口径（v1）逐解对照\n\n');
d = pk - pk1(1:min(numel(pk),numel(pk1)));
if numel(d) == numel(pk) && all(isfinite(d))
    rel = 100*(pk - pk1)./max(pk1, eps);
    w('| 指标 | 值 |\n|---|---|\n');
    w('| 解数（两口径都算出的） | %d |\n', numel(d));
    w('| physical − v1 均值 ± sd | **%+.4f ± %.4f** |\n', mean(d), std(d));
    w('| 相对低估（v1 相对 physical） | **%.1f%%**（中位 %.1f%%） |\n', ...
      100*(1 - mean(pk1)/mean(pk)), 100*(1 - median(pk1)/median(pk)));
    w('| 低估为负（physical < v1）的解数 | %d / %d |\n', sum(d < 0), numel(d));
    w('| 最大绝对低估 | %.4f |\n', max(pk - pk1));
    w('| v1 越阈 / physical 越阈 | %d / %d（共 %d 解） |\n\n', sum(pk1 > Q), sum(pk > Q), numel(d));
end
w('| 统计量 | v1 | physical | 差 | 倍数 |\n|---|---|---|---|---|\n');
w('| 均值 | %.4f | %.4f | %+.4f | ×%.2f |\n', mean(pk1), mean(pk), mean(pk)-mean(pk1), mean(pk)/max(mean(pk1),eps));
w('| 最大 | %.4f | %.4f | %+.4f | ×%.2f |\n', max(pk1), max(pk), max(pk)-max(pk1), max(pk)/max(max(pk1),eps));
w('| 越阈解数 | %d | %d | %+d | — |\n\n', sum(pk1>Q), sum(pk>Q), sum(pk>Q)-sum(pk1>Q));

w('## 4. 车级分布（供交叉核对）\n\n');
w('| 口径 | 车数 | 均值 ± sd | 中位 | 最大 | > Q |\n|---|---|---|---|---|---|\n');
w('| physical | %d | %.4f ± %.4f | %.4f | %.4f | %d |\n', numel(carp), mean(carp), std(carp), ...
  prc(carp,50), max(carp), sum(carp > Q));
w('| v1 | %d | %.4f ± %.4f | %.4f | %.4f | %d |\n\n', numel(car1), mean(car1), std(car1), ...
  prc(car1,50), max(car1), sum(car1 > Q));

w('## 5. 必须写进正文的一句\n\n');
w('> TARI 后验审计一律引用 **`physical` 口径**（基元首点按 `|v·ω|` 计入，后验保守），并注明路径点距：\n');
w('> 多机实验为 3.0 m 栅格点距、`mode = geom`（未存 `atrace`）。旧 v1 口径系统性低估约 %.0f%%，数字不得再用。\n\n', ...
  100*(1 - mean(pk1)/mean(pk)));
w('## 6. 与 30 种子的关系（同一批解的前 30 个种子子集，like-for-like）\n\n');
SEEDS30 = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
           103 107 109 113 127 131 137 139 149 151];
sdall = [SOL.seed];
i30 = ismember(sdall, SEEDS30);
pw30 = [SOL(i30).pk_phys];  pw30 = pw30(isfinite(pw30));
v30  = [SOL(i30).pk_v1];    v30  = v30(isfinite(v30));
w('| 子集 | 解数 | physical 均值 ± sd | physical 最大 | v1 均值 ± sd | v1 最大 |\n|---|---|---|---|---|---|\n');
w('| **前 30 个种子（与既有 30 种子集相同）** | %d | **%.4f ± %.4f** | %.4f | %.4f ± %.4f | %.4f |\n', ...
  numel(pw30), mean(pw30), std(pw30), max(pw30), mean(v30), std(v30), max(v30));
w('| 全部 50 个种子 | %d | %.4f ± %.4f | %.4f | %.4f ± %.4f | %.4f |\n\n', ...
  numel(pk), mean(pk), std(pk), max(pk), mean(pk1), std(pk1), max(pk1));
add = mean(pk) - mean(pw30);
w('- 30 子集 → 50 全集的均值差：**%+.4f**（%+.1f%%），最大值差 **%+.4f**。\n', ...
  add, 100*add/max(mean(pw30),eps), max(pk)-max(pw30));
w('- 判定：%s\n', ternary(abs(add) < 0.02, ...
    '**与 30 种子一致**（均值差 < 0.02），扩种子没有改变 TARI 峰值的量级或越阈结论', ...
    '有可见差异，正文须标注扩种子后的数字'));
w('\n> 注：`00_口径.md` §3.10 引用的 physical 均值 0.3617 / 最大 0.5281 来自**旧判据**（d_safe 全向）那 181 个解，');
w('> 与本节不是同一批解；本节给的是同一批解的前 30 / 全 50 子集对照，可直接判断"扩种子是否改变 TARI 结论"。\n');
fclose(fo);
fprintf('TARI_PEAK50_DONE -> runs\\tari_peak_50seeds.md/.mat  用时 %.0f s\n', toc(tA));
end

% ---------------- 局部函数 ----------------
function v = maxnan(a, b)
if isnan(a), v = b; elseif isnan(b), v = a; else, v = max(a,b); end
end

function v = prc(x, p)
x = sort(x(:));  n = numel(x);
if n == 0, v = NaN; return; end
k = min(n, max(1, ceil(p/100*n)));
v = x(k);
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end
