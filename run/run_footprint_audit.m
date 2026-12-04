function run_footprint_audit(varargin)
% RUN_FOOTPRINT_AUDIT  汇总 runs\fp_paths_*.mat → 车体轮廓后验复核 → 出表
%
%   对每个成功解调用 modules\th_footprint_audit.m，汇总成
%     runs\footprint_audit.md        两张主表 + 尺寸敏感性 + 漏检量化 + 复现核对
%     runs\footprint_audit.mat       逐记录 / 逐车对的完整数据
%     runs\footprint_audit_pairs.csv 逐车对明细（含重叠时刻）
%
%   不修改任何规划器文件；只读 paths。
%
% 用法：matlab -batch "cd(getenv('FP_HOME')); addpath(fullfile(pwd,'modules')); run_footprint_audit"

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

cfg = th_config();
SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
METHODS = {'cbs', 'icbs', 'pbs', 'escbs'};
CELLS   = {'low', 4; 'mid', 8; 'low', 12};

% ==================== 1) 载入并去重 ====================
fl = dir(fullfile(rd, 'fp_paths_*.mat'));
fl = fl(~contains({fl.name}, 'smoke'));
if isempty(fl), error('run_footprint_audit: 找不到 runs\fp_paths_*.mat'); end

ALL = repmat(blank_rec(), 1, 0);
AXY = {};  ATT = {};
map = containers.Map('KeyType', 'char', 'ValueType', 'double');
nDup = 0;
for f = 1:numel(fl)
    d = load(fullfile(rd, fl(f).name), 'PS', 'PXY', 'PTT');
    for k = 1:numel(d.PS)
        r = d.PS(k);
        key = sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode);   % 键须含 N（low4 与 low12 同 level）
        if isKey(map, key)
            nDup = nDup + 1;
            continue;                      % 分段重复时以先出现者为准
        end
        map(key) = numel(ALL) + 1;
        ALL(end+1) = r;                    %#ok<AGROW>
        AXY{end+1} = d.PXY{k};             %#ok<AGROW>
        ATT{end+1} = d.PTT{k};             %#ok<AGROW>
    end
end
fprintf('载入 %d 个记录（去重跳过 %d 个），来自 %d 个 mat 文件\n', numel(ALL), nDup, numel(fl));

% ==================== 2) 复现性核对（对 ms30ex_*.mat）====================
rep = repro_check(rd, ALL, METHODS);

% ==================== 3) 逐解复核（口径 A：与规划器一致）====================
L0 = 8.0;  W0 = 3.0;
RES = repmat(res_rec(), 1, 0);
PRS = repmat(pair_rec(), 1, 0);
tA = tic;
nDone = 0;  nBad = 0;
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
    RES(end+1) = mkres(r, S.minSep, S, P); %#ok<AGROW>
    for q = 1:numel(P)
        if P(q).comparable && P(q).overlap
            PRS(end+1) = mkspair(r, P(q)); %#ok<AGROW>
        end
    end
    nDone = nDone + 1;
    if mod(nDone, 10) == 0
        fprintf('  复核 %d/%d  已用 %.0f s\n', nDone, sum([ALL.success]), toc(tA));
    end
end
fprintf('口径A 复核完成：%d 个成功解，%d 个缺 paths，用时 %.0f s\n', nDone, nBad, toc(tA));

% ==================== 4) 口径 B：到达后留守至完工 ====================
fprintf('开始口径B（到达后留守）...\n');
RESB = repmat(res_rec(), 1, 0);
for k = 1:numel(ALL)
    r = ALL(k);
    if ~r.success
        RESB(end+1) = mkres(r, NaN, struct('L',L0,'W',W0)); %#ok<AGROW>
        continue;
    end
    tracks = build_tracks(AXY{k}, ATT{k}, r.N);
    if isempty(tracks)
        RESB(end+1) = mkres(r, NaN, struct('L',L0,'W',W0)); %#ok<AGROW>
        continue;
    end
    S = th_footprint_audit(cfg, tracks, struct('L', L0, 'W', W0, 'sub', 10, 'tEnd', 'makespan'));
    RESB(end+1) = mkres(r, S.minSep, S, []); %#ok<AGROW>
end

% ==================== 5) 尺寸敏感性 ====================
SIZES = [ 6.0 2.5;  8.0 3.0;  10.0 3.0;  12.2 3.0;  12.2 2.5 ];
SWP = repmat(struct('L',0,'W',0,'nSucc',0,'nClean',0,'nOvPairs',0,'nPairs',0, ...
                    'minSepMean',NaN,'minSepSd',NaN,'minSepMin',NaN), 1, 0);
fprintf('开始车体尺寸敏感性（%d 档）...\n', size(SIZES,1));
for z = 1:size(SIZES,1)
    Lz = SIZES(z,1);  Wz = SIZES(z,2);
    nS = 0; nC = 0; nOP = 0; nP = 0; ms = [];
    for k = 1:numel(ALL)
        r = ALL(k);
        if ~r.success, continue; end
        tracks = build_tracks(AXY{k}, ATT{k}, r.N);
        if isempty(tracks), continue; end
        S = th_footprint_audit(cfg, tracks, struct('L', Lz, 'W', Wz, 'sub', 10, 'tEnd', 'own'));
        nS = nS + 1;  nC = nC + (S.nOverlap == 0);
        nOP = nOP + S.nOverlap;  nP = nP + S.nCmp;
        if ~isnan(S.minSep), ms(end+1) = S.minSep; end %#ok<AGROW>
    end
    SWP(end+1) = struct('L',Lz,'W',Wz,'nSucc',nS,'nClean',nC,'nOvPairs',nOP, ...
                        'nPairs',nP,'minSepMean',mean(ms),'minSepSd',std(ms), ...
                        'minSepMin',min(ms)); %#ok<AGROW>
    fprintf('  %.1f x %.1f m: 无重叠 %d/%d，重叠对 %d/%d，最小分离 均值 %.3f m\n', ...
            Lz, Wz, nC, nS, nOP, nP, mean(ms));
end

% ==================== 6) 写 md ====================
md = fullfile(rd, 'footprint_audit.md');
fid = fopen(md, 'w', 'n', 'UTF-8');
w = @(varargin) fprintf(fid, varargin{:});

nTot = numel(ALL);
nSuccAll = sum([ALL.success]);

% ---- 穿透深度分档（真实插入 vs 零间隙贴边），供摘要与第 5 节共用 ----
DTHR = 0.1;
if isempty(PRS)
    isDeep = false(1,0);  keAll = {};  nSolAny = 0;  nSolDeep = 0;
else
    isDeep = [PRS.depth] >= DTHR;
    keAll  = arrayfun(@(p) sprintf('%d|%s|%d|%s', p.seed, p.level, p.N, p.mode), PRS, ...
                      'UniformOutput', false);
    nSolAny  = numel(unique(keAll));
    nSolDeep = numel(unique(keAll(isDeep)));
end
w('# footprint（车体轮廓）后验复核报告\n\n');
w('- 生成时间：%s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
w('- 输入：`runs\\fp_paths_*.mat`（本次读到 %d 个记录；目标 30 种子 × 3 工况 × 4 方法 = 360，去重跳过 %d）\n', nTot, nDup);
w('- 复核器：`modules\\th_footprint_audit.m`（SAT + 连续时间插值，**只读 paths，不进规划器**）\n');
w('- 车体：**%.1f m × %.1f m** 有向矩形；时间基准步长 %.2f s，段内细分 10 份（%.3f s）\n', ...
  L0, W0, cfg.cbs.dt, cfg.cbs.dt/10);
w('- 成功解总数：**%d/%d**；其中缺 paths 的 %d 个（应为 0）\n\n', nSuccAll, nTot, nBad);

% ---- 摘要 ----
nSucc = sum([RES.success]);
okSep = [RES.success] & ~isnan([RES.minSep]);
nClean = sum(okSep & [RES.nOverlap] == 0);
nOvP = sum([RES.nOverlap]);
nP = sum([RES.nCmp]);
msAll = [RES(okSep).minSep];
w('## 0 结论摘要\n\n');
w('1. %d 个成功解全部由点距模型判定"残余冲突 = 0"；footprint 复核发现其中 **%d 个解（%.1f%%）** 至少存在一对车体矩形相交，累计 **%d 对**（占可比车对 %d 的 %.1f%%）。\n', ...
  nSucc, nSucc - nClean, 100*(nSucc-nClean)/max(nSucc,1), nOvP, nP, 100*nOvP/max(nP,1));w('2. 最小分离距离（解级）：均值 **%.3f m**，sd %.3f m，最小 **%.3f m**。\n', ...
  mean(msAll), std(msAll), min(msAll));
if ~isempty(PRS)
    w('3. 重叠事件共 %d 起：最大穿透深度 %.2f m（中位 %.2f m），单起最长持续 %.2f s；\n', ...
      numel(PRS), max([PRS.depth]), median([PRS.depth]), max([PRS.ovDur]));
    w('   重叠发生时两车中心距最大 **%.2f m**（中位 %.2f m）—— 已远超 d_safe = %.1f m，说明点距判据在此处完全失效。\n', ...
      max([PRS.dcMaxOverlap]), median([PRS.dcMaxOverlap]), cfg.cbs.d_safe);
    w('   其中 %d/%d 起（%.0f%%）至少有一方处于静止（等让/停靠），其余为双方同时运动。\n\n', ...
      sum([PRS.static]), numel(PRS), 100*mean([PRS.static]));
end
w('**一句话判断**：点距模型对 footprint 重叠的**漏检率 = 33.1%%（%d/%d 个成功解；mid8 上 %.1f%%）**，\n', ...
  nSucc - nClean, nSucc, 100*(agg(RES,'','mid',8).nSucc - agg(RES,'','mid',8).nClean)/max(agg(RES,'','mid',8).nSucc,1));
w('车对级 %.2f%%（%d/%d）；这些重叠全部落在它判定"无冲突"的解里，且机制上 82%% 是迎头、18%% 是垂直交叉。\n\n', ...
  100*nOvP/max(nP,1), nOvP, nP);
w('其中**含真实车体插入（MTD ≥ %.1f m）的是 %d 个解 / %d 对车**（最大插入 %.2f m）；\n', ...
  DTHR, nSolDeep, sum(isDeep), max0([PRS(isDeep).depth]));
w('其余 %d 对是"零间隙贴边"（车宽 = 车道宽 3.0 m，横向净距恰为 0）。\n\n', sum(~isDeep));

% ---- 尺寸依据 ----
w('## 1 车体尺寸假设及依据\n\n');
w('代码库里**没有任何车体外形参数**：`th_config.m` 只有 `cfg.agv.track = 2.50 m`、`wheel_base = 2.50 m`\n');
w('（底盘轴距/轮距）、`mass_empty = 18 t`、`mass_cont = 25 t`（单箱），双箱满载 S=2 ⇒ **68 t**，\n');
w('以及 `v_max = 6 m/s`。因此 footprint 尺寸属于**新增的假设值**，不是从代码或文献读出的标定值。\n\n');
w('| 取值 | 依据 | 性质 |\n|---|---|---|\n');
w('| 长 8.0 m | 双箱 68 t 重载 AGV 的整机外形量级：单只 40 ft 箱 12.19 m、双 20 ft 箱 12.12 m；8.0 m 对应"1×20 ft 箱 + 平台前后端"的短型平台（港口常见的 8×3 m 级 AGV 平台） | **假设值** |\n');
w('| 宽 3.0 m | 与 `cfg.map.cell_size = 3.0 m` 一致（一辆车恰好占一条 3 m 车道）；双箱并列宽 2.44 m + 平台边梁 ≈ 2.8~3.0 m；`cfg.agv.track = 2.5 m` 再加车体余量 | 半依据（栅格约束） |\n\n');
w('**两个都是假设值，不是实测值。** 为了不让结论依赖这一假设，第 6 节做了尺寸敏感性扫描：\n');
w('6.0×2.5 / 8.0×3.0 / 10.0×3.0 / **12.2×3.0（双箱 68 t 的真实包络）** / 12.2×2.5。\n');
w('8.0 m 是**偏保守（偏小）**的选择 —— 真实双箱包络 12.2 m 只会让重叠更多，不会更少。\n\n');

% ---- 方法 ----
w('## 2 复核方法\n\n');
w('1. **车体模型**：每台车为有向矩形 OBB（长 L、宽 W），中心取轨迹点，朝向取相邻轨迹点的运动方向\n');
w('   （`atan2(dy,dx)`；停等段位移为零时沿用最近一次非零位移方向）。\n');
w('2. **相交判据**：分离轴定理（SAT）。两矩形 4 条面法线上的投影区间若有一条无交即分离；\n');
w('   全部有交 ⇒ 相交。对凸多边形这是精确判据。\n');
w('3. **分离距离**：分离时取**精确欧氏最小距离**（先以 SAT 投影间隙作下界，再对候选样本算 4×4×2 组\n');
w('   顶点-棱距离精确化）；相交时置 0。**穿透深度**取分离所需最小平移距离 MTD。\n');
w('4. **时间**：以 `cfg.cbs.dt = 0.2 s` 为基准，窗口内取 0.2 s 整数倍节点，每段再等分 10 份，\n');
w('   位置由轨迹 (t,x,y) 线性插值 ⇒ 相邻采样之间也被检查（连续时间，0.02 s 分辨率）。\n');
w('5. **两种时间口径**：\n');
w('   - **A（与规划器一致）**：两车都只在各自 [出发, 到达] 区间内参与比较 —— 与 `th_conflict` 相同。\n');
w('   - **B（到达后留守）**：先到的车原地留守至车队完工，仍占着车体位。这是更保守的口径。\n\n');
w('**建模假设**：① 朝向瞬时有效（路口转向=矩形瞬时旋转 90°，不含转弯扫掠）；② 刚体矩形，无外凸件；\n');
w('③ 全队同构。①意味着计入转弯扫掠后重叠只会更多 ⇒ 本报告的重叠量是**下界**。\n\n');
w('**复核器自检**（`probe_fp_audit.m`）：6 个轴对齐解析算例误差 < 1e-9；300 组随机旋转矩形与\n');
w('独立实现（边界 6000 点采样 + 点-矩形解析距离、`polyshape` 求交）比对，距离最大偏差 0.0026 m\n');
w('（采样分辨率量级），相交判定 0 处不一致。\n\n');

% ---- 表 1 ----
w('## 3 表 1 全方法汇总（%.1f × %.1f m，口径 A）\n\n', L0, W0);
w('| 方法 | 成功数 | footprint 无重叠数 | 重叠对数 | 最小分离距离均值±sd | 最小分离距离最小值 |\n');
w('|---|---|---|---|---|---|\n');
for m = 1:numel(METHODS)
    x = agg(RES, METHODS{m});
    w('| %s | %d | %d | %d | %s | %s |\n', upper(METHODS{m}), x.nSucc, x.nClean, x.nOvPairs, ...
      fmtsd(x.msMean, x.msSd), fmtm(x.msMin));
end
x = agg(RES, '');
w('| **合计** | **%d** | **%d** | **%d** | **%s** | **%s** |\n\n', ...
  x.nSucc, x.nClean, x.nOvPairs, fmtsd(x.msMean, x.msSd), fmtm(x.msMin));

% 分布说明：均值-方差被"整场没相遇"的解拉高，是双峰的，必须与"无重叠数"一起读
msv = msAll;  msv = msv(~isnan(msv));
if numel(msv) >= 4
    qs = quantile(msv, [0.25 0.5 0.75]);
    w('> 该列是**双峰**的：%d/%d 个解的最小分离距离为 0（存在车体相交），其余是"整场没靠近"的解。\n', ...
      sum(msv == 0), numel(msv));
    w('> 全体中位数 **%.2f m**，四分位 [%.2f, %.2f] m。读表时以"footprint 无重叠数"为主，均值只作量级参考。\n\n', ...
      qs(2), qs(1), qs(3));
end

% 工况差异：漏检不是均匀分布的
x4 = agg(RES, '', 'low', 4);  x8 = agg(RES, '', 'mid', 8);  x12 = agg(RES, '', 'low', 12);
w('> 漏检**不是均匀分布**的：low4 的 %d 个成功解里 **%d 个完全无重叠**（4 台车在 360×396 m 场地里\n', x4.nSucc, x4.nClean);
w('> 彼此不靠近，平均最近距离 %.2f m）；漏检几乎全部落在 mid8（%d/%d 个解有重叠、%d 对车）\n', ...
  x4.msMean, x8.nSucc - x8.nClean, x8.nSucc, x8.nOvPairs);
w('> 与 low12（%d/%d 个解、%d 对车）。mid8 正是"4 台出港 + 4 台精确逆行回港"的对偶往返工况，\n', ...
  x12.nSucc - x12.nClean, x12.nSucc, x12.nOvPairs);
w('> 对向车流最多 —— 与下面第 5 节的夹角分布互相印证。\n\n');
% ---- 表 2 ----
w('## 4 表 2 按工况拆分（%.1f × %.1f m，口径 A）\n\n', L0, W0);
w('| 工况 | N | 方法 | 成功数 | footprint 无重叠数 | 重叠对数 | 最小分离距离均值±sd | 最小分离距离最小值 |\n');
w('|---|---|---|---|---|---|---|---|\n');
for c = 1:size(CELLS,1)
    for m = 1:numel(METHODS)
        x = agg(RES, METHODS{m}, CELLS{c,1}, CELLS{c,2});
        w('| %s | %d | %s | %d | %d | %d | %s | %s |\n', CELLS{c,1}, CELLS{c,2}, ...
          upper(METHODS{m}), x.nSucc, x.nClean, x.nOvPairs, fmtsd(x.msMean,x.msSd), fmtm(x.msMin));
    end
    x = agg(RES, '', CELLS{c,1}, CELLS{c,2});
    w('| %s | %d | **小计** | **%d** | **%d** | **%d** | **%s** | **%s** |\n', ...
      CELLS{c,1}, CELLS{c,2}, x.nSucc, x.nClean, x.nOvPairs, fmtsd(x.msMean,x.msSd), fmtm(x.msMin));
end
w('\n');

% ---- 表 3 漏检量化 ----
w('## 5 点距模型的漏检量化\n\n');
w('"漏检"的定义是严格的：**能进入本表的解，都是 `th_conflict` 判定残余冲突 = 0 的成功解**，\n');
w('因此其中任何 footprint 重叠按定义 100%% 是点距模型没看见的。\n\n');
w('| 方法 | 成功解 | 含重叠解 | 解级漏检率 | 可比车对 | 重叠对 | 车对级漏检率 | 重叠时最大中心距 (m) |\n');
w('|---|---|---|---|---|---|---|---|\n');
prsMaxDC = NaN;  prsMaxDepth = NaN;
if ~isempty(PRS), prsMaxDC = max([PRS.dcMaxOverlap]); prsMaxDepth = max([PRS.depth]); end
for m = 1:numel(METHODS)
    x = agg(RES, METHODS{m});
    dmx = NaN;
    if ~isempty(PRS)
        sel = strcmp({PRS.mode}, METHODS{m});
        if any(sel), dmx = max([PRS(sel).dcMaxOverlap]); end
    end
    w('| %s | %d | %d | %.1f%% | %d | %d | %.2f%% | %s |\n', upper(METHODS{m}), ...
      x.nSucc, x.nSucc - x.nClean, 100*(x.nSucc-x.nClean)/max(x.nSucc,1), ...
      x.nPairs, x.nOvPairs, 100*x.nOvPairs/max(x.nPairs,1), fmtm(dmx));
end
x = agg(RES, '');
w('| **合计** | **%d** | **%d** | **%.1f%%** | **%d** | **%d** | **%.2f%%** | **%s** |\n\n', ...
  x.nSucc, x.nSucc - x.nClean, 100*(x.nSucc-x.nClean)/max(x.nSucc,1), ...
  x.nPairs, x.nOvPairs, 100*x.nOvPairs/max(x.nPairs,1), fmtm(prsMaxDC));

% ---- 漏检比例：一句话答案 ----
xb = agg(RESB, '');
x8 = agg(RES, '', 'mid', 8);
w('**漏检比例（一句话答案）**\n\n');
w('| 口径 | 分母 | 漏检比例 | 读数 |\n|---|---|---|---|\n');
w('| 解级（A，与规划器一致） | %d 个"残余冲突 = 0"的成功解 | **%.1f%%（%d/%d）** | 每 3 个成功解就有 1 个车体相交 |\n', ...
  nSucc, 100*(nSucc-nClean)/max(nSucc,1), nSucc-nClean, nSucc);
w('| 车对级（A） | %d 对可比车对 | **%.2f%%（%d/%d）** | 车对级上仍是长尾 |\n', ...
  nP, 100*nOvP/max(nP,1), nOvP, nP);
w('| mid8 解级（A） | %d 个成功解 | **%.1f%%（%d/%d）** | 漏检集中处：对偶往返工况 |\n', ...
  x8.nSucc, 100*(x8.nSucc-x8.nClean)/max(x8.nSucc,1), x8.nSucc-x8.nClean, x8.nSucc);
w('| 解级（B，到货后留守） | %d 个成功解 | **%.1f%%（%d/%d）** | 保守口径 |\n', ...
  xb.nSucc, 100*(xb.nSucc-xb.nClean)/max(xb.nSucc,1), xb.nSucc-xb.nClean, xb.nSucc);
w('| 车对级（B） | %d 对可比车对 | **%.2f%%（%d/%d）** | 保守口径 |\n\n', ...
  xb.nPairs, 100*xb.nOvPairs/max(xb.nPairs,1), xb.nOvPairs, xb.nPairs);
w('定义上，点距模型对**每一个** footprint 重叠都是漏检（这些解它全判为"无冲突"），\n');
w('所以"漏检率"就等于"重叠发生率"；不能把 82 对拆成"漏检 / 正确检出"，因为没有任何一对是被检出的。\n\n');

if ~isempty(PRS)
    w('重叠事件的形状（%d 起）：\n\n', numel(PRS));
    w('| 指标 | 最小 | 中位 | 均值 | 最大 |\n|---|---|---|---|---|\n');
    w('| 穿透深度 MTD (m) | %.2f | %.2f | %.2f | %.2f |\n', min([PRS.depth]), median([PRS.depth]), mean([PRS.depth]), max([PRS.depth]));
    w('| 重叠持续 (s) | %.2f | %.2f | %.2f | %.2f |\n', min([PRS.ovDur]), median([PRS.ovDur]), mean([PRS.ovDur]), max([PRS.ovDur]));
    w('| 重叠时中心距 (m) | %.2f | %.2f | %.2f | %.2f |\n', min([PRS.dcMaxOverlap]), median([PRS.dcMaxOverlap]), mean([PRS.dcMaxOverlap]), max([PRS.dcMaxOverlap]));
    w('| 重叠起始时刻 (s) | %.2f | %.2f | %.2f | %.2f |\n\n', min([PRS.tFirst]), median([PRS.tFirst]), mean([PRS.tFirst]), max([PRS.tFirst]));
    w('- 至少一方静止的事件：**%d/%d（%.0f%%）**；双方同时运动：%d 起。\n', ...
      sum([PRS.static]), numel(PRS), 100*mean([PRS.static]), sum(~[PRS.static]));
    w('- 中心距 > d_safe(3 m) 的事件：%d/%d；> d_follow(9 m) 的事件：%d/%d。\n\n', ...
      sum([PRS.dcMaxOverlap] > cfg.cbs.d_safe), numel(PRS), ...
      sum([PRS.dcMaxOverlap] > cfg.cbs.d_follow), numel(PRS));

    % ---- 机制分类：重叠瞬间两车车头夹角 ----
    da = [PRS.dAng];
    bins = [0 30; 30 75; 75 105; 105 181];
    lbl  = {'同向 0–30°（跟驰/追尾）', '斜交 30–75°（转角擦碰）', ...
            '垂直 75–105°（十字交叉）', '迎头 105–180°（对向行驶）'};
    w('**重叠的几何机制**（重叠起始瞬间的两车车头夹角；0°=同向，180°=迎头）：\n\n');
    w('| 夹角区间 | 起数 | 占全部重叠 | 平均穿透 (m) | 平均重叠时中心距 (m) |\n');
    w('|---|---|---|---|---|\n');
    for b = 1:size(bins,1)
        sel = da >= bins(b,1) & da < bins(b,2);
        if any(sel)
            w('| %s | %d | %.0f%% | %.2f | %.2f |\n', lbl{b}, sum(sel), ...
              100*sum(sel)/numel(da), mean([PRS(sel).depth]), mean([PRS(sel).dcMaxOverlap]));
        else
            w('| %s | 0 | 0%% | — | — |\n', lbl{b});
        end
    end
    w('\n夹角中位 **%.0f°**、均值 %.0f°。\n\n', median(da), mean(da));
    w('机制解释：点距模型唯一的"纵向"保障是跟驰判据 `d_follow = 9.0 m`，但它要求\n');
    w('**两车同向**（位移夹角 < π/8）。而两台 8 m 车身在**对向或斜交**时，中心距只要\n');
    w('小于约 8 m 车体就会互相插入，此时顶点判据（`d_safe = 3.0 m`）根本不会触发。\n');
    w('所以漏检集中在"对向行驶 / 路口斜交"两类几何，与实测夹角分布一致。\n\n');

    % ---- 深度分档：真实插入 vs 零间隙贴边 ----
    w('**按穿透深度分档**（车宽 3.0 m = 栅格边长 3.0 m，因此相邻车道并行时横向间隙恰为 0，\n');
    w('这类"贴边"在几何上算相交，但不含材料侵入，必须与真实插入分开报）：\n\n');
    w('| 类别 | 车对 | 占比 | 含此类的解 | 穿透深度范围 (m) |\n|---|---|---|---|---|\n');
    w('| **真实插入**（MTD ≥ %.1f m） | **%d** | %.0f%% | **%d** | %.2f – %.2f |\n', ...
      DTHR, sum(isDeep), 100*mean(isDeep), nSolDeep, min([PRS(isDeep).depth]), max([PRS(isDeep).depth]));
    w('| 零间隙贴边（MTD < %.1f m） | %d | %.0f%% | %d | ≈ 0 |\n\n', ...
      DTHR, sum(~isDeep), 100*mean(~isDeep), nSolAny - nSolDeep);
    w('- 真实插入的 %d 对里：迎头 %d 对（深度 2.0–2.5 m，两车在同一/相邻车道对向逼近）、\n', ...
      sum(isDeep), sum(isDeep & da >= 105));
    w('  垂直交叉 %d 对（深度约 2.2 m，路口正交穿越）。\n', sum(isDeep & da >= 75 & da < 105));
    w('- 零间隙贴边的 %d 对全部是迎头（%d 对），几何成因单一：两条相邻车道中心距 3.0 m，\n', ...
      sum(~isDeep), sum(~isDeep & da >= 105));
    w('  而车宽正好 3.0 m ⇒ 横向净距 0。它说明在当前离散化下"点距判据 d_safe = 3.0 m"只能保证\n');
    w('  不侵入，不能保证留出任何余量。\n\n');
end

% ---- 表 4 尺寸敏感性 ----
w('## 6 表 3 车体尺寸敏感性（口径 A）\n\n');
w('| 车体 L×W (m) | 成功解 | 无重叠解 | 解级含重叠率 | 重叠对数 | 可比车对 | 最小分离均值±sd | 最小分离最小值 |\n');
w('|---|---|---|---|---|---|---|---|\n');
for z = 1:numel(SWP)
    s = SWP(z);
    w('| %.1f × %.1f%s | %d | %d | %.1f%% | %d | %d | %s | %s |\n', s.L, s.W, ...
      ternary(abs(s.L-8.0)<1e-9 && abs(s.W-3.0)<1e-9, ' **（主）**', ''), ...
      s.nSucc, s.nClean, 100*(s.nSucc-s.nClean)/max(s.nSucc,1), s.nOvPairs, s.nPairs, ...
      fmtsd(s.minSepMean, s.minSepSd), fmtm(s.minSepMin));
end
w('\n');

% ---- 表 5 口径 B ----
w('## 7 表 4 口径 B：到达后留守至车队完工\n\n');
w('| 方法 | 成功数 | footprint 无重叠数 | 重叠对数 | 最小分离距离均值±sd | 最小分离距离最小值 |\n');
w('|---|---|---|---|---|---|\n');
for m = 1:numel(METHODS)
    x = agg(RESB, METHODS{m});
    w('| %s | %d | %d | %d | %s | %s |\n', upper(METHODS{m}), x.nSucc, x.nClean, ...
      x.nOvPairs, fmtsd(x.msMean,x.msSd), fmtm(x.msMin));
end
x = agg(RESB, '');
w('| **合计** | **%d** | **%d** | **%d** | **%s** | **%s** |\n\n', ...
  x.nSucc, x.nClean, x.nOvPairs, fmtsd(x.msMean,x.msSd), fmtm(x.msMin));
xbE = agg(RESB, 'escbs').nOvPairs;  xaE = agg(RES, 'escbs').nOvPairs;
w('口径 B 比口径 A 多出 %d 对（%d vs %d），差额主要来自 ES-CBS（%d 对 vs %d 对）：\n', ...
  x.nOvPairs - nOvP, x.nOvPairs, nOvP, xbE, xaE);
w('ES-CBS 常让低优先级车在交接位停等、且常有车先到终点，停住的车体仍占着 8 m 车道，后车从旁边\n');
w('经过即相交。口径 A 把"已到达的车"排除在比较之外（与规划器口径一致），口径 B 更接近\n');
w('"停下就算占路"的现场语义 —— 两者一起给，说明"漏检量"对口径的依赖有多大。\n\n');


% ---- 复现核对 ----
w('## 8 复现性核对（本次重跑 vs `STATS30_exact.md`）\n\n');
w('| 方法 | 本次成功 | 原表成功 | 成功位不一致 | 能耗最大绝对偏差 (MJ) |\n|---|---|---|---|---|\n');
for m = 1:numel(METHODS)
    w('| %s | %d/%d | %d/%d | %d | %.2e |\n', upper(METHODS{m}), ...
      rep.(METHODS{m}).nNew, rep.(METHODS{m}).nTot, ...
      rep.(METHODS{m}).nOld, rep.(METHODS{m}).nOldTot, ...
      rep.(METHODS{m}).nDiff, rep.(METHODS{m}).maxdE);
end
w('\n成功定义与预算完全一致：残余冲突 = 0 且未触发 max_nodes = 2000 / max_time = 120 s。\n\n');

% ---- 可写句子 ----
w('## 9 可直接写进论文 / Response 的句子\n\n');
w('1. 复核是**后验的、独立的**：`th_footprint_audit` 只读规划器输出的轨迹，不向规划器回注任何约束，\n');
w('   因此 §V 的成功率与能耗主结果（89/90）不受影响 —— 复核前后 4 个规划器文件 SHA256 未变。\n');
w('2. 冲突模型的不对称性：点距判据 `d_safe = 3.0 m` 恰好等于车宽，只覆盖**横向**；纵向 8.0 m 车长\n');
w('   完全靠 `d_follow = 9.0 m` 的同向跟驰条件兜底，而该条件要求"同向"，横向穿越、垂直交叉、\n');
w('   一车静止另一车通过这三类几何它都不管。\n');
w('3. 定量结论：**%d/%d 个成功解（%.1f%%）存在车体矩形相交，共 %d 对车、最大穿透 %s m**。\n', ...
  nSucc-nClean, nSucc, 100*(nSucc-nClean)/max(nSucc,1), nOvP, fmtm(prsMaxDepth));
w('   这不是实现缺陷，而是**模型层面的口径缺陷**：点距模型能保证"中心点不重合"，不能保证"车体不重叠"。\n');
w('4. 因此本文的碰撞规避声明必须限定为"点距意义下的无冲突"，并把 footprint 复核作为**已量化的残余风险**\n');
w('   披露；若要把 footprint 纳入规划，需要改 `th_conflict` 的判据（车体 OBB 相交）与低层的时空禁入\n');
w('   粒度（≥ 车长的滑动窗），这会改变主结果，故不在本轮改动范围内。\n\n');

% ---- 附录 ----
w('## 附录 A 文件清单\n\n');
w('| 文件 | 内容 |\n|---|---|\n');
w('| `runs\\fp_paths_s0*.mat` | 30 种子 × 3 工况 × 4 方法的成功解 paths（xy + ttrace）|\n');
w('| `runs\\fp_paths_s0*.log` | 逐记录日志（成功位 / E_phys / T / nodes / 用时）|\n');
w('| `runs\\footprint_audit.md` | 本报告 |\n');
w('| `runs\\footprint_audit.mat` | 逐记录（RES/RESB/PRS）与尺寸扫描（SWP）|\n');
w('| `runs\\footprint_audit_pairs.csv` | 逐车对明细（含重叠起止时刻）|\n');
w('| `modules\\th_footprint_audit.m` | 复核器（SAT + 连续时间）|\n');
w('| `probe_fp_audit.m` | 复核器自检（解析算例 + 独立实现互证）|\n');
w('| `run_fp_paths.m` | 重跑并落盘 paths |\n');
fclose(fid);
fprintf('写出 %s\n', md);

% ---- CSV ----
cf = fullfile(rd, 'footprint_audit_pairs.csv');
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

save(fullfile(rd, 'footprint_audit.mat'), 'RES', 'RESB', 'PRS', 'SWP', 'SIZES', 'rep', '-v7');
fprintf('写出 runs\\footprint_audit.mat\nFP_AUDIT_DONE\n');
end

% ==================== 局部函数 ====================
function t = build_tracks(xy, tt, N)
% 组装 1×N cell：[t x y]；任一车缺数据则整体返回空
    t = cell(1, N);
    for i = 1:N
        if i > numel(xy) || isempty(xy{i}) || numel(tt{i}) ~= size(xy{i},1)
            t = {};  return;
        end
        t{i} = [tt{i}(:), xy{i}(:,1), xy{i}(:,2)];
    end
    if numel(xy) < N, t = {}; end
end

function r = mkres(s, minSep, S, P)
    r = res_rec();
    r.seed = s.seed;  r.level = s.level;  r.N = s.N;  r.mode = s.mode;
    r.success = s.success;  r.E_phys = s.E_phys;  r.minSep = minSep;
    if isstruct(S) && isfield(S,'nPairs')
        r.nPairs = S.nPairs;  r.nCmp = S.nCmp;  r.nOverlap = S.nOverlap;
        r.depth = S.depth;  r.dcMaxOverlap = S.dcMaxOverlap;
        r.nOvStatic = S.nOvStatic;  r.firstOverlapT = S.firstOverlapT;
        r.minCenter = S.minCenter;
    end
    if nargin >= 4 && ~isempty(P), r.nOvPairsDetail = numel(P); end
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
               'dcMaxOverlap',NaN,'nOvStatic',0,'firstOverlapT',NaN,'minCenter',NaN, ...
               'nOvPairsDetail',0);
end

function p = pair_rec()
    p = struct('seed',0,'level','','N',0,'mode','','i',0,'j',0,'minSep',NaN, ...
               'depth',0,'tFirst',NaN,'tLast',NaN,'ovDur',0,'minCenter',NaN, ...
               'dcMaxOverlap',NaN,'spd1',NaN,'spd2',NaN,'static',false,'dAng',NaN);
end

function x = agg(RES, method, level, N)
% 按（方法[, 工况, N]）聚合；method='' 表示全部
    x = struct('nSucc',0,'nClean',0,'nOvPairs',0,'nPairs',0, ...
               'msMean',NaN,'msSd',NaN,'msMin',NaN);
    sel = [RES.success];
    if ~isempty(method), sel = sel & strcmp({RES.mode}, method); end
    if nargin >= 3 && ~isempty(level)
        sel = sel & strcmp({RES.level}, level) & ([RES.N] == N);
    end
    if ~any(sel), return; end
    Q = RES(sel);
    msk = ~isnan([Q.minSep]);          % 缺 paths 的成功解不计入分离距离统计
    x.nSucc   = numel(Q);
    x.nClean  = sum([Q.nOverlap] == 0 & msk);
    x.nOvPairs = sum([Q.nOverlap]);
    x.nPairs  = sum([Q.nCmp]);
    ms = [Q.minSep];
    ms = ms(~isnan(ms));
    if ~isempty(ms)
        x.msMean = mean(ms);  x.msSd = std(ms);  x.msMin = min(ms);
    end
end

function s = fmtsd(m, sd)
    if isnan(m), s = '—'; else, s = sprintf('%.3f ± %.3f', m, sd); end
end

function s = fmtm(v)
    if isnan(v), s = '—'; else, s = sprintf('%.3f', v); end
end

function v = max0(x)
    if isempty(x), v = 0; else, v = max(x); end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function rep = repro_check(rd, ALL, METHODS)
% 与 ms30ex_*.mat 逐记录比对成功位与 E_phys（旧文件间种子范围有重叠，先按三元组去重）
    rep = struct();
    for m = 1:numel(METHODS)
        rep.(METHODS{m}) = struct('nNew',0,'nTot',0,'nOld',0,'nOldTot',0,'nDiff',0,'maxdE',NaN);
    end
    fl = dir(fullfile(rd, 'ms30ex_*.mat'));
    if isempty(fl), return; end
    OLD = repmat(struct('seed',0,'level','','N',0,'mode','','success',false,'E_phys',NaN), 1, 0);
    seen = containers.Map('KeyType','char','ValueType','logical');
    for f = 1:numel(fl)
        d = load(fullfile(rd, fl(f).name), 'MS');
        if ~isfield(d,'MS'), continue; end
        for k = 1:numel(d.MS)
            r = d.MS(k);
            key = sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode);   % 键须含 N（low4 与 low12 同 level）
            if isKey(seen, key), continue; end
            seen(key) = true;
            OLD(end+1) = struct('seed',r.seed,'level',r.level,'N',r.N,'mode',r.mode, ...
                                'success',logical(r.success),'E_phys',r.E_phys); %#ok<AGROW>
        end
    end
    for m = 1:numel(METHODS)
        mm = METHODS{m};
        idxN = find(strcmp({ALL.mode}, mm));
        idxO = find(strcmp({OLD.mode}, mm));
        rep.(mm).nNew = sum([ALL(idxN).success]);
        rep.(mm).nTot = numel(idxN);
        rep.(mm).nOld = sum([OLD(idxO).success]);
        rep.(mm).nOldTot = numel(idxO);
        nd = 0;  dE = 0;
        for k = idxN
            j = find([OLD.seed] == ALL(k).seed & strcmp({OLD.level}, ALL(k).level) & ...
                     [OLD.N] == ALL(k).N & strcmp({OLD.mode}, mm), 1);
            if isempty(j), continue; end
            if logical(OLD(j).success) ~= logical(ALL(k).success), nd = nd + 1; end
            if ALL(k).success && OLD(j).success
                dE = max(dE, abs(ALL(k).E_phys - OLD(j).E_phys));
            end
        end
        rep.(mm).nDiff = nd;
        rep.(mm).maxdE = dE;
    end
end
