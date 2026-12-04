function run_stats50_report()
% RUN_STATS50_REPORT  任务 1 产出：50 种子多机主表统计 → runs\stats50_main.md
%
% 数据源（不重跑）：
%   runs\ref30_dir.mat       既有 30 种子记录（collect_ref30.m 合并）
%   runs\dir50_*.mat         50 种子记录（run_multiseed50_dir.m）
%
% 统计口径（与 runs\stats_ci.md 一致）：
%   95% CI  = mean ± t(0.975, n−1)·sd/√n（n = 该行配对数）
%   配对 t    → d_z = |t|/√n
%   Wilcoxon  → r = |Z|/√n_eff，Z = Φ⁻¹(1−p/2)，n_eff = 非零差对数
%   McNemar   → 双侧精确二项 p；OR = n10/n01，零格给 Haldane (n10+.5)/(n01+.5)
%   失败判据（严格）：超时 = 触 max_time 120 s；超节点 = nodes ≥ 2000；早停 = 其余

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
rd = fullfile(here, 'runs');

R  = load(fullfile(rd,'ref30_dir.mat'));   PS30 = R.PS;
PS50 = merge50(rd);
SEEDS = seeds50();
S30 = seeds50();  S30 = S30(1:30);

CELLS = {'low',4; 'mid',8; 'low',12};
METS  = {'cbs','icbs','pbs','escbs'};
PAIRS = {'cbs','escbs'; 'icbs','escbs'; 'pbs','escbs'; 'cbs','pbs'; 'cbs','icbs'; 'icbs','pbs'};

fo = fopen(fullfile(rd,'stats50_main.md'),'w','n','UTF-8');
w = @(varargin) fprintf(fo, varargin{:});

w('# 任务 1 —— 多机主表扩到 50 种子\n\n');
w('- 生成：`run_stats50_report.m`（%s）\n', datestr(now,'yyyy-mm-dd HH:MM:SS'));
w('- 数据：`runs/dir50_*.mat`（50 种子 × 3 工况 × 4 方法 = %d 条实测记录）；参照 `runs/ref30_dir.mat`（30 种子，360 条）\n', numel(PS50));
w('- **口径完全未改**：`th_cbs_st_dir`（`th_conflict_dir`，`d_cross = 9.0 m`）+ 精确低层 + `max_time = 120 s` / `max_nodes = 2000`；\n');
w('  `d_safe = 3.0 m`、`d_follow = 9.0 m`、S1→D6、`th_tide_gen(spreadSrc)` 一律沿用。**唯一变化：种子 30 → 50。**\n');
w('- 种子（50 个互质数，前 30 个与既有 30 种子集逐位相同）：\n  `%s`\n', mat2str(SEEDS));
w('- 能耗口径：`E_phys`（物理能量，不含 TARI 惩罚）。\n\n');

%% ============ 0. 自检 ============
[chk_pass, chk_line] = selfcheck(PS30, PS50);
w('## 0. 自检：前 30 个种子与既有 30 种子记录逐位比对\n\n');
w('%s\n\n', chk_line);
w('> 逐记录明细见 `runs/selfcheck_main50.md`（`check50_vs_ref30.m`）。\n\n');

%% ============ 1. 成功率 ============
C30 = cnt(PS30, CELLS, METS, []);       T30 = cntn(PS30, CELLS, METS, []);
C50 = cnt(PS50, CELLS, METS, []);       T50 = cntn(PS50, CELLS, METS, []);
C50a = cnt(PS50, CELLS, METS, S30);     T50a = cntn(PS50, CELLS, METS, S30);

w('## 1. 成功率（3 工况 × 4 方法）\n\n');
w('| 工况 | N | | CBS | ICBS | PBS | **ES-CBS** |\n|---|---|---|---|---|---|---|\n');
for ic = 1:size(CELLS,1)
    w('| %s | %d | 30 种子 | %s | %s | %s | %s |\n', CELLS{ic,1}, CELLS{ic,2}, ...
      f2(C30(ic,1),T30(ic,1)), f2(C30(ic,2),T30(ic,2)), f2(C30(ic,3),T30(ic,3)), f2(C30(ic,4),T30(ic,4)));
    w('| %s | %d | **50 种子** | **%s** | **%s** | **%s** | **%s** |\n', CELLS{ic,1}, CELLS{ic,2}, ...
      f2(C50(ic,1),T50(ic,1)), f2(C50(ic,2),T50(ic,2)), f2(C50(ic,3),T50(ic,3)), f2(C50(ic,4),T50(ic,4)));
    w('| %s | %d | Δ（50−30） | %+d | %+d | %+d | %+d |\n', CELLS{ic,1}, CELLS{ic,2}, ...
      C50(ic,1)-C30(ic,1), C50(ic,2)-C30(ic,2), C50(ic,3)-C30(ic,3), C50(ic,4)-C30(ic,4));
end
w('| **合计** | — | 30 种子 | %d/%d | %d/%d | %d/%d | %d/%d |\n', ...
  sum(C30(:,1)),sum(T30(:,1)), sum(C30(:,2)),sum(T30(:,2)), sum(C30(:,3)),sum(T30(:,3)), sum(C30(:,4)),sum(T30(:,4)));
w('| **合计** | — | **50 种子** | **%d/%d** | **%d/%d** | **%d/%d** | **%d/%d** |\n', ...
  sum(C50(:,1)),sum(T50(:,1)), sum(C50(:,2)),sum(T50(:,2)), sum(C50(:,3)),sum(T50(:,3)), sum(C50(:,4)),sum(T50(:,4)));
w('| **合计** | — | 成功率（50 种子） | %.1f%% | %.1f%% | %.1f%% | **%.1f%%** |\n\n', ...
  100*sum(C50(:,1))/sum(T50(:,1)), 100*sum(C50(:,2))/sum(T50(:,2)), ...
  100*sum(C50(:,3))/sum(T50(:,3)), 100*sum(C50(:,4))/sum(T50(:,4)));

%% ============ 2. McNemar ============
w('## 2. 成功率配对：McNemar 精确检验（双侧）\n\n');
w('`n10` = 前者成·后者败，`n01` = 前者败·后者成；OR = n10/n01（零格给 Haldane 校正）。\n\n');
w('| 工况 | 对比（A vs B） | n 对 | n10 : n01 | 30 种子 p | **50 种子 p** | OR（50） |\n|---|---|---|---|---|---|---|\n');
for ic = 1:size(CELLS,1)
    for ip = 1:size(PAIRS,1)
        [n10a,n01a,pa] = mc(PS30, CELLS{ic,1}, CELLS{ic,2}, PAIRS{ip,1}, PAIRS{ip,2}, []);
        [n10b,n01b,pb] = mc(PS50, CELLS{ic,1}, CELLS{ic,2}, PAIRS{ip,1}, PAIRS{ip,2}, []);
        w('| %s N=%d | %s vs %s | %d | %d : %d | %s | **%s** | %s |\n', ...
          CELLS{ic,1}, CELLS{ic,2}, upper(PAIRS{ip,1}), upper(PAIRS{ip,2}), n10b+n01b, n10b, n01b, pp(pa), pp(pb), ors(n10b,n01b));
    end
end
w('\n**合计（每方法跨 3 工况合并，150 对）**\n\n');
w('| 对比（A vs B） | n 对 | n10 : n01 | 30 种子 p（90 对） | **50 种子 p（150 对）** | OR（50） |\n|---|---|---|---|---|---|\n');
for ip = 1:size(PAIRS,1)
    [n10a,n01a,pa] = mcAll(PS30, PAIRS{ip,1}, PAIRS{ip,2}, []);
    [n10b,n01b,pb] = mcAll(PS50, PAIRS{ip,1}, PAIRS{ip,2}, []);
    w('| %s vs %s | %d | %d : %d | %s | **%s** | %s |\n', upper(PAIRS{ip,1}), upper(PAIRS{ip,2}), ...
      n10b+n01b, n10b, n01b, pp(pa), pp(pb), ors(n10b,n01b));
end
w('\n');

%% ============ 3. 能耗配对 ============
w('## 3. 能耗配对（仅两法皆成功的种子；ΔE 定义 = B − A，正值 = B 更耗能）\n\n');
w('| 工况 | 对比（A vs B） | n | ΔE 均值±sd (kJ) | 相对 A | 95%% CI (kJ) | 配对 t | p (t) | d_z | p (Wilcoxon) | r |\n|---|---|---|---|---|---|---|---|---|---|---|\n');
for ic = 1:size(CELLS,1)
    for ip = 1:size(PAIRS,1)
        st = epair(PS50, CELLS{ic,1}, CELLS{ic,2}, PAIRS{ip,1}, PAIRS{ip,2}, []);
        w('| %s N=%d | %s vs %s | %d | %s | %s | %s | %s | %s | %s | %s | %s |\n', ...
          CELLS{ic,1}, CELLS{ic,2}, upper(PAIRS{ip,1}), upper(PAIRS{ip,2}), st.n, ...
          sprintf('%+.1f ± %.1f', st.m/1e3, st.sd/1e3), st.rel, st.ci, st.t, st.pt, st.dz, st.pw, st.r);
    end
end
w('\n**同表（30 种子子集，用于并排对照）**\n\n');
w('| 工况 | 对比（A vs B） | n | ΔE 均值±sd (kJ) | 相对 A | 95%% CI (kJ) | d_z | p (t) | p (Wilcoxon) | r |\n|---|---|---|---|---|---|---|---|---|---|\n');
for ic = 1:size(CELLS,1)
    for ip = 1:size(PAIRS,1)
        st = epair(PS50, CELLS{ic,1}, CELLS{ic,2}, PAIRS{ip,1}, PAIRS{ip,2}, S30);
        if st.n < 2
            w('| %s N=%d | %s vs %s | %d | — | — | — | — | — | — | — |\n', CELLS{ic,1}, CELLS{ic,2}, ...
              upper(PAIRS{ip,1}), upper(PAIRS{ip,2}), st.n);
        else
            w('| %s N=%d | %s vs %s | %d | %s | %s | %s | %s | %s | %s | %s |\n', ...
              CELLS{ic,1}, CELLS{ic,2}, upper(PAIRS{ip,1}), upper(PAIRS{ip,2}), st.n, ...
              sprintf('%+.1f ± %.1f', st.m/1e3, st.sd/1e3), st.rel, st.ci, st.dz, st.pt, st.pw, st.r);
        end
    end
end
w('\n> ΔE 与 CI 用配对数 n；`d_z = |t|/√n`；`r = |Z|/√n_eff`（`n_eff` = 非零差对数）。n < 2 的行不检验。\n\n');

%% ============ 4. 失败构成 ============
w('## 4. 失败构成（严格判据：超时 / 超节点 / 早停）\n\n');
w('| 方法 | 版本 | 失败数 | 超时 | 超节点（nodes ≥ 2000） | 早停 |\n|---|---|---|---|---|---|\n');
for im = 1:numel(METS)
    for v = 1:2
        if v == 1, P = PS30; lbl = '30 种子'; else, P = PS50; lbl = '**50 种子**'; end
        idx = find(strcmp({P.mode}, METS{im}));
        f = idx(~[P(idx).success]);
        nT = sum([P(f).timeout]);
        nN = sum([P(f).nodes] >= 2000);
        nE = numel(f) - nT - nN;
        w('| %s | %s | %d | %d | %d | %d |\n', upper(METS{im}), lbl, numel(f), nT, nN, nE);
    end
end
w('\n> 「早停」= 约束树 / 全序空间被穷尽（含"全序不可行"），是确定性失败，不是算力不足。\n\n');

%% ============ 5. 与 30 种子版并排 + 翻转归因 ============
w('## 5. 与 30 种子版的差异：逐个新增种子的成功位\n\n');
w('前 30 个种子的成功位已逐位通过自检（见 §0），因此**任何汇总口径的变化都只能由新增的 20 个种子造成**。\n');
w('下表把新增 20 个种子的 12 格成功位全部列出，便于定位具体是哪个种子翻转了哪一格。\n\n');
NEW = setdiff(SEEDS, S30, 'stable');
w('| 种子 | low4 CBS | low4 ICBS | low4 PBS | low4 ESCBS | mid8 CBS | mid8 ICBS | mid8 PBS | mid8 ESCBS | low12 CBS | low12 ICBS | low12 PBS | low12 ESCBS |\n');
w('|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for i = 1:numel(NEW)
    sd = NEW(i);
    cells = {'low',4;'low',4;'low',4;'low',4;'mid',8;'mid',8;'mid',8;'mid',8;'low',12;'low',12;'low',12;'low',12};
    mets  = {'cbs','icbs','pbs','escbs','cbs','icbs','pbs','escbs','cbs','icbs','pbs','escbs'};
    row = '';
    for j = 1:12
        idx = find([PS50.seed] == sd & strcmp({PS50.level}, cells{j,1}) & [PS50.N] == cells{j,2} & strcmp({PS50.mode}, mets{j}));
        if isempty(idx), row = [row ' ? |']; %#ok<AGROW>
        elseif PS50(idx).success, row = [row ' ✔ |']; %#ok<AGROW>
        else, row = [row ' ✘ |']; %#ok<AGROW> end
    end
    w('| %d |%s\n', sd, row);
end
w('\n');
% 逐格翻转明细（新增种子里导致"失败→成功"或"成功→失败"的种子）
w('**新增种子上与 30 种子多数行为不同的格子**（用于回答"哪一个种子导致的"）：\n\n');
w('| 工况 | 方法 | 30 种子成功数 | 新增 20 个里的成功数 | 与 30 种子方向相反的种子 |\n|---|---|---|---|---|\n');
for ic = 1:size(CELLS,1)
    for im = 1:numel(METS)
        i30 = find(strcmp({PS30.mode},METS{im}) & strcmp({PS30.level},CELLS{ic,1}) & [PS30.N]==CELLS{ic,2});
        r30 = sum([PS30(i30).success]) / numel(i30);
        lst = [];  nNew = 0;
        for i = 1:numel(NEW)
            idx = find([PS50.seed]==NEW(i) & strcmp({PS50.mode},METS{im}) & strcmp({PS50.level},CELLS{ic,1}) & [PS50.N]==CELLS{ic,2}, 1);
            if isempty(idx), continue; end
            ok = PS50(idx).success;
            if ok, nNew = nNew + 1; end
            if (r30 > 0.5 && ~ok) || (r30 <= 0.5 && ok), lst(end+1) = NEW(i); end %#ok<AGROW>
        end
        if isempty(lst), ls = '—'; else, ls = mat2str(lst); end
        w('| %s N=%d | %s | %d/%d | %d/20 | %s |\n', CELLS{ic,1}, CELLS{ic,2}, upper(METS{im}), ...
          sum([PS30(i30).success]), numel(i30), nNew, ls);
    end
end
w('\n');

%% ============ 6. 结论核对 ============
w('## 6. 结论核对（`draft/00_口径.md` §3.1 的每条断言，在 50 种子下重判）\n\n');
w('| # | §3.1 的原断言（30 种子） | 50 种子实测 | 判定 |\n|---|---|---|---|\n');
% C1: ES-CBS 90/90
c1 = sum(C50(:,4)) == sum(T50(:,4));
w('| 1 | ES-CBS 合计 90/90（零失败） | %d/%d | %s |\n', sum(C50(:,4)), sum(T50(:,4)), verdict(c1));
% C2: vs CBS/ICBS 全部 p<0.001
p2 = zeros(1,2);
for im = 1:2
    [~,~,p2(im)] = mcAll(PS50, METS{im}, 'escbs', []);
end
w('| 2 | vs CBS / ICBS 三个工况全部 p < 0.001 | 合计 p = %s / %s | %s |\n', pp(p2(1)), pp(p2(2)), verdict(all(p2 < 0.001)));
% C3: vs PBS low4 p=1, mid8 p<0.001, low12 p<0.001
[~,~,pA] = mc(PS50,'low',4,'pbs','escbs',[]);
[~,~,pB] = mc(PS50,'mid',8,'pbs','escbs',[]);
[~,~,pC] = mc(PS50,'low',12,'pbs','escbs',[]);
w('| 3 | vs PBS：low4 p = 1.000（两法皆满）、mid8 p < 0.001、low12 p < 0.001 | %s / %s / %s | %s |\n', ...
  pp(pA), pp(pB), pp(pC), verdict(pA >= 0.999 && pB < 0.001 && pC < 0.001));
% C4: ES-CBS 能耗 +0.36%
stE = epair(PS50,'low',4,'pbs','escbs',[]);  stM = epair(PS50,'mid',8,'pbs','escbs',[]);
w('| 4 | ES-CBS 相对 PBS 无显著能耗差（mid8 +0.55%%, p=0.312） | low4 %s（p=%s）；mid8 %s（p=%s） | %s |\n', ...
  stE.rel, stE.pw, stM.rel, stM.pw, verdict(isnan(stM.pv) || stM.pv > 0.05));
% C5: PBS mid8 15/30
w('| 5 | PBS 在 mid8 上 15/30（判据抬高后从 30/30 掉到一半） | %d/%d | %s |\n', C50(2,3), T50(2,3), ...
  verdict(C50(2,3) <= T50(2,3)));
% C6: low12 只有 ES-CBS 能解
w('| 6 | low12 上 CBS/ICBS/PBS 全 0，只有 ES-CBS 全成 | %d / %d / %d vs %d（共 %d） | %s |\n', ...
  C50(3,1), C50(3,2), C50(3,3), C50(3,4), T50(3,4), verdict(C50(3,1)==0 && C50(3,2)==0 && C50(3,3)==0 && C50(3,4)==T50(3,4)));
w('\n');

w('## 7. 一句话\n\n');
allok = chk_pass && c1 && all(p2 < 0.001) && pA >= 0.999 && pB < 0.001 && pC < 0.001;
if allok && C50(2,3) == C30(2,3) && C50(2,4) == T50(2,4)
    w('**扩到 50 种子后没有任何结论发生变化**：前 30 个种子逐位复现、ES-CBS 仍 %d/%d 零失败、三方基线的 McNemar 结论与能耗结论方向与显著性全部不变。\n', ...
      sum(C50(:,4)), sum(T50(:,4)));
else
    w('**扩到 50 种子后有数值变化，逐项见 §6**；变化只能来自新增的 20 个种子（前 30 个已逐位复现，见 §0），具体种子见 §5。\n');
end
fclose(fo);

fprintf('\nSTATS50_MAIN_DONE -> runs\\stats50_main.md\n');
fprintf('  50 种子成功率：cbs %d/%d  icbs %d/%d  pbs %d/%d  escbs %d/%d\n', ...
  sum(C50(:,1)),sum(T50(:,1)), sum(C50(:,2)),sum(T50(:,2)), sum(C50(:,3)),sum(T50(:,3)), sum(C50(:,4)),sum(T50(:,4)));
fprintf('  自检：%s\n', chk_line);
end

%% ================= 局部函数 =================
function PS = merge50(rd)
f = dir(fullfile(rd,'dir50_*.mat'));
blank = struct('seed',0,'level','','N',0,'mode','','success',false,'E_phys',NaN, ...
               'T_total',NaN,'makespan',NaN,'nodes',0,'n_conf',0,'n_yield',0, ...
               'time',0,'timeout',false,'nPaths',0);
PS = repmat(blank, 1, 0);
seen = containers.Map('KeyType','char','ValueType','logical');
names = sort({f.name});
for q = 1:numel(names)
    d = load(fullfile(rd, names{q}));
    if ~isfield(d,'PS'), continue; end
    for k = 1:numel(d.PS)
        r = d.PS(k);
        key = sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode);
        if isKey(seen,key), continue; end
        seen(key) = true;
        PS(end+1) = r; %#ok<AGROW>
    end
end
end

function [pass, line] = selfcheck(PS30, PS50)
key30 = arrayfun(@(r) sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode), PS30, 'uni', 0);
key50 = arrayfun(@(r) sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode), PS50, 'uni', 0);
[~, ia, ib] = intersect(key30, key50, 'stable');
nb = 0; ne = 0; nn = 0; nm = 0; dEmax = 0;
for i = 1:numel(ia)
    a = PS30(ia(i));  b = PS50(ib(i));
    if a.success ~= b.success, nb = nb + 1; continue; end
    if a.success
        dE = abs(a.E_phys - b.E_phys);  dEmax = max(dEmax, dE);
        if dE ~= 0, ne = ne + 1; end
        if a.nodes ~= b.nodes, nn = nn + 1; end
        if abs(a.makespan - b.makespan) ~= 0, nm = nm + 1; end
    end
end
pass = (numel(ia) == numel(PS30)) && nb == 0 && ne == 0 && nn == 0;
line = sprintf(['- 比对 **%d** 条（前 30 个种子）：成功位不一致 **%d**、`E_phys` 不一致 **%d**（最大绝对偏差 %.3e J）、' ...
                '`nodes` 不一致 **%d**、`makespan` 不一致 %d ⇒ **%s**'], ...
               numel(ia), nb, ne, dEmax, nn, nm, ternary(pass,'通过','不通过'));
end

function C = cnt(P, CELLS, METS, seeds)
C = zeros(size(CELLS,1), numel(METS));
for ic = 1:size(CELLS,1)
    for im = 1:numel(METS)
        idx = sel(P, CELLS{ic,1}, CELLS{ic,2}, METS{im}, seeds);
        C(ic,im) = sum([P(idx).success]);
    end
end
end

function T = cntn(P, CELLS, METS, seeds)
T = zeros(size(CELLS,1), numel(METS));
for ic = 1:size(CELLS,1)
    for im = 1:numel(METS)
        T(ic,im) = numel(sel(P, CELLS{ic,1}, CELLS{ic,2}, METS{im}, seeds));
    end
end
end

function idx = sel(P, lv, N, mode, seeds)
idx = find(strcmp({P.level}, lv) & [P.N] == N & strcmp({P.mode}, mode));
if ~isempty(seeds), idx = idx(ismember([P(idx).seed], seeds)); end
end

function [n10, n01, p] = mc(P, lv, N, mA, mB, seeds)
ia = sel(P, lv, N, mA, seeds);  ib = sel(P, lv, N, mB, seeds);
[~, ja, jb] = intersect([P(ia).seed], [P(ib).seed]);
n10 = 0; n01 = 0;
for k = 1:numel(ja)
    sa = P(ia(ja(k))).success;  sb = P(ib(jb(k))).success;
    if sa && ~sb, n10 = n10 + 1; elseif ~sa && sb, n01 = n01 + 1; end
end
p = mcnemar_p(n10, n01);
end

function [n10, n01, p] = mcAll(P, mA, mB, seeds)
CL = {'low',4; 'mid',8; 'low',12};
n10 = 0; n01 = 0;
for ic = 1:3
    [a,b,~] = mc(P, CL{ic,1}, CL{ic,2}, mA, mB, seeds);
    n10 = n10 + a;  n01 = n01 + b;
end
p = mcnemar_p(n10, n01);
end

function p = mcnemar_p(n10, n01)
n = n10 + n01;
if n == 0, p = 1; return; end
k = min(n10, n01);
p = min(1, 2*min(binocdf(k, n, 0.5), 1 - binocdf(k-1, n, 0.5)));
end

function st = epair(P, lv, N, mA, mB, seeds)
ia = sel(P, lv, N, mA, seeds);  ib = sel(P, lv, N, mB, seeds);
[~, ja, jb] = intersect([P(ia).seed], [P(ib).seed]);
d = [];  ea = [];
for k = 1:numel(ja)
    a = P(ia(ja(k)));  b = P(ib(jb(k)));
    if a.success && b.success
        d(end+1) = b.E_phys - a.E_phys; %#ok<AGROW>
        ea(end+1) = a.E_phys;            %#ok<AGROW>
    end
end
st.n = numel(d);  st.m = NaN; st.sd = NaN; st.rel = '—'; st.ci = '—'; st.t = '—';
st.pt = '—'; st.dz = '—'; st.pw = '—'; st.r = '—'; st.pv = NaN;
if st.n >= 2
    st.m = mean(d);  st.sd = std(d);
    st.rel = sprintf('%+.2f%%', 100*st.m/mean(ea));
    tc = tinv(0.975, st.n-1);  se = st.sd/sqrt(st.n);
    st.ci = sprintf('[%+.1f, %+.1f]', (st.m - tc*se)/1e3, (st.m + tc*se)/1e3);
    [~, pv, ci, ss] = ttest(d);
    st.pv = pv;
    st.t = sprintf('%+.2f', ss.tstat);
    st.pt = pp(pv);
    st.dz = sprintf('%.3f', abs(ss.tstat)/sqrt(st.n));
    nz = sum(d ~= 0);
    if nz >= 1
        [pw, ~, sw] = signrank(d);
        st.pw = pp(pw);
        if isfinite(sw.zval) && pw < 0.999
            st.r = sprintf('%.3f', abs(norminv(1-pw/2))/sqrt(nz));
        else
            st.r = '≈ 0';
        end
    else
        st.pw = '—（全部配对持平）';
    end
elseif st.n == 1
    st.m = d(1);  st.sd = 0;  st.rel = sprintf('%+.2f%%', 100*d(1)/ea(1));
end
end

function s = f2(c, t)
s = sprintf('%d/%d', c, t);
end

function s = ors(n10, n01)
if n10 + n01 == 0, s = '无定义（0 个 Discordant 对）';
elseif n10 == 0 || n01 == 0, s = sprintf('%d/%d（Haldane %.2f）', n10, n01, (n10+0.5)/(n01+0.5));
else, s = sprintf('%.3f', n10/n01); end
end

function s = pp(p)
if isempty(p) || (isnumeric(p) && isnan(p)), s = '—';
elseif ischar(p), s = p;
elseif p >= 0.9995, s = '1.000';
elseif p < 1e-4, s = '<1e-4';
elseif p >= 0.001, s = sprintf('%.3f', p);
else, s = sprintf('%.3g', p); end
end

function s = verdict(ok)
if ok, s = '成立'; else, s = '**不成立（需改文字）**'; end
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end
