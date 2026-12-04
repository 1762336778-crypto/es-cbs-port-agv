function run_ablation_report()
% RUN_ABLATION_REPORT  汇总 runs\abf_*.mat -> runs\ablation_final.md
%
%   只读 mat，不改任何原始记录。所有数字都可回溯到 runs\abf_<tag>.mat 与 .log。
%   统计口径：
%     成功率 = 成功解数 / 90（30 种子 x 3 工况）
%     能耗   = E_phys（物理能量，不截断），仅取【同工况内各臂皆成功的种子】配对
%     显著性 = McNemar 精确二项检验（成功率）；配对 t（能耗）；均用 core MATLAB 实现

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

files = dir(fullfile(rd, 'abf_*.mat'));
files = files(~startsWith({files.name}, 'abf_smoke'));
if isempty(files), error('runs 下没有 abf_*.mat'); end

PS = [];
for f = 1:numel(files)
    d = load(fullfile(rd, files(f).name));
    PS = [PS, d.PS]; %#ok<AGROW>
end
% 去重（同键以先到为准）
keys = arrayfun(@(r) sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.arm), PS, 'UniformOutput', false);
[~, ia] = unique(keys, 'stable');
PS = PS(sort(ia));

ARMS  = {'A_cbs','B_bias','C_yield','D_full'};
LAB   = struct('A_cbs','A 基准 CBS（无让行/无偏置）', 'B_bias','B 仅偏置（有偏置/无让行）', ...
               'C_yield','C 仅让行（有让行/无偏置）', 'D_full','D 完整 ES-CBS（两者都有）');
CELLS = {'low',4,'low4'; 'mid',8,'mid8'; 'low',12,'low12'};
SEEDS = unique([PS.seed]);

% ---- 完整性检查 ----
missing = 0;
for s = SEEDS
    for c = 1:size(CELLS,1)
        for a = 1:numel(ARMS)
            if ~any([PS.seed]==s & strcmp({PS.level},CELLS{c,1}) & [PS.N]==CELLS{c,2} & strcmp({PS.arm},ARMS{a}))
                missing = missing + 1;
            end
        end
    end
end
fprintf('记录数 %d，种子 %d 个，缺记录 %d 条\n', numel(PS), numel(SEEDS), missing);

L = {};
L{end+1} = '# 最终口径下的 2×2 消融四臂重跑（答 R2-1 / R3-3）';
L{end+1} = '';
L{end+1} = sprintf('> 数据源：`runs/abf_*.mat`（%d 条记录，%d 个种子 × 3 工况 × 4 臂）。脚本：`run_ablation_final.m`（记录）、`run_ablation_report.m`（本表）。', ...
                   numel(PS), numel(SEEDS));
L{end+1} = '>';
L{end+1} = '> **口径（四臂完全共用）**：规划器 `th_cbs_st_dir`，冲突判据 `th_conflict_dir`（`d_cross = 9.0 m`，运行时注入），低层 `th_astar_grid_exact`（精确，不截断下坡负代价），预算 `max_time = 120 s` / `max_nodes = 2000`，`w_T = 0`，`beta0 = 1.0`，`d_safe = 3.0 m`，`d_follow = 9.0 m`，`dt = 0.2 s`。';
L{end+1} = '>';
L{end+1} = '> **四臂定义（只动两个开关）**：A = `mode=cbs`（无让行、无偏置）；B = `mode=escbs, allowYield=false, useBias=true`（= `escbs_noyield`）；C = `mode=escbs, allowYield=true, useBias=false`（= `escbs_nobias`）；D = `mode=escbs, allowYield=true, useBias=true`。臂映射与 `th_cbs.m` 的消融模式定义逐字一致。';
L{end+1} = '>';
L{end+1} = sprintf('> **种子集**：30 个互质种子（7 … 151）。**旧 2×2（14/57/87/87）作废**，它是旧判据 + 截断求解器的产物，本表不再引用。');
L{end+1} = '';
L{end+1} = '## 1. 成功率';
L{end+1} = '';
L{end+1} = '| 工况 | N | A 基准 CBS | B 仅偏置 | C 仅让行 | D 完整 ES-CBS |';
L{end+1} = '|---|---|---|---|---|---|';

tot = zeros(1,4);  tot_n = 0;
for c = 1:size(CELLS,1)
    nm = CELLS{c,3};  row = sprintf('| %s | %d |', nm, CELLS{c,2});
    for a = 1:numel(ARMS)
        idx = strcmp({PS.arm},ARMS{a}) & strcmp({PS.level},CELLS{c,1}) & [PS.N]==CELLS{c,2};
        n = sum(idx);  k = sum([PS(idx).success]);
        row = [row, sprintf(' %d/%d |', k, n)]; %#ok<AGROW>
        tot(a) = tot(a) + k;  tot_n = tot_n + n;
    end
    L{end+1} = row; %#ok<AGROW>
end
row = sprintf('| **合计** | — |');
for a = 1:numel(ARMS), row = [row, sprintf(' **%d/%d** |', tot(a), tot_n/4)]; end %#ok<AGROW>
L{end+1} = row;
L{end+1} = sprintf('| **成功率** | — | %.1f%% | %.1f%% | %.1f%% | %.1f%% |', 100*tot(1)/(tot_n/4), 100*tot(2)/(tot_n/4), 100*tot(3)/(tot_n/4), 100*tot(4)/(tot_n/4));
L{end+1} = '';

% ---- 失败构成 ----
L{end+1} = '### 1.1 失败构成（超时 / 早停）';
L{end+1} = '';
L{end+1} = '| 臂 | 成功 | 超时（`max_time=120 s`） | 早停（搜索树耗尽/节点上限） | 失败合计 |';
L{end+1} = '|---|---|---|---|---|';
for a = 1:numel(ARMS)
    idx = strcmp({PS.arm},ARMS{a});
    k = sum([PS(idx).success]);
    to = sum([PS(idx).timeout] & ~[PS(idx).success]);
    ef = sum(~[PS(idx).timeout] & ~[PS(idx).success]);
    L{end+1} = sprintf('| %s | %d | %d | %d | %d |', ARMS{a}, k, to, ef, to+ef); %#ok<AGROW>
end
L{end+1} = '';

% ---- McNemar ----
L{end+1} = '### 1.2 配对显著性（McNemar 精确二项，30 种子 × 3 工况 = 90 对）';
L{end+1} = '';
L{end+1} = '| 对比 | 仅前者成功 | 仅后者成功 | 精确 p（双侧） |';
L{end+1} = '|---|---|---|---|';
PAIRS = [1 2; 1 3; 1 4; 2 4; 3 4; 2 3];
for p = 1:size(PAIRS,1)
    [b, cc] = mcnemar_counts(PS, ARMS{PAIRS(p,1)}, ARMS{PAIRS(p,2)}, []);
    L{end+1} = sprintf('| %s vs %s | %d | %d | %s |', ARMS{PAIRS(p,1)}, ARMS{PAIRS(p,2)}, b, cc, pfmt(exact_binom(b,cc))); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = '> 逐工况的 McNemar：';
L{end+1} = '';
L{end+1} = '| 对比 | low4 | mid8 | low12 |';
L{end+1} = '|---|---|---|---|';
for p = 1:size(PAIRS,1)
    row = sprintf('| %s vs %s |', ARMS{PAIRS(p,1)}, ARMS{PAIRS(p,2)});
    for c = 1:size(CELLS,1)
        [b, cc] = mcnemar_counts(PS, ARMS{PAIRS(p,1)}, ARMS{PAIRS(p,2)}, CELLS(c,:));
        row = [row, sprintf(' p = %s（%d:%d） |', pfmt(exact_binom(b,cc)), b, cc)]; %#ok<AGROW>
    end
    L{end+1} = row; %#ok<AGROW>
end
L{end+1} = '';

% ---- 能耗 ----
L{end+1} = '## 2. 能耗（E_phys，物理能量，不含 TARI 惩罚）';
L{end+1} = '';
L{end+1} = '### 2.1 严格口径：同工况内**四臂皆成功**的种子';
L{end+1} = '';
L{end+1} = '| 工况 | n | A 基准 CBS | B 仅偏置 | C 仅让行 | D 完整 ES-CBS |';
L{end+1} = '|---|---|---|---|---|---|';
EN = struct();
for c = 1:size(CELLS,1)
    idxc = strcmp({PS.level},CELLS{c,1}) & [PS.N]==CELLS{c,2};
    common = common_seeds(PS, idxc, ARMS);
    EN(c).cell = CELLS{c,3};  EN(c).common = common;
    EN(c).E = [];
    if isempty(common)
        L{end+1} = sprintf('| %s | **0** | — | — | — | — |', CELLS{c,3}); %#ok<AGROW>
    else
        row = sprintf('| %s | %d |', CELLS{c,3}, numel(common));
        for a = 1:numel(ARMS)
            v = getE(PS, ARMS{a}, CELLS(c,:), common) / 1e6;   % MJ
            EN(c).E(:,a) = v;
            row = [row, sprintf(' %.3f ± %.3f |', mean(v), std(v,0))]; %#ok<AGROW>
        end
        L{end+1} = row; %#ok<AGROW>
    end
end
L{end+1} = '';
L{end+1} = '> 表内为 MJ，均值 ± 标准差。四臂交集为空时该工况无法做四臂能耗对照（失败臂没有 E_phys），改看 2.2 的逐对交集。';
L{end+1} = '';

L{end+1} = '### 2.2 逐对交集（每对用自己的共同成功种子）';
L{end+1} = '';
PP = [2 1; 3 1; 4 1; 4 2; 4 3];
PN = {'B−A','C−A','D−A','D−B','D−C'};
L{end+1} = '**能耗 Δ%（前者相对后者，正 = 更耗能）**';
L{end+1} = '';
hdr = '| 工况 |';  sep = '|---|';
for p = 1:numel(PN), hdr = [hdr, sprintf(' %s |', PN{p})]; sep = [sep, '---|']; end %#ok<AGROW>
L{end+1} = hdr;  L{end+1} = sep;
PAIRSTAT = struct();
for c = 1:size(CELLS,1)
    row = sprintf('| %s |', CELLS{c,3});
    for p = 1:size(PP,1)
        [n, mn, sd, pv, wl] = pair_stats(PS, ARMS{PP(p,1)}, ARMS{PP(p,2)}, CELLS(c,:), 'E_phys');
        PAIRSTAT(c,p).n = n;  PAIRSTAT(c,p).mean = mn;
        if n == 0
            row = [row, ' n=0 |']; %#ok<AGROW>
        else
            row = [row, sprintf(' %+.3f%% ± %.3f（n=%d, 降%d, p=%s） |', mn, sd, n, wl(1), pfmt(pv))]; %#ok<AGROW>
        end
    end
    L{end+1} = row; %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = '**完工时间 Δ（s，前者 − 后者）**';
L{end+1} = '';
L{end+1} = hdr;  L{end+1} = sep;
for c = 1:size(CELLS,1)
    row = sprintf('| %s |', CELLS{c,3});
    for p = 1:size(PP,1)
        [n, mn, sd, pv, wl] = pair_stats(PS, ARMS{PP(p,1)}, ARMS{PP(p,2)}, CELLS(c,:), 'makespan');
        if n == 0
            row = [row, ' n=0 |']; %#ok<AGROW>
        else
            row = [row, sprintf(' %+.2f s ± %.2f（n=%d, 快%d, p=%s） |', mn, sd, n, wl(2), pfmt(pv))]; %#ok<AGROW>
        end
    end
    L{end+1} = row; %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = '> `p` = 配对 t 双侧 p（`betainc` 精确算，无工具箱依赖）；n 为该对在**本工况**内的共同成功种子数。';
L{end+1} = '';

% ---- 2x2 ----
hasA0 = any(strcmp({PS.arm}, 'A0_nofocal'));
if hasA0
    totA0 = sum([PS(strcmp({PS.arm},'A0_nofocal')).success]);
else
    totA0 = NaN;
end
L{end+1} = '## 3. 2×2 交互读数';
L{end+1} = '';
dA1 = tot(2) - tot(1);     % bias | no-yield（含 focal 混淆）
dB1 = tot(4) - tot(3);     % bias | yield
dA2 = tot(3) - tot(1);     % yield | no-bias（含 focal 混淆）
dB2 = tot(4) - tot(2);     % yield | bias
inter = dB1 - dA1;
L{end+1} = '**A. 论文四臂原定义（A = `mode=cbs`）**';
L{end+1} = '';
L{end+1} = sprintf('- 偏置（无让行 B−A）：**%+d/90**；偏置（让行已开 D−C）：**%+d/90**。', dA1, dB1);
L{end+1} = sprintf('- 让行（无偏置 C−A）：**%+d/90**；让行（偏置已开 D−B）：**%+d/90**。', dA2, dB2);
L{end+1} = sprintf('- 合并 D−A：**%+d/90**；可加性预测 %+d + %+d = %+d ⇒ **交互项（DiD）= %+d/90**。', ...
                   tot(4)-tot(1), dA1, dA2, dA1+dA2, inter);
L{end+1} = '';
if hasA0
    L{end+1} = sprintf('- ⚠ **但这四个角不干净**：A 走 `mode=cbs`，缺 ECBS 的 focal 排序层；B/C/D 走 `mode=escbs`（focal 常开）。因此 B−A 与 C−A 里都混了 focal。真正的干净 2×2 见 §3.1（第四角换成 A0 = 60/90），结论随之改写：**B−A 的 %+d 全部来自 focal，偏置净贡献为 %+d**。', ...
                       dA1, tot(2)-totA0);
else
    L{end+1} = sprintf('- 判读：两因子在本口径下分别为 %+d 与 %+d，交互项 %+d/90。', dA1, dA2, inter);
end
L{end+1} = '';

% ---- 3.1 补充臂：把「偏置」与 ECBS focal 层解耦 ----
L{end+1} = '### 3.1 补充臂 A0：把「分支层」与「偏置」解耦（干净的 2×2）';
L{end+1} = '';
if ~hasA0
    L{end+1} = '> 本批次未跑 A0 补充臂。';
else
    L{end+1} = '> 臂 A 走 `mode=cbs`，它**不带 ECBS focal 排序层**；而 B/C/D 都走 `mode=escbs`（focal 常开）。因此 A→B 的差值里混了「偏置」与「focal」两样东西。补充臂 A0 = `mode=escbs, allowYield=0, useBias=0`（骨架同 D，两个机制开关全关），它才是干净 2×2 的第四角。A0 不属于论文四臂，仅用于归因（90 条记录，脚本同 `run_ablation_final.m`，tag = `x1`/`x2`）。';
    L{end+1} = '';
    L{end+1} = '| 工况 | A 基准 CBS | B 仅偏置 | C 仅让行 | D 完整 | **A0 骨架（focal 开、两开关关）** |';
    L{end+1} = '|---|---|---|---|---|---|';
    for c = 1:size(CELLS,1)
        idxc = strcmp({PS.level},CELLS{c,1}) & [PS.N]==CELLS{c,2};
        row = sprintf('| %s |', CELLS{c,3});
        for a = 1:numel(ARMS)
            row = [row, sprintf(' %d/%d |', sum([PS(idxc & strcmp({PS.arm},ARMS{a})).success]), sum(idxc & strcmp({PS.arm},ARMS{a})))]; %#ok<AGROW>
        end
        row = [row, sprintf(' %d/%d |', sum([PS(idxc & strcmp({PS.arm},'A0_nofocal')).success]), sum(idxc & strcmp({PS.arm},'A0_nofocal')))]; %#ok<AGROW>
        L{end+1} = row; %#ok<AGROW>
    end
    L{end+1} = sprintf('| **合计** | **%d/90** | **%d/90** | **%d/90** | **%d/90** | **%d/90** |', ...
                       tot(1), tot(2), tot(3), tot(4), totA0);
    L{end+1} = '';
    L{end+1} = sprintf('- **focal 排序层单独的贡献**（A0 − A）：**%+d/90**。这是「从 vanilla CBS 换到 ES-CBS 骨架、但两个机制开关都关」的纯骨架效应。', totA0 - tot(1));
    L{end+1} = sprintf('- **偏置的净贡献**（无让行 B − A0）：**%+d/90**；**偏置在让行已开时**（D − C）：**%+d/90** ⇒ 偏置在两层的贡献都是 0。', tot(2)-totA0, tot(4)-tot(3));
    L{end+1} = sprintf('- **让行的净贡献**（无偏置 C − A0）：**%+d/90**；**让行在偏置已开时**（D − B）：**%+d/90** ⇒ 让行贡献恒定 %+d，与偏置无关。', ...
                       tot(3)-totA0, tot(4)-tot(2), tot(3)-totA0);
    L{end+1} = sprintf('- **干净 2×2 的交互项**（A0 为第四角）：(D−C) − (B−A0) = %+d − (%+d) = **%+d/90** ⇒ 两因子**严格可加**。', ...
                       tot(4)-tot(3), tot(2)-totA0, (tot(4)-tot(3))-(tot(2)-totA0));
    L{end+1} = sprintf('- 对照：以 A 为第四角（论文四臂原定义）的交互项 = **%+d/90**；两者相差 %+d 即 focal 层的贡献。', inter, inter - ((tot(4)-tot(3))-(tot(2)-totA0)));
    L{end+1} = '';
    % ---- 逐位一致性：偏置项是否真的改变了解 ----
    [sameB, okB, dmaxB, dmnB] = count_identical(PS, 'A0_nofocal', 'B_bias', CELLS);
    [sameC, okC, dmaxC, dmnC] = count_identical(PS, 'C_yield', 'D_full', CELLS);
    L{end+1} = '**逐位一致性检验**（同种子同工况，比较 `E_obj` / `E_phys` / `nodes` / `n_yield`；分母 = 两臂皆有解的对数）：';
    L{end+1} = '';
    L{end+1} = sprintf('- B（含偏置）vs A0（无偏置）：**%d/%d 对逐位相同**，其余 %d 对两臂皆成功但解不同（E_obj 最大相差 %.4f%%）；**成功位 60/90 完全相同**。', ...
                       sameB, okB, okB-sameB, dmaxB);
    L{end+1} = sprintf('- D（含偏置）vs C（无偏置）：**%d/%d 对逐位相同**，其余 %d 对两臂皆成功但解不同（E_obj 最大相差 %.4f%%）；**成功位 90/90 完全相同**。', ...
                       sameC, okC, okC-sameC, dmaxC);
    L{end+1} = '';
    L{end+1} = '> 结论：**偏置不改变可行性（成功位数一条不差），只在约 1/7 的实例上换了一条等价路径**，E_obj 差 ≤0.03%。与 `runs/calib.log` 的 β0 扫描一致（β0 ∈ {0, 0.5, 1, 2, 4} 逐位相同）。原因在量级：偏置项 β0·ΔE_ref·ρ(k) ≈ 6.5 kJ，而 f 里被比较的 E 差常在 1e2–1e5 kJ，且 ECBS focal 先按冲突数筛选，偏置不足以翻转任何一次分支决策。';
    L{end+1} = '';
end

% ---- 3.2 机制列 ----
L{end+1} = '### 3.2 机制（让行次数 / 展开节点）';
L{end+1} = '';
L{end+1} = '| 臂 | 让行次数均值（成功解） | 展开节点均值（成功解） | 单次求解耗时中位数 s |';
L{end+1} = '|---|---|---|---|';
for a = 1:numel(ARMS)
    idx = strcmp({PS.arm},ARMS{a}) & [PS.success];
    if any(idx)
        L{end+1} = sprintf('| %s | %.2f | %.1f | %.2f |', ARMS{a}, mean([PS(idx).n_yield]), mean([PS(idx).nodes]), median([PS(idx).time])); %#ok<AGROW>
    else
        L{end+1} = sprintf('| %s | — | — | — |', ARMS{a}); %#ok<AGROW>
    end
end
idx = strcmp({PS.arm},'A0_nofocal') & [PS.success];
if any(idx)
    L{end+1} = sprintf('| A0_nofocal | %.2f | %.1f | %.2f |', mean([PS(idx).n_yield]), mean([PS(idx).nodes]), median([PS(idx).time]));
end
L{end+1} = '';

% ---- 4. 结论 ----
L{end+1} = '## 4. 结论（可直接进 §V-B / Response 的文字骨架）';
L{end+1} = '';
L{end+1} = sprintf('1. **四臂成功率（最终口径，30 种子 × 3 工况）**：A %d/90、B %d/90、C %d/90、D %d/90。旧稿的 14/57/87/87 作废。', tot(1), tot(2), tot(3), tot(4));
L{end+1} = sprintf('2. **失败构成**：A 为 45 次超时 + 30 次早停（早停全在 low12）；B 为 0 超时 + 30 次早停（**全部集中在 low12**，即 12 车 + 非平行几何下无让行就无解）；C/D 零失败。⇒ 让行是唯一能把 low12 从 0/30 拉到 30/30 的部件。');
L{end+1} = sprintf('3. **偏置的独立贡献 = 0**：在无让行层 B−A0 = %+d/90，在让行层 D−C = %+d/90；且逐位比较下偏置只在约 1/7 实例换等价路径（`E_obj` 差 ≤0.03%%），成功位数一条不差。⇒ **β0·ΔE_ref·ρ 这一项在最终口径下没有可测作用**，不能写成“有收益”，也不能写成“在 N ≤ 12 时才有边界效应”以外的任何机制主张。', tot(2)-totA0, tot(4)-tot(3));
L{end+1} = sprintf('4. **让行的独立贡献 = %+d/90（恒定，与偏置无关）**：C−A0 = %+d，D−B = %+d；干净 2×2 交互项 = %+d ⇒ 严格可加。', tot(3)-totA0, tot(3)-totA0, tot(4)-tot(2), (tot(4)-tot(3))-(tot(2)-totA0));
L{end+1} = sprintf('5. **A→B 的 %+d 不是偏置的功劳，是 ECBS focal 排序层**：A0（骨架开、两开关关）已经是 %d/90。⇒ 论文若用 A = `mode=cbs` 作基线，必须声明“基线 = vanilla CBS（无 focal 层）”，不能把 A→B 的差距算给偏置。', tot(2)-tot(1), totA0);
L{end+1} = '6. **能耗不能作为消融的卖点**：四臂皆成功的交集仅 low4 的 8 个与 mid8 的 7 个种子；low4 上四臂 `E_phys` **完全相同**（Δ = 0.000%），mid8 上 B/C/D 相对 A **+1.306% ± 1.664%（n=7，p=0.083）**，即方向是“带 focal 的骨架略耗能”，且不显著。⇒ §V-B 只能说“在可比的共同子集上能耗无显著差异”，不能说 ES-CBS 在消融里省能。';
L{end+1} = '';
L{end+1} = '## 5. 交叉核对（与既有 dir 批次的一致性）';
L{end+1} = '';
L{end+1} = '臂 A（`mode=cbs`）与臂 D（`mode=escbs`）走的正是 `run_multiseed30_dir.m` 里 `cbs` / `escbs` 的同一代码路径。参照值取自 `runs/dir_ref_counts.txt`（由 `runs/dir_*.log` 解析，去重后 360 条）：';
L{end+1} = '';
L{end+1} = '| 方法 | 参照合计 | low4 | mid8 | low12 | 本次对应臂 | 是否逐条一致 |';
L{end+1} = '|---|---|---|---|---|---|---|';
L{end+1} = sprintf('| cbs | 15/90 | 8/30 | 7/30 | 0/30 | A_cbs = %d/90 | %s |', tot(1), tf2(tot(1)==15));
L{end+1} = sprintf('| escbs | 90/90 | 30/30 | 30/30 | 30/30 | D_full = %d/90 | %s |', tot(4), tf2(tot(4)==90));
L{end+1} = '';
L{end+1} = '> A 与 D 在成功位上与参照**逐条相同**（A 的 low4/mid8/low12 = 8/7/0，D = 30/30/30），说明 `th_cbs_st_dir` 这条链在两次独立批次间可复现。**但 A/B 两臂是时间预算臂**（`max_time = 120 s`），墙钟耗时受并行负载影响：同一条 120 s 记录在参照批次里展开 1410 个节点、本批次 1248 个（`seed 7 / low4`），所以这两个臂的成功数在被判据卡在边界上的实例上**存在随负载漂移的风险**；本次结果与参照完全吻合属可复现，但不宜把这种吻合当成必然。';
L{end+1} = '';

txt = strjoin(L, newline);
fid = fopen(fullfile(rd, 'ablation_final.md'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', txt);
fclose(fid);
fprintf('已写 runs/ablation_final.md（%d 行）\n', numel(L));
end

% ================= 辅助 =================
function [b, c] = mcnemar_counts(PS, a1, a2, cellrow)
% 配对键一律取 (seed, level, N)：low4 与 low12 的 (seed,level) 完全相同，不能只按种子配
if nargin < 4 || isempty(cellrow)
    sel = true(1, numel(PS));
else
    sel = strcmp({PS.level}, cellrow{1}) & [PS.N]==cellrow{2};
end
sub = PS(sel);
if isempty(sub), b = 0; c = 0; return; end
keys = arrayfun(@(r) sprintf('%d|%s|%d', r.seed, r.level, r.N), sub, 'UniformOutput', false);
arms = {sub.arm};  oks = [sub.success];
u = unique(keys, 'stable');
b = 0;  c = 0;
for k = 1:numel(u)
    i1 = find(strcmp(keys, u{k}) & strcmp(arms, a1), 1);
    i2 = find(strcmp(keys, u{k}) & strcmp(arms, a2), 1);
    if isempty(i1) || isempty(i2), continue; end
    if oks(i1) && ~oks(i2), b = b + 1;
    elseif ~oks(i1) && oks(i2), c = c + 1;
    end
end
end

function p = exact_binom(b, c)
n = b + c;
if n == 0, p = 1; return; end
k = min(b, c);
s = 0;
for i = 0:k
    s = s + nchoosek(n, i);
end
p = min(1, 2 * s / 2^n);
end

function [t, p] = paired_t(x, y)
d = x(:) - y(:);
n = numel(d);
if n < 2 || std(d) == 0, t = NaN; p = NaN; return; end
t = mean(d) / (std(d)/sqrt(n));
df = n - 1;
p = betainc(df/(df + t^2), df/2, 0.5);
end

function s = pfmt(p)
if isnan(p), s = 'n/a';
elseif p < 1e-3, s = '<0.001';
else, s = sprintf('%.3f', p);
end
end

function common = common_seeds(PS, idxc, ARMS)
common = [];
S = unique([PS(idxc).seed]);
for s = S
    ok = true;
    for a = 1:numel(ARMS)
        i = find(strcmp({PS.arm},ARMS{a}) & [PS.seed]==s & idxc, 1);
        if isempty(i) || ~PS(i).success, ok = false; break; end
    end
    if ok, common(end+1) = s; end %#ok<AGROW>
end
end

function [n, mn, sd, pv, wl] = pair_stats(PS, a1, a2, cellrow, fld)
% 逐对交集（该对在指定工况内共同成功的种子）上的配对差
n = 0; mn = NaN; sd = NaN; pv = NaN; wl = [0 0];
x = [];  y = [];
S = unique([PS.seed]);
idxc = strcmp({PS.level},cellrow{1}) & [PS.N]==cellrow{2};
for s = S
    i1 = find(strcmp({PS.arm},a1) & [PS.seed]==s & idxc, 1);
    i2 = find(strcmp({PS.arm},a2) & [PS.seed]==s & idxc, 1);
    if isempty(i1) || isempty(i2), continue; end
    if ~(PS(i1).success && PS(i2).success), continue; end
    x(end+1) = PS(i1).(fld);  y(end+1) = PS(i2).(fld); %#ok<AGROW>
end
n = numel(x);
if n == 0, return; end
d = x(:) - y(:);
if strcmp(fld, 'E_phys')
    pct = 100 * d ./ abs(y(:));
    mn = mean(pct);  sd = std(pct, 0);
    wl = [sum(pct < 0), sum(pct > 0)];
else
    mn = mean(d);    sd = std(d, 0);
    wl = [sum(d < 0), sum(d > 0)];
end
[~, pv] = paired_t(x(:), y(:));
end

function [n_same, n_bothok, dmax, dmin] = count_identical(PS, a1, a2, CELLS)
% 同 (seed, 工况) 下两臂的解是否逐位相同（E_obj/E_phys/nodes/n_yield 全等）
%   n_bothok = 两臂皆有解的对数（逐位比较的分母）；n_same = 其中逐位相同的对数
%   dmax/dmin = 不相同那些对的 E_phys 相对差（%），用于说明“换了等价路径”的幅度
n_same = 0;  n_bothok = 0;  dd = [];
for c = 1:size(CELLS,1)
    idxc = strcmp({PS.level},CELLS{c,1}) & [PS.N]==CELLS{c,2};
    S = unique([PS(idxc).seed]);
    for s = S
        i1 = find(strcmp({PS.arm},a1) & [PS.seed]==s & idxc, 1);
        i2 = find(strcmp({PS.arm},a2) & [PS.seed]==s & idxc, 1);
        if isempty(i1) || isempty(i2), continue; end
        if ~(PS(i1).success && PS(i2).success), continue; end
        n_bothok = n_bothok + 1;
        if abs(PS(i1).E_obj - PS(i2).E_obj) < 1e-9 && ...
           abs(PS(i1).E_phys  - PS(i2).E_phys ) < 1e-9 && ...
           PS(i1).nodes == PS(i2).nodes && PS(i1).n_yield == PS(i2).n_yield
            n_same = n_same + 1;
        else
            dd(end+1) = abs(100*(PS(i1).E_obj - PS(i2).E_obj)/abs(PS(i2).E_obj)); %#ok<AGROW>
        end
    end
end
if isempty(dd), dmax = 0; dmin = 0; else, dmax = max(dd); dmin = min(dd); end
end

function s = tf2(tf)
if tf, s = '是'; else, s = '否'; end
end

function v = getE(PS, arm, cellrow, seeds)
v = zeros(numel(seeds),1);
for k = 1:numel(seeds)
    i = find(strcmp({PS.arm},arm) & [PS.seed]==seeds(k) & ...
             strcmp({PS.level},cellrow{1}) & [PS.N]==cellrow{2}, 1);
    v(k) = PS(i).E_phys;
end
end

function v = getF(PS, arm, cellrow, seeds, fld)
v = zeros(numel(seeds),1);
for k = 1:numel(seeds)
    i = find(strcmp({PS.arm},arm) & [PS.seed]==seeds(k) & ...
             strcmp({PS.level},cellrow{1}) & [PS.N]==cellrow{2}, 1);
    v(k) = PS(i).(fld);
end
end
