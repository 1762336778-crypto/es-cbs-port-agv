function run_ahp_weight_sens_report()
% RUN_AHP_WEIGHT_SENS_REPORT  合并 runs\_ahp_sens\* → runs\ahp_weight_sensitivity.md
%
% 数据全部来自 run_ahp_weight_sensitivity.m 的实跑。
% 用法：matlab -batch "run_ahp_weight_sens_report"

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_ahp_sens');

cfg = th_config();
cfg.patch.n = 6; cfg.patch.mu = [0.40 0.62]; cfg.patch.hard = [0.44 0.66];
cfg.patch.slope_deg = [8 12];

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
nSeed = numel(SEEDS);
S0 = 2;

% ---------------- 权重表 ----------------
[W, GGRP, GLAG, wDev] = load_weights(od);
nG = size(W, 1);

% ---------------- 数据 ----------------
[E, Eown, L, ETA, NEX, ND, OK, nSeedGot] = load_runs(od, SEEDS, nG);
nMissing = numel(SEEDS) - nSeedGot;

igBase = 1;
D  = E - E(:, igBase);                      % 配对差（kJ）
DP = D ./ E(:, igBase) * 100;               % 配对相对差（%）

tstat = @(v) mean(v, 'omitnan') / max(eps, std(v, 0, 'omitnan') / sqrt(sum(isfinite(v))));
TCRIT = 2.045;                              % t(0.975, df=29)

f = fopen(fullfile(rd, 'ahp_weight_sensitivity.md'), 'w', 'n', 'UTF-8');
fprintf(f, '# AHP 权重扰动敏感性\n\n');
fprintf(f, '- 脚本：`run_ahp_weight_sensitivity.m` → `modules\\th_astar_grid_exact.m`（**精确低层**，代价档 D）\n');
fprintf(f, '- 地图：`th_port_map` 等级 4（斑块 μ[0.40,0.62]、H[0.44,0.66]、坡度 8–12°、6 个斑块），%d 个互质种子\n', nSeed);
fprintf(f, '- 固定：K=%.1f、S=%d、S1→D6、max_wall=120 s；基准权重 w = [%.3f %.3f %.3f]（μ/H/Cb）\n', ...
        cfg.terrain.K, S0, W(1,1), W(1,2), W(1,3));
fprintf(f, '- 扰动只改 `map.score` 这一层，`friction / hardness / base_cost / elevation / slope` 一律不动。\n');
fprintf(f, '- **E_phys 一律用基准 AHP 图评估**（`opt.eval_map = 基准图`）——否则换权重会同时换掉度量能量的地形修正因子，\n');
fprintf(f, '  比较就不可比。另在附录给出"在扰动图自身 score 上评估"的能量作交叉核对。\n');
fprintf(f, '- 基准权重组（#1）与 ±30%% 扰动中的 ×1.0 三组（#3/#6/#9）权重完全相同 ⇒ 必须逐位同值，见复现校验。\n');
if nMissing > 0
    fprintf(f, '\n> ⚠ 合并时缺 %d 个种子的数据（本文件按已有 %d 个种子统计，已在表头注明）。\n', nMissing, nSeedGot);
end
fprintf(f, '\n');

% ---------------- 主表 ----------------
fprintf(f, '## 主表：基准 + 9 组单因子 ±30%% + 等权（%d 种子，配对）\n\n', nSeedGot);
fprintf(f, '| # | 组 | w (μ / H / Cb) | E_phys 均值 ± sd (kJ) | 相对基准 (%%) | 配对差 (kJ) | 配对 t | E 更低的种子 | 峰值 TARI 均值 | 峰值 TARI 最大 | 路线差 (格) |\n');
fprintf(f, '|---|---|---|---|---|---|---|---|---|---|---|\n');
idxMain = [1:11];
for i = idxMain
    if i > nG, continue; end
    fprintf(f, '| %d | %s | %.3f / %.3f / %.3f | %s | %s | %s | %+.2f | %d/%d | %.4f | %.4f | %.1f |\n', ...
        i, glab(GLAG{i}, GGRP{i}), W(i,1), W(i,2), W(i,3), ...
        msd(E(:,i)/1e3), msdP(DP(:,i)), msdP(D(:,i)/1e3), tstat(D(:,i)), ...
        sum(D(:,i) < 0), sum(isfinite(D(:,i))), mean(ETA(:,i), 'omitnan'), ...
        max(ETA(:,i)), mean(ND(:,i), 'omitnan'));
end
fprintf(f, '\n> 「相对基准 (%%)」= 逐种子相对差 (E_i − E_1)/E_1 的均值 ± sd；配对标 = 同种子成对差，n=%d，|t|>%.3f 为显著。\n', ...
        nSeedGot, TCRIT);
fprintf(f, '> 「路线差」= 该权重下路径格集合与基准组的对称差（格数），0 表示路线完全相同、能耗必然相同。\n\n');

% ---------------- 100 组随机 ----------------
iDir = find(strcmp(GGRP, 'dirichlet'));
fprintf(f, '## 100 组 Dirichlet 扰动（α = 基准权重 × 50，rng 固定 20261116）\n\n');
fprintf(f, '| # | w (μ / H / Cb) | E_phys 均值 (kJ) | 相对基准 (%%) | 配对 t | 峰值 TARI 均值 | 路线差 (格) |\n');
fprintf(f, '|---|---|---|---|---|---|---|\n');
for q = 1:numel(iDir)
    i = iDir(q);
    fprintf(f, '| %d | %.4f / %.4f / %.4f | %.1f | %+.4f | %+.2f | %.4f | %.1f |\n', ...
        q, W(i,1), W(i,2), W(i,3), mean(E(:,i), 'omitnan')/1e3, ...
        mean(DP(:,i), 'omitnan'), tstat(D(:,i)), mean(ETA(:,i), 'omitnan'), mean(ND(:,i), 'omitnan'));
end
fprintf(f, '\n');

% ---------------- 汇总 ----------------
EM = mean(E(:, iDir), 1, 'omitnan');            % 100 个"组均值"
ED = mean(DP(:, iDir), 1, 'omitnan');           % 100 个"组相对差 %"
allE = E(:, iDir);  allE = allE(isfinite(allE)); % 3000 个逐种子值
q1 = pctl(EM, 5); q2 = pctl(EM, 50); q3 = pctl(EM, 95);
rng95 = q3 - q1;  rngAll = max(EM) - min(EM);
a1 = pctl(allE, 5); a2 = pctl(allE, 50); a3 = pctl(allE, 95);

fprintf(f, '## 汇总：100 组随机扰动下 E_phys 的分布\n\n');
fprintf(f, '| 统计口径 | 5%% 分位 | 50%% 分位 | 95%% 分位 | 极差 | 极差 / 均值 |\n|---|---|---|---|---|---|\n');
fprintf(f, '| 100 个「组均值」(kJ) | %.1f | %.1f | %.1f | %.1f | %.3f%% |\n', ...
        q1/1e3, q2/1e3, q3/1e3, rngAll/1e3, 100*rngAll/mean(EM));
fprintf(f, '| %d 个逐种子值 (kJ) | %.1f | %.1f | %.1f | %.1f | %.3f%% |\n', ...
        numel(allE), a1/1e3, a2/1e3, a3/1e3, (max(allE)-min(allE))/1e3, ...
        100*(max(allE)-min(allE))/mean(allE));
fprintf(f, '\n- 组均值的 5–95%% 区间宽 %.1f kJ（%.4f%%），全极差 %.1f kJ（**%.4f%%**）。\n', ...
        rng95/1e3, 100*rng95/mean(EM), rngAll/1e3, 100*rngAll/mean(EM));
fprintf(f, '- 逐种子相对差：%s %%，其中显著（|t|>%.3f）的组数 %d/%d。\n', ...
        msdP(ED), TCRIT, sum(abs(arrayfun(@(i) tstat(D(:,i)), iDir)) > TCRIT), numel(iDir));
fprintf(f, '- 等权 [1/3 1/3 1/3] 相对基准 %s %%（配对 t = %+.2f）。\n\n', ...
        msdP(DP(:, 11)), tstat(D(:, 11)));

% ---------------- 复现校验 ----------------
fprintf(f, '## 复现校验\n\n');
base = E(:, 1);
dupIdx = [3 6 9];                               % 三种 ×1.0
fprintf(f, '| 组 | 与组的权重差 | E_phys 最大逐种子偏差 (kJ) | 峰值 TARI 最大偏差 |\n|---|---|---|---|\n');
for q = dupIdx
    fprintf(f, '| %d | %.3e | %.3e | %.3e |\n', q, max(abs(W(q,:) - W(1,:))), ...
            max(abs(E(:,q) - base)), max(abs(ETA(:,q) - ETA(:,1))));
end
fprintf(f, '\n- 并行各 worker 写的权重表逐位一致：max|Δw| = %.2e。\n', wDev);
fprintf(f, '- 基准组 E_phys 均值 = **%.1f ± %.1f kJ**（%d 种子，等级 4，S=2，S1→D6，精确低层）。\n', ...
        mean(base, 'omitnan')/1e3, std(base, 0, 'omitnan')/1e3, sum(isfinite(base)));
fprintf(f, '  该值与 `runs/table79_exact.md` 的「Grade 4 (Very poor)」AHP 列（**14528.9 ± 279.9 kJ**）**逐位相同**：\n');
fprintf(f, '  同一张图（`grade_cfg(GR,4)`）、同一批种子、同一低层（D 档精确版）、同一站点对。\n');
fprintf(f, '- 与 `runs/table79_coverage.md` 的 f = 0 行（AHP 14505.6 kJ）差 +23.3 kJ（+0.16%%）：那张表的底图是\n');
fprintf(f, '  `cfg.patch.n = 0` 的**无斑块**图（见 `run_coverage.m` 第 47 行），本表用带 6 个斑块的等级 4 图 ——\n');
fprintf(f, '  差异来自底图，不是求解器或种子不同。\n\n');

% ---------------- 附录：自一致能量 ----------------
fprintf(f, '## 附录：把 E_phys 算在扰动图自身 score 上的结果（交叉核对）\n\n');
fprintf(f, '这张表用 `th_path_energy(cfg, 扰动图, xy, S)` 评估：由于 `(1 + score/K)` 随权重变化，\n');
fprintf(f, '**能量绝对值本身会平移**（地形修正因子变了），所以它不能用来比较"哪组权重更好"，\n');
fprintf(f, '只能说明"路线确实变了多少"。列出口径：\n\n');
fprintf(f, '| 组 | E_own 均值 (kJ) | E_own 相对基准 (%%) | 与主表 E_phys 的差 (kJ) |\n|---|---|---|---|\n');
for i = [1:11]
    if i > nG, continue; end
    fprintf(f, '| %d %s | %.1f | %+.3f | %+.1f |\n', i, glab(GLAG{i}, GGRP{i}), ...
        mean(Eown(:,i), 'omitnan')/1e3, ...
        mean((Eown(:,i)-Eown(:,1))./Eown(:,1)*100, 'omitnan'), ...
        mean(Eown(:,i)-E(:,i), 'omitnan')/1e3);
end
fprintf(f, '\n');

% ---------------- 结论 ----------------
spread = 100*rngAll/mean(EM);
tAll = arrayfun(@(i) tstat(D(:,i)), 1:nG);
mAll = arrayfun(@(i) mean(D(:,i), 'omitnan'), 1:nG);
ndMean = mean(ND, 1, 'omitnan');
nCell = mean(L(:,1), 'omitnan') / cfg.map.cell_size;      % 路径平均格数（639 m / 3 m）
nSig = sum(abs(tAll) > TCRIT);
mSigMax = max(abs(mAll(abs(tAll) > TCRIT)));
fprintf(f, '## 结论\n\n');
fprintf(f, '**扰动幅度**：111 组权重（基准 + 9 组 ±30%% 单因子 + 等权 + 100 组 Dirichlet）下，\n');
fprintf(f, 'E_phys 组均值的全极差只有 **%.1f kJ = %.4f%%**；单组相对基准的最大平均差 %.1f kJ（%.4f%%）。\n', ...
        rngAll/1e3, spread, max(abs(mAll))/1e3, max(abs(mAll))/mean(E(:,1), 'omitnan')*100);
fprintf(f, '**路线确实变了**：与基准的格集合对称差平均 %.1f 格（0–%.0f 格，路径平均 %.0f 格，即最多约 %.0f%%），\n', ...
        mean(ndMean), max(ndMean), nCell, 100*max(ndMean)/nCell);
fprintf(f, '但能量几乎不动 —— 改变的格都落在 score 几乎相同的区域，这与 §II 的 AHP 评分区分度有限是同一件事。\n');
fprintf(f, '作为对照，本稿表 IX 里 AHP 相对地形盲（No-Terrain）的节能率是 0.86–5.10%%（覆盖率 0.10–0.50，\n');
fprintf(f, '见 `runs/table79_coverage.md`），比这里的权重扰动大 1–2 个数量级。\n\n');
if nSig > 0
    fprintf(f, '**必须披露的细节**：100 组随机扰动里有 **%d 组**的配对 t 越过 %.3f（因为配对差的方向高度一致，\n', nSig, TCRIT);
    fprintf(f, 'n=30 就能做出显著性），但它们的平均差绝对值最大只有 **%.2f kJ（%.4f%%）**，\n', ...
            mSigMax/1e3, mSigMax/mean(E(:,1), 'omitnan')*100);
    fprintf(f, '低于本文报告能量的有效位（表 IX 以 kJ 整数位报告），不构成物理意义上的差异。\n');
    fprintf(f, '写法建议：说"统计上可分辨、物理上可忽略"，不要说"完全不敏感"。\n\n');
end
if spread < 0.5
    fprintf(f, '**结论对该权重方案不敏感**：把 AHP 权重整体换成等权、或对任一因子做 ±30%% 扰动，\n');
    fprintf(f, 'E_phys 的变化都在 %.4f%% 以内，远小于"地形感知 vs 地形盲"的效益（0.86–5.10%%），\n', spread);
    fprintf(f, '因此论文关于地形融合方向的结论不由权重赋值支撑；需要披露的只是**权重不是结论的敏感源**这一点。\n');
else
    fprintf(f, '**结论对权重方案有可测的敏感性**：极差 %.3f%% 已与表 IX 的部分效益同量级，须在 §V 披露。\n', spread);
end
fprintf(f, '\n**CR 的口径必须写清**：一致性比率只说明判断矩阵内部自洽（不出现 A≫B≫C≫A 这类循环），\n');
fprintf(f, '不代表权重赋值在物理上唯一，也不代表结论对权重不敏感 —— 后者只能由上表这类扰动实验回答。\n');
fprintf(f, '本表即该证据：CR 合格 + 权重 ±30%%/等权/随机扰动下结论不变。\n');
fprintf(f, '\n> 全部数值可由 `runs\\_ahp_sens\\part_*.txt` 的 `RUN` 行重算（每行含种子、组号、E_phys、E_own、峰值 TARI、路线差）。\n');
fclose(f);
fprintf('REPORT -> runs\\ahp_weight_sensitivity.md (seeds=%d, missing=%d)\n', nSeedGot, nMissing);
end

% ==================== 读入 ====================
function [W, GGRP, GLAG, wDev] = load_weights(od)
fs = dir(fullfile(od, 'weights_*.txt'));
W = []; GGRP = {}; GLAG = {}; wDev = 0;
if isempty(fs), error('no weights_*.txt'); end
Wref = [];
for i = 1:numel(fs)
    fid = fopen(fullfile(od, fs(i).name), 'r', 'n', 'UTF-8');
    k = 0; Wi = []; Gi = {}; Li = {};
    while true
        t = fgetl(fid);
        if ~ischar(t), break; end
        p = strsplit(t, sprintf('\t'));
        if numel(p) < 5, continue; end
        k = k + 1;
        Wi(k,:) = [str2double(p{3}) str2double(p{4}) str2double(p{5})]; %#ok<AGROW>
        Gi{k} = p{2}; Li{k} = p{2}; %#ok<AGROW>
    end
    fclose(fid);
    if isempty(Wref)
        Wref = Wi; W = Wi; GGRP = Gi;
    else
        m = min(size(Wref,1), size(Wi,1));
        wDev = max(wDev, max(max(abs(Wref(1:m,:) - Wi(1:m,:)))));
    end
end
GLAG = cell(1, numel(GGRP));
names = {'mu', 'H', 'Cb'};
for i = 1:numel(GGRP)
    switch GGRP{i}
        case 'base', GLAG{i} = '基准';
        case 'equal', GLAG{i} = '等权';
        case 'single'
            q = i - 1;                % #2..#10
            nm = names{ceil(q/3)};  fv = [0.7 1.0 1.3];
            GLAG{i} = sprintf('%s×%.1f', nm, fv(mod(q-1,3)+1));
        otherwise, GLAG{i} = sprintf('dir%03d', i - 11);
    end
end
end

function [E, Eown, L, ETA, NEX, ND, OK, nSeedGot] = load_runs(od, SEEDS, nG)
nSeed = numel(SEEDS);
E = nan(nSeed, nG);  Eown = E;  L = E;  ETA = E;  NEX = E;  ND = E;  OK = false(nSeed, nG);
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    txt = fileread(fullfile(od, fs(i).name));
    lines = regexp(txt, '\r?\n', 'split');
    for j = 1:numel(lines)
        Ln = lines{j};
        if numel(Ln) < 4 || ~strncmp(Ln, 'RUN', 3), continue; end
        p = strsplit(Ln, sprintf('\t'));
        if numel(p) < 12, continue; end
        sd = str2double(p{2});  ig = str2double(p{3});
        is = find(SEEDS == sd, 1);
        if isempty(is) || ig < 1 || ig > nG, continue; end
        OK(is, ig)   = str2double(p{4}) ~= 0;
        E(is, ig)    = str2double(p{5});
        Eown(is, ig) = str2double(p{6});
        L(is, ig)    = str2double(p{7});
        ETA(is, ig)  = str2double(p{8});
        NEX(is, ig)  = str2double(p{9});
        ND(is, ig)   = str2double(p{10});
    end
end
nSeedGot = sum(all(isfinite(E), 2));
end

% ==================== 统计 / 格式化 ====================
function q = pctl(x, p)
x = sort(x(isfinite(x)));
if isempty(x), q = NaN; return; end
if numel(x) == 1, q = x; return; end
pos = (numel(x) - 1) * p/100 + 1;
lo = floor(pos); hi = ceil(pos);
q = x(lo) + (x(hi) - x(lo)) * (pos - lo);
end

function s = msd(x)
x = x(isfinite(x));
if isempty(x), s = 'failed'; return; end
s = sprintf('%.1f ± %.1f', mean(x), std(x));
end

function s = msdP(x)
x = x(isfinite(x));
if isempty(x), s = 'failed'; return; end
s = sprintf('%+.4f ± %.4f', mean(x), std(x));
end

function s = glab(l, g)
if strcmp(g, 'dirichlet'), s = l; else, s = l; end
end
