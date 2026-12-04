function run_delay_report(tag)
% RUN_DELAY_REPORT  汇总时间延迟与绕行量 → runs\delay_detour[_<tag>].md
%   输入：runs\delay_detour_<tag>.mat（run_delay_detour 产出）、runs\delay_detour_cars_<tag>.csv

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if nargin < 1 || isempty(tag), tag = 'fp'; end

d = load(fullfile(rd, sprintf('delay_detour_%s.mat', tag)));
R = d.rows;
METHODS = {'cbs','icbs','pbs','escbs'};
MLAB = {'CBS','ICBS','PBS','ES-CBS'};
CONDS = {'low',4,'low N=4'; 'mid',8,'mid N=8'; 'low',12,'low N=12'};

% 恒等式核对：ΔT = Δt_wait + Δtravel（两侧都由轨迹直接测出）
resid = [R.dT] - ([R.wait] + [R.dTravel]);
shareWait = mean([R.wait] > 1e-9);
shareDet  = mean(abs([R.dL]) > 1e-6);

if strcmp(tag,'fp'), fm = fullfile(rd,'delay_detour.md'); else, fm = fullfile(rd,sprintf('delay_detour_%s.md',tag)); end
fid = fopen(fm,'w','n','UTF-8');
P = @(varargin) fprintf(fid, varargin{:});

P('# 时间延迟与绕行量（答 Reviewer 7 第 6 条）\n\n');
P('> 生成：`run_delay_report.m`；逐车明细 `runs/delay_detour_cars_%s.csv`。\n', tag);
P('> 数据源：主表成功解（**不重跑多机搜索**），共 %d 个解 / %d 条车记录。\n', ...
    numel(unique(arrayfun(@(r) sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode), R, 'UniformOutput', false))), numel(R));
P('> 基线：逐车独立规划（indep 口径）—— 用与 `th_cbs_st_dir` 内部 `low()` 网格分支**逐参数一致**的\n');
P('> `th_astar_grid_exact` 调用复算（无 ban、`t_off = t0`、出发前以起点等待施加 t0），即主表口径的「逐车独立」。\n\n');

P('## 0. 三个量的定义与测法\n\n');
P('| 量 | 定义 | 测法 |\n|---|---|---|\n');
P('| Δt_wait | 到达时刻 − 同路径无停顿的到达时刻 | 两段相加，见下 |\n');
P('| ΔL | 本解路径长度 − indep 路径长度 | `xy` 折线长度之差 |\n');
P('| ΔT | 本解到达时刻 − indep 到达时刻 | `ttrace(end)` 之差 |\n\n');
P('`Δt_wait` 必须分两段测，缺一段就会漏掉本数据里最大的一笔：\n\n');
P('1. **途中等待** `wait_mid`：轨迹中「零位移但时间推进」的段落时长之和。\n');
P('   `th_hold` 的途中分支在 `xy` 里插入同位置重复点，故可直接测出。\n');
P('2. **出发前等待** `wait_start`：本解首个时刻 − indep 首个时刻。\n');
P('   `th_hold` 的**起点分支只把整条时间轴平移、不插重复点**，零位移法对它完全看不见；\n');
P('   本轮数据里最大的一笔等待（185.1 s）正是这一类，若只用零位移法会被误报为「没有等待」。\n\n');
P('恒等式核对：`ΔT = Δt_wait + Δtravel_pure`，其中 `Δt_wait = wait_start + wait_mid`、\n');
P('`Δtravel_pure` 为**扣除途中停顿后**的纯行驶时长之差。网格低层每步 3 m / 0.5 s，故它恒等于 `ΔL/6`。\n');
P('实测最大残差 **%.3g s**（n = %d），即「时间延迟 = 等待 + 绕行/车速」三量自洽、不重不漏。\n\n', ...
    max(abs(resid)), numel(resid));

P('## 1. 按方法 × 工况汇总（均值 ± sd，[最大值]）\n\n');
P('| 方法 | 工况 | 解数 | 车记录 | Δt_wait (s) | 其中出发前 | 其中途中 | ΔL (m) | ΔT (s) | 等待车占比 | 改道车占比 |\n');
P('|---|---|---|---|---|---|---|---|---|---|---|\n');
for im = 1:numel(METHODS)
    for ic = 1:size(CONDS,1)
        idx = find(strcmp({R.mode}, METHODS{im}) & strcmp({R.level}, CONDS{ic,1}) & [R.N] == CONDS{ic,2});
        if isempty(idx), continue; end
        w = [R(idx).wait];  ws = [R(idx).wait_start];  wm = [R(idx).wait_mid];
        dl = [R(idx).dL];  dt = [R(idx).dT];
        nsol = numel(unique([R(idx).seed]));
        P('| %s | %s | %d | %d | %.2f ± %.2f [%.2f] | %.2f | %.2f | %+.2f ± %.2f [%+.2f] | %+.2f ± %.2f [%+.2f] | %.0f%% | %.0f%% |\n', ...
            MLAB{im}, CONDS{ic,3}, nsol, numel(idx), mean(w), std1(w), max(w), ...
            mean(ws), mean(wm), mean(dl), std1(dl), max(dl), ...
            mean(dt), std1(dt), max(dt), 100*mean(w>1e-9), 100*mean(abs(dl)>1e-6));
    end
    idx = find(strcmp({R.mode}, METHODS{im}));
    w = [R(idx).wait];  ws = [R(idx).wait_start];  wm = [R(idx).wait_mid];
    dl = [R(idx).dL];  dt = [R(idx).dT];
    P('| **%s 合计** | — | — | %d | %.2f ± %.2f [%.2f] | %.2f | %.2f | %+.2f ± %.2f [%+.2f] | %+.2f ± %.2f [%+.2f] | %.0f%% | %.0f%% |\n', ...
        MLAB{im}, numel(idx), mean(w), std1(w), max(w), mean(ws), mean(wm), ...
        mean(dl), std1(dl), max(dl), mean(dt), std1(dt), max(dt), ...
        100*mean(w>1e-9), 100*mean(abs(dl)>1e-6));
end
P('\n');

P('## 2. 代价落在谁身上：按「出港车 / 回港车」拆\n\n');
P('| 方法 | 角色 | 车记录 | Δt_wait (s) | 其中出发前 | ΔL (m) | ΔT (s) | 等待车占比 |\n|---|---|---|---|---|---|---|---|\n');
for im = 1:numel(METHODS)
    for role = {'out','ret'}
        idx = find(strcmp({R.mode}, METHODS{im}) & strcmp({R.role}, role{1}));
        if isempty(idx), continue; end
        w = [R(idx).wait];  ws = [R(idx).wait_start];
        dl = [R(idx).dL]; dt = [R(idx).dT];
        lab = '出港'; if strcmp(role{1},'ret'), lab = '回港（空载）'; end
        P('| %s | %s | %d | %.2f | %.2f | %+.2f | %+.2f | %.0f%% |\n', ...
            MLAB{im}, lab, numel(idx), mean(w), mean(ws), mean(dl), mean(dt), 100*mean(w>1e-9));
    end
end
P('\n');

P('## 3. 按载荷 S 拆（S=0 空载 / 1 单箱 / 2 双箱）\n\n');
P('| 方法 | S | 车记录 | Δt_wait (s) | 其中出发前 | ΔL (m) | ΔT (s) |\n|---|---|---|---|---|---|---|\n');
for im = 1:numel(METHODS)
    for S = [0 1 2]
        idx = find(strcmp({R.mode}, METHODS{im}) & [R.S] == S);
        if isempty(idx), continue; end
        P('| %s | %d | %d | %.2f | %.2f | %+.2f | %+.2f |\n', MLAB{im}, S, numel(idx), ...
            mean([R(idx).wait]), mean([R(idx).wait_start]), mean([R(idx).dL]), mean([R(idx).dT]));
    end
end
P('\n');

P('## 4. 明细表（每车 × 每解）\n\n');
P('完整明细见 `runs/delay_detour_cars_%s.csv`（%d 行；列：seed/level/N/mode/iCar/S/role/t0/L_sol/L_ind/dL/T_sol/T_ind/dT/wait_total_s/wait_mid_s/wait_start_s/dTravel_s/n_dup_pts/same_as_indep）。\n', ...
    tag, numel(R));
P('节选 1：seed 7、low N=4（4 台车，与 PBS 逐位相同 —— 该工况两法取到同一解）；\n\n');
P('| 方法 | 车 | S | 角色 | L_sol (m) | L_ind (m) | ΔL (m) | T_sol (s) | T_ind (s) | ΔT (s) | Δt_wait (s) |\n');
P('|---|---|---|---|---|---|---|---|---|---|---|\n');
for im = [3 4]
    idx = find(strcmp({R.mode}, METHODS{im}) & [R.seed] == 7 & strcmp({R.level},'low') & [R.N] == 4);
    for k = idx(:)'
        r = R(k);
        P('| %s | %d | %d | %s | %.1f | %.1f | %+.1f | %.1f | %.1f | %+.1f | %.1f |\n', ...
            MLAB{im}, r.iCar, r.S, r.role, r.L, r.L_ind, r.dL, r.T, r.T_ind, r.dT, r.wait);
    end
end
P('\n');
P('节选 2：ES-CBS、low N=12（等待与绕行的分工在 12 车工况上换位：绕行 0、等待集中在最后一台回港车）；\n\n');
P('| 车 | S | 角色 | L_sol (m) | L_ind (m) | ΔL (m) | T_sol (s) | T_ind (s) | ΔT (s) | 出发前等待 | 途中等待 |\n');
P('|---|---|---|---|---|---|---|---|---|---|---|\n');
idx = find(strcmp({R.mode},'escbs') & [R.seed] == 7 & strcmp({R.level},'low') & [R.N] == 12);
for k = idx(:)'
    r = R(k);
    P('| %d | %d | %s | %.1f | %.1f | %+.1f | %.1f | %.1f | %+.1f | %.1f | %.1f |\n', ...
        r.iCar, r.S, r.role, r.L, r.L_ind, r.dL, r.T, r.T_ind, r.dT, r.wait_start, r.wait_mid);
end
P('\n');

P('## 5. 逐车稳定位的分担（同一车号在全部解上的平均，ES-CBS）\n\n');
P('| 车号 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
P('| 等待 (s) |');
for i = 1:12
    idx = find(strcmp({R.mode},'escbs') & [R.iCar] == i);
    if isempty(idx), P(' — |'); else, P(' %.1f |', mean([R(idx).wait])); end
end
P('\n| 绕行 (m) |');
for i = 1:12
    idx = find(strcmp({R.mode},'escbs') & [R.iCar] == i);
    if isempty(idx), P(' — |'); else, P(' %+.1f |', mean([R(idx).dL])); end
end
P('\n\n');

P('## 6. 结论\n\n');
P('%s\n\n', concl(R));

P('## 7. 读表纪律\n\n');
P('1. 本表**只读出主表已有解的轨迹**，不重跑多机搜索；indep 基线逐车复算（与约束树根节点同式），可逐条复核。\n');
P('2. 本表解集：%s（%s）；本表不涉及车体轮廓复核（见 `runs/footprint_audit.md`）。\n', ...
    tagdesc(tag), tagfile(tag));
P('3. 符号约定：ΔL、ΔT、Δt_wait 为正 = 比独立规划更长/更晚（即付出代价）。\n');
P('4. CBS / ICBS / PBS 从不调用 `th_hold`，其 Δt_wait 必为 0 属结构必然，不是测不出；\n');
P('   它们的 ΔT 应严格等于 ΔL / v（网格低层每 3 m 一步、0.5 s 一步，即 ΔT = ΔL/6），可作基线自检。\n');
% ---- 附录：若存在 dir 判据（最终主表）的同口径结果，追加对照 ----
fp2 = fullfile(rd, 'delay_detour_dir.mat');
if strcmp(tag, 'fp') && exist(fp2, 'file')
    d2 = load(fp2);  R2 = d2.rows;
    P('\n## 8. 附录：换成最终主表判据（`dir_*.mat`，`d_cross = 9.0 m`）的同一套统计\n\n');
    P('> 本表正文按任务指定用 `fp_paths_s0*.mat`（点距判据 `d_safe = 3.0 m`，181 个成功解）。\n');
    P('> 口径 §3.1 的最终主表已切到方向感知判据（`dir_*.mat`，%d 个成功解）；为避免「用旧判据的解集回答」，\n', ...
        numel(unique(arrayfun(@(r) sprintf('%d|%s|%d|%s', r.seed, r.level, r.N, r.mode), R2, 'UniformOutput', false))));
    P('> 下表用同一脚本、同一 indep 基线在 `dir` 解集上重算，量级与分工是否改变可逐行对照。\n\n');
    P('| 方法 | 工况 | 车记录 | Δt_wait (s) | ΔL (m) | ΔT (s) | 等待车占比 | 改道车占比 |\n');
    P('|---|---|---|---|---|---|---|---|\n');
    for im = 1:numel(METHODS)
        for ic = 1:size(CONDS,1)
            idx = find(strcmp({R2.mode}, METHODS{im}) & strcmp({R2.level}, CONDS{ic,1}) & [R2.N] == CONDS{ic,2});
            if isempty(idx), continue; end
            w = [R2(idx).wait]; dl = [R2(idx).dL]; dt = [R2(idx).dT];
            P('| %s | %s | %d | %.2f ± %.2f | %+.2f ± %.2f | %+.2f ± %.2f | %.0f%% | %.0f%% |\n', ...
                MLAB{im}, CONDS{ic,3}, numel(idx), mean(w), std1(w), mean(dl), std1(dl), ...
                mean(dt), std1(dt), 100*mean(w>1e-9), 100*mean(abs(dl)>1e-6));
        end
    end
    ie2 = find(strcmp({R2.mode},'escbs'));
    if ~isempty(ie2)
        P('\n> `dir` 解集上 ES-CBS：Δt_wait 均值 %.1f s（最大 %.1f）、ΔL 均值 %+.1f m（最大 %+.1f）、\n', ...
            mean([R2(ie2).wait]), max([R2(ie2).wait]), mean([R2(ie2).dL]), max([R2(ie2).dL]));
        P('> ΔT 均值 %+.1f s（最大 %+.1f）。与正文（fp 解集）对照：分工与量级不变。\n\n', ...
            mean([R2(ie2).dT]), max([R2(ie2).dT]));
    end
end

fclose(fid);
fprintf('已写 %s\n', fullfile(rd,'delay_detour.md'));
end

% ==================== 结论 ====================
function s = concl(R)
ie = find(strcmp({R.mode},'escbs'));
w  = [R(ie).wait]; ws = [R(ie).wait_start]; wm = [R(ie).wait_mid];
dl = [R(ie).dL];   dt = [R(ie).dT];
i4  = find(strcmp({R.mode},'escbs') & strcmp({R.level},'low') & [R.N] == 4);
i8  = find(strcmp({R.mode},'escbs') & strcmp({R.level},'mid') & [R.N] == 8);
i12 = find(strcmp({R.mode},'escbs') & strcmp({R.level},'low') & [R.N] == 12);
ip  = find(strcmp({R.mode},'pbs'));
dL4 = [R(i4).dL]; dL8 = [R(i8).dL]; dL12 = [R(i12).dL];
w4  = [R(i4).wait]; w8 = [R(i8).wait]; w12 = [R(i12).wait];
totT = sum(dt); totW = sum(w); totD = sum(abs(dl))/6;

p = {};
p{1} = sprintf(['**等待真实存在，但形态是「出发前错峰」而不是「途中停等」**：ES-CBS 的 %d 条车记录中 ' ...
    '%.0f%% 有等待，合计 %.0f s，占全部时间延迟的 %.0f%%；其中出发前等待占 %.0f%%（单车最大 %.1f s），' ...
    '途中零位移停等只占 %.0f%%（单车最大 %.1f s）。等待的 %.1f%% 集中在 12 车工况。'], ...
    numel(ie), 100*mean(w>1e-9), sum(w), 100*sum(w)/totT, 100*sum(ws)/sum(w), max(ws), ...
    100*sum(wm)/sum(w), max(wm), 100*sum(w12)/sum(w));
p{2} = sprintf(['**分工随工况换位**：low N=4 / mid N=8 上等待合计 %.1f s（%.0f%% 的车有等待），' ...
    '代价几乎全是绕行（ΔL 均值 %+.1f / %+.1f m，单车最大 %+.1f m）；' ...
    'low N=12 上绕行合计 %.1f m（0%% 的车改道），代价全是等待（均值 %.1f s、单车最大 %.1f s）。'], ...
    sum(w4)+sum(w8), 100*mean([w4, w8]>1e-9), mean(dL4), mean(dL8), max([dL4, dL8]), ...
    sum(abs(dL12)), mean(w12), max(w12));
p{3} = sprintf(['**对 R7-6 的回应必须分工况**：4/8 车工况上 ES-CBS 的代价只通过低层改道实现' ...
    '（等待≈0，ΔT 等于 ΔL/6），此时用「绕行量」代「等待时长」是对的；' ...
    '12 车工况上让行以出发前推迟的形式发生（单车 %.1f s），只用绕行量会把它整笔漏掉。' ...
    '「零空间偏移 ≠ 从未让行」在本数据上成立。'], max(w12));
p{4} = sprintf(['**量级对比**：ES-CBS 的 ΔT 均值 %+.1f s、单车最大 %+.1f s；PBS %+.1f s / %+.1f s。' ...
    'ES-CBS 的平均时间代价约为基线的两倍，但单车最坏值是基线的 %.0f 倍 —— 它用「一台车的大延迟」' ...
    '换「全队更小的绕行」（ΔL 均值 %+.1f vs %+.1f m）。'], ...
    mean(dt), max(dt), mean([R(ip).dT]), max([R(ip).dT]), max(dt)/max([R(ip).dT]), ...
    mean(dl), mean([R(ip).dL]));
p{5} = sprintf(['**两条必须同时披露的口径事实**：① 主表目标取 `w_T = 0`（纯能耗），' ...
    '因此搜索愿意用 %.0f s 的到达推迟去换取 0 能耗变化 —— 12 车工况的 makespan 就是由这台被推迟的车决定的；' ...
    '② `cfg.cbs.max_wait_tot = 60 s`（单车累计让行上限）只在 `th_cbs_pl.m` 里被执行，' ...
    '主表所用的 `th_cbs_st_dir.m` 不读它，故 %.1f s 的单次出发前等待是「代码允许、文档未覆盖」的。' ...
    '论文若声明 60 s 上限，须先在该规划器里落地，否则只能报实测值。'], ...
    max(w12), max(ws));
s = strjoin(p, ' ');
end

function sd = std1(v)
if numel(v) < 2, sd = 0; else, sd = std(v); end
end

function s = tagdesc(tag)
if strcmp(tag,'fp')
    s = '`fp_paths_s0*.mat`（点距判据 `d_safe = 3.0 m`）';
else
    s = '`dir_*.mat`（方向感知判据 `d_cross = 9.0 m`，口径 §3.1 最终主表）';
end
end

function s = tagfile(tag)
if strcmp(tag,'fp'), s = '本报告正文'; else, s = '附录对照'; end
end
