function run_pso_cmp_report()
% RUN_PSO_CMP_REPORT  runs\pso_cmp_main.mat -> runs\pso_compare.md
%
%   只读 mat / log，不改原始记录。所有数字可回溯到 runs\pso_cmp_main.mat 与 .log。

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

d = load(fullfile(rd, 'pso_cmp_main.mat'));
OUT = d.OUT;  TAB = d.TAB;  PSO = d.PSO;  CUR = d.CUR;  RGRID = d.RGRID;
SC = OUT.SC;
cfgd = th_config();
avg_slope = OUT.avg_slope;

L = {};
L{end+1} = '# PSO 解析代理 vs 穷举实测（答 R8-8，兼答 4.4 / 7.6）';
L{end+1} = '';
L{end+1} = sprintf('> 数据源：`runs/pso_cmp_main.mat`、`runs/pso_cmp_main.log`（脚本 `run_pso_calib_answer.m` / `run_pso_cmp_report.m`）。标定实例：`th_port_map` seed = %d，三工况 low4 / mid8 / low12。', OUT.seed);
L{end+1} = sprintf('> 口径：**%s**，`d_cross = %.1f m`，低层 `th_astar_grid_exact`，`max_time = 120 s` / `max_nodes = 2000`，`w_T = 0`。', 'th_cbs_st_dir + th_conflict_dir', OUT.cfg_d_cross);
L{end+1} = '>';
L{end+1} = sprintf('> 目标：`f = E_obj + w_T·T_sum`（`w_T = 0`）⇒ `f = E_obj`。`E_obj` 为车内总 UTEC（目标口径），`E_phys` 为物理能量。');
L{end+1} = '';
L{end+1} = '---';
L{end+1} = '';

% ================= 1. 代理 =================
L{end+1} = '## 1. 代理端：原稿式 (43)–(46) 的解析适应度';
L{end+1} = '';
L{end+1} = '原稿公式（从 `_IEEE_Access_T13修订_20261112.docx` 直接抽取，未改写）：';
L{end+1} = '';
L{end+1} = '$$E_N^{(i)}=\frac{(F_r+F_g)\,d}{\eta}\,\kappa_E\,N\,(1+0.01N),\qquad F_r=0.015\,m\,g,\; F_g=m\,g\sin\theta \tag{45}$$';
L{end+1} = '';
L{end+1} = '$$fit(N)=w_c\frac{50}{N}+w_e\,\kappa_f\sum_{i=1}^{N_a}E_N^{(i)}+Pen_{SOC} \tag{46}$$';
L{end+1} = '';
L{end+1} = '`escbs_pso_compare.m` 对该式的复现是逐字的（该文件头注声明“与 pso_optimize_n.m:32-46 一致，未作任何改进”）：';
L{end+1} = '';
L{end+1} = '```';
L{end+1} = 'Es_i = (mu_roll·m_i·g + |m_i·g·avg_slope|)·d/(eta_drive·3.6e6)   % kWh/格';
L{end+1} = 'En_i = Es_i · N · (1 + 0.01N)                                      % 注意 N 在这里';
L{end+1} = 'te   = Σ En_i      (+ 0.5·En_i·(1−SOC_i) 当 SOC_i < 0.6)';
L{end+1} = 'cc   = 50 / N';
L{end+1} = 'f(N) = w_c·cc + w_e·te·100                                        % w_c = w_e = 0.5';
L{end+1} = '```';
L{end+1} = '';
L{end+1} = sprintf('代理的解析最优（N ∈ [1,50] 全扫描，`avg_slope = %.4e`）：**N = %d**，f = %.6f。', OUT.avg_slope, OUT.Nproxy_argmin, OUT.fproxy_min);
L{end+1} = '';
L{end+1} = '### 1.1 PSO 的选点（两种参数配置）';
L{end+1} = '';
L{end+1} = '| 坡度口径 | 参数配置 | 工况 | N*（代理选点） | R*（实测最优） | 相对偏差 | f(N*) | f(R*) | 在 N* 处的目标劣化 |';
L{end+1} = '|---|---|---|---|---|---|---|---|---|';
for k = 1:numel(PSO)
    q = PSO(k);
    L{end+1} = sprintf('| %s | %s | %s | %d | %d | %.1f%% | %.6f | %.6f | %+.6f%% |', ...
        q.slope_src, q.param, q.scenario, q.N_pso, q.N_meas, 100*q.dev, ...
        q.f_pso, q.f_meas, q.E_dev_pct); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = sprintf('> `module-default` = `escbs_pso_compare.m` 缺省（nP=30, nIter=60, 惯性 0.9→0.4）；`paper-TableA4` = 论文表 A-V 的 nP=15, nIter=25。曲线自校验：|曲线(N*) − `escbs_pso_compare.f_pso`| = %.3e（逐位一致）。', OUT.surrogate_selfcheck);
L{end+1} = '';
L{end+1} = '> **坡度口径是注入的**：`escbs_pso_compare.m` 第 40 行读 `map.slope`，而 `th_port_map` 只产出 `slope_lon / slope_lat`，该模块从未在真实地图结构上跑通过（直接调用即报 `无法识别的字段名称 "slope"`）。上表 `lon` = `|slope_lon|`（对应式 45 的 `F_g = m·g·sinθ`），`grad` = `hypot(slope_lon, slope_lat)`（坡度模）。两种口径给出不同的 N*，说明代理选点对“坡度怎么算”同样敏感。';
L{end+1} = '';

% ================= 2. 实测 =================
L{end+1} = '## 2. 实测端：R 逐档真跑（`escbs_solve_dir`，最终口径）';
L{end+1} = '';
L{end+1} = sprintf('R 网格 = `%s`；每档都把完整算法真跑一遍（R 个 restart × 一次完整约束树）。', mat2str(RGRID));
L{end+1} = '';
for c = 1:numel(SC)
    nm = SC(c).name;
    L{end+1} = sprintf('### 2.%d %s（N = %d）', c, nm, SC(c).N); %#ok<AGROW>
    L{end+1} = '';
    L{end+1} = '| R | ok | E_obj (MJ) | E_phys (MJ) | T_sum (s) | makespan (s) | nodes | 让行 | 单次 restart 耗时 (s) | **R 次累计耗时 (s)** | f (MJ) |';
    L{end+1} = '|---|---|---|---|---|---|---|---|---|---|---|';
    for k = 1:numel(TAB)
        if ~strcmp(TAB(k).scenario, nm), continue; end
        L{end+1} = sprintf('| %d | %d | %.4f | %.4f | %.1f | %.2f | %d | %d | %.2f | %.1f | %.4f |', ...
            TAB(k).R, TAB(k).success, TAB(k).E_total/1e6, TAB(k).E_phys/1e6, ...
            TAB(k).T_sum, TAB(k).makespan, TAB(k).nodes, TAB(k).n_yield, ...
            TAB(k).time, TAB(k).time_tot, ...
            TAB(k).f/1e6); %#ok<AGROW>
    end
    L{end+1} = '';
    L{end+1} = sprintf('- 不同 `E_obj` 组合数 = **%d / %d 档**；R* = **%d**；f* = %.6f MJ。单次 restart 耗时 %.2f → %.2f s（与 R 无关，是单轮求解时间）；**R 次累计耗时 %.1f → %.1f s（随 R 线性增长）**。', ...
        SC(c).unique_solutions, numel(RGRID), SC(c).R_star, SC(c).f_star/1e6, SC(c).t_min, SC(c).t_max, SC(c).tt_min, SC(c).tt_max);
    L{end+1} = '';
    L{end+1} = '- 逐 restart 的 `E_obj`：';
    L{end+1} = '';
    for k = 1:numel(TAB)
        if ~strcmp(TAB(k).scenario, nm), continue; end
        if isempty(TAB(k).restart_E), continue; end
        L{end+1} = sprintf('  - R=%2d：%s', TAB(k).R, mat2str(round(TAB(k).restart_E*1e6)/1e6, 6)); %#ok<AGROW>
    end
    L{end+1} = '';
end

% ================= 3. 对照 =================
L{end+1} = '## 3. 两条曲线并排';
L{end+1} = '';
L{end+1} = '代理曲线与实测曲线不在同一量纲（前者是无量纲加权和，后者是 J），只可比形状与选点。归一化到各自最小值：';
L{end+1} = '';
L{end+1} = '| N / R | 代理 f(N)/f_min | 实测 f(R)/f_min（low4） | 实测 f(R)/f_min（mid8） | 实测 f(R)/f_min（low12） |';
L{end+1} = '|---|---|---|---|---|';
fmin_p = min(CUR(:,2));
for k = 1:numel(RGRID)
    R = RGRID(k);
    row = sprintf('| %d | %.4f |', R, CUR(R,2)/fmin_p);
    for c = 1:numel(SC)
        idx = find([TAB.R] == R & strcmp({TAB.scenario}, SC(c).name), 1);
        if isempty(idx) || ~TAB(idx).success
            row = [row, ' — |']; %#ok<AGROW>
        else
            fm = min([TAB(strcmp({TAB.scenario},SC(c).name)).f]);
            row = [row, sprintf(' %.4f |', TAB(idx).f/fm)]; %#ok<AGROW>
        end
    end
    L{end+1} = row; %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = sprintf('代理曲线在 N = %d 处取最小；实测曲线在三工况上**逐档完全相同**（表 2.x 的“不同 E_obj 组合数 = 1”）。', OUT.Nproxy_argmin);
L{end+1} = '';

% ================= 4. 选点偏差 =================
L{end+1} = '## 4. 选点偏差与代价';
L{end+1} = '';
L{end+1} = '| 工况 | N*（代理，lon 口径） | R*（实测） | R 上的相对偏差 | 目标值差 | 算力代价 |';
L{end+1} = '|---|---|---|---|---|---|';
for c = 1:numel(SC)
    iref = find(strcmp({PSO.scenario}, SC(c).name) & strcmp({PSO.param},'module-default') & strcmp({PSO.slope_src},'lon'), 1);
    q = PSO(iref);
    L{end+1} = sprintf('| %s | %d | %d | %.1f%% | **%+.6f%%** | 按 N* 执行：%d 次 restart；按 R*：%d 次 ⇒ 算力 ×%.2f |', ...
        SC(c).name, q.N_pso, q.N_meas, 100*q.dev, q.E_dev_pct, q.N_pso, q.N_meas, q.N_pso/max(q.N_meas,1)); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = '---';
L{end+1} = '';

% ================= 5. 三条发现 =================
L{end+1} = '## 5. 三条口径发现（必须先落进正文，否则上面的数字会被误读）';
L{end+1} = '';
L{end+1} = '### 5.1 目标对 R **完全不变**：restart 循环是空操作';
L{end+1} = '';
L{end+1} = '`escbs_solve.m` 的 restart 循环把重排后的 `prio` 通过 `o.prio` 下发给规划器，但 `th_cbs_st*.m` 在 `run_ct` 里一律执行';
L{end+1} = '';
L{end+1} = '```';
L{end+1} = 'prio = ones(1,N);  if isE || useBias, [prio,~] = th_priority(cfg, fleet); end';
L{end+1} = '```';
L{end+1} = '';
L{end+1} = '即 `opt.prio` **从来没有被读过**（`th_cbs_st.m` / `th_cbs_st_exact.m` / `th_cbs_st_dir.m` 三个文件逐行核对，均无 `opt.prio`）。因此第 2..R 轮求解与第 1 轮**逐位相同**：本页所有工况的“逐 restart 的 E_obj”一行里，所有值完全一致。';
L{end+1} = '';
L{end+1} = '- 后果一：实测目标 f(R) 是**常数**，R* 完全由并列时的仲裁规则（`min` 取首个）决定，本表取到 R* = 1。';
L{end+1} = '- 后果二：唯一随 R 变化的是**耗时**（表 2.x 的「R 次累计耗时」列，随 R 线性：low4 0.2→4.5 s、mid8 1.3→26.2 s、low12 10.4→208.7 s）。';
L{end+1} = '- 后果三：论文不能说“能量反馈重排带来收益”——按现实现，它一次也没有生效。要么把 `opt.prio` 接进 `run_ct`（属规划器接口改动，不在本层写入权限内），要么把 R 明确写成“重复执行取最优”的重启次数并承认其目标不变。';
L{end+1} = '';
L{end+1} = '### 5.2 `escbs_calib_interval.m` 从未跑通';
L{end+1} = '';
L{end+1} = sprintf('直接调用（原样，R=[1 2]，low4）得到：`%s`。', OUT.calib_broken);
L{end+1} = '';
L{end+1} = '原因是它读 `r.E_yield` 与 `r.T_sum`，而这两个字段只存在于**路径级老版** `th_cbs_pl.m` 的返回结构里；`escbs_solve` → `th_cbs` → `th_cbs_st` 这条实际链路返回的是 `T_total`，且没有 `E_yield` 字段。⇒ 原稿所谓“离线实测标定”在代码里没有任何产出物（`runs/` 下也没有该表）。本节的实测曲线是本层第一次真正跑出来的。';
L{end+1} = '';
L{end+1} = '### 5.3 式 (45) 把 N 当成**路径长度乘子**，代理的权衡是结构性的伪权衡';
L{end+1} = '';
L{end+1} = '式 (45) 里 `E_N^{(i)} ∝ N(1+0.01N)`：单车能耗随**重排间隔**增长，且是 1% 的二次“拥堵”附加项。但重排间隔不改变任何车的路径长度或载荷，物理上它进不了能耗。式 (46) 于是必然出现“间隔越大越耗能、算力越省”的内点最优——这个内点最优是式 (45) 的建模假设造出来的，不是算法性质。';
L{end+1} = '';
L{end+1} = '另外 `κ_f`（fitness energy scaling coefficient）在正文与附录都没有给出数值，只有“κ_f is a fitness energy scaling coefficient”。代理的 argmin 完全由 `w_e·κ_f/w_c` 这个比值决定，而它不可知：';
L{end+1} = '';
L{end+1} = '| 能量项系数 λ（代码等价 λ = 50：f = 0.5·50/N + 0.5·100·ΣE_N） | 代理 argmin N |';
L{end+1} = '|---|---|';
% 由曲线反解 te(N)，再对任意缩放求 argmin：f = 50/N + λ'·te(N)，代码里 λ' = 0.5*100 = 50
cc = (50 ./ CUR(:,1))';                   % 1x50：50/N
te = (2*CUR(:,2)' - cc) / 100;         % 由 f = 0.5*cc + 0.5*te*100 反解 te(N)
lams = [0.05 0.5 1 5 50 500];
for k = 1:numel(lams)
    fk = 0.5*cc + lams(k)*te;
    [~, im] = min(fk);
    L{end+1} = sprintf('| %g | %d |', lams(k), CUR(im,1)); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = '> λ 在 4 个数量级内变化，代理 argmin 就从 N=50 漂到 N=1，跨越整个候选区间。**即「PSO 选出的 N*」不是一个可复现的量，它依赖一个正文没给的系数。**';
L{end+1} = '';
L{end+1} = '---';
L{end+1} = '';

% ================= 6. 结论 =================
L{end+1} = '## 6. 结论';
L{end+1} = '';
iref0 = find(strcmp({PSO.param},'module-default') & strcmp({PSO.slope_src},'lon') & strcmp({PSO.scenario},'low4'), 1);
q1 = PSO(iref0);
L{end+1} = sprintf('1. **选点偏差**：代理给出 N* = %d（low4；mid8/low12 因车队质量构成不同而分别为 3 / 2，见 §1.1），实测侧 R 上不存在可分辨的最优点（目标恒定）。以“R”计的相对偏差 = %.1f%%；以“目标值”计的劣化 = %+.6f%%（因为目标根本不随 R 变）；**真正的代价是算力：按 N* 执行要跑 %d 次 restart，按 R*=1 只跑 1 次**。', ...
    q1.N_pso, 100*q1.dev, q1.E_dev_pct, q1.N_pso);
L{end+1} = '2. **是否支持“改用离线标定”**：支持，而且理由比“代理不准”更强 ——（i）代理优化的量 `E_N^{(i)} ∝ N(1+0.01N)` 在物理上不成立，其内点最优是建模产物；（ii）代理的 argmin 依赖正文未给值的 `κ_f`，不可复现；（iii）实测目标对 R 完全不变，因此任何“按目标选 R”的方法（含穷举）都得到同一答案，唯一可用的判据是算力 —— 离线标定恰好只需要“算力 × 目标”这张表，而它现在有了。';
L{end+1} = '3. **但离线标定能给出的结论是有限的**：在 restart 不消费 `prio` 的前提下，标定只能把 R 定成“时间预算允许的最小值”。若论文要保留“能量反馈重排”这个机制主张，必须先补一处规划器接口改动（让 `run_ct` 读 `opt.prio`），再重跑本表。这两件事不能混着写。';
L{end+1} = '';
L{end+1} = '> 正文若要保留 PSO 段落，只能写成：“PSO 在本节被当作一次性离线选点工具，我们因此离线枚举全部候选并以其为参照；代理适应式 (45)(46) 的建模假设不适用于重排间隔，故不作为在线组件。”——不能写成“PSO 与枚举一致/接近”，因为目标函数对变量不敏感，二者的一致性无法被检验。';
L{end+1} = '';

txt = strjoin(L, newline);
fid = fopen(fullfile(rd, 'pso_compare.md'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', txt);
fclose(fid);
fprintf('已写 runs/pso_compare.md（%d 行）\n', numel(L));
end
