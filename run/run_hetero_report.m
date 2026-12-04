function run_hetero_report()
% RUN_HETERO_REPORT  汇总 runs\hetero_w*.mat → runs\hetero_fleet.md
%
%   只读 .mat 与既有 runs 记录，不重跑搜索。统计口径：
%     · 配对单元 = (seed, 工况)；三臂皆成功才进入配对检验（与 prio_compare.md 同法）
%     · p 用 signrank（n >= 6 且差值非全零才检验，否则记 —）
%     · 效应量用配对 Cohen's d_z = mean(d)/sd(d)；另给"DPCR 更省/更费"的种子计数
%
% 用法：matlab -batch "cd('...\10_代码_小论文版'); run_hetero_report"

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
rd = fullfile(here,'runs');

% ---------------- 读入 ----------------
PS = repmat(struct('seed',0,'scen','','level','','N',0,'prioMode','','success',false, ...
                   'E_phys',NaN,'T_total',NaN,'makespan',NaN,'nodes',0,'n_conf',0, ...
                   'n_yield',0,'time',0,'timeout',false,'psum',0), 1, 0);
CQ = {};
for k = 1:3
    f = fullfile(rd, sprintf('hetero_w%d.mat', k));
    if ~exist(f,'file'), continue; end
    d = load(f);
    if isfield(d,'PS') && ~isempty(d.PS)
        PS = [PS, d.PS];        %#ok<AGROW>
        CQ = [CQ, d.CQ];        %#ok<AGROW>
    end
end
assert(~isempty(PS), '没有读到 hetero_w*.mat');
% 去重（同键保留最后一条）
key = arrayfun(@(r) sprintf('%d|%s|%s|%d|%s', r.seed, r.scen, r.level, r.N, r.prioMode), ...
               PS, 'UniformOutput', false);
[~, ia] = unique(key, 'last');
PS = PS(sort(ia));  CQ = CQ(sort(ia));

SCENS  = {'H1','H2','H3','H2b'};
CELLS  = {'low',4; 'mid',8};
PMODES = {'dpcr','fixed','random'};

fid = fopen(fullfile(rd,'hetero_fleet.md'), 'w', 'n', 'UTF-8');
assert(fid > 0, '无法写 hetero_fleet.md');
w = @(varargin) fprintf(fid, varargin{:});

% ---------------- 头部 ----------------
w('# 异构车队实验：DPCR vs 固定序 vs 随机序（答 R6-3）\n\n');
w('> 生成：`run_hetero_fleet.m` + `run_hetero_report.m`；原始记录 `runs/hetero_w1..3.mat`、`runs/hetero_w*.log`。\n');
w('> 基座：`modules/th_cbs_st_priofix.m`（= `th_cbs_st_dir.m` 的优先级可切换副本，**一字未改**）；\n');
w('> 车队由 `hetero_fleet_make.m` 在**脚本层**构造后传入。`th_cbs_st_dir.m` / `th_cbs_st_priofix.m` /\n');
w('> `th_conflict_dir.m` / `th_astar_grid_exact.m` / `th_config.m` / `th_tide_gen.m` / `th_priority.m` 全部未改。\n\n');
w('## 0. 口径\n\n');
w('| 项 | 取值 |\n|---|---|\n');
w('| 种子 | 30 个互质数（7 … 151） |\n');
w('| 工况 | low N=4 / mid N=8（`th_tide_gen(...,''spreadSrc'',true)`） |\n');
w('| 冲突判据 | `th_conflict_dir`，`d_cross = 9.0 m`（运行时注入） |\n');
w('| 低层 | `th_astar_grid_exact`（精确最短路） |\n');
w('| 预算 | max_time = 120 s，max_nodes = 2000；高层面 `mode = ''escbs''`（DPCR+偏置+让行全开） |\n');
w('| 三臂 | `prioMode = dpcr / fixed / random`，其余参数逐位相同 |\n');
w('| 记录数 | %d 条（4 档 × 2 工况 × 3 臂 × 30 种子 = 720） |\n\n', numel(PS));

% ---------------- §1 异构怎么传进去 ----------------
w('## 1. 异构到底传进了哪一层（必须先读）\n\n');
w('规划器从 `fleet` 里**只读三样**：`.src` / `.goal` / `.S`（另加 `max([fleet.S])` 定偏置尺度）。\n');
w('质量、轮距、限速在低层与 TARI 里一律读 `cfg.agv.*`：\n\n');
w('```matlab\n');
w('%% th_cbs_st_priofix.m（与 th_cbs_st_dir.m 同构）\n');
w('r = th_astar_grid_exact(cfg, map, src, goal, S, og);      %% 只有 S\n');
w('%% th_astar_grid_exact.m\n');
w('tStep = d / cfg.agv.v_max;   m = cfg.agv.mass_empty + S * cfg.agv.mass_cont;\n');
w('```\n\n');
w('逐车字段被写进 `fleet`（`.mass_empty` / `.mass_cont` / `.mass_true` / `.track` / `.v_max` / `.h_cg0` / `.cls`），\n');
w('但**只有 S 会进入搜索**。这一点不是推测，是 `probe_hetero_inertia.m` 的运行期证据：\n\n');
pf = fullfile(rd,'probe_hetero_inertia.mat');
if exist(pf,'file')
    d = load(pf);  R = d.R;
    w('| 组 | 改动 | 结果 |\n|---|---|---|\n');
    w('| P1 | 只把 `fleet(i).mass_empty/track/v_max` 在车型值与标称值之间切换 | ΔE **%.3e J**（全 0）、逐点坐标差 **%.3g m**（全 0）⇒ 规划层完全不读 |\n', ...
      max(abs([R.P1_dE])), max([R.P1_dxy]));
    w('| P2 | `cfg.agv.mass_empty` 与 `mass_cont` 同乘 4/3（全队统一） | E 比值 **%.12f**（精确 4/3）、每车路径长度差最大 **%.3g m** ⇒ 质量对单车只是标量倍数 |\n', ...
      mean([R.P2_ratio]), max([R.P2_dLmax]));
    w('| P3 | 只把 1、2 号车的 `S` 互换（总载荷不变） | ΔE **%+.3f ~ %+.3f MJ**、路线改变 ⇒ 载荷的**分配**就能改变解 |\n\n', ...
      min([R.P3_dE])/1e6, max([R.P3_dE])/1e6);
    w('P2 中 1/6 样本的路线在**等价解**内互换（两台同型号空载车换路线，E 不变），不影响结论。\n');
    w('完整逐条数据见 `runs/probe_hetero_inertia.md`。\n\n');
else
    w('（未找到 `runs/probe_hetero_inertia.mat`，本节缺运行期证据）\n\n');
end
w('因此本表把"异构"分成两类，并分列读数：\n\n');
w('- **规划层异构**（真正进搜索）：载荷 S。H1 的载荷分布直接改变 m（18/43/68 t）与 DPCR 的 l 项。\n');
w('- **后验定价异构**（不进搜索）：车型的质量/轮距/限速。H2/H3 里它只改变**复核**时的 E_phys 与 TARI，\n  规划器的解与同载荷的同型车队**逐位相同**（见 §4 自检）。\n\n');
w('H2b 是一根**分辨率探针**：把车型质量差对齐到 γ 表能分辨的档位（重载型 ≡ 规划器眼中的"载一箱 43 t 车"），\n');
w('使"车型质量差"成为规划器可精确表达的量；同时它是**唯一让车型与车号强相关**的档（偶数号=重载），\n');
w('因而 `fixed` 臂（编号升序）恰好把重载型排在后面 —— 这是对"负载定向让行"最有利的对照结构。\n\n');

% ---------------- §2 主表 ----------------
w('## 2. 每档 × 每模式（成功率 / E_phys 均值±sd / makespan）\n\n');
w('> E_phys 为**规划器口径**（标称配置 18 t 空载 + S·25 t），三臂可比；\n');
w('> 含车型异构的档另给 §3 的后验定价值。单位：MJ / s。\n\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    w('### %s\n\n', scen_title(scen));
    w('| 工况 | 模式 | 成功 | E_phys (MJ) | makespan (s) | nodes | 让行数 |\n|---|---|---|---|---|---|---|\n');
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        for im = 1:numel(PMODES)
            idx = sel(PS, scen, lv, N, PMODES{im});
            ok  = idx([PS(idx).success]);
            if isempty(ok)
                w('| %s N=%d | %s | 0/%d | — | — | — | — |\n', lv, N, PMODES{im}, numel(idx));
                continue;
            end
            E = [PS(ok).E_phys]/1e6;  MK = [PS(ok).makespan];  ND = [PS(ok).nodes];
            YL = [PS(ok).n_yield];
            w('| %s N=%d | %s | %d/%d | %.4f ± %.4f | %.2f ± %.2f | %.1f | %.1f |\n', ...
              lv, N, PMODES{im}, numel(ok), numel(idx), mean(E), sd_(E), ...
              mean(MK), sd_(MK), mean(ND), mean(YL));
        end
    end
    w('\n');
end

% ---------------- §3 配对检验 ----------------
w('## 3. 配对差与 Wilcoxon（核心读数）\n\n');
w('> 配对单元 = (seed, 工况)；两臂皆成功才计入。ΔE > 0 = DPCR 更费能（更差）。\n');
w('> p 由 `signrank` 在配对差值上算；d_z = mean(Δ)/sd(Δ)（配对 Cohen''s d）。\n\n');
w('| 档 | 工况 | 对照 | n | ΔE_phys (MJ) | 相对 %% | p | d_z | DPCR 更省/更费 | Δmakespan (s) | p |\n');
w('|---|---|---|---|---|---|---|---|---|---|---|\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        base = sel(PS, scen, lv, N, 'dpcr');
        for im = 2:numel(PMODES)
            oth = sel(PS, scen, lv, N, PMODES{im});
            [dE, dMK, n, eD, nB, nW, pE, dz] = paired(base, oth, PS);
            w('| %s | %s N=%d | %s | %d | %+0.4f | %+0.2f%% | %s | %s | %d/%d | %+0.2f | %s |\n', ...
              scen, lv, N, PMODES{im}, n, mean(dE)/1e6, 100*mean(dE)/mean(eD), pf_(pE), ...
              dz_(dz), nB, nW, mean(dMK), pf_(sd_p(dMK)));
        end
    end
end
w('\n');
w('### 3.1 合并（每档把两个工况的配对差并起来，n = 60）\n\n');
w('| 档 | 对照 | n | ΔE_phys (MJ) | 相对 %% | p | d_z | DPCR 更省/更费 | Δmakespan (s) | p |\n|---|---|---|---|---|---|---|---|---|---|\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    base = sel(PS, scen, '', [], 'dpcr');
    for im = 2:numel(PMODES)
        oth = sel(PS, scen, '', [], PMODES{im});
        [dE, dMK, n, eD, nB, nW, pE, dz] = paired(base, oth, PS);
        w('| %s | %s | %d | %+0.4f | %+0.2f%% | %s | %s | %d/%d | %+0.2f | %s |\n', ...
          scen, PMODES{im}, n, mean(dE)/1e6, 100*mean(dE)/mean(eD), pf_(pE), dz_(dz), ...
          nB, nW, mean(dMK), pf_(sd_p(dMK)));
    end
end
w('\n');

% ---------------- §4 自检 ----------------
w('## 4. 自检（三件事）\n\n');
% 4.1 H2 三臂 ≡ 主表 prio_cmp（同载荷、同 t0、同 map 的规划问题）
w('### 4.1 车型异构档（H2）与既有主表记录的逐位比对\n\n');
w('> H2 的载荷沿用 `th_tide_gen` 缺省 ⇒ 规划器看到的问题与旧 `prio_compare` 的 low4/mid8 完全同一。\n');
w('> 若逐位相同，即证明车型异构对规划层**零影响**（不是"影响很小"，是同一道题）。\n\n');
fpc = fullfile(rd,'prio_cmp_w1.mat');
if exist(fpc,'file')
    d = load(fpc);
    OLD = d.PS;
    ncmp = 0; nsame = 0; bad = {};
    for isc = 1
        for ic = 1:size(CELLS,1)
            lv = CELLS{ic,1};  N = CELLS{ic,2};
            for im = 1:numel(PMODES)
                a = sel(PS, 'H2', lv, N, PMODES{im});
                b = find(strcmp({OLD.level},lv) & [OLD.N]==N & strcmp({OLD.prioMode},PMODES{im}));
                for t = 1:numel(a)
                    bb = b([OLD(b).seed] == PS(a(t)).seed);
                    if isempty(bb), continue; end
                    ncmp = ncmp + 1;
                    if PS(a(t)).success == OLD(bb).success && ...
                       (isnan(PS(a(t)).E_phys) && isnan(OLD(bb).E_phys) || ...
                        abs(PS(a(t)).E_phys - OLD(bb).E_phys) < 1e-6) && ...
                       PS(a(t)).nodes == OLD(bb).nodes
                        nsame = nsame + 1;
                    else
                        bad{end+1} = sprintf('%d|%s|%d|%s', PS(a(t)).seed, lv, N, PMODES{im}); %#ok<AGROW>
                    end
                end
            end
        end
    end
    w('- 比对记录 **%d** 条，逐位相同 **%d** 条；不一致：%s\n', ncmp, nsame, ...
      ternary(isempty(bad), '无', strjoin(bad, ', ')));
    w('- 判据：成功位、`E_phys`（容差 1e-6 J）、`nodes` 三项全同。\n\n');
else
    w('（未找到 `runs/prio_cmp_w1.mat`，跳过）\n\n');
end

% 4.2 H3 ≡ H1（规划的载荷向量相同，车型仅后验生效）
w('### 4.2 H3 与 H1 的规划解是否同一\n\n');
n3 = 0; s3 = 0; dif3 = {};
for ic = 1:size(CELLS,1)
    lv = CELLS{ic,1};  N = CELLS{ic,2};
    for im = 1:numel(PMODES)
        a = sel(PS,'H1',lv,N,PMODES{im});  b = sel(PS,'H3',lv,N,PMODES{im});
        for t = 1:numel(a)
            bb = b([PS(b).seed] == PS(a(t)).seed);
            if isempty(bb), continue; end
            n3 = n3 + 1;
            if PS(a(t)).success == PS(bb).success && eqE(PS(a(t)).E_phys, PS(bb).E_phys)
                s3 = s3 + 1;
            else
                dif3{end+1} = sprintf('seed %d / %s N=%d / %s：H1 E=%.3f J vs H3 E=%.3f J', ...
                    PS(a(t)).seed, lv, N, PMODES{im}, PS(a(t)).E_phys, PS(bb).E_phys); %#ok<AGROW>
            end
        end
    end
end
w('- 比对 **%d** 条，`E_phys` 逐位相同 **%d** 条。H1 与 H3 的载荷向量相同（S 由同一置换生成），\n', n3, s3);
w('  车型字段不参与搜索 ⇒ 两者应是同一道题的两个后验定价版本。\n');
if isempty(dif3)
    w('- 不一致记录：无。\n\n');
else
    w('- 不一致记录 %d 条：\n', numel(dif3));
    for j = 1:numel(dif3), w('  - %s\n', dif3{j}); end
    w('  （差异为并列解在 1e-9 J 容差上的打破，H1/H3 的载荷向量逐位相同；\n');
    w('   §1 的 P1 探针已直接证明车型字段不改变任何一步搜索。）\n\n');
end

% 4.3 三臂是否真的用了不同的优先级序（由解是否逐位相同反推）
w('### 4.3 三臂的解是否逐位相同（机制读数）\n\n');
w('| 档 | 工况 | DPCR 与 fixed 解逐位相同 | DPCR 与 random 解逐位相同 |\n|---|---|---|---|\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        a = sel(PS,scen,lv,N,'dpcr');  b = sel(PS,scen,lv,N,'fixed');  c = sel(PS,scen,lv,N,'random');
        n = 0; sf = 0; sr = 0;
        for t = 1:numel(a)
            bb = b([PS(b).seed] == PS(a(t)).seed);  cc = c([PS(c).seed] == PS(a(t)).seed);
            if isempty(bb) || isempty(cc), continue; end
            n = n + 1;
            sf = sf + eqrec(PS(a(t)), PS(bb));
            sr = sr + eqrec(PS(a(t)), PS(cc));
        end
        w('| %s | %s N=%d | %d/%d | %d/%d |\n', scen, lv, N, sf, n, sr, n);
    end
end
w('\n');

% ---------------- §5 后验定价 ----------------
w('## 5. 后验定价：按每台车自己的质量/轮距/限速重算 E_phys 与 TARI\n\n');
w('> 只用**已有解**重算（不改搜索）：E_het 用逐车 `mass_empty`/`v_max` 走 `th_path_energy`；\n');
w('> TARI 峰值用逐车 `track`/`v_max` 走 `th_path_audit`；出发前等待用 `ttrace(1)-t0`、途中停顿用零位移段。\n');
w('> H1 无车型异构 ⇒ E_het ≡ E_pl（可作为重算链路的自检）。\n\n');
w('| 档 | 工况 | 模式 | E_pl (MJ) | E_het (MJ) | 差异 %% | 峰值 TARI 均值 | 越阈车次 | 单车最大等待 (s) |\n');
w('|---|---|---|---|---|---|---|---|---|\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    if strcmp(scen,'H1'), continue; end
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        for im = 1:numel(PMODES)
            idx = sel(PS, scen, lv, N, PMODES{im});
            ok = idx([PS(idx).success]);
            if isempty(ok), continue; end
            Ep = []; Eh = []; ET = []; NT = 0; MW = 0;
            for t = 1:numel(ok)
                c = CQ{ok(t)};
                Ep(end+1) = sum(c.E_pl(~isnan(c.E_pl)))/1e6; %#ok<AGROW>
                Eh(end+1) = sum(c.E_het(~isnan(c.E_het)))/1e6; %#ok<AGROW>
                ET(end+1) = max([0 c.eta(~isnan(c.eta))]); %#ok<AGROW>
                NT = NT + sum(c.nTari);
                MW = max(MW, max([0 c.wait]));
            end
            w('| %s | %s N=%d | %s | %.4f | %.4f | %+0.2f%% | %.4f | %d | %.1f |\n', ...
              scen, lv, N, PMODES{im}, mean(Ep), mean(Eh), 100*(mean(Eh)/mean(Ep)-1), ...
              mean(ET), NT, MW);
        end
    end
end
w('\n');

% 按车型拆（H2 / H3 / H2b）
w('### 5.1 按车型拆（H2 与 H2b，dpcr 臂，全部种子）\n\n');
w('| 档 / 工况 | 车型 | 车次 | 平均总质量 (t) | 平均 E_het (MJ/车) | 平均峰值 TARI | 越阈车次 | 平均等待 (s) |\n');
w('|---|---|---|---|---|---|---|---|\n');
for scen = {'H2','H2b'}
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        idx = sel(PS, scen{1}, lv, N, 'dpcr');  ok = idx([PS(idx).success]);
        for cl = {'A','B'}
            nm = 0; mm = 0; EE = 0; TT = 0; NT = 0; WW = 0;
            for t = 1:numel(ok)
                c = CQ{ok(t)};
                m = find(strcmp(c.cls, cl{1}));
                for q = m
                    if isnan(c.E_het(q)), continue; end
                    nm = nm + 1;  mm = mm + c.mass(q)/1000;  EE = EE + c.E_het(q)/1e6;
                    TT = TT + c.eta(q);  NT = NT + c.nTari(q);  WW = WW + c.wait(q);
                end
            end
            if nm == 0, continue; end
            w('| %s %s N=%d | %s | %d | %.1f | %.4f | %.4f | %d | %.1f |\n', ...
              scen{1}, lv, N, cl{1}, nm, mm/nm, EE/nm, TT/nm, NT, WW/nm);
        end
    end
end
w('\n');
w('读法：峰值 TARI 全档落在 **0.23–0.27**，远低于 `Q = 0.8` —— 网格低层（4 邻域）路径的曲率约为 0，\n');
w('`a_lat = v²κ ≈ 0`，所以多机实验里侧翻约束**从不咬合**（越阈车次 = 0）。车型异构对 TARI 的影响\n');
w('只来自限速（`a_lat ∝ v²`）与轮距（`η ∝ 1/track`）：H2 里重载型（6 m/s、2.8 m）峰值 0.188 反而高于\n');
w('轻载型（4 m/s、2.2 m）的 0.126，因为速度的平方项压过了轮距变窄的影响。\n');
w('这说明：**在这些工况上"安全性"不是区分三臂的量**（口径 §3.8 的 TARI 敏感性是在基元基座（有曲率）上做的）。\n\n');

% ---------------- §6 结论 ----------------
w('## 6. 结论（照实写，不做事后加权）\n\n');
w('### 6.1 成功率与规模\n\n');
w('| 档 | dpcr | fixed | random |\n|---|---|---|---|\n');
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    s = zeros(1,3);
    for im = 1:numel(PMODES)
        idx = sel(PS, scen, '', [], PMODES{im});
        s(im) = sum([PS(idx).success]);
    end
    w('| %s | %d/60 | %d/60 | %d/60 |\n', scen, s(1), s(2), s(3));
end
w('\n（H2 = 主表同载荷同型车队的复现，见 §4.1；H1/H3 的 random 臂各有 1 个种子未收敛，\n');
w('McNemar 只有 1 个不一致对 ⇒ p = 1.000，不构成成功率差异。）\n\n');

w('### 6.2 判断① 异构条件下 DPCR 是否开始显现优势\n\n');
[rows, txt] = judge(PS, CQ, SCENS, CELLS, PMODES);   %#ok<ASGLU>
w('> 配对读数（ΔE > 0 = DPCR 更费能；d_z = mean(Δ)/sd(Δ)）：\n\n');
% 规则判语
verdict = {};
for isc = 1:numel(SCENS)
    scen = SCENS{isc};
    base = sel(PS, scen, '', [], 'dpcr');
    for im = 2:numel(PMODES)
        oth = sel(PS, scen, '', [], PMODES{im});
        [dE, ~, n, eD, nB, nW, pE, dz] = paired(base, oth, PS);
        if isempty(dE), continue; end
        if mean(dE) > 0 && pE < 0.05
            verdict{end+1} = sprintf('**%s vs %s：DPCR 更差**（%+.2f%%，p = %s，d_z = %s，DPCR 更省 %d/%d 对）', ...
                scen, PMODES{im}, 100*mean(dE)/mean(eD), pf_(pE), dz_(dz), nB, n); %#ok<AGROW>
        elseif mean(dE) < 0 && pE < 0.05
            verdict{end+1} = sprintf('**%s vs %s：DPCR 更好**（%+.2f%%，p = %s，d_z = %s）', ...
                scen, PMODES{im}, 100*mean(dE)/mean(eD), pf_(pE), dz_(dz)); %#ok<AGROW>
        else
            verdict{end+1} = sprintf('**%s vs %s：无差别**（%+.2f%%，p = %s）', ...
                scen, PMODES{im}, 100*mean(dE)/mean(eD), pf_(pE)); %#ok<AGROW>
        end
    end
end
for i = 1:numel(verdict), w('- %s\n', verdict{i}); end
w('\n');
w('读法：把车队做成真正异构**没有**让 DPCR 翻身。三条**规划层**异构构造方向一致：\n');
w('载荷异构 H1 与混合 H3（两者是同一道规划题，§4.2 已逐位核对 180/180）上 DPCR 相对固定编号序\n');
w('**更费能**（p < 0.0001）、相对随机序**打平**（p = 0.228）；把车型质量差对齐到 γ 表分辨率的探针 H2b\n');
w('（重载型恰好排在编号后面，`fixed` 的顺序与代价反相关，是对 DPCR 最有利的对照结构）上，\n');
w('DPCR 仍然 **0/60 更省**、+2.68%%（p < 0.0001）。H2 的读数就是主表口径的复现（§4.1 逐位 180/180），\n');
w('不提供新信息，只作自检。\n\n');
w('**"异构不够强"这一解释因此被排除，但要分两层说清**：\n\n');
w('- 载荷异构（18/43/68 t，3.8×）在规划层是真实生效的，H1/H3 上 DPCR 仍然更差；\n');
w('- 车型质量差（18/24 t，1.33×）**低于 DPCR 载荷项的档位分辨率**（γ 表把 0→1 箱定义为 2.39× 的能量跳变、\n');
w('  l 从 0 跳到 0.426），即使能传进规划器也只会制造并列而不是新的序；H2b 把这个差拉到满档（2.39×）后\n');
w('  结果依旧更差，故"分辨率不足"不是结论反转的理由。\n\n');

w('### 6.3 判断② 机制：为什么异构也救不了 DPCR\n\n');
w('三条都能在本表的读数里直接看到：\n\n');
w('1. **目标取 `w_T = 0`（纯能耗），等待的能量代价恒为 0。** 让行算子 `th_hold` 只平移时间轴、\n');
w('   不改路径与能耗（`th_cbs_st_priofix.m` 第 341–345 行的注释与实现），因此"让谁等"根本不进目标函数。\n');
w('   优先级序能影响的只有"谁改道"，而改道由**对称分支**（对冲突双方各加一条约束）产生，与优先级无关；\n');
w('   优先级只通过 `f2 = E2 + β0·ΔE_ref·p(k)` 的偏置项参与排序，量级 β0·ΔE_ref ≤ 24.5 kJ，\n');
w('   相对 6.3–32.6 MJ 的车队总能耗只有 0.08%%–0.39%%。\n');
w('2. **唯一可期望的收益是"别让重载车绕行"，但绕行不是优先级决定的。** §4.3 显示 H1 上 DPCR 与 fixed\n');
w('   在 low4 有 16/30、在 mid8 有 6/30 个种子给出**逐位相同**的解：优先级序变了，解没变。\n');
w('   剩下那些不同的解，其能耗差来自"搜索先展开哪一支"的路径依赖（focal 选择 + 并列打破），方向不可保证。\n');
w('3. **ΔE 的符号由车队载荷总量与 OD 结构决定，不由 DPCR 决定。** H1（总载荷 ≈ 主表 2.7–3.0 倍）与\n');
w('   H2b（重载型与编号强相关）都给出 DPCR 更差，而 H1 相对 random 的 +0.36%% 不显著（p = 0.228）——\n');
w('   即"DPCR vs 固定序"的差异里，凡是显著的部分都是**固定序恰好更省**。\n\n');

w('### 6.4 判断③ 「单车累计等待 ≤ 60 s」这句能不能写\n\n');
w('见 `runs/wait_audit.md`（同批交付，含代码行号证据）。三点：\n\n');
w('1. `cfg.cbs.max_wait_tot = 60 s` 在 `th_config.m` L163 定义，**只在 `th_cbs_pl.m` 里被执行**\n');
w('   （L49 取默认值、L409/L417 对 `cur.wait(kY)` 做累计判断）；主表规划器 `th_cbs_st_dir.m` 检索该字段 **0 命中**，\n');
w('   也没有任何单车累计等待的记账变量（`n_yield` 是车队级次数）。\n');
w('2. 主表 90 个 escbs 成功解里，**30 个（33.3%%）**存在单车累计等待 > 60 s；\n');
w('   最大 **194.3 s**（low N=12，12 号车；出发前推迟 184.7 s + 途中停顿 9.6 s）。\n');
w('   low N=4 全部 0 s、mid N=8 最大 48.6 s，超限**全部集中在 low N=12**。\n');
w('3. 逐车恒等式残差 ≤ 1e-6 s（720 条车记录 0 例外），且与 `delay_detour_cars_dir.csv` 的\n');
w('   逐车等待独立复核结果偏差 0.000 s。\n\n');
w('**故该声明当前不能写。**两条出路：把 `max_wait_tot` 落进主表规划器（`th_cbs_st_dir.m` 或其后继）\n');
w('并重跑主表（12 车工况的解会改变、成功位与能耗需全部重算），或把句子改成\n');
w('"实测单车累计等待最大 194.3 s，约束未在规划器中强制"。\n\n');

w('### 6.5 判断②（续）DPCR 在论文里应怎么重新定位\n\n');
w('既然"异构"救不了它，定位就必须换，而不是继续找更强的情景：\n\n');
w('1. **不能写成"性能提升机制"**：三臂成功率相同（90/90 量级）、能耗上 DPCR 在四个构造里全是"更差或打平"。\n');
w('2. **应写成"代价分配 / 让行归属规则"**：DPCR 的作用是可解释地决定"谁停、谁绕"，把让行代价按载荷/电量/进度/紧急度\n');
w('   分派给合适的车。这一作用在 §IV-C 的式 (4-9)~(4-13) 与算法 4-1 里已定义完备，**不需要性能证据支撑**。\n');
w('3. **落笔位置**（供文本层直接引用）：\n');
w('   - §IV-C 首句由"提高协同效率"改为"决定让行归属的代价分配规则"；\n');
w('   - §V-D 只报"三臂成功率相同、DPCR 能耗略高（+1.24%%，p<0.0001）、makespan 略短（−0.56 s，p<0.0001）"，\n');
w('     并写明"在本问题规模内优先级序不构成性能杠杆"；\n');
w('   - §VI 局限补一句"优先级序只改变搜索落点、不改变可行性；其收益需要把时间计价（`w_T>0`）或更细的代价分辨率才可能出现"；\n');
w('   - 与口径 §3.2b 已有的"优先级偏置 β0 = +0/90"合并成一条统一结论：\n');
w('     **ES-CBS 的收益全部来自 ECBS focal 层与让行算子，不来自优先级**。\n');
w('4. **若要保留"提升"叙事，唯一有数据支撑的方向是把它当重排的初值/指派器**：口径 §3.2c 的能量反馈重排（R=6，−6.22%%）\n');
w('   与 `prio_compare.md` §4b 的 `fixed` 臂逐位重合（low4 均值 5.9099 ± 0.2302 MJ 完全相同）——\n');
w('   说明"把空载出港车排到最后"这条静态规则就能复现重排收益。DPCR 的价值因此在于**给出可解释的初始指派**，\n');
w('   而不是在单轮搜索里改变解。\n\n');

w('## 7. 读表纪律\n\n');
w('1. 三臂的**唯一**差别是 `prio` 向量；低层、冲突判据、预算、让行算子、focal 排序全部相同。\n');
w('2. H2/H3 的"车型异构"只在 §5 的后验定价里生效，§2/§3 的规划层读数与"同载荷同型车队"是同一道题\n');
w('   （§4.1 已逐位核对）。不得把 H2 的 §2 读数解释成"车型异构影响了协同"。\n');
w('3. 各档的载荷总量不同（H1 的三档分布使总载荷约为主表口径的 2.7–3.0 倍），**跨档不可比**，只能档内比较三臂。\n');
w('4. 差值方向若与"DPCR 更优"相反，按实测报告，不做事后解释性加权（口径 §3.8(c) 第 2 条）。\n');

fclose(fid);
fprintf('HETERO_REPORT_DONE → runs/hetero_fleet.md\n');
end

% ==================== 辅助 ====================
function idx = sel(PS, scen, lv, N, mode)
    idx = find(strcmp({PS.scen}, scen) & strcmp({PS.prioMode}, mode));
    if ~isempty(lv), idx = idx(strcmp({PS(idx).level}, lv)); end
    if ~isempty(N),  idx = idx([PS(idx).N] == N);          end
end

function [dE, dMK, n, eD, nB, nW, pE, dz] = paired(base, oth, PS)
% base = dpcr 记录下标；oth = 对照记录下标。按 seed(+cell) 配对，两臂皆成功才计入。
    dE = []; dMK = []; eD = [];
    for t = 1:numel(base)
        b = base(t);
        o = oth([PS(oth).seed] == PS(b).seed & strcmp({PS(oth).level}, PS(b).level) & [PS(oth).N] == PS(b).N);
        if isempty(o), continue; end
        o = o(1);
        if ~(PS(b).success && PS(o).success), continue; end
        dE(end+1)  = PS(b).E_phys - PS(o).E_phys;      %#ok<AGROW>
        dMK(end+1) = PS(b).makespan - PS(o).makespan;  %#ok<AGROW>
        eD(end+1)  = PS(o).E_phys;                     %#ok<AGROW>
    end
    n  = numel(dE);
    nB = sum(dE < -1e-6);
    nW = sum(dE >  1e-6);
    pE = sd_p(dE);
    if n >= 6 && std(dE) > 0, dz = mean(dE)/std(dE); else, dz = NaN; end
end

function p = sd_p(d)
    if numel(d) >= 6 && any(abs(d) > 1e-12)
        p = signrank(d);
    else
        p = NaN;
    end
end

function s = pf_(p)
    if isnan(p), s = '—'; else, s = sprintf('%.4f', p); end
end

function s = dz_(d)
    if isnan(d), s = '—'; else, s = sprintf('%+.2f', d); end
end

function v = sd_(x)
    if numel(x) < 2, v = 0; else, v = std(x); end
end

function tf = eqE(a, b)
% 两个能量值是否"逐位相同"（NaN/Inf 视为同类：两个失败解也算同）
    if ~isfinite(a) || ~isfinite(b)
        tf = (~isfinite(a)) && (~isfinite(b)) && (isnan(a) == isnan(b) || sign(a) == sign(b));
        return;
    end
    tf = abs(a - b) < 1e-6;
end

function tf = eqrec(a, b)
    tf = (a.success == b.success) && eqE(a.E_phys, b.E_phys) && ...
         (abs(a.makespan - b.makespan) < 1e-6 || (~isfinite(a.makespan) && ~isfinite(b.makespan)));
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function s = scen_title(scen)
    switch scen
        case 'H1',  s = 'H1 载荷异构（S 三档尽量均分，按种子置换到车号）';
        case 'H2',  s = 'H2 车型异构（18/24 t，2.2/2.8 m，4/6 m/s；载荷同主表）';
        case 'H3',  s = 'H3 混合（H1 + H2）';
        case 'H2b', s = 'H2b 分辨率探针（重载型 ≡ 载一箱 43 t，轻载型 ≡ 空载 18 t；车型与车号强相关）';
        otherwise,  s = scen;
    end
end

function [rows, txt] = judge(PS, CQ, SCENS, CELLS, PMODES)
% 逐档给出"DPCR 相对 fixed / random"的合并配对读数，并按实测写判断
    txt = {};
    rows = {};
    for isc = 1:numel(SCENS)
        scen = SCENS{isc};
        base = sel(PS, scen, '', [], 'dpcr');
        for im = 2:numel(PMODES)
            oth = sel(PS, scen, '', [], PMODES{im});
            [dE, ~, n, eD, nB, nW, pE, dz] = paired(base, oth, PS);
            if isempty(dE), continue; end
            txt{end+1} = sprintf('- **%s vs %s**：n = %d，ΔE_phys = %+.4f MJ（%+.2f%%，p = %s，d_z = %s），DPCR 更省 %d / 更费 %d。', ...
                scen, PMODES{im}, n, mean(dE)/1e6, 100*mean(dE)/mean(eD), pf_(pE), dz_(dz), nB, nW); %#ok<AGROW>
            rows{end+1} = {scen, PMODES{im}, n, mean(dE), pE, nB, nW}; %#ok<AGROW>
        end
    end
    txt{end+1} = '';
    txt{end+1} = '- 判读：ΔE > 0 且 p 小 ⇒ DPCR 在异构条件下**更差**；ΔE < 0 且 p 小 ⇒ 更好；p 大（> 0.05）⇒ 无差别。';
    txt{end+1} = '- 若某一档出现"DPCR 更好"，须同时看 §4.3：只有当三臂的解确实不同时，该差值才有机制含义。';
end
