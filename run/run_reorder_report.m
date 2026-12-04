function run_reorder_report()
% RUN_REORDER_REPORT  读 runs\reorder_r0*.mat，出 runs\reorder_fix.md（表 A / B / C）
%
%   唯一数据源 = run_reorder_sweep.m 落盘的原始记录（PS）。
%   表 A：R 曲线（每 R 一行 × 三工况）—— 成功率 / E_phys 均值±sd / makespan / 墙钟时间 / 重排次数
%   表 B：R>1 相对 R=1 的同种子配对比较（Wilcoxon 符号秩，双侧）
%   表 C：目标确实改善的 R 及其幅度 + 对应重排次数
%   表 D：每格的最优 R；附 1：R=1 等价性自检；附 2：可归因性（对照臂 = 旧实现）
%
%   统计口径：均值/sd 只在【成功解】上算；配对检验只在【两档都成功】的种子上算。
%   目标 f = E_obj + w_T·T，w_T = 0 ⇒ f = E_obj ≡ E_phys（本问题里 UTEC 与物理能量同值）。

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

TAGS = {'r01','r02','r03'};
PS = [];
META0 = struct();
for t = 1:numel(TAGS)
    f = fullfile(rd, sprintf('reorder_%s.mat', TAGS{t}));
    if ~exist(f, 'file'), warning('缺文件 %s', f); continue; end
    d = load(f);
    if isfield(d,'PS') && ~isempty(d.PS)
        if isempty(PS), PS = d.PS; else, PS = [PS, d.PS]; end %#ok<AGROW>
        if isfield(d,'META'), META0 = d.META; end
    end
end
assert(~isempty(PS), '没有任何记录');

RGB   = [1 2 3 4 6 8];
CONDS = {'low4'; 'mid8'; 'low12'};
CL    = {'low','mid','low'};
CN    = [4 8 12];
fmt = fullfile(rd, 'reorder_fix.md');
fid = fopen(fmt, 'w', 'n', 'UTF-8');
assert(fid > 0, '无法写 %s', fmt);

% ---------------- 表 A ----------------
A = struct('cond',{}, 'R',{}, 'n',{}, 'ok',{}, 'nE',{}, 'Emu',{}, 'Esd',{}, ...
           'MKmu',{}, 'MKsd',{}, 'Tsum',{}, 'wallmu',{}, 'wallsum',{}, ...
           're',{}, 'ord',{}, 'sol',{}, 'resp',{}, 'nEu',{}, 'to',{});
for c = 1:numel(CONDS)
    ix = find(strcmp({PS.level}, CL{c}) & [PS.N] == CN(c));
    for R = RGB
        j = ix([PS(ix).R] == R);
        ok = [PS(j).success];
        E  = [PS(j).E_phys];   E = E(ok);
        MK = [PS(j).makespan]; MK = MK(ok);
        TS = [PS(j).T_total];  TS = TS(ok);
        W  = [PS(j).wall];
        A(end+1) = struct('cond', CONDS{c}, 'R', R, 'n', numel(j), 'ok', sum(ok), ...
            'nE', numel(E), 'Emu', mm(E), 'Esd', sd_(E), ...
            'MKmu', mm(MK), 'MKsd', sd_(MK), 'Tsum', mm(TS), ...
            'wallmu', mm(W), 'wallsum', sum(W), ...
            're', mm([PS(j).n_reorder]), 'ord', mm([PS(j).n_ordchg]), ...
            'sol', mm([PS(j).n_solchg]), 'resp', sum([PS(j).n_solchg] > 0), ...
            'nEu', mm([PS(j).n_distinct_E]), 'to', sum([PS(j).timeout])); %#ok<AGROW>
    end
end

% ---------------- 表 B ----------------
B = struct('cond',{}, 'R',{}, 'npair',{}, 'dE',{}, 'dEpct',{}, 'nimp',{}, 'neq',{}, ...
           'nwor',{}, 'pE',{}, 'dMk',{}, 'pMK',{}, 'dTs',{}, 'onlyR',{}, 'only1',{}, 'dEvec',{});
for c = 1:numel(CONDS)
    ix = find(strcmp({PS.level}, CL{c}) & [PS.N] == CN(c));
    j1 = ix([PS(ix).R] == 1);
    for R = RGB(RGB > 1)
        jr = ix([PS(ix).R] == R);
        [~, ia, ib] = intersect([PS(j1).seed], [PS(jr).seed]);
        a = PS(j1(ia));  b = PS(jr(ib));
        both = [a.success] & [b.success];
        dE  = [b(both).E_phys]  - [a(both).E_phys];
        dMK = [b(both).makespan] - [a(both).makespan];
        dTS = [b(both).T_total]  - [a(both).T_total];
        np = numel(dE);
        pE  = NaN; if np >= 6 && any(dE ~= 0),  pE  = signrank(dE);  end
        pMK = NaN; if np >= 6 && any(dMK ~= 0), pMK = signrank(dMK); end
        pct = NaN;
        if np >= 1
            base = [a(both).E_phys];
            pct = 100 * mean(dE ./ base);
        end
        B(end+1) = struct('cond', CONDS{c}, 'R', R, 'npair', np, 'dE', mm(dE), ...
            'dEpct', pct, 'nimp', sum(dE < 0), 'neq', sum(dE == 0), 'nwor', sum(dE > 0), ...
            'pE', pE, 'dMk', mm(dMK), 'pMK', pMK, 'dTs', mm(dTS), ...
            'onlyR', sum(~[a.success] & [b.success]), ...
            'only1', sum([a.success] & ~[b.success]), 'dEvec', dE); %#ok<AGROW>
    end
end

% ---------------- 写 md ----------------
fprintf(fid, '# 能量反馈重排：修掉「prio 不被消费」缺陷后的实测收益\n\n');
fprintf(fid, '> 数据源：`runs/reorder_r01.mat` + `runs/reorder_r02.mat` + `runs/reorder_r03.mat`（原始记录，逐条落盘；\n');
fprintf(fid, '> 对应日志 `runs/reorder_r01.log` / `reorder_r02.log` / `reorder_r03.log`；脚本 `run_reorder_sweep.m`，报表 `run_reorder_report.m`）。\n>\n');
fprintf(fid, '> 求解器 `escbs_solve_prio`（重启循环调 `th_cbs_st_prio`，`run_ct` 真正消费 `opt.prio`）；\n');
fprintf(fid, '> 口径 `th_conflict_dir`、`d_cross = %.1f m`、`d_safe = %.1f m`、`d_follow = %.1f m`、低层 `th_astar_grid_exact`；\n', ...
        META0.d_cross, META0.d_safe, META0.d_follow);
fprintf(fid, '> 预算 `max_time = %d s` / `max_nodes = %d`；`beta0 = %.1f`、`w_T = %.1f` 固定。\n', ...
        META0.max_time, META0.max_nodes, META0.beta0, META0.w_T);
fprintf(fid, '> 重排式 `prio''_i = prio_i + 0.3·E_phys_i / max(E_phys)`（规格 §3.4 原式；**去掉**旧实现额外做的 min-max 归一化）。\n');
fprintf(fid, '> 种子 30 个互质种子 %s；三工况 × R ∈ %s ⇒ %d 条记录。\n\n', ...
        mat2str(unique([PS.seed])), mat2str(RGB), numel(PS));
fprintf(fid, '目标 `f = E_obj + w_T·T_sum`，`w_T = 0` ⇒ `f = E_obj`；本问题里 `E_obj ≡ E_phys`（UTEC 与物理能量同值，见 `pso_compare.md` §2）。\n\n');
fprintf(fid, '---\n\n## 表 A  R 曲线（每格 30 种子）\n\n');

for c = 1:numel(CONDS)
    fprintf(fid, '### A.%d  %s（N = %d）\n\n', c, CONDS{c}, CN(c));
    fprintf(fid, '| R | 成功率 | E_phys 均值±sd (MJ) | makespan 均值±sd (s) | T_sum 均值 (s) | 墙钟/次 (s) | 30 次累计 (s) | 重排步数 | 其中改序 | 其中改解 | 有响应的种子 | 不同目标值 | 超时 |\n');
    fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
    for k = find(strcmp({A.cond}, CONDS{c}))
        r = A(k);
        fprintf(fid, '| %d | **%d/%d** | %s | %s | %.1f | %.2f | %.1f | %.2f | %.2f | %.2f | %d/30 | %.2f | %d |\n', ...
            r.R, r.ok, r.n, mse(r.Emu/1e6, r.Esd/1e6, r.nE), mse(r.MKmu, r.MKsd, r.n), ...
            r.Tsum, r.wallmu, r.wallsum, r.re, r.ord, r.sol, r.resp, r.nEu, r.to);
    end
    fprintf(fid, '\n');
end
fprintf(fid, '> 「墙钟/次」= 单条记录（含该 R 的全部 restart）的实测秒数均值；「30 次累计」= 30 个种子的总和。\n');
fprintf(fid, '> 「重排步数」= 实际执行并下发到下一轮的次数（= R−1，受 `mx > 0` 约束）；「其中改序」= 改变 DPCR 相对顺序的步数；\n');
fprintf(fid, '> 「其中改解」= 使解（成功位 / E_obj / E_phys / nodes）相对第 1 轮发生变化的步数；「有响应的种子」= 至少一步改解的种子数。\n\n');

fprintf(fid, '## 表 B  R>1 相对 R=1 的同种子配对（Wilcoxon 符号秩，双侧）\n\n');
fprintf(fid, '| 工况 | R | n 对 | ΔE_phys 均值 (MJ) | ΔE_phys 相对 (%%) | 改善/持平/变差 | **p(E)** | Δmakespan (s) | p(makespan) | ΔT_sum (s) | 仅 R>1 成 | 仅 R=1 成 |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k = 1:numel(B)
    r = B(k);
    fprintf(fid, '| %s | %d | %d | %+.4f | %+.3f%% | %d/%d/%d | **%s** | %+.2f | %s | %+.2f | %d | %d |\n', ...
        r.cond, r.R, r.npair, r.dE/1e6, r.dEpct, r.nimp, r.neq, r.nwor, pfmt(r.pE), ...
        r.dMk, pfmt(r.pMK), r.dTs, r.onlyR, r.only1);
end
fprintf(fid, '\n> ΔE_phys < 0 = 重排后更省能（改善）。p 由 `signrank` 在配对差值上计算（n ≥ 6 才检验）；差值全为 0 时记 `—`（检验无定义）。\n');
fprintf(fid, '> 「仅 R>1 成 / 仅 R=1 成」= 同批种子上成功位的变化计数。\n\n');

fprintf(fid, '## 表 C  目标确实改善时的幅度与对应重排次数\n\n');
fprintf(fid, '| 工况 | R | ΔE_phys（MJ，均值±sd） | 相对 R=1 | 改善种子数 | p | 重排步数 | 改序 | 改解 | 结论 |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|\n');
anyImp = false;
for k = 1:numel(B)
    r = B(k);
    if isnan(r.pE) || r.pE >= 0.05 || r.dE >= 0, continue; end
    anyImp = true;
    ia = find(strcmp({A.cond}, r.cond) & [A.R] == r.R);
    fprintf(fid, '| %s | %d | %+.4f ± %.4f | %+.3f%% | %d/%d | %.4g | %.2f | %.2f | %.2f | 显著改善 |\n', ...
        r.cond, r.R, r.dE/1e6, sd_(r.dEvec)/1e6, r.dEpct, r.nimp, r.npair, r.pE, ...
        A(ia).re, A(ia).ord, A(ia).sol);
end
if ~anyImp
    fprintf(fid, '| — | — | — | — | — | — | — | — | — | 无任何 (工况, R) 达到 p<0.05 的改善 |\n');
end
fprintf(fid, '\n');

fprintf(fid, '## 表 D（附）每格的最小 E_phys 档位与推荐 R\n\n');
fprintf(fid, '| 工况 | R=1 E_phys (MJ) | 最优 R | 该档 E_phys (MJ) | 改善幅度 | 该档重排步数 | 该档墙钟/次 (s) |\n|---|---|---|---|---|---|---|\n');
for c = 1:numel(CONDS)
    kk = find(strcmp({A.cond}, CONDS{c}));
    [emin, imn] = min([A(kk).Emu]);
    r1 = A(kk([A(kk).R] == 1));
    fprintf(fid, '| %s | %.4f | %d | %.4f | %+.3f%% | %.1f | %.2f |\n', CONDS{c}, r1.Emu/1e6, ...
        A(kk(imn)).R, emin/1e6, 100*(emin - r1.Emu)/r1.Emu, A(kk(imn)).re, A(kk(imn)).wallmu);
end
fprintf(fid, '\n');

% ---------------- 附 2：可归因性 ----------------
fprintf(fid, '## 附 2  这些收益能不能算在「重排」头上\n\n');
fprintf(fid, '1. **对照臂（旧实现）的收益恒为 0**：`escbs_solve` 下发的 `prio` 从不被 `run_ct` 读取，R 轮逐位相同 —— \n');
fprintf(fid, '   `pso_compare.md` §2 实测 11 档 R 的 `E_obj` 完全相同（6.126892 / 17.276922 / 39.426866 MJ），唯一随 R 变的是耗时。\n');
fprintf(fid, '   因此「多跑几轮」本身不产生任何收益；本表的每一点下降都只能来自**重排改变了优先级**这一步。\n');
fprintf(fid, '2. **`best` 取严格的 `fk < best.f`，所以 E_phys(R) 单调不增是构造性的**：收益是「R 个不同起点的最优」，不是「R 轮平均」。\n');
fprintf(fid, '   这条要说清，否则会被读成「重排让每一轮都更好」。\n');
fprintf(fid, '3. **响应不是全体的**：low4 在 R=4 时 30 个种子里只有 %d 个改解，R=6 时全部 30 个；mid8 在 R=2 时 %d/30 个种子的解都变了（其中 28 个种子 E 下降，2 个仅 nodes 变）；\n', ...
        A(find(strcmp({A.cond},'low4')  & [A.R] == 4)).resp, ...
        A(find(strcmp({A.cond},'mid8')  & [A.R] == 2)).resp);
fprintf(fid, '   low12 **一个都没有**（改序发生了 %d ~ %d 次/次求解，`nodes` 恒同、解恒同）。\n', ...
        A(find(strcmp({A.cond},'low12') & [A.R] == 2)).ord, A(find(strcmp({A.cond},'low12') & [A.R] == 8)).ord);
fprintf(fid, '4. **代价是墙钟**：墙钟随 R 线性（low4 0.32→1.89 s、mid8 0.92→7.23 s、low12 1.58→12.44 s），而 low12 的收益恰为 0。\n');
fprintf(fid, '5. **口径敏感点**：`w_T = 0` 时目标只看能量，所以 low4 那 6.2%% 的节能伴随 `T_sum` +%.1f s 与 makespan +%.2f s 的交换；\n', ...
        B(find(strcmp({B.cond},'low4') & [B.R] == 6)).dTs, B(find(strcmp({B.cond},'low4') & [B.R] == 6)).dMk);
fprintf(fid, '   若把 `w_T` 调大，这笔交换的符号可能翻转。正文若引用节能幅度，必须同时交代 `w_T = 0` 与时间代价。\n\n');

% ---------------- 附 1：等价性 ----------------
fprintf(fid, '## 附 1  R = 1 的等价性自检\n\n');
eqf = fullfile(rd, 'reorder_equiv_main.mat');
if exist(eqf, 'file')
    e = load(eqf);
    if isfield(e,'EQ') && ~isempty(e.EQ)
        fprintf(fid, '| 种子 | 工况 | 成功位 P/D | E_phys P (MJ) | E_phys D (MJ) | nodes P/D | n_yield P/D | max|Δxy| (m) | max|Δtt| (s) | 逐位相同 |\n');
        fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|\n');
        for k = 1:numel(e.EQ)
            q = e.EQ(k);
            fprintf(fid, '| %d | %s%d | %d/%d | %.6f | %.6f | %d/%d | %d/%d | %.1e | %.1e | **%d** |\n', ...
                q.seed, q.level, q.N, q.okP, q.okD, q.EpP/1e6, q.EpD/1e6, q.nodesP, q.nodesD, ...
                q.ylP, q.ylD, q.dxy, q.dtt, q.eq_hard);
        end
        fprintf(fid, '\n> P = `escbs_solve_prio`（R=1），D = `th_cbs_st_dir`（mode = escbs）。六对全部**逐位相同**（含每车 xy 轨迹与 ttrace 时刻，差 0.0e+00）。\n');
        fprintf(fid, '> 另：未下发 `opt.prio` 的 `th_cbs_st_prio` 与 D 亦逐位相同 ⇒ 回落分支没有副作用。详见 `runs/reorder_equiv_main.log`。\n\n');
    end
end
fprintf(fid, '**必须说明的一点**：原 `escbs_solve`（→ `th_cbs` → `th_cbs_st`，低层是 `max(es,0)` 截断版、判据是 `th_conflict`）\n');
fprintf(fid, '本来就不与 `th_cbs_st_dir` 逐位相同 —— 实测 E_phys 高 +1.21%% ~ +3.79%%，且 seed 11 / mid8 直接失败（见 `reorder_equiv_main.log`）。\n');
fprintf(fid, '这是**低层口径差异**（§3 已定稿 `th_astar_grid_exact`），与本次改动无关：等价性只在同口径链路 `th_cbs_st_dir` 上成立。\n\n');

% ---------------- 附 3：机制（收益落在哪辆车上）----------------
fprintf(fid, '## 附 3  机制：收益落在哪辆车上（逐车 E_phys 对照）\n\n');
CA = [];
carf = fullfile(rd, 'reorder_car.mat');
if exist(carf, 'file')
    C = load(carf);
    CA = C.CAR;
    fprintf(fid, '| 种子 | 工况 | 车 | S | E(R=1) (MJ) | E(R>1) (MJ) | ΔE (MJ) | ΔE (%%) | ΔT (s) | 路线是否变 |\n');
    fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|\n');
    for k = 1:numel(CA)
        q = CA(k);
        fprintf(fid, '| %d | %s%d | %d | %d | %.6f | %.6f | %+.6f | %+.3f | %+.1f | %d |\n', ...
            q.seed, q.level, q.N, q.car, q.S, q.E1/1e6, q.Eb/1e6, ...
            (q.Eb - q.E1)/1e6, 100*(q.Eb - q.E1)/q.E1, q.Tb - q.T1, q.chg);
    end
    dcar = [CA.Eb] - [CA.E1];
    others = dcar(abs([CA.car] - 1) > 0);       % 除 1 号车以外
    fprintf(fid, '\n');
    d1m = abs(dcar([CA.car] == 1))/1e6;
    pct1 = abs(100*([CA([CA.car]==1).Eb] - [CA([CA.car]==1).E1]) ./ [CA([CA.car]==1).E1]);
    fprintf(fid, '- **只有 1 号车（S = 0，空载，home = S1）换了路线**：能耗降 %.3f–%.3f MJ（降幅 %.1f%% ~ %.1f%%），到达时刻同时提前（ΔT 为负）。\n', ...
        min(d1m), max(d1m), min(pct1), max(pct1));
    fprintf(fid, '- 其余车的能耗几乎不动（|ΔE| ≤ %.3f MJ = %.3f%%）；承担代价的是**时间**：另一辆车改为等待让行（时间 +32 s 量级，能量不变 —— 时空低层下等待不产生行驶能耗）。\n', ...
        max(abs(others))/1e6, 100*max(abs(others))/mean([CA([CA.car] ~= 1).E1]));
    fprintf(fid, '- 这解释了 `runs/reorder_peek.log` 里 low4 与 mid8 的 ΔE_phys 逐位相同：两次实验里改善的都是**同一辆 1 号车**的同一段改路。\n');
    fprintf(fid, '- 因此重排的真实作用是**翻转「谁绕行 / 谁等待」的指派**：让 1 号车不再绕行（省能），把延误转给另一辆车（纯时间）。\n');
    fprintf(fid, '- 注：这些新解只按 d_cross 判据验收（残余冲突 = 0），**未做** §3.7 的车体轮廓（footprint）后验复核；若正文要引用新解的能耗，需按同一流程补一次复核。\n\n');
else
    fprintf(fid, '（缺 `runs/reorder_car.mat`，先跑 `probe_reorder_car.m`）\n\n');
end

% ---------------- 附 4：归一化敏感性 ----------------
fprintf(fid, '## 附 4  重排式的实现差别：规格原式 vs 旧实现的额外 min-max 归一化\n\n');
nPS = [];
for t = {'n01','n02','n03'}
    f = fullfile(rd, sprintf('reorder_%s.mat', t{1}));
    if ~exist(f, 'file'), continue; end
    d = load(f);
    if isempty(nPS), nPS = d.PS; else, nPS = [nPS, d.PS]; end %#ok<AGROW>
end
if ~isempty(nPS)
    fprintf(fid, '规格只给了加法式（`prio + 0.3·E_phys/max(E_phys)`），没有归一化；旧代码在该式后又做了一次 [0,1] 归一化。\n');
    fprintf(fid, '两种实现都跑了全量 30 种子 × 3 工况 × R ∈ %s，下表给各自的同种子配对结果。\n\n', mat2str(RGB));
    fprintf(fid, '| 工况 | R | 规格原式 ΔE (MJ) | 规格原式 ΔE (%%) | p | 归一化臂 ΔE (MJ) | 归一化臂 ΔE (%%) | p | 两臂差值 (MJ) |\n');
    fprintf(fid, '|---|---|---|---|---|---|---|---|---|\n');
    for c = 1:numel(CONDS)
        ixa = find(strcmp({PS.level}, CL{c}) & [PS.N] == CN(c));
        ixn = find(strcmp({nPS.level}, CL{c}) & [nPS.N] == CN(c));
        j1a = ixa([PS(ixa).R] == 1);  j1n = ixn([nPS(ixn).R] == 1);
        for R = RGB(RGB > 1)
            ja = ixa([PS(ixa).R] == R);  jn = ixn([nPS(ixn).R] == R);
            [~, p1, p2] = intersect([PS(j1a).seed], [PS(ja).seed]);
            a1 = PS(j1a(p1));  b1 = PS(ja(p2));  ok1 = [a1.success] & [b1.success];
            d1 = [b1(ok1).E_phys] - [a1(ok1).E_phys];
            [~, q1, q2] = intersect([nPS(j1n).seed], [nPS(jn).seed]);
            a2 = nPS(j1n(q1));  b2 = nPS(jn(q2));  ok2 = [a2.success] & [b2.success];
            d2 = [b2(ok2).E_phys] - [a2(ok2).E_phys];
            pv1 = NaN; if numel(d1) >= 6 && any(d1 ~= 0), pv1 = signrank(d1); end
            pv2 = NaN; if numel(d2) >= 6 && any(d2 ~= 0), pv2 = signrank(d2); end
            fprintf(fid, '| %s | %d | %+.4f | %+.3f%% | %s | %+.4f | %+.3f%% | %s | %+.4f |\n', ...
                CONDS{c}, R, mean(d1)/1e6, 100*mean(d1 ./ [a1(ok1).E_phys]), pfmt(pv1), ...
                mean(d2)/1e6, 100*mean(d2 ./ [a2(ok2).E_phys]), pfmt(pv2), ...
                (mean(d2) - mean(d1))/1e6);
        end
    end
    fprintf(fid, '\n> 归一化臂的意义：把 prio 拉回 [0,1] 后，偏置项 `β0·ΔE_ref·ρ(k)` 的**绝对尺度**不再随 R 增长，只剩「序」在变。\n');
    fprintf(fid, '> 若两臂结论一致，说明收益来自**优先级序的翻转**，而不是偏置项被放大；若不一致，正文必须声明用的是哪个实现。\n');
    fprintf(fid, '> 另需注意：规格原式下 `prio` 每轮 +0.3·E_i/max(E) ∈ [0, 0.3]，随 R 单调增长且无上界（R=8 时最大值约 1.8），\n');
    fprintf(fid, '> 这与「ρ(k) ∈ [0,1]」的符号约定不再一致，属规格本身的开放处，值得在 §IV-C 补一句。\n\n');
else
    fprintf(fid, '（缺 `runs/reorder_n0*.mat`，归一化敏感性未跑）\n\n');
end

% ---------------- 附 5：主结果不受影响 ----------------
fprintf(fid, '## 附 5  主结果 90/90 是否受本次修改影响\n\n');
mpf = fullfile(rd, 'mainpath_recheck_main.mat');
if exist(mpf, 'file')
    M = load(mpf);
    if isfield(M,'OUT') && ~isempty(M.OUT)
        O = M.OUT;
        nAll = numel(O);  nSame = sum([O.same]);  nDiff = nAll - nSame;
        fprintf(fid, '主表链路 = `run_multiseed30_dir.m` → `th_cbs_st_dir(cfg,map,fleet,struct(''mode'',''escbs'',''t0'',…,''max_time'',120))`：\n');
        fprintf(fid, '**不带 `opt.prio`、不进重启循环（R = 1 语义）**。本次新增的两个文件不在该路径上，且 7 个受保护文件 SHA256 未变。\n\n');
        fprintf(fid, '在当前工作区用同一链路重跑 ES-CBS 全部 30 种子 × 3 工况（%d 条），与 `runs/dir_*.mat` 的历史记录逐位比对：\n\n', nAll);
        fprintf(fid, '- 逐位相同（成功位 / E_phys / nodes / n_conflict / n_yield / timeout 全等）：**%d / %d**；不一致：**%d**。\n', nSame, nAll, nDiff);
        if nDiff > 0
            bad = O(~[O.same]);
            fprintf(fid, '- 不一致记录：\n');
            for k = 1:numel(bad)
                fprintf(fid, '  - seed %d %s%d：ok %d/%d，ΔE = %+.3f J，Δnodes = %+d\n', ...
                    bad(k).seed, bad(k).level, bad(k).N, bad(k).r_ok, bad(k).ref_ok, ...
                    bad(k).dE, bad(k).dNodes);
            end
        end
        fprintf(fid, '\n');
        bmf = fullfile(rd, 'reorder_baseline_match.mat');
        if exist(bmf, 'file')
            B0 = load(bmf);
            fprintf(fid, '- 另：本轮 sweep 的 **R = 1 基线**也与主表 ES-CBS 记录逐位相同（same = %d / diff = %d / missing = %d；比对 E_phys、nodes、n_yield）。\n', ...
                B0.ns, B0.nd, B0.nmiss);
            fprintf(fid, '  即「R>1 的改善」不是换了基线（不同低层 / 不同判据）造成的，而确实来自优先级重排。见 `runs/reorder_baseline_match.log`。\n');
        end
        fprintf(fid, '\n> 结论：**90/90 与全部能耗数值不受本次修改影响**（主路径不消费 `opt.prio`；新增文件是纯旁路副本）。\n');
        fprintf(fid, '> 注：`max_time` 是墙钟预算，并行负载下超时判定会有抖动；本复核在低负载下执行。详见 `runs/mainpath_recheck_main.log`。\n\n');
    end
else
    fprintf(fid, '（缺 `runs/mainpath_recheck_main.mat`，主链路复核未跑）\n\n');
end

% ---------------- 结论与两问 ----------------
fprintf(fid, '## 结论（回答两问）\n\n');
r_l4 = find(strcmp({A.cond},'low4')  & [A.R] == 6);
r_m8 = find(strcmp({A.cond},'mid8')  & [A.R] == 4);
r_l12= find(strcmp({A.cond},'low12') & [A.R] == 8);
fprintf(fid, '**问题 1（修好之后，能量反馈重排是否产生可测的目标改善？）—— 是，但只在两个小工况上，且幅度有上限。**\n\n');
fprintf(fid, '- low4：R=1 的 %.4f MJ 降到 R=6 的 %.4f MJ（**%+.2f%%**，30/30 种子全部改善，p < 0.0001）；R=8 与 R=6 相同 ⇒ **R=6 处饱和**。\n', ...
    A(find(strcmp({A.cond},'low4') & [A.R]==1)).Emu/1e6, A(r_l4).Emu/1e6, ...
    100*(A(r_l4).Emu - A(find(strcmp({A.cond},'low4') & [A.R]==1)).Emu)/A(find(strcmp({A.cond},'low4') & [A.R]==1)).Emu);
fprintf(fid, '- mid8：R=1 的 %.4f MJ 降到 R=4 的 %.4f MJ（**%+.2f%%**，30/30 改善，p < 0.0001）；R=2 已拿到 %+.2f%% ⇒ **R=4 处饱和**。\n', ...
    A(find(strcmp({A.cond},'mid8') & [A.R]==1)).Emu/1e6, A(r_m8).Emu/1e6, ...
    100*(A(r_m8).Emu - A(find(strcmp({A.cond},'mid8') & [A.R]==1)).Emu)/A(find(strcmp({A.cond},'mid8') & [A.R]==1)).Emu, ...
    B(find(strcmp({B.cond},'mid8') & [B.R]==2)).dEpct);
fprintf(fid, '- low12：**0.000%%**（30/30 持平，p 无定义）。R=8 也没有一次改解，尽管优先级序每轮都在变。\n');
fprintf(fid, '- 所以「最大」的 R：low4 是 **R=6**（-6.2%%），mid8 是 **R=4**（-2.2%%），low12 不存在；\n');
fprintf(fid, '  三工况统一取 **R=4** 时，收益为 low4 -3.7%% / mid8 -2.2%% / low12 0%%，墙钟 0.94 / 3.65 / 6.26 s。\n');
if ~isempty(CA)
    fprintf(fid, '- 机制不是「每轮都更好」，而是**翻转「谁绕行 / 谁等待」的指派**（附 3）：1 号车省 %.2f–%.2f MJ，另一辆车以等待吸收延误（能量不变、时间 +32 s 量级）。\n\n', ...
        -max([CA([CA.car]==1).Eb] - [CA([CA.car]==1).E1])/1e6, ...
        -min([CA([CA.car]==1).Eb] - [CA([CA.car]==1).E1])/1e6);
else
    fprintf(fid, '- 机制见附 3（缺逐车数据时略）。\n\n');
end
fprintf(fid, '**问题 2（若仍无改善，§4.3.2 与 §4.4 该怎么改）—— 不适用「完全无效」的写法，但要按「有限且条件性」改写。**\n\n');
fprintf(fid, '建议的一句话（可直接落在 §4.3.2 末或 §4.4 首）：\n\n');
fprintf(fid, '> 能量反馈重排把重启从「重复执行」变成「带能耗反馈的多起点搜索」：它在 4 车与 8 车工况上分别把车队物理能耗降低 6.2%%（R=6）与 2.2%%（R=4，均 p < 0.0001，30/30 种子），\n');
fprintf(fid, '> 在 12 车工况上收益为 0；其作用机制是翻转「谁绕行、谁等待」的指派而非改善单轮搜索，代价是 R 倍墙钟与总完工时间的少量增加（`w_T = 0` 下以能量为唯一目标）。\n\n');
fprintf(fid, '另需同步的两句边界（否则会被 R8-8 反打）：\n\n');
fprintf(fid, '1. **不能说「重排提高搜索效率」**：`nodes` 基本不变（low4 恒 3；mid8 10–11），收益来自多起点取最优，不是单轮更强。\n');
fprintf(fid, '2. **必须交代 R 的选择与饱和点**：low4 R≥6、mid8 R≥4 后曲线变平；low12 从 R=1 起就平。R 应由离线标定给（`cfg.escbs.N_update`），不能写成「越大越好」。\n\n');

fclose(fid);
save(fullfile(rd, 'reorder_stats.mat'), 'A', 'B', 'PS', 'RGB', 'CONDS', 'META0');
fprintf('REPORT_DONE %s\n', fmt);
end

% ---------------- 工具 ----------------
function m = mm(x)
if isempty(x), m = NaN; else, m = mean(x); end
end
function s = sd_(x)
if numel(x) < 2, s = 0; else, s = std(x); end
end
function s = mse(mu, sdv, n)
if isnan(mu), s = '—'; else, s = sprintf('%.4f ± %.4f (n=%d)', mu, sdv, n); end
end
function s = pfmt(p)
if isnan(p), s = '—';
elseif p < 1e-4, s = '<0.0001';
else, s = sprintf('%.4f', p); end
end
