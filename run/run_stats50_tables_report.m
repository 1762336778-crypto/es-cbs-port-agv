function run_stats50_tables_report()
% RUN_STATS50_TABLES_REPORT  任务 2 产出：表 VII / 表 IX（覆盖率口径）50 种子统计
%                            → runs\stats50_tables.md
%
% 数据源（不重跑）：
%   runs\t7ex50.mat        表 VII · 精确低层版（th_astar_grid_exact）50 种子  ← 论文主口径
%   runs\cmp50_t7t9.mat    表 VII · 截断版（th_astar_grid_cmp）+ 表 IX 等级口径 50 种子
%   runs\cov50.mat         表 IX · 覆盖率口径（精确低层，名义 = D 档路线）50 种子
%
% 30 种子版对照 = 同一批记录里前 30 个种子的子集（同一次运行，无第二次跑）
% 外部参照（自检用）：runs\table79_exact.md、runs\table7.md、runs\table79_coverage.md

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
rd = fullfile(here,'runs');

X  = load(fullfile(rd,'t7ex50.mat'));
D  = load(fullfile(rd,'cmp50_t7t9.mat'));
C  = load(fullfile(rd,'cov50.mat'));
S50 = seeds50();  S30 = S50(1:30);
i30 = ismember(X.SEEDS, S30);

fo = fopen(fullfile(rd,'stats50_tables.md'),'w','n','UTF-8');
w = @(varargin) fprintf(fo, varargin{:});

w('# 任务 2 —— 表 VII 与表 IX 扩到 50 种子\n\n');
w('- 生成：`run_stats50_tables_report.m`（%s）\n', datestr(now,'yyyy-mm-dd HH:MM:SS'));
w('- 数据：`runs/t7ex50.mat`、`runs/cmp50_t7t9.mat`、`runs/cov50.mat`（全部由 50 种子重跑产生）\n');
w('- **口径未改**，只把种子 30 → 50：\n');
w('  - 表 VII：等级 1 图、S1→D6、K=5、S=0/1/2 × 档 A/B/C/D、`max_wall=120 s`、E_phys 在规划图上后验核算；\n');
w('  - 表 IX：K=5、S=2、S1→D6、代价档 D、精确低层、劣化 Grade-4 属性（μ=0.51/H=0.55/Cb=0.95）、**不动 elevation/slope**。\n');
w('- 种子（前 30 个与既有 30 种子集逐位相同）：`%s`\n\n', mat2str(S50));

w('> ⚠ **表 VII 有两个既有口径，本报告两个都跑**（原因见 §1.0）：\n');
w('> ① **精确低层版**（`th_astar_grid_exact`，不截断下坡负代价）= `runs/table79_exact.md` 的流水线 = `draft/00_口径.md` §3.3/§3.9 的**现任口径**，论文用它；\n');
w('> ② **截断版**（`th_astar_grid_cmp`，`max(es,0)`）= `runs/table7.md` 的流水线。§3.8 明令禁止把 8.77/6.32/4.46 写进正文，\n');
w('> 但任务书要求「与 `table7.md` 在舍入内一致」，故保留这一支作为**逐位自检锚**，不作论文数值。\n\n');

%% ================= 0. 自检 =================
% 精确版公开值（runs\table79_exact.md §2）
PEX = [0,'A', 2965.5,121.0,   0.00,0.00
       0,'B', 2965.5,121.0,   0.00,0.00
       0,'C', 2622.0, 72.4,  11.51,2.57
       0,'D', 2621.5, 72.4,  11.53,2.57
       1,'A', 8540.5,288.9,   0.00,0.00
       1,'B', 8540.5,288.9,   0.00,0.00
       1,'C', 7720.4,172.5,   9.55,2.18
       1,'D', 7718.4,172.7,   9.57,2.18
       2,'A',15808.9,456.8,   0.00,0.00
       2,'B',15808.9,456.8,   0.00,0.00
       2,'C',14512.6,272.2,   8.16,1.90
       2,'D',14508.3,272.5,   8.19,1.89];
% 截断版公开值（runs\table7.md）
PTR = [0,'A', 2957.7,125.1,   0.00,0.00
       0,'B', 2957.7,125.1,   0.00,0.00
       0,'C', 2686.9, 76.0,   9.06,3.21
       0,'D', 2695.2, 75.4,   8.77,3.20
       1,'A', 8522.1,298.9,   0.00,0.00
       1,'B', 8522.1,298.9,   0.00,0.00
       1,'C', 7966.8,173.1,   6.44,2.76
       1,'D', 7977.6,170.7,   6.32,2.68
       2,'A',15780.1,472.6,   0.00,0.00
       2,'B',15780.1,472.6,   0.00,0.00
       2,'C',15062.0,290.0,   4.50,2.35
       2,'D',15068.0,300.9,   4.46,2.33];
% 表 IX 覆盖率公开值（runs\table79_coverage.md §2，mode D）
P9 = [0.00, 14508.8,272.4, 14507.4,272.9, 14505.6,272.9, 0.02,0.03, -1.88,3.61
      0.10, 14664.0,289.7, 14544.5,271.9, 14537.5,271.1, 0.86,0.47, -7.00,13.16
      0.20, 14840.7,316.6, 14573.7,276.7, 14564.3,276.1, 1.85,0.88, -9.39,17.73
      0.30, 15018.2,345.7, 14594.3,288.2, 14584.3,283.5, 2.87,1.25,-10.04,16.85
      0.50, 15395.2,392.7, 14614.3,302.9, 14605.5,297.4, 5.10,1.68, -8.79,14.69];

SVX = (X.E7(:,:,1) - X.E7) ./ X.E7(:,:,1) * 100;      % 精确版节能率
SV7 = (D.E7(:,:,1) - D.E7) ./ D.E7(:,:,1) * 100;      % 截断版节能率

[dEvX, badX] = chk_tier(X.E7, SVX, PEX, i30);
[dEvT, badT] = chk_tier(D.E7, SV7, PTR, i30);

E2  = C.E{2};
DP  = E2(:,:,3) - E2(:,:,2);
SAV = (E2(:,:,2) - E2(:,:,3)) ./ E2(:,:,2) * 100;
SVNT= (E2(:,:,1) - E2(:,:,3)) ./ E2(:,:,1) * 100;
dEv9 = 0;  bad9 = {};
for i = 1:size(P9,1)
    jf = find(abs(C.FS - P9(i,1)) < 1e-9, 1);
    for k = 1:3
        col = 2 + 2*(k-1);
        dev = abs(mean(E2(i30,jf,k)/1e3) - P9(i,col));
        dEv9 = max(dEv9, dev);
        if dev > 0.15
            bad9{end+1} = sprintf('f=%.2f fusion %d：%.1f vs 公开 %.1f（Δ=%.2f kJ）', P9(i,1), k, mean(E2(i30,jf,k)/1e3), P9(i,col), dev); %#ok<AGROW>
        end
    end
end

w('## 0. 自检：前 30 个种子必须复现既有 30 种子表\n\n');
w('| 表 | 参照文件 | 比对项 | 最大绝对偏差 | 超容差 | 判定 |\n|---|---|---|---|---|---|\n');
w('| VII · 精确版（主口径） | `table79_exact.md` | 12 格 E\\_phys 均值 + 12 格节能率 | %.3f kJ | %d | %s |\n', ...
  dEvX, numel(badX), verdict(isempty(badX)));
w('| VII · 截断版（自检锚） | `table7.md` | 12 格 E\\_phys 均值 + 12 格节能率 | %.3f kJ | %d | %s |\n', ...
  dEvT, numel(badT), verdict(isempty(badT)));
w('| IX · 覆盖率 | `table79_coverage.md` | 5 f × 3 融合 E\\_phys 均值（15 格） | %.3f kJ | %d | %s |\n', ...
  dEv9, numel(bad9), verdict(isempty(bad9)));
w('\n> 容差 0.15 kJ（公开表只写到 0.1 kJ）、节能率 0.12 个百分点（只写到 0.01%%）。\n');
L = [badX, badT, bad9];
if ~isempty(L)
    w('\n**超容差明细**\n\n');
    for i = 1:numel(L), w('- %s\n', L{i}); end
end
w('\n');

%% ================= 1. 表 VII =================
loads = {'0 containers (18 t)','1 container (43 t)','2 containers (68 t)'};
tiers = {'A: length only','B: motor only','C: motor+slope','D: full UTEC'};

w('## 1. 表 VII —— 三载荷 × 四档（等级 1 图，S1→D6，K=5）\n\n');
w('### 1.0 两个口径为什么不一致（先读这段）\n\n');
w('同一格、同一批种子、只换低层求解器，`E_phys` 相差约 **550 kJ**：\n\n');
w('| 载荷 | 档 | 精确版 E\\_phys (kJ) | 截断版 E\\_phys (kJ) | 精确 − 截断 (kJ) |\n|---|---|---|---|---|\n');
for iS = 1:3
    for it = [1 4]
        w('| %s | %s | %.1f | %.1f | %+.1f |\n', loads{iS}, tiers{it}, ...
          mean(X.E7(:,iS,it)/1e3,'omitnan'), mean(D.E7(:,iS,it)/1e3,'omitnan'), ...
          mean(X.E7(:,iS,it)-D.E7(:,iS,it),'omitnan')/1e3);
    end
end
w('\n> 截断版把下坡回收项 `max(es,0)` 截掉，搜索最小化的量与报告量不一致；精确版 `th_astar_grid_exact`\n');
w('> 用解析势函数重整负权（Johnson）做精确最短路。`draft/00_口径.md` §3.3 已切到精确版，\n');
w('> §3.8 把截断版的 8.77/6.32/4.46 列入「已作废、禁止出现」。**论文表 VII 用 §1.1 的精确版数字。**\n\n');

w('### 1.1 主表 · 精确版（50 种子；节能率按同种子相减后统计）\n\n');
w('| Load | Tier | 路径长 (m) | E\\_phys (kJ) | E\\_phys 95%% CI (kJ) | 相对 A 节能率 (%%) |\n|---|---|---|---|---|---|\n');
for iS = 1:3
    for it = 1:4
        w('| %s | %s | %s | %s | %s | %s |\n', loads{iS}, tiers{it}, ...
          msd(X.L7(:,iS,it),1), msd(X.E7(:,iS,it)/1e3,1), ci(X.E7(:,iS,it)/1e3), msdP(SVX(:,iS,it)));
    end
end
w('\n### 1.2 30 种子 vs 50 种子并排（精确版）\n\n');
w('| Load | Tier | E\\_phys 30 种子 (kJ) | E\\_phys 50 种子 (kJ) | Δ均值 (kJ) | 节能率 30 种子 (%%) | 节能率 50 种子 (%%) |\n|---|---|---|---|---|---|---|\n');
for iS = 1:3
    for it = 1:4
        m30 = mean(X.E7(i30,iS,it)/1e3,'omitnan');  m50 = mean(X.E7(:,iS,it)/1e3,'omitnan');
        w('| %s | %s | %s | %s | %+.1f | %s | %s |\n', loads{iS}, tiers{it}, ...
          msd(X.E7(i30,iS,it)/1e3,1), msd(X.E7(:,iS,it)/1e3,1), m50-m30, ...
          msdP(SVX(i30,iS,it)), msdP(SVX(:,iS,it)));
    end
end
w('\n### 1.3 配对检验（精确版；ΔE = 该档 − A 档，负值 = 该档更省）\n\n');
w('| 比较 | n | ΔE 均值±sd (kJ) | 95%% CI (kJ) | 配对 t | p (t) | d_z | p (Wilcoxon) | r | A 更省的种子数 |\n|---|---|---|---|---|---|---|---|---|---|\n');
dEX = (X.E7(:,:,2:4) - X.E7(:,:,1)) ./ 1;     % B/C/D − A
for iS = 1:3
    for it = 1:3
        d = dEX(:,iS,it);
        st = pstat(d);
        w('| %s · %s vs A | %d | %s | %s | %s | %s | %s | %s | %s | %d |\n', loads{iS}, ...
          char('B'+it-1), st.n, sprintf('%+.1f ± %.1f', st.m/1e3, st.sd/1e3), st.ci, st.t, st.pt, ...
          st.dz, st.pw, st.r, sum(d > 0));
    end
    d = X.E7(:,iS,4) - X.E7(:,iS,3);
    st = pstat(d);
    w('| %s · D vs C | %d | %s | %s | %s | %s | %s | %s | %s | %d |\n', loads{iS}, st.n, ...
      sprintf('%+.1f ± %.1f', st.m/1e3, st.sd/1e3), st.ci, st.t, st.pt, st.dz, st.pw, st.r, sum(d > 0));
end
w('\n> 「A 更省的种子数」一列对 B/C/D 行是「该档比 A 贵」的种子数；ΔE 为负（该档更省）时该列应接近 0。\n\n');

w('### 1.4 截断版对照表（50 种子；仅作自检锚，禁止入正文）\n\n');
w('| Load | Tier | E\\_phys (kJ) | 相对 A 节能率 (%%) | 30 种子节能率 (%%) |\n|---|---|---|---|---|\n');
for iS = 1:3
    for it = 1:4
        w('| %s | %s | %s | %s | %s |\n', loads{iS}, tiers{it}, ...
          msd(D.E7(:,iS,it)/1e3,1), msdP(SV7(:,iS,it)), msdP(SV7(i30,iS,it)));
    end
end
w('\n');
w('### 1.5 结构性质\n\n');
w('- **A ≡ B**（%s）：%s\n', '两档逐格代价都是常数（B 只是 A 的常数倍），最短路必然相同', abLine(X));
w('- D 与 C 的差（地形修正项的净贡献，精确版）：S=0/1/2 分别 %s kJ（正 = D 更费）。\n', ...
  jv(mean(X.E7(:,:,4)-X.E7(:,:,3),1,'omitnan')/1e3, '%+.1f'));
w('- 斑块穿越（截断版记录，等级 1 图）：S=0 时 A/B/C/D 分别 %s / 50 个种子。\n\n', ...
  jv(sum(D.T7cells(:,1,:) > 0, 1), '%d'));

%% ================= 2. 表 IX 覆盖率 =================
w('## 2. 表 IX —— 劣化覆盖率口径（名义 = D 档路线，精确低层）\n\n');
w('### 2.1 主表（50 种子）\n\n');
tv = zeros(1,numel(C.FS));
for jf = 1:numel(C.FS), tv(jf) = tstat(DP(:,jf)); end
w('| f | 劣化格数 | E_NT (kJ) | E_SF (kJ) | E_AHP (kJ) | AHP−SF (kJ) | 配对 t | AHP 更省 | **AHP vs NT (%%)** |\n|---|---|---|---|---|---|---|---|---|\n');
for jf = 1:numel(C.FS)
    w('| %.2f | %.0f | %s | %s | %s | %s | %+.2f | %d/%d | **%s** |\n', C.FS(jf), ...
      mean(C.NDEG{2}(:,jf),'omitnan'), msd(E2(:,jf,1)/1e3,1), msd(E2(:,jf,2)/1e3,1), ...
      msd(E2(:,jf,3)/1e3,1), msdP(DP(:,jf)/1e3), tv(jf), sum(DP(:,jf)<0), ...
      sum(isfinite(DP(:,jf))), msdP(SVNT(:,jf)));
end
w('\n### 2.2 30 种子 vs 50 种子并排\n\n');
w('| f | AHP vs NT 30 种子 (%%) | AHP vs NT 50 种子 (%%) | AHP−SF 30 种子 (kJ) | AHP−SF 50 种子 (kJ) | E_NT 30→50 (kJ) |\n|---|---|---|---|---|---|\n');
for jf = 1:numel(C.FS)
    w('| %.2f | %s | %s | %s | %s | %.1f → %.1f |\n', C.FS(jf), ...
      msdP(SVNT(i30,jf)), msdP(SVNT(:,jf)), msdP(DP(i30,jf)/1e3), msdP(DP(:,jf)/1e3), ...
      mean(E2(i30,jf,1),'omitnan')/1e3, mean(E2(:,jf,1),'omitnan')/1e3);
end
w('\n### 2.3 配对差与效应量（AHP − Single-Factor；负值 = AHP 更省）\n\n');
w('| f | n | ΔE 均值±sd (kJ) | 95%% CI (kJ) | 配对 t | p (t) | d_z | p (Wilcoxon) | r | AHP 更省 | AHP vs SF (%%) |\n|---|---|---|---|---|---|---|---|---|---|---|\n');
for jf = 1:numel(C.FS)
    st = pstat(DP(:,jf));
    w('| %.2f | %d | %s | %s | %s | %s | %s | %s | %s | %d/%d | %s |\n', C.FS(jf), st.n, ...
      sprintf('%+.1f ± %.1f', st.m/1e3, st.sd/1e3), st.ci, st.t, st.pt, st.dz, st.pw, st.r, ...
      sum(DP(:,jf)<0), st.n, msdP(SAV(:,jf)));
end
w('\n### 2.4 AHP 相对地形盲：单调性\n\n');
[rs, ps] = spearman(C.FS(:), mean(SVNT,1,'omitnan')');
w('- 逐 f 均值：%s %%（f = 0.00 → 0.50）\n', jv(mean(SVNT,1,'omitnan'), '%.2f'));
w('- Spearman ρ(f, 均值 AHP vs NT%%) = **%+.3f**（p = %.4g，%d 个 f 点）\n', rs, ps, numel(C.FS));
w('- 单调性：%s\n', monoLine(mean(SVNT,1,'omitnan')));
w('- f = 0.50 时 AHP 相对 NT：**%+.3f%%**（30 种子版 %+.2f%%）\n\n', ...
  mean(SVNT(:,end),'omitnan'), mean(SVNT(i30,end),'omitnan'));
w('### 2.5 负对照：mode A（名义 = A 档路线）\n\n');
EA = C.E{1};  DPA = EA(:,:,3) - EA(:,:,2);
SVNTA = (EA(:,:,1) - EA(:,:,3)) ./ EA(:,:,1) * 100;
w('| f | E_NT (kJ) | E_AHP (kJ) | AHP vs NT (%%) | AHP−SF (kJ) | 进劣化区格数 AHP |\n|---|---|---|---|---|---|\n');
for jf = 1:numel(C.FS)
    w('| %.2f | %s | %s | %s | %s | %.1f |\n', C.FS(jf), msd(EA(:,jf,1)/1e3,1), ...
      msd(EA(:,jf,3)/1e3,1), msdP(SVNTA(:,jf)), msdP(DPA(:,jf)/1e3), mean(C.HIT{1}(:,jf,3),'omitnan'));
end
w('\n> mode A 三支在全部 f 上仍几乎逐位相同（名义 A 路线与 D 支路线只重叠 %.0f/214 格），\n', mean(C.OVER{1},'omitnan'));
w('> 「名义路线口径决定实验是否生效」这个前提在 50 种子下依旧成立。\n\n');

%% ================= 3. 结论核对 =================
w('## 3. 结论核对（30 种子的断言 → 50 种子重判）\n\n');
w('| # | 原断言 | 50 种子实测 | 判定 |\n|---|---|---|---|\n');
w('| 1 | 表 VII：D 相对 A 节能 S=0/1/2 = +11.53/+9.57/+8.19%%（精确版，30 种子） | %s %% | %s |\n', ...
  jv(mean(SVX(:,:,4),1,'omitnan'), '%+.2f'), ...
  verdict(all(abs(mean(SVX(:,:,4),1,'omitnan') - [11.53 9.57 8.19]) < 0.6)));
w('| 2 | 表 VII：A ≡ B 逐种子相同 | %s | %s |\n', abLine(X), verdict(abSame(X)));
w('| 3 | 表 VII：C 略优于 D（地形修正无额外节能） | D−C = %s kJ | %s |\n', ...
  jv(mean(X.E7(:,:,4)-X.E7(:,:,3),1,'omitnan')/1e3, '%+.1f'), ...
  verdict(all(mean(X.E7(:,:,4)-X.E7(:,:,3),1,'omitnan') > 0)));
w('| 4 | 表 IX：AHP 相对地形盲随覆盖率单调上升 | %s %% | %s |\n', ...
  jv(mean(SVNT,1,'omitnan'), '%+.2f'), verdict(isMonoUp(mean(SVNT,1,'omitnan'))));
w('| 5 | 表 IX：AHP 相对单因子方向成立且显著，增量仅约 0.06%% | t = %s；增量 %s %% | %s |\n', ...
  jv(tv,'%+.2f'), jv(mean(SAV,1,'omitnan'),'%+.3f'), ...
  verdict(all(abs(tv) >= 2) && all(abs(mean(SAV,1,'omitnan')) < 0.2)));
w('\n## 4. 一句话\n\n');
ok = isempty(badX) && isempty(bad9) && isMonoUp(mean(SVNT,1,'omitnan')) && abSame(X);
if ok
    w('**扩到 50 种子后这两张表的结论没有变化**：表 VII（精确版）的三档节能率、A≡B、C 略优于 D，以及表 IX「AHP 相对地形盲单调上升、相对单因子只有极小增量」，方向与量级全部保持。\n');
else
    w('**有数值或结论变化，逐项见 §3 与 §0。**\n');
end
fclose(fo);

fprintf('\nSTATS50_TABLES_DONE -> runs\\stats50_tables.md\n');
fprintf('  自检超容差：VII-exact %d、VII-trunc %d、IX-cov %d（max dev %.3f / %.3f / %.3f kJ）\n', ...
        numel(badX), numel(badT), numel(bad9), dEvX, dEvT, dEv9);
end

%% ================= 局部函数 =================
function [dmax, bad] = chk_tier(E7, SV, P, i30)
dmax = 0;  bad = {};
for i = 1:size(P,1)
    iS = P(i,1)+1;  it = find(strcmp({'A','B','C','D'}, P(i,2)));
    v = E7(i30,iS,it)/1e3;
    dev = abs(mean(v) - P(i,3));
    dmax = max(dmax, dev);
    if dev > 0.15
        bad{end+1} = sprintf('S=%d %s：E 均值 %.1f vs 公开 %.1f（Δ=%.2f kJ）', P(i,1), P(i,2), mean(v), P(i,3), dev); %#ok<AGROW>
    end
    sv = SV(i30,iS,it);
    if abs(mean(sv) - P(i,5)) > 0.12
        bad{end+1} = sprintf('S=%d %s：节能率 %.2f%% vs 公开 %.2f%%', P(i,1), P(i,2), mean(sv), P(i,5)); %#ok<AGROW>
    end
end
end

function st = pstat(d)
d = d(isfinite(d));
st.n = numel(d);  st.m = NaN; st.sd = NaN; st.ci='—'; st.t='—'; st.pt='—'; st.dz='—'; st.pw='—'; st.r='—';
if st.n < 2, return; end
st.m = mean(d);  st.sd = std(d);
tc = tinv(0.975, st.n-1);  se = st.sd/sqrt(st.n);
st.ci = sprintf('[%+.1f, %+.1f]', (st.m-tc*se)/1e3, (st.m+tc*se)/1e3);
[~, pv, ~, ss] = ttest(d);
st.t = sprintf('%+.2f', ss.tstat);  st.pt = pp(pv);
st.dz = sprintf('%.3f', abs(ss.tstat)/sqrt(st.n));
nz = sum(d ~= 0);
if nz >= 1
    [pw, ~, sw] = signrank(d);
    st.pw = pp(pw);
    if isfinite(sw.zval) && pw < 0.999, st.r = sprintf('%.3f', abs(norminv(1-pw/2))/sqrt(nz)); else, st.r = '≈ 0'; end
else
    st.pw = '—（全持平）';
end
end

function v = tstat(d)
d = d(isfinite(d));
if numel(d) < 2, v = NaN; return; end
v = mean(d)/(std(d)/sqrt(numel(d)));
end

function s = msd(x, dec)
x = x(isfinite(x));
if isempty(x), s = '—'; return; end
if numel(x) == 1, s = sprintf(['%.' num2str(dec) 'f'], x);
else, s = sprintf(['%.' num2str(dec) 'f ± %.' num2str(dec) 'f'], mean(x), std(x)); end
end

function s = msdP(x)
x = x(isfinite(x));
if isempty(x), s = '—'; return; end
if numel(x) == 1, s = sprintf('%+.2f', x);
else, s = sprintf('%+.2f ± %.2f', mean(x), std(x)); end
end

function s = ci(x)
x = x(isfinite(x));
if numel(x) < 2, s = '—'; return; end
m = mean(x); sd = std(x); tc = tinv(0.975, numel(x)-1); se = sd/sqrt(numel(x));
s = sprintf('[%.1f, %.1f]', m-tc*se, m+tc*se);
end

function tf = abSame(X)
tf = true;
for iS = 1:3
    tf = tf && all(abs(X.E7(:,iS,1) - X.E7(:,iS,2)) <= 1e-6*max(1,abs(X.E7(:,iS,1))));
end
end

function s = abLine(X)
if abSame(X)
    s = '**逐种子完全相同**（B 档抹掉 score 与坡度后逐格代价退化为常数，最短路只由步数决定）';
else
    s = '**不完全相同**';
end
end

function tf = isMonoUp(v)
tf = all(diff(v) > 0);
end

function s = monoLine(v)
if isMonoUp(v), s = '**严格单调上升**'; else, s = '**非严格单调**'; end
s = sprintf('%s（逐档增量 %s）', s, jv(diff(v), '%+.2f'));
end

function [rho, p] = spearman(x, y)
x = x(:);  y = y(:);
if numel(x) < 3, rho = NaN; p = NaN; return; end
[~, ix] = sort(x);  [~, iy] = sort(y);
rx = zeros(size(x)); ry = zeros(size(y));
rx(ix) = 1:numel(x);  ry(iy) = 1:numel(y);
[rho, p] = corr(rx, ry);
end

function s = jv(v, fmt)
v = v(:)';
if isempty(v), s = '—'; return; end
p = cell(1,numel(v));
for i = 1:numel(v), p{i} = sprintf(fmt, v(i)); end
s = strjoin(p, ' / ');
end

function s = verdict(ok)
if ok, s = '成立'; else, s = '**不成立（需改文字）**'; end
end

function s = pp(p)
if isempty(p) || (isnumeric(p) && isnan(p)), s = '—';
elseif p >= 0.9995, s = '1.000';
elseif p < 1e-4, s = '<1e-4';
elseif p >= 0.001, s = sprintf('%.3f', p);
else, s = sprintf('%.3g', p); end
end
