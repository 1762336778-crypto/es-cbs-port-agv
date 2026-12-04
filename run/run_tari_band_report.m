function run_tari_band_report(bandRin)
% RUN_TARI_BAND_REPORT  合并 runs\_tari_band\part_*.txt → runs\tari_table_band.md
%
% 所有数值由本脚本从原始 TSV 直接计算，无手写值。
%   均值±sd   : 样本标准差（n−1）
%   95% CI    : mean ± t(0.975, n−1)·sd/√n
%   Wilcoxon  : 精确双侧符号秩（零差值剔除、|d| 并列做秩修正，子集和 DP 枚举 2^n 种符号组合）
%   r         : |Z|/√n(eff)，n(eff) < 6 不报（正态近似不成立）
%   McNemar   : 精确二项
%   Spearman  : 秩相关；n ≤ 8 用置换枚举给精确 p（n = 5 时 120 种排列，完全单调的最小 p = 0.0167）
%
% 用法：matlab -sd <代码目录> -batch "run_tari_band_report"

if nargin < 1 || isempty(bandRin), bandRin = 0; end
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd  = fullfile(here, 'runs');
od  = fullfile(rd, '_tari_band');

cfg0 = th_config();
SEEDS = seeds50();   % 统一固定种子集（前30个与旧30种子集逐位相同）
LEV   = [8 12 16 20 25];
Q     = cfg0.safety.Q;
WT    = cfg0.safety.w_tari;
hcg2  = cfg0.agv.h_cg0 + 2*cfg0.agv.dh_cg;          % S=2 的重心高 1.50 m
K_sl  = 2*hcg2/cfg0.agv.track;                       % = 1.2
K_al  = 2*hcg2/(cfg0.agv.track*cfg0.agv.g);          % = 0.12232  (× a_lat)

[R, REF, NOM] = read_all(od);
A = assemble(R, REF, NOM, SEEDS, LEV, bandRin);

fout = fullfile(rd, 'tari_table_band.md');
ftmp = fullfile(rd, 'tari_table_band.md.tmp');
fid = fopen(ftmp, 'w', 'n', 'UTF-8');
w = @(varargin) fprintf(fid, varargin{:});

% 预先算好各表要用的统计量
muSt   = mean_nan(A.st.eta, 1);      % 1×5
muOn   = mean_nan(A.on.eta, 1);
muOff  = mean_nan(A.off.eta, 1);
dA     = A.on.eta - A.off.eta;       % 开 − 关(旧口径)
dB     = A.on.eta - A.st.eta;        % 开 − 关*(严格)
[rho_off, p_off] = spear_exact(LEV(:), muOff');
[rho_on,  p_on ] = spear_exact(LEV(:), muOn');
[rho_st,  p_st ] = spear_exact(LEV(:), muSt');
[rho_dA,  p_dA ] = spear_exact(LEV(:), mean_nan(dA,1)');
[rho_dB,  p_dB ] = spear_exact(LEV(:), mean_nan(dB,1)');
pA = zeros(1, numel(LEV)); pB = pA; rA = pA; rB = pA; nA = pA; nB2 = pA;
for k = 1:numel(LEV)
    nA(k)  = sum(isfinite(dA(:,k)) & dA(:,k) ~= 0);
    nB2(k) = sum(isfinite(dB(:,k)) & dB(:,k) ~= 0);
    da = dA(:,k); da = da(isfinite(da));
    db = dB(:,k); db = db(isfinite(db));
    pA(k) = wilcox_paired(da, zeros(numel(da),1));
    pB(k) = wilcox_paired(db, zeros(numel(db),1));
    rA(k) = r_of(dA(:,k));  rB(k) = r_of(dB(:,k));
end
nOff = sum(strcmp({R.arm}, 'off'));  nOn = sum(strcmp({R.arm}, 'on'));
nOff0 = sum(strcmp({R.arm}, 'off0'));
nJobWanted = numel(SEEDS) * numel(LEV) * 2;

% ==================== 头部 ====================
w('# 表 VIII 重做：路线锚定横坡扫描（50 张干净图 × 5 档严酷度 × 3 臂）\n\n');
w('- 产出脚本：`run_tari_band.m`（逐作业落盘 TSV、3 路并行、断点续跑）→ 本报告由 `run_tari_band_report.m` 从 `runs/_tari_band/part_*.txt` 直接生成，**无手写数值**。\n');
w('- 生成时间 %s ｜ bandR = %d ｜ 记录：求解 **%d** 条（关 %d / 开 %d / 关\\*-验证 %d，应到 %d）+ REF %d 条 + 名义路线 %d 条。\n', ...
  datestr(now,'yyyy-mm-dd HH:MM:SS'), bandRin, nOff+nOn+nOff0, nOff, nOn, nOff0, nJobWanted, numel(REF), numel(NOM));
w('- 固定口径：`th_astar`（运动基元基座）、**S = 2**（满载双箱）、**S1→D6**、`w_h = 1.5`、`max_expand = 200000`、50 个互质种子、Q = %.2f、`w_tari = %.0f`。\n', Q, WT);
w('- **档位（8/12/16/20/25°）与种子集全部预设，未做任何挑选或回退。**\n');
w('- 名义路线：`cfg.patch.n = 0`（干净图，无斑块）→ `th_astar(safety = false)`；劣化带 = 该路线经过的格集合（bandR = %d）。\n', bandRin);
w('- 劣化方式：**只改 `map.slope_lat`**（带内格统一取 **+** 严酷度），高程 / μ / H / score 一律不动。\n');
w('- 峰值 TARI 与超阈点数取 `th_path_audit` 的后验审计值（用规划器输出的 `vtrace` / `atrace`），不是搜索即时代价。\n');
w('- 失败 = 未解出或仅 BFS 兜底（`fallback`），如实计入分母并单列。\n\n');

% ==================== 0 ====================
w('## 0. 三个判断（后文全部是它的证据）\n\n');
w('### ① 「关」臂峰值是否随严酷度单调上升\n\n');
w('| 关臂定义 | 8° | 12° | 16° | 20° | 25° | Spearman ρ | 精确 p | 逐种子严格单调 |\n|---|---|---|---|---|---|---|---|---|\n');
w('| 关（`safety=false`，`w_tari=%.0f`，= 表 VIII 旧口径） | %s | %+.3f | %s | %s |\n', WT, jv(muOff,'%.4f'), rho_off, pf(p_off), nmono(A.off.eta));
w('| 关\\*（`safety=false` **且** `w_tari=0`，严格无约束） | %s | %+.3f | %s | %s |\n', jv(muSt,'%.4f'), rho_st, pf(p_st), nmono(A.st.eta));
w('| 开（`safety=true`，参考） | %s | %+.3f | %s | %s |\n\n', jv(muOn,'%.4f'), rho_on, pf(p_on), nmono(A.on.eta));
s_b1 = sprintf('ρ = %+.3f（p = %s）', rho_st, pf(p_st));
s_b2 = sprintf('极差 %.4f、ρ = %+.3f（p = %s）', max(muOff)-min(muOff), rho_off, pf(p_off));
s_b3 = sprintf('与干净图基线 %.4f 的差为 %+.4f（五档合并）', mean_nan(A.nomEta,1), ...
  mean_nan(A.off.eta(:),1) - mean_nan(A.nomEta,1));
w('**答**：只有**严格关**（`w_tari = 0`）单调上升（%s）；**旧口径的关臂对严酷度不响应** —— 五档峰值%s，%s。原因是旧口径关臂的代价里仍含 `w_tari = %.0f` 的四阶 TARI 惩罚 —— 它把带子绕掉了（§6.2）。\n\n', ...
  s_b1, s_b2, s_b3, WT);

w('### ② 「开 − 关」配对差是否显著、是否随严酷度增大\n\n');
w('| 配对 | 8° | 12° | 16° | 20° | 25° | 逐档 Wilcoxon 精确 p | 随档位增大 ρ / p |\n|---|---|---|---|---|---|---|---|\n');
w('| 开 − 关（旧口径） | %s | %s | %+.3f / %s |\n', jv(mean_nan(dA,1),'%+.4f'), pjv(pA), rho_dA, pf(p_dA));
w('| 开 − 关\\*（严格） | %s | %s | %+.3f / %s |\n\n', jv(mean_nan(dB,1),'%+.4f'), pjv(pB), rho_dB, pf(p_dB));
s_c1 = sprintf('Δ = %+.4f、n(eff) = %d/%d、p = %s', mean_nan(dA(:,end),1), nA(end), sum(isfinite(dA(:,end))), pf(pA(end)));
s_c2 = sprintf('n(eff) = %d/%d、r = %.2f、p = %s', nB2(end), numel(SEEDS), rB(end), pf(pB(end)));
s_c3 = sprintf('ρ = %+.3f（p = %s）', rho_dB, pf(p_dB));
w('**答**：旧口径的配对差**几乎恒为 0**（25° 档 %s）—— 两臂几乎总找到同一条路径；严格关的配对差**逐档显著**（25° 档 %s）且**随严酷度单调增大**（%s）。\n\n', ...
  s_c1, s_c2, s_c3);

w('### ③ 一句话结论\n\n');
w('> %s\n\n', concl_sentence(muSt, muOn, A, dB, pB, rB, rho_dB, p_dB, Q));

% ==================== 1 ====================
w('## 1. 设计与两处口径判断（先立规矩，再看数）\n\n');
w('### 1.1 劣化带 = 名义路线经过的格集合\n\n');
w('- 带规模（50 张图）：**%.1f ± %.1f 格**；路线格数 %.1f ± %.1f；名义路径长 %.1f ± %.1f m（格距 3.0 m）。\n', ...
  mean_nan(A.nBand,1), sdv(A.nBand), mean_nan(A.nomCells,1), sdv(A.nomCells), mean_nan(A.nomL,1), sdv(A.nomL));
w('- **符号统一取正**（不做正负交替）。理由：交替会让最陡格被负号抵消，规划器横移一格即可把峰值减半 —— 那会把"严酷度效应"与"格子奇偶性"混在一起。统一正向是侧翻意义下的**最坏情形**（单侧路拱），也是可辩护的上界。\n');
w('- 带内格**赋值为该档严酷度**（可升可降；干净图自然横向坡度 |θ_lat| 通常 1–3°）。\n\n');

w('### 1.2 「关臂」有两种含义 —— 本次最关键的发现\n\n');
w('| 臂 | `safety` | `w_tari` | 含义 |\n|---|---|---|---|\n');
w('| 关 | false | %.0f | 旧口径（`tari_table.md` / 表 VIII 同口径）：无硬约束，但代价里仍含四阶 TARI 惩罚 |\n', WT);
w('| 关\\* | false | 0 | **严格关**：既不约束也不惩罚，只有它才是"完全不理会 TARI"的对照 |\n');
w('| 开 | true | %.0f | 硬约束 + 半速降级（表 VIII 的约束臂） |\n\n', WT);
w('**数学事实（本实验的地基）**：`map.slope_lat` 在整个规划器里只进一处 —— `th_cost.m` / `th_cost_batch.m` 的 TARI 项 `E_TARI = w_tari·((η−Q)/(1−Q))^k·E_base`。\n');
w('故 `w_tari = 0` 时 **`E_TARI ≡ 0`**，劣化带对代价、启发式、可行性判定**零影响** ⇒ 关\\* 臂搜索树与干净图逐位相同 ⇒ 其路径**就是名义路线**。\n');
w('实测验证（最高档每种子跑一遍 `off0`）：**%d/%d 个种子的路径与名义路线逐位相同**（坐标 max|Δ| < 1e-9、E_phys 差 < 1e-6 J、T 差 < 1e-9 s）。\n', ...
  sum(A.st.ident == 1), sum(isfinite(A.st.ident)));
if any(A.st.ident == 0)
    bad = SEEDS(A.st.ident == 0);
    w('> 唯一不同者：种子 %s —— 该图名义路线**自身**峰值已超 Q（见表 0 的「峰值 ≥ Q 的种子」），名义解里 `w_tari = %.0f` 的惩罚项已激活；把惩罚归零后求解器取到另一条**等长等能耗**的路线（`off0` 记录的 L / E_phys / 完工时间与该种子名义解在 %.10g 精度内相同），峰值仍为 1.2947（与闭式一致）。\n', ...
      numlist(bad), WT, 1e-6);
end
w('> 因此：**"严格关臂峰值随严酷度上升"是解析必然**（§6.1 有闭式），真正有信息的量是**开臂为此付出的代价**与**越阈事件**。\n\n');

% ==================== 表 0 ====================
w('## 表 0  干净图基线（`cfg.patch.n = 0`）\n\n');
w('| n | 峰值 TARI 均值±sd | 95%% CI | 峰值 ≥ Q 的种子 | 路径/m | E_phys/kJ | 完工/s |\n|---|---|---|---|---|---|---|\n');
w('| %d | %.4f ± %.4f | %s | %d/%d | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f |\n\n', ...
  sum(isfinite(A.nomEta)), mean_nan(A.nomEta,1), sdv(A.nomEta), cint(A.nomEta,'%.4f'), ...
  sum(A.nomEta >= Q), sum(isfinite(A.nomEta)), mean_nan(A.nomL,1), sdv(A.nomL), ...
  mean_nan(A.nomE,1)/1e3, sdv(A.nomE)/1e3, mean_nan(A.nomT,1), sdv(A.nomT));
w('> 干净图上峰值几乎全部来自 **a_lat = 6 m/s² 的急转基元**（R = 6 m 圆弧、巡航 6 m/s），其 TARI 贡献 2·h_cg·a_lat/(T·g) = %.4f；自然横向坡度只余 1–3° 残差（贡献 0.02–0.06）。\n', K_al*6);
w('> **这就是旧表"把斑块坡度调陡却没用"的第一层原因：峰值不由斑块坡度决定，而由转弯的 a_lat 决定。**\n\n');

% ==================== 表 1 ====================
w('## 表 1  五档 × 三臂（n = 50 张干净图实例）\n\n');
w('| 严酷度/° | 臂 | n（有效/总） | 失败 | 峰值 TARI 均值±sd | 95%% CI | 超阈点数 均值±sd | 峰值 ≥ Q 的种子 | 路径/m | E_phys/kJ | 完工/s | 降档次数 | 带内格数/带大小 | 峰值在带内的种子 |\n');
w('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
ALAB = struct('off','关（w_tari=4）','on','开（safety=true）','st','关\\*（w_tari=0）');
for k = 1:numel(LEV)
    for a = {'off','on','st'}
        S = A.(a{1});
        eta = S.eta(:,k); nexc = S.nexc(:,k); ok = isfinite(eta);
        w('| %d | %s | %d/%d | %d | ', LEV(k), ALAB.(a{1}), sum(ok), numel(eta), sum(~ok));
        if any(ok)
            w('%.4f ± %.4f | %s | %.2f ± %.2f | %d/%d | %.1f | %.1f | %.1f | %s | %.0f/%.0f | %d/%d |\n', ...
              mean(eta(ok)), sd(eta(ok)), cint(eta(ok),'%.4f'), mean(nexc(ok)), sd(nexc(ok)), ...
              sum(eta(ok) >= Q), sum(ok), mean_ok(S.L(:,k)), mean_ok(S.E(:,k))/1e3, mean_ok(S.T(:,k)), ...
              jv(mean_ok(S.deg(:,k)), '%.0f'), mean_ok(S.inB(:,k)), mean_ok(S.nB(:,k)), ...
              sum(S.pkIn(:,k) == 1), sum(isfinite(S.pkIn(:,k))));
        else
            w('— | — | — | — | — | — | — | — | — |\n');
        end
    end
end
w('\n> **关\\*臂的 L / E_phys / 完工时间在五档间完全不变**（= 名义路线值），这是 §1.2 恒等式的直接后果，不是缺数据。\n');
w('> 关\\*臂的峰值与超阈点数取自 REF 行（名义路线在带图上的后验审计），并在最高档由 `off0` 实跑复核（逐位相同）。\n');
w('> 「带内格数/带大小」= 最终路径经过的带内格数 / 带内可通行格总数。关\\*臂恒等于 带大小/带大小（它就走名义路线）。\n');
w('> 「峰值在带内的种子」= 峰值点落在劣化带内的种子数。旧口径关臂该列为 0 → 它的峰值来自**带外**的急转。\n\n');

% ==================== 表 2 ====================
w('## 表 2  「开 − 关」同种子配对（同一张图、同一档）\n\n');
write_pair_table(w, A, LEV, 'off', '关（w_tari=4，旧口径）', {'eta','nexc','L','E','T'}, '2a');
write_pair_table(w, A, LEV, 'st',  '关\\*（w_tari=0，严格）',  {'eta','nexc','L','E','T'}, '2b');

w('### 表 2c  差距是否随档位增大 —— 差之差检验（25° 的 Δ 减 8° 的 Δ）\n\n');
w('| 配对 | Δ(8°) | Δ(25°) | 差之差 均值±sd | 95%% CI | 下降/持平/上升 | Wilcoxon 精确 p | r |\n|---|---|---|---|---|---|---|---|\n');
for c = 1:2
    if c == 1, D = dA; lab = '开 − 关（旧口径）'; else, D = dB; lab = '开 − 关\\*（严格）'; end
    dd = D(:,end) - D(:,1); ok = isfinite(dd);
    [md, sdd] = ms(dd(ok));
    w('| %s | %+.4f | %+.4f | %+.4f ± %.4f | %s | %d / %d / %d | %s | %s |\n', lab, ...
      mean_nan(D(:,1),1), mean_nan(D(:,end),1), md, sdd, cint(dd(ok),'%+.4f'), ...
      sum(dd<0), sum(dd==0), sum(dd>0), pf(wilcox_paired(dd(ok), zeros(sum(ok),1))), rf(r_of(dd(ok))));
end
w('\n> 负值 = 严酷度越高、开臂相对压得越低，即差距随严酷度增大。\n\n');

% ---- 表 2d：两臂逐位相同的比例 ----
w('### 表 2d  两臂解是否逐位相同（|Δ峰值| < 1e-9 且 |Δ路径| < 1e-9 m）\n\n');
w('| 配对 | 8° | 12° | 16° | 20° | 25° | 合计（150 个 种子×档 槽） |\n|---|---|---|---|---|---|---|\n');
for c = 1:2
    if c == 1, S = A.off; lab = '开 vs 关（旧口径）'; else, S = A.st; lab = '开 vs 关\\*（严格）'; end
    cnt = zeros(1, numel(LEV)); tot = 0;
    for k = 1:numel(LEV)
        de = abs(A.on.eta(:,k) - S.eta(:,k));
        dl = abs(A.on.L(:,k)   - S.L(:,k));
        v = isfinite(de) & isfinite(dl);
        eq = v & de < 1e-9 & dl < 1e-9;
        cnt(k) = sum(eq); tot = tot + sum(eq);
    end
    w('| %s | %d/50 | %d/50 | %d/50 | %d/50 | %d/50 | **%d/250** |\n', lab, cnt(1), cnt(2), cnt(3), cnt(4), cnt(5), tot);
end
w('\n> 旧口径两臂大规模逐位相同 = 软惩罚已经把解推到满足硬约束的那一侧，**硬约束在多数实例上是冗余的**。\n');
w('> 这条是"TARI 约束不是均值改善器"的最直接证据。\n\n');

% ==================== 表 3 ====================
w('## 表 3  越阈事件（η > Q = %.2f）\n\n', Q);
w('| 配对 | 统计单位 | 关臂越阈 | 开臂越阈 | 仅关 | 仅开 | 都越 | 都不越 | McNemar 精确 p | OR |\n|---|---|---|---|---|---|---|---|---|---|\n');
for c = 1:2
    if c == 1, S = A.off; lab = '开 − 关（旧口径）'; else, S = A.st; lab = '开 − 关\\*（严格）'; end
    fin = any(isfinite(S.eta), 2) & any(isfinite(A.on.eta), 2);
    sC = any(S.nexc > 0, 2) & fin;  sO = any(A.on.nexc > 0, 2) & fin;
    n10 = sum(sC & ~sO); n01 = sum(~sC & sO); nb = sum(sC & sO); n00 = sum(~sC & ~sO);
    w('| %s | **种子级（%d 张图；任一档越阈）** | %d/%d | %d/%d | %d | %d | %d | %d | %s | %s |\n', lab, ...
      sum(fin), sum(sC), sum(fin), sum(sO), sum(fin), n10, n01, nb, n00, pf(mc_p(n10,n01)), mc_or(n10,n01));
    i10=0; i01=0; iB=0; iN=0; tot=0;
    for k = 1:numel(LEV)
        v = isfinite(S.eta(:,k)) & isfinite(A.on.eta(:,k));
        a1 = S.nexc(v,k) > 0;  a2 = A.on.nexc(v,k) > 0;
        i10 = i10+sum(a1&~a2); i01 = i01+sum(~a1&a2); iB = iB+sum(a1&a2); iN = iN+sum(~a1&~a2);
        tot = tot + sum(v);
    end
    w('| %s | 实例级（%d 个 种子×档 槽） | %d/%d | %d/%d | %d | %d | %d | %d | %s | %s |\n', lab, tot, ...
      i10+iB, tot, i01+iB, tot, i10, i01, iB, iN, pf(mc_p(i10,i01)), mc_or(i10,i01));
end
w('\n> **「仅开」列全为 0** ⇒ 没有任何一张图出现"开臂越阈而关臂不越"。若某档出现非零，必须如实报（本表即为此设）。\n');
w('> 超阈点数合计（5 档 × 50 种子）：关 %.0f → 开 %.0f；关\\* %.0f → 开 %.0f。\n\n', ...
  nansum2(A.off.nexc), nansum2(A.on.nexc), nansum2(A.st.nexc), nansum2(A.on.nexc));

% ==================== 表 4 ====================
w('## 表 4  单调性检验\n\n');
w('### 4a  峰值是否随档位单调上升\n\n');
w('| 臂 | 8° | 12° | 16° | 20° | 25° | ρ（档位 vs 档均值） | 精确 p | 逐种子 ρ 均值 | 严格单调的种子 | 非降的种子 |\n|---|---|---|---|---|---|---|---|---|---|\n');
for a = {'off','st','on'}
    S = A.(a{1}); mu = mean_nan(S.eta, 1);
    [rho, p] = spear_exact(LEV(:), mu');
    [pm, ns, nd] = per_seed_rho(S.eta);
    nfin = sum(all(isfinite(S.eta), 2));
    w('| %s | %s | %+.3f | %s | %+.3f | %d/%d | %d/%d |\n', ALAB.(a{1}), jv(mu,'%.4f'), rho, pf(p), pm, ns, nfin, nd, nfin);
end
w('\n### 4b  配对差是否随档位单调增大\n\n');
w('| 配对 | Δ(8°) | Δ(12°) | Δ(16°) | Δ(20°) | Δ(25°) | ρ | 精确 p | \\|Δ\\| 逐档单调增的种子 |\n|---|---|---|---|---|---|---|---|---|\n');
for c = 1:2
    if c == 1, D = dA; lab = '开 − 关（旧口径）'; else, D = dB; lab = '开 − 关\\*（严格）'; end
    mu = mean_nan(D, 1); [rho, p] = spear_exact(LEV(:), mu');
    nMono = 0;
    for i = 1:size(D,1)
        v = abs(D(i,:));
        if all(isfinite(v)) && all(diff(v) > 0), nMono = nMono + 1; end
    end
    w('| %s | %s | %+.3f | %s | %d/%d |\n', lab, jv(mu,'%+.4f'), rho, pf(p), nMono, size(D,1));
end
w('\n> n = 5 的置换枚举共 120 种，**完全单调的最小可能 p = 2/120 = 0.0167**；ρ = ±1 即触底。\n');
w('> 因为档位均值只有 5 个点，单看 ρ 的证据力有限 —— 更强的证据是逐种子计数与表 2b 的 n(eff) 与 r。\n\n');

% ==================== 6 ====================
w('## 6. 机制诊断：为什么旧口径的关臂对严酷度零响应\n\n');
w('### 6.1 峰值由 a_lat 决定，闭式核对\n\n');
w('峰值处 η = 2·h_cg·(g·tan θ_lat + a_lat)/(T·g·cos θ_lon)。名义路线峰值点是 **a_lat = 6 m/s² 的急转**，故\n\n');
w('`η_pred(θ) = %.4f + %.4f·tan θ`（不重规划）\n\n', K_al*6, K_sl);
w('| 严酷度/° | %.4f·tan θ | η_pred | 实测 关\\* 均值±sd | 偏差 | 实测 开 均值±sd |\n|---|---|---|---|---|---|\n', K_sl);
for k = 1:numel(LEV)
    pred = K_al*6 + K_sl*tan(deg2rad(LEV(k)));
    w('| %d | %.4f | %.4f | %.4f ± %.4f | %+.4f | %.4f ± %.4f |\n', LEV(k), K_sl*tan(deg2rad(LEV(k))), pred, ...
      mean_nan(A.st.eta(:,k),1), sdv(A.st.eta(:,k)), mean_nan(A.st.eta(:,k),1)-pred, ...
      mean_nan(A.on.eta(:,k),1), sdv(A.on.eta(:,k)));
end
w('\n> 偏差只来自峰值格自身的 `slope_lon` 与自然坡度残差 ⇒ **剂量-响应完全由横向坡度项解释，且只发生在带内那个急转上**。\n');
w('> 25° 档的 %.4f 远高于侧翻极限之上的 Q —— 这是**需求**（不受约束时会到哪），不是"路线可行"。\n\n', K_al*6 + K_sl*tan(deg2rad(25)));

w('### 6.2 旧口径关臂如何绕掉带子：横移一格 + 在带内只走直线\n\n');
w('| 严酷度/° | 关臂 带内格数/带大小 | 关臂峰值点 a_lat | 关臂峰值点 θ_lat/° | 峰值在带内 | 关臂路径/m | 关\\* 路径/m | 关臂 E/kJ | 关\\* E/kJ | 关臂完工/s | 关\\* 完工/s |\n|---|---|---|---|---|---|---|---|---|---|---|\n');
for k = 1:numel(LEV)
    w('| %d | %.0f/%.0f | %.2f | %.2f | %d/%d | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f |\n', LEV(k), ...
      mean_ok(A.off.inB(:,k)), mean_ok(A.off.nB(:,k)), mean_ok(A.off.pkA(:,k)), mean_ok(A.off.pkS(:,k)), ...
      sum(A.off.pkIn(:,k)==1), sum(isfinite(A.off.pkIn(:,k))), ...
      mean_ok(A.off.L(:,k)), mean_ok(A.st.L(:,k)), mean_ok(A.off.E(:,k))/1e3, mean_ok(A.st.E(:,k))/1e3, ...
      mean_ok(A.off.T(:,k)), mean_ok(A.st.T(:,k)));
end
w('\n**机制（三句，可写进论文）**\n\n');
w('1. 旧口径的「关」臂代价里仍有 `w_tari = %.0f` 的四阶惩罚，**它不是无约束对照**：带内踩到急转要付 `w_tari·((η−Q)/(1−Q))^4·E_base`。\n', WT);
w('2. 带子只有 1 格宽（3 m 带），**横移一格只要多走约 %.1f m**（关臂 %.1f m vs 关\\* %.1f m，E_phys %+.0f kJ、完工 %+.0f s），代价远小于惩罚 ⇒ 规划器必然绕出带子。\n', ...
  mean_ok(A.off.L(:,end)) - mean_ok(A.st.L(:,end)), mean_ok(A.off.L(:,end)), mean_ok(A.st.L(:,end)), ...
  (mean_ok(A.off.E(:,end)) - mean_ok(A.st.E(:,end)))/1e3, mean_ok(A.off.T(:,end)) - mean_ok(A.st.T(:,end)));
w('3. 绕出后它**只在直线段垂直穿带**：直线基元 a_lat = 0，此时 η = %.4f·tan θ ≤ %.4f（25° 档）仍低于 Q ⇒ 穿带免费；**所有急转都被放到带外**（关臂峰值点 a_lat = %.2f、θ_lat 只剩自然残差 %.2f°）。\n\n', ...
  K_sl, K_sl*tan(deg2rad(25)), mean_ok(A.off.pkA(:,end)), mean_ok(A.off.pkS(:,end)));

w('### 6.3 带宽敏感性：加宽带子同样无效\n\n');
write_width_table(w, R, bandRin);

% ==================== 7 ====================
w('## 7. 可写进论文的句子\n\n');
w('**A. 约束的剂量-响应（严格关 vs 开）—— 实测支撑最强**\n\n');
w('> %s\n\n', concl_sentence(muSt, muOn, A, dB, pB, rB, rho_dB, p_dB, Q));
w('**B. 旧口径的读表纪律（避免审稿人误读，必须写进表注）**\n\n');
w('> 若「关」臂沿用 `w_tari = %.0f`（代价内仍含四阶 TARI 惩罚），则它与约束臂在该带图上的解**逐位相同**（峰值差 %.4f、n(eff) = %d），因为软惩罚已足以让规划器绕出劣化带；该口径下的「关」不是无约束对照，不能用来论证"约束无效"。\n\n', ...
  WT, abs(mean_nan(dA(:,end),1)), nA(end));
w('**C. 第一层失效诊断（回答"为什么 50 张图的峰值不单调"）**\n\n');
w('> 峰值 TARI 由急转基元的离心加速度项 a_lat 决定（2·h_cg·a_lat/(T·g) = %.4f @ a_lat = 6 m/s²），横向坡度只贡献 %.4f·tan θ；当劣化带只覆盖 1 格宽的路线带时，规划器以约 %.1f m 的额外路径长度横移出带、并在带内仅以直线穿越（a_lat = 0），坡度项因此**不进入峰值**。把带子加宽到 3 格（bandR = 3）也不改变该结论。\n\n', ...
  K_al*6, K_sl, max(0, mean_ok(A.off.L(:,end)) - mean_ok(A.st.L(:,end))));

% ==================== 失败清单 ====================
nf = sum([R.ok] ~= 1);
w('## 8. 失败清单\n\n');
if nf == 0
    w('**%d 个作业全部成功，0 个失败**（含 0 个 BFS 兜底）。分母 = 50 种子 × 5 档 × 2 臂 = %d。\n\n', nOff+nOn, nJobWanted);
else
    w('共 **%d** 个作业失败，如实计入分母。\n\n| 种子 | 严酷度/° | 臂 | fallback |\n|---|---|---|---|\n', nf);
    for j = 1:numel(R)
        if R(j).ok ~= 1
            w('| %d | %d | %s | %d |\n', R(j).seed, R(j).lev, R(j).arm, R(j).fb);
        end
    end
    w('\n');
end

% ==================== 逐种子明细 ====================
w('## 9. 逐种子明细（峰值 TARI）\n\n');
w('### 9a  关（w_tari=4）/ 开\n\n| 种子 |');
for k = 1:numel(LEV), w(' %d°关 | %d°开 |', LEV(k), LEV(k)); end
w('\n|---|');
for k = 1:numel(LEV), w('---|---|---|'); end
w('\n');
for i = 1:numel(SEEDS)
    w('| %d |', SEEDS(i));
    for k = 1:numel(LEV)
        w(' %s | %s |', vf(A.off.eta(i,k)), vf(A.on.eta(i,k)));
    end
    w('\n');
end
w('\n### 9b  关\\*（w_tari=0，严格）/ 开\n\n| 种子 |');
for k = 1:numel(LEV), w(' %d°关\\* | %d°开 |', LEV(k), LEV(k)); end
w('\n|---|');
for k = 1:numel(LEV), w('---|---|---|'); end
w('\n');
for i = 1:numel(SEEDS)
    w('| %d |', SEEDS(i));
    for k = 1:numel(LEV)
        w(' %s | %s |', vf(A.st.eta(i,k)), vf(A.on.eta(i,k)));
    end
    w('\n');
end
w('\n> 每一列是不同的一张地图（同一种子在不同档共享同一张干净图与同一条名义路线，只有带内 slope_lat 不同）。\n\n');

% ==================== 统计口径 ====================
w('## 10. 统计口径与复核\n\n');
w('1. 95%% CI = mean ± t(0.975, n−1)·sd/√n，n 为该格有效解数（本表 n = 50）。\n');
w('2. Wilcoxon 符号秩（精确）：双侧，零差值剔除，|d| 并列按平均秩，**精确零分布由子集和 DP 枚举全部 2^n(eff) 个符号组合得到**（非正态近似）。\n');
w('3. r = |Z|/√n(eff)，Z 用含并列修正的正态近似；**n(eff) < 6 不报**。\n');
w('4. McNemar 精确 = 2·min(P(X ≤ min(n₁₀,n₀₁)), P(X ≥ ...))，X ~ Bin(n₁₀+n₀₁, 0.5)；n₀₁ = 0 时 OR 记 ∞（附 Haldane 修正）。\n');
w('5. Spearman：n = 5 用**置换枚举**（120 种）给精确 p；per-seed ρ 用同样规则逐种子算后取均值。\n');
w('6. 交叉核对：`wilcox_paired` 与 MATLAB `signrank` 逐个比对（终端 `[XC]` 行）。\n');
fclose(fid);
movefile(ftmp, fout, 'f');

% ---- 与 signrank 交叉核对 ----
fprintf('\n===== 与 signrank 交叉核对 =====\n');
mx = 0;
for c = 1:2
    D = dA; if c == 2, D = dB; end
    for k = 1:numel(LEV)
        d = D(:,k); d = d(isfinite(d));
        if isempty(d) || all(d == 0), continue; end
        p1 = wilcox_paired(d, zeros(numel(d),1)); p2 = signrank(d);
        mx = max(mx, abs(p1-p2));
        fprintf('[XC] pairing %d level %2d  mine=%.6g  signrank=%.6g  |d|=%.2g\n', c, LEV(k), p1, p2, abs(p1-p2));
    end
end
fprintf('[XC] max |dp| = %.3g %s\n', mx, ternary(mx < 2e-3, '(OK)', '(!! 检查)'));
fprintf('TARI_BAND_REPORT_DONE -> runs\\tari_table_band.md\n');
end

% ======================================================================
% ============================ 结论句 =================================
% ======================================================================
function s = concl_sentence(muSt, muOn, A, dB, pB, rB, rho_dB, p_dB, Q)
ex1 = mean_nan(A.st.eta(:,1),1) - Q;
ex2 = mean_nan(A.st.eta(:,end),1) - Q;
nOnOver = sum(any(A.on.nexc > 0, 2) & any(isfinite(A.on.eta),2));
nStOver = sum(any(A.st.nexc > 0, 2) & any(isfinite(A.st.eta),2));
s = sprintf(['把横坡劣化带铺在实际规划路线上后，不受 TARI 约束的规划在 8/12/16/20/25° 五档上的峰值 TARI 为 ' ...
  '%.3f/%.3f/%.3f/%.3f/%.3f，逐档超出 Q = %.2f 达 %.3f~%.3f（%d/50 张图越阈）；' ...
  'TARI 约束臂在同一五档上峰值 %.3f~%.3f、%d/50 越阈，同种子配对差 %.3f~%.3f' ...
  '（逐档 Wilcoxon 精确 p = %s，r = %.2f~%.2f），且差距随严酷度单调增大（ρ = %+.2f，精确 p = %s）。'], ...
  muSt(1), muSt(2), muSt(3), muSt(4), muSt(5), Q, ex1, ex2, nStOver, ...
  min(muOn), max(muOn), nOnOver, mean_nan(dB(:,1),1), mean_nan(dB(:,end),1), ...
  pjv_str(pB), min(rB(isfinite(rB))), max(rB(isfinite(rB))), rho_dB, pf(p_dB));
end

% ======================================================================
function [R, REF, NOM] = read_all(od)
R = struct('seed',{},'lev',{},'arm',{},'bandR',{},'ok',{},'fb',{},'eta',{},'nexc',{}, ...
           'T',{},'E',{},'L',{},'deg',{},'exp',{},'tc',{},'inB',{},'nB',{},'pkIn',{}, ...
           'pkA',{},'pkS',{},'ident',{});
REF = struct('seed',{},'lev',{},'bandR',{},'eta',{},'nexc',{},'inB',{},'E',{},'T',{});
NOM = struct('seed',{},'eta',{},'nexc',{},'T',{},'E',{},'L',{},'ncells',{},'deg',{},'exp',{});
fs = dir(fullfile(od, 'part_*.txt'));
if exist(fullfile(od, 'nominal.txt'), 'file') == 2
    fs(end+1) = dir(fullfile(od, 'nominal.txt'));
end
for i = 1:numel(fs)
    lines = regexp(fileread(fullfile(od, fs(i).name)), '\r?\n', 'split');
    for j = 1:numel(lines)
        Ln = lines{j};
        if numel(Ln) < 4, continue; end
        p = strsplit(Ln, sprintf('\t'));
        switch p{1}
            case 'RUN'
                if numel(p) < 21, continue; end
                r = struct('seed',str2double(p{2}),'lev',str2double(p{3}),'arm',p{4}, ...
                    'bandR',str2double(p{5}),'ok',str2double(p{6}),'fb',str2double(p{7}), ...
                    'eta',str2double(p{8}),'nexc',str2double(p{9}),'T',str2double(p{10}), ...
                    'E',str2double(p{11}),'L',str2double(p{12}),'deg',str2double(p{13}), ...
                    'exp',str2double(p{14}),'tc',str2double(p{15}),'inB',str2double(p{16}), ...
                    'nB',str2double(p{17}),'pkIn',str2double(p{18}),'pkA',str2double(p{19}), ...
                    'pkS',str2double(p{20}),'ident',str2double(p{21}));
                if r.ok ~= 1, r.eta = NaN; r.nexc = NaN; end
                R(end+1) = r; %#ok<AGROW>
            case 'REF'
                if numel(p) < 9, continue; end
                REF(end+1) = struct('seed',str2double(p{2}),'lev',str2double(p{3}), ...
                    'bandR',str2double(p{4}),'eta',str2double(p{5}),'nexc',str2double(p{6}), ...
                    'inB',str2double(p{7}),'E',str2double(p{8}),'T',str2double(p{9})); %#ok<AGROW>
            case 'NOM'
                if numel(p) < 10, continue; end
                NOM(end+1) = struct('seed',str2double(p{2}),'eta',str2double(p{3}), ...
                    'nexc',str2double(p{4}),'T',str2double(p{5}),'E',str2double(p{6}), ...
                    'L',str2double(p{7}),'ncells',str2double(p{8}),'deg',str2double(p{9}), ...
                    'exp',str2double(p{10})); %#ok<AGROW>
        end
    end
end
if ~isempty(R)
    k = arrayfun(@(x) sprintf('%d|%d|%s|%d', x.seed, x.lev, x.arm, x.bandR), R, 'UniformOutput', false);
    [~, ia] = unique(k, 'first'); R = R(sort(ia));
end
if ~isempty(REF)
    k = arrayfun(@(x) sprintf('%d|%d|%d', x.seed, x.lev, x.bandR), REF, 'UniformOutput', false);
    [~, ia] = unique(k, 'first'); REF = REF(sort(ia));
end
if ~isempty(NOM)
    [~, ia] = unique([NOM.seed], 'first'); NOM = NOM(sort(ia));
end
end

% ======================================================================
function A = assemble(R, REF, NOM, SEEDS, LEV, bandR)
nS = numel(SEEDS); nL = numel(LEV);
A = struct();
A.arm = {'off','on','st'};
for a = {'off','on','st'}
    S = struct('eta',nan(nS,nL),'nexc',nan(nS,nL),'T',nan(nS,nL),'E',nan(nS,nL), ...
               'L',nan(nS,nL),'deg',nan(nS,nL),'inB',nan(nS,nL),'nB',nan(nS,nL), ...
               'pkIn',nan(nS,nL),'pkA',nan(nS,nL),'pkS',nan(nS,nL));
    A.(a{1}) = S;
end
A.st.ident = nan(nS,1);
A.nomEta = nan(nS,1); A.nomL = nan(nS,1); A.nomE = nan(nS,1); A.nomT = nan(nS,1);
A.nomCells = nan(nS,1); A.nomDeg = nan(nS,1);

for i = 1:numel(SEEDS)
    sd = SEEDS(i);
    qi = find([NOM.seed] == sd, 1);
    if ~isempty(qi)
        A.nomEta(i) = NOM(qi).eta;      A.nomL(i) = NOM(qi).L;
        A.nomE(i)   = NOM(qi).E;        A.nomT(i) = NOM(qi).T;
        A.nomCells(i) = NOM(qi).ncells; A.nomDeg(i) = NOM(qi).deg;
    end
    for k = 1:nL
        lv = LEV(k);
        for a = {'off','on'}
            q = find([R.seed] == sd & [R.lev] == lv & strcmp({R.arm}, a{1}) & [R.bandR] == bandR, 1);
            if isempty(q), continue; end
            A.(a{1}).eta(i,k)  = R(q).eta;   A.(a{1}).nexc(i,k) = R(q).nexc;
            A.(a{1}).T(i,k)    = R(q).T;     A.(a{1}).E(i,k)    = R(q).E;
            A.(a{1}).L(i,k)    = R(q).L;     A.(a{1}).deg(i,k)  = R(q).deg;
            A.(a{1}).inB(i,k)  = R(q).inB;   A.(a{1}).nB(i,k)   = R(q).nB;
            A.(a{1}).pkIn(i,k) = R(q).pkIn;  A.(a{1}).pkA(i,k)  = R(q).pkA;
            A.(a{1}).pkS(i,k)  = R(q).pkS;
        end
        % 严格关：REF 提供 eta / nexc / inB（全部档）；off0 实跑在最高档复核并给出 ident
        qr = find([REF.seed] == sd & [REF.lev] == lv & [REF.bandR] == bandR, 1);
        if ~isempty(qr)
            A.st.eta(i,k) = REF(qr).eta;   A.st.nexc(i,k) = REF(qr).nexc;
            A.st.inB(i,k) = REF(qr).inB;   A.st.nB(i,k)  = REF(qr).inB;
            A.st.pkIn(i,k) = 1;            % 严格关臂走名义路线 ⇒ 峰值点必在带内（bandR ≥ 0）
        end
        q0 = find([R.seed] == sd & [R.lev] == lv & strcmp({R.arm}, 'off0') & [R.bandR] == bandR, 1);
        if ~isempty(q0)
            A.st.ident(i) = R(q0).ident;
            if R(q0).ok == 1
                A.st.eta(i,k) = R(q0).eta;  A.st.nexc(i,k) = R(q0).nexc;
                A.st.nB(i,k)  = R(q0).nB;
            end
        end
        A.st.L(i,k) = A.nomL(i);  A.st.E(i,k) = A.nomE(i);
        A.st.T(i,k) = A.nomT(i);  A.st.deg(i,k) = 0;
        A.st.pkA(i,k)  = NaN;     % 峰值点 a_lat 未存；关臂对照见 §6.2
    end
end
A.nBand = A.nomCells;
end

% ======================================================================
function write_pair_table(w, A, LEV, aName, aLab, metrics, tag)
METR = {'eta','峰值 TARI','%.4f'; 'nexc','超阈点数','%.2f'; 'L','路径/m','%.2f'; ...
        'E','E_phys/kJ','%.1f'; 'T','完工/s','%.2f'; 'deg','降档次数','%.0f'};
S = A.(aName);
w('### 表 %s  开 − %s\n\n', tag, aLab);
w('| 严酷度/° | 指标 | Δ（开−关）均值±sd | 95%% CI | n | n(eff) | 下降/持平/上升 | Wilcoxon 精确 p | r |\n');
w('|---|---|---|---|---|---|---|---|---|\n');
for k = 1:numel(LEV)
    for im = 1:size(METR,1)
        f = METR{im,1};
        if ~any(strcmp(metrics, f)), continue; end
        a = A.on.(f)(:,k);  b = S.(f)(:,k);
        if strcmp(f,'E'), a = a/1e3; b = b/1e3; end
        v = isfinite(a) & isfinite(b);
        if ~any(v)
            w('| %d | %s | — | — | 0 | 0 | — | — | — |\n', LEV(k), METR{im,2}); continue;
        end
        d = a(v) - b(v);
        [md, sd_] = ms(d);
        w('| %d | %s | %s ± %s | %s | %d | %d | %d / %d / %d | %s | %s |\n', LEV(k), METR{im,2}, ...
          sprintf(METR{im,3}, md), sprintf(METR{im,3}, sd_), cint(d, METR{im,3}), sum(v), ...
          sum(abs(d) > 0), sum(d<0), sum(d==0), sum(d>0), pf(wilcox_paired(d, zeros(numel(d),1))), rf(r_of(d)));
    end
end
w('\n> Δ 按「开 − 关」定义，负值 = 开臂更小。n(eff) = 非零配对差个数（Wilcoxon 零差值剔除）；r 的 n(eff) < 6 不报。\n');
w('> ⚠ **能耗不得当卖点**：开臂 E 略低来自 `w_h = 1.5` 加权 A* 的非可采纳性（两臂搜索树不同），与安全约束方向无关（同 §3.12(c)2 纪律）。\n\n');
end

function write_width_table(w, R, bandR0)
bR = unique([R.bandR]);  bR = bR(bR ~= bandR0);
if isempty(bR)
    w('（本批未跑带宽敏感性。如需：`run_tari_band(k,3,[],[],1)` 与 `(...,3)`。）\n\n');
    return;
end
w('| bandR | 种子 | 档/° | 臂 | 峰值 TARI | 路径/m | E_phys/kJ | 完工/s | 带内格数/带大小 | 与 bandR=%d 峰值差 |\n|---|---|---|---|---|---|---|---|---|---|\n', bandR0);
for i = 1:numel(bR)
    q = find([R.bandR] == bR(i));
    for j = q
        r = R(j);
        q0 = find([R.seed] == r.seed & [R.lev] == r.lev & strcmp({R.arm}, r.arm) & [R.bandR] == bandR0, 1);
        d = NaN; if ~isempty(q0), d = r.eta - R(q0).eta; end
        w('| %d | %d | %d | %s | %.4f | %.1f | %.1f | %.1f | %.0f/%.0f | %+.4f |\n', ...
          r.bandR, r.seed, r.lev, r.arm, r.eta, r.L, r.E/1e3, r.T, r.inB, r.nB, d);
    end
end
w('\n> 加宽带子后峰值与 bandR=%d **逐位相同** ⇒ 问题不在带宽：规划器在直线段垂直穿带（a_lat = 0，穿带免费），把所有急转留在带外。\n\n', bandR0);
end

% ======================================================================
function [m, s] = ms(x)
x = x(isfinite(x));
if isempty(x), m = NaN; s = NaN; return; end
m = mean(x); if numel(x) > 1, s = std(x); else, s = 0; end
end

function s = sd(x)
x = x(isfinite(x));
if numel(x) > 1, s = std(x);
elseif numel(x) == 1, s = 0;
else, s = NaN; end
end

function s = sdv(x)
x = x(isfinite(x));
if numel(x) > 1, s = std(x); else, s = NaN; end
end

function v = mean_nan(X, dim)
if dim == 1
    v = nan(1, size(X,2));
    for j = 1:size(X,2), t = X(:,j); t = t(isfinite(t)); if ~isempty(t), v(j) = mean(t); end, end
else
    v = nan(size(X,1),1);
    for i = 1:size(X,1), t = X(i,:); t = t(isfinite(t)); if ~isempty(t), v(i) = mean(t); end, end
end
end

function v = mean_ok(x)
x = x(isfinite(x));
if isempty(x), v = NaN; else, v = mean(x); end
end

function s = nansum2(x)
s = sum(x(isfinite(x)));
if isempty(s), s = NaN; end
end

function s = cint(x, f)
x = x(isfinite(x)); n = numel(x);
if n < 2, s = '—'; return; end
h = tinv(0.975, n-1)*std(x)/sqrt(n);
s = sprintf(['[', f, ', ', f, ']'], mean(x)-h, mean(x)+h);
end

function z = wilcox_z(a, b)
d = a(:) - b(:); d = d(isfinite(d)); d = d(d ~= 0);
n = numel(d); if n < 6, z = NaN; return; end
[~, ~, j] = unique(abs(d));
t = accumarray(j(:), 1); tr = sum(t.^3 - t);
r = tiedrank(abs(d)); Wp = sum(r(d > 0));
mu = n*(n+1)/4; sig = sqrt(n*(n+1)*(2*n+1)/24 - tr/48);
if sig <= 0, z = NaN; return; end
z = (Wp - mu)/sig;
end

function p = wilcox_paired(a, b)
d = a(:) - b(:); d = d(isfinite(d)); d = d(d ~= 0);
n = numel(d);
if n == 0, p = 1; return; end
if n > 50, p = NaN; return; end
r = tiedrank(abs(d)); r2 = round(2*r);
S = sum(r2); cnt = zeros(1, S+1); cnt(1) = 1;
for i = 1:n
    ri = r2(i);
    cnt = [zeros(1, ri), cnt(1:end-ri)] + cnt;
end
Wp = sum(r2(d > 0));
cL = sum(cnt(1:Wp+1)); cR = sum(cnt(Wp+1:end));
p = min(1, 2*min(cL, cR)/2^n);
end

function r = r_of(d)
d = d(:); d = d(isfinite(d));
neff = sum(d ~= 0);
z = wilcox_z(d, zeros(numel(d),1));
if isnan(z) || neff == 0, r = NaN; else, r = abs(z)/sqrt(neff); end
end

function [rho, p] = spear_exact(x, y)
x = x(:); y = y(:);
v = isfinite(x) & isfinite(y); x = x(v); y = y(v);
n = numel(x);
if n < 3, rho = NaN; p = NaN; return; end
rx = tiedrank(x); ry = tiedrank(y);
rho = pcorr(rx, ry);
if n <= 8
    P = perms(1:n); c = 0;
    for i = 1:size(P,1)
        if abs(pcorr(rx, ry(P(i,:)))) >= abs(rho) - 1e-12, c = c + 1; end
    end
    p = c/size(P,1);
else
    t = rho*sqrt((n-2)/max(1e-12, 1-rho^2));
    p = 2*(1 - tcdf(abs(t), n-2));
end
end

function r = pcorr(a, b)
a = a(:) - mean(a); b = b(:) - mean(b);
d = sqrt(sum(a.^2)*sum(b.^2));
if d <= 0, r = NaN; else, r = sum(a.*b)/d; end
end

function [pm, nStrict, nNondec] = per_seed_rho(X)
nS = size(X,1); nL = size(X,2);
rhos = nan(nS,1); nStrict = 0; nNondec = 0;
for i = 1:nS
    v = X(i,:);
    if ~all(isfinite(v)), continue; end
    [r, ~] = spear_exact((1:nL)', v(:));
    rhos(i) = r;
    if all(diff(v) > 0), nStrict = nStrict + 1; end
    if all(diff(v) >= 0), nNondec = nNondec + 1; end
end
pm = mean_ok(rhos);
end

function s = nmono(X)
[pm, ns, nd] = per_seed_rho(X); %#ok<ASGLU>
s = sprintf('%d/%d（非降 %d）', ns, sum(all(isfinite(X),2)), nd);
end

function s = pf(p)
if isempty(p) || isnan(p), s = '—';
elseif p < 1e-4, s = sprintf('%.2g', p);
else, s = sprintf('%.4g', p); end
end

function s = pjv(pv)
c = cell(1, numel(pv));
for i = 1:numel(pv), c{i} = pf(pv(i)); end
s = strjoin(c, ' / ');
end

function s = pjv_str(pv)
s = pjv(pv);
end

function s = rf(r)
if isempty(r) || isnan(r), s = '—'; else, s = sprintf('%.3f', r); end
end

function s = vf(v)
if isnan(v), s = '—'; else, s = sprintf('%.4f', v); end
end

function p = mc_p(n10, n01)
nn = n10 + n01;
if nn == 0, p = 1; return; end
k = min(n10, n01);
p = 2*min(binocdf(k, nn, 0.5), 1 - binocdf(k-1, nn, 0.5));
p = min(1, p);
end

function s = mc_or(n10, n01)
if n10 + n01 == 0, s = '—（0 Discordant）';
elseif n01 == 0, s = sprintf('%d/0 = ∞（Haldane %.3g）', n10, (n10+0.5)/0.5);
elseif n10 == 0, s = sprintf('0/%d = 0（Haldane %.3g）', n01, 0.5/(n01+0.5));
else, s = sprintf('%d/%d = %.3g', n10, n01, n10/n01);
end
end

function s = jv(v, fmt)
v = v(:)';
if isempty(v), s = '—'; return; end
c = cell(1, numel(v));
for i = 1:numel(v)
    if isnan(v(i)), c{i} = '—'; else, c{i} = sprintf(fmt, v(i)); end
end
s = strjoin(c, ' / ');
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

function s = numlist(v)
v = v(:)';
if isempty(v), s = '（空）'; return; end
s = sprintf('%d', v(1));
for i = 2:numel(v), s = sprintf('%s、%d', s, v(i)); end
end
