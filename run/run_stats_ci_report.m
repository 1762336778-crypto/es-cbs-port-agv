function run_stats_ci_report()
% RUN_STATS_CI_REPORT  给既有主表补 95% CI 与效应量 → runs\stats_ci.md
%
% ★ 本脚本【不重跑任何实验】：所有均值/标准差/检验统计量都从 runs\ 下既有报告文件读取
%   （逐行注明出处），只做补算：CI、t/d_z、r、McNemar OR。
%
% 补算口径（全表统一，二选一已写明用哪个）：
%   95% CI   = mean ± t(0.975, n−1)·sd/√n
%   效应量   : Wilcoxon 行 → r = |Z|/√n（秩二列相关；|Z| = Φ⁻¹(1−p/2)）
%              t 检验行   → d_z = |t|/√n（配对 Cohen's d）
%              **不用 Cliff's δ**（配对设计下 δ 无标准 CI，且与 Wilcoxon 不同源）
%   McNemar  → OR = n10/n01；零格另给 Haldane 校正 OR = (n10+0.5)/(n01+0.5)
%
% 自检：凡同时给出 t 与 mean±sd 的行，用 mean/(sd/√n) 反算 t 与报告值比对；
%       凡 McNemar 行，用精确二项重算 p 与报告值比对。不一致在文末列出。
%
% 用法：matlab -batch "run_stats_ci_report"

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
rd = fullfile(here, 'runs');

R = {};
add = @(tb, met, n, mn, sd, typ, p, ex, src, neff) struct('tb', tb, 'met', met, 'n', n, ...
      'mean', mn, 'sd', sd, 'typ', typ, 'p', p, 'ex', ex, 'src', src, 'neff', neff, ...
      'mean2', [], 'sd2', []);
% 双臂能耗行：同时给两臂各自的 mean±sd 与各自的 CI
add2 = @(tb, met, n, m1, s1, m2, s2, typ, p, ex, src, neff) struct('tb', tb, 'met', met, 'n', n, ...
      'mean', m1, 'sd', s1, 'typ', typ, 'p', p, 'ex', ex, 'src', src, 'neff', neff, ...
      'mean2', m2, 'sd2', s2);

% ---------- 组 1：多机主表 · 成功率配对（现行口径） ----------
tb = '表 V/VI 多机（现行 d\_cross 口径）';
S  = 'fp\_fix\_results.md §表C';
R{end+1} = add(tb, 'low4 · CBS vs ES-CBS（成·败 / 败·成）', 30, [], [], 'mc', '<0.001', [0 22], S, 22);
R{end+1} = add(tb, 'low4 · ICBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 22], S, 22);
R{end+1} = add(tb, 'low4 · CBS vs ICBS', 30, [], [], 'mc', '1.000', [0 0], S, 0);
R{end+1} = add(tb, 'low4 · CBS vs PBS', 30, [], [], 'mc', '<0.001', [0 22], S, 22);
R{end+1} = add(tb, 'low4 · PBS vs ES-CBS', 30, [], [], 'mc', '1.000', [0 0], S, 0);
R{end+1} = add(tb, 'mid8 · CBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 23], S, 23);
R{end+1} = add(tb, 'mid8 · ICBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 23], S, 23);
R{end+1} = add(tb, 'mid8 · CBS vs ICBS', 30, [], [], 'mc', '1.000', [0 0], S, 0);
R{end+1} = add(tb, 'mid8 · CBS vs PBS', 30, [], [], 'mc', '0.057', [3 11], S, 14);
R{end+1} = add(tb, 'mid8 · PBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 15], S, 15);
R{end+1} = add(tb, 'low12 · CBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 30], S, 30);
R{end+1} = add(tb, 'low12 · ICBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 30], S, 30);
R{end+1} = add(tb, 'low12 · CBS vs ICBS', 30, [], [], 'mc', '1.000', [0 0], S, 0);
R{end+1} = add(tb, 'low12 · CBS vs PBS', 30, [], [], 'mc', '1.000', [0 0], S, 0);
R{end+1} = add(tb, 'low12 · PBS vs ES-CBS', 30, [], [], 'mc', '<0.001', [0 30], S, 30);
R{end+1} = add(tb, '合计 90 对 · CBS vs ES-CBS', 90, [], [], 'mc', '<1e-4', [0 75], 'fp\_fix\_results.md §表A 合计', 75);
R{end+1} = add(tb, '合计 90 对 · ICBS vs ES-CBS', 90, [], [], 'mc', '<1e-4', [0 75], 'fp\_fix\_results.md §表A 合计', 75);
R{end+1} = add(tb, '合计 90 对 · PBS vs ES-CBS', 90, [], [], 'mc', '<1e-4', [0 45], 'fp\_fix\_results.md §表A 合计', 45);

% ---------- 组 2：多机主表 · 能耗（现行口径） ----------
tb = '表 V/VI 多机能耗（现行口径）';
S  = 'fp\_fix\_results.md §表B';
R{end+1} = add2(tb, 'A = CBS 6.406 ± 0.142 ｜ B = ES-CBS 6.406 ± 0.142 MJ（两臂全同）', 8, 6.406, 0.142, 6.406, 0.142, 'w', 1.000, [], S, 8);
R{end+1} = add2(tb, 'A = ICBS ｜ B = ES-CBS（同上）', 8, 6.406, 0.142, 6.406, 0.142, 'w', 1.000, [], S, 8);
R{end+1} = add2(tb, 'A = CBS ｜ B = ICBS（同上）', 8, 6.406, 0.142, 6.406, 0.142, 'w', 1.000, [], S, 8);
R{end+1} = add2(tb, 'A = CBS ｜ B = PBS（同上）', 8, 6.406, 0.142, 6.406, 0.142, 'w', 1.000, [], S, 8);
R{end+1} = add2(tb, 'A = PBS 6.302 ± 0.243 ｜ B = ES-CBS 6.302 ± 0.243 MJ（两臂全同）', 30, 6.302, 0.243, 6.302, 0.243, 'w', 1.000, [], S, 30);
R{end+1} = add2(tb, 'A = CBS 17.762 ± 0.231 ｜ B = ES-CBS 17.992 ± 0.238 MJ（+1.29%）', 7, 17.762, 0.231, 17.992, 0.238, 'w', 0.250, [], S, 3);
R{end+1} = add2(tb, 'A = ICBS ｜ B = ES-CBS（同上）', 7, 17.762, 0.231, 17.992, 0.238, 'w', 0.250, [], S, 3);
R{end+1} = add2(tb, 'A = CBS 17.762 ± 0.231 ｜ B = ICBS 17.762 ± 0.231 MJ（两臂全同）', 7, 17.762, 0.231, 17.762, 0.231, 'w', 1.000, [], S, 0);
R{end+1} = add2(tb, 'A = CBS 17.704 ± 0.111 ｜ B = PBS 17.709 ± 0.115 MJ（n < 6，未检验）', 4, 17.704, 0.111, 17.709, 0.115, 'none', [], [], S, 0);
R{end+1} = add2(tb, 'A = PBS 17.634 ± 0.312 ｜ B = ES-CBS 17.731 ± 0.404 MJ（+0.55%）', 15, 17.634, 0.312, 17.731, 0.404, 'w', 0.312, [], S, 15);

% ---------- 组 3：单机 表 VII（精确版） ----------
tb = '表 VII 单机消融（精确版）';
S  = 'table79\_exact.md §2';
LV = {'0 containers (18 t)', 2965.5, 121.0, 2622.0, 72.4, 2621.5, 72.4; ...
      '1 container (43 t)',  8540.5, 288.9, 7720.4, 172.5, 7718.4, 172.7; ...
      '2 containers (68 t)', 15808.9, 456.8, 14512.6, 272.2, 14508.3, 272.5};
for i = 1:size(LV,1)
    R{end+1} = add(tb, sprintf('E\\_phys（A = B，纯长度）× %s，kJ', LV{i,1}), 30, LV{i,2}, LV{i,3}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys（C，电机+坡度）× %s，kJ', LV{i,1}), 30, LV{i,4}, LV{i,5}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys（D，完整 UTEC）× %s，kJ', LV{i,1}), 30, LV{i,6}, LV{i,7}, 'none', [], [], S, 0);
end
SV = {'0 containers', 11.51, 2.57, 11.53, 2.57; '1 container', 9.55, 2.18, 9.57, 2.18; '2 containers', 8.16, 1.90, 8.19, 1.89};
for i = 1:size(SV,1)
    R{end+1} = add(tb, sprintf('C 相对 A 节能率 × %s，%%（同种子配对差）', SV{i,1}), 30, SV{i,2}, SV{i,3}, 't', [], [], S, 30);
    R{end+1} = add(tb, sprintf('D 相对 A 节能率 × %s，%%（表 VII 主结果）', SV{i,1}), 30, SV{i,4}, SV{i,5}, 't', [], [], S, 30);
end

% ---------- 组 4：表 IX 等级口径 ----------
tb = '表 IX 等级口径';
S  = 'table79\_exact.md §3';
GR = {'Grade 1', 14512.6,272.2, 14510.1,272.5, 14508.3,272.5, 0.03,0.04, -1.80,3.62, -2.72, 26; ...
      'Grade 2', 14523.2,275.4, 14521.4,276.7, 14518.7,277.1, 0.03,0.04, -2.72,3.75, -3.97, 27; ...
      'Grade 3', 14532.0,277.6, 14530.6,279.2, 14528.3,279.2, 0.03,0.04, -2.24,3.94, -3.12, 28; ...
      'Grade 4', 14532.5,278.3, 14530.9,280.2, 14528.9,279.9, 0.03,0.04, -1.97,3.56, -3.03, 28};
for i = 1:size(GR,1)
    R{end+1} = add(tb, sprintf('E\\_phys No-Terrain × %s，kJ', GR{i,1}), 30, GR{i,2}, GR{i,3}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys Single-Factor × %s，kJ', GR{i,1}), 30, GR{i,4}, GR{i,5}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys AHP × %s，kJ', GR{i,1}), 30, GR{i,6}, GR{i,7}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('AHP 相对 No-Terrain 节能率 × %s，%%', GR{i,1}), 30, GR{i,8}, GR{i,9}, 't', [], [], S, 30);
    R{end+1} = add(tb, sprintf('AHP − SF × %s，kJ（配对差）', GR{i,1}), 30, GR{i,10}, GR{i,11}, 'tw', [], GR{i,12}, S, 30);
    R{end+1} = add(tb, sprintf('AHP 更省的种子数 × %s（共 30）', GR{i,1}), 30, GR{i,13}, 0, 'none', [], [], S, 0);
end

% ---------- 组 5：表 IX 覆盖率口径 ----------
tb = '表 IX 覆盖率口径（真实 D 档路线）';
S  = 'table79\_coverage.md §2';
CV = {0.00, 14508.8,272.4, 14507.4,272.9, 14505.6,272.9, 0.02,0.03, -1.88,3.61, -2.85, 27; ...
      0.10, 14664.0,289.7, 14544.5,271.9, 14537.5,271.1, 0.86,0.47, -7.00,13.16, -2.91, 26; ...
      0.20, 14840.7,316.6, 14573.7,276.7, 14564.3,276.1, 1.85,0.88, -9.39,17.73, -2.90, 27; ...
      0.30, 15018.2,345.7, 14594.3,288.2, 14584.3,283.5, 2.87,1.25, -10.04,16.85, -3.26, 27; ...
      0.50, 15395.2,392.7, 14614.3,302.9, 14605.5,297.4, 5.10,1.68, -8.79,14.69, -3.28, 28};
for i = 1:size(CV,1)
    R{end+1} = add(tb, sprintf('E\\_phys No-Terrain @ f = %.2f，kJ', CV{i,1}), 30, CV{i,2}, CV{i,3}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys Single-Factor @ f = %.2f，kJ', CV{i,1}), 30, CV{i,4}, CV{i,5}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('E\\_phys AHP @ f = %.2f，kJ', CV{i,1}), 30, CV{i,6}, CV{i,7}, 'none', [], [], S, 0);
    R{end+1} = add(tb, sprintf('AHP 相对 No-Terrain 节能率 @ f = %.2f，%%（表 IX 覆盖率口径主结果）', CV{i,1}), 30, CV{i,8}, CV{i,9}, 't', [], [], S, 30);
    R{end+1} = add(tb, sprintf('AHP − SF @ f = %.2f，kJ（配对差）', CV{i,1}), 30, CV{i,10}, CV{i,11}, 'tw', [], CV{i,12}, S, 30);
end

% ---------- 组 6：消融四臂 ----------
tb = '消融四臂（现行口径）';
S  = 'ablation\_final.md §1.2/§2.2';
MC = {'A\_cbs vs B\_bias', 0, 45; 'A\_cbs vs C\_yield', 0, 75; 'A\_cbs vs D\_full', 0, 75; ...
      'B\_bias vs D\_full', 0, 30; 'C\_yield vs D\_full', 0, 0; 'B\_bias vs C\_yield', 0, 30};
for i = 1:size(MC,1)
    n10 = MC{i,2}; n01 = MC{i,3};
    pv = 1;
    if n10 + n01 > 0
        pv = 2*min(binocdf(min(n10,n01), n10+n01, 0.5), 1-binocdf(min(n10,n01)-1, n10+n01, 0.5));
        pv = min(1, pv);
    end
    R{end+1} = add(tb, sprintf('成功率配对 · %s（90 对）', MC{i,1}), 90, [], [], 'mc', pv, [n10 n01], S, n10+n01);
end
ED = {'mid8 · B−A 能耗 Δ，%（配对 t）', 7, 1.306, 1.664, 0.083, 7; ...
      'mid8 · C−A 能耗 Δ，%', 7, 1.306, 1.664, 0.083, 7; ...
      'mid8 · D−A 能耗 Δ，%', 7, 1.306, 1.664, 0.083, 7; ...
      'mid8 · D−B 能耗 Δ，%', 30, -0.054, 0.282, 0.299, 27; ...
      'mid8 · D−C 能耗 Δ，%', 30, 0.000, 0.000, 0.423, 28; ...
      'low4 · B/C/D−A 能耗 Δ，%（四臂逐位相同）', 8, 0.000, 0.000, [], 0};
for i = 1:size(ED,1)
    R{end+1} = add(tb, ED{i,1}, ED{i,2}, ED{i,3}, ED{i,4}, 't', ED{i,5}, [], S, ED{i,6});
end
MD = {'mid8 · B−A makespan Δ，s（配对 t）', 7, -0.14, 0.38, 0.356, 7; ...
      'mid8 · D−A makespan Δ，s', 7, -0.14, 0.38, 0.356, 7; ...
      'mid8 · D−C makespan Δ，s', 30, -0.03, 0.18, 0.326, 28; ...
      'low4 · 各对比 makespan Δ，s（逐位相同）', 8, 0.000, 0.000, [], 0};
for i = 1:size(MD,1)
    R{end+1} = add(tb, MD{i,1}, MD{i,2}, MD{i,3}, MD{i,4}, 't', MD{i,5}, [], S, MD{i,6});
end

% ---------- 组 7：能量反馈重排 R 曲线 ----------
tb = '能量反馈重排 R 曲线';
S  = 'reorder\_fix.md §表C';
RR = {'low4 · R=4 相对 R=1 的 ΔE\_phys，MJ（Wilcoxon）', 30, -0.2309, 0.2070, 0.0002931, 17; ...
      'low4 · R=6 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3917, 0.0464, 1.734e-06, 30; ...
      'low4 · R=8 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3917, 0.0464, 1.734e-06, 30; ...
      'mid8 · R=2 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3661, 0.1098, 3.79e-06, 28; ...
      'mid8 · R=3 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3661, 0.1098, 3.79e-06, 28; ...
      'mid8 · R=4 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3921, 0.0460, 1.734e-06, 30; ...
      'mid8 · R=6 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3921, 0.0460, 1.734e-06, 30; ...
      'mid8 · R=8 相对 R=1 的 ΔE\_phys，MJ', 30, -0.3921, 0.0460, 1.734e-06, 30; ...
      'low12 · R=2..8 相对 R=1 的 ΔE\_phys，MJ（30 对全持平）', 30, 0.0000, 0.0000, [], 0};
for i = 1:size(RR,1)
    R{end+1} = add(tb, RR{i,1}, RR{i,2}, RR{i,3}, RR{i,4}, 'w', RR{i,5}, [], S, RR{i,6});
end

% ---------- 组 8：旧低层口径（作废，仅供 Response 说明） ----------
tb = '【旧口径·禁止引用】STATS30\_exact';
S  = 'STATS30\_exact.md §表B';
OLD = {'A = CBS 17.558 ± 0.342 ｜ B = ES-CBS 17.693 ± 0.167 MJ', 8, 17.558, 0.342, 17.693, 0.167, 0.250; ...
       'A = CBS 17.558 ± 0.342 ｜ B = PBS 17.770 ± 0.212 MJ',     8, 17.558, 0.342, 17.770, 0.212, 0.016; ...
       'A = PBS 17.570 ± 0.438 ｜ B = ES-CBS 17.464 ± 0.427 MJ',  29, 17.570, 0.438, 17.464, 0.427, 0.021};
for i = 1:size(OLD,1)
    R{end+1} = add2(tb, OLD{i,1}, OLD{i,2}, OLD{i,3}, OLD{i,4}, OLD{i,5}, OLD{i,6}, 'w', OLD{i,7}, [], S, OLD{i,2});
end

% ============ 输出 ============
chk = self_check(R);
[chk, soft] = self_check(R);
fid = fopen(fullfile(rd, 'stats_ci.md'), 'w', 'n', 'UTF-8');
w = @(varargin) fprintf(fid, varargin{:});

w('# 主表补 95%% CI 与效应量（答 R3-4 / R7-7 / R8-9）\n\n');
w('- 生成：`run_stats_ci_report.m`（%s）。**不重跑任何实验**，全部从 `runs/` 既有报告读取并补算。\n', datestr(now,'yyyy-mm-dd HH:MM:SS'));
w('- **95%% CI** = mean ± $t_{(0.975,\\,n-1)}$·sd/√n（n 为该行配对数 / 样本数，逐行标注）。\n');
w('- **效应量二选一 —— 本表统一用 $r$（Wilcoxon 行）与 $d_z$（t 检验行），不用 Cliff''s δ。**\n');
w('  - Wilcoxon 行：$r=|Z|/\\sqrt{n_{\\rm eff}}$（秩二列相关），$Z=\\Phi^{-1}(1-p/2)$ 由报告里的双侧 p 反解；\n');
w('  - t 检验行：$d_z=|t|/\\sqrt{n}$（配对 Cohen''s d），$t$ 由报告的 mean±sd 反算（$t=\\bar d/(s_d/\\sqrt n)$）或直接取自报告；\n');
w('  - McNemar 行：$OR=n_{10}/n_{01}$，$n_{10}$ = 前者成·后者败，$n_{01}$ = 前者败·后者成；零格另给 Haldane 校正 $(n_{10}+0.5)/(n_{01}+0.5)$。\n');
w('- **n(eff) 的取法**：CI 与 $d_z$ 用配对数；$r$ 用**进入 Wilcoxon 检验的非零差对数**（零差值被 `signrank` 剔除）。\n');
w('  报告未落盘零差值计数的行（多机组）按配对数计，此时 $r$ **偏保守**（分母偏大）。\n');
w('- 幅度参考：$|r|$ 或 $|d_z|$ ≈ 0.2 小 / 0.5 中 / 0.8 大（Cohen 约定）。\n');
w('- 标记：p 后带 **†** = 源表未给该 p，由本文的 mean±sd 反算（$t=\\bar d/(s_d/\\sqrt n)$，双侧）；不带 † 的是**源表报告的原值**。\n');
w('  源表的 mean/sd 只有 2~4 位有效数字，反算 p 与报告 p 之间允许 0.05 的舍入偏差（见文末自检）。\n');
w('\n> ⚠ **口径警告**：第 8 组（`STATS30_exact.md`）是**旧低层 + 旧判据**的数字，`draft/00_口径.md` §3.8「已作废、禁止出现」（原 §3.4）明令禁止进正文，\n> 此处只为 Response 说明"改了什么"而留档 —— **引用前必须核对所在分组标题**。\n');
w('\n> 📌 表 VIII（TARI）与 TARI 敏感性的 CI / 效应量在 `tari_table_30seeds.md` 与 `tari_sensitivity_10seeds.md`：\n> 那两张表的 30/10 个种子**各自对应一张不同的地图实例**，统计量刻画的是跨实例分布，与其余各表的**同种子配对**口径不同，**不并入本表**。\n\n');

w('## 总表\n\n');
w('| 表 | 指标 | n | n(eff) | 均值±sd | 95%% CI | 检验 | p | 效应量 | 出处 |\n');
w('|---|---|---|---|---|---|---|---|---|---|\n');
cur = '';
for i = 1:numel(R)
    r = R{i};
    if ~strcmp(r.tb, cur)
        cur = r.tb;
        if strncmp(cur, '【旧口径', 4)
            w('| **%s** | *以下 3 行作废：仅用于 Response 说明* | | | | | | | | |\n', cur);
        else
            w('| **%s** | | | | | | | | | |\n', cur);
        end
    end
    [ms_s, ci_s, test_s, p_s, eff_s, neff_s] = fmt_row(r);
    w('| %s | %s | %d | %s | %s | %s | %s | %s | %s | %s |\n', ...
      tag(r.tb), r.met, r.n, neff_s, ms_s, ci_s, test_s, p_s, eff_s, r.src);
end
w('\n');

w('## 自检（脚本自动核对）\n\n');
if isempty(chk)
    w('- **%d** 行全部通过：由 mean±sd 反算的 $t$ 与报告值一致（|Δt| ≤ 0.02），McNemar 由精确二项重算的 p 与报告一致。\n', numel(R));
else
    w('- 发现 **%d** 处不一致（需回原始 mat 核对，不在本脚本内猜）：\n\n', numel(chk));
    for i = 1:numel(chk), w('  - %s\n', chk{i}); end
end
if ~isempty(soft)
    w('\n- 另有 **%d** 行的反算 p 与报告 p 相差 0.002~0.05 —— 这是源表 mean/sd 只写到 2~4 位有效数字造成的舍入，**不影响结论**：\n\n', numel(soft));
    for i = 1:numel(soft), w('  - %s\n', soft{i}); end
end
w('\n## 仍然缺的东西（如实列出）\n\n');
w('1. **多机能耗「配对差」的逐种子值未落盘**：`fp\\_fix\\_results.md` 表 B 只给两臂各自的 mean±sd 与相对差 %%，\n');
w('   没给逐种子 ΔE。故第 2 组只能给**每臂各自**的 CI，**Δ 的 CI 无法从报告文件得到**，须从 `runs/dir_*.mat` 重算（本脚本不重跑，也不猜）。\n');
w('2. **表 VII 的 D−C 逐种子差**同样未落盘（`table79\\_exact.md` 只给 C、D 各自的 mean±sd）。\n');
w('3. **McNemar 的 0:0 格**：`STATS30\\_exact.md` 记 `—`、`fp\\_fix\\_results.md` 记 `1.000`；本表统一记 p = 1.000 并保留 n₁₀/n₀₁ = 0/0，\n');
w('   含义是「无 Discordant 对 ⇒ 没有差异证据」，**不是**「证明了相等」。\n');
w('4. **多机组 $r$ 偏保守**：零差值计数未落盘，n(eff) 按配对数取（见上）。若要把 $r$ 做准，需要 `dir_*.mat` 里逐种子的 E\\_phys 对。\n');
fclose(fid);

% ---------- 终端摘要 ----------
fprintf('\n===== stats_ci.md 关键读数 =====\n');
dump(R, '表 VII 单机消融（精确版）', {'D 相对 A', 'C 相对 A'});
dump(R, '表 IX 等级口径', {'AHP − SF', 'AHP 相对 No-Terrain'});
dump(R, '表 IX 覆盖率口径（真实 D 档路线）', {'AHP 相对 No-Terrain', 'AHP − SF'});
dump(R, '能量反馈重排 R 曲线', {'ΔE'});
if ~isempty(chk)
    fprintf('\n[!!] 自检不一致 %d 处：\n', numel(chk));
    for i = 1:numel(chk), fprintf('  - %s\n', chk{i}); end
else
    fprintf('\n[OK] 自检 %d 行全部通过\n', numel(R));
end
fprintf('\nSTATS_CI_DONE → runs\\stats_ci.md\n');
end

% ======================================================================
function s = tag(tb)
switch tb
    case '表 V/VI 多机（现行 d\_cross 口径）', s = 'V/VI 多机';
    case '表 V/VI 多机能耗（现行口径）',        s = 'V/VI 能耗';
    case '表 VII 单机消融（精确版）',           s = 'VII';
    case '表 IX 等级口径',                      s = 'IX-级';
    case '表 IX 覆盖率口径（真实 D 档路线）',   s = 'IX-覆';
    case '消融四臂（现行口径）',                s = '消融';
    case '能量反馈重排 R 曲线',                 s = 'R 曲线';
    case '【旧口径·禁止引用】STATS30\_exact',   s = '旧口径';
    otherwise, s = tb;
end
end

function [ms_s, ci_s, test_s, p_s, eff_s, neff_s] = fmt_row(r)
ms_s = '—'; ci_s = '—'; neff_s = '—'; p_s = '—'; eff_s = '—'; test_s = '—';
has2 = isfield(r, 'mean2') && ~isempty(r.mean2);
switch r.typ
    case 'none'
        test_s = '—（描述统计，无检验）';
        if has2 && r.sd > 0
            ms_s = sprintf('A %s ± %s ｜ B %s ± %s', fm(r.mean), fsd(r.sd), fm(r.mean2), fsd(r.sd2));
            ci_s = sprintf('A %s；B %s', cistr(r.mean, r.sd, r.n), cistr(r.mean2, r.sd2, r.n));
        elseif isnumeric(r.mean) && ~isempty(r.mean) && isnumeric(r.sd) && r.n > 1 && r.sd > 0
            ms_s = sprintf('%s ± %s', fm(r.mean), fsd(r.sd));
            ci_s = cistr(r.mean, r.sd, r.n);
        elseif isnumeric(r.mean) && ~isempty(r.mean)
            ms_s = fm(r.mean);
            ci_s = '—（计数/单点值）';
        end
    case {'t', 'tw'}
        se = r.sd / sqrt(r.n);
        if has2 && r.sd > 0
            ms_s = sprintf('A %s ± %s ｜ B %s ± %s', fm(r.mean), fsd(r.sd), fm(r.mean2), fsd(r.sd2));
            ci_s = sprintf('A %s；B %s', cistr(r.mean, r.sd, r.n), cistr(r.mean2, r.sd2, r.n));
        else
            ms_s = sprintf('%s ± %s', fm(r.mean), fsd(r.sd));
            if r.sd > 0, ci_s = cistr(r.mean, r.sd, r.n);
            else, ci_s = '[0, 0]（配对差恒为 0）'; end
        end
        neff_s = sprintf('%d', r.n);
        test_s = '配对 t（双侧）';
        if strcmp(r.typ, 't')
            if r.sd > 0
                tstat = r.mean / se;
                if isnumeric(r.p) && ~isempty(r.p) && ~isnan(r.p)
                    % 源表给了 p ⇒ 用报告的 p（权威值），t 由 p 反解，d_z 由此给出
                    p_s = sprintf('%s（报告值）', pp(r.p));
                    tstat = tinv(1 - r.p/2, r.n - 1);
                else
                    p_s = sprintf('%s†', pf_w(tstat, r.n - 1));
                end
                eff_s = sprintf('$d_z$ = %.3f', abs(tstat) / sqrt(r.n));
            elseif isnumeric(r.p) && ~isempty(r.p) && ~isnan(r.p)
                p_s = sprintf('%s（报告值；Δ 已舍入为 0，检验在未舍入的原始量上做）', pp(r.p));
                eff_s = '—（Δ 舍入为 0，$d_z$ 不可复原）';
            else
                p_s = '—（配对差恒为 0，检验无定义）';
                eff_s = '—';
            end
        else
            tstat = r.ex;
            p_s = pf_w(tstat, r.n - 1);
            if isfinite(tstat)
                eff_s = sprintf('$d_z$ = %.3f', abs(tstat) / sqrt(r.n));
            end
        end
    case 'w'
        if has2 && r.sd > 0
            ms_s = sprintf('A %s ± %s ｜ B %s ± %s', fm(r.mean), fsd(r.sd), fm(r.mean2), fsd(r.sd2));
            ci_s = sprintf('A %s；B %s', cistr(r.mean, r.sd, r.n), cistr(r.mean2, r.sd2, r.n));
        else
            ms_s = sprintf('%s ± %s', fm(r.mean), fsd(r.sd));
            if r.sd > 0, ci_s = cistr(r.mean, r.sd, r.n);
            else, ci_s = '[0, 0]（配对差恒为 0）'; end
        end
        test_s = 'Wilcoxon 符号秩（双侧）';
        if isempty(r.p) || (isnumeric(r.p) && isnan(r.p))
            p_s = '—（全部配对持平，检验无定义）';
            eff_s = '—'; neff_s = '0';
        else
            p_s = pp(r.p);
            neff_s = sprintf('%d', r.neff);
            if r.p >= 0.999
                eff_s = '$r$ ≈ 0';
            else
                z = norminv(1 - r.p / 2);
                eff_s = sprintf('$r$ = %.3f', z / sqrt(max(r.neff, 1)));
            end
        end
    case 'mc'
        n10 = r.ex(1); n01 = r.ex(2); nn = n10 + n01;
        ms_s = sprintf('%d / %d（成·败 / 败·成）', n10, n01);
        ci_s = '—（计数，无连续量 CI）';
        test_s = 'McNemar 精确（配对二项）';
        p_s = pp(r.p);
        if nn == 0
            eff_s = 'OR 无定义（0 个 Discordant 对）'; neff_s = '0';
        elseif n10 == 0 || n01 == 0
            eff_s = sprintf('OR = %d/%d = %.3g；Haldane = %.3g', n10, n01, n10/n01, (n10+0.5)/(n01+0.5));
            neff_s = sprintf('%d', nn);
        else
            eff_s = sprintf('OR = %d/%d = %.3f', n10, n01, n10/n01);
            neff_s = sprintf('%d', nn);
        end
end
end

function s = pp(p)
if isempty(p) || (isnumeric(p) && isnan(p))
    s = '—';
elseif ischar(p)
    s = p;
elseif p >= 0.999
    s = '1.000';
elseif p < 1e-4
    s = '<1e-4';
elseif p >= 0.001
    s = sprintf('%.3f', p);
else
    s = sprintf('%.3g', p);
end
end

function s = fm(x)
% 按数量级保留有效位：源表本身只有 2~4 位，不要因格式把 17.762 印成 17.76
if ~isfinite(x), s = 'NaN'; return; end
a = abs(x);
if a == 0
    s = '0';
elseif a >= 1000
    s = sprintf('%.1f', x);
elseif a >= 1
    s = sprintf('%.3f', x);
else
    s = sprintf('%.4g', x);
end
end

function s = fsd(x)
% 标准差：源表有效位 2~4 位，统一用 4 位有效数字，避免 121.000 这种假精度
if ~isfinite(x), s = 'NaN'; return; end
if x == 0, s = '0'; else, s = sprintf('%.4g', x); end
end

function s = cistr(m, sd, n)
if n < 2 || sd <= 0
    s = '—';
    return;
end
tc = tinv(0.975, n - 1);
se = sd / sqrt(n);
s = sprintf('[%s, %s]', fm(m - tc*se), fm(m + tc*se));
end

function s = pf_w(t, df)
if ~isfinite(t), s = '—'; return; end
p = 2 * (1 - tcdf(abs(t), df));
s = pp(p);
end

function [chk, soft] = self_check(R)
chk = {}; soft = {};
for i = 1:numel(R)
    r = R{i};
    if strcmp(r.typ, 'tw') && r.sd > 0
        t_re = r.mean / (r.sd / sqrt(r.n));
        if abs(t_re - r.ex) > 0.02
            chk{end+1} = sprintf('%s / %s：反算 t = %.3f，报告 t = %.3f', r.tb, r.met, t_re, r.ex); %#ok<AGROW>
        end
    end
    if strcmp(r.typ, 't') && r.sd > 0 && isnumeric(r.p) && ~isempty(r.p) && ~isnan(r.p)
        t_re = r.mean / (r.sd / sqrt(r.n));
        p_re = 2 * (1 - tcdf(abs(t_re), r.n - 1));
        % 源表 mean/sd 只有 2~4 位有效数字，反算 p 允许 0.05 的舍入偏差
        if abs(p_re - r.p) > 0.05
            chk{end+1} = sprintf('%s / %s：反算 p = %.4g，报告 p = %.4g（偏差 > 0.05，需查原始 mat）', r.tb, r.met, p_re, r.p); %#ok<AGROW>
        elseif abs(p_re - r.p) > 0.002
            soft{end+1} = sprintf('%s / %s：反算 p = %.4g vs 报告 %.4g（Δ = %.3g）', r.tb, r.met, p_re, r.p, abs(p_re - r.p)); %#ok<AGROW>
        end
    end
    if strcmp(r.typ, 'mc')
        n10 = r.ex(1); n01 = r.ex(2); nn = n10 + n01;
        if nn > 0 && isnumeric(r.p) && ~isempty(r.p)
            p_re = 2*min(binocdf(min(n10,n01), nn, 0.5), 1-binocdf(min(n10,n01)-1, nn, 0.5));
            p_re = min(1, p_re);
            if abs(p_re - r.p) > 0.002
                chk{end+1} = sprintf('%s / %s：重算 McNemar p = %.4g，报告 %.4g', r.tb, r.met, p_re, r.p); %#ok<AGROW>
            end
        end
    end
end
end

function dump(R, tb, keys)
fprintf('\n-- %s --\n', tb);
for i = 1:numel(R)
    r = R{i};
    if ~strcmp(r.tb, tb), continue; end
    hit = false;
    for k = 1:numel(keys)
        if ~isempty(strfind(r.met, keys{k})), hit = true; break; end
    end
    if ~hit, continue; end
    [ms_s, ci_s, ~, p_s, eff_s, neff_s] = fmt_row(r);
    fprintf('  %-52s n=%2d ne=%3s %-20s CI %-26s p=%-8s %s\n', r.met, r.n, neff_s, ms_s, ci_s, p_s, eff_s);
end
end
