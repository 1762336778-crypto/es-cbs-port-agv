# TABLE VII — 四档代价模型数值对比（30 种子重跑真值）

- 脚本：`run_cmp_tables.m` → `modules/th_astar_grid_cmp.m`（开关 `opt.cost_terms`）
- 地图：`th_port_map(cfg, seed)`，132×120 格，格距 3.0 m；地面等级 1（Good）
  表 V 口径：μ [0.55, 0.85]，H [0.70, 1.00]，斑块坡度 2–4°，斑块 2 个
- 起终点：S1 → D6（跨四条带，每种子同一对站点）
- 种子：30 个互质种子（`7 11 19 … 149 151`），每格 30 次独立求解；报 mean ± sd（样本 sd）
- E_phys：`th_path_energy.m` 后验重算（地形修正 + 坡度 + η_regen 再生），四档同一评估口径
- 四档：A 每步代价=1｜B 仅滚动阻力（无 score、无坡度）｜C 滚动阻力+坡度（含 η_regen）｜D 完整 UTEC
- 生成时间：2026-11-16 03:57:07（整批耗时 30.0 s）

D 档与 `th_astar_grid.m` 一致性自检（种子 7）：路径一致，E_phys 一致（14955.900 vs 14955.900 kJ，213 步）

## 主表：30 种子均值 ± 标准差

| Load | Tier | Path length (m) | E_phys (kJ) | Saving vs A (%) |
|---|---|---|---|---|
| 0 containers (18 t) | A: length only | 639.0 ± 0.0 | 2957.7 ± 125.1 | +0.00 ± 0.00 |
| 0 containers (18 t) | B: motor only | 639.0 ± 0.0 | 2957.7 ± 125.1 | +0.00 ± 0.00 |
| 0 containers (18 t) | C: motor+slope | 640.6 ± 3.5 | 2686.9 ± 76.0 | +9.06 ± 3.21 |
| 0 containers (18 t) | D: full UTEC | 640.6 ± 3.5 | 2695.2 ± 75.4 | +8.77 ± 3.20 |
| 1 container (43 t) | A: length only | 639.0 ± 0.0 | 8522.1 ± 298.9 | +0.00 ± 0.00 |
| 1 container (43 t) | B: motor only | 639.0 ± 0.0 | 8522.1 ± 298.9 | +0.00 ± 0.00 |
| 1 container (43 t) | C: motor+slope | 639.2 ± 1.1 | 7966.8 ± 173.1 | +6.44 ± 2.76 |
| 1 container (43 t) | D: full UTEC | 639.2 ± 1.1 | 7977.6 ± 170.7 | +6.32 ± 2.68 |
| 2 containers (68 t) | A: length only | 639.0 ± 0.0 | 15780.1 ± 472.6 | +0.00 ± 0.00 |
| 2 containers (68 t) | B: motor only | 639.0 ± 0.0 | 15780.1 ± 472.6 | +0.00 ± 0.00 |
| 2 containers (68 t) | C: motor+slope | 639.0 ± 0.0 | 15062.0 ± 290.0 | +4.50 ± 2.35 |
| 2 containers (68 t) | D: full UTEC | 639.0 ± 0.0 | 15068.0 ± 300.9 | +4.46 ± 2.33 |

> 每格 n=30（种子集见上）。sd 为样本标准差；节能率按【同种子相减】后统计（配对设计）。

## 附录 A：单种子结果（seed = 7，原单条路线口径，保留备查）

| Load | Tier | Path length (m) | E_phys (kJ) | Saving vs A (%) |
|---|---|---|---|---|
| 0 containers (18 t) | A: length only | 639.0 | 2902.5 | +0.00 |
| 0 containers (18 t) | B: motor only | 639.0 | 2902.5 | +0.00 |
| 0 containers (18 t) | C: motor+slope | 639.0 | 2704.8 | +6.81 |
| 0 containers (18 t) | D: full UTEC | 639.0 | 2698.5 | +7.03 |
| 1 container (43 t) | A: length only | 639.0 | 8391.1 | +0.00 |
| 1 container (43 t) | B: motor only | 639.0 | 8391.1 | +0.00 |
| 1 container (43 t) | C: motor+slope | 639.0 | 7975.6 | +4.95 |
| 1 container (43 t) | D: full UTEC | 639.0 | 7939.0 | +5.39 |
| 2 containers (68 t) | A: length only | 639.0 | 15574.2 | +0.00 |
| 2 containers (68 t) | B: motor only | 639.0 | 15574.2 | +0.00 |
| 2 containers (68 t) | C: motor+slope | 639.0 | 14997.0 | +3.71 |
| 2 containers (68 t) | D: full UTEC | 639.0 | 14955.9 | +3.97 |

## 斑块穿越统计（等级 1 图，四档路线）

| Load | Tier | 穿过斑块核心的种子数 / 30 |
|---|---|---|
| 0 containers (18 t) | A: length only | 10 / 30 |
| 0 containers (18 t) | B: motor only | 10 / 30 |
| 0 containers (18 t) | C: motor+slope | 3 / 30 |
| 0 containers (18 t) | D: full UTEC | 2 / 30 |
| 1 container (43 t) | A: length only | 10 / 30 |
| 1 container (43 t) | B: motor only | 10 / 30 |
| 1 container (43 t) | C: motor+slope | 3 / 30 |
| 1 container (43 t) | D: full UTEC | 1 / 30 |
| 2 containers (68 t) | A: length only | 10 / 30 |
| 2 containers (68 t) | B: motor only | 10 / 30 |
| 2 containers (68 t) | C: motor+slope | 6 / 30 |
| 2 containers (68 t) | D: full UTEC | 0 / 30 |

## 事实提示（全部由本次运行实测得出，写稿必须遵守）

- **A 档与 B 档逐种子完全相同**：抹掉 score 与坡度后 B 档逐格代价退化为常数 `m_f·μ_r·m·g·d/η_d`，
  最短路只由步数决定，故 B 与 A 同路同值。这是模型性质，写稿不得声称"Model-A 比 Baseline 更省"。
- 节能率（30 种子均值，S=0/1/2）：C 档 +9.06 / +6.44 / +4.50 %，D 档 +8.77 / +6.32 / +4.46 %。
- D 档相对 C 档（即地形修正项本身的净贡献）为 -0.28 / -0.12 / -0.04 %（S=0/1/2）；C 档在三种载荷下都略优于 D 档，
  即在本图的地形幅度下，AHP 地形修正没有带来额外节能。
- 等级 1 图上四档路线穿过斑块核心的种子数（S=0）：A 10/30、B 10/30、C 3/30、D 2/30。
- 相对 A 档节能率定义：(E_A − E_tier) / E_A × 100%，正值表示更省。
- 全部数值可由 `runs/table79_run.log` 的 `[T7]` / `[SUM-T7]` 行重算，无手写值。
