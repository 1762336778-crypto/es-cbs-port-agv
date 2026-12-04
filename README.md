# ES-CBS — Reproducibility Package

Code and recorded results for the manuscript

> **Cooperative Energy–Safety Optimization for Port Heavy-Duty AGV Path Planning**
> Zhuoshu Zhao, Yongxiang Zhu
> IEEE Access, manuscript ID **Access-2026-47447**

This archive contains the complete implementation of **ES-CBS**, the four baseline
planners, the independent post-hoc checker, the plotting scripts, and the recorded
run logs from which every number in the paper was derived.

---

## 1. What is in this package

| Directory | Contents |
|---|---|
| `modules/` | 59 core MATLAB modules: the terrain/energy model, the low-level searches, the four planners, the conflict tests, the checker, and the configuration file |
| `run/` | 52 driver scripts. Each one regenerates the data behind a specific table or figure |
| `plot/` | 20 Python scripts that turn the exported arrays into the paper's figures |
| `data/` | Recorded run logs, per-instance CSVs and summary reports. **Every table entry can be traced to a file here** |
| `figs/` | The final figures as they appear in the paper (PDF + PNG) |

Total: 987 files, 19.1 MB.

---

## 2. Requirements

**MATLAB** — tested on R2024a. No toolboxes are required: the planners, the A*
variants and the Dijkstra implementation are all plain MATLAB. There are no calls
to `ga`, `particleswarm`, `fitrgp` or any other toolbox function.

**Python 3** — for the plotting scripts only:
`numpy`, `matplotlib`, `scipy`, `Pillow`.
`plot/mat5read.py` is a pure-Python `.mat` reader used where SciPy is unavailable.

---

## 3. Quick start

```matlab
% from the package root
addpath(pwd);
addpath(fullfile(pwd, 'modules'));
addpath(fullfile(pwd, 'run'));

% 1) confirm the package runs on your machine (a few seconds)
smoke_test
%    [1] config loaded      : K = 5.00, cell = 3.0 m, rows x cols = 132 x 120
%    [2] map reproducible   : seed 7 -> identical score and elevation = 1
%    [3] exact grid solver  : success = 1, E_phys = 14446.0 kJ, L = 639.0 m
%    [4] post-hoc audit     : peak TARI = 0.2200, over-threshold pts = 0, feasible = 1
%    SMOKE TEST PASSED

% 2) regenerate Table XIII (the five-arm component ablation, 150 instances)
run_ablation_final(1, 50, 'all');
run_ablation_report;
```

Each driver writes its raw output into `runs/` and, where applicable, a readable
summary `.md` into `runs/`. The `data/` directory here already holds those outputs,
so a reader can inspect the results without re-running anything.

---

## 4. Table → script

| Paper | What it reports | Driver | Recorded output |
|---|---|---|---|
| Table VII | Four energy-consumption models | `run/run_t7_primitive.m`, `run_t7_primitive_g.m` | `data/表7_基元版_50种子_report.md`, `data/table7.md` |
| Table VIII | TARI constraint effectiveness | `run/run_tari_band.m` → `run_tari_band_report.m` | `data/tari_table_band.md` |
| Table IX | AHP terrain-weight impact | `run/run_coverage50.m` | `data/table79_coverage.md`, `data/stats50_tables.md` |
| Table X | Baseline algorithms (descriptive) | — | `modules/th_config.m` |
| Table XI | Five planners, four metric categories | `run/run_multiseed50_dir.m`, `run_ecbs50.m` → `run_stats50_report.m` | `data/stats50_main.md` |
| Table XII | Scalability by fleet size | same as Table XI | `data/stats50_main.md` |
| Table XIII | Five-arm component ablation | `run/run_ablation_final.m` → `run_ablation_report.m` | `data/ablation_final.md` |
| Table XIV | Waiting-time and detour allocation | `run/run_delay_detour.m`, `run_fp_paths50.m` → `run_delay_report.m` | `data/delay_detour_dir.md` |
| Table XV | Per-vehicle case-study statistics | `run/run_case6.m` | `data/case6_final.md` |
| Tables A-I … A-V | Parameters (descriptive) | — | `modules/th_config.m` |

## 5. Figure → script

| Figure | Data export (MATLAB) | Plotting (Python) |
|---|---|---|
| Fig. 9, 10 | — (schematic) | `plot/draw_fig9.py`, `plot/draw_fig10.py` |
| Fig. 11 | — | `plot/plot_fig11.py` |
| Fig. 12 | `run/run_fig12_paths_prim.m` | `plot/plot_fig12.py`, `plot/plot_fig12_prim.py` |
| Fig. 13 | `run/run_t7_primitive.m` | `plot/plot_fig13_prim.py` |
| Fig. 14, 15 | `run/export_fig14_15_data.m` | `plot/plot_fig14_15.py` |
| Fig. 16 | `run/export_fig14_15_data.m` | `plot/plot_fig16.py` |
| Fig. 17 | `run/export_fig17.m` | `plot/plot_fig17.py` |
| Fig. 18 | `data/stats50_tables.md` | `plot/plot_fig18.py` |
| Fig. 19, 20 | `run/export_fig_multi.m` | `plot/plot_repo_style.py` |
| Fig. 21, 22 | `run/export_fig_multi.m` | `plot/plot_fig21.py`, `plot/plot_fig22.py` |
| Fig. 23, 24 | `run/run_case6.m` → `export_case6_fig.m` | `plot/plot_fig23_24.py` |

`plot/figstyle.py`, `plot/mapstyle.py` and `plot/paper_palette.py` hold the shared
style, basemap and colour definitions used by all figures.

## 6. Supporting experiments

| Purpose | Driver | Recorded output |
|---|---|---|
| Footprint (oriented-bounding-box) audit of every returned plan | `run/run_footprint_audit.m`, `run_fp_audit_dir.m` | `data/footprint_audit.md`, `data/fp_fix_results.md` |
| Peak TARI audit over all successful solutions | `run/run_tari_peak50.m` | `data/tari_peak_50seeds.md` |
| TARI threshold `Q` sensitivity | `run/run_tari_Q_sens.m` | `data/tari_Q_sensitivity.md` |
| Soft vs. hard constraint, three variants | `run/run_tari_zero.m` | `data/tari_zero.md` |
| Six-parameter TARI sensitivity | `run/run_tari_sensitivity.m` | `data/tari_sensitivity.md` |
| AHP weight perturbation (18 weight vectors) | `run/run_ahp_weight_sensitivity.m` | `data/ahp_weight_sensitivity.md` |
| DPCR vs. fixed and random order | `run/run_prio_compare.m` | `data/prio_compare.md` |
| Reordering-interval sweep | `run/run_reorder_sweep.m` | `data/reorder_fix.md` |
| PSO surrogate vs. exhaustive calibration | `run/run_pso_calib_answer.m` | `data/pso_compare.md` |
| Heterogeneous fleet | `run/run_hetero_fleet.m` | `data/hetero_fleet.md` |
| Independent rigid-body rollover cross-check | `run/run_dynamics_check.m` | `data/dynamics_check.md` |
| Statistical power | `run/run_power_report.m` | `data/power.md` |

---

## 7. Conventions used throughout

These are stated in Section V-A of the paper and hold for every number in `data/`.

- **Cost convention.** Reported energy is the physical energy `E_phys` — motor,
  terrain-corrected rolling resistance, slope and regeneration — and excludes the
  TARI penalty. The planning objective is
  `f = E + E_yield + w_T·ΣT + β0·ΔE_ref·ρ(k)`; all reported experiments use `w_T = 0`.
- **Success.** A run counts as successful only if the returned plan has zero
  residual conflicts and neither the node cap (2000) nor the wall-clock cap (120 s)
  is hit.
- **Seeds.** 50 prime map seeds, from 7 to 263. The map for each seed is generated
  by `modules/th_port_map.m`, which reseeds the generator with that value, so the
  50 maps are 50 distinct terrains. The same map is shared by the three fleet
  configurations, giving 50 × 3 = 150 instances per method.
- **Two low layers.** The motion-primitive lattice (`th_astar`) is used with a
  weighted, non-admissible heuristic for the single-vehicle experiments of
  Sections 5.2.1 and 5.2.2. The four-neighbour grid (`th_astar_grid_exact`) is used
  for Section 5.2.3 and all of Section 5.3; there the negative downhill costs are
  handled by Johnson reweighting with the analytic potential `φ = m·g·h`, so the
  search is exact and carries no heuristic.

---

## 8. Licence and citation

Released under the MIT licence — see `LICENSE`.

If you use this code, please cite the paper (see `CITATION.cff`).
