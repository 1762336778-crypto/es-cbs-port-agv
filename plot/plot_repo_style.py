# -*- coding: utf-8 -*-
"""按 figures4papers 规范重画 Fig 13 / 19 / 20 / 21
   v2：加坐标轴箭头、补全单位、图例改为真实模型名
"""
import sys, os, re, csv, collections
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgba

from figstyle import (PALETTE, FigureStyle, apply_publication_style, create_subplots,
                      finalize_figure, make_grouped_bar, annotate_bars, make_trend,
                      add_axis_arrows)

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=15, axes_linewidth=2.2))

# ★ 五种算法统一用 paper_palette.PLANNER_COLOR（唯一标准），
#   不要再直接取 PALETTE——那会让 ES-CBS 变成蓝色，与图 21 的红冲突。
from paper_palette import PLANNER_COLOR
C_CBS  = PLANNER_COLOR['cbs']
C_ICBS = PLANNER_COLOR['icbs']
C_ECBS = PLANNER_COLOR['ecbs']
C_PBS  = PLANNER_COLOR['pbs']
C_OURS = PLANNER_COLOR['escbs']
METHOD_COLORS = [C_CBS, C_ICBS, C_ECBS, C_PBS, C_OURS]
LAB = ['CBS', 'ICBS', 'ECBS', 'PBS', 'ES-CBS (ours)']

# ---------------- 读取多机日志 ----------------
PAT = re.compile(r'seed=(\d+)\s+(low|mid)\s+N=(\d+)\s+(\w+)\s+ok=(\d)\s+E=\s*(\S+).*?t=\s*([\d.]+)')
PAT2 = re.compile(r'\s*seed=(\d+)\s+(low|mid)\s+(\d+)\s+\S+\s+(\d)\s+(\S+).*?([\d.]+)\s*$')

rec = collections.defaultdict(dict)
for fn in sorted(f for f in os.listdir(RUNS) if f.startswith('dir50_') and f.endswith('.log')):
    for ln in open(os.path.join(RUNS, fn), encoding='utf-8', errors='ignore'):
        m = PAT.search(ln)
        if m:
            rec[(f'{m.group(2)} {m.group(3)}', m.group(4).lower())][int(m.group(1))] = (
                int(m.group(5)), float(m.group(6)), float(m.group(7)))
for ln in open(os.path.join(RUNS, 'abf_ecbs50.log'), encoding='utf-8', errors='ignore'):
    m = PAT2.match(ln)
    if m:
        rec[(f'{m.group(2)} {m.group(3)}', 'ecbs')][int(m.group(1))] = (
            int(m.group(4)), float(m.group(5)), float(m.group(6)))

CELLS = ['low 4', 'mid 8', 'low 12']
succ = np.zeros((3, 5)); etot = np.zeros((3, 5)); tim = np.zeros((3, 5))
sd_e = np.zeros((3, 5))   # 各方法能耗的标准差（MJ）
for i, ck in enumerate(CELLS):
    for j, mk in enumerate(['cbs', 'icbs', 'ecbs', 'pbs', 'escbs']):
        d = rec.get((ck, mk), {})
        if not d:
            continue
        ok = [v for v in d.values() if v[0] == 1]
        succ[i, j] = len(ok) / len(d) * 100
        if ok:
            etot[i, j] = np.mean([v[1] for v in ok])
            sd_e[i, j] = np.std([v[1] for v in ok], ddof=1) if len(ok) > 1 else 0.0
            ts = [v[2] for v in ok if v[2] > 0]
            tim[i, j] = np.mean(ts) if ts else np.nan

# ================= Fig 21：成功率 =================
fig, axes = create_subplots(1, 1, figsize=(8.6, 5.0)); ax = axes[0]
make_trend(ax, np.arange(3), [succ[:, j] for j in range(5)], LAB,
           colors=METHOD_COLORS, ylabel='Success rate (%)', xlabel='Fleet size (number of AGVs)', lw=2.6)
ax.set_xticks(np.arange(3)); ax.set_xticklabels(['4', '8', '12'])
ax.set_xlim(-0.15, 2.15)
ax.set_ylim(-3, 108)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=5,
          handlelength=1.8, columnspacing=1.1, handletextpad=0.5)
add_axis_arrows(ax)
finalize_figure(fig, os.path.join(OUT, 'fig21_success'))
print('saved fig21')

# ================= Fig 19：求解时间（每组 5 根，无解用斜纹占位） =================
fig, axes = create_subplots(1, 1, figsize=(8.8, 5.2)); ax = axes[0]
PH = 0.055          # 占位柱高度（表示 0/50 无解）
w = 0.8 / 5
xbase = np.arange(3)
for j in range(5):
    for i in range(3):
        val = tim[i, j]
        xpos = xbase[i] + (j - 2) * w
        if np.isfinite(val) and val > 0:
            b = ax.bar(xpos, val, w * 0.94, color=METHOD_COLORS[j],
                       edgecolor='black', linewidth=1.4, zorder=3)
            ax.annotate(f'{val:.2f}', (xpos, val), xytext=(0, 3),
                        textcoords='offset points', ha='center', va='bottom',
                        fontsize=9.5)
        else:
            ax.bar(xpos, PH, w * 0.94, color='white', edgecolor='black',
                   linewidth=1.4, hatch='///', zorder=3)
            ax.annotate('0/50', (xpos, PH), xytext=(0, 3),
                        textcoords='offset points', ha='center', va='bottom',
                        fontsize=8.5, color='#4D4D4D')
ax.set_xticks(xbase); ax.set_xticklabels(['4', '8', '12'])
ax.set_xlabel('Fleet size (number of AGVs)')
ax.set_ylabel('Solve time (s)')
ax.set_ylim(0, 5.0)
from matplotlib.patches import Patch
handles = [Patch(facecolor=METHOD_COLORS[j], edgecolor='black', label=LAB[j]) for j in range(5)]
handles.append(Patch(facecolor='white', edgecolor='black', hatch='///', label='No solution (0/50)'))
ax.legend(handles=handles, loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=6,
          handlelength=1.5, columnspacing=0.9, handletextpad=0.4, fontsize=12)
ax.set_axisbelow(True)
add_axis_arrows(ax)
fig.subplots_adjust(left=0.115, right=0.925, bottom=0.225, top=0.925)
for _e in ('png','pdf'):
    fig.savefig(os.path.join(OUT, f'fig19_time.{_e}'), dpi=300, bbox_inches=None, facecolor='white')
print('saved fig19')

# ================= Fig 20：能耗 =================
fig, axes = create_subplots(1, 1, figsize=(7.6, 5.0)); ax = axes[0]
v = etot[1, :]
sdv = sd_e[1, :]
# 方法间差异（0.11 MJ）小于方法内标准差（0.25-0.66 MJ），截断纵轴会把噪声
# 画成显著差异；改为 0 起点 + 误差棒，图本身就说明能耗上无差别。
bars = ax.bar(np.arange(5), v, 0.62, color=METHOD_COLORS, yerr=sdv,
              capsize=6, error_kw=dict(elinewidth=1.6, capthick=1.6, ecolor='#333333'),
              edgecolor='black', linewidth=1.5, zorder=3)
for _x, _v, _sd in zip(np.arange(5), v, sdv):
    ax.annotate(f'{_v:.2f}', (_x, _v + _sd), xytext=(0, 4),
                textcoords='offset points', ha='center', va='bottom', fontsize=12)
ax.set_xticks(np.arange(5))
ax.set_xticklabels(['CBS', 'ICBS', 'ECBS', 'PBS', 'ES-CBS\n(ours)'], rotation=0)
ax.set_ylabel('Total energy (MJ)'); ax.set_xlabel('Algorithm')
ax.set_xlim(-0.6, 4.6)
ax.set_ylim(0, (v + sdv).max() * 1.18)
ax.set_axisbelow(True)
add_axis_arrows(ax)
fig.subplots_adjust(left=0.135, right=0.925, bottom=0.235, top=0.925)
for _e in ('png','pdf'):
    fig.savefig(os.path.join(OUT, f'fig20_energy.{_e}'), dpi=300, bbox_inches=None, facecolor='white')
print('saved fig20')

# ================= Fig 13：四能耗模型（表 VI 的正式名称） =================
rows = list(csv.DictReader(open(os.path.join(RUNS, 't7ex50_export.csv'), encoding='utf-8')))
tiers = ['A', 'B', 'C', 'D']
TIER_LAB = ['No energy consideration', 'Motor energy only',
            'Motor + slope energy', 'Full 3D energy (ours)']
alpha = [0.25, 0.50, 0.75, 1.00]
mu = np.zeros((3, 4)); sd = np.zeros((3, 4))
for a, p in enumerate(['0', '1', '2']):
    for b, t in enumerate(tiers):
        vv = [float(r['E_kJ']) / 1e6 for r in rows if r['tier'] == t and r['payload'] == p]
        mu[a, b] = np.mean(vv); sd[a, b] = np.std(vv)
cols13 = [to_rgba(C_OURS, al) for al in alpha]
fig, axes = create_subplots(1, 1, figsize=(8.4, 5.0)); ax = axes[0]
make_grouped_bar(ax, ['0', '1', '2'], [mu[:, b] for b in range(4)], TIER_LAB,
                 ylabel='Physical energy (MJ)', colors=cols13, annotate=False)
for b in range(4):
    for a in range(3):
        xpos = a + (b - 1.5) * w
        ax.annotate(f'{mu[a, b]:.2f}', (xpos, mu[a, b]), xytext=(0, 3),
                    textcoords='offset points', ha='center', va='bottom',
                    fontsize=8.5)
w = 0.8 / 4
for b in range(4):
    xs = np.arange(3) + (b - 1.5) * w
    ax.errorbar(xs, mu[:, b], yerr=sd[:, b], fmt='none', ecolor='#272727',
                elinewidth=1.4, capsize=4, capthick=1.4, zorder=4)
ax.set_xlabel('Payload (containers)')
ax.set_xlim(-0.55, 2.55)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=2,
          handlelength=1.8, columnspacing=1.4, handletextpad=0.6)
add_axis_arrows(ax)
finalize_figure(fig, os.path.join(OUT, 'fig13_energy_models'))
print('saved fig13')

print('ALL DONE')
