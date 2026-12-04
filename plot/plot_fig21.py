# -*- coding: utf-8 -*-
"""图 21（重画）：五种算法的成功率随车队规模变化

原图问题：
  ① 画的是 CBS / ICBS / MO-CBS / MA-CBS / Nutcracker / Ours —— MO-CBS、MA-CBS、
     Nutcracker 在 §5 重构时已全部移除，与论文不一致；
  ② 坐标轴没有 X/Y 箭头。

数据来源（表 XII，50 种子 × 3 工况，runs/dir50_*.mat 合并去重后实测）：
  N = 4 : CBS 10/50  ICBS 10/50  ECBS 50/50  PBS 50/50  ES-CBS 50/50
  N = 8 : CBS  9/50  ICBS  9/50  ECBS 50/50  PBS 25/50  ES-CBS 50/50
  N = 12: CBS  0/50  ICBS  0/50  ECBS  0/50  PBS  0/50  ES-CBS 50/50
"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from figstyle import apply_publication_style, FigureStyle, add_axis_arrows
from paper_palette import PLANNER_COLOR

OUT = r'<repo>\figs'
W, H = 3.35, 2.45
apply_publication_style(FigureStyle(font_size=6.6, axes_linewidth=0.9))

N = np.array([4, 8, 12])
_C = PLANNER_COLOR
SERIES = [
    ('CBS',    [10, 9, 0],  _C['cbs'],   'o', '--', 1.0, 3.2, 0.6, 'white'),
    ('ICBS',   [10, 9, 0],  _C['icbs'],  's', '-.', 1.0, 3.0, 0.0, _C['icbs']),
    ('ECBS',   [50, 50, 0], _C['ecbs'],  '^', ':',  1.1, 3.2, 0.0, _C['ecbs']),
    ('PBS',    [50, 25, 0], _C['pbs'],   'D', '-.', 1.0, 2.8, 0.0, _C['pbs']),
    ('ES-CBS', [50, 50, 50], _C['escbs'], '*', '-', 1.3, 5.2, 0.0, _C['escbs']),
]

fig = plt.figure(figsize=(W, H), dpi=440)
ax = fig.add_axes([0.155, 0.345, 0.800, 0.590])

for name, cnt, color, mk, ls, lw, ms, mew, mfc in SERIES:
    y = np.array(cnt, float) / 50 * 100
    ax.plot(N, y, label=name, color=color, marker=mk, ls=ls, lw=lw, ms=ms,
            markerfacecolor=mfc, markeredgecolor=color, markeredgewidth=mew,
            zorder=3)

ax.set_xlabel('Number of AGVs', fontsize=6.6, labelpad=1.5)
ax.set_ylabel('Success rate (%)', fontsize=6.6, labelpad=1.5)
ax.set_xticks(N)
ax.set_xlim(3.2, 12.8)
ax.set_ylim(0, 108)
ax.set_yticks([0, 20, 40, 60, 80, 100])
ax.tick_params(labelsize=6.0, length=2.0, width=0.6, pad=1.5)
ax.grid(True, color='#DDDDDD', lw=0.4, alpha=0.7, zorder=1)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.245), fontsize=5.6,
          frameon=False, ncol=3, handlelength=1.5, columnspacing=1.0,
          handletextpad=0.5, labelspacing=0.35)
add_axis_arrows(ax, lw=0.9, size=9)

for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig21_success_rate.{ext}'), dpi=440,
                facecolor='white')
plt.close(fig)
print('saved fig21_success_rate')
