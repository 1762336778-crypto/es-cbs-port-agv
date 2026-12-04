# -*- coding: utf-8 -*-
"""图 18（重画）：三种加权策略的能耗随退化覆盖率变化

原图问题：画的是「四个地面等级 + −9.2%/−7.2%」的旧实验，而 §5.2.3 已改为
退化覆盖率 f 扫描（P0275：grade-based 比较分不开策略），正文与 Table IX
报的是 0.03% / 0.89% / 1.87% / 2.89% / 5.05%，旧图那两个数正文里根本不出现。

数据直接取 Table IX（50 种子，满载 68 t），与表格逐位一致：
  f     No-Terrain  Single-Factor  Ours (AHP)   AHP 相对 NT
  0.00    14478.6       14476.5       14474.8       +0.03%
  0.10    14635.2       14510.4       14505.2       +0.89%
  0.20    14809.1       14540.8       14530.5       +1.87%
  0.30    14985.2       14558.1       14549.6       +2.89%
  0.50    15350.5       14579.4       14571.0       +5.05%
"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from figstyle import apply_publication_style, FigureStyle, add_axis_arrows
from paper_palette import OURS, BASE, BLUE, TEAL

OUT = r'<repo>\figs'
W, H = 3.35, 2.60
apply_publication_style(FigureStyle(font_size=6.6, axes_linewidth=0.9))

F = np.array([0.00, 0.10, 0.20, 0.30, 0.50])
NT = np.array([14478.6, 14635.2, 14809.1, 14985.2, 15350.5])
SF = np.array([14476.5, 14510.4, 14540.8, 14558.1, 14579.4])
AH = np.array([14474.8, 14505.2, 14530.5, 14549.6, 14571.0])
# ★ 直接用 Table IX 的「AHP saving rate」列，保证图与表逐位一致
#   （自己按 NT 反算会得到 0.89/2.91/5.08，与表里的 0.89/2.89/5.05 口径不同）
SAVE = np.array([0.03, 0.89, 1.87, 2.89, 5.05])

fig = plt.figure(figsize=(W, H), dpi=440)
ax = fig.add_axes([0.155, 0.225, 0.795, 0.705])

ax.plot(F, NT, color=BASE, marker='s', ls='--', lw=1.0, ms=3.2, label='No-Terrain', zorder=3)
ax.plot(F, SF, color=TEAL, marker='^', ls='-.', lw=1.0, ms=3.2, label='Single-Factor', zorder=3)
ax.plot(F, AH, color=OURS, marker='o', ls='-', lw=1.3, ms=3.6, label='Ours (AHP)', zorder=4)

# 末端标注 AHP 相对 No-Terrain 的节能率
for k in (1, 3, 4):
    ax.annotate('%.2f%%' % SAVE[k], (F[k], AH[k]), xytext=(5, -10),
                textcoords='offset points', fontsize=5.6, color=OURS, ha='left')

ax.set_xlabel('Degraded coverage fraction $f$', fontsize=6.6, labelpad=1.5)
ax.set_ylabel('Total energy (kJ)', fontsize=6.6, labelpad=1.5)
ax.set_xticks(F)
ax.set_xlim(-0.04, 0.56)
ax.set_ylim(14380, 15460)
ax.tick_params(labelsize=6.0, length=2.0, width=0.6, pad=1.5)
ax.grid(True, color='#DDDDDD', lw=0.4, alpha=0.7, zorder=1)
ax.legend(loc='upper left', fontsize=5.8, frameon=True, framealpha=0.95,
          edgecolor='#CCCCCC', borderpad=0.35, labelspacing=0.28,
          handlelength=1.7, handletextpad=0.5)
add_axis_arrows(ax, lw=0.9, size=10)

for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig18_ahp_coverage.{ext}'), dpi=440,
                facecolor='white')
plt.close(fig)
print('saved fig18_ahp_coverage')
