# -*- coding: utf-8 -*-
"""图 11（窄版）：优先级更新间隔的离线校准曲线（50 种子）
   两个面板竖排，整图 3.35 in 宽，适配 IEEE Access 单栏。
   数据源与横向版完全相同（runs/reorder50.json）。
"""
import sys, os, json
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from figstyle import apply_publication_style, FigureStyle, add_axis_arrows
from paper_palette import OURS, BASE, BLUE, VIOLET, TEAL

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=6.6, axes_linewidth=0.9))

d = json.load(open(os.path.join(RUNS, 'reorder50.json'), encoding='utf-8'))

STYLE = {
    '4':  dict(color=OURS, marker='o', ls='-',  label='4 vehicles'),
    '8':  dict(color=BLUE, marker='s', ls='--', label='8 vehicles'),
    '12': dict(color=BASE, marker='^', ls=':',  label='12 vehicles'),
}

fig, axes = plt.subplots(2, 1, figsize=(3.35, 5.05))
LW, MS = 1.15, 3.4
FS_TICK, FS_LAB, FS_LEG = 6.0, 6.6, 5.6

# ---- (a) 相对能耗 ----
ax = axes[0]
for key in ('4', '8', '12'):
    v = d[key]
    R = np.array(v['R'], float)
    E = np.array(v['E_mean'], float)
    rel = (E - E[0]) / E[0] * 100
    st = STYLE[key]
    ax.plot(R, rel, color=st['color'], marker=st['marker'], ls=st['ls'],
            lw=LW, ms=MS, label=st['label'], zorder=3, markeredgewidth=0.5)

ax.axhline(0, color='#999999', lw=0.6, zorder=1)
ax.axvline(6, color=OURS, ls='--', lw=0.8, alpha=0.7, zorder=1)
ax.text(6.2, -5.0, r'$N^{*}=6$', color=OURS, fontsize=FS_LEG, va='bottom', ha='left')
ax.set_xlabel(r'Replanning interval $N^{*}$', fontsize=FS_LAB, labelpad=1.5)
ax.set_ylabel('Fleet energy relative\nto $N^{*}=1$ (%)', fontsize=FS_LAB, labelpad=1.5)
ax.set_xticks([1, 2, 3, 4, 6, 8])
ax.set_ylim(-7.6, 1.9)
ax.tick_params(labelsize=FS_TICK, length=2.0, width=0.6, pad=1.5)
ax.grid(True, color='#DDDDDD', lw=0.4, alpha=0.6)
ax.legend(loc='lower left', fontsize=FS_LEG, frameon=True, framealpha=0.95,
          edgecolor='#CCCCCC', borderpad=0.35, labelspacing=0.28, handlelength=1.5)
add_axis_arrows(ax, lw=0.9, size=10)

# ---- (b) 规划耗时 ----
ax2 = axes[1]
for key in ('4', '8', '12'):
    v = d[key]
    R = np.array(v['R'], float)
    W = np.array(v['wall_mean'], float)
    st = STYLE[key]
    ax2.plot(R, W, color=st['color'], marker=st['marker'], ls=st['ls'],
             lw=LW, ms=MS, label=st['label'], zorder=3, markeredgewidth=0.5)

ax2.axvline(6, color=OURS, ls='--', lw=0.8, alpha=0.7, zorder=1)
ax2.set_xlabel(r'Replanning interval $N^{*}$', fontsize=FS_LAB, labelpad=1.5)
ax2.set_ylabel('Planning time (s)', fontsize=FS_LAB, labelpad=1.5)
ax2.set_xticks([1, 2, 3, 4, 6, 8])
ax2.set_yscale('log')
ax2.tick_params(labelsize=FS_TICK, length=2.0, width=0.6, pad=1.5)
ax2.grid(True, color='#DDDDDD', lw=0.4, alpha=0.6, which='both')
ax2.legend(loc='upper left', fontsize=FS_LEG, frameon=True, framealpha=0.95,
           edgecolor='#CCCCCC', borderpad=0.35, labelspacing=0.28, handlelength=1.5)
add_axis_arrows(ax2, lw=0.9, size=10)

for lab, ax_ in zip(('(a)', '(b)'), axes):
    ax_.text(-0.155, 1.06, lab, transform=ax_.transAxes, fontsize=7.2, fontweight='bold')

# right 从 0.975 收到 0.925：X 轴箭头延伸到 1.055 axes fraction，
# 原来 0.975 的右边界会把它裁掉
fig.subplots_adjust(left=0.235, right=0.925, bottom=0.105, top=0.945, hspace=0.42)
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig11_interval_calib.{ext}'), dpi=440,
                bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig11_interval_calib (narrow)')
