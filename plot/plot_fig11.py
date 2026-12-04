# -*- coding: utf-8 -*-
"""图 11（新）：优先级更新间隔的离线校准曲线（50 种子）
   (a) 相对 N*=1 的船队能耗变化    (b) 规划耗时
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

apply_publication_style(FigureStyle(font_size=12, axes_linewidth=2.0))

d = json.load(open(os.path.join(RUNS, 'reorder50.json'), encoding='utf-8'))

STYLE = {
    '4':  dict(color=OURS,   marker='o', ls='-',  label='4 vehicles'),
    '8':  dict(color=BLUE,   marker='s', ls='--', label='8 vehicles'),
    '12': dict(color=BASE,   marker='^', ls=':',  label='12 vehicles'),
}

fig, axes = plt.subplots(1, 2, figsize=(11.0, 4.3))

# ---- (a) 相对能耗 ----
ax = axes[0]
for key in ('4', '8', '12'):
    v = d[key]
    R = np.array(v['R'], float)
    E = np.array(v['E_mean'], float)
    rel = (E - E[0]) / E[0] * 100
    st = STYLE[key]
    ax.plot(R, rel, color=st['color'], marker=st['marker'], ls=st['ls'],
            lw=2.2, ms=7, label=st['label'], zorder=3)

ax.axhline(0, color='#999999', lw=1.0, zorder=1)
ax.axvline(6, color=OURS, ls='--', lw=1.3, alpha=0.7, zorder=1)
ax.text(6.15, -5.3, 'N* = 6', color=OURS, fontsize=10.5, va='bottom')
ax.set_xlabel('Replanning interval $N^{*}$')
ax.set_ylabel('Fleet energy relative to $N^{*}=1$ (%)')
ax.set_xticks([1, 2, 3, 4, 6, 8])
ax.set_ylim(-7.5, 1.5)
ax.grid(True, color='#DDDDDD', lw=0.5, alpha=0.6)
ax.legend(loc='lower left', fontsize=10, frameon=True, framealpha=0.95, edgecolor='#CCCCCC')
add_axis_arrows(ax)

# ---- (b) 规划耗时 ----
ax2 = axes[1]
for key in ('4', '8', '12'):
    v = d[key]
    R = np.array(v['R'], float)
    W = np.array(v['wall_mean'], float)
    st = STYLE[key]
    ax2.plot(R, W, color=st['color'], marker=st['marker'], ls=st['ls'],
             lw=2.2, ms=7, label=st['label'], zorder=3)

ax2.axvline(6, color=OURS, ls='--', lw=1.3, alpha=0.7, zorder=1)
ax2.set_xlabel('Replanning interval $N^{*}$')
ax2.set_ylabel('Planning time (s)')
ax2.set_xticks([1, 2, 3, 4, 6, 8])
ax2.set_yscale('log')
ax2.grid(True, color='#DDDDDD', lw=0.5, alpha=0.6, which='both')
ax2.legend(loc='upper left', fontsize=10, frameon=True, framealpha=0.95, edgecolor='#CCCCCC')
add_axis_arrows(ax2)

for lab, ax_ in zip(('(a)', '(b)'), axes):
    ax_.text(-0.14, 1.03, lab, transform=ax_.transAxes, fontsize=13, fontweight='bold')

fig.subplots_adjust(left=0.075, right=0.975, bottom=0.15, top=0.92, wspace=0.28)
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig11_interval_calib.{ext}'), dpi=300,
                bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig11_interval_calib')
