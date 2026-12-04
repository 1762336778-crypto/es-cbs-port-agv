# -*- coding: utf-8 -*-
"""图 16：不同载荷下峰值 TARI 的箱线图（TARI off vs on，各 50 种子）
   配色统一到 paper_palette：off = 基线灰，on = 本方法红"""
import sys, os, glob, collections
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

from figstyle import apply_publication_style, FigureStyle, add_axis_arrows
from paper_palette import ARM_COLOR, ARM_LABEL, OURS, BASE

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=14, axes_linewidth=2.2))

data = collections.defaultdict(list)
for d in glob.glob(os.path.join(RUNS, '_tari_sens_s', '*')):
    for f in glob.glob(os.path.join(d, 'part_*.txt')):
        for ln in open(f, encoding='utf-8', errors='ignore'):
            p = ln.rstrip('\n').split('\t')
            if len(p) < 14 or p[0] != 'RUN' or p[1] != 'S' or p[5] != '1':
                continue
            data[(int(p[3]), p[4])].append(float(p[6]))

Q = 0.80
# 填充用淡色、边框用主色 —— 比高透明度实心块干净
FILL = {'off': '#E8E8E8', 'on': '#F6CFCB'}
EDGE = {'off': BASE, 'on': OURS}

fig, ax = plt.subplots(1, 1, figsize=(8.6, 5.4))
positions, groups, keys = [], [], []
for i, S in enumerate((0, 1, 2)):
    for j, arm in enumerate(('off', 'on')):
        positions.append(i + 1 + (j - 0.5) * 0.34)
        groups.append(data[(S, arm)])
        keys.append(arm)

bp = ax.boxplot(groups, positions=positions, widths=0.28, patch_artist=True,
                showfliers=True,
                medianprops=dict(color='black', lw=1.8),
                boxprops=dict(lw=1.6), whiskerprops=dict(lw=1.5),
                capprops=dict(lw=1.5),
                flierprops=dict(marker='o', markersize=3.4, markerfacecolor='white',
                                markeredgecolor='#3A3A3A', markeredgewidth=0.9))
for b, k in zip(bp['boxes'], keys):
    b.set_facecolor(FILL[k])
    b.set_edgecolor(EDGE[k])
for w, k in zip(bp['whiskers'], [keys[i // 2] for i in range(len(keys) * 2)]):
    w.set_color(EDGE[k])
for c, k in zip(bp['caps'], [keys[i // 2] for i in range(len(keys) * 2)]):
    c.set_color(EDGE[k])

ax.axhline(Q, color=OURS, ls='--', lw=1.6, zorder=1)
ax.text(0.50, Q + 0.006, 'Q = 0.80', color=OURS, fontsize=11, va='bottom')

ax.legend(handles=[Patch(facecolor=FILL['off'], edgecolor=EDGE['off'], lw=1.6, label='TARI off'),
                   Patch(facecolor=FILL['on'], edgecolor=EDGE['on'], lw=1.6, label='TARI on (Q = 0.80)')],
          loc='upper left', fontsize=11, frameon=True, framealpha=0.95, edgecolor='#CCCCCC')

ax.set_xticks([1, 2, 3]); ax.set_xticklabels(['0', '1', '2'])
ax.set_xlabel('Payload (containers)')
ax.set_ylabel('Peak TARI rollover index (-)')
ax.set_xlim(0.45, 3.55)
ax.set_ylim(0.55, 0.88)
ax.grid(True, axis='y', color='#D5D5D5', lw=0.5, alpha=0.6)
add_axis_arrows(ax)
fig.tight_layout(); fig.subplots_adjust(right=0.93, top=0.93)
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig16_tari_payload.{ext}'), dpi=300,
                bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig16 (unified palette)')
