# -*- coding: utf-8 -*-
"""图 13（基元版）：四种能耗模型在三种载荷下的实际能耗（50 种子均值 ± SD）"""
import sys, os, glob, collections
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgba

from figstyle import (apply_publication_style, FigureStyle, PALETTE,
                      create_subplots, finalize_figure, make_grouped_bar,
                      add_axis_arrows)
from paper_palette import MODEL_COLOR, MODEL_LABEL

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=14, axes_linewidth=2.2))

# ---- 读 50 种子基元数据 ----
agg = collections.defaultdict(list)
for f in glob.glob(os.path.join(RUNS, '_t7prim', 'seed_*.txt')):
    for ln in open(f, encoding='utf-8'):
        p = ln.split()
        if len(p) < 7 or int(p[3]) != 1:
            continue
        agg[(int(p[1]), p[2])].append(float(p[4]) / 1e6)   # J -> MJ

tiers = ['A', 'B', 'C', 'D']
KEYS = ['baseline', 'model_a', 'model_b', 'ours']
TIER_LAB = [MODEL_LABEL[k] for k in KEYS]

mu = np.zeros((3, 4)); sd = np.zeros((3, 4))
for a, S in enumerate((0, 1, 2)):
    for b, t in enumerate(tiers):
        v = np.array(agg[(S, t)])
        mu[a, b] = v.mean(); sd[a, b] = v.std(ddof=1)

print('均值 (MJ):'); print(np.round(mu, 3))
print('标准差 (MJ):'); print(np.round(sd, 3))

cols = [MODEL_COLOR[k] for k in KEYS]
fig, axes = create_subplots(1, 1, figsize=(8.6, 5.2))
ax = axes[0]
w = 0.8 / 4
make_grouped_bar(ax, ['0', '1', '2'], [mu[:, b] for b in range(4)], TIER_LAB,
                 ylabel='Physical energy (MJ)', colors=cols, annotate=False)
for b in range(4):
    for a in range(3):
        xpos = a + (b - 1.5) * w
        ax.annotate(f'{mu[a, b]:.2f}', (xpos, mu[a, b]), xytext=(0, 3),
                    textcoords='offset points', ha='center', va='bottom',
                    fontsize=8.5)
for b in range(4):
    xs = np.arange(3) + (b - 1.5) * w
    ax.errorbar(xs, mu[:, b], yerr=sd[:, b], fmt='none', ecolor='#272727',
                elinewidth=1.4, capsize=4, capthick=1.4, zorder=4)
ax.set_xlabel('Payload (containers)')
ax.set_xlim(-0.55, 2.55)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=2,
          handlelength=1.8, columnspacing=1.4, handletextpad=0.6)
add_axis_arrows(ax, size=30)
# ★ finalize_figure 用 bbox_inches='tight' 会把伸到轴外的箭头裁掉，
#   改为显式留边距 + bbox_inches=None。箭头延伸至 1.055 axes fraction。
fig.subplots_adjust(left=0.135, right=0.925, bottom=0.255, top=0.925)
for _ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig13_energy_models_prim.{_ext}'),
                dpi=300, bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig13_energy_models_prim')
