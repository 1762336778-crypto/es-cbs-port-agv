# -*- coding: utf-8 -*-
"""图 12：四种能耗模型的路径对比（统一配色版）"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np
import scipy.io as sio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import mapstyle as ms
from figstyle import apply_publication_style, FigureStyle, PALETTE

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=13, axes_linewidth=2.0))

d = sio.loadmat(os.path.join(RUNS, 'fig12_paths.mat'), squeeze_me=True, struct_as_record=False)
XY = d['XY']
obst = np.asarray(d['obst'], float)
sc = np.asarray(d['sc_map'], float)
dd = float(d['d']); NR = int(d['NR']); NC = int(d['NC'])
stS = np.asarray(d['stS'], float); stG = np.asarray(d['stG'], float)
LL = np.asarray(d['LL'], float); EE = np.asarray(d['EE'], float)
TIERS = [str(x) for x in np.atleast_1d(d['TIERS'])]

paths = []
for k in range(XY.size):
    v = XY[k]
    v = np.asarray(v, float) if v is not None and np.asarray(v).size else None
    paths.append(v)
print('路径长度:', [None if p is None else len(p) for p in paths])
print('LL:', LL, ' EE(kJ):', EE / 1e3)

fig, ax = plt.subplots(1, 1, figsize=(8.6, 9.6))
im = ms.draw_terrain(ax, sc, obst, dd, NR, NC, show_cbar=True,
                     cbar_label='AHP composite score', cbar_kw=dict(fraction=0.05, pad=0.02))
ms.draw_paths(ax, paths, d=dd)
ms.mark_start_goal(ax, stS, stG, dd)

leg = ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=2,
                fontsize=11, frameon=True, framealpha=0.95,
                edgecolor='#CCCCCC', borderpad=0.6, columnspacing=1.4,
                labelspacing=0.45)
leg.set_zorder(30)

# 能耗标注在图例里
labels = [f'{n}  ({e/1e3:.0f} kJ)' if np.isfinite(e) else n
          for (n, *_), e in zip(ms.MODEL_STYLES, EE)]
for t, txt in zip(leg.get_texts(), labels):
    t.set_text(txt)

fig.tight_layout()
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig12_model_paths.{ext}'),
                dpi=300, bbox_inches='tight', facecolor='white')
plt.close(fig)
print('saved fig12_model_paths')
