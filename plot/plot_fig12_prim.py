# -*- coding: utf-8 -*-
"""图 12（基元版）：四种能耗模型的路径对比 —— 8 航向运动基元"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from mat5read import mat5read
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import mapstyle as ms
from figstyle import apply_publication_style, FigureStyle, add_axis_arrows

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=13, axes_linewidth=2.0))

d = mat5read(os.path.join(RUNS, 'fig12_paths_prim.mat'))
XY = d['XY']
obst = np.asarray(d['obst'], float)
sc = np.asarray(d['sc_map'], float)
dd = float(np.asarray(d['d']).reshape(-1)[0]); NR = int(obst.shape[0]); NC = int(obst.shape[1])
stS = np.asarray(d['stS'], float).reshape(-1); stG = np.asarray(d['stG'], float).reshape(-1)
EE = np.asarray(d['EE'], float).reshape(-1); LL = np.asarray(d['LL'], float).reshape(-1)

paths = []
for k in range(len(XY)):
    v = XY[k]
    v = np.asarray(v, float) if v is not None and np.asarray(v).size else None
    paths.append(v)
print('路径点数:', [None if p is None else len(p) for p in paths])
print('长度(m):', np.round(LL, 1), ' 能耗(kJ):', np.round(EE/1e3, 1))

fig, ax = plt.subplots(1, 1, figsize=(8.6, 9.6))
ms.draw_terrain(ax, sc, obst, dd, NR, NC, show_cbar=True,
                cbar_label='AHP composite score',
                cbar_kw=dict(fraction=0.05, pad=0.02))
ms.draw_paths(ax, paths, d=dd)
ms.mark_start_goal(ax, stS, stG, dd)

leg = ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=2,
                fontsize=11, frameon=True, framealpha=0.95,
                edgecolor='#CCCCCC', borderpad=0.6, columnspacing=1.4,
                labelspacing=0.45)
leg.set_zorder(30)
labels = [f'{n}  {e/1e3:.0f} kJ / {l:.0f} m'
          for (n, *_), e, l in zip(ms.MODEL_STYLES, EE, LL)]
for t, txt in zip(leg.get_texts(), labels):
    t.set_text(txt)

# 不用 tight_layout / bbox_inches='tight'：与 axis equal 组合会极慢
fig.subplots_adjust(left=0.10, right=0.86, bottom=0.16, top=0.98)
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig12_model_paths_prim.{ext}'),
                dpi=250, bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig12_model_paths_prim')
