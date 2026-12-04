# -*- coding: utf-8 -*-
"""图 14（路径对比）+ 图 15（沿路径 TARI）—— 25° 劣化带，种子 7，满载"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from mat5read import mat5read
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import mapstyle as ms
from figstyle import apply_publication_style, FigureStyle, PALETTE, add_axis_arrows
from paper_palette import ARM_COLOR, OURS, BASE

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

apply_publication_style(FigureStyle(font_size=13, axes_linewidth=2.0))

d = mat5read(os.path.join(RUNS, 'fig14_15_data.mat'))
XY = d['XY']; ETA = d['ETA']; PK = np.atleast_1d(d['PK'])
obst = np.asarray(d['obst'], float)
sc = np.asarray(d['sc_map'], float)
band = np.asarray(d['bandMask'], float)
dd = float(np.asarray(d['d']).reshape(-1)[0]); NR, NC = obst.shape
stS = np.asarray(d['stS'], float).reshape(-1); stG = np.asarray(d['stG'], float).reshape(-1)
Q = float(np.asarray(d['Q']).reshape(-1)[0]); LEV = int(np.asarray(d['LEV']).reshape(-1)[0])

xy_off = np.asarray(XY[0], float)
xy_on = np.asarray(XY[1], float)
eta_off = np.atleast_1d(np.asarray(ETA[0], float))
eta_on = np.atleast_1d(np.asarray(ETA[1], float))

# 沿路径累积距离
def s_of(xy):
    return np.concatenate([[0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])

s_off, s_on = s_of(xy_off), s_of(xy_on)
print(f'off: {len(xy_off)} 点, {s_off[-1]:.0f} m, peak={eta_off.max():.4f}')
print(f'on : {len(xy_on)} 点, {s_on[-1]:.0f} m, peak={eta_on.max():.4f}')

C_OFF = ARM_COLOR['off']
C_ON = ARM_COLOR['on']

# ============ 图 14：路径对比 ============
fig, ax = plt.subplots(1, 1, figsize=(8.6, 9.6))
im = ms.draw_terrain(ax, sc, obst, dd, NR, NC, show_cbar=True,
                     cbar_label='AHP composite score',
                     cbar_kw=dict(fraction=0.05, pad=0.02))

# 劣化带轮廓（只画边界，不遮挡底图）
if band.max() > 0:
    ax.contour(np.arange(1, NC + 1), np.arange(1, NR + 1), band,
               levels=[0.5], colors='#1B5E20', linewidths=1.4, zorder=3)

xg = xy_off[:, 0] / dd + 0.5; yg = xy_off[:, 1] / dd + 0.5
ax.plot([], [], '-', color='#1B5E20', lw=1.4, label=f'Degraded band ({LEV} deg)')
ax.plot(xg, yg, '--', color=C_OFF, lw=2.2, zorder=6, label='TARI off (w_tari = 0)')
xg = xy_on[:, 0] / dd + 0.5; yg = xy_on[:, 1] / dd + 0.5
ax.plot(xg, yg, '-', color=C_ON, lw=2.8, zorder=7, label='TARI on (Q = 0.80)')
ms.mark_start_goal(ax, stS, stG, dd)

leg = ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=1,
                fontsize=11, frameon=True, framealpha=0.95, edgecolor='#CCCCCC')
leg.set_zorder(30)
fig.tight_layout()
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig14_tari_paths.{ext}'), dpi=300,
                bbox_inches='tight', facecolor='white')
plt.close(fig)
print('saved fig14')

# ============ 图 15：沿路径 TARI ============
fig, ax = plt.subplots(1, 1, figsize=(9.2, 5.0))
ax.plot(s_off, eta_off, '-', color=C_OFF, lw=1.8, label=f'TARI off (peak {eta_off.max():.4f})')
ax.plot(s_on, eta_on, '-', color=C_ON, lw=1.8, label=f'TARI on (peak {eta_on.max():.4f})')
ax.axhline(Q, color='#B64342', ls='--', lw=1.6, label=f'Threshold Q = {Q:.2f}')
ax.axhline(1.0, color='black', ls=':', lw=1.2, label='Rollover limit = 1.0')
ax.set_xlabel('Distance along path (m)')
ax.set_ylabel('TARI rollover index (-)')
ax.set_xlim(0, max(s_off[-1], s_on[-1]) * 1.01)
ax.set_ylim(0, max(eta_off.max(), 1.0) * 1.08)
ax.grid(True, color='#CCCCCC', lw=0.5, alpha=0.5)
ax.legend(loc='upper right', fontsize=10, frameon=True, framealpha=0.95,
          edgecolor='#CCCCCC')
add_axis_arrows(ax)
fig.tight_layout()
fig.subplots_adjust(right=0.92, top=0.92)   # 给轴末端的箭头留出空间
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig15_tari_curve.{ext}'), dpi=300,
                bbox_inches=None, facecolor='white')
plt.close(fig)
print('saved fig15')
