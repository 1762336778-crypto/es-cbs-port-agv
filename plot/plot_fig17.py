# -*- coding: utf-8 -*-
"""图 17（重画）：同一张劣化地图上三种加权策略的路径对比

原图问题：
  ① 底图配色与图 12 / 14 / 22 / 23 不一致；
  ② 画的是「四个地面等级」，而 P0275 明确说 grade-based 比较分不开策略
     （实测四个等级的 E / L / 路径点数完全相同），原图三条不同路径与这句话矛盾。

新图：在 f = 0.30 的劣化地图上，把 No-Terrain / Single-Factor / Ours(AHP) 三条路径画在一起，
      劣化带用红色虚线框出。数据来自 runs/fig17_cover.mat（export_fig17.m 导出）：
        f=0.30 时 NT 15064.1 kJ、SF 14542.5 kJ、AHP 14532.9 kJ
"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import scipy.io as sio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import mapstyle as ms
from figstyle import apply_publication_style, FigureStyle
from paper_palette import BASE, TEAL, OURS

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

d = sio.loadmat(os.path.join(RUNS, 'fig17_cover.mat'), squeeze_me=True, struct_as_record=False)
OB = np.asarray(d['OB'], float)
dgrid = float(d['d']); NR = int(d['NR']); NC = int(d['NC'])
FS = list(np.asarray(d['FS'], float))
XY = d['XY']; EE = np.asarray(d['EE'], float)
SC = d['SC']; DEG = d['DEG']

K = FS.index(0.30)
sc = np.asarray(SC[K], float)
deg = np.asarray(DEG[K], bool)
paths = [np.asarray(XY[K, k], float) for k in range(3)]

W, H = 3.35, 3.30
apply_publication_style(FigureStyle(font_size=6.2, axes_linewidth=0.8))
fig = plt.figure(figsize=(W, H), dpi=440)
# 左留 y 轴标签、右留色标、下留图例
ax = fig.add_axes([0.135, 0.285, 0.605, 0.660])

# 色标手动建档，避免 draw_terrain 内部的 colorbar 抢占我设好的坐标轴矩形
# 固定量与图 12/14 相同。否则个别 1.6 的劣化格会把色标拉满，
# 中位数被压到色带的一成处，整张图变成深绿。
_im = ms.draw_terrain(ax, sc, OB, dgrid, NR, NC, show_cbar=False, ax_label=False,
                       vmin=0.249, vmax=0.620)
ax.set_xlabel('X (grid)', fontsize=6.0, labelpad=1.5)
ax.set_ylabel('Y (grid)', fontsize=6.0, labelpad=1.5)
ax.tick_params(labelsize=5.4, length=1.8, width=0.55, pad=1.5)
_cax = fig.add_axes([0.800, 0.285, 0.020, 0.660])
_cb = fig.colorbar(_im, cax=_cax)
_cb.set_label('AHP score', fontsize=5.8, labelpad=2.5)
_cb.ax.tick_params(labelsize=5.2, length=1.5, width=0.5, pad=1.2)
_cb.outline.set_linewidth(0.5)

# 劣化带：红色虚线外框（不改底图）
ys = np.where(deg.any(axis=1))[0]
xs = np.where(deg.any(axis=0))[0]
if len(ys) and len(xs):
    ax.add_patch(plt.Rectangle((xs[0] + 0.5, ys[0] + 0.5),
                               xs[-1] - xs[0] + 1, ys[-1] - ys[0] + 1,
                               facecolor='none', edgecolor='#B00020',
                               linewidth=1.0, linestyle=(0, (3.5, 2)), zorder=4))
    ax.annotate('degraded band  $f = 0.30$', (xs[0] + 2, ys[0] - 9),
                fontsize=5.4, color='#B00020', ha='left', va='top', zorder=9,
                bbox=dict(boxstyle='round,pad=0.22', facecolor='white',
                          edgecolor='#E0B0B0', linewidth=0.3, alpha=0.92))

COLS = [BASE, TEAL, OURS]
LBL = ['No-Terrain', 'Single-Factor', 'Ours (AHP)']
for k in range(3):
    xg = paths[k][:, 0] / dgrid + 0.5
    yg = paths[k][:, 1] / dgrid + 0.5
    ax.plot(xg, yg, '-', color=COLS[k], lw=1.5, zorder=6,
            label='%s  %.0f kJ' % (LBL[k], EE[K, k]))

ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.175), ncol=2,
          fontsize=5.8, frameon=False, handlelength=1.6, columnspacing=1.0,
          handletextpad=0.5, labelspacing=0.4)

for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig17_strategy_paths.{ext}'), dpi=440, facecolor='white')
plt.close(fig)
print('saved fig17_strategy_paths')
