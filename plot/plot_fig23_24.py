# -*- coding: utf-8 -*-
"""图 23 / 图 24 重画（端口案例，6 台 AGV）

原图问题：
  图 23 画的是「Path Planning Under Different Ground Conditions」四个地面等级（图内还嵌了标题），
        而正文 P0320 说「all crossing four functional zones of the port」——图文不符；
  图 24 的 TARI 在 0.45~0.50，而 Table XIV 记 0.136~0.333——数值不符。

数据来源：runs/case6_fig_map.mat + case6_fig_trace.csv
          （由 export_case6_fig.m 导出，逐车峰值 TARI 与 Table XIV 逐位一致：
           0.3328 / 0.1358 / 0.2104 / 0.2279 / 0.2988 / 0.1939）
"""
import sys, os, csv, collections
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import scipy.io as sio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

from figstyle import apply_publication_style, FigureStyle, add_axis_arrows
import mapstyle as ms
from paper_palette import OURS

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

d = sio.loadmat(os.path.join(RUNS, 'case6_fig_map.mat'), squeeze_me=True, struct_as_record=False)
obst = np.asarray(d['obst'], float)
NR, NC = int(d['NR']), int(d['NC'])
dd = float(d['d'])
XY = [np.asarray(p, float) for p in d['XY']]
Ecar = np.asarray(d['Ecar'], float)

AGV_C = ['#e53935', '#1e88e5', '#43a047', '#fb8c00', '#8e24aa', '#00897b']
apply_publication_style(FigureStyle(font_size=6.4, axes_linewidth=0.8))

# ==================== 图 23：四个功能区 + 6 条路径 ====================
# 功能区按行段划分（P0320：Q 1-12 / T 13-42 / H 43-52 / Y 53-132）
zone_img = np.asarray(d['sc'], float)   # AHP 地形分数，与图 12/14/22 同一底图
# ★ 与图 12 / 14 / 22 完全相同的 256 级地形色图（绿→黄→橙→红），保证地图底图一致
_cm = np.zeros((256, 3))
for _i in range(256):
    _t = _i / 255.0
    if _t < 0.33:
        _s = _t / 0.33
        _cm[_i] = [_s, 0.8 + 0.2 * _s, 0.2 * (1 - _s)]
    elif _t < 0.66:
        _s = (_t - 0.33) / 0.33
        _cm[_i] = [1, 1 - 0.4 * _s, 0]
    else:
        _s = (_t - 0.66) / 0.34
        _cm[_i] = [1, 0.6 - 0.6 * _s, 0]
CMAP_T = ListedColormap(_cm)
OBS_FACE = '#1e2233'
ZNAME = ['Quay (Q)', 'Transport (T)', 'Handover (H)', 'Yard (Y)']
ZBOUND = [0, 12, 42, 52, NR]

W, H = 3.35, 3.55
fig = plt.figure(figsize=(W, H), dpi=440)
ax = fig.add_axes([0.075, 0.215, 0.905, 0.755])
# ★ 底图统一用 mapstyle.draw_terrain（与图 12 / 14 / 22 同一函数、同一 TERRAIN_CMAP）
# 固定量与图 12/14 相同。否则个别 1.6 的劣化格会把色标拉满，
# 中位数被压到色带的一成处，整张图变成深绿。
ms.draw_terrain(ax, np.asarray(d['sc'], float), obst, dd, NR, NC,
                show_cbar=False, ax_label=False, vmin=0.249, vmax=0.620)
for k, tr in enumerate(XY):
    xg = tr[:, 0] / dd; yg = tr[:, 1] / dd
    ax.plot(xg, yg, '-', color=AGV_C[k], lw=1.3, zorder=4)
    ax.plot(xg[0], yg[0], 'o', color=AGV_C[k], ms=3.6, zorder=5)
    ax.plot(xg[-1], yg[-1], 's', color=AGV_C[k], ms=3.4, zorder=5)

ax.set_xticks([20, 40, 60, 80, 100]); ax.set_yticks([20, 40, 60, 80, 100, 120])
ax.tick_params(labelsize=5.0, length=1.6, width=0.5, pad=1.2)
ax.set_xlabel('X (grid)', fontsize=5.8, labelpad=1.2)
ax.set_ylabel('Y (grid)', fontsize=5.8, labelpad=1.2)
for s in ax.spines.values():
    s.set_visible(True); s.set_linewidth(0.7)

h = [Line2D([], [], color=AGV_C[k], lw=1.4, label='AGV%d' % (k + 1)) for k in range(len(XY))]
h += [Line2D([], [], color='0.3', lw=0, marker='o', ms=4.5, label='origin'),
      Line2D([], [], color='0.3', lw=0, marker='s', ms=4.5, label='destination'),
      Patch(facecolor='#1e2233', edgecolor='#39405a', label='obstacle')]
ax.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.135),
          ncol=5, fontsize=5.4, frameon=True, framealpha=0.95,
          edgecolor='#CCCCCC', handlelength=1.3, columnspacing=0.7,
          handletextpad=0.4, borderpad=0.35, labelspacing=0.32)

# 功能区：白色分隔线 + 左侧标签（不用平涂色块，保持与其它地图图一致的底图）
# 方案 B：细而浅的分界线——保留边界感，但不与障碍块抢视觉
for yb in ZBOUND[1:-1]:
    ax.axhline(yb, color='#4A4A4A', lw=0.3, ls=(0, (2.5, 2)),
               alpha=0.35, zorder=6)
for zi in range(4):
    ax.text(1.5, (ZBOUND[zi] + ZBOUND[zi + 1]) / 2, ZNAME[zi], fontsize=4.8,
            va='center', ha='left', color='#222222', zorder=8,
            bbox=dict(boxstyle='round,pad=0.2', facecolor='white',
                      edgecolor='#AAAAAA', linewidth=0.3, alpha=0.9))

fig.savefig(os.path.join(OUT, 'fig23_case_zones.png'), dpi=440, facecolor='white')
plt.close(fig)
print('saved fig23_case_zones')

# ==================== 图 24：TARI / 速度 沿程 + 逐车能耗 ====================
tr = collections.defaultdict(lambda: {'s': [], 'eta': [], 'v': []})
with open(os.path.join(RUNS, 'case6_fig_trace.csv'), encoding='utf-8') as fh:
    for row in csv.DictReader(fh):
        a = int(row['agv']) - 1
        tr[a]['s'].append(float(row['s_m']))
        tr[a]['eta'].append(float(row['eta']))
        tr[a]['v'].append(float(row['v_ms']))

W, H = 3.35, 5.30
fig = plt.figure(figsize=(W, H), dpi=440)
ax1 = fig.add_axes([0.175, 0.700, 0.775, 0.265])
ax2 = fig.add_axes([0.175, 0.395, 0.775, 0.265])
ax3 = fig.add_axes([0.175, 0.075, 0.775, 0.245])

for k in sorted(tr):
    ax1.plot(tr[k]['s'], tr[k]['eta'], color=AGV_C[k], lw=0.9, label='AGV%d' % (k + 1))
ax1.axhline(0.80, color=OURS, ls='--', lw=0.9, zorder=5)
ax1.text(max(tr[0]['s']) * 0.985, 0.815, '$Q=0.80$', fontsize=5.4, color=OURS, ha='right')
ax1.set_ylabel('TARI (-)', fontsize=6.2, labelpad=1.5)
ax1.set_ylim(0, 0.92)
ax1.legend(loc='upper left', fontsize=5.0, frameon=True, framealpha=0.9,
           edgecolor='#CCCCCC', ncol=3, handlelength=1.3, columnspacing=0.7,
           handletextpad=0.35, borderpad=0.3, labelspacing=0.25)

for k in sorted(tr):
    ax2.plot(tr[k]['s'], tr[k]['v'], color=AGV_C[k], lw=0.9)
ax2.set_ylabel('Speed (m/s)', fontsize=6.2, labelpad=1.5)
ax2.set_xlabel('Distance along path (m)', fontsize=6.2, labelpad=1.5)

bars = ax3.bar(np.arange(6), Ecar, 0.62, color=AGV_C, edgecolor='black', linewidth=0.6)
for x, v_ in zip(np.arange(6), Ecar):
    ax3.annotate('%.0f' % v_, (x, v_), xytext=(0, 2), textcoords='offset points',
                 ha='center', va='bottom', fontsize=5.2)
ax3.set_xticks(np.arange(6)); ax3.set_xticklabels(['AGV%d' % (k + 1) for k in range(6)], fontsize=5.4)
ax3.set_ylabel('Energy (kJ)', fontsize=6.2, labelpad=1.5)
ax3.set_ylim(0, Ecar.max() * 1.18)

for a in (ax1, ax2, ax3):
    a.tick_params(labelsize=5.6, length=1.8, width=0.55, pad=1.5)
    a.grid(True, color='#DDDDDD', lw=0.35, alpha=0.7, zorder=0)
    add_axis_arrows(a, lw=0.8, size=9)   # ★ 三个面板都要坐标轴箭头
for a in (ax1, ax2):
    a.set_xlim(0, 300)

# 轴外箭头需要边距，否则会被 figure 边界裁掉
for ext in ('png', 'pdf'):
    fig.savefig(os.path.join(OUT, f'fig24_case_curves.{ext}'), dpi=440, facecolor='white')
plt.close(fig)
print('saved fig24_case_curves')
