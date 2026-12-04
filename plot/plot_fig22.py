# -*- coding: utf-8 -*-
"""Fig 22 —— 严格复刻 benchmark_5_3.m 的 plot_fig22_real()
   色图 256 级绿→黄→橙→红；AlphaData 0.4；障碍深藏青方块；
   起终点与路径同色；axis 网格坐标；GridAlpha 0.1；1600x1000 / 2x3
"""
import sys, os
sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np
import scipy.io as sio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
import mapstyle as ms

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'

plt.rcParams.update({
    'font.family': ['Arial', 'Helvetica', 'DejaVu Sans', 'sans-serif'],
    'font.size': 12,
    'axes.spines.right': False, 'axes.spines.top': False,
})

# ---- 原图的 256 级色图 ----
cm = np.zeros((256, 3))
for i in range(256):
    t = i / 255.0
    if t < 0.33:
        s = t / 0.33
        cm[i] = [s, 0.8 + 0.2 * s, 0.2 * (1 - s)]
    elif t < 0.66:
        s = (t - 0.33) / 0.33
        cm[i] = [1, 1 - 0.4 * s, 0]
    else:
        s = (t - 0.66) / 0.34
        cm[i] = [1, 0.6 - 0.6 * s, 0]
CMAP = ListedColormap(cm)

M = sio.loadmat(os.path.join(RUNS, 'map_seed.mat'), squeeze_me=True, struct_as_record=False)
obst = np.asarray(M['obst'], dtype=float)
sc = np.asarray(M['sc'], dtype=float)
d = float(M['d']); NR = int(M['NR']); NC = int(M['NC'])

P = sio.loadmat(os.path.join(RUNS, 'fp_paths_s01.mat'), squeeze_me=True, struct_as_record=False)
PS, PXY = P['PS'], P['PXY']
E2 = sio.loadmat(os.path.join(RUNS, 'ecbs_path.mat'), squeeze_me=True, struct_as_record=False)
sd = int(E2['SEED']); E2PS, E2PXY = E2['PS'], E2['PXY']

names = ['CBS', 'ICBS', 'ECBS', 'PBS', 'ES-CBS']
mode2idx = {'cbs': 0, 'icbs': 1, 'pbs': 3, 'escbs': 4}
paths = [None] * 5
for k in range(PS.size):
    r = PS[k]
    if int(r.seed) != sd or str(r.level) != 'mid' or int(r.N) != 8:
        continue
    mi = mode2idx.get(str(r.mode))
    if mi is None:
        continue
    xy = PXY[k]
    arrs = []
    if isinstance(xy, np.ndarray):
        for a in range(xy.size):
            v = np.asarray(xy[a], dtype=float)
            if v.size:
                arrs.append(v)
    paths[mi] = arrs
idx = 1 if E2PS.size > 1 else 0
ex = E2PXY[idx]
arrs = []
for a in range(ex.size):
    v = np.asarray(ex[a], dtype=float)
    if v.size:
        arrs.append(v)
paths[2] = arrs

AGV_COLORS = ['#e53935', '#1e88e5', '#43a047', '#fb8c00', '#8e24aa',
              '#00897b', '#d81b60', '#5e35b1', '#00acc1', '#7cb342']
OBS_FACE = [0.12, 0.12, 0.18]
OBS_EDGE = [0.22, 0.22, 0.30]

hd = sc.copy()
hd[obst > 0] = np.nan
# 百分位拉伸：中位数 -> 0（绿），99 分位 -> 1（红），让劣化斑块可见
vv = hd[np.isfinite(hd)]
lo = np.percentile(vv, 50)
hi = np.percentile(vv, 99.0)
hd = np.clip((hd - lo) / (hi - lo + 1e-12), 0.0, 1.0)
# gamma<1：把中低值抬到色带高位，贴近原图偏暖的底色
hd = np.power(hd, 0.35)

# 论文里按 3.35 in 单栏宽排版；2x3 横向时每格仅 1.1 in，地图细节会糊。
# 改为 3 行 x 2 列竖排，每格约 1.6 in。
fig = plt.figure(figsize=(10, 15.6), facecolor='white')
orow, ocol = np.where(obst > 0)

from matplotlib.lines import Line2D
from matplotlib.patches import Patch
_nagv = max((len(p) for p in paths if p), default=len(AGV_COLORS))

for ai in range(6):
    ax = fig.add_subplot(3, 2, ai + 1)
    # ★ 第 6 格原本空着；改为图例面板，同时解决「空格」与「无图例」两个问题
    if ai == 5:
        ax.axis('off')
        h = [Line2D([], [], color=AGV_COLORS[k % len(AGV_COLORS)], lw=2.0,
                    label='AGV%d' % (k + 1)) for k in range(_nagv)]
        h += [Line2D([], [], color='0.30', lw=0, marker='o', markersize=9, label='start'),
              Line2D([], [], color='0.30', lw=0, marker='s', markersize=9, label='goal'),
              Patch(facecolor=OBS_FACE, edgecolor=OBS_EDGE, label='obstacle'),
              Patch(facecolor=CMAP(0.30), edgecolor='none', label='AHP score (low to high)')]
        ax.legend(handles=h, loc='center', frameon=True, fontsize=11.5, ncol=1,
                  handlelength=2.2, handletextpad=0.7, labelspacing=0.62,
                  borderpad=0.9, title='Path and marker key', title_fontsize=12.5)
        continue
    # ★ 底图统一用 mapstyle.draw_terrain（与图 12 / 14 同一函数、同一 TERRAIN_CMAP、
    #   同一按数据极值的归一方式），不再自建色图与 alpha
    # 固定量与图 12/14 相同。否则个别 1.6 的劣化格会把色标拉满，
# 中位数被压到色带的一成处，整张图变成深绿。
    ms.draw_terrain(ax, sc, obst, d, NR, NC, show_cbar=False, ax_label=False,
                    vmin=0.249, vmax=0.620)
    # AGV 轨迹（网格坐标）
    tr = paths[ai]
    if tr:
        for ki, v in enumerate(tr):
            c = AGV_COLORS[ki % len(AGV_COLORS)]
            xg = v[:, 0] / d + 0.5
            yg = v[:, 1] / d + 0.5
            ax.plot(xg, yg, '-', color=c, linewidth=1.8, zorder=4)
            ax.plot(xg[0], yg[0], 'o', color=c, markersize=6,
                    markerfacecolor=c, zorder=5)
            ax.plot(xg[-1], yg[-1], 's', color=c, markersize=6,
                    markerfacecolor=c, zorder=5)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(names[ai], fontsize=13, fontweight='bold')
    for s in ax.spines.values():
        s.set_visible(True)

fig.tight_layout()
fig.savefig(os.path.join(OUT, 'fig22_paths.png'), dpi=300, bbox_inches='tight', facecolor='white')
fig.savefig(os.path.join(OUT, 'fig22_paths.pdf'), bbox_inches='tight', facecolor='white')
plt.close(fig)
print('saved fig22')
