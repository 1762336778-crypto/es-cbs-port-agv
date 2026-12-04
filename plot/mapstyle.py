# -*- coding: utf-8 -*-
"""mapstyle.py —— 路径图的统一配色：地形底图 + 障碍 + 路径"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.patches import Rectangle

# 地形：绿(低分/良好) -> 黄 -> 橙 -> 红(高分/劣化)
TERRAIN_STOPS = [
    (0.00, '#159947'),   # 深绿
    (0.28, '#7BC043'),   # 草绿
    (0.50, '#D4E157'),   # 黄绿
    (0.66, '#FFE082'),   # 浅黄
    (0.80, '#FFB300'),   # 橙
    (1.00, '#E53935'),   # 红
]
TERRAIN_CMAP = LinearSegmentedColormap.from_list('terrain_gyor', TERRAIN_STOPS, N=256)

OBS_FACE = '#1F1F2E'
OBS_EDGE = '#2E2E42'

# 四模型（图 12）
from paper_palette import MODEL_COLOR, MODEL_LABEL, OURS
MODEL_STYLES = [
    ('Baseline', MODEL_COLOR['baseline'], '--', 2.2, None),
    ('Model-A',  MODEL_COLOR['model_a'],  '-.', 2.2, None),
    ('Model-B',  MODEL_COLOR['model_b'],  ':',  2.4, None),
    ('Ours',     MODEL_COLOR['ours'],     '-',  3.0, None),
]

# 多机（图 22）逐车配色
AGV_COLORS = ['#e53935', '#1e88e5', '#43a047', '#fb8c00', '#8e24aa',
              '#00897b', '#d81b60', '#5e35b1', '#00acc1', '#7cb342']


def draw_terrain(ax, score, obstacle, d, NR, NC, show_cbar=True, cbar_label='AHP composite score',
                 vmin=None, vmax=None, cbar_kw=None, ax_label=True):
    """绘制地形底图 + 障碍，返回 image 对象（用于色带）"""
    ext = [0.5, NC + 0.5, 0.5, NR + 0.5]
    data = np.array(score, dtype=float)
    data[obstacle > 0] = np.nan
    vmin = np.nanmin(data) if vmin is None else vmin
    vmax = np.nanmax(data) if vmax is None else vmax
    im = ax.imshow(data, cmap=TERRAIN_CMAP, vmin=vmin, vmax=vmax,
                   extent=ext, origin='lower', interpolation='nearest',
                   zorder=1, aspect='equal')
    # 障碍：用单张 RGBA 覆盖图（逐格 Rectangle 在上千格时会极慢）
    from matplotlib.colors import to_rgba
    mask = (np.asarray(obstacle) > 0)
    rgba = np.zeros(mask.shape + (4,), dtype=float)
    rgba[mask] = to_rgba(OBS_FACE)
    ax.imshow(rgba, extent=ext, origin='lower', interpolation='nearest',
              zorder=2, aspect='equal')
    ax.set_xlim(0.5, NC + 0.5); ax.set_ylim(0.5, NR + 0.5)
    ax.set_aspect('equal')
    ax.grid(True, color='#B0B0B0', linewidth=0.4, alpha=0.35, zorder=0)
    ax.set_axisbelow(False)
    if ax_label:
        ax.set_xlabel('X (grid)', fontsize=12)
        ax.set_ylabel('Y (grid)', fontsize=12)
    if show_cbar:
        kw = dict(fraction=0.046, pad=0.03)
        if cbar_kw:
            kw.update(cbar_kw)
        cb = plt.colorbar(im, ax=ax, **kw)
        cb.set_label(cbar_label, fontsize=11)
        cb.ax.tick_params(labelsize=9)
    return im


def draw_paths(ax, xys, styles=None, d=3.0, markers=True, lw_scale=1.0, zbase=4):
    """xys: list of (N,2) 世界坐标数组（米）；按 d 换算成栅格坐标"""
    styles = styles or MODEL_STYLES
    for k, xy in enumerate(xys):
        if xy is None or len(xy) == 0:
            continue
        name, color, ls, lw, _ = styles[k % len(styles)]
        xg = np.asarray(xy)[:, 0] / d + 0.5
        yg = np.asarray(xy)[:, 1] / d + 0.5
        ax.plot(xg, yg, ls, color=color, linewidth=lw * lw_scale,
                label=name, zorder=zbase + k, solid_capstyle='round')


def mark_start_goal(ax, stS_m, stG_m, d=3.0):
    """起点黑星、终点橙方块（世界坐标，米）"""
    if stS_m is not None:
        ax.plot(stS_m[0] / d + 0.5, stS_m[1] / d + 0.5, marker='*', markersize=15,
                markerfacecolor='black', markeredgecolor='black', zorder=20)
        ax.annotate('Start', (stS_m[0] / d + 0.5, stS_m[1] / d + 0.5),
                    xytext=(10, 6), textcoords='offset points', fontsize=10, zorder=21)
    if stG_m is not None:
        ax.plot(stG_m[0] / d + 0.5, stG_m[1] / d + 0.5, marker='s', markersize=9,
                markerfacecolor='#FF8F00', markeredgecolor='black', zorder=20)
        ax.annotate('Goal', (stG_m[0] / d + 0.5, stG_m[1] / d + 0.5),
                    xytext=(10, -14), textcoords='offset points', fontsize=10, zorder=21)
