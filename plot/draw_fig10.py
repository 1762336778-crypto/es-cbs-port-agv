# -*- coding: utf-8 -*-
"""重画图 10：CBS 约束树示意（窄版纵向布局）

原图 811x568 横向，3.35 in 下节点文字约 4 pt，不可读。
改为纵向树，去掉图内标题（图题已由 caption 承担）。
"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

W, H = 3.35, 4.05
FS, FS2 = 6.0, 5.2
OURS, GREY = '#B64342', '#6E6E6E'
ROOT_C, CONFL_C, FEAS_C, SOL_C, PRUN_C = '#C55A11', OURS, '#BF9000', '#2E7D32', GREY
SURF = {'root': '#FBE5D6', 'conflict': '#F8DCDB', 'feasible': '#FFF2CC',
        'solution': '#E2EFDA', 'pruned': '#EDEDED'}

fig = plt.figure(figsize=(W, H), dpi=440)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis('off')
B = {}


def node(key, cx, cy, w, h, title, body, edge, kind):
    ax.add_patch(FancyBboxPatch((cx-w/2, cy-h/2), w, h,
                                boxstyle='round,pad=0,rounding_size=%.3f' % 0.035,
                                linewidth=0.7, edgecolor=edge, facecolor=SURF[kind], zorder=3))
    ax.text(cx, cy + h/2 - 0.062, title, ha='center', va='center',
            fontsize=FS, fontweight='bold', color=edge, zorder=4)
    ax.text(cx, cy - 0.028, body, ha='center', va='center', fontsize=FS2,
            color='#1a1a1a', zorder=4, linespacing=1.30)
    B[key] = (cx, cy, w, h)


def link(k1, k2, label=None, side='l'):
    x1, y1, w1, h1 = B[k1]; x2, y2, w2, h2 = B[k2]
    ymid = (y1 - h1/2 + y2 + h2/2) / 2
    # 折线：父底 -> 中线 -> 子顶
    seg = [(x1, y1-h1/2), (x1, ymid), (x2, ymid), (x2, y2+h2/2)]
    for i in range(len(seg)-1):
        ax.annotate('', xy=seg[i+1], xytext=seg[i],
                    arrowprops=dict(arrowstyle='-|>' if i == len(seg)-2 else '-',
                                    color=GREY, lw=0.6, mutation_scale=5,
                                    shrinkA=0, shrinkB=0), zorder=2)
    if label:
        bw, bh = 0.60, 0.118
        gap = 0.030                      # 框底与箭头线的净空
        cy = ymid + gap + bh/2           # 整个标记放在线上方
        # ★ 父子横向距离太近时，中点会落在父节点垂线或子节点垂线上，
        #   此时把标记挪到竖线右侧的空白处，避免与垂线相撞。
        if abs(x1 - x2) >= bw + 0.10:
            mx = (x1 + x2) / 2
        else:
            mx = min(W - 0.02 - bw/2, max(x1, x2) + bw/2 + 0.06)
        ax.add_patch(FancyBboxPatch((mx - bw/2, cy - bh/2), bw, bh,
                                    boxstyle='round,pad=0,rounding_size=0.022',
                                    linewidth=0.45, edgecolor='#BBBBBB',
                                    facecolor='white', zorder=6))
        ax.text(mx, cy, label, ha='center', va='center', fontsize=FS2-0.1,
                color='#444444', zorder=7)


# ---- 三层纵向树 ----
node('n1', W/2, 3.62, 1.90, 0.44, 'N1  (root)',
     'constraints: none\ncost 100  |  conflict: AGV1 vs AGV2\nat (x$_{1}$, $t_{2}$)',
     ROOT_C, 'root')

node('n2', 0.78, 2.55, 1.30, 0.40, 'N2',
     '(1, {$x_1$}, $t_3$)\ncost 108\nno conflict (open)',
     FEAS_C, 'feasible')
node('n3', W-0.92, 2.55, 1.50, 0.40, 'N3',
     '(2, {$x_1$}, $t_3$)\ncost 105\nconflict: AGV2 vs AGV3',
     CONFL_C, 'conflict')

link('n1', 'n2', r'+(1, $x_1$, $t_2$)')
link('n1', 'n3', r'+(2, $x_1$, $t_2$)')

node('n4', 0.78, 1.38, 1.30, 0.40, 'N4  (goal)',
     '(2, {$x_3$}, $t_3$)\ncost 112\nno conflict',
     SOL_C, 'solution')
node('n5', W-0.80, 1.38, 1.24, 0.40, 'N5',
     '(3, {$x_2$}, $t_4$)\ncost 120\npruned',
     PRUN_C, 'pruned')

link('n3', 'n4', r'+(2, $x_3$, $t_3$)')
link('n3', 'n5', r'+(3, $x_2$, $t_3$)')

# ---- 图例 ----
lx, ly = 0.10, 0.42
items = [('root', 'root'), ('conflict', 'conflict'), ('feasible', 'feasible (open)'),
         ('solution', 'solution'), ('pruned', 'pruned')]
edges = [ROOT_C, CONFL_C, FEAS_C, SOL_C, PRUN_C]
ax.add_patch(FancyBboxPatch((lx, ly-0.31), 1.82, 0.70,
                            boxstyle='round,pad=0,rounding_size=0.03',
                            linewidth=0.5, edgecolor=GREY, facecolor='white', zorder=3))
for i, ((k, lab), ec) in enumerate(zip(items, edges)):
    yy = ly + 0.170 - i*0.105
    ax.add_patch(FancyBboxPatch((lx+0.06, yy-0.030), 0.105, 0.060,
                                boxstyle='round,pad=0,rounding_size=0.012',
                                linewidth=0.55, edgecolor=ec, facecolor=SURF[k], zorder=4))
    ax.text(lx+0.20, yy, lab, ha='left', va='center', fontsize=FS2-0.3, zorder=4)
ax.text(lx+0.07, ly+0.285, 'node type', ha='left', va='center',
        fontsize=FS2-0.2, style='italic', color=GREY, zorder=4)

# ---- 分支标注说明 ----
ax.text(W-0.10, 0.42,
        'Branch label $(a, x, t)$:\nadd the constraint that\nAGV $a$ may not occupy\ncell $x$ at time $t$.',
        ha='right', va='center', fontsize=FS2-0.2, color='#333333',
        style='italic', linespacing=1.35, zorder=4)

fig.savefig(r'<repo>\figs\fig10_ct.png',
            dpi=440, facecolor='white')
print('saved')
