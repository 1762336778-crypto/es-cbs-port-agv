# -*- coding: utf-8 -*-
"""重画图 9（v4）：修正四处版式问题

v3 遗留问题：
  ① solution 框左边 2.30 in，与 conflict 菱形右尖 2.325 in 重叠 → 连线无空间、'no' 压边框
  ② box() 两行文字偏移不对称（+0.030 / -0.055），视觉间距过大
  ③ down() 生成的折线含重复点，导致某些线段退化、箭头丢失
  ④ 箭头终点正好落在图形顶点，被填充覆盖

内容与修正后的论文一致：无 Bypass、离线标定 N* = 6、ECBS focal、三子节点含让行、轮间重排。
"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

W, H = 3.35, 6.55
FS, FS2 = 6.0, 5.3
LINE = 0.105
PAD = 0.058
OURS, BLUE, GREY, TEAL, GREEN = '#B64342', '#3775BA', '#6E6E6E', '#42949E', '#2E7D32'

fig = plt.figure(figsize=(W, H), dpi=440)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis('off')
B = {}


def box(key, cx, cy, w, nlines, title, sub=None, edge=GREY, lw=0.7, fill='white', items=None):
    h = nlines * LINE + PAD
    ax.add_patch(FancyBboxPatch((cx - w/2, cy - h/2), w, h,
                                boxstyle='round,pad=0,rounding_size=0.045',
                                linewidth=lw, edgecolor=edge, facecolor=fill, zorder=3))
    if items:
        ax.text(cx, cy + h/2 - 0.068, title, ha='center', va='center', fontsize=FS, zorder=4)
        nx = cx - w/2 + 0.26
        tx = cx - w/2 + 0.32
        y0 = cy + h/2 - 0.140
        for k, (num, txt) in enumerate(items):
            yy = y0 - k * 0.105
            ax.text(nx, yy, num, ha='right', va='center', fontsize=FS2, zorder=4)
            ax.text(tx, yy, txt, ha='left', va='center', fontsize=FS2, zorder=4)
    elif sub:
        # ★ 对称排布，避免两行被拉得过开
        ax.text(cx, cy + h*0.165, title, ha='center', va='center', fontsize=FS, zorder=4)
        ax.text(cx, cy - h*0.165, sub, ha='center', va='center', fontsize=FS2,
                color='#1a1a1a', zorder=4)
    else:
        ax.text(cx, cy, title, ha='center', va='center', fontsize=FS, zorder=4)
    B[key] = (cx, cy, w, h)
    return cy - h/2


def dia(key, cx, cy, w, h, text):
    ax.add_patch(plt.Polygon([(cx, cy+h/2), (cx+w/2, cy), (cx, cy-h/2), (cx-w/2, cy)],
                             closed=True, facecolor='white', edgecolor='black',
                             lw=0.65, zorder=3))
    ax.text(cx, cy, text, ha='center', va='center', fontsize=FS, zorder=4)
    B[key] = (cx, cy, w, h)


def seg(pts, dashed=False, head=True, shrink=0.0):
    """折线；跳过零长度段（否则该段的箭头会消失）"""
    pts = [p for i, p in enumerate(pts) if i == 0 or
           (abs(p[0]-pts[i-1][0]) > 1e-6 or abs(p[1]-pts[i-1][1]) > 1e-6)]
    for i in range(len(pts)-1):
        last = (i == len(pts)-2)
        ax.annotate('', xy=pts[i+1], xytext=pts[i],
                    arrowprops=dict(arrowstyle='-|>' if (head and last) else '-',
                                    color='black', lw=0.65, mutation_scale=5,
                                    linestyle='--' if dashed else '-',
                                    shrinkA=0, shrinkB=(shrink if last else 0)), zorder=2)


def down(k1, k2, label=None, lx=0.05):
    x1, y1, w1, h1 = B[k1]; x2, y2, w2, h2 = B[k2]
    mid = (y1 - h1/2 + y2 + h2/2) / 2
    seg([(x1, y1-h1/2), (x1, mid), (x2, mid), (x2, y2+h2/2)], shrink=1.2)
    if label:
        ax.text(x2+lx, mid, label, fontsize=FS2, va='center', ha='left')


# ================= 自上而下 =================
y = H - 0.22
box('in', W/2, y, 2.75, 1, 'Input: map, AGV fleet, parameters')

y -= 0.42
box('ahp', 0.87, y, 1.52, 2, 'AHP terrain score', 'friction, hardness, base cost', edge=BLUE)
# 原写 8 headings x 7 types 与代码不符：th_primitives 每个航向返回 28 个基元
box('prm', W-0.90, y, 1.52, 2, 'Motion-primitive set', '8 headings, 28 each', edge=BLUE)
x1, y1, w1, h1 = B['in']
yj = y1 - h1/2 - 0.070
seg([(W/2, y1-h1/2), (W/2, yj)], head=False)
xa, ya, wa, ha = B['ahp']
xb, yb, wb, hb = B['prm']
seg([(W/2, yj), (0.87, yj), (0.87, ya+ha/2)], shrink=1.2)
seg([(W/2, yj), (W-0.90, yj), (W-0.90, yb+hb/2)], shrink=1.2)

y -= 0.50
box('cal', W/2, y, 2.90, 2, r'Interval from offline calibration:  $N^{*}=6$',
    'surrogate sweep against exhaustive search', edge=TEAL)
xm = ya - ha/2 - 0.055
seg([(0.87, ya-ha/2), (0.87, xm), (W/2, xm)], head=False)
seg([(W-0.90, yb-hb/2), (W-0.90, xm), (W/2, xm)], head=False)
seg([(W/2, xm), (W/2, y+2*LINE/2+PAD/2)], shrink=1.2)

y -= 0.46
box('pri', W/2, y, 2.75, 2, r'Build priority queue  $P_j$',
    'payload, battery, progress, urgency')
down('cal', 'pri')

y -= 0.46
box('root', W/2, y, 2.75, 2, r'CT root: plan each AGV independently',
    r'unconstrained, cost $E$ of (35)')
down('pri', 'root')

# ---------------- 搜索容器 ----------------
c_top = y - (2*LINE+PAD)/2 - 0.10
c_bot = 1.02
ax.add_patch(FancyBboxPatch((0.10, c_bot), W-0.20, c_top-c_bot,
                            boxstyle='round,pad=0,rounding_size=0.06',
                            linewidth=0.8, edgecolor=GREEN, facecolor='none',
                            linestyle=(0, (3.2, 1.8)), zorder=1))
ax.text(0.17, c_top-0.075, 'CBS high-level constraint-tree search',
        fontsize=FS2, color=GREEN, style='italic', va='center', zorder=4)

y = c_top - 0.30
box('open', W/2, y, 2.70, 1, r'OPEN $\leftarrow$ root, keyed by $f$')
xr, yr, wr, hr = B['root']
seg([(W/2, yr-hr/2), (W/2, y+LINE/2+PAD/2)], shrink=1.2)

y -= 0.42
box('foc', W/2, y, 2.95, 2, 'ECBS focal selection',
    r'keep $f \leq 1.2\min f$, then fewest conflicts', edge=OURS, lw=0.95)
down('open', 'foc')

# ★ 菱形收窄到 1.15，右尖 = 1.675+0.575 = 2.25
y -= 0.46
dia('cf', W/2, y, 1.15, 0.30, 'conflict?')
down('foc', 'cf')

# ★ solution 框右移并收窄：左边缘 2.45，与右尖留 0.20 空隙
box('sol', 2.72, y, 0.66, 2, 'solution', 'returned', edge=GREEN, lw=0.95)
seg([(W/2 + 1.15/2, y), (2.72 - 0.66/2, y)], shrink=1.2)
ax.text((W/2 + 1.15/2 + 2.72 - 0.66/2)/2, y + 0.030, 'no',
        fontsize=FS2, ha='center', va='bottom')

y -= 0.60
box('ch', W/2, y, 3.00, 4.6, 'three children enter OPEN',
    edge=OURS, lw=0.95,
    items=[('1', 'constrain the lower-priority AGV, replan'),
           ('2', 'constrain the higher-priority AGV, replan'),
           ('3', r'yield: hold it at an earlier stop for $\Delta t$')])
xcf, ycf, wcf, hcf = B['cf']
xck, yck, wck, hck = B['ch']
seg([(W/2, ycf-hcf/2), (W/2, yck+hck/2)], shrink=1.2)
ax.text(W/2+0.05, (ycf-hcf/2 + yck+hck/2)/2, 'yes', fontsize=FS2, ha='left', va='center')

y -= 0.52
dia('rr', W/2, y, 1.55, 0.30, r'restart round $R$ ?')
down('ch', 'rr')

box('ro', 0.86, y-0.30, 1.42, 1, r'reorder  $P_j \leftarrow P_j + \gamma E_j/E_{\max}$', edge=TEAL)
xrr, yrr, wrr, hrr = B['rr']
xro, yro, wro, hro = B['ro']
seg([(xrr-wrr/2, y), (0.86, y), (0.86, yro+hro/2)], shrink=1.2)
ax.text(0.92, y+0.030, 'yes', fontsize=FS2, ha='left', va='bottom')

seg([(0.15, yro), (0.15, B['open'][1]), (B['open'][0]-B['open'][2]/2, B['open'][1])],
    dashed=True, shrink=1.2)

xr2, yr2, wr2, hr2 = B['rr']
seg([(xr2+wr2/2, y), (3.14, y), (3.14, B['open'][1]), (B['open'][0]+B['open'][2]/2, B['open'][1])],
    shrink=1.2)
ax.text(xr2+wr2/2+0.04, y+0.030, 'no', fontsize=FS2, ha='left', va='bottom')

# ---------------- 输出 ----------------
box('out', W/2, 0.30, 2.90, 1, 'Output: conflict-free paths, energy, TARI profile',
    edge=GREEN, lw=0.95)
xs, ys_, ws_, hs_ = B['sol']
seg([(2.72 + 0.66/2, ys_), (3.30, ys_), (3.30, 0.30), (W/2+1.45, 0.30)], shrink=1.2)

fig.savefig(r'<repo>\figs\fig09_flow.png',
            dpi=440, facecolor='white')
print('saved %.2f x %.2f in' % (W, H))
