# -*- coding: utf-8 -*-
"""按 plot_data_figs.py 的原风格重画：Fig 13 / 19 / 20 / 21
   数据：10_代码_小论文版/runs 的日志（与正文表格同源）
"""
import sys, os, re, collections
sys.path.insert(0, r'D:\pylibs')
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RUNS = r'<repo>\runs'
OUT = r'<repo>\figs'
os.makedirs(OUT, exist_ok=True)

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 12,
    'axes.linewidth': 0.9, 'axes.edgecolor': '#333333', 'figure.dpi': 120,
})
ACCENT = '#E4771E'
BLUE = '#3A78B5'
GRAYS = ['#9AA3AD', '#8FB8DE', '#3A78B5', '#7E57C2', '#66A69A', ACCENT]
EDGE = '#2b2b2b'


def finish(ax, ylabel, xlabel):
    ax.set_ylabel(ylabel); ax.set_xlabel(xlabel)
    ax.grid(axis='y', linestyle='--', linewidth=0.5, color='#cccccc', zorder=0)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name + '.png'), dpi=300, bbox_inches='tight')
    plt.close(fig)
    print('saved', name)


# ---------------- 数据解析 ----------------
PAT = re.compile(r'seed=(\d+)\s+(low|mid)\s+N=(\d+)\s+(\w+)\s+ok=(\d)\s+E=\s*(\S+).*?t=\s*([\d.]+)')
PAT2 = re.compile(r'\s*seed=(\d+)\s+(low|mid)\s+(\d+)\s+\S+\s+(\d)\s+(\S+).*?([\d.]+)\s*$')

rec = collections.defaultdict(dict)   # (cell, method) -> seed -> (ok, E_kJ, time)
for fn in ('dir50_v1.log', 'dir50_v2.log', 'dir50_v3.log', 'dir50_fix1.log') + tuple(
        f for f in os.listdir(RUNS) if f.startswith('dir50_') and f.endswith('.log')):
    p = os.path.join(RUNS, fn)
    if not os.path.exists(p):
        continue
    for ln in open(p, encoding='utf-8', errors='ignore'):
        m = PAT.search(ln)
        if not m:
            continue
        key = (f'{m.group(2)} {m.group(3)}', m.group(4).lower())
        rec[key][int(m.group(1))] = (int(m.group(5)), float(m.group(6)), float(m.group(7)))

for ln in open(os.path.join(RUNS, 'abf_ecbs50.log'), encoding='utf-8', errors='ignore'):
    m = PAT2.match(ln)
    if not m:
        continue
    key = (f'{m.group(2)} {m.group(3)}', 'ecbs')
    rec[key][int(m.group(1))] = (int(m.group(4)), float(m.group(5)), float(m.group(6)))

CELLS = [('low 4', '4'), ('mid 8', '8'), ('low 12', '12')]
METHS = ['cbs', 'icbs', 'ecbs', 'pbs', 'escbs']
LAB = ['CBS', 'ICBS', 'ECBS', 'PBS', 'ES-CBS']

succ = np.zeros((3, 5)); etot = np.zeros((3, 5)); esd = np.zeros((3, 5)); tim = np.zeros((3, 5))
for i, (ck, _) in enumerate(CELLS):
    for j, mk in enumerate(METHS):
        d = rec.get((ck, mk), {})
        if not d:
            continue
        ok = [v for v in d.values() if v[0] == 1]
        succ[i, j] = len(ok) / len(d) * 100
        if ok:
            e = [v[1] for v in ok]           # 日志已是 MJ
            t = [v[2] for v in ok if v[2] > 0]
            etot[i, j] = np.mean(e); esd[i, j] = np.std(e)
            tim[i, j] = np.mean(t) if t else np.nan
print('succ=\n', np.round(succ, 1))
print('E(MJ)=\n', np.round(etot, 3))
print('T(s)=\n', np.round(tim, 2))

bar_colors = [GRAYS[0], GRAYS[1], GRAYS[2], GRAYS[3], ACCENT]

# ---------------- Fig 20: 能耗（N=8） ----------------
v = etot[1, :]
fig, ax = plt.subplots(figsize=(8.0, 5.0))
xa = np.arange(5)
bars = ax.bar(xa, v, 0.62, color=bar_colors, edgecolor=EDGE, lw=0.7, zorder=3)
for b in bars:
    ax.annotate(f'{b.get_height():.2f}',
                (b.get_x() + b.get_width() / 2, b.get_height()),
                xytext=(0, 4), textcoords='offset points',
                ha='center', va='bottom', fontsize=9)
ax.set_xticks(xa); ax.set_xticklabels(LAB)
ax.set_ylim(min(v) * 0.9955, max(v) * 1.0045)
finish(ax, 'Total energy (MJ)', 'Algorithm')
ax.set_title('Total energy at 8 AGVs (50 seeds; sd in Table XI)', fontsize=12, fontweight='bold')
save(fig, 'fig20_energy')

# ---------------- Fig 19: 求解时间（分组柱） ----------------
fig, ax = plt.subplots(figsize=(8.4, 5.0))
w = 0.16
for j in range(5):
    xs = np.arange(3) + (j - 2) * w
    ax.bar(xs, tim[:, j], w * 0.92, color=bar_colors[j], edgecolor=EDGE, lw=0.5, zorder=3,
           label=LAB[j])
ax.set_xticks(np.arange(3)); ax.set_xticklabels(['4', '8', '12'])
ax.set_ylim(0, 4.9)
finish(ax, 'Solve time (s)', 'Number of AGVs')
ax.legend(frameon=True, fontsize=10, loc='upper left', edgecolor='#cccccc', ncol=2)
ax.annotate('CBS / ICBS / ECBS / PBS: 0 of 50 solved', (2, 4.55),
            ha='center', fontsize=9, color='#555555')
ax.set_title('Solve time comparison (port scene, level 4)', fontsize=12, fontweight='bold')
save(fig, 'fig19_time')

# ---------------- Fig 21: 成功率（折线） ----------------
fig, ax = plt.subplots(figsize=(7.8, 5.0))
xn = np.arange(3)
sty = [('-o', GRAYS[0], 2.0, 7), ('-s', GRAYS[1], 2.0, 7),
       ('-^', GRAYS[2], 2.0, 7), ('-D', GRAYS[3], 2.0, 7),
       ('-*', ACCENT, 2.8, 12)]
for j in range(5):
    ax.plot(xn, succ[:, j], sty[j][0], color=sty[j][1], lw=sty[j][2], ms=sty[j][3],
            label=LAB[j], zorder=5 if j == 4 else 3)
ax.set_xticks(xn); ax.set_xticklabels(['4', '8', '12'])
ax.set_ylim(-2, 108)
finish(ax, 'Success rate (%)', 'Number of AGVs')
ax.legend(frameon=True, fontsize=10.5, loc='lower left', edgecolor='#cccccc')
ax.set_title('Planning success rate vs. fleet size (50 seeds)', fontsize=12, fontweight='bold')
save(fig, 'fig21_success')

# ---------------- Fig 13: 四能耗模型 × 三载荷 ----------------
# 数据取自 runs/t7ex50 的导出（若不存在则跳过）
csvp = os.path.join(RUNS, 't7ex50_export.csv')
if os.path.exists(csvp):
    import csv
    rows = list(csv.DictReader(open(csvp, encoding='utf-8')))
    names = sorted({r['tier'] for r in rows})
    pays = ['0', '1', '2']
    mu = np.zeros((3, len(names))); sd = np.zeros((3, len(names)))
    for a, py in enumerate(pays):
        for b, nm in enumerate(names):
            vv = [float(r['E_kJ']) / 1e3 for r in rows if r['tier'] == nm and r['payload'] == py]
            mu[a, b] = np.mean(vv); sd[a, b] = np.std(vv)
    fig, ax = plt.subplots(figsize=(8.0, 5.0))
    w = 0.19
    cc = [GRAYS[0], GRAYS[1], GRAYS[2], ACCENT]
    for b in range(len(names)):
        xs = np.arange(3) + (b - 1.5) * w
        ax.bar(xs, mu[:, b], w * 0.92, color=cc[b], edgecolor=EDGE, lw=0.6, zorder=3,
               yerr=sd[:, b], capsize=3, error_kw=dict(lw=0.8, ecolor='#444444'),
               label=names[b])
    ax.set_xticks(np.arange(3))
    ax.set_xticklabels(['Empty', 'One container', 'Two containers'])
    finish(ax, 'Physical energy (MJ)', 'Payload')
    ax.legend(frameon=True, fontsize=10, loc='upper left', edgecolor='#cccccc', ncol=2)
    ax.set_title('Energy under four cost models and three payloads', fontsize=12, fontweight='bold')
    save(fig, 'fig13_energy_models')
else:
    print('跳过 Fig13：缺少 t7ex50_export.csv')

print('ALL DONE')
