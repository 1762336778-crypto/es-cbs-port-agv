import sys, os, time
t0 = time.time()
def tick(m):
    print('[%6.1fs] %s' % (time.time() - t0, m), flush=True)

sys.path.insert(0, r'D:\pylibs')
sys.path.insert(0, r'D:\迅雷下载\小论文 大修\_work')
tick('start')
import numpy as np; tick('numpy')
import scipy.io as sio; tick('scipy')
import matplotlib; matplotlib.use('Agg'); tick('matplotlib')
import matplotlib.pyplot as plt; tick('pyplot')
import mapstyle as ms; tick('mapstyle')
from figstyle import apply_publication_style, FigureStyle; tick('figstyle')
apply_publication_style(FigureStyle(font_size=13, axes_linewidth=2.0)); tick('style')
d = sio.loadmat(r'D:\迅雷下载\小论文 大修\10_代码_小论文版\runs\fig12_paths_prim.mat',
                squeeze_me=True, struct_as_record=False); tick('loadmat')
obst = np.asarray(d['obst'], float); sc = np.asarray(d['sc_map'], float)
dd = float(d['d']); NR, NC = obst.shape; tick('arrays')
fig, ax = plt.subplots(1, 1, figsize=(8.6, 9.6)); tick('subplots')
im = ms.draw_terrain(ax, sc, obst, dd, NR, NC, show_cbar=True,
                     cbar_label='x', cbar_kw=dict(fraction=0.05, pad=0.02)); tick('draw_terrain')
XY = d['XY']
paths = [np.asarray(x, float) if x is not None and np.asarray(x).size else None for x in XY]
tick('paths loaded')
ms.draw_paths(ax, paths, d=dd); tick('draw_paths')
stS = np.asarray(d['stS'], float); stG = np.asarray(d['stG'], float)
ms.mark_start_goal(ax, stS, stG, dd); tick('markers')
fig.subplots_adjust(left=0.10, right=0.86, bottom=0.16, top=0.98); tick('subplots_adjust')
fig.savefig(r'D:\迅雷下载\小论文 大修\10_代码_小论文版\figs\_diag.png', dpi=250,
            bbox_inches=None, facecolor='white'); tick('savefig')
tick('DONE')
