# -*- coding: utf-8 -*-
"""paper_palette.py —— 全论文统一语义配色

原则：
  * 红色 (#B64342) 永远是「本方法」—— Ours / TARI on / ES-CBS
  * 灰色 (#7F7F7F) 永远是「基线」—— Baseline / TARI off / CBS
  * 中间档用蓝 / 紫 / 青，按「离本方法越近用越暖的邻近色」

图 12 / 13（四模型）：Baseline 灰、Model-A 蓝、Model-B 紫、Ours 红
图 14 / 15 / 16（两臂）：off 灰、on 红
图 19–21（五算法）：四个基线用灰/蓝/青/紫、ES-CBS 红
"""
from figstyle import PALETTE

OURS = PALETTE['red_strong']          # #B64342
BASE = '#7F7F7F'                      # 基线灰
BASE_LIGHT = '#B0B0B0'                # 淡基線
BLUE = PALETTE['blue_secondary']      # #3775BA
VIOLET = PALETTE['violet']            # #9A4D8E
TEAL = PALETTE['teal']                # #42949E

# 四能耗模型（图 12 / 13）
MODEL_ORDER = ['baseline', 'model_a', 'model_b', 'ours']
MODEL_COLOR = {'baseline': BASE, 'model_a': BLUE, 'model_b': VIOLET, 'ours': OURS}
MODEL_LABEL = {
    'baseline': 'No energy consideration',
    'model_a':  'Motor energy only',
    'model_b':  'Motor + slope energy',
    'ours':     'Full 3D energy (ours)',
}

# 两臂（图 14 / 15 / 16）
ARM_ORDER = ['off', 'on']
ARM_COLOR = {'off': BASE, 'on': OURS}
ARM_LABEL = {'off': 'TARI off', 'on': 'TARI on (Q = 0.80)'}

# 五算法（图 19–21）
PLANNER_ORDER = ['cbs', 'icbs', 'ecbs', 'pbs', 'escbs']
PLANNER_COLOR = {'cbs': BASE_LIGHT, 'icbs': BASE, 'ecbs': TEAL, 'pbs': VIOLET, 'escbs': OURS}
PLANNER_LABEL = {'cbs': 'CBS', 'icbs': 'ICBS', 'ecbs': 'ECBS', 'pbs': 'PBS', 'escbs': 'ES-CBS (ours)'}

# 线型：基线虚线、本方法实线（黑白打印也能分辨）
LINE_STYLE = {'baseline': '--', 'model_a': '-.', 'model_b': ':', 'ours': '-',
              'off': '--', 'on': '-',
              'cbs': ':', 'icbs': '--', 'ecbs': '-.', 'pbs': (0, (3, 1, 1, 1)), 'escbs': '-'}
