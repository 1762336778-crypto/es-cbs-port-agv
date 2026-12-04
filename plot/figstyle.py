# -*- coding: utf-8 -*-
"""figstyle.py —— 按 figures4papers/scientific-figure-making 的 api.md + design-theory.md 实现"""
from dataclasses import dataclass
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path

PALETTE = {
    "blue_main": "#0F4D92",
    "blue_secondary": "#3775BA",
    "green_1": "#DDF3DE", "green_2": "#AADCA9", "green_3": "#8BCF8B",
    "red_1": "#F6CFCB", "red_2": "#E9A6A1", "red_strong": "#B64342",
    "neutral": "#CFCECE", "highlight": "#FFD700",
    "teal": "#42949E", "violet": "#9A4D8E",
    "gray_mid": "#767676", "gray_dark": "#4D4D4D",
}

DEFAULT_COLORS = [PALETTE["blue_main"], PALETTE["green_3"], PALETTE["red_strong"],
                  PALETTE["teal"], PALETTE["violet"], PALETTE["neutral"]]


@dataclass(frozen=True)
class FigureStyle:
    font_size: int = 16
    axes_linewidth: float = 2.5
    use_tex: bool = False
    font_family: tuple = ("Arial", "Helvetica", "DejaVu Sans", "sans-serif")


def apply_publication_style(style=None):
    style = style or FigureStyle()
    plt.rcParams.update({
        "font.family": list(style.font_family),
        "font.size": style.font_size,
        "axes.spines.right": False,
        "axes.spines.top": False,
        "axes.linewidth": style.axes_linewidth,
        "axes.edgecolor": "#272727",
        "axes.labelcolor": "#272727",
        "xtick.color": "#272727",
        "ytick.color": "#272727",
        "legend.frameon": False,
        "legend.fontsize": style.font_size - 1,
        "svg.fonttype": "none",
        "text.usetex": style.use_tex,
        "figure.dpi": 120,
        "savefig.dpi": 300,
    })


def create_subplots(nrows=1, ncols=1, figsize=None, **kwargs):
    fig, axes = plt.subplots(nrows, ncols, figsize=figsize, **kwargs)
    axes = np.atleast_1d(axes).ravel()
    return fig, axes


def finalize_figure(fig, out_path, formats=("png", "pdf"), dpi=300, close=True, pad=2.0):
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout(pad=pad)
    saved = []
    for ext in formats:
        p = out_path.with_suffix("." + ext)
        fig.savefig(p, dpi=dpi, bbox_inches="tight", facecolor="white")
        saved.append(p)
    if close:
        plt.close(fig)
    return saved


def make_grouped_bar(ax, categories, series, labels, ylabel="Value", colors=None, annotate=False):
    series = [np.asarray(s, dtype=float) for s in series]
    n = len(series)
    if len(categories) != len(series[0]):
        raise ValueError("len(categories) must equal series length")
    colors = colors or DEFAULT_COLORS[:n]
    x = np.arange(len(categories))
    w = 0.8 / n
    last = None
    for i, s in enumerate(series):
        bars = ax.bar(x + (i - (n - 1) / 2) * w, s, w * 0.94,
                      color=colors[i], edgecolor="black", linewidth=1.5, label=labels[i], zorder=3)
        last = bars
    ax.set_xticks(x)
    ax.set_xticklabels(categories)
    ax.set_ylabel(ylabel)
    ax.set_axisbelow(True)
    if annotate:
        annotate_bars(ax, last, fontsize=plt.rcParams["font.size"] - 5)
    return last


def annotate_bars(ax, bars, fmt="{:.2f}", fontsize=10, padding=3):
    for b in bars:
        h = b.get_height()
        if not np.isfinite(h) or h == 0:
            continue
        ax.annotate(fmt.format(h), (b.get_x() + b.get_width() / 2, h),
                    xytext=(0, padding), textcoords="offset points",
                    ha="center", va="bottom", fontsize=fontsize)


def make_trend(ax, x, y_series, labels, colors=None, ylabel=None, xlabel=None,
               show_shadow=False, marker_cycle=("o", "s", "^", "D", "v", "*"), lw=2.5):
    x = np.asarray(x, dtype=float)
    n = len(y_series)
    colors = colors or DEFAULT_COLORS[:n]
    for i, y in enumerate(y_series):
        y = np.asarray(y, dtype=float)
        if len(y) != len(x):
            raise ValueError("each series must have same length as x")
        m = marker_cycle[i % len(marker_cycle)]
        big = (i == n - 1)
        ax.plot(x, y, "-", marker=m, color=colors[i],
                linewidth=lw + (0.8 if big else 0), markersize=9 if big else 7,
                markeredgecolor="black", markeredgewidth=0.8,
                label=labels[i], zorder=5 if big else 3)
    if ylabel:
        ax.set_ylabel(ylabel)
    if xlabel:
        ax.set_xlabel(xlabel)
    ax.set_axisbelow(True)


def add_axis_arrows(ax, lw=None, color=None, size=18):
    """在 x / y 轴末端画箭头（轴线延伸 + 箭头帽）"""
    lw = lw if lw is not None else plt.rcParams['axes.linewidth']
    color = color or plt.rcParams['axes.edgecolor']
    ax.annotate('', xy=(1.055, 0), xytext=(0.90, 0), xycoords='axes fraction',
                arrowprops=dict(arrowstyle='-|>', color=color, lw=lw,
                                mutation_scale=size, shrinkA=0, shrinkB=0),
                annotation_clip=False, zorder=10)
    ax.annotate('', xy=(0, 1.055), xytext=(0, 0.90), xycoords='axes fraction',
                arrowprops=dict(arrowstyle='-|>', color=color, lw=lw,
                                mutation_scale=size, shrinkA=0, shrinkB=0),
                annotation_clip=False, zorder=10)
