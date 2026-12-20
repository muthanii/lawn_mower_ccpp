"""Figures of the v3 paper (Intelligent Service Robotics format).

Sans-serif text of 8 pt, widths of 84 mm (one column) or 174 mm (two
columns), no titles in the artwork. Reads the v3 result CSV files.

    python3 figures_v3.py [--csv ...] [--contour ...] [--preview]
"""

import argparse
import csv
import math
import os
import statistics
import sys
from types import SimpleNamespace

import numpy as np
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'numbers'))
import style  # noqa: E402
from style import BLUE, INK, INK_2, ORANGE, AQUA, YELLOW, GRID  # noqa: E402
import make_figures as mf  # noqa: E402
from contour_v3 import exact_angle, lawns_by_name, swath  # noqa: E402

from lawn_mower_planning.contour import trimmed_ring_passes  # noqa: E402
from lawn_mower_planning.maps import shared_lawns, xie_style_lawns  # noqa: E402
from lawn_mower_planning.problem import build_problem  # noqa: E402

MM = 1 / 25.4
TWO_COL = 174 * MM
ONE_COL = 84 * MM
FONT = 8
PAPER = os.path.dirname(HERE)
CSV = os.path.join(PAPER, 'data', 'ordering-pioneer3at-v3.csv')
CONTOUR = os.path.join(PAPER, 'data', 'ordering-pioneer3at-v3-contour.csv')
OURS, XIE_SAME, XIE, LT = 'energy_ga_minlanes', 'xie2024_minlanes', 'xie2024', \
    'length_turns_minlanes'
LABEL = {XIE: 'Xie et al.', XIE_SAME: 'Xie et al.,\nfewest lanes',
         LT: 'Length and turns,\nexact variants', OURS: 'Ours'}


def pretty(name):
    """Display name of a lawn: 'l_shape' -> 'L shape', 'xie_map1' -> 'Xie map 1'."""
    if name.startswith('xie_map'):
        return 'Xie map ' + name[len('xie_map'):]
    text = name.replace('_', ' ')
    return 'L shape' if text == 'l shape' else text


def setup():
    style.setup()
    plt.rcParams.update({
        'font.family': 'sans-serif',
        'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'],
        'mathtext.fontset': 'dejavusans',
        'font.size': FONT, 'axes.titlesize': FONT, 'axes.labelsize': FONT,
        'xtick.labelsize': FONT, 'ytick.labelsize': FONT, 'legend.fontsize': FONT,
    })


def save(fig, name, preview):
    out = os.path.join(PAPER, 'figures', name + '.pdf')
    fig.savefig(out, bbox_inches='tight', pad_inches=0.02)
    if preview:
        fig.savefig(os.path.join(preview, name + '.png'), bbox_inches='tight', dpi=150)
    plt.close(fig)
    print('wrote', out)


def read(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def problem_of(lawn, row):
    angles = tuple(math.radians(float(a)) for a in row['sweep_angles'].split())
    return build_problem(lawn.area, float(row['width']), mf.path_cost(), start=lawn.start,
                         lane_angle=exact_angle(lawn.area, row['lane_angle']),
                         sweep_angles=angles)


def frame(ax, area, pad):
    x0, y0, x1, y1 = area.bounds
    ax.set_xlim(x0 - pad, x1 + pad)
    ax.set_ylim(y0 - pad, y1 + pad)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)


def centre_span(ax, area, sx, sy):
    x0, y0, x1, y1 = area.bounds
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    ax.set_xlim(cx - sx / 2, cx + sx / 2)
    ax.set_ylim(cy - sy / 2, cy + sy / 2)


def bar(ax, area, length, below):
    x0, y0, _, _ = area.bounds
    ax.plot([x0, x0 + length], [y0 - below, y0 - below], color=INK, lw=1.0,
            clip_on=False, solid_capstyle='butt')
    ax.text(x0 + length + 0.15 * length, y0 - below, f'{length:g} m', ha='left',
            va='center', fontsize=FONT, clip_on=False)


def fig_lawns(rows, preview):
    """Base lawns (no rotation) and one layout of each Xie-style map, with the cells
    of the fewest-lanes direction."""
    pick = {r['map']: r for r in rows if r['method'] == OURS and r['seed'] == '0'}
    by_name = lawns_by_name()
    base = [lw.name + '_r0' for lw in shared_lawns()]
    xie = [lw.name for lw in xie_style_lawns(1)]
    fig = plt.figure(figsize=(TWO_COL, 4.6))
    grid = fig.add_gridspec(3, 5, height_ratios=(1, 1, 1.25), hspace=0.55, wspace=0.12)
    groups = [(base, [(i // 5, i % 5) for i in range(10)]),
              (xie, [(2, i) for i in range(4)])]
    letter = iter('abcdefghijklmnopqrstuvwxyz')
    for names, slots in groups:
        lawns = [by_name[n] for n in names]
        sx = max(lw.area.bounds[2] - lw.area.bounds[0] for lw in lawns) * 1.04
        sy = max(lw.area.bounds[3] - lw.area.bounds[1] for lw in lawns) * 1.04
        for k, (name, lawn, (i, j)) in enumerate(zip(names, lawns, slots)):
            ax = fig.add_subplot(grid[i, j])
            problem = problem_of(lawn, pick[name])
            mf.draw_lawn(ax, lawn.area)
            mf.draw_cells(ax, problem, labels=False)
            mf.draw_start(ax, lawn)
            frame(ax, lawn.area, 0)
            centre_span(ax, lawn.area, sx, sy)
            x0, y0, x1, y1 = lawn.area.bounds
            label = name[:-3] if name.endswith('_r0') else name.replace('_l0', '')
            size = f'{x1 - x0:.0f}$\\times${y1 - y0:.0f} m'
            ax.set_title(f'({next(letter)}) {pretty(label)}\n'
                         f'{len(problem.cells)} cells, {size}', pad=2)
            if k == 0:
                bar(ax, lawn.area, 10 if names is base else 20, 0.08 * sy)
    fig.legend(handles=[Patch(fc=style.LAWN, ec=style.LAWN_EDGE, lw=0.8,
                              label='Lawn margin outside the cells'),
                        Patch(fc='#cfe3f8', ec=BLUE, lw=0.6, label='Cell'),
                        Patch(fc=style.OBSTACLE, alpha=0.55, hatch='////', ec='none',
                              label='Obstacle'),
                        Line2D([], [], color=INK, marker=(3, 0, -90), ls='none', ms=5,
                               label='Robot start')],
               loc='lower center', ncol=4, bbox_to_anchor=(0.5, 0.0))
    fig.subplots_adjust(bottom=0.07)
    save(fig, 'v3-lawns', preview)


def draw_plan(ax, problem, plan, lw=0.5):
    prev = (None, None)
    spots = mf.label_spots([mf.to_world(problem, problem.cells[c]) for c in plan.order],
                           gap=3.6)
    for k, (c, a) in enumerate(zip(plan.order, plan.variants)):
        link = problem.links.get((*prev, c, a))
        if link:
            xy = mf.points_to_world(problem, link)
            ax.plot(xy[:, 0], xy[:, 1], color=ORANGE, lw=1.1, zorder=6,
                    ls=(0, (3, 1.2)), dash_capstyle='round')
        xy = mf.points_to_world(problem, problem.routes[c][a])
        ax.plot(xy[:, 0], xy[:, 1], color=BLUE, lw=lw, zorder=5)
        p = spots[k]
        ax.text(p.x, p.y, str(k + 1), ha='center', va='center', fontsize=FONT, color=INK,
                zorder=9, bbox=dict(boxstyle='circle,pad=0.12', fc='white', ec=INK_2, lw=0.5))
        prev = (c, a)


def fig_example(rows, preview, case='three_beds_r0', seed='0'):
    """The four plans on one lawn: nearest corner against exact variants."""
    lawn = lawns_by_name()[case]
    picks = [XIE, XIE_SAME, LT, OURS]
    fig, axes = plt.subplots(1, 4, figsize=(TWO_COL, 2.3))
    for k, (ax, method) in enumerate(zip(axes, picks)):
        row = next(r for r in rows if r['map'] == case and r['method'] == method
                   and r['seed'] == seed)
        problem = problem_of(lawn, row)
        order = tuple(int(c) for c in row['order'].split())
        variants = tuple(int(a) for a in row['variants'].split())
        plan = SimpleNamespace(order=order, variants=variants)
        lanes = problem.path(plan)
        check = mf.path_cost()(lanes, lawn.start[2] if lawn.start else None)
        assert abs(check['energy'] - float(row['energy'])) < 1e-6 * float(row['energy'])
        mf.draw_lawn(ax, lawn.area)
        mf.draw_cells(ax, problem, labels=False, fill='none')
        draw_plan(ax, problem, plan)
        mf.draw_start(ax, lawn)
        frame(ax, lawn.area, 0.6)
        name = LABEL[method] if '\n' in LABEL[method] else LABEL[method] + '\n'
        ax.set_title(f'({chr(97 + k)}) {name}\n'
                     f'{float(row["energy"]) / 1000:.2f} kJ, {float(row["turns"]):.0f} turns\n'
                     f'{float(row["connection_length"]):.1f} m of links', pad=3, fontsize=FONT)
    handles = [Line2D([], [], color=BLUE, lw=0.8, label='Lanes'),
               Line2D([], [], color=ORANGE, lw=1.2, ls=(0, (3, 1.2)),
                      label='Start link and transitions'),
               Patch(fc=style.OBSTACLE, alpha=0.55, hatch='////', ec='none',
                     label='Obstacle'),
               Patch(fc=style.LAWN, ec=style.LAWN_EDGE, lw=0.8, label='Lawn'),
               Line2D([], [], color=INK, marker='o', mfc='white', ls='none', ms=5,
                      label='Visiting order'),
               Line2D([], [], color=INK, marker=(3, 0, -90), ls='none', ms=5,
                      label='Robot start')]
    fig.subplots_adjust(wspace=0.06)
    mf.legend_below(fig, axes, handles, 2)
    save(fig, 'v3-example', preview)


def base_of(name):
    for suffix in ('_r0', '_r17', '_r35', '_r62', '_r90', '_r115', '_r148'):
        if name.endswith(suffix):
            return name[:-len(suffix)]
    if '_l' in name:
        return name.rsplit('_l', 1)[0]
    return name


def fig_energy(rows, preview, metric='hybrid_energy'):
    """Paired energy difference of ours against Xie et al. with the same cells, per
    base lawn (all rotations or layouts and seeds pooled)."""
    value = {(r['map'], r['method'], r['seed']): float(r[metric]) for r in rows}
    diffs = {}
    for (case, method, seed), v in value.items():
        if method != OURS:
            continue
        x = value.get((case, XIE_SAME, seed))
        if x is not None:
            diffs.setdefault(base_of(case), []).append(100 * (v / x - 1))
    names = sorted(diffs, key=lambda n: statistics.median(diffs[n]))
    fig, ax = plt.subplots(figsize=(ONE_COL, 0.2 * len(names) + 0.6))
    ax.axvline(0, color=INK_2, lw=0.6, zorder=1)
    ax.boxplot([diffs[n] for n in names], orientation='horizontal', widths=0.6, showfliers=True,
               flierprops=dict(marker='.', ms=2, mfc=INK_2, mec='none'),
               medianprops=dict(color=BLUE, lw=1.2),
               boxprops=dict(color=INK_2, lw=0.6), whiskerprops=dict(color=INK_2, lw=0.6),
               capprops=dict(color=INK_2, lw=0.6))
    ax.set_yticks(range(1, len(names) + 1))
    ax.set_yticklabels([pretty(n) for n in names])
    ax.set_xlabel('Energy difference, ours against Xie et al.\nwith fewest lanes (%)')
    ax.grid(axis='x', color=GRID, lw=0.5)
    save(fig, 'v3-energy', preview)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--csv', default=CSV)
    ap.add_argument('--contour', default=CONTOUR)
    ap.add_argument('--preview')
    ap.add_argument('--only', nargs='*')
    a = ap.parse_args(argv)
    setup()
    rows = read(a.csv)
    want = set(a.only or ['lawns', 'example', 'energy'])
    if 'lawns' in want:
        fig_lawns(rows, a.preview)
    if 'example' in want:
        fig_example(rows, a.preview)
    if 'energy' in want:
        fig_energy(read(a.contour), a.preview)


if __name__ == '__main__':
    main()
