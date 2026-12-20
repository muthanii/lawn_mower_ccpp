"""Method flowchart for preprint v3 (Fig. 1), two columns, 174 mm wide.

The shaded box is the step that Xie et al. (2024) do not have: the exact choice of
the variant (sweep angle and entry corner) of every cell for a given order.
Run: python3 paper/scripts/flowchart.py  ->  paper/figures/method-flowchart.pdf
"""
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Polygon  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / 'figures'
plt.rcParams.update({'font.family': 'Liberation Sans', 'font.size': 8, 'pdf.fonttype': 42})
MM = 1 / 25.4
W, H = 66, 10
L, R = 37, 130


def box(ax, x, y, text, kind='rect', shade=False):
    style = dict(fc='0.85' if shade else 'white', ec='black', lw=1.4 if shade else 0.8)
    if kind == 'term':
        p = FancyBboxPatch((x - W / 2, y - H / 2), W, H,
                           boxstyle='round,pad=0,rounding_size=4.5', **style)
    elif kind == 'dec':
        p = Polygon([(x - W / 2 - 4, y), (x, y + H / 2 + 3), (x + W / 2 + 4, y),
                     (x, y - H / 2 - 3)], closed=True, **style)
    else:
        p = FancyBboxPatch((x - W / 2, y - H / 2), W, H, boxstyle='square,pad=0', **style)
    ax.add_patch(p)
    ax.text(x, y, text, ha='center', va='center', linespacing=1.15)


def arrow(ax, pts):
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], 'k', lw=0.8)
    ax.annotate('', xy=pts[-1], xytext=pts[-2],
                arrowprops=dict(arrowstyle='-|>', lw=0.8, color='k', mutation_scale=8,
                                shrinkA=0, shrinkB=0))


def main():
    fig, ax = plt.subplots(figsize=(174 * MM, 122 * MM))
    ax.set_xlim(0, 174)
    ax.set_ylim(28, 152)
    ax.axis('off')
    ys = [140, 124, 108, 92, 76, 60, 44]
    left = [('Lawn polygon, obstacles,\nrobot model, start pose', 'term'),
            ('Erode lawn by half the cutting\nwidth (free area)', 'rect'),
            ('Choose sweep direction\n(fewest lanes)', 'rect'),
            ('Boustrophedon cell\ndecomposition', 'rect'),
            ('Lanes of each cell: 4 sweep angles\n\u00d7 4 entry corners = 16 variants', 'rect'),
            ('A* transitions between all\ncell variants (shared table)', 'rect'),
            ('Skid-steer energy of every lane,\nturn and transition', 'rect')]
    for (text, kind), y in zip(left, ys):
        box(ax, L, y, text, kind)
    for a, b in zip(ys, ys[1:]):
        arrow(ax, [(L, a - H / 2), (L, b + H / 2)])
    right = [(140, 'Initial population\n(random cell orders)', 'rect', False),
             (124, 'For each order: best variant of\nevery cell by dynamic programming', 'rect', True),
             (108, 'Fitness = battery energy\nof the whole path', 'rect', False),
             (92, 'Tournament selection, order\ncrossover, inversion mutation, elites', 'rect', False),
             (74, 'Evaluation budget\nreached?', 'dec', False),
             (56, 'Order and variants\nof the best plan', 'rect', False),
             (40, 'Assemble path, add trimmed\ncontour passes', 'term', False)]
    for y, text, kind, shade in right:
        box(ax, R, y, text, kind, shade)
    arrow(ax, [(L, 44 - H / 2), (L, 32), (83, 32), (83, 149), (R, 149), (R, 140 + H / 2)])
    for a, b in [(140, 124), (124, 108), (108, 92)]:
        arrow(ax, [(R, a - H / 2), (R, b + H / 2)])
    arrow(ax, [(R, 92 - H / 2), (R, 74 + H / 2 + 3)])
    arrow(ax, [(R, 74 - H / 2 - 3), (R, 56 + H / 2)])
    ax.text(R + 2, 64, 'Yes', va='center')
    arrow(ax, [(R, 56 - H / 2), (R, 40 + H / 2)])
    arrow(ax, [(R + W / 2 + 4, 74), (R + W / 2 + 9, 74), (R + W / 2 + 9, 124), (R + W / 2, 124)])
    ax.text(R + W / 2 + 10.5, 99, 'No', va='center', rotation=90)
    OUT.mkdir(exist_ok=True)
    fig.savefig(OUT / 'method-flowchart.pdf', bbox_inches='tight', pad_inches=0.02)


if __name__ == '__main__':
    main()
