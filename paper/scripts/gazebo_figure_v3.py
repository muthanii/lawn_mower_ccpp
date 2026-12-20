"""Compose Fig. (Gazebo) of the v3 paper from two Gazebo GUI screenshots.

The screenshots were taken with docs/tools/screenshots.sh while the ROS 2
simulation ran the energy_ga plan of two_beds (seed 0, lanes only):
    camera 10 -6.5 10 0 0.8 1.5708  -> two_beds_overview.png
    follow 2.5 1.8 0                -> two_beds_follow.png

    python3 paper/scripts/gazebo_figure_v3.py
"""
import os
import subprocess
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.image as mi
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
SHOTS = os.path.join(HERE, '..', 'data', 'gazebo-v3', 'screenshots')
OUT = os.path.join(HERE, '..', 'figures', 'v3-gazebo')
# Crops (width x height + x + y) that keep the lawn and drop the GUI controls.
CROPS = {'two_beds_overview.png': '660x240+75+375', 'two_beds_follow.png': '660x420+0+330'}


def crop(name, tmp):
    out = os.path.join(tmp, name)
    subprocess.run(['convert', os.path.join(SHOTS, name), '-crop', CROPS[name], '+repage', out],
                   check=True)
    return mi.imread(out)


def main():
    plt.rcParams.update({'font.family': 'sans-serif', 'font.size': 8})
    with tempfile.TemporaryDirectory() as tmp:
        a = crop('two_beds_overview.png', tmp)
        b = crop('two_beds_follow.png', tmp)
    w = 84 / 25.4
    ha = a.shape[0] / a.shape[1] * w
    hb = b.shape[0] / b.shape[1] * w
    fig = plt.figure(figsize=(w, ha + hb + 0.05))
    top = fig.add_axes([0, hb / (ha + hb) + 0.01, 1, ha / (ha + hb) - 0.01])
    bottom = fig.add_axes([0, 0, 1, hb / (ha + hb) - 0.01])
    for ax, img, label in [(top, a, '(a)'), (bottom, b, '(b)')]:
        ax.imshow(img)
        ax.axis('off')
        ax.text(0.01, 0.97, label, transform=ax.transAxes, va='top', ha='left', fontweight='bold',
                bbox=dict(facecolor='white', edgecolor='none', pad=1.5))
    fig.savefig(OUT + '.png', dpi=300)
    fig.savefig(OUT + '.pdf', dpi=300)


if __name__ == '__main__':
    main()
