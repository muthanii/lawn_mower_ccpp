"""Generator of paper/data/terrain-pioneer3at.csv (kept for provenance; v3 did not rerun it).

Nine terrains (rolling resistance 0.037/0.08/0.15 x lateral friction 0.3/0.45/0.7)
on the ten shared lawns at the fewest-lanes direction, seed 0, budget 5000.
Plans e0..e8 minimise the energy of one terrain; LTw minimise length + w * turns,
all with exact variants.  Run: python3 terrain_sweep.py pioneer3at OUT.csv
"""
import csv
import dataclasses
import itertools
import math
import sys
from concurrent.futures import ProcessPoolExecutor

from lawn_mower_planning.direction import candidate_lane_angles
from lawn_mower_planning.energy_order import EnergyGaParams, energy_ga_order
from lawn_mower_planning.lanes import lane_segments
from lawn_mower_planning.maps import shared_lawns
from lawn_mower_planning.path_cost import PathCost
from lawn_mower_planning.problem import build_problem
from lawn_mower_robot.robot_config import load_robot_config, resolve_robot_config

ROBOT = sys.argv[1] if len(sys.argv) > 1 else 'pioneer3at'
W = 0.5
ANGLES = tuple(math.radians(a) for a in (0, 45, 90, 135))
BUDGET = 5000
base = PathCost.from_config(load_robot_config(resolve_robot_config(ROBOT)))
TERRAINS = list(itertools.product((0.037, 0.08, 0.15), (0.3, 0.45, 0.7)))
MODELS = [dataclasses.replace(base.energy_model, rolling_resistance=r, lateral_friction=l)
          for r, l in TERRAINS]
NAMES = [f'e{i}' for i in range(len(TERRAINS))]


class Multi:
    metrics = ('length', 'turns', 'energy', *NAMES)

    def __call__(self, pts, h0=None, h1=None):
        lengths, turns = base.segments(pts, h0, h1)
        out = {'length': sum(lengths), 'turns': float(len(turns))}
        for n, m in zip(NAMES, MODELS):
            out[n] = (sum(m.straight(d, base.speed).electrical for d in lengths)
                      + sum(m.turn(a, base.turn_rate).electrical for a in turns))
        out['energy'] = out['e4']
        return out


def minlanes_problem(area, start):
    best = None
    for ang in candidate_lane_angles(area):
        try:
            pr = build_problem(area, W, Multi(), None, ang, start, ANGLES)
        except ValueError:
            continue
        lanes = sum(len(lane_segments(c, W)) for c in pr.cells)
        if best is None or lanes < best[0]:
            best = (lanes, pr)
    return best[1]


def job(name):
    lawn = next(l for l in shared_lawns() if l.name == name)
    t = minlanes_problem(lawn.area, lawn.start).table
    plans = {n: energy_ga_order(t, EnergyGaParams(evaluations=BUDGET, weights=((n, 1.0),)), 0).plan
             for n in NAMES}
    for wt in (0.5, 1.0, 2.0, 4.0, 8.0):
        params = EnergyGaParams(evaluations=BUDGET, weights=(('length', 1.0), ('turns', wt)))
        plans[f'LT{wt:g}'] = energy_ga_order(t, params, 0).plan
    rows = []
    for pname, p in plans.items():
        tot = t.totals(p.order, p.variants)
        rows.append(dict(map=name, plan=pname, **{n: tot[n] for n in NAMES},
                         length=tot['length'], turns=tot['turns']))
    return rows


if __name__ == '__main__':
    rows = []
    with ProcessPoolExecutor(4) as ex:
        for res in ex.map(job, [l.name for l in shared_lawns()]):
            rows += res
    with open(sys.argv[2], 'w', newline='') as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
