"""Numbers of the paper that need the planner to run: the share of the plan
energy spent in turns, the direction scores of the garden lawn, the
convergence of the searches, and the tuning results.

Run through osaudit, which records the provenance (it takes a few minutes):

    osaudit run --input paper/data/ordering-pioneer3at-direction.csv \
        -o paper/results/planner.json -- uv run --no-project --with-requirements \
        paper/scripts/numbers/requirements.txt python paper/scripts/numbers/planner.py \
        paper/data/ordering-pioneer3at-direction.csv

Prints one JSON object on stdout. Shares are fractions.
"""

import csv
import json
import math
import os
import statistics
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
for package in ('lawn_mower_planning', 'lawn_mower_robot'):
    sys.path.insert(0, os.path.join(ROOT, 'src', package))

from lawn_mower_planning import tuning  # noqa: E402
from lawn_mower_planning.direction import choose_direction  # noqa: E402
from lawn_mower_planning.energy_order import (EnergyGaParams, EnergyPsoParams,  # noqa: E402
                                              energy_ga_order, energy_pso_order)
from lawn_mower_planning.experiment import SWEEP_ANGLES_DEG  # noqa: E402
from lawn_mower_planning.maps import DEFAULT_WIDTH, lawn_by_name, shared_lawns  # noqa: E402
from lawn_mower_planning.path_cost import PathCost  # noqa: E402
from lawn_mower_planning.problem import build_problem  # noqa: E402
from lawn_mower_planning.transitions import Plan  # noqa: E402
from lawn_mower_robot.robot_config import load_robot_config, resolve_robot_config  # noqa: E402

SWEEP = tuple(math.radians(a) for a in SWEEP_ANGLES_DEG)
COST = PathCost.from_config(load_robot_config(resolve_robot_config('pioneer3at')))
SEEDS = 10
BUDGET = 20000
_problems = {}


def problem(name, lane_angle_deg=90.0):
    key = (name, round(lane_angle_deg, 3))
    if key not in _problems:
        lawn = lawn_by_name(name)
        _problems[key] = build_problem(lawn.area, DEFAULT_WIDTH, COST, None,
                                       math.radians(lane_angle_deg), lawn.start, SWEEP)
    return _problems[key]


def turn_share(rows):
    """Share of the plan energy spent in turns, seed 0, per method and lawn."""
    m = COST.energy_model
    out = {}
    for method in ('xie2024', 'energy_direction_ga'):
        shares = []
        for lawn in shared_lawns():
            row = next(r for r in rows if r['map'] == lawn.name and r['method'] == method
                       and r['seed'] == '0')
            p = problem(lawn.name, float(row['lane_angle']))
            order = tuple(int(c) for c in row['order'].split())
            variants = tuple(int(a) for a in row['variants'].split())
            plan = Plan(order, variants, float(row['cost']), p.table.totals(order, variants))
            lengths, turns = COST.segments(p.path(plan))
            es = sum(m.straight(d, COST.speed).electrical for d in lengths)
            et = sum(m.turn(a, COST.turn_rate).electrical for a in turns)
            shares.append(et / (es + et))
        out[method] = {'min': min(shares), 'max': max(shares), 'mean': statistics.mean(shares)}
    out['all'] = {'min': min(v['min'] for v in out.values()),
                  'max': max(v['max'] for v in out.values())}
    return out


def garden_direction():
    lawn = lawn_by_name('garden')
    choice = choose_direction(lawn.area, DEFAULT_WIDTH, COST, lawn.start, SWEEP,
                              default=problem('garden'))
    scores = {round(math.degrees(a), 6): e for a, e in choice.scores if math.isfinite(e)}
    return {'chosen_deg': math.degrees(choice.lane_angle),
            'chosen_kj': scores[round(math.degrees(choice.lane_angle), 6)] / 1000,
            'default_kj': scores[90.0] / 1000,
            'candidates': len(choice.scores)}


def convergence(rows):
    """Runs that reach the exact optimum, and the median evaluations to reach it."""
    optimum = {r['map']: float(r['energy']) for r in rows if r['method'] == 'energy_optimal'}
    out = {}
    for label, run, params in (('ga', energy_ga_order, EnergyGaParams(evaluations=BUDGET)),
                               ('pso', energy_pso_order, EnergyPsoParams(evaluations=BUDGET))):
        hits, medians = 0, {}
        for name in optimum:
            reached = []
            for seed in range(SEEDS):
                hist = run(problem(name).table, params, seed).history
                at = [ev for ev, cost in hist if cost / optimum[name] - 1 < 1e-9]
                if at:
                    reached.append(at[0])
            hits += len(reached)
            if reached:
                medians[name] = float(np.median(reached))
        out[label] = {'runs': SEEDS * len(optimum), 'hits': hits,
                      'median_min_rounded': round(min(medians.values())),
                      'median_max_rounded': round(max(medians.values())),
                      'median_evaluations': medians,
                      'median_min': min(medians.values()), 'median_max': max(medians.values())}
    out['lawns'] = len(optimum)
    return out


def tuning_results():
    """Runs at the optimum of the chosen setting of each method, of the runs per setting."""
    rows, best = tuning.tune(tuning.tuning_cases(COST), log=lambda *a: None)
    out = {}
    for method, setting in best.items():
        k = tuning.GRIDS[method].index(setting)
        runs = [r for r in rows if r['method'] == method and r['setting'] == k]
        out[method] = {'setting': setting, 'hits': int(sum(r['gap'] <= tuning.TOLERANCE for r in runs)),
                       'runs': len(runs)}
    return out


def main(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    out = {'turn_share': turn_share(rows), 'garden_direction': garden_direction(),
           'convergence': convergence(rows), 'tuning': tuning_results()}
    json.dump(out, sys.stdout, indent=1, sort_keys=True, default=str)
    print()


if __name__ == '__main__':
    main(sys.argv[1])
