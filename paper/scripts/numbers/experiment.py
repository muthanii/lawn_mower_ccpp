"""Numbers of the paper that come from the experiment CSV.

Run through osaudit, which records the provenance:

    osaudit run --input paper/data/ordering-pioneer3at-direction.csv \
        -o paper/results/experiment.json -- uv run --with-requirements \
        paper/scripts/numbers/requirements.txt python paper/scripts/numbers/experiment.py \
        paper/data/ordering-pioneer3at-direction.csv

Prints one JSON object on stdout. Percentages are fractions, so that a printed
"10.3\\%" matches 0.103. Savings are positive fractions of the baseline.
"""

import json
import os
import statistics
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'src', 'lawn_mower_planning'))

from lawn_mower_planning import analysis  # noqa: E402

OURS = analysis.FULL                      # energy_direction_ga
SAME = analysis.SAME_DIRECTION            # xie2024_direction
XIE = 'xie2024'
METRICS = ('energy', 'energy_per_area', 'length', 'turns', 'connection_length', 'coverage',
           'overlap', 'seconds')


def saving(rows, a, b, metric='energy'):
    """Mean over the lawns of the paired relative difference of a to b, with its test."""
    test = analysis.across_lawns(rows, a, b, metric)
    per = {lawn: float(statistics.mean(analysis.relative_differences(rows, a, b, metric, lawn)))
           for lawn in analysis.lawns(rows)}
    return {
        'diff': test.mean_diff / 100,          # signed fraction
        'saving': -test.mean_diff / 100,       # positive when a is lower
        'p': test.p,
        'r': test.r,
        'least_saving': -max(per.values()) / 100,
        'most_saving': -min(per.values()) / 100,
        'lawns_where_higher': sum(1 for v in per.values() if v > 0),
        'per_lawn': {k: v / 100 for k, v in per.items()},
    }


def mean_over_runs(rows, method, metric):
    return statistics.mean(float(r[metric]) for r in rows if r['method'] == method)


def seed0(rows, lawn, method):
    r = next(r for r in rows if r['map'] == lawn and r['method'] == method and r['seed'] == '0')
    return {'energy_kj': float(r['energy']) / 1000, 'turns': int(float(r['turns'])),
            'connection_m': float(r['connection_length'])}


def main(path):
    rows = analysis.load(path)
    lawns = analysis.lawns(rows)

    ours_sd = {lawn: analysis.mean_sd(rows, lawn, OURS, 'energy')[1] / 1000 for lawn in lawns}
    others = [v for k, v in ours_sd.items() if k != max(ours_sd, key=ours_sd.get)]
    pso = saving(rows, 'energy_pso', 'energy_ga')

    out = {
        'lawns': len(lawns),
        'seeds': len({r['seed'] for r in rows if r['method'] == OURS}),
        'last_seed': max(int(r['seed']) for r in rows if r['method'] == OURS),
        'runs_per_method': sum(1 for r in rows if r['method'] == OURS),
        'ours_vs_xie': {m: saving(rows, OURS, XIE, m) for m in METRICS},
        'ours_vs_same_direction': {m: saving(rows, OURS, SAME, m) for m in METRICS},
        'direction_only': saving(rows, SAME, XIE),
        'order_only_default_direction': saving(rows, 'energy_ga', XIE),
        'length_turns_vs_xie': saving(rows, 'xie_length_turns', XIE),
        'pso_vs_ga': {'mean_excess': -pso['saving'], 'max_excess': -pso['least_saving']},
        'means': {m: {'ours': mean_over_runs(rows, OURS, m), 'xie': mean_over_runs(rows, XIE, m)}
                  for m in METRICS},
        'coverage_points_lost': (mean_over_runs(rows, XIE, 'coverage')
                                 - mean_over_runs(rows, OURS, 'coverage')),
        'ours_sd_kj': {'largest': max(ours_sd.values()), 'largest_lawn': max(ours_sd, key=ours_sd.get),
                       'largest_of_others': max(others)},
        'direction_evaluations': sorted({int(r['direction_evaluations']) for r in rows
                                         if r['method'] == OURS}),
        'lawns_with_lanes_along_x': len({r['map'] for r in rows
                                         if r['method'] == OURS and float(r['lane_angle']) == 0.0}),
        'example_three_beds_seed0': {m: seed0(rows, 'three_beds', m) for m in (XIE, SAME, OURS)},
    }
    out['planning_time_ratio'] = out['means']['seconds']['ours'] / out['means']['seconds']['xie']
    json.dump(out, sys.stdout, indent=1, sort_keys=True)
    print()


if __name__ == '__main__':
    main(sys.argv[1])
