"""Numbers of the paper that come from the code and the configs: the robot
parameters, the energy model, the settings of every method, the tracker, the
electronics and the test lawns.

Run through osaudit, which records the provenance:

    osaudit run --input src/lawn_mower_robot/config/robot/pioneer3at.yaml \
        --input src/lawn_mower_robot/config/robot/faculty_robot.yaml \
        --input src/lawn_mower_electronics/config/faculty_robot.yaml \
        -o paper/results/model.json -- uv run --no-project --with-requirements \
        paper/scripts/numbers/requirements.txt python paper/scripts/numbers/model.py

Prints one JSON object on stdout.
"""

import dataclasses
import json
import math
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
for package in ('lawn_mower_planning', 'lawn_mower_robot', 'lawn_mower_navigation'):
    sys.path.insert(0, os.path.join(ROOT, 'src', package))

from lawn_mower_navigation import plan, tracker  # noqa: E402
from lawn_mower_planning import direction, energy_order, experiment, maps, tuning  # noqa: E402
from lawn_mower_planning.path_cost import PathCost  # noqa: E402
from lawn_mower_planning.problem import build_problem  # noqa: E402
from lawn_mower_planning.xie_ga_aco import XieGaAcoParams  # noqa: E402
from lawn_mower_robot.robot_config import load_robot_config, resolve_robot_config  # noqa: E402

CONFIG = os.path.join(ROOT, 'src', 'lawn_mower_robot', 'config', 'robot')
ELECTRONICS = os.path.join(ROOT, 'src', 'lawn_mower_electronics', 'config', 'faculty_robot.yaml')


def raw_values(path):
    """{section: {name: value}} of a robot config, read as data (TODO values stay strings)."""
    with open(path) as f:
        params = yaml.safe_load(f)['parameters']
    return {s: {k: v.get('value') if isinstance(v, dict) else v for k, v in p.items()}
            for s, p in params.items()}


def energy_model():
    cost = PathCost.from_config(load_robot_config(resolve_robot_config('pioneer3at')))
    m = cost.energy_model
    straight = lambda d: m.straight(d, cost.speed).electrical  # noqa: E731
    per_metre = (straight(20) - straight(10)) / 10
    turn90 = m.turn(math.pi / 2, cost.turn_rate).electrical
    return cost, {
        'straight_j_per_m': per_metre,
        'straight_start_j': straight(10) - 10 * per_metre,
        'turn90_j': turn90,
        'turn90_in_metres': turn90 / per_metre,
    }


def lawns(cost):
    out = {}
    for lawn in maps.shared_lawns():
        problem = build_problem(lawn.area, maps.DEFAULT_WIDTH, cost, start=lawn.start,
                                sweep_angles=tuple(math.radians(a) for a in experiment.SWEEP_ANGLES_DEG))
        out[lawn.name] = {'cells': len(problem.cells), 'area_m2': round(lawn.area.area)}  # as printed
    return out


def main():
    cost, energy = energy_model()
    lawn_table = lawns(cost)
    xie = XieGaAcoParams()
    angles = experiment.SWEEP_ANGLES_DEG
    corners = 4
    electronics = yaml.safe_load(open(ELECTRONICS))
    faculty = raw_values(os.path.join(CONFIG, 'faculty_robot.yaml'))
    blade_current = faculty['mower']['blade_power'] / faculty['motor']['rated_voltage']
    tenfold = math.factorial(10)
    variants = len(angles) * corners

    out = {
        'pioneer3at': raw_values(os.path.join(CONFIG, 'pioneer3at.yaml')),
        'faculty': faculty,
        'faculty_blade_current_a': blade_current,
        'energy': energy,
        'width_m': maps.DEFAULT_WIDTH,
        'clearance_m': maps.DEFAULT_WIDTH / 2,
        'sweep_angles_deg': list(angles),
        'corners': corners,
        'variants': variants,
        'orders_10_cells': tenfold,
        'orders_7_cells': math.factorial(7),
        'pioneer3at_footprint_mm': [round(1000 * v) for v in (
            raw_values(os.path.join(CONFIG, 'pioneer3at.yaml'))['geometry']['body_length'],
            raw_values(os.path.join(CONFIG, 'pioneer3at.yaml'))['geometry']['body_width'])],
        'faculty_length_mm': round(1000 * faculty['geometry']['body_length']),
        'variant_assignments_10_cells': variants ** 10,
        'budget': experiment.Settings().budget,
        'directions': direction.CANDIDATE_LIMIT,
        'screen_evaluations': direction.SCREEN_EVALUATIONS,
        'ga': dataclasses.asdict(energy_order.EnergyGaParams()),
        'ga_unique_tries': energy_order.UNIQUE_TRIES,
        'pso': dataclasses.asdict(energy_order.EnergyPsoParams()),
        'xie': dataclasses.asdict(xie),
        'brute_force_cells': experiment.BRUTE_FORCE_CELLS,
        'lawn_count': len(lawn_table),
        'lawns': lawn_table,
        'cells_range': [min(v['cells'] for v in lawn_table.values()),
                        max(v['cells'] for v in lawn_table.values())],
        'random_lawn_cell_range': list(maps.CELL_RANGE),
        'tuning': {'size_m': list(tuning.TUNING_SIZE), 'obstacles': list(tuning.TUNING_OBSTACLES),
                   'budgets': list(tuning.BUDGETS), 'seeds': len(tuning.RUN_SEEDS),
                   'settings': tuning.GRID_SIZE, 'lawns': len(tuning.TUNING_SEEDS),
                   'runs_per_setting': len(tuning.TUNING_SEEDS) * len(tuning.BUDGETS)
                   * len(tuning.RUN_SEEDS)},
        'fuzzy': {'cross_track_m': list(tracker.CROSS_TRACK_CENTRES),
                  'heading_rad': list(tracker.HEADING_CENTRES),
                  'steer_levels': list(tracker.STEER_LEVELS),
                  'rules': len(tracker.CROSS_TRACK_CENTRES) * len(tracker.HEADING_CENTRES)},
        'yaw_gain': {k: getattr(tracker.YawGain(), k) for k in ('time_constant', 'min_rate', 'limits')},
        'tracker_capture_m': next(f.default for f in dataclasses.fields(tracker.TrackerParams)
                                  if f.name == 'capture_distance'),
        'blade_off_move_m': plan.DEFAULT_BLADE_OFF_MOVE,
        'electronics': {'channels': electronics['rc']['channels'],
                        'command_timeout_s': electronics['controller']['command_timeout']},
        'min_p_ten_seeds': 2 / 2 ** 10,
        'min_p_holm_ten_lawns': 10 * 2 / 2 ** 10,
    }
    json.dump(out, sys.stdout, indent=1, sort_keys=True, default=str)
    print()


if __name__ == '__main__':
    main()
