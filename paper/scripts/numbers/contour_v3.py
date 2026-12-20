"""Add the same contour passes to every saved plan of the v3 experiment.

The experiment (lawn_mower_planning.experiment) plans boustrophedon lanes only,
which leaves an unmowed band along the lawn edge and round each obstacle. This script
adds one ring along the lawn edge and one round each obstacle
(lawn_mower_planning.contour.trimmed_ring_passes), kept only on the stretches
where the lanes left grass uncut, and links them through the roadmap. They come after the lanes
and are not part of any method's objective, so they do not change the search:
this script rebuilds each row's plan from its saved order and variants, appends
the passes from where the lanes end, and adds columns with the totals.

    python3 paper/scripts/numbers/contour_v3.py paper/data/ordering-pioneer3at-v3.csv \
        --out paper/data/ordering-pioneer3at-v3-contour.csv

New columns: contour_length, contour_turns, contour_energy (of the passes and
their links alone), contour_mow_length, contour_mow_energy (the mowing stretches),
contour_off_energy (straight driving with the blade off), contour_turn_energy
(turns of the passes and their links), lane_straight_energy and
lane_turn_energy (the same split for the lanes), contour_links (length driven
with the blade off: the moves
to and between passes and the covered stretches of a ring) and
hybrid_length, hybrid_turns, hybrid_energy, hybrid_connection_length,
hybrid_coverage, hybrid_overlap, hybrid_energy_per_area (lanes plus passes).
Coverage and overlap count the lanes and their transitions (blade on, as in the
experiment) and the mowing stretches of the ring passes; the links to the
passes and the covered stretches of a ring are driven with the blade off.
Length, turns, energy and connection length count everything driven.
"""

import argparse
import csv
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace

from shapely.geometry import LineString
from shapely.ops import unary_union

from lawn_mower_planning.contour import trimmed_ring_passes
from lawn_mower_planning.direction import candidate_lane_angles
from lawn_mower_planning.footprint import heading
from lawn_mower_planning.maps import rotated_lawns, shared_lawns, xie_style_lawns
from lawn_mower_planning.path_cost import (MIN_SEGMENT, TURN_TOLERANCE, PathCost,
                                           heading_change)
from lawn_mower_planning.path_cost import heading as segment_heading
from lawn_mower_planning.problem import build_problem
from lawn_mower_planning.roadmap import Roadmap
from lawn_mower_robot.robot_config import load_robot_config, resolve_robot_config

ROTATIONS = (0, 17, 35, 62, 90, 115, 148)
NEW = ('contour_length', 'contour_turns', 'contour_energy', 'contour_links',
       'contour_mow_length', 'contour_mow_energy', 'contour_off_energy', 'contour_turn_energy',
       'lane_straight_energy', 'lane_turn_energy', 'hybrid_length',
       'hybrid_turns', 'hybrid_energy', 'hybrid_connection_length', 'hybrid_coverage', 'hybrid_overlap', 'hybrid_energy_per_area')
CHECK = 1e-6     # relative difference allowed between a rebuilt plan and its row
XIE_LAYOUTS = 5  # random obstacle layouts per Xie map, as in the experiment run


def exact_angle(area, degrees):
    """The candidate heading [rad] the experiment used, from its rounded degrees.

    The CSV rounds the heading to 0.001 deg; rebuilding from that rounded value
    can move a cell boundary, so take the candidate it was rounded from."""
    want = float(degrees)
    for angle in candidate_lane_angles(area, limit=len(area.exterior.coords) + sum(
            len(r.coords) for r in area.interiors) + 1):
        if abs(round(math.degrees(angle), 3) - want) < 1e-9:
            return angle
    raise ValueError(f'no candidate heading rounds to {degrees} deg')


def lawns_by_name():
    lawns = rotated_lawns(shared_lawns(), ROTATIONS) + xie_style_lawns(XIE_LAYOUTS)
    return {lawn.name: lawn for lawn in lawns}


_ROADMAPS = {}


def roadmap(free):
    key = free.wkb
    if key not in _ROADMAPS:
        _ROADMAPS[key] = Roadmap(free)
    return _ROADMAPS[key]


def swath(points, width):
    return unary_union([LineString([p, q]).buffer(width / 2, cap_style='flat')
                        for p, q in zip(points, points[1:]) if p != q])


def drive(pieces, start, roadmap):
    """Visit the ring passes nearest first from `start` (an open pass from either end).

    Returns the driven points, the blade flag of each segment and the length
    of the roadmap links between passes. A pass that cannot be reached is left out.
    """
    todo = list(pieces)
    here = tuple(start)
    points, blade, links = [here], [], 0.0
    while todo:
        options = []
        for k, (route, on) in enumerate(todo):
            options.append((math.dist(here, route[0]), k, route, on))
            options.append((math.dist(here, route[-1]), k, route[::-1], on[::-1]))
        options.sort(key=lambda o: o[0])
        for _, k, route, on in options:
            link = roadmap.path(here, route[0])
            if link is not None:
                link = list(link)
                links += LineString(link).length if len(link) > 1 else 0.0
                points += link[1:]
                blade += [False] * (len(link) - 1)
                points += route[1:]
                blade += list(on)
                here = tuple(route[-1])
                todo.pop(k)
                break
        else:
            break
    return (points if len(points) > 1 else []), blade, links


def straight_runs(points, blade):
    """The driven segments merged into the straight runs the robot does not stop on.

    The robot stops only where it turns (a heading change above TURN_TOLERANCE,
    the rule PathCost counts turns by), so a straight that the ring sampling cut
    into short pieces is one run and pays one start from rest. Returns one list
    of (length, blade) per run.
    """
    runs, last = [], None
    for p, q, on in zip(points, points[1:], blade):
        d = math.dist(p, q)
        if d <= MIN_SEGMENT:
            continue
        h = segment_heading(p, q)
        if runs and heading_change(last, h) <= TURN_TOLERANCE:
            runs[-1].append((d, on))
        else:
            runs.append([(d, on)])
        last = h
    return runs


def run_energy(runs, model, speed):
    """Straight-driving energy of the runs: total, mowing part, blade-off part.

    Each run pays one start from rest, booked to the blade state it starts in;
    the steady part of each segment is booked to its own blade state.
    """
    start = model.straight(0.0, speed).electrical
    total = mow = off = 0.0
    for run in runs:
        total += model.straight(sum(d for d, _ in run), speed).electrical
        for k, (d, on) in enumerate(run):
            e = model.straight(d, speed).electrical - (0.0 if k == 0 else start)
            if on:
                mow += e
            else:
                off += e
    return total, mow, off


def coverage(segments, lawn, width):
    strips = [LineString([p, q]).buffer(width / 2, cap_style='flat')
              for p, q in segments if p != q]
    swath = unary_union(strips)
    return {'coverage': 100 * swath.intersection(lawn).area / lawn.area,
            'overlap': 100 * (sum(s.area for s in strips) - swath.area) / swath.area}


def do_lawn(args):
    name, rows, robot = args
    cfg = load_robot_config(resolve_robot_config(robot))
    path_cost = PathCost.from_config(cfg)
    lawn = lawns_by_name()[name]
    problems, passes = {}, {}
    out = []
    for row in rows:
        width = float(row['width'])
        angles = tuple(math.radians(float(a)) for a in row['sweep_angles'].split())
        key = (row['lane_angle'], row['sweep_angles'], width)
        if key not in problems:
            problems[key] = build_problem(lawn.area, width, path_cost, start=lawn.start,
                                          lane_angle=exact_angle(lawn.area, row['lane_angle']),
                                          sweep_angles=angles)
        problem = problems[key]
        plan = SimpleNamespace(order=[int(c) for c in row['order'].split()],
                               variants=[int(a) for a in row['variants'].split()])
        lanes = problem.path(plan)
        start_heading = lawn.start[2] if lawn.start else None
        check = path_cost(lanes, start_heading)
        if abs(check['length'] - float(row['length'])) > CHECK * float(row['length']) + 1e-6:
            raise ValueError(f"{name} {row['method']} seed {row['seed']}: rebuilt length "
                             f"{check['length']:.3f} m, row {float(row['length']):.3f} m")
        end = tuple(lanes[-1])
        free = lawn.area.buffer(-width / 2, join_style='mitre')
        uncut = lawn.area.difference(swath(lanes, width))
        pieces = trimmed_ring_passes(free, uncut, width)
        key = (end, width, tuple((tuple(map(tuple, q)), tuple(on)) for q, on in pieces))
        if key not in passes:
            passes[key] = drive(pieces, end, roadmap(free))
        extra, blade, _ = passes[key]
        links = sum(math.dist(p, q) for p, q, on in zip(extra, extra[1:], blade) if not on)
        last = heading(lanes[-2], lanes[-1])
        m, v, w = path_cost.energy_model, path_cost.speed, path_cost.turn_rate
        runs = straight_runs(extra, blade)
        straight_energy, mow_energy, off_energy = run_energy(runs, m, v)
        if len(extra) > 1:
            lengths, turns = path_cost.segments(extra, last)
            cost = {'length': sum(lengths), 'turns': float(len(turns)),
                    'energy': straight_energy + sum(m.turn(a, w).electrical for a in turns)}
        else:
            cost = {'length': 0.0, 'turns': 0.0, 'energy': 0.0}
        mow_length = sum(d for run in runs for d, on in run if on)
        lane_lengths, _ = path_cost.segments(lanes, start_heading)
        lane_straight = sum(m.straight(d, v).electrical for d in lane_lengths)
        # The lanes keep the experiment's energy, which starts every segment from rest
        # (also at the few lane vertices without a turn), so that the split adds up
        # to the row's energy.
        mowed = [(tuple(p), tuple(q)) for p, q in zip(lanes, lanes[1:])]
        mowed += [(tuple(p), tuple(q)) for p, q, on in zip(extra, extra[1:], blade) if on]
        cov = coverage(mowed, lawn.area, width)
        row = dict(row)
        row.update(contour_length=cost['length'], contour_turns=cost['turns'],
                   contour_energy=cost['energy'], contour_links=links,
                   contour_mow_length=mow_length, contour_mow_energy=mow_energy,
                   contour_off_energy=off_energy,
                   contour_turn_energy=cost['energy'] - mow_energy - off_energy,
                   lane_straight_energy=lane_straight,
                   lane_turn_energy=float(row['energy']) - lane_straight,
                   hybrid_connection_length=float(row['connection_length']) + links,
                   hybrid_length=float(row['length']) + cost['length'],
                   hybrid_turns=float(row['turns']) + cost['turns'],
                   hybrid_energy=float(row['energy']) + cost['energy'],
                   hybrid_coverage=cov['coverage'], hybrid_overlap=cov['overlap'])
        row['hybrid_energy_per_area'] = row['hybrid_energy'] / (
            row['hybrid_coverage'] / 100 * lawn.area.area)
        out.append(row)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('csv')
    parser.add_argument('--out', required=True)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--maps', nargs='*', help='only these lawns (for a quick check)')
    args = parser.parse_args(argv)
    with open(args.csv, newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        columns = reader.fieldnames
        rows = list(reader)
    groups = {}
    for row in rows:
        if args.maps and row['map'] not in args.maps:
            continue
        groups.setdefault(row['map'], []).append(row)
    jobs = [(name, group, group[0]['robot']) for name, group in groups.items()]
    done = []
    with ProcessPoolExecutor(args.workers) as pool:
        for i, result in enumerate(pool.map(do_lawn, jobs), 1):
            done += result
            print(f'{i}/{len(jobs)} {result[0]["map"]}', file=sys.stderr)
    with open(args.out, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, list(columns) + list(NEW), lineterminator='\n')
        writer.writeheader()
        writer.writerows(done)
    print(f'{len(done)} rows to {args.out}', file=sys.stderr)


if __name__ == '__main__':
    main()
