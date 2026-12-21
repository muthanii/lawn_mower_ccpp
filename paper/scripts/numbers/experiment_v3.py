"""Numbers and tables of paper v3 from the v3 experiment CSV.

    python paper/scripts/numbers/experiment_v3.py paper/data/ordering-pioneer3at-v3.csv \
        --json paper/results/experiment-v3.json --tables paper/tables \
        --macros paper/results/numbers-v3.tex

The CSV comes from

    ros2 run lawn_mower_planning run_experiments --rotations 0 17 35 62 90 115 148 \
        --xie-maps --methods xie2024 xie2024_minlanes energy_ga_minlanes xie_length_turns \
        energy_ga length_turns_minlanes --seeds 10 --budget 20000

and contour_v3.py, which adds the boundary and obstacle passes to every saved
plan (columns contour_* and hybrid_*). Each comparison is made twice: on the
lanes alone, where the methods differ, and on the full path with the passes,
which is the headline.

The 70 cases are the 10 shared lawns at 7 rotations (names *_rANGLE); the
Xie-style lawns (xie_mapN, xie_mapN_lK: five random obstacle layouts per map)
are reported apart. The headline is
energy_ga_minlanes against xie2024_minlanes: the same cells, lanes,
transitions, budget and seeds, with only the ordering and the per-cell
variant choice different. Tests are as in v2 (analysis.py): paired relative
differences and a two-sided Wilcoxon signed-rank test over the case means. The
base lawns are only counted (per_base_lawn says why).

The macros file defines one \\newcommand per number used in the text, so that
no number in the .tex files is typed by hand. Percentages are printed with
one decimal, p-values as analysis.fmt_p.
"""

import argparse
import json
import math
import os
import statistics
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'src', 'lawn_mower_planning'))

from lawn_mower_planning import analysis  # noqa: E402
from lawn_mower_planning.energy_order import EnergyGaParams  # noqa: E402

OURS = 'energy_ga_minlanes'
XIE_SAME = 'xie2024_minlanes'
XIE = 'xie2024'
LT_SAME = 'length_turns_minlanes'
# Xie et al.'s measures first, in their order (their Sec. 4.5), then ours.
XIE_MEASURES = ('coverage', 'overlap', 'turns', 'connection_length')
OUR_MEASURES = ('energy', 'energy_per_area', 'length', 'seconds')
METRICS = XIE_MEASURES + OUR_MEASURES
BREAKDOWN = (('direction', XIE, XIE_SAME), ('variants', XIE_SAME, LT_SAME),
             ('objective', LT_SAME, OURS), ('total', XIE, OURS))
# The full path (lanes plus contour passes) under the names of the lanes-only columns.
FULL_COLUMNS = {'coverage': 'hybrid_coverage', 'overlap': 'hybrid_overlap',
                'turns': 'hybrid_turns', 'connection_length': 'hybrid_connection_length',
                'energy': 'hybrid_energy', 'energy_per_area': 'hybrid_energy_per_area',
                'length': 'hybrid_length'}
# Where the energy of a full path goes (J), and the lengths behind it (m).
PARTS = ('lane_straight_energy', 'lane_turn_energy', 'contour_mow_energy',
         'contour_turn_energy', 'contour_off_energy')
PART_LENGTHS = ('contour_mow_length', 'contour_links', 'contour_turns')
LABELS = dict(analysis.LABELS, overlap=r'Repetition (overlap, \%)',
              connection_length='Connection distance (m)')


def is_case(name):
    return not name.startswith('xie_map')


def xie_map(name):
    """xie_map3_l2 -> xie_map3."""
    return name.split('_l')[0]


def full_view(rows):
    """Rows with the full-path values in the lanes-only columns."""
    return [dict(r, **{m: r[c] for m, c in FULL_COLUMNS.items()}) for r in rows]


def subset(rows, keep):
    return [r for r in rows if keep(r['map'])]


def base_lawn(name):
    """two_beds_r62 -> two_beds; xie_map3_l2 -> xie_map3."""
    if name.startswith('xie_map'):
        return xie_map(name)
    return name.rsplit('_r', 1)[0] if '_r' in name else name


def per_base_lawn(rows, a, b, metric):
    """{base lawn: [mean relative difference of each of its cases] (%)}.

    The seeds of one case are not independent, so the case is the unit here as
    in the main test, and a base lawn has only its 7 rotations (or 5 layouts).
    That is too few for a per-lawn test: the smallest two-sided p of the exact
    Wilcoxon test over n pairs is 2 / 2**n (0.016 for 7), above the 0.05 / 10 that
    the Holm correction over ten lawns needs first. So the base lawns are only
    counted, by the mean of their case means.
    """
    groups = {}
    for name, t in analysis.per_lawn(rows, a, b, metric).items():
        groups.setdefault(base_lawn(name), []).append(t.mean_diff)
    return groups


def base_lawn_min_p(rows):
    """Smallest two-sided p an exact Wilcoxon test over one base lawn's cases could give."""
    sizes = {}
    for name in analysis.lawns(rows):
        sizes[base_lawn(name)] = sizes.get(base_lawn(name), 0) + 1
    return {'cases': min(sizes.values()), 'lawns': len(sizes),
            'min_p': 2 / 2 ** min(sizes.values()), 'holm_first': analysis.ALPHA / len(sizes)}


def test(rows, a, b, metric):
    t = analysis.across_lawns(rows, a, b, metric)
    per = analysis.per_lawn(rows, a, b, metric)
    lower = sum(1 for v in per.values() if v.mean_diff < -1e-9)
    higher = sum(1 for v in per.values() if v.mean_diff > 1e-9)
    base = {g: statistics.mean(v) for g, v in per_base_lawn(rows, a, b, metric).items()}
    return {'diff': t.mean_diff / 100, 'saving': -t.mean_diff / 100, 'p': t.p, 'r': t.r,
            'n': t.n, 'cases_lower': lower, 'cases_higher': higher,
            'lawns_lower': sum(1 for v in base.values() if v < -1e-9),
            'lawns_higher': sum(1 for v in base.values() if v > 1e-9),
            'base_lawns': {g: v / 100 for g, v in sorted(base.items())},
            'worst_case': max(per, key=lambda k: per[k].mean_diff),
            'worst_diff': max(v.mean_diff for v in per.values()) / 100,
            'best_diff': min(v.mean_diff for v in per.values()) / 100}


def mean_of(rows, method, metric):
    v = [float(r[metric]) for r in rows if r['method'] == method and r.get(metric) not in ('', None)]
    return statistics.mean(v) if v else math.nan


def history(row):
    return [(int(e), float(c)) for e, c in (p.split(':') for p in row['history'].split())]


def evaluations_to_reach(row, target):
    """First evaluation at which the run's best cost is <= target, or None."""
    for e, c in history(row):
        if c <= target * (1 + 1e-9):
            return e
    return None


def speed(rows):
    """Evaluations our GA needs to match Xie et al.'s final energy, same direction.

    The history logs the evaluation of each improvement, not its time, so the
    effort is counted in evaluations only."""
    xie = {(r['map'], r['seed']): float(r['energy']) for r in rows if r['method'] == XIE_SAME}
    evals, never = [], 0
    for r in rows:
        if r['method'] != OURS:
            continue
        target = xie.get((r['map'], r['seed']))
        if target is None:
            continue
        e = evaluations_to_reach(r, target)
        if e is None:
            never += 1
            continue
        evals.append(e)
    q = statistics.quantiles(evals, n=20) if len(evals) > 1 else [math.nan] * 19
    # The first generation of our GA is EnergyGaParams.population random orders, each
    # scored with its best variants, before any crossover or mutation.
    first_gen = EnergyGaParams().population
    return {'runs': len(evals) + never, 'never': never,
            'first_evaluation': sum(1 for e in evals if e == 1),
            'first_generation': sum(1 for e in evals if e <= first_gen),
            'population': first_gen,
            'median_evaluations': statistics.median(evals) if evals else math.nan,
            'p95_evaluations': q[18], 'max_evaluations': max(evals) if evals else math.nan,
            'budget': int(rows[0]['budget'])}


def directions(rows):
    """How often the fewest-lanes direction differs from the default one."""
    out = {}
    for r in rows:
        if r['method'] == XIE_SAME:
            out[r['map']] = float(r['lane_angle'])
    default = {r['map'] for r in rows if r['method'] == XIE}
    return {'cases': len(out), 'cases_not_default': sum(1 for a in out.values() if a != 90.0),
            'cases_default': sum(1 for a in out.values() if a == 90.0), 'of': len(default)}


def view(cases):
    """Every comparison on one view of the 70 cases."""
    return {
        'headline': {m: test(cases, OURS, XIE_SAME, m) for m in METRICS},
        'means_ours': {m: mean_of(cases, OURS, m) for m in METRICS},
        'means_xie_same': {m: mean_of(cases, XIE_SAME, m) for m in METRICS},
        'means_xie': {m: mean_of(cases, XIE, m) for m in METRICS},
        'breakdown': {name: {m: test(cases, b, a, m) for m in ('energy', 'length', 'turns',
                                                                'connection_length')}
                      for name, a, b in BREAKDOWN},
        'fixed_direction': {m: test(cases, 'energy_ga', XIE, m) for m in METRICS},
        'lt_fixed_vs_xie': {m: test(cases, 'xie_length_turns', XIE, m) for m in METRICS},
        'length_turns_vs_energy_same': {m: test(cases, OURS, LT_SAME, m) for m in METRICS},
        'coverage_min': {method: min(float(r['coverage']) for r in cases
                                     if r['method'] == method)
                         for method in (XIE, XIE_SAME, OURS)},
        'coverage_max': {method: max(float(r['coverage']) for r in cases
                                     if r['method'] == method)
                         for method in (XIE, XIE_SAME, OURS)},
    }


def energy_parts(cases):
    """Mean energy of each part of the full path, and its share of the total."""
    out = {}
    for method in (XIE, XIE_SAME, OURS):
        rows = [r for r in cases if r['method'] == method]
        parts = {p: statistics.mean(float(r[p]) for r in rows) for p in PARTS}
        total = statistics.mean(float(r['hybrid_energy']) for r in rows)
        lanes = statistics.mean(float(r['energy']) for r in rows)
        out[method] = {
            'parts': parts, 'share': {p: v / total for p, v in parts.items()},
            'total': total, 'lanes': lanes,
            'passes': statistics.mean(float(r['contour_energy']) for r in rows),
            # mean over the runs of passes / lanes, the extra energy the passes add
            'extra': statistics.mean(float(r['contour_energy']) / float(r['energy'])
                                     for r in rows),
            'lengths': {p: statistics.mean(float(r[p]) for r in rows) for p in PART_LENGTHS},
        }
    return out


def xie_maps(big, lanes):
    """The Xie-style lawns: per map over its layouts, and over all of them.

    big is the view to compare on; lanes the lanes-only rows, for the
    time-to-quality, since the search optimises the lanes."""
    maps = sorted({xie_map(n) for n in analysis.lawns(big)})
    cells = analysis.lawns(big)
    per_map = {}
    for m in maps:
        rows = [r for r in big if xie_map(r['map']) == m]
        names = [n for n in cells if xie_map(n) == m]
        per_map[m] = {
            'layouts': len(names),
            'cells_min': min(cells[n] for n in names), 'cells_max': max(cells[n] for n in names),
            'means': {method: {k: mean_of(rows, method, k) for k in METRICS}
                      for method in (XIE_SAME, OURS)},
            'energy': test(rows, OURS, XIE_SAME, 'energy') if len(names) > 1 else None,
            'speed': speed([r for r in lanes if xie_map(r['map']) == m]),
            'seconds': {method: mean_of(rows, method, 'seconds') for method in (XIE_SAME, OURS)},
        }
    return {
        'lawns': cells, 'maps': per_map,
        'headline': {k: test(big, OURS, XIE_SAME, k) for k in METRICS},
        'means': {method: {k: mean_of(big, method, k) for k in METRICS}
                  for method in (XIE, XIE_SAME, OURS)},
        'speed': speed(lanes),
    }


# --- exact optimum and the worked example ------------------------------------

OPTIMA = ((OURS, 'energy_optimal_minlanes'), ('energy_ga', 'energy_optimal'))
EXAMPLE_CASE, EXAMPLE_SEED = 'three_beds_r0', '0'
EXAMPLE_METHODS = (XIE, XIE_SAME, LT_SAME, OURS)


def optimum(rows, opt_rows):
    """How close the GA gets to the exact energy optimum on the cases small enough for it.

    The optimum is brute force over all orders with the variant DP, on the same
    direction as the GA (checked through lane_angle). Gap: 100 (E_GA / E_opt - 1)
    per run, on the lanes (the objective of the search).
    """
    out = {}
    for ga, ref in OPTIMA:
        best = {r['map']: r for r in opt_rows if r['method'] == ref}
        gaps, mismatched = [], 0
        for r in rows:
            o = best.get(r['map'])
            if r['method'] != ga or o is None:
                continue
            if abs(float(r['lane_angle']) - float(o['lane_angle'])) > 1e-6:
                mismatched += 1
                continue
            gaps.append(100 * (float(r['energy']) / float(o['energy']) - 1))
        out[ga] = {'reference': ref, 'cases': len(best), 'runs': len(gaps),
                   'mismatched_direction': mismatched,
                   'at_optimum': sum(1 for g in gaps if g < 1e-6),
                   'below_optimum': sum(1 for g in gaps if g < -1e-6),
                   'mean_gap': statistics.mean(gaps) if gaps else math.nan,
                   'max_gap': max(gaps) if gaps else math.nan,
                   'cells_max': max(int(o['cells']) for o in best.values()) if best else 0,
                   'cells_min': min(int(o['cells']) for o in best.values()) if best else 0}
    return out


def example(rows):
    """One case and seed, lanes only: what each method's plan costs, and its order."""
    out = {}
    for m in EXAMPLE_METHODS:
        r = next((r for r in rows if r['map'] == EXAMPLE_CASE and r['method'] == m
                  and r['seed'] == EXAMPLE_SEED), None)
        if r is None:
            continue
        out[m] = {k: float(r[k]) for k in ('energy', 'length', 'turns', 'connection_length',
                                            'hybrid_energy', 'hybrid_turns')
                  if r.get(k) not in (None, '')}
        out[m]['order'] = r['order']
        out[m]['variants'] = r['variants']
        out[m]['lane_angle'] = float(r['lane_angle'])
    if XIE_SAME in out and OURS in out:
        out['same_order'] = out[XIE_SAME]['order'] == out[OURS]['order']
    return out


def summary(rows, opt_rows=None):
    cases = subset(rows, is_case)
    big = subset(rows, lambda n: not is_case(n))
    full = full_view(cases)
    seeds = len({r['seed'] for r in cases if r['method'] == OURS})
    out = {
        'cases': len(analysis.lawns(cases)),
        'seeds': seeds,
        'methods': sorted({r['method'] for r in rows}),
        'rows': len(rows),
        'lanes': view(cases),
        'full': view(full),
        'energy_parts': energy_parts(cases),
        'directions': directions(cases),
        'base_lawn_test': base_lawn_min_p(cases),
        # the search optimises the lanes, so time-to-quality is on the lanes
        'speed': speed(cases),
        'cells': {m: [min(int(r['cells']) for r in cases if r['method'] == m),
                      max(int(r['cells']) for r in cases if r['method'] == m)]
                  for m in (OURS, XIE) if any(r['method'] == m for r in cases)},
        'example': {'case': EXAMPLE_CASE, 'seed': int(EXAMPLE_SEED), **example(cases)},
    }
    if opt_rows:
        out['optimum'] = optimum(cases, opt_rows)
    if big:
        out['xie_maps'] = {'lanes': xie_maps(big, big), 'full': xie_maps(full_view(big), big)}
    return out


# --- tables -----------------------------------------------------------------

HEADER = analysis._header().replace('ros2 run lawn_mower_planning analyze_results',
                                    'paper/scripts/numbers/experiment_v3.py')
VIEWS = {'full': 'the full path: lanes plus the boundary and obstacle passes',
         'lanes': 'the lanes alone, without the boundary and obstacle passes'}


def _p(p):
    return analysis.fmt_p(p)


def _p_rel(p):
    # Macro form for running text: the whole relation, e.g. "$p<0.001$" or "$p=0.050$".
    if math.isnan(p):
        return '--'
    if p < 0.001:
        return '$p<0.001$'
    return f'$p={p:.3f}$'


def _fmt(value, metric):
    # Two decimals for coverage, so that a mean of 99.97 % is not printed as 100.0 %.
    if metric in ('coverage', 'hybrid_coverage'):
        return f'{value:.2f}'
    return analysis._fmt(value, metric)


def _int(x):
    return f'{x:,.0f}'.replace(',', '{,}')


def headline_table(robot, s, name):
    v = s[name]
    label = 'tab:headline' if name == 'full' else 'tab:lanes'
    lines = [HEADER,
             r'\begin{table*}[t]',
             r'\caption{Ours against Xie et al.\ on the same cells, measured on '
             + VIEWS[name] + '. Both plan on the fewest-lanes direction with the same lanes, '
             r'transitions, budget and seeds; robot model \texttt{' + analysis._escape(robot)
             + '}, ' + f'{s["cases"]} lawn cases $\\times$ {s["seeds"]} seeds. Xie et al.\'s '
             r'measures first, in their order. Means over all runs; $\Delta$: mean over the '
             r'cases of the paired relative difference; $p$: two-sided Wilcoxon signed-rank test '
             r'over the case means; $r$: rank-biserial effect size; cases: cases where '
             r'ours is lower or higher; lawns: base lawns where ours is lower or higher on '
             r'average over their cases}',
             r'\label{' + label + '}',
             r'\footnotesize',
             r'\setlength{\tabcolsep}{3pt}',
             r'\begin{tabular*}{\textwidth}{@{\extracolsep{\fill}} l r r r r r r r @{}}',
             r'\toprule',
             r'Measure & Ours & Xie & $\Delta$ (\%) & $p$ & $r$ & Cases & Lawns \\',
             r'\midrule']
    for m in METRICS:
        t = v['headline'][m]
        lines.append(f'{LABELS[m]} & {_fmt(v["means_ours"][m], m)} & '
                     f'{_fmt(v["means_xie_same"][m], m)} & {analysis._signed(100 * t["diff"])} & '
                     f'{_p(t["p"])} & {analysis._r_tex(t["r"])} & '
                     f'{t["cases_lower"]}/{t["cases_higher"]} & '
                     f'{t["lawns_lower"]}/{t["lawns_higher"]} \\\\')
        if m == XIE_MEASURES[-1]:
            lines.append(r'\midrule')
    lines += [r'\bottomrule', r'\end{tabular*}', r'\end{table*}']
    return '\n'.join(lines) + '\n'


def breakdown_table(s):
    names = {'direction': r'Direction: Xie $\to$ Xie, fewest lanes',
             'variants': r'Exact variants: $\to$ length+turns, exact DP',
             'objective': r'Objective: $\to$ energy (ours)',
             'total': r'Total: Xie $\to$ ours'}
    lines = [HEADER,
             r'\begin{table*}[t]',
             r'\caption{Where the gain over Xie et al.\ comes from, over the '
             f'{s["cases"]} lawn cases. Each row changes one thing from the row above it and '
             r'gives the mean paired change (\%); negative is better. Direction: Xie et al.\ '
             r'given the fewest-lanes direction, which differs from the default one in '
             f'{s["directions"]["cases_not_default"]} of the cases. '
             r'Exact variants: the same search with each '
             r"cell's sweep" r' angle and entry corner chosen exactly by dynamic programming, '
             r'minimising length plus turns. Objective: the same exact choice minimising energy. '
             r'Lanes: energy of the lanes alone; the other columns are of the full path with '
             r'the passes. $p$: Wilcoxon over the case means, full-path energy}',
             r'\label{tab:breakdown}',
             r'\footnotesize',
             r'\setlength{\tabcolsep}{3pt}',
             r'\begin{tabular*}{\textwidth}{@{\extracolsep{\fill}} l r r r r r r r @{}}',
             r'\toprule',
             r' & \multicolumn{2}{c}{Energy} & & & & \\',
             r'\cmidrule(lr){2-3}',
             r'Step & Lanes & Full & Length & Turns & Conn. & $p$ \\',
             r'\midrule']
    for name, _, _ in BREAKDOWN:
        lanes, full = s['lanes']['breakdown'][name], s['full']['breakdown'][name]
        if name == 'total':
            lines.append(r'\midrule')
        cells = [analysis._signed(100 * lanes['energy']['diff'])] + [
            analysis._signed(100 * full[m]['diff'])
            for m in ('energy', 'length', 'turns', 'connection_length')]
        lines.append(f'{names[name]} & ' + ' & '.join(cells) + f' & {_p(full["energy"]["p"])} \\\\')
    lines += [r'\bottomrule', r'\end{tabular*}', r'\end{table*}']
    return '\n'.join(lines) + '\n'


PART_LABELS = {'lane_straight_energy': 'Lanes, straight', 'lane_turn_energy': 'Lanes, turns',
               'contour_mow_energy': 'Passes, cutting', 'contour_turn_energy': 'Passes, turns',
               'contour_off_energy': 'Passes, blade-off moves'}


def parts_table(s):
    e = s['energy_parts']
    lines = [HEADER,
             r'\begin{table}[t]',
             r'\caption{Where the energy of the full path goes, mean over the '
             f'{s["cases"]} lawn cases and {s["seeds"]} seeds (kJ, and share of the total). '
             r'Turns are the extra energy of turning over driving the same arc straight; '
             r'blade-off moves are the links to and between the passes and the stretches of a '
             r'pass driven over grass already cut}',
             r'\label{tab:energy-parts}',
             r'\footnotesize',
             r'\begin{tabular*}{\linewidth}{@{\extracolsep{\fill}} l r r r r @{}}',
             r'\toprule',
             r' & \multicolumn{2}{c}{Xie et al.} & \multicolumn{2}{c}{Ours} \\',
             r'\cmidrule(lr){2-3} \cmidrule(lr){4-5}',
             r'Part & kJ & \% & kJ & \% \\',
             r'\midrule']
    for p in PARTS:
        a, b = e[XIE_SAME], e[OURS]
        lines.append(f'{PART_LABELS[p]} & {a["parts"][p] / 1e3:.2f} & {100 * a["share"][p]:.1f} & '
                     f'{b["parts"][p] / 1e3:.2f} & {100 * b["share"][p]:.1f} \\\\')
    a, b = e[XIE_SAME], e[OURS]
    lines += [r'\midrule',
              f'Total & {a["total"] / 1e3:.2f} & 100.0 & {b["total"] / 1e3:.2f} & 100.0 \\\\',
              r'\bottomrule', r'\end{tabular*}', r'\end{table}']
    return '\n'.join(lines) + '\n'


def xie_maps_table(s):
    x, lanes = s['xie_maps']['full'], s['xie_maps']['lanes']
    layouts = sorted({v['layouts'] for v in x['maps'].values()})
    lines = [HEADER,
             r'\begin{table*}[t]',
             r'\caption{The Xie-style lawns: the sizes and obstacle counts of Xie et al.\ '
             r'Table~5, maps 1--4, with obstacles at random positions, '
             + '/'.join(str(n) for n in layouts) + r' layouts per map. Both methods on the '
             r'fewest-lanes direction; full path with the passes; means over the layouts and '
             f'{s["seeds"]} seeds. Evals: median evaluations our search needs to reach the '
             r'final lanes energy of Xie et al.\ in the same run (budget '
             + _int(x['speed']['budget']) + r'); s: mean planning time}',
             r'\label{tab:xie-maps}',
             r'\footnotesize',
             r'\setlength{\tabcolsep}{2pt}',
             r'\begin{tabular*}{\textwidth}{@{\extracolsep{\fill}} l r r r r r r r r r r @{}}',
             r'\toprule',
             r' & & \multicolumn{2}{c}{Cov. (\%)} & \multicolumn{2}{c}{Energy (kJ)} & '
             r'\multicolumn{2}{c}{Turns} & & \multicolumn{2}{c}{s} \\',
             r'\cmidrule(lr){3-4} \cmidrule(lr){5-6} \cmidrule(lr){7-8} \cmidrule(lr){10-11}',
             r'Map & Cells & Xie & Ours & Xie & Ours & Xie & Ours & Evals & Xie & Ours \\',
             r'\midrule']
    for m, v in x['maps'].items():
        cells = (f'{v["cells_min"]}' if v['cells_min'] == v['cells_max']
                 else f'{v["cells_min"]}--{v["cells_max"]}')
        a, b = v['means'][XIE_SAME], v['means'][OURS]
        sp = v['speed']
        lines.append(f'{m[-1]} & {cells} & '
                     f'{_fmt(a["coverage"], "coverage")} & {_fmt(b["coverage"], "coverage")} & '
                     f'{_fmt(a["energy"], "energy")} & {_fmt(b["energy"], "energy")} & '
                     f'{_fmt(a["turns"], "turns")} & {_fmt(b["turns"], "turns")} & '
                     f'{_int(sp["median_evaluations"])} & '
                     f'{v["seconds"][XIE_SAME]:.1f} & {v["seconds"][OURS]:.1f} \\\\')
    lines += [r'\bottomrule', r'\end{tabular*}', r'\end{table*}']
    return '\n'.join(lines) + '\n'


# --- macros -----------------------------------------------------------------

def _name(*parts):
    """A LaTeX command name from parts: letters only, digits spelled out."""
    words = 'Zero One Two Three Four Five Six Seven Eight Nine'.split()
    text = ''.join(str(p).title().replace('_', '') for p in parts)
    return ''.join(words[int(c)] if c.isdigit() else c for c in text if c.isalnum())


def macros(s):
    out = ['% Generated by paper/scripts/numbers/experiment_v3.py; do not edit by hand.']

    def define(name, value):
        out.append(f'\\newcommand{{\\v{name}}}{{{value}}}')

    def pct(x):
        return f'{abs(100 * x):.1f}'

    define('Cases', s['cases'])
    define('Seeds', s['seeds'])
    define('CasesNotDefault', s['directions']['cases_not_default'])
    for view in ('full', 'lanes'):
        v = s[view]
        for m in METRICS:
            t = v['headline'][m]
            define(_name(view, 'head', m, 'pct'), pct(t['diff']))
            define(_name(view, 'head', m, 'p'), _p_rel(t['p']))
            define(_name(view, 'head', m, 'signed'), f'{100 * t["diff"]:+.2f}')
            define(_name(view, 'head', m, 'lower'), t['cases_lower'])
            define(_name(view, 'head', m, 'higher'), t['cases_higher'])
            define(_name(view, 'head', m, 'lawns', 'lower'), t['lawns_lower'])
            define(_name(view, 'head', m, 'lawns', 'higher'), t['lawns_higher'])
            n = s['base_lawn_test']['lawns']
            define(_name(view, 'head', m, 'lawns', 'lower', 'text'),
                   f'every one of the {n}' if t['lawns_lower'] == n else
                   f'{t["lawns_lower"]} of the {n}')
            define(_name(view, 'head', m, 'lawns', 'higher', 'text'),
                   'none' if t['lawns_higher'] == 0 else f'{t["lawns_higher"]}')
            # A tied case is neither lower nor higher, so "all but" holds only without ties.
            low, high, cases = t['cases_lower'], t['cases_higher'], s['cases']
            define(_name(view, 'head', m, 'lower', 'text'),
                   f'in every one of the {cases} cases' if low == cases else
                   f'in all but {high} of the {cases} cases' if low + high == cases else
                   f'in {low} of the {cases} cases')
            define(_name(view, 'head', m, 'worst', 'pct'), f'{100 * t["worst_diff"]:+.1f}')
            define(_name(view, 'ours', m), _fmt(v['means_ours'][m], m))
            define(_name(view, 'xie', 'same', m), _fmt(v['means_xie_same'][m], m))
            define(_name(view, 'xie', m), _fmt(v['means_xie'][m], m))
            define(_name(view, 'fixed', m, 'pct'), pct(v['fixed_direction'][m]['diff']))
            lt = v['length_turns_vs_energy_same'][m]
            define(_name(view, 'lt', m, 'pct'), pct(lt['diff']))
            define(_name(view, 'lt', m, 'signed'), f'{100 * lt["diff"]:+.2f}')
            define(_name(view, 'lt', m, 'p'), _p_rel(lt['p']))
        for name, _, _ in BREAKDOWN:
            for m in ('energy', 'length', 'turns', 'connection_length'):
                define(_name(view, 'break', name, m, 'pct'),
                       pct(v['breakdown'][name][m]['diff']))
        for method, key in ((OURS, 'ours'), (XIE_SAME, 'xie same'), (XIE, 'xie')):
            define(_name(view, 'cov', 'min', key), f'{v["coverage_min"][method]:.2f}')
            define(_name(view, 'cov', 'max', key), f'{v["coverage_max"][method]:.2f}')
    for method, key in ((OURS, 'ours'), (XIE_SAME, 'xie same')):
        e = s['energy_parts'][method]
        define(_name('parts', key, 'extra', 'pct'), f'{100 * e["extra"]:.0f}')
        define(_name('parts', key, 'total'), f'{e["total"] / 1e3:.2f}')
        define(_name('parts', key, 'lanes'), f'{e["lanes"] / 1e3:.2f}')
        define(_name('parts', key, 'passes'), f'{e["passes"] / 1e3:.2f}')
        for p in PARTS:
            define(_name('parts', key, p, 'share'), f'{100 * e["share"][p]:.1f}')
        define(_name('parts', key, 'mow', 'length'), f'{e["lengths"]["contour_mow_length"]:.0f}')
        define(_name('parts', key, 'off', 'length'), f'{e["lengths"]["contour_links"]:.0f}')
        define(_name('parts', key, 'pass', 'turns'), f'{e["lengths"]["contour_turns"]:.0f}')
    sp = s['speed']
    define('SpeedMedianEvals', _int(sp['median_evaluations']))
    define('SpeedPNinetyFiveEvals', _int(sp['p95_evaluations']))
    define('SpeedNever', sp['never'])
    define('SpeedRuns', sp['runs'])
    define('SpeedFirstEval', sp['first_evaluation'])
    define('SpeedFirstGeneration', sp['first_generation'])
    define('Population', sp['population'])
    # Running-text phrases, so that a count of zero is not printed as "in 0 of 700 runs".
    define('SpeedMatchText', f'matches it in every one of the {sp["runs"]} runs' if sp['never'] == 0
           else f'fails to match it in {sp["never"]} of {sp["runs"]} runs')
    b = s['base_lawn_test']
    define('BaseLawnCases', b['cases'])
    define('BaseLawnMinP', f'{b["min_p"]:.3f}')
    define('BaseLawnHolmFirst', f'{b["holm_first"]:.3f}')
    if 'xie_maps' in s:
        for view in ('full', 'lanes'):
            x = s['xie_maps'][view]
            for m in METRICS:
                t = x['headline'][m]
                define(_name('xie maps', view, m, 'pct'), pct(t['diff']))
                define(_name('xie maps', view, m, 'signed'), f'{100 * t["diff"]:+.2f}')
                define(_name('xie maps', view, m, 'p'), _p_rel(t['p']))
                define(_name('xie maps', view, m, 'lower'), t['cases_lower'])
                define(_name('xie maps', view, m, 'higher'), t['cases_higher'])
        x = s['xie_maps']['full']
        define('XieMapsLawns', len(x['lawns']))
        define('XieMapsMaxCells', max(x['lawns'].values()))
        define('XieMapsMinCells', min(x['lawns'].values()))
        define('XieMapsSpeedMedianEvals', _int(x['speed']['median_evaluations']))
        define('XieMapsSpeedNever', x['speed']['never'])
        define('XieMapsSpeedRuns', x['speed']['runs'])
        # Coverage: the largest gap Table xie-maps shows at its two decimals, and the
        # per-lawn gaps in percentage points (positive: ours higher).
        cov = x['headline']['coverage']
        shown = [[float(_fmt(v['means'][meth]['coverage'], 'coverage'))
                  for meth in (OURS, XIE_SAME)] for v in x['maps'].values()]
        define('XieMapsFullCoverageTableGap', f'{max(abs(a - b) for a, b in shown):.2f}')
        define('XieMapsFullCoverageMinGap', f'{100 * cov["best_diff"]:.3f}')
        define('XieMapsFullCoverageMaxGap', f'{100 * cov["worst_diff"]:.3f}')
        define('XieMapsFullCoverageHigherText',
               # Count over all lawns: the test's n leaves out tied ones.
               f'all {len(x["lawns"])}' if cov['cases_higher'] == len(x['lawns'])
               else f'{cov["cases_higher"]} of the {len(x["lawns"])}')
        for m, v in x['maps'].items():
            define(_name(m, 'speed', 'median', 'evals'), _int(v['speed']['median_evaluations']))
            define(_name(m, 'speed', 'max', 'evals'), _int(v['speed']['max_evaluations']))
            define(_name(m, 'speed', 'never'), v['speed']['never'])
            define(_name(m, 'speed', 'runs'), v['speed']['runs'])
            define(_name(m, 'seconds', 'ours'), f'{v["seconds"][OURS]:.1f}')
            define(_name(m, 'seconds', 'xie'), f'{v["seconds"][XIE_SAME]:.1f}')
            define(_name(m, 'cells', 'max'), v['cells_max'])
            define(_name(m, 'cells', 'min'), v['cells_min'])
    for ga, o in s.get('optimum', {}).items():
        tag = 'Opt' if ga == OURS else 'OptDefault'
        define(tag + 'Cases', o['cases'])
        define(tag + 'Runs', o['runs'])
        define(tag + 'AtOptimum', o['at_optimum'])
        define(tag + 'MeanGap', f'{o["mean_gap"]:.2f}')
        define(tag + 'MaxGap', f'{o["max_gap"]:.2f}')
        define(tag + 'CellsMax', o['cells_max'])
        define(tag + 'CellsMin', o['cells_min'])
    for m, tag in ((OURS, 'MinLanes'), (XIE, 'Default')):
        if m in s.get('cells', {}):
            define('Cells' + tag + 'Min', s['cells'][m][0])
            define('Cells' + tag + 'Max', s['cells'][m][1])
    c = s.get('cells', {})
    if OURS in c and XIE in c:
        rng = lambda v: f'{v[0]} to {v[1]} cells'
        define('CellsText', f'{rng(c[OURS])} on both the fewest-lanes and the default direction'
               if c[OURS] == c[XIE] else
               f'{rng(c[OURS])} on the fewest-lanes direction and {rng(c[XIE])} on the default one')
    ex = s.get('example', {})
    for m, tag in ((XIE, 'Xie'), (XIE_SAME, 'XieSame'), (LT_SAME, 'Lt'), (OURS, 'Ours')):
        if m in ex:
            define('Ex' + tag + 'Energy', f'{ex[m]["energy"] / 1000:.2f}')
            define('Ex' + tag + 'Turns', f'{ex[m]["turns"]:.0f}')
            define('Ex' + tag + 'Length', f'{ex[m]["length"]:.1f}')
            define('Ex' + tag + 'ConnectionLength', f'{ex[m]["connection_length"]:.1f}')
    return '\n'.join(out) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('csv')
    parser.add_argument('--json', help='write the numbers here (default: stdout)')
    parser.add_argument('--tables', help='folder for the v3 LaTeX tables')
    parser.add_argument('--macros', help='file for the LaTeX number macros')
    parser.add_argument('--optimal', help='CSV of the exact-optimum runs (energy_optimal*)')
    args = parser.parse_args(argv)
    rows = analysis.load(args.csv)
    robots = sorted({r['robot'] for r in rows})
    if len(robots) != 1:
        parser.error(f'{args.csv} has robots {robots}; need exactly one')
    s = summary(rows, analysis.load(args.optimal) if args.optimal else None)
    text = json.dumps(s, indent=1, sort_keys=True, default=float)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
    else:
        print(text)
    if args.tables:
        tables = [('v3-headline.tex', headline_table(robots[0], s, 'full')),
                  ('v3-lanes.tex', headline_table(robots[0], s, 'lanes')),
                  ('v3-breakdown.tex', breakdown_table(s)),
                  ('v3-energy-parts.tex', parts_table(s))]
        if 'xie_maps' in s:
            tables.append(('v3-xie-maps.tex', xie_maps_table(s)))
        for name, body in tables:
            with open(os.path.join(args.tables, name), 'w', encoding='utf-8') as f:
                f.write(body)
    if args.macros:
        with open(args.macros, 'w', encoding='utf-8') as f:
            f.write(macros(s))


if __name__ == '__main__':
    main()
