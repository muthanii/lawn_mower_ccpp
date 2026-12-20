"""Build Online Resource 1 (ESM_1.zip): an anonymised copy of the code and data.

The zip holds what a reviewer needs to repeat the v3 experiments under double-anonymous
review: the four ROS 2 packages, the simulation notes and tools, the experiment and
analysis scripts, the v3 result CSVs and the generated numbers and tables. Author names,
e-mail addresses, the repository address and the name of the laboratory robot are
replaced; image metadata is dropped. The script fails if an identifying string is left.

    python3 paper/scripts/make_esm.py --out paper/v3/submission/ESM_1.zip
"""

import argparse
import io
import os
import re
import sys
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

INCLUDE = [
    'src/lawn_mower_planning', 'src/lawn_mower_robot', 'src/lawn_mower_navigation',
    'src/lawn_mower_electronics',
    'docs/simulation.md', 'docs/tools', 'docs/images', 'docs/results',
    'paper/scripts',
    'paper/data/ordering-pioneer3at-v3.csv', 'paper/data/ordering-pioneer3at-v3-contour.csv',
    'paper/data/ordering-pioneer3at-v3-optimal.csv', 'paper/data/terrain-pioneer3at.csv',
    'paper/data/gazebo-v3',
    'paper/results/experiment-v3.json', 'paper/results/numbers-v3.tex',
    'paper/results/numbers-gazebo.tex', 'paper/results/numbers-terrain.tex',
    'paper/results/numbers-model.tex', 'paper/results/model.json',  # input of model_v3.py
    'paper/tables',
]
SKIP_PARTS = {'__pycache__', '.pytest_cache', 'build', 'install', 'log'}
SKIP_FILES = {'make_esm.py'}

# Order matters: longer patterns first.
REPLACE = [
    (r'mothana\.alsaady@teebatkarbala\.iq', 'anonymous@example.org'),
    (r'muthana\.ali\.ie25@nahrainuniv\.edu\.iq', 'anonymous@example.org'),
    (r'Muthana Ali|Muthana Alsaad[iy]|Muthana', 'Anonymous author'),
    (r'Ammar Ibrahim Majeed', 'Anonymous author'),
    (r'https?://github\.com/muthanii/lawn_mower_ccpp(\.git)?', '<repository, given on acceptance>'),
    (r'codespaces\.new/muthanii/lawn_mower_ccpp', 'codespaces.new/ANONYMOUS/REPOSITORY'),
    (r'muthanii', 'ANONYMOUS'),
    (r'faculty_robot', 'lab_robot'),
    (r'Faculty robot', 'Laboratory robot'),
    (r'faculty robot', 'laboratory robot'),
    (r'FACULTY_ROBOT', 'LAB_ROBOT'),
    (r'Faculty', 'Laboratory'),
    (r'faculty', 'laboratory'),
]
FORBIDDEN = re.compile(r'muthana|alsaad|ammar|majeed|nahrain|muthanii|teebat|mothana|'
                       r'karbala|zenodo|preprints\.org|faculty', re.I)
TEXT_EXT = {'.py', '.md', '.txt', '.xml', '.yaml', '.yml', '.cfg', '.toml', '.csv', '.json',
            '.tex', '.sh', '.launch', '.sdf', '.urdf', '.xacro', '.rviz', '.world', '.ini',
            '.config', '.dae', '.html', ''}


def files():
    for item in INCLUDE:
        path = os.path.join(ROOT, item)
        if os.path.isfile(path):
            yield item
            continue
        for dirpath, dirnames, filenames in os.walk(path):
            dirnames[:] = sorted(d for d in dirnames if d not in SKIP_PARTS)
            for name in sorted(filenames):
                if name in SKIP_FILES or name.endswith('.pyc'):
                    continue
                yield os.path.relpath(os.path.join(dirpath, name), ROOT)


def scrub(text):
    for pattern, new in REPLACE:
        text = re.sub(pattern, new, text)
    return text


def strip_png(data):
    """Keep only the chunks a PNG needs to show its pixels."""
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        return data
    out, i = [data[:8]], 8
    keep = {b'IHDR', b'PLTE', b'IDAT', b'IEND', b'tRNS', b'gAMA', b'sRGB'}
    while i < len(data):
        length = int.from_bytes(data[i:i + 4], 'big')
        kind = data[i + 4:i + 8]
        chunk = data[i:i + 12 + length]
        if kind in keep:
            out.append(chunk)
        i += 12 + length
    return b''.join(out)


README = """# Online Resource 1

Anonymised code and data for the manuscript under review. The authors' names, contact
details and the public repository address are withheld until acceptance.

## Contents

- `src/` - the ROS 2 packages: `lawn_mower_planning` (cells, variants, exact variant
  choice, the genetic algorithm, the re-implementation of HGACO, contour passes and the
  experiment runner), `lawn_mower_robot` (robot models and Gazebo world), and
  `lawn_mower_navigation` and `lawn_mower_electronics` (path tracking and the simulated
  hardware interface).
- `docs/` - how to run the simulation, the screenshot and plotting tools, and two example
  runs.
- `paper/scripts/` - the scripts that run the experiments and write every number, table and
  figure of the manuscript (`numbers/experiment_v3.py`, `numbers/gazebo_v3.py`,
  `figures_v3.py`, `gazebo_figure_v3.py`, `flowchart.py`, `contour_v3.py`).
- `paper/data/` - the raw results: one row per lawn case, method and seed
  (`ordering-pioneer3at-v3.csv`; with the contour passes in `-contour.csv`), the exact
  optima (`-optimal.csv`), the terrain sensitivity runs and the Gazebo tracking logs.
- `paper/results/`, `paper/tables/` - the numbers and tables as the scripts wrote them.

## Repeating the analysis

With Python 3.13, NumPy, SciPy, Shapely and Matplotlib installed, from this folder:

    export PYTHONPATH=src/lawn_mower_planning:src/lawn_mower_robot
    python3 paper/scripts/numbers/experiment_v3.py paper/data/ordering-pioneer3at-v3-contour.csv \\
        --json /tmp/experiment-v3.json --macros /tmp/numbers-v3.tex \\
        --optimal paper/data/ordering-pioneer3at-v3-optimal.csv

The result should equal `paper/results/experiment-v3.json`. The experiment itself is run by
the `lawn_mower_planning` experiment runner; see `src/lawn_mower_planning/README.md`.

## Licence

MIT licence; the copyright holders are withheld for review. The Pioneer 3-AT Gazebo model
used in the simulation is by D. Wonnacott (Open Source Robotics Foundation model database),
under Creative Commons Attribution 3.0.
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', default=os.path.join(ROOT, 'paper', 'v3', 'submission', 'ESM_1.zip'))
    a = ap.parse_args(argv)
    left = []
    with zipfile.ZipFile(a.out, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr(zipfile.ZipInfo('ESM_1/README.md', (2026, 1, 1, 0, 0, 0)), README)
        for rel in files():
            with open(os.path.join(ROOT, rel), 'rb') as f:
                data = f.read()
            name = scrub(rel)
            ext = os.path.splitext(rel)[1].lower()
            if ext == '.png':
                data = strip_png(data)
            elif ext in TEXT_EXT:
                try:
                    data = scrub(data.decode('utf-8')).encode('utf-8')
                except UnicodeDecodeError:
                    pass
            info = zipfile.ZipInfo('ESM_1/' + name, (2026, 1, 1, 0, 0, 0))
            info.external_attr = (0o755 if os.access(os.path.join(ROOT, rel), os.X_OK)
                                  else 0o644) << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            z.writestr(info, data)
            if FORBIDDEN.search(name) or FORBIDDEN.search(data.decode('latin-1')):
                left.append(name)
    if left:
        os.remove(a.out)
        sys.exit('identifying text left in: ' + ', '.join(left))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
