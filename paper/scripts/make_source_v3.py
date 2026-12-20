"""Pack the LaTeX source of the anonymised v3 manuscript into one flat, buildable folder.

The journal asks for the full LaTeX source with the PDF. The manuscript in paper/v3 reads
numbers, tables, figures and references from sibling folders; this script copies what it
uses into paper/v3/source/, rewrites the paths, builds it once to check, and zips it.

    python3 paper/scripts/make_source_v3.py
"""

import os
import re
import shutil
import subprocess
import sys
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
V3 = os.path.join(ROOT, 'v3')
OUT = os.path.join(V3, 'source')
ZIP = os.path.join(V3, 'submission', 'manuscript-source.zip')


def rewrite(text):
    text = text.replace(r'\graphicspath{{../figures/}}', r'\graphicspath{{figures/}}')
    text = re.sub(r'\\input\{\.\./results/', r'\\input{results/', text)
    text = re.sub(r'\\input\{\.\./tables/', r'\\input{tables/', text)
    return text.replace(r'\bibliography{../references}', r'\bibliography{references}')


def main():
    shutil.rmtree(OUT, ignore_errors=True)
    for sub in ('sections', 'results', 'tables', 'figures'):
        os.makedirs(os.path.join(OUT, sub))
    main_tex = rewrite(open(os.path.join(V3, 'main.tex')).read())
    open(os.path.join(OUT, 'main.tex'), 'w').write(main_tex)
    for name in ('sn-jnl.cls', 'sn-mathphys-num.bst'):
        shutil.copy(os.path.join(V3, name), OUT)
    used_text = main_tex
    for name in sorted(os.listdir(os.path.join(V3, 'sections'))):
        text = rewrite(open(os.path.join(V3, 'sections', name)).read())
        open(os.path.join(OUT, 'sections', name), 'w').write(text)
        used_text += text
    # Only the cited entries, so that no uncited entry (such as the authors' own earlier
    # preprint) travels with the anonymised source.
    cited = {k.strip() for group in re.findall(r'\\cite[pt]?\{([^}]*)\}', used_text)
             for k in group.split(',')}
    bib = open(os.path.join(ROOT, 'references.bib')).read()
    entries = re.findall(r'(@\w+\{([^,]+),.*?\n\})', bib, re.S)
    kept = [text for text, key in entries if key.strip() in cited]
    missing = cited - {key.strip() for _, key in entries}
    if missing:
        sys.exit('cited but not in references.bib: ' + ', '.join(sorted(missing)))
    open(os.path.join(OUT, 'references.bib'), 'w').write('\n\n'.join(kept) + '\n')
    for name in re.findall(r'\\input\{results/([^}]+)\}', used_text):
        shutil.copy(os.path.join(ROOT, 'results', name + '.tex'), os.path.join(OUT, 'results'))
    for name in re.findall(r'\\input\{tables/([^}]+)\}', used_text):
        shutil.copy(os.path.join(ROOT, 'tables', name + '.tex'), os.path.join(OUT, 'tables'))
    for name in re.findall(r'\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}', used_text):
        shutil.copy(os.path.join(ROOT, 'figures', name + '.pdf'), os.path.join(OUT, 'figures'))
    for cmd in (['pdflatex', '-interaction=nonstopmode', 'main'], ['bibtex', 'main'],
                ['pdflatex', '-interaction=nonstopmode', 'main'],
                ['pdflatex', '-interaction=nonstopmode', 'main']):
        done = subprocess.run(cmd, cwd=OUT, stdout=subprocess.DEVNULL)
        if done.returncode != 0:
            sys.exit(f'the packed source did not build: {" ".join(cmd)} '
                     f'exited with {done.returncode} (see {OUT})')
    if not os.path.exists(os.path.join(OUT, 'main.pdf')):
        sys.exit('the packed source did not build')
    keep = ('.tex', '.cls', '.bst', '.bib', '.pdf', '.bbl')
    with zipfile.ZipFile(ZIP, 'w', zipfile.ZIP_DEFLATED) as z:
        for dirpath, _, filenames in os.walk(OUT):
            for name in sorted(filenames):
                if name.endswith(keep) and name != 'main.pdf':
                    path = os.path.join(dirpath, name)
                    z.write(path, os.path.relpath(path, OUT))
    print('wrote', ZIP)


if __name__ == '__main__':
    main()
