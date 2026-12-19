# MSc thesis

The MSc thesis for the College of Information Engineering, Al-Nahrain University, drafted in LaTeX from the journal paper in [`../paper/`](../paper), the code and the simulation results.

## Build

From the repository root, with XeLaTeX, the TeX Gyre fonts and the Amiri Arabic font installed (see the `thesis` job in `.github/workflows/ci.yml` for the Ubuntu packages):

```bash
latexmk -xelatex thesis/main.tex
```

XeLaTeX is needed for the Arabic abstract and title page at the end.

## Layout

| Path | Content |
| --- | --- |
| `config.tex` | Title, names, department, degree and dates. Values marked CHECK need confirming with the college. |
| `frontmatter/` | Title page, verse, certifications, declaration, dedication, acknowledgements, abstract, publications, abbreviations, symbols. |
| `chapters/` | The six chapters. |
| `backmatter/` | Appendices and the Arabic abstract and title page. |
| `thesis-extra.bib` | References used only by the thesis. The paper's references come from `../paper/references.bib`. |

Figures and the two result tables are taken from `paper/figures/`, `paper/tables/` and `docs/images/`, so they stay in step with the paper when the experiments are rerun.

## Placeholders

`\placeholder{...}` prints its text in red brackets. It marks every value that is not backed by real results yet (above all the faculty robot's measured parameters) and every item the author must fill in or check. Search the sources for `\placeholder` before submitting, and set `\showplaceholdersfalse` in `main.tex` to hide the marks.
