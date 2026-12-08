# ME696 final report: NeurIPS-style and IEEE conference format

Both LaTeX manuscripts share the same scientific content in `manuscript.tex` and figures in `figures/`.

## Deliverables

- `ME696_Report_NeurIPS_Style.pdf`: **8 pages**, 10pt single-column NeurIPS-like layout, compiled successfully. The official `neurips_2026.sty` was not available in this environment; the source automatically uses that file *if you place it in `NeurIPS/`*. Otherwise it uses matching page dimensions/type settings. This output is **NeurIPS-style**, not an official template-certified submission.
- `ME696_Report_IEEE_Conference.pdf`: **4 pages**, compiled using the installed **IEEEtran** `conference` class (2 columns).
- `NeurIPS/main.tex` and `IEEE/main.tex`: editable entry points.
- `manuscript.tex`: common report content; edit once for both formats.
- `figures/`: report figures from existing model, CAD and geometry archives.

## Compile from extracted package folder

```sh
cd NeurIPS
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex

cd ../IEEE
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

You can also upload the entire extracted package to Overleaf and compile `NeurIPS/main.tex` or `IEEE/main.tex` (select each file as main). `IEEEtran.cls` must be available. The NeurIPS entry point accepts the official `neurips_2026.sty` if placed alongside it; that may change pagination.

## Before submission

Replace generic team/affiliation metadata with verified contributors, add public website URL, check final CAD/figure captions and actual hardware against as-built records, and confirm references.

These papers **do not** claim a successful 1.85 mm obstacle crossing, verified matched model-vs-experiment error, or an accuracy benefit that was not measured. Website is a model-trajectory replay, not a new predictive solve for arbitrary user parameters.

NeurIPS format reference: https://www.overleaf.com/latex/templates/formatting-instructions-for-neurips-2026/bjdwqfdkyftc
IEEE official template gallery: https://www.overleaf.com/org/ieee

The files are **course-report formatting examples**, not claims of conference affiliation or acceptance.
