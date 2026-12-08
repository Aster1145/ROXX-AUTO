# Build manual (LaTeX)

`roxx_master_manual.tex` is the single beginner-facing document: what the aircraft
is, every part with its mass and reason, the frame tree, the build order, the
software stack, and — importantly — what is *proven* and what is *not*.

## Build the PDF

Any standard LaTeX installation works. Nothing is downloaded at build time and
the source references no external images: every diagram is TikZ and every
photograph-shaped thing is a table, so the file is self-contained.

```bash
cd docs/build_manual
pdflatex roxx_master_manual.tex      # twice, for the table of contents
pdflatex roxx_master_manual.tex
```

Or, equivalently:

```bash
latexmk -pdf roxx_master_manual.tex
tectonic roxx_master_manual.tex
```

Packages used: `lmodern`, `geometry`, `amsmath`, `booktabs`, `longtable`,
`array`, `tabularx`, `enumitem`, `fancyhdr`, `titlesec`, `xcolor`, `tikz`
(libraries `arrows.meta`, `positioning`, `calc`, `shapes.geometric`, `fit`,
`backgrounds`), `listings`, `caption`, `subcaption`, `hyperref`. All ship with
TeX Live and MiKTeX.

## Where the numbers come from

**Do not edit numbers in the `.tex` by hand to make them agree with something
else.** Every figure is quoted from a file, and Appendix B of the manual lists
which file for which number:

| Number | Source |
|---|---|
| airframe dimensions, tip gap, duct wall | `tools/roxx_airframe.py` |
| CAD measurements | `hardware/cad/measurements.json` |
| mass, cost, endurance | `hardware/bom/bom.csv` via `tools/check_bom.py` |
| transforms | `ros2_ws/src/roxx_bringup/config/global_frames.yaml` |
| score model | `roxx_core/roxx_core/scoring.py` |
| watchdog thresholds | `roxx_watchdog_rs/src/rules.rs` |
| what is proven / not proven | `docs/validation_plans.md` |

If the manual and a source file disagree, the source file is right and the manual
is stale.

## Status honesty

The manual states plainly that the aircraft has not flown and that 600/600 is a
model output. That is deliberate and should stay: a build manual that hides it
is how people build the wrong thing confidently.
