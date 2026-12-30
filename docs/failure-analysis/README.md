# Failure Analysis of a Real-Time Projectile-Avoidance Planner

[Read the paper](../../output/pdf/failure-analysis.pdf) · [LaTeX source](failure-analysis.tex) · [Bibliography](../paper/references.bib) · [Earlier note on the search algorithm](../dodge-planning.md)

When a player loses health after the planner predicts a clear route, which decision should we inspect? We went back to the original recording windows and repeated the comparison at four times.

## What changed half a second earlier?

We linked all 2,109 logged health declines to their recorded windows. We could compare four predictions with explicit validity and unchanged health in 800 of those windows. The reference is the last sample carrying the old health value. We do not know the actual impact time.

| Forecast 500 ms before the reference | Zero at reference | Positive at reference | Total |
| --- | ---: | ---: | ---: |
| Zero | 528 | 43 | 571 |
| Positive | 171 | 58 | 229 |
| Total | 699 | 101 | 800 |

The difference between 229 and 101 hides changes in both directions. Of the 171 positive readings that became zero, 147 forecast a first contact by the reference time. The remaining 24 forecast one later. The data cannot tell us whether the player escaped the forecast contact or whether it caused the health loss.

The paper also examines a separate refinement experiment on 316 starting states and an instrumented session with 31,038 snapshots and 105,851 update timings. None of these comparisons measures a live survival rate.

## How far can we follow a different route?

The [map index](maps.tsv) covers 1,208 clips from eleven recording sessions, with about eight hours of summed clip durations. The original partition reserved 332 clips from two sessions for checking results. The other 876 came from nine sessions. A session can include several maps, so summing the session column would count some sessions more than once. A clip is a segment of play and can be much shorter than a boss fight. These counts describe the indexed recordings only.

The [paired replay](coverage.tsv) used eight dense clips from the development partition and two perturbations of timing, movement speed and observation per clip. A is the reference and B adds quarter-speed openings. The simulator follows recorded inputs and stops when the player strays eight tiles from the recording. The loss columns compare the same interval for both controllers. They include a ground damage estimate after a 600 ms warm-up and shots that were listed for more than 500 ms. This filter can miss damaging shots. A tie says little about the rest of the encounter when both trajectories leave the recorded area early.

The [two-second runs](closed.tsv) and [single forecasts](open.tsv) cover different generated scenes. Each row holds contact counts for one projectile count and one scene seed. The column named `beam` is the full solver with preset A, which can select a grid path. In the single forecasts, `leg_rescore` evaluates its four saved command vectors and `beam+cma500` starts a local search from those vectors. The local search keeps the better of its result and that rescored route. The two-second runs include only the evolutionary search started from rest.

The two sampling methods retain the candidate with the fewest contacts, breaking ties on cost. Random shooting chooses a stop with probability 0.15 on each leg. Otherwise it draws a uniform heading and either full speed or a uniform fraction of full speed with equal probability. The diagonal evolutionary search samples twelve routes per generation, ranks them by ten million times the contact count plus cost, and updates the distribution from the leading six. It uses 493 or 4,993 route evaluations within the respective caps. The larger run uses a fresh part of the random stream. Both searches restrict each vector to the unit disk. Very small commands can be scored as stops by the evaluator even when the simulator applies the returned vector.

We compare controllers within each density because the generator reuses scene seeds across densities. Figure 5 resamples whole pairs of contact counts within a density. The intervals describe this generator and these controllers. Their runtime budgets and permitted routes differ. The public tables support reanalysis of the saved outcomes, while regenerating the trials would require the original benchmark harness.

## Check the results

From the repository root run

```sh
python docs/failure-analysis/check.py
python docs/failure-analysis/compare.py
python docs/pilot/audit.py
```

The scripts check the incident counts and plotted minimum, recompute the paired simulation intervals and audit the [earlier replay decisions](../pilot/). All use the Python standard library. The [C++ tests](../../examples/two_shots.cpp) exercise eight fixed routes and sixteen unrestricted solves. Run the [CMake test suite](../../README.md#try-the-crossings) to check them.

### What the files contain

- [aggregates.json](aggregates.json) holds group totals, paired counts, timing quantiles and recorder counters. In `common`, four bits represent positive predictions at the reference, then 125, 250 and 500 ms earlier. The paper uses that common sample. The separate `pairs` entries require only two usable observations and each has its own denominator.
- [analyse.py](analyse.py) shows how we produced those totals. It joins the incident labels to saved windows on the end timestamp and both health values. Each earlier reading is the nearest observation within 60 ms of its target, subject to validity and health checks. The per-day grouping uses UTC. A gap of at least five seconds starts a new burst. Timing quantiles use zero-based sorted index `floor(p * n)`.
- [boxes.tex](boxes.tex) and [clear.dat](clear.dat) are player-relative geometry and 94 instantaneous clearance samples for Figure 1. The left panel includes any ordinary threat whose box intersects the plot. The earlier note used centres inside the plot. Coordinates here have positive y up. The projection assumes open ground and the standard leg durations. The initial forecast and the later recorded player positions come from different decisions.
- [passage.tex](passage.tex) draws both panels. The figure's clearance is the maximum absolute coordinate separation minus the recorded box half-width, minimised over ordinary threats at each sample. The separate incident margin comes from the route evaluator and can include safety allowances.

The public files let readers check the paper's arithmetic. Extracting the aggregates again requires the original private logs. The command below illustrates the input layout for a separate run in an empty directory. It writes `aggregates.json` in the working directory.

```sh
python path/to/analyse.py --events events.jsonl --windows "windows/*.jsonl" --session "session/*.jsonl"
```

## Build the PDF

In this directory run pdfLaTeX and BibTeX with the sibling `../paper/references.bib` available.

```sh
pdflatex -no-shell-escape -halt-on-error failure-analysis.tex
bibtex failure-analysis
pdflatex -no-shell-escape -halt-on-error failure-analysis.tex
pdflatex -no-shell-escape -halt-on-error failure-analysis.tex
```

The paper uses New TX, TikZ, PGFPlots, natbib, algorithm and algpseudocode. The published copy is in [output/pdf](../../output/pdf/).
