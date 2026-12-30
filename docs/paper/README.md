# Building the technical note

[Read the PDF](../../output/pdf/dodge-planning.pdf) · [Read on GitHub](../dodge-planning.md) · [Audit the results](../pilot/)

The source is [dodge-planning.tex](dodge-planning.tex). The paper uses pdfLaTeX, BibTeX, New TX, TikZ, `algorithm`, `algpseudocode` and `natbib`. From this directory run

```sh
pdflatex -no-shell-escape -halt-on-error dodge-planning.tex
bibtex dodge-planning
pdflatex -no-shell-escape -halt-on-error dodge-planning.tex
pdflatex -no-shell-escape -halt-on-error dodge-planning.tex
```

Inspect the five pages before copying the finished PDF to `output/pdf/` at the repository root. [references.bib](references.bib) links each title to the corresponding paper.

## Reading the figures

[Figure 1](recording.tex) uses a separate Shatters recording. Both panels put the first player position at the origin. Positive x points right and positive y points down. The left panel draws 42 ordinary projectile records with visible centers in the initial 11-by-11 tile square, excluding beams and shots flagged harmless. Each row of [shots.tex](shots.tex) gives x, y and the two components of the forecast displacement over the next 100 ms. Arrows can overlap or extend outside the square. The first observation carried the limited flag.

The right panel uses all 17 observations in [track.dat](track.dat). Its columns are elapsed milliseconds, player x and y in tiles, the two components of the current command and the minimum sampled box clearance in tiles across recorded ordinary threats. The last column uses the larger absolute coordinate difference minus the shot half-width. It measures separation at a single instant. Connecting samples helps the eye follow movement. The line traces sampled positions. It leaves the exact motion between samples unknown.

[Figure 2](crossing.tex) plots the first 300 ms of the [two-shot example](../../examples/two_shots.cpp). Each shaded interval extends 25 ms to either side of the column crossing. The player reaches 0.375 tiles by 200 ms on all three moving paths. Run the `two_shots` CTest target to verify position and contact counts for each launch time. The earlier [single-crossing sketch](../timing.svg) illustrates the first shot alone.

The PNGs in this directory are GitHub previews of the two vector plates. To regenerate them from this page layout with Poppler, run the following commands beside the newly compiled PDF and check the crop if fonts or page breaks change.

```sh
pdftoppm -scale-to 2700 -x 284 -y 1490 -W 1510 -H 770 -f 1 -l 1 -png -singlefile dodge-planning.pdf shatters
pdftoppm -scale-to 2700 -x 284 -y 1080 -W 1510 -H 538 -f 2 -l 2 -png -singlefile dodge-planning.pdf crossing
```

## Check the numbers

From the repository root run `python docs/pilot/audit.py` with Python 3.8 or newer. The script checks all seven caps against the same 316 starting states, the four outcome groups at cap 128 and the 66 contacts that the extra pass could never change. The table covers the earlier 14a experiment. The public 1.5.0 source supplies the implementation described in Algorithm 1 and the fixed-control example.
