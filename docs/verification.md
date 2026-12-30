# Verification notes

## Public snapshot

The C++ source came from the planner inputs for GigaDodger 1.5.0. Twenty-four source files were checked against the native build manifest before export. The standalone version drops the client precompiled header, retains the one constant needed from the larger threat catalog, and omits the runtime reader declarations from the weapon profile. Comment cleanup removed incident identifiers and internal notes.

The queue modules came from the installed 1.5.0 script. An in-memory host and inert services replace local file readers and game integration. Generated catalogs are outside this snapshot. The health module expresses the December 30 decision as a function of explicit inputs so tests can run without a proxy. Tests of this function do not validate network delivery or a live inventory transition.

## Test coverage

| Suite | Observed result | What it checks |
| --- | ---: | --- |
| C++ crossing example | Passed | Stationary control and eight proposed moves |
| C++ two-shot example | 8 fixed routes and 16 free solves passed | Position and hit counts for fixed commands, then all eight presets on both scenes |
| C++ preset tests | 124 passed | Candidate directions, turn timing, trial settings, movement scale and crossing decisions |
| C++ follow and route tests | 47 + 28 passed | Anchor selection, support radius, manual control, tile uncertainty and route geometry |
| Node.js tests | 133 passed | Routing, run completion, integration with simulated hosts and health accounting |

The validation machine ran Windows x64, MSVC 2022, CMake with Ninja, and Node.js 22.20.0. C++ checks ran with one search core. The test totals describe the files included here. Private replay suites, native client integration, network delivery, live combat and other operating systems remain outside these results.

## Reading the results

A forecast depends on the supplied state. Missing hazards, observation delay, incorrect radii and timing errors can change the real outcome even when a simulated route has no contacts. Comparing routes on a single crossing gives no evidence of general improvement over the baseline. For a useful comparison, hold the input states and compute budget fixed and report both contact counts and deadline misses.
