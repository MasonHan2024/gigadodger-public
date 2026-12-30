# GigaDodger

GigaDodger plans short routes through moving hazards. It also models the decisions around a run, including when to regroup, wait at a portal, or give up on a route because the next tile is unknown.

**[Failure Analysis of a Real-Time Projectile-Avoidance Planner](output/pdf/failure-analysis.pdf)**

In 800 recorded health declines, the number of plans predicting a hit fell from 229 to 101 over the half-second before the last observation showing the previous health value. The paper traces those changes through individual dodges and compares controllers in 1,050 simulated scenes. The [data and analysis](docs/failure-analysis/) include paired outcomes and a [breakdown of recorded clips by map](docs/failure-analysis/maps.tsv).

**Technical note · [When does extra search change a dodge?](docs/dodge-planning.md)**

[Read the PDF](output/pdf/dodge-planning.pdf) · [LaTeX and figures](docs/paper/) · [Anonymized decisions and analysis](docs/pilot/)

In a pilot on 316 recorded starting states, a second search pass lowered the route score in 28 cases at a cap of 128 proposals. It changed nine opening moves and reduced predicted contacts in two cases. The note explains why the other score improvements could leave the player moving in exactly the same direction.

This repository is the **offline source snapshot** of the 1.5.0 planner and queue, with the December 30 health-accounting correction. It includes two standalone C++ examples and a JavaScript simulation suite. They run without a game installation, account, network connection, or external dataset.

## Try the crossings

A projectile starts three tiles to the left of a stationary player and travels at ten tiles per second. In 300 ms its center will cross the player's starting point. [The example](examples/crossing.cpp) evaluates standing still, then asks all eight presets for a route from the same snapshot.

From a Visual Studio 2022 x64 developer prompt with CMake 3.20 or newer, run

```sh
cmake -S . -B build
cmake --build build --config Release --parallel 1
ctest --test-dir build -C Release --output-on-failure
```

Run `build\Release\crossing.exe` with the Visual Studio generator. With Ninja, configure with `-G Ninja -DCMAKE_BUILD_TYPE=Release` and run `build\crossing.exe`.

The example prints the predicted contact count and first movement vector. The vector's length is the fraction of full speed. In the Windows test run, staying put produced one modeled contact. All eight presets found a path with zero modeled contacts. This small case checks that the solver responds to a crossing. It cannot rank the presets by survival rate.

The [two-shot example](examples/two_shots.cpp) reproduces Figure 2 in the paper. Run `two_shots.exe` from the same build directory to see how a 50 ms tap and a 200 ms slow step can reach the same spot while meeting different shots. The example checks all eight outcomes through the planner’s route evaluator.

## Explore the decisions

| Question | Start here |
| --- | --- |
| How does the search compare paths? | [Planner interface](src/features/movement/complexad/ComplexADCore.h) and [solver](src/features/movement/complexad/ComplexADCore.cpp) |
| What changes with smaller steps or earlier turns? | [Preset definitions](src/features/movement/complexad/ComplexADTrials.h) and [crossing tests](tests/presets.cpp) |
| When can a route move away from the goal to go around a wall? | [Corridor search](queue/corridor.mjs) and [routing tests](tests/routing.test.mjs) |
| Which observations are enough to finish a run? | [Completion evidence](queue/completion.mjs) and [counterexamples](tests/completion.test.mjs) |
| Can a requested heal make a dangerous state appear safe? | [Health decision](health/decision.mjs) and [burst regression](tests/health.test.mjs) |

### Movement model

The input contains a 65 × 65 tile neighborhood and sampled projectile positions. The solver evaluates four movement segments over a horizon of up to two seconds. Samples are 25 ms apart. An additional 1.2-second check asks whether the route still has a way out. A caller can set a deadline or leave it unset for offline evaluation.

| Preset | Change to the base search |
| --- | --- |
| A | Baseline |
| B | Add eight quarter-speed opening moves |
| C | Add eight half-speed directions on later segments |
| D | Allow the first turn after 75 ms |
| E | Favor continuity with the previous heading |
| F | Remove the penalty for turning between segments |
| G | Combine B and C |
| H | Combine B and E |

### Queue and health

The queue uses a host supplied by the caller. The [integration tests](tests/integration.test.mjs) provide a simulated roster, map, clock, and inventory. The route model covers 15 destination profiles. It can use prior observations to find a corridor, but the next step must still be visible and passable.

The health model separates ordering a potion from observing a heal. Pending orders can reduce duplicate requests. They add zero HP to a survival decision. An inventory change alone cannot establish how much health was restored.

Run all JavaScript tests with Node.js 22. No package installation is needed.

```sh
node --test --test-concurrency=1 tests/*.test.mjs
```

## Scope and verification

The public tree contains the planner, a selection of its synthetic tests, the queue state machine and an isolated form of the health decision. It leaves out the live client, process hooks, network adapters, game assets, generated item tables, accounts, and recordings. Feed names in the queue are labels for simulated inputs. The public item tables contain only examples.

[Verification notes](docs/verification.md) cover the source boundaries and what the tests establish. This project incorporates code from Realm Engine free by Evergreen-Techworks under the [MIT license](LICENSE).
