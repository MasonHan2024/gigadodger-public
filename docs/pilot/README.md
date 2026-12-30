# Reading the replay table

Run `python docs/pilot/audit.py` from the repository root with Python 3.8 or newer. The script recomputes [the note’s](../dodge-planning.md) results from the recorded decisions. No game, external dataset or additional packages are needed.

## What the rows represent

An experimental build based on release 14a ran preset B, which adds quarter-speed openings, on 316 recorded starting states. Before each run the harness reset internal planner memory while retaining the previous route and input fields in the snapshot. It compared seven budgets against a separate pass with refinement disabled. The comparison ran on one search core without a wall-clock cutoff. Each positive budget used the same candidate order up to the cap. A pass could stop early.

The sample mixed 223 starts from incident windows with 93 starts sampled at least 800 ms apart in one Moonlight Village window. That window required at least one shot and a recorded dodge or predicted hit decision. Invalid grids, beam snapshots and snapshots with more than 25 terrain records were excluded. Starts can overlap in time and trajectory. This was a selected sample.

The replay used forecast positions saved at 0, 100, 250 and 500 ms. It interpolated linearly between available positions and extrapolated along the last segment beyond the final position. It held a lone position fixed and skipped a shot with no positions. Forecast errors can grow with the horizon.

The published table keeps numeric decision fields and replaces the original recording identifiers with consecutive case numbers. It omits trajectories, player data and the private replay harness. The public C++ planner is a later snapshot. The table supports reanalysis of earlier decisions only.

| Column | Definition |
| --- | --- |
| `case` | Anonymous index of a starting state. Compare the same index across caps. |
| `limit` | Maximum fully evaluated proposals in the optional pass. Zero disables it. |
| `limited` | Input snapshot carried the limited-data flag. |
| `fixed` | Baseline flagged its four-leg plan as complete and replayable in the fixed-plan representation. |
| `audit` | The pass reproduced the baseline’s cost, contact count, first contact time and minimum margin exactly. |
| `tried` | Completed proposals, excluding prefixes discarded early. |
| `wins` | Accepted replacements. Count a start once if this is positive. |
| `baseCost`, `cost` | Total internal score before and after the optional pass. Lower is better. |
| `baseHits`, `hits` | Predicted contact counts before and after the optional pass, including the continuation check. |
| `changed` | Squared Euclidean difference between the two first command vectors exceeded 0.000001. |

## Selection and guardrails

The pass required a complete fixed plan and excluded limited observations, some special movement goals, direct input handoffs and stale or incomplete searches. A proposed replacement had to lower total cost by more than 0.001. It could neither increase the contact count nor move the first contact earlier. The code also guarded hit, enemy, ground, continuation, following, goal, wall and space costs. With equal contact counts, it protected minimum clearance and input alignment. The counts therefore measure how often the pass found an acceptable improvement under these rules. They cannot measure the risk of changing those rules.

The analysis groups skipped starts with predicted contacts by checking the limited flag first. Some limited starts also lacked a fixed plan. The grouping counts each start once and does not tell us what would have happened had a guard been removed.
