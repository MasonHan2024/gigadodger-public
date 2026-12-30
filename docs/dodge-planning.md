# When does extra search change a dodge?

*GigaDodger · Technical note · Draft, 30 December 2026*

[Two-page PDF](../output/pdf/dodge-planning.pdf) · [Planner source](../src/features/movement/complexad/ComplexADCore.cpp) · [Replay table and analysis](pilot/)

## 1. Planning problem

Given a snapshot $s$ of terrain, hazard forecasts and player input, choose $H$ movement commands $U=(u_0,\ldots,u_{H-1})$. Each $u_k$ gives a direction and fraction of full speed. The state $x_k$ stores position $p_k$ in tiles, previously counted shots and any movement restrictions. We want a low-cost route that still leaves room to escape.

$$
\begin{aligned}
\min_{U}\quad & J_s(U)=C_{\mathrm{hazard}}(U)+C_{\mathrm{steering}}(U)+V_s(x_H) \\
\text{subject to}\quad &x_0=x_{\mathrm{obs}},\quad x_{k+1}=F_s(x_k,u_k,k),\quad \lVert u_k\rVert_2\leq 1.
\end{aligned}
$$

In free motion, $p_{k+1}=p_k+v\Delta t\,u_k$ at speed $v$ with $\Delta t=25$ ms. The [default horizon](../src/features/movement/complexad/ComplexADTypes.h#L41-L45) is 1.2 s and the maximum is 2 s. Terrain can slow, block or carry the player. Hazard cost includes predicted damage, enemy proximity and dangerous floor. Steering cost includes disagreement with input, turns and goal tracking. The terminal cost $V_s$ estimates the additional danger of continuing from the endpoint.

These terms group the [implemented costs](../src/features/movement/complexad/ComplexADCore.cpp#L1683-L1689). The solver compares a finite set of routes and applies additional rules for player input and safety. In receding-horizon control [\[1\]](https://web.stanford.edu/class/ee364b/lectures/mpc_slides.pdf#page=11), only the opening command is executed before replanning. **How often does lowering the score change that command?**

## 2. Timing changes the answer

For an ordinary projectile with center $q_j(t)$, effective half-width $h_j$ and active interval $I_j$, the [swept box test](../src/features/movement/complexad/ComplexADTypes.h#L91-L105) checks relative motion between samples. With linear interpolation, contact occurs when

$$
\min_{t\in I_j}\lVert p(t)-q_j(t)\rVert_\infty\leq h_j.
$$

Consider a player moving upward from the origin at up to 7.5 tiles/s. A shot travels horizontally at 10 tiles/s, crosses the origin at 100 ms and has a half-width of 0.25 tiles. It can touch the player's vertical line from 75 to 125 ms.

![Displacement against time. The full-speed tap clears the danger rectangle before 75 ms. Quarter speed crosses it. Both finish at 0.375 tiles.](timing.svg)

A 50 ms full-speed tap and 200 ms at quarter speed both move 0.375 tiles. At 100 ms the tap has cleared the shot, while the slower player has moved only 0.1875 tiles. These are constructed controls. The distinction echoes two ideas in prior work. Safe Interval Path Planning [\[2\]](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf) asks when a location is free. Talakat [\[3\]](https://arxiv.org/abs/1806.04718) separates planning ability from execution precision in bullet-hell games.

## 3. How ComplexAD searches

1. **Try the player's input.** If the [input checks](../src/features/movement/complexad/ComplexADCore.cpp#L4341-L4423) pass, keep it. Otherwise consider standing still, 16 compass headings at full and half speed, and directions suggested by the scene. [Preset B](../src/features/movement/complexad/ComplexADTrials.h) adds eight quarter-speed openings.
2. **Search four legs.** The [usual split](../src/features/movement/complexad/ComplexADCore.cpp#L2974-L2988) is 10%, 20%, 30% and 40% of the horizon. Rank moving openings by continuing straight at full speed after the first leg. [Beam search](../src/features/movement/complexad/ComplexADCore.cpp#L4843-L4990) [\[4\]](https://m.aaai.org/Papers/ICAPS/2005/ICAPS05-010.pdf) retains up to 16 prefixes and tries turns. This pruning can discard a useful sidestep if it only works with an immediate turn.
3. **Check the exit.** For leading routes, [simulate continuations](../src/features/movement/complexad/ComplexADCore.cpp#L1643-L1681) for up to 1.2 additional seconds. Candidates include stopping, a supplied path and up to eight headings. The cheapest tested continuation contributes to the score.

Jung, Estornell and Everett [\[5\]](https://proceedings.mlr.press/v283/jung25a.html) require a backup route to a safe set from **every** nominal state. Their solver nests two searches based on model predictive path integral control (MPPI) [\[6\]](https://arxiv.org/abs/1509.01149). Our endpoint check is weaker. A route can score well and still pass through a state with no escape.

## 4. An offline pilot

An earlier experimental build (14a) ran preset B on 316 selected, sometimes overlapping snapshots. An optional pass tried alternate turns, speeds and stops on routes it could rescore exactly. Replacements had to lower cost without increasing predicted contacts or advancing the first contact. We varied the cap on completed proposals per start without a clock deadline. Unlike ARA* [\[7\]](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html), this search has no bound on how far its answer is from optimal.

| Cap | Proposals tried in total | Lower score | Changed command | Fewer contacts | Total predicted contacts |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 0 | 0 | 0 | 0 | 85 |
| 8 | 760 | 4 | 3 | 2 | 83 |
| 24 | 2,280 | 12 | 3 | 2 | 83 |
| 72 | 6,840 | 17 | 6 | 2 | 83 |
| 128 | 11,076 | 28 | 9 | 2 | 83 |
| 512 | 11,100 | 28 | 9 | 2 | 83 |
| 4,096 | 11,100 | 28 | 9 | 2 | 83 |

The middle three columns count starts relative to the baseline. A command changed when the squared difference between output vectors exceeded $10^{-6}$. At cap 128, **19 of 28 score improvements left the first move unchanged**. Both contact reductions appeared by cap 8. Case 107 went from two contacts to one, and case 154 from one to zero. No start used more than 149 proposals.

## 5. Which contacts could extra search affect?

Of 61 starts with predicted contacts, only 15 reached refinement. The planner flagged 29 of the other 46 as having limited data. The remaining 17 returned no plan in the fixed four-leg form the pass required. Of the 95 starts rescored, 80 already had zero predicted contacts.

Let $E$ be the rescored starts and $H_i(b)$ the predicted contacts at start $i$ with cap $b$. The pass leaves every start outside $E$ unchanged. For this sample, even perfect refinement on $E$ would leave

$$
\sum_i H_i(b)\ \geq\ \sum_{i\notin E}H_i(0)=66\quad\text{of the original 85 contacts.}
$$

That floor comes from the eligibility rules. It says nothing about whether the player could have avoided those shots. The pilot measured forecasts on fixed snapshots, with no subsequent player movement or enemy response. It cannot establish a survival benefit.

**Next experiment.** Give two planners the same number of evaluations. Have one refine the current winner and the other reserve a trial for each distinct opening move before pruning. Execute the commands against the same moving hazards and count completed crossings without contact.

### Check the result

Run `python docs/pilot/audit.py` to recompute the table and bound from [anonymized decisions](pilot/decisions.csv). The [methods](pilot/README.md) describe sampling and exclusions. The current public planner is version 1.5.0. Its [crossing example](../examples/crossing.cpp) checks one shot against eight presets. Replaying the earlier experiment would also require the original trajectories and experimental build.

## References

1. S. Boyd. [Model Predictive Control](https://web.stanford.edu/class/ee364b/lectures/mpc_slides.pdf#page=11). Stanford EE364b, MPC lecture.
2. M. Phillips and M. Likhachev. [SIPP: Safe Interval Path Planning for Dynamic Environments](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf). ICRA, 2011.
3. A. Khalifa, S. Lee, A. Nealen and J. Togelius. [Talakat: Bullet Hell Generation through Constrained Map-Elites](https://arxiv.org/abs/1806.04718). 2018.
4. R. Zhou and E. A. Hansen. [Beam-Stack Search: Integrating Backtracking with Beam Search](https://m.aaai.org/Papers/ICAPS/2005/ICAPS05-010.pdf). ICAPS, 2005.
5. L. Jung, A. Estornell and M. Everett. [Contingency Constrained Planning with MPPI within MPPI](https://proceedings.mlr.press/v283/jung25a.html). L4DC, 2025, §2, Eq. 1.
6. G. Williams, A. Aldrich and E. Theodorou. [Model Predictive Path Integral Control using Covariance Variable Importance Sampling](https://arxiv.org/abs/1509.01149). 2015.
7. M. Likhachev, G. J. Gordon and S. Thrun. [ARA\*: Anytime A\* with Provable Bounds on Sub-Optimality](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html). NeurIPS, 2003.
