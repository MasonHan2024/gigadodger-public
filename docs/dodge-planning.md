# When does extra search change a dodge?

*GigaDodger · Technical note · 30 December 2026*

[Five-page PDF](../output/pdf/dodge-planning.pdf) · [LaTeX and figures](paper/) · [C++ example](../examples/two_shots.cpp) · [Replay data and audit](pilot/)

The first command in Figure 1 was to stand still. Just 59 ms later the planner chose to move down and right. By 258 ms it was steering left. How much time should a planner spend improving a turn the player may never take?

We replayed **316 starting states**. An extra search pass found cheaper routes in 28 cases, changed the opening command in nine and reduced predicted contacts in two.

![On the left, 42 shots near the player. On the right, recorded positions show a step down and right, a cut to the left, a pause and a second move left.](paper/shatters.png)

*Figure 1. The Forgotten King’s patience phase in the Shatters.* Arrows show the first 100 ms of forecast displacement. The enlarged square connects 17 recorded player positions over 992 ms. The initial observation was incomplete. The planner counted 446 [segment simulations](../src/features/movement/complexad/ComplexADCore.cpp#L1494-L1496). A route may require several simulations.

## 1. The decision at each update

In *Realm of the Mad God*, players steer between projectiles while trying to stay in range of a target or keep up with a group. Let $s$ be one observation of the terrain, hazard forecasts and player input. Choose a sequence $U=(u_0,\ldots,u_{H-1})$ of velocity commands. The direction of $u_k$ gives the heading. Its length gives the fraction of full speed.

$$
\begin{aligned}
\underset{U}{\operatorname{minimize}}\quad
  & J_s(U)=C_{\mathrm{hazard}}(U)+C_{\mathrm{steering}}(U)+V_s(x_H)\\
\text{subject to}\quad
  & x_0=x_{\mathrm{obs}},\quad x_{k+1}=F_s(x_k,u_k,k),\quad \lVert u_k\rVert_2\le 1.
\end{aligned}
$$

The state $x_k$ includes position $p_k$, movement restrictions and shots already counted as hits. On open ground, $p_{k+1}=p_k+v\Delta t\,u_k$, where $v$ is measured in tiles per second and $\Delta t=25$ ms. Walls, conveyors and terrain speed enter through $F_s$. The [default horizon](../src/features/movement/complexad/ComplexADTypes.h#L41-L45) is 1.2 seconds, with a maximum of two seconds.

The equation groups the [implemented costs](../src/features/movement/complexad/ComplexADCore.cpp#L1683-L1689). A route pays for damage, enemy proximity and unsafe floor, as well as turns and departures from the intended course. The last term estimates the danger of leaving the endpoint. ComplexAD samples a finite set of routes. It can revise the remainder at the next observation, the receding-horizon principle described by [Mayne and colleagues (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9).

## 2. A tap and a slow step

For an ordinary shot with center $q_j(t)$ and effective half-width $h_j$, the [swept box test](../src/features/movement/complexad/ComplexADTypes.h#L91-L105) detects overlap between samples. With linear relative motion during the active part $I_j$ of a step, contact occurs when

$$
\min_{t\in I_j}\lVert p(t)-q_j(t)\rVert_\infty\le h_j.
$$

At 59 ms in Figure 1 one shot was 0.5822 tiles left and 0.4885 tiles down. Its half-width was 0.5, leaving just 0.0822 tiles at that instant. Checking only the endpoints can miss a crossing in between. [Phillips and Likhachev (2011)](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf) store the time intervals during which a location is clear. Here we check the relative motion of the player and shot directly.

### A crossing we can reproduce

The player starts at the origin and moves along positive $y$ at up to 7.5 tiles/s. Two shots move horizontally at 10 tiles/s, crossing the player's column at $y=0$ and $y=0.75$. A half-width of 0.25 gives each a contact window of 25 ms on either side of its crossing time. The second shot crosses at 250 ms. We move only the first.

![Time in milliseconds against displacement in tiles. In A the quarter-speed line crosses the first contact window. In B it clears the window, then continuing at full speed crosses the second.](paper/crossing.png)

*Figure 2. Position against time.* The horizontal axis is elapsed time in ms. The vertical axis is displacement in tiles. Touching a shaded rectangle means contact. The orange path branches from the dashed one at 200 ms.

| Command | Position at 200 ms | A, first shot at 100 ms | B, first shot at 175 ms |
| --- | ---: | ---: | ---: |
| Stay still | 0 | 1 contact | 1 contact |
| Full speed for 50 ms, then stop | 0.375 | 0 | 0 |
| Quarter speed for 200 ms, then stop | 0.375 | 1 | 0 |
| Quarter speed for 200 ms, then full speed | 0.375 | 2 | 1 |

In A the slow step has covered just 0.1875 tiles at 100 ms. The tap has already cleared the shot. In B the slow step clears it too. Accelerating at 200 ms then puts the player directly in the second shot. Stopping avoids both.

The [eight cases](../examples/two_shots.cpp) run through `Core::Evaluate` with fixed commands. The tap uses a two-step override. The test establishes which routes work. Whether the planner finds them is a separate question.

## 3. Which openings survive the search?

The [input check](../src/features/movement/complexad/ComplexADCore.cpp#L4341-L4423) can leave the player in control. Otherwise one branch of the solver builds routes in four legs. At a two-second horizon the usual legs last 200, 400, 600 and 800 ms.

- **Openings.** Try waiting and 16 headings at full and half speed. Input, the previous route and nearby hazards can suggest other moves. Preset B offers eight quarter-speed openings. The solver [caps the list and removes near-duplicates](../src/features/movement/complexad/ComplexADCore.cpp#L4712-L4804).
- **Later legs.** Try waiting and eight full-speed headings. If the previous command moved, also try repeating it, following its heading at full or half speed, and rotating the full-speed heading by ±22.5°. Presets can add options.

**Algorithm 1. [Four-leg beam search](../src/features/movement/complexad/ComplexADCore.cpp#L4843-L4990), uninterrupted case.** The beam holds up to `w` partial routes. The routine returns a candidate for the outer solver.

```text
P ← empty list
for each opening a
    p ← extend(initial state, a, leg 1)
    r ← continue p straight at full speed, or wait if a is zero
    append p to P with ranking key cost(r)
end for
B ← select openings(P, w)

for i in 2, 3, 4
    Q ← empty list
    for each prefix p in B
        for each move a available after p
            append extend(p, a, leg i) to Q
        end for
    end for
    sort Q by accumulated cost
    if i < 4
        B ← keep diverse prefixes(Q, w)
    end if
end for

F ← first min(size(Q), max(8, 2w)) routes of Q
for each p in F
    score(p) ← cost(p) + exit cost(p)
end for
return a route in F with lowest score
```

The first ranking uses a coarse simulation to the horizon but keeps only the first leg. A qualifying escape toward open space can replace the last survivor. At intermediate depths at most six survivors can share an opening.

In Figure 2B the solver judges the slow step by the **orange continuation**. The stop can compete only if the opening survives. A poor score for continuing straight can eliminate the move that made stopping possible.

Among the beam candidates, only the finalists receive the [exit check](../src/features/movement/complexad/ComplexADCore.cpp#L1643-L1681). It tries waiting and, if needed, up to eight headings for up to 1.2 more seconds. Contacts on the least threatening continuation tested count against the route. [Jung, Estornell and Everett (2025, Eq. 1c)](https://proceedings.mlr.press/v283/jung25a.html) require a way to reach a safe set from every nominal state. A single endpoint check can miss an earlier stretch where escape was impossible.

The outer solver can also compare fixed routes, the previous plan and grid paths. These have their own exit checks. A deadline can interrupt exploration. The [final command](../src/features/movement/complexad/ComplexADCore.cpp#L4425-L4445) can average the first steps of a grid path, and floor escape rules can adjust it again.

## 4. What a second pass changed

An earlier experimental build, 14a, ran preset B on 223 snapshots from incident windows and 93 from one Moonlight Village sequence. Some observations overlapped. We reset internal memory before each start and retained the recorded input and previous plan. The comparison used one search core without a clock deadline.

After baseline selection, a second pass tried stops, speeds, headings and earlier first turns. It could vary all four legs. To qualify, a route had to reproduce its score, contact count, first contact time and minimum clearance exactly on resimulation. Each accepted change had to reduce cost by more than 0.001 without adding contacts or moving the first one earlier. The [methods](pilot/README.md) detail the other safeguards.

| Cap per start | Total proposals | Lower cost | New command | Fewer contacts | Total contacts |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 0 | 0 | 0 | 0 | 85 |
| 8 | 760 | 4 | 3 | 2 | 83 |
| 24 | 2,280 | 12 | 3 | 2 | 83 |
| 72 | 6,840 | 17 | 6 | 2 | 83 |
| 128 | 11,076 | 28 | 9 | 2 | 83 |
| 512 | 11,100 | 28 | 9 | 2 | 83 |
| 4,096 | 11,100 | 28 | 9 | 2 | 83 |

The middle three columns count starts relative to the baseline. A new command means the squared distance between the returned vectors exceeded $10^{-6}$. At cap 128 the pass accepted 41 replacements across 28 starts. A route could improve several times.

| Outcome at cap 128 | Starts | Example |
| --- | ---: | --- |
| No accepted improvement | 67 | |
| Lower cost, same command | 19 | Case 101 fell from 1329.15 to 1326.51 with one contact either way. |
| Different command, already clear | 7 | Case 180 forecast zero contacts with either move. |
| Different command, fewer contacts | 2 | Case 107 went from two to one. Case 154 went from one to zero. |

Both contact reductions appeared within eight proposals. Increasing the cap from 128 to 4,096 added just 24 completed evaluations across the whole sample.

## 5. Which contacts could refinement reach?

The 61 starts with predicted contacts accounted for 85 contacts. Only 15 reached refinement. Of the other 46, 29 had limited observations and 17 more lacked a plan in the required form. Meanwhile, 80 of the 95 eligible starts were already clear.

The 15 eligible starts with contacts went from 19 contacts to 17. That accounts for the entire change from **85 = 66 + 19** to **83 = 66 + 17**. The other 66 stayed fixed because the pass never reached them. Their physical avoidability remains unknown.

### What to test next

Spend one extra evaluation per opening before pruning. Score each opening twice, once with the straight continuation and once with a stop. Keep the better score. Ordinary beam search [discards a losing prefix permanently](https://cdn.aaai.org/ICAPS/2005/ICAPS05-010.pdf). To test whether that mattered in Figure 2B, save the slow step’s rank. If it loses its place, force it through and check whether the solver finds the stop.

Hold total search time fixed and report deadline misses. Vary how long a command must be held separately. In [*Talakat*](https://doi.org/10.1145/3205455.3205470), Khalifa and colleagues forced the agent to repeat actions to model limited dexterity and separately varied its thinking time. A 200 ms hold rules out the 50 ms tap before search even starts.

### What the evidence supports

The pilot interpolated forecasts saved at 0, 100, 250 and 500 ms, then extended the last observed segment. An apparent gap can close when the forecast changes. The pilot measured decisions on fixed inputs. It cannot establish a survival benefit.

Run `python docs/pilot/audit.py` to check the arithmetic against the [2,212 saved decisions](pilot/decisions.csv). The [public C++ example](../examples/two_shots.cpp) runs against the later 1.5.0 snapshot. Recreating the 14a search would require the original private recordings and harness.

[Full bibliography](paper/references.bib) · [Rebuild the paper](paper/README.md)
