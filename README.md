# Communication-Aware UAV Formation Control

MATLAB/Octave implementation of communication-aware UAV swarm formation
control with jamming avoidance, a grid path-planning library, and a
benchmark pipeline that produces the results tables and radar figures.

Targets **MATLAB**, and uses **no toolboxes** — base MATLAB only.

## Quick start

```matlab
addProjectPaths();          % puts lib/ on the path

formationSim();             % run the simulation with defaults
runPlannerDemo('aStar');    % plan a path and plot it
```

Run the test suite first if you are picking this up cold:

```
matlab -batch "cd tests; run_all_tests"
```

It returns a non-zero exit code if anything fails, so it drops straight
into CI.

## Reproducing the benchmark

```matlab
run_all_experiments      % 6 algorithms x 5 environments x 5 runs
compute_and_plot_radar   % figures from results_all_runs.csv
```

`run_all_experiments` writes `results_all_runs.csv` and
`results_table2.csv`, and archives a timestamped copy (with the
environment geometry) under `results/`. `compute_and_plot_radar` writes
`radar_data.csv` and PNGs to `figures/`.

## Layout

| Path | What it is |
|---|---|
| `formationSim.m` | The simulation. One parameterised implementation. |
| `Formation_*.m` | Nine named configurations, each a short call into `formationSim`. |
| `aStar.m`, `dijkstra.m`, `breadthFirstSearch.m`, `greedyBestFirstSearch.m` | Planners; thin wrappers over `lib/gridSearch.m`. |
| `thetaStar.m`, `jumpPointSearch.m` | Planners with their own search structure. |
| `PriorityQueue.m` | Binary min-heap used by every search. |
| `runPlannerDemo.m`, `run_*.m` | Demo drivers. |
| `runFormationSim.m` | Benchmark adapter over `formationSim`. |
| `run_all_experiments.m`, `compute_and_plot_radar.m`, `radarChart.m` | Benchmark pipeline. |
| `lib/` | Shared helpers (transforms, geometry, metrics, smoothing). |
| `tests/` | Test suite. |
| `results/baseline/` | The original CSVs, kept for comparison. |

## Simulation options

```matlab
formationSim(struct( ...
    'obstacles',     'circles', ...   % 'none' | 'square' | 'circles'
    'controller',    'pso', ...       % 'formation' | 'classical' | 'pso' | 'lapso'
    'guidance',      'planner', ...   % 'direct' | 'checkpoints' | 'planner'
    'pathAlgorithm', 'aStar', ...
    'showPlots',     false, ...
    'seed',          0));
```

`help formationSim` lists the rest.

## What changed, and why it matters for your numbers

This codebase was audited and corrected. Several fixes **change the
results**, so figures produced before this work will not match figures
produced after it. The originals are preserved in
`results/baseline/` and in the `Baseline` git commit.

The changes that move numbers:

- **Average communication quality was measuring one link.** The simulation
  reported `phi_rij`, a loop variable read after the neighbour loop had
  finished — the quality of one arbitrary link per drone, not a mean over
  the 21 pairs. This fed every published `AvgCommQuality` figure and the
  radar's comm-quality axis.
- **The PSO had no stochastic term.** The `rand()` coefficients were
  commented out, leaving a deterministic damped linear system. It is
  particle swarm optimisation again, so runs now vary and the benchmark
  repeats each cell 5 times with recorded seeds.
- **A\* was inadmissible** (Euclidean heuristic over unit-cost diagonals),
  **Dijkstra was breadth-first search** (it computed cell costs and never
  used them), **Theta\* contained no Theta\* logic**, and **JPS had no
  jump-point pruning**. Path lengths and node counts all change.
- **Obstacle repulsion was purely tangential** — a 90° rotation with no
  radial component, so agents orbited obstacles with nothing pushing them
  away, and a four-way direction test that returned the same direction in
  all four branches.
- **Environments 3 and 4 were identical.** The 4th jamming area sat beyond
  the destination and touched no trajectory, so env3 was double-weighted
  in every average. It has been moved onto the route.
- **The reported "std" was across environments**, which differ in
  difficulty by construction, not across repeated runs. It is now a real
  run-to-run spread, and `N` is recorded.
- **Radar axes were collinear.** `AvgDistance/Iterations` was 3.00 and
  `ExecTime/Iterations` ≈ 0.95 in all 30 recorded rows — three of five
  axes were one quantity. `ExecTime` now enters as time per iteration and
  a Reliability axis replaces `AvgDistance`, which is still reported in
  the CSVs.
- **`ExecTime` was a rendering benchmark**, with per-frame `drawnow` and a
  discarded `smooth()` call inside the timed region.

## Toolbox dependencies

There are none, and that is deliberate. The originals called `smooth`
(Curve Fitting Toolbox) and `pdist` (Statistics and Machine Learning
Toolbox) — `pdist` only ever to measure the distance between two points,
where `norm` does the job. Both are gone: smoothing is `lib/movingAverage.m`.
So this runs on a bare MATLAB install.

Bugs fixed that were preventing execution entirely: all six planner
drivers crashed on `grid on` (a variable named `grid` suppresses command
syntax), `radarChart` threw on an RGBA `BackgroundColor` so no radar
figure could be produced, `Formation_Before.m` always threw on its last
line, and `std(x,'omitnan')` errors before R2022a.

The nine `Formation_*.m` scripts were over 50% byte-identical, so shared
bugs existed in up to nine copies and were fixed in some but not others.
They are now one implementation with nine configurations.

See the git log for the per-phase breakdown.
