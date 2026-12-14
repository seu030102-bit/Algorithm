# Robot Vacuum Coverage with Region Decomposition and Turn Costs

Python project for coverage path planning with circular body collision, brush width, lane sweeping, turn time, and dock return. It compares **when region decomposition helps**, and **how paths change when distance and turning are costed together**.

Public product behaviors such as LG’s zone zigzag cleaning and Roborock’s S-pattern passes motivated the models. This is **not** a reimplementation of any manufacturer’s internal code. It applies Boustrophedon-style decomposition on a discrete grid. [Sources and mapping](docs/REFERENCES.md)

## Quick look

**Demo video:** [YouTube — robot vacuum coverage / SLAM demo](https://youtu.be/uhcsxxtnsCY?si=wgX-O9leIK2vziO5)

**SLAM extension:** [Simplified 2D SLAM notes](docs/SLAM.md). Adds a virtual lidar, motion noise, local pose correction, and occupancy updates. The four cleaning strategies run on the estimated map, then collisions and true coverage are scored in the ground-truth environment. This suite is separate from the 156 perfect-map runs and does **not** include global loop closure.

In `run.bat`, option 7 opens the saved SLAM cleaning viewer, 8 runs the SLAM demo, and 9 runs the full two-environment / three-seed suite. Viewer coverage is relative to the **planning map**; check `true_coverage` and `status` in `results/slam/cleaning/cleaning.csv` for ground-truth outcomes.

**[Open the path player](results/benchmark/viewer.html)**: double-click to open offline in a browser. Pick a map and strategy, then press play.

![Base-map comparison](results/benchmark/comparison.png)

## Run

Windows and Python 3.10+. Install once with `setup.bat`, then use `run.bat`. If the venv and results are already present, you can run `run.bat` directly.

```powershell
cd C:\Users\seu03\Algorithm
.\.venv\Scripts\python.exe robot_vacuum.py demo
.\.venv\Scripts\python.exe robot_vacuum.py benchmark
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe tools/audit_results.py
```

Add `--no-plots` for core runs and HTML viewers without Matplotlib. The full benchmark is 156 runs and may take tens of seconds or more. For a quick check: `benchmark --quick --repeats 1 --output results/quick`.

## Strategies compared

| Name | Implementation | Why it is here |
|---|---|---|
| Nearest unclean `nearest` | BFS picks the closest useful center; heading-aware A* connects | Simple greedy baseline |
| Whole-map sweep `sweep` | Horizontal lanes over the free space; A* joins broken strips | Regular zigzag without partitioning |
| Decomposed sweep `decomposed` | Split/merge cells, then horizontal sweep per cell | Effect of decomposition alone |
| Decomposition + direction selection `decomposed_auto` | Same cells; compare 8 lane axis / order / start options | Extra effect of local direction choice |

Three base strategies plus one extension. All share the same body, brush, and A* cost model, and every result includes repair coverage of missed samples plus final dock return. Random walks and full permutation search are out of this comparison.

## What is modeled realistically

- Body is a disk of radius 18 cm. Centers and moves that intersect obstacle rectangles are blocked.
- Cleaning width is 36 cm. Floor samples under the brush count as cleaned even if the center never visits them.
- Each grid cell is 15 cm; area is approximated by center samples.
- Estimated work time is `distance / 0.25 m/s + quarter_turns × 1 s`. A 180° reverse counts as two quarter-turns.
- Reachable cleanable area and unreachable residual area are both recorded.
- Main experiments assume perfect pose and a static map. Dust physics, charge mid-run resume, and related product features are out of scope here (SLAM is a separate extension).

Initial heading is free (no first-turn charge). The circular body may spin in place. Speed and turn time are experiment knobs, not measured product specs.

## Experiments and takeaways

**12 maps** = rectangle, L-shape, furnished, multi-room × three size variants. 4 strategies × 3 repeats = 144 runs, plus 12 turn-ablation runs for direction selection on the four base maps → **156 runs** total. Paths are deterministic; repeats are for median planning time.

On the base multi-room map: whole-map sweep 615.2 s, decomposed 479.2 s, direction selection 455.6 s. On the base furnished map: nearest 499.8 s beats direction selection 534.0 s. **The better strategy depends on layout and inter-cell connection cost; decomposition and direction selection do not always win.**

[Full measured report](results/benchmark/REPORT.md) · [Beginner guide](docs/BEGINNER_REPORT.md) · [Algorithms & complexity](docs/ALGORITHMS.md) · [Experiment plan](docs/EXPERIMENTS.md) · [Verification](docs/VERIFICATION.md)

[Presentation slides, scripts, and video notes](docs/PRESENTATION.md)

## Layout

```text
robot_vacuum.py            CLI entry
vacuum/model.py            maps, disk collision, brush footprint
vacuum/search.py           heading-aware A*
vacuum/decomposition.py    split/merge cell decomposition
vacuum/planners.py         strategies, repair, return, metrics
vacuum/experiment.py       repeats, CSV, reports, HTML
vacuum/visuals.py          route and comparison plots
vacuum/viewer.html         entry to saved viewers
vacuum/viewer_template.html  HTML template for generated viewers
maps/                      editable example maps
tests/                     oracle shortest-cost checks, physics, paths
tools/audit_results.py     re-check stored routes and stats
docs/                      beginner + design + experiment notes
results/benchmark/         raw data, summaries, routes, player
```

## Custom maps

`#` = obstacle, `.` = floor, `S` = start dock. Keep the start far enough from walls that the body does not collide. Copy `maps/example.txt`, edit, then run:

```powershell
.\.venv\Scripts\python.exe robot_vacuum.py run --map maps/example.txt --algorithm decomposed_auto
# Plan with turn weight 0, but evaluate with the default turn time
.\.venv\Scripts\python.exe robot_vacuum.py run --map maps/example.txt --algorithm decomposed_auto --planning-turn 0 --output results/ignore_turn
```

The topic and comparison set were revised from the original proposal. Do not merge numbers with the older 159-run study. OpenAI Codex assisted with code, comments, and tooling; reported figures come from actual program runs.
