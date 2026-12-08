# Benchmark

5,200 MAPF-PC instances on 14 maps from the [MovingAI MAPF benchmark](https://movingai.com/benchmarks/mapf.html), used in the paper.

| Suite | Instances | Maps | What varies |
| --- | ---: | ---: | --- |
| `sweeps` | 1,300 | 2 | 30 to 100 agents with 200 goals and 120 precedence constraints, or 60 agents with 80 to 280 constraints |
| `cross_map` | 3,240 | 12 | agent load, 1, 4 or 8 goals per agent, and 0, 0.25 or 1 precedence constraint per goal |
| `precedence_structure` | 480 | 4 | the shape of the precedence graph, with 4 or 8 goals per agent |
| `large_scale` | 180 | 3 | 2,000, 4,000 or 6,000 agents with 1 or 2 goals each, and 0.25 or 1 precedence constraint per goal |

## Files

- `maps/`: the maps, in MovingAI format.
- `instances/<suite>/`: one `.agents` file per instance.
- `index.csv`: one row per instance with its file, suite, map, numbers of agents, goals and precedence constraints, constraints per goal (`pc_ratio`), load, precedence graph shape, and lower bounds on the sum of loss (`loss_lb`) and the makespan (`makespan_lb`).

An instance name lists its settings. The final number tells apart the instances drawn with the same settings: 50 per setting in `sweeps`, 10 in `cross_map` and 5 in the other two suites.

| Suite | Example | Reads as |
| --- | --- | --- |
| `sweeps` | `random-32-32-20_A100_T200_P120_01` | map, 100 agents, 200 goals in total, 120 precedence constraints, instance 1 |
| `cross_map` | `Berlin_1_256_high_A1000_G4_P0p25T_01` | map, high load, 1,000 agents, 4 goals each, 0.25 precedence constraints per goal, instance 1 |
| `precedence_structure` | `maze-128-128-10_high_A1000_G4_fork_join_01` | map, high load, 1,000 agents, 4 goals each, fork-join precedence graph, instance 1 |
| `large_scale` | `brc202d_A2000_G1_P0p25T_01` | map, 2,000 agents, 1 goal each, 0.25 precedence constraints per goal, instance 1 |

In `precedence_structure`, the graph shape is `layered`, `serial_chain`, `fork_join`, `barrier`, `hybrid` or `spatially_coupled`, as in the paper.

The `low`, `medium` and `high` loads put agents on 2.5%, 5% or 10% of the free cells, with at most 250, 500 or 1,000 agents. `P0` and `P1p0T` mean no precedence constraints and 1 per goal.

An instance file uses the MAPF-PC format of [Zhang et al. (2022)](https://github.com/HanZhang39/MAPF-PC). The first line gives the number of agents. Each agent line lists its number of goals, its start column and row, then the column and row of each goal in order. Each line after `temporal cons:` holds `a i b j`: goal `i` of agent `a` must be completed before goal `j` of agent `b`, with agents and goals numbered from 0.

## Running

Build the planners first (see the top-level README), then run a planner on a suite:

```sh
python3 benchmark/run.py --planner lacam_pc --suite cross_map --output results/lacam_pc_cross_map.csv
python3 benchmark/summarize.py results/*.csv
```

`run.py` uses the paper's time limit of 30 s (300 s for `large_scale`). Run `python3 benchmark/run.py -h` for the planners and other options.
