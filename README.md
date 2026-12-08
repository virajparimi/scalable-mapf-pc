# A Scalable Configuration-Search Framework for Multi-Agent Path Finding with Precedence Constraints

[Viraj Parimi](https://people.csail.mit.edu/vparimi/), [Brian Williams](https://www.csail.mit.edu/person/brian-williams)  
Massachusetts Institute of Technology  
**[AAAI 2027](https://aaai.org/conference/aaai/aaai-27/)**

**Project:** [scalable-mapf-pc-mers.csail.mit.edu](https://scalable-mapf-pc-mers.csail.mit.edu/) • **Paper:** [arXiv:2612.10390](https://arxiv.org/abs/2612.10390)

![On a maze with 17 robots, CBS-PC finds no solution within the 30-second limit, while PIBT-PC plans in under a millisecond.](docs/static/images/demo.gif)

This repository is for multi-agent path finding with precedence constraints (MAPF-PC), where each agent visits an ordered sequence of goals and some goals can be completed only after goals of other agents. It contains our planners PIBT-PC, LaCAM-PC and LaCAM*-PC, the CBS-PC and PBS-PC baselines, and the 5,200-instance benchmark used in the paper.

## Requirements

- CMake 3.16 or newer, a C++14 compiler and Boost.Program_options
- Python 3 for the benchmark scripts
- Tested on Ubuntu 24.04 with GCC 13 and Boost 1.83

On Ubuntu, `sudo apt install cmake g++ libboost-program-options-dev` installs everything.

## Setup

```sh
cmake -B build
cmake --build build -j
./check.sh
```

The first two commands build the programs into `build/bin/`. `check.sh` then solves one small instance with each planner and checks every solution:

```text
pibt_pc        valid, sum of loss 416
lacam_pc       valid, sum of loss 416
lacam_star_pc  valid, sum of loss 416
cbs_pc         valid, sum of loss 414
pbs_pc         valid, sum of loss 420
```

LaCAM*-PC keeps improving its solution until the 10-second limit, so its sum of loss can differ slightly on a slower or faster machine.

## Usage

```sh
build/bin/lacam_pc -m <map> -a <instance> -k <agents> -t 30 -o results.csv --savePaths solution.paths
```

`pibt_pc`, `lacam_star_pc`, `cbs_pc` and `pbs_pc` take the same options. `-t` sets the search time limit in seconds, `-o` appends the result to a CSV file, and `--savePaths` saves the solution, which `build/bin/mapf_pc_checker` can check. A solution file lists the vertex of each agent at every timestep, numbered row × map width + column, and then the timestep at which each goal is completed. Run a program with `-h` to see all its options.

## Benchmark

```sh
python3 benchmark/run.py --planner lacam_pc --suite cross_map --output results/lacam_pc_cross_map.csv
python3 benchmark/summarize.py results/*.csv
```

The [benchmark README](benchmark/README.md) describes the four suites and the file formats.

## Repository Layout

```text
common/      shared code: instance reader, goal graph, precedence donation, solution checker
pibt_pc/     PIBT-PC
lacam_pc/    LaCAM-PC and LaCAM*-PC
baseline/    CBS-PC and PBS-PC
benchmark/   maps, instances and scripts to run them
docs/        project page
check.sh     checks one solution from each planner
```

## Citation

If you use our work or codebase in your research, please cite our paper.

```bibtex
@inproceedings{parimi2027scalable,
  title     = {A Scalable Configuration-Search Framework for Multi-Agent Path Finding with Precedence Constraints},
  author    = {Parimi, Viraj and Williams, Brian C.},
  booktitle = {Proceedings of the AAAI Conference on Artificial Intelligence (AAAI)},
  year      = {2027}
}
```

## Credits

Portions of code are adapted from:

- **PIBT2** (PIBT-PC and the PIBT step inside LaCAM-PC and LaCAM*-PC): <https://github.com/Kei18/pibt2>
- **LaCAM0** (LaCAM-PC): <https://github.com/Kei18/lacam0>
- **LaCAM2** (LaCAM*-PC): <https://github.com/Kei18/lacam2>
- **MAPF-PC** (CBS-PC and PBS-PC, changed to minimize sum of loss): <https://github.com/HanZhang39/MAPF-PC>

The maps come from the [MovingAI MAPF benchmark](https://movingai.com/benchmarks/mapf.html).

## License

Our code is released under the [MIT License](LICENSE.md). The CBS-PC and PBS-PC code in `baseline/` keeps the [USC research license](baseline/LICENSE.md) of the code it is adapted from.
