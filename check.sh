#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [ ! -x build/bin/mapf_pc_checker ]; then
    echo "Build the programs first: cmake -B build && cmake --build build -j" >&2
    exit 1
fi

map=benchmark/maps/room-32-32-4.map
instance=benchmark/instances/cross_map/room-32-32-4_low_A17_G1_P0_01.agents
mkdir -p build/check
for planner in pibt_pc lacam_pc lacam_star_pc cbs_pc pbs_pc; do
    build/bin/$planner -m $map -a $instance -k 17 -t 10 --savePaths build/check/$planner.paths > /dev/null
    printf '%-15s' $planner
    build/bin/mapf_pc_checker -m $map -a $instance -k 17 --solution build/check/$planner.paths
done
