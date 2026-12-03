#!/bin/bash
# topo2 with the worst-case stiffness cap on one benchmark, then the comparison against the original engine's run.
#   bash bench/run_robust.sh <name> <gamma>    (gamma: the cap, from the original run's eroded field: tiefield)
cd "$(dirname "$0")/.."
export PYPARDISO_MKL_RT=${PYPARDISO_MKL_RT:-/usr/local/lib/libmkl_rt.so.3}
b=$1; g=$2; out=runs_topo2/bench/${b}_robust
mkdir -p $out
[ -f $out/result.json ] || python3 -m topo2.run bench/$b --robust-gamma $g --out $out > $out.out 2>&1
python3 -m topo2.compare $b --part bench/$b --a runs_topo2/bench/$b/original/$b.stl --b $out/$b.stl --out $out/vs_original > $out/compare.out 2>&1
tail -1 $out/compare.out
