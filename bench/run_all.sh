#!/bin/bash
# Both engines on every benchmark, one after the other, then the one-yardstick comparison.
#   bash bench/run_all.sh [names...]      (from the repo root; about 6-8 h on the 4 vCPU box)
cd "$(dirname "$0")/.."
export PYPARDISO_MKL_RT=${PYPARDISO_MKL_RT:-/usr/local/lib/libmkl_rt.so.3}
names=${@:-mbb_beam cantilever l_bracket bridge_3d ge_bracket}
for b in $names; do
  out=runs_topo2/bench/$b
  mkdir -p $out
  [ -f $out/original/result.json ] || python3 -m topo2.run bench/$b --baseline --out $out/original > $out/original.out 2>&1
  [ -f $out/result.json ] || python3 -m topo2.run bench/$b --out $out > $out/topo2.out 2>&1
  python3 -m topo2.compare $b --part bench/$b --a $out/original/$b.stl --b $out/$b.stl --out $out > $out/compare.out 2>&1
  tail -1 $out/compare.out
done
