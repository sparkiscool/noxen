#!/bin/bash
# The engine on every textbook benchmark (MBB beam, cantilever, L-bracket, 3D bridge, GE bracket).
#   bash bench/run_all.sh [names...]      (from the repo root)
# The v2-vs-original comparison that justified the Dec 2026 swap is kept in runs_topo2/bench/ and runs_topo2/RESULTS.md.
# A worst-case stiffness cap on one benchmark: python3 -m topo.run bench/<name> --set robust_gamma=<G> --out <dir>
cd "$(dirname "$0")/.."
export PYPARDISO_MKL_RT=${PYPARDISO_MKL_RT:-/usr/local/lib/libmkl_rt.so.3}
names=${@:-mbb_beam cantilever l_bracket bridge_3d ge_bracket}
for b in $names; do
  out=runs/bench/$b
  mkdir -p $out
  [ -f $out/result.json ] || python3 -m topo.run bench/$b --out $out > $out.out 2>&1
  tail -1 $out.out
done
