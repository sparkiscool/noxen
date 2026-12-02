#!/bin/bash
# usage: queue.sh "<part> <mode> [extra args]" ...   mode: topo2 | base
export PYPARDISO_MKL_RT=/usr/local/lib/libmkl_rt.so.3 MKL_NUM_THREADS=2 OMP_NUM_THREADS=2
cd /home/claude/noxen
for job in "$@"; do
  set -- $job; p=$1; mode=$2; shift 2
  if [ "$mode" = base ]; then out=runs_topo2/$p/original; args="--baseline"; else out=runs_topo2/$p${TAG:+_$TAG}; args="--conn-ratio 20"; fi
  [ -n "$1" ] && out=runs_topo2/${p}_$mode$(echo "$@" | tr -dc 'a-z0-9.'); 
  python3 -m topo2.run parts/$p --out $out $args "$@" > $out.out 2>&1 || mkdir -p $out
  echo "$(date -u +%H:%M) done $p $mode $*" >> runs_topo2/queue.log
done
