"""Run topo2 on one of the repo's parts, with the part's own SPEC (h, gen_cm3, max_worst, settings), into runs_topo2/<name>/.

    python -m topo2.run parts/<name> [--out runs_topo2/<name>] [--conn-ratio 30] [--gen G] [--set KEY=VALUE ...]

Nothing in parts/ is written: the original engine's results stay as they are. The pipeline is the original's (topo.run:
coarse warm start, fine layout, built hold, build, solid gate, strength), with topo2.Layout2 in place of topo.layout.Layout.
"""
import os
import sys
import json
import argparse

import topo.run as R
from topo.layout import Settings
from .layout2 import Layout2
from . import surface as S2


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--out")
    ap.add_argument("--gen", type=float)
    ap.add_argument("--h", type=float)
    ap.add_argument("--conn-ratio", type=float, default=Layout2.conn_ratio)
    ap.add_argument("--local-w", type=float, default=Layout2.local_w, help="objective weight of local bolt cases (1 = as his)")
    ap.add_argument("--robust-gamma", type=float, help="worst-case row: p-mean of the tie compliances <= this x all-solid")
    ap.add_argument("--no-coarse", action="store_true")
    ap.add_argument("--time-limit", type=float, default=5.5 * 3600)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--smooth", type=float, default=None, help="distance-field smoothing sigma in grid cells (topo2.surface; 0 = off)")
    ap.add_argument("--taubin", type=int, default=None, help="Taubin passes on the mesh (topo2.surface)")
    ap.add_argument("--rebuild-from", metavar="RUN_DIR", help="build and check again from RUN_DIR/density.npz (layout not rerun)")
    ap.add_argument("--baseline", action="store_true", help="run the ORIGINAL engine instead (same out layout), for timing")
    a = ap.parse_args(argv)
    spec = R.load_part_dir(a.part)
    name = spec["name"]
    out = os.path.abspath(a.out or os.path.join("runs_topo2", name))
    if os.path.abspath(out).startswith(os.path.abspath("parts") + os.sep):
        raise SystemExit("topo2 never writes into parts/")
    h = a.h or spec["h"]
    gen = a.gen or spec["gen_cm3"]
    sets = dict(spec.get("settings", {}))
    sets.update(R.parse_sets(a.set))
    s = Settings(time_limit_s=a.time_limit, **sets)
    if not a.baseline:
        Layout2.conn_ratio = a.conn_ratio
        Layout2.local_w = a.local_w
        Layout2.robust_gamma = a.robust_gamma
        R.Layout = Layout2                        # the original pipeline, with the new layout
        import topo.build as B
        if a.smooth is not None:
            S2.SMOOTH_CELLS = a.smooth
        if a.taubin is not None:
            S2.TAUBIN_ITERS = a.taubin
        if S2.SMOOTH_CELLS > 0 or S2.TAUBIN_ITERS != 6:
            B._organic_surface = S2.organic_surface   # the smooth surface (topo2/surface.py)
    if a.rebuild_from:
        res = R.rebuild(spec["setup"], h, gen, os.path.abspath(a.rebuild_from), out, name, settings=s,
                        extra=dict(engine2="original" if a.baseline else "topo2", rebuild_from=a.rebuild_from,
                                   smooth=None if a.baseline else S2.SMOOTH_CELLS))
        print(json.dumps(dict(name=name, solid_ok=res.get("solid_ok"), mass_g=res.get("mass_g"),
                              worst=(res.get("strength") or {}).get("worst")), indent=1))
        return 0
    res = R.optimise(spec["setup"], h, gen, out, name, settings=s, coarse=not a.no_coarse, git=False,
                     extra=dict(engine2="original" if a.baseline else "topo2", conn_ratio=None if a.baseline else a.conn_ratio, local_w=None if a.baseline else a.local_w,
                                robust_gamma=None if a.baseline else a.robust_gamma,
                                smooth=None if a.baseline else S2.SMOOTH_CELLS),
                     max_worst=float(spec.get("max_worst", 0.5)))
    print(json.dumps(dict(name=name, solid_ok=res.get("solid_ok"), mass_g=res.get("mass_g"),
                          worst=(res.get("strength") or {}).get("worst"), total_s=res.get("total_s")), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
