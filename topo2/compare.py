"""Score two finished parts with one yardstick: the original engine's as-built voxel FE on the part's own grid.

    python -m topo2.compare <name> [--a parts/<name>/part.stl] [--b runs_topo2/<name>/<name>.stl] [--out runs_topo2/<name>]

For each mesh, on the part's SPEC grid, every real load case at its nominal load (same material, supports, loads, rated cells):
  mass_g        mesh volume x the material's density (inserts excluded, as the engine reports)
  compliance    F . u per real case, as built (lower = stiffer); the p-mean (6) over the cases relative to part A
  worst         topo.build.strength's worst index (in-layer von Mises / A_xy and across-layer), the gate's strength number
  any_direction the original engine's tie loads (3 unit forces + 3 unit moments on each free drawn body, main support):
                p-mean (8) of their compliance over the all-solid value, a smooth worst case over every load direction
                (lower = stiffer against loads nobody modelled)
  overhang      tools/prepare_part.py: least overhang area (mm2, 40 deg) over every flat face down, the pose the printer queue uses
Writes compare.json beside B.
"""
import os
import sys
import json
import argparse
import numpy as np
import trimesh

import topo.run as R
from topo.layout import Layout, Settings
from topo.part import voxelise
from topo.fem import Solver
from topo.layout import floating_cells
from topo.build import strength

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))


def as_built(L, mesh):
    part = L.part
    ins = getattr(part, "insert_cells", np.zeros(part.nel, bool))
    A = voxelise(mesh, *part.axes).ravel() | ins
    fixed_n = np.zeros(part.nshape, bool)
    for fx in part.supports.values():
        fixed_n |= fx.any(1).reshape(part.nshape)
    fl = floating_cells((A | L.solid).reshape(part.shape), fixed_n).ravel()
    A &= ~fl
    A |= L.solid & ~fl  # drawn regions are printed as drawn; a voxeliser miss on their boundary must not read as void
    real = [c for c in L.cases if not c.tie]
    ties = [q for q, c in enumerate(L.cases) if c.tie and c.name.startswith("tie ")]
    E = np.where(ins, getattr(part, "stiff", np.ones(part.nel)), np.where(A, 1.0, 1e-9))
    sol = Solver(part.shape, part.h, L.C, part.supports, active=(A | L.solid) & ~fl, backend="auto", log=lambda s_: None)
    g = sol.grid
    F = np.zeros((part.ndof, len(real)))
    for q, c in enumerate(real):
        F[:, q] = c.F
        if c.fe is not None:
            F[:, q] += g.to_flat(g.scatter((A.astype(float)[:, None] * c.fe[None, :])[None]))[:, 0]
    U = sol.solve(E, F, [c.support for c in real], keys=[c.name for c in real])
    comp = np.einsum("ij,ij->j", F, U)
    st = strength(L, part_mesh=mesh, log=lambda s_: None)
    out = dict(cases=[c.name for c in real], compliance=[float(x) for x in comp], strength=st)
    if ties:
        Ft = np.stack([L.cases[q].F for q in ties], 1)
        Ut = sol.solve(E, Ft, [L.cases[q].support for q in ties], keys=[L.cases[q].name for q in ties])
        r = np.einsum("ij,ij->j", Ft, Ut) / L.c_ref[ties]
        out["any_direction"] = dict(pmean8=pmean(r, 8.0), max=float(r.max()), cases=[L.cases[q].name for q in ties],
                                    ratio_to_solid=[round(float(x), 3) for x in r])
    return out


def overhang(mesh):
    import prepare_part
    best, tried = prepare_part.orient(mesh, 40.0)
    return dict(overhang_mm2=best["overhang"], height_mm=best["height"], contact_mm2=best["contact"])


def score(L, mesh_path, density):
    m = trimesh.load(mesh_path, force="mesh")
    out = as_built(L, m)
    out["mass_g"] = round(float(m.volume) * density * 1e-3, 2)
    out.update(overhang(m))
    out["mesh"] = os.path.relpath(mesh_path, ROOT)
    return out


def pmean(r, p=6.0):
    r = np.asarray(r, float)
    return float((np.mean(r ** p)) ** (1.0 / p))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("--a")
    ap.add_argument("--b")
    ap.add_argument("--out")
    ap.add_argument("--part", help="part folder (default parts/<name>; bench/<name> for the benchmarks)")
    a = ap.parse_args(argv)
    spec = R.load_part_dir(a.part or os.path.join(ROOT, "parts", a.name))
    pa = a.a or os.path.join(ROOT, "parts", a.name, "part.stl")
    out = a.out or os.path.join(ROOT, "runs_topo2", a.name)
    pb = a.b or os.path.join("runs_topo2", a.name, f"{a.name}.stl")
    part = spec["setup"](spec["h"])
    s = Settings(**dict(spec.get("settings", {})))
    L = Layout(part, gen_cm3=spec["gen_cm3"], settings=s, log=lambda s_: None)
    dens = L.mat.density
    A = score(L, pa, dens)
    B = score(L, pb, dens) if os.path.exists(pb) else None
    res = dict(name=a.name, h=spec["h"], gen_cm3=spec["gen_cm3"], max_worst=spec.get("max_worst", 0.5), a=A, b=B)
    if B:
        ca, cb = np.array(A["compliance"]), np.array(B["compliance"])
        res["compliance_ratio_b_over_a"] = dict(pmean=pmean(cb / ca) if (ca > 0).all() else None,
                                                per_case=[round(float(x), 3) for x in cb / ca], max=float((cb / ca).max()),
                                                min=float((cb / ca).min()))
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "compare.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=str)
    sa = A["strength"]["worst"]; sb = B["strength"]["worst"] if B else None
    print(f"{a.name}: A {A['mass_g']} g worst {sa} overhang {A['overhang_mm2']}"
          + (f" | B {B['mass_g']} g worst {sb} overhang {B['overhang_mm2']} | compliance B/A p-mean "
             f"{res['compliance_ratio_b_over_a']['pmean']:.3f}" if B else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
