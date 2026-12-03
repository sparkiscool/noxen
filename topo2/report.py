"""Collect the side-by-side numbers into runs_topo2/RESULTS.md and runs_topo2/results.json.

    python -m topo2.report motor_mount overseer_arm_front_root ...

For each part it reads runs_topo2/<p>/vs_original/compare.json (his engine rerun on this box
against topo2, same SPEC) and both result.json files, and crops the iso view out of each preview.
When runs_topo2/<p>_robust/vs_original/compare.json exists (topo2 with the worst-case row), that run is the
topo2 part, and the plain topo2 run is kept under "before".
"""
import argparse, json, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs_topo2")
TOP_VIEW = {"bench_mbb_beam", "bench_cantilever"}     # flat benchmarks read best from the top view


def pmean(r, p=6.0):
    r = np.asarray(r, float)
    return float(np.mean(r ** p) ** (1 / p))


def _iters(res):
    lay = res.get("layout") or {}
    return lay.get("iterations") if isinstance(lay, dict) else None


def crop_iso(src, dst, panel=0):
    from PIL import Image
    im = Image.open(src).convert("RGB")
    w, h = im.size
    box = (panel * w // 4, int(h * 0.14), (panel + 1) * w // 4, h)  # one panel (0 iso, 2 top), under the title lines
    im = im.crop(box)
    a = np.asarray(im).astype(int)
    ys, xs = np.where((255 * 3 - a.sum(2)) > 30)  # anything not white
    if len(xs):
        cx, cy = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
        r = max(xs.max() - xs.min(), ys.max() - ys.min()) / 2 * 1.08 + 4
        from PIL import Image as _I
        sq = _I.new("RGB", (int(2 * r), int(2 * r)), "white")
        sq.paste(im, (int(r - cx), int(r - cy)))
        im = sq
    im.save(dst, optimize=True)


def anydir(X):
    a = X.get("any_direction")
    return round(a["pmean8"], 2) if a else None


def bumps(cmp_dir, part_dir, meshes):
    """bump height (um RMS, free surface) of each mesh, cached in cmp_dir/bumps.json"""
    f = os.path.join(cmp_dir, "bumps.json")
    c = json.load(open(f)) if os.path.exists(f) else {}
    if any(m not in c for m in meshes):
        import trimesh
        import topo.run as R
        from .surface_quality import lumpiness
        spec = R.load_part_dir(part_dir)
        part = spec["setup"](spec["h"])
        for m in meshes:
            if m not in c:
                c[m] = lumpiness(trimesh.load(os.path.join(ROOT, m) if not os.path.isabs(m) else m, force="mesh"), part)["lumpiness"]
        json.dump(c, open(f, "w"), indent=1)
    return [c[m] for m in meshes]


def part_row(p, tdir=None):
    tdir = tdir or p
    key = p.replace("/", "_")                      # bench/<name> -> bench_<name> for files and the page
    cmp_path = os.path.join(RUNS, tdir, "vs_original", "compare.json")
    if not os.path.exists(cmp_path):               # bench runs: compare.json beside the topo2 run
        cmp_path = os.path.join(RUNS, tdir, "compare.json")
    d = json.load(open(cmp_path))
    ra = json.load(open(os.path.join(RUNS, p, "original", "result.json")))
    rb = json.load(open(os.path.join(RUNS, tdir, "result.json")))
    A, B = d["a"], d["b"]
    ca, cb = np.array(A["compliance"]), np.array(B["compliance"])
    cls = {r["case"]: r["cls"] for r in A["strength"]["rows"]}
    groups = {}
    for name, x, y in zip(A["cases"], ca, cb):
        groups.setdefault("bolt" if "bolt" in name.lower() else cls.get(name, "other"), []).append(y / x)
    img = os.path.join(RUNS, "img")
    os.makedirs(img, exist_ok=True)
    panel = 2 if key in TOP_VIEW else 0
    crop_iso(os.path.join(RUNS, p, "original", "preview.png"), os.path.join(img, f"{key}_yours.png"), panel)
    crop_iso(os.path.join(RUNS, tdir, "preview.png"), os.path.join(img, f"{key}_topo2.png"), panel)
    pdir = os.path.join(ROOT, p if p.startswith("bench/") else os.path.join("parts", p))
    bm = bumps(os.path.dirname(cmp_path), pdir, [A["mesh"], B["mesh"]])
    side = lambda X, r: dict(mass_g=X["mass_g"], worst=X["strength"]["worst"], worst_case=X["strength"]["worst_case"],
                             overhang_mm2=round(X["overhang_mm2"], 1), time_s=r.get("total_s"), iterations=_iters(r),
                             solid_ok=r.get("solid_ok"), any_direction=anydir(X), bumps_um=bm[0 if X is A else 1])
    return dict(part=key, run=tdir, robust_gamma=(rb.get("extra") or {}).get("robust_gamma") or rb.get("robust_gamma"),
                max_worst=d["max_worst"], gen_cm3=d["gen_cm3"], h=d["h"],
                yours=side(A, ra), topo2=side(B, rb),
                stiffness_gain=round(1 / pmean([v for k, g in groups.items() if k != "bolt" for v in g]) - 1, 3),
                stiffness_gain_all=round(1 / pmean(cb / ca) - 1, 3),
                stiffness_gain_by_class={k: round(1 / pmean(v) - 1, 3) for k, v in groups.items()},
                case_ratio_range=[round(float((cb / ca).min()), 3), round(float((cb / ca).max()), 3)],
                n_cases=len(ca))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="+")
    a = ap.parse_args(argv)
    rows = []
    for p in a.parts:
        if ":" in p:                                # part:run_dir picks the topo2 run shown (e.g. a smooth rebuild)
            p, td = p.split(":", 1)
            r = part_row(p, td)
            if "robust" in td:
                b = part_row(p)
                r["before"] = dict(stiffness_gain=b["stiffness_gain"], stiffness_gain_by_class=b["stiffness_gain_by_class"],
                                   topo2=b["topo2"])
            rows.append(r)
            continue
        if os.path.exists(os.path.join(RUNS, f"{p}_robust", "vs_original", "compare.json")) and os.path.exists(
                os.path.join(RUNS, f"{p}_robust", "result.json")):
            r = part_row(p, f"{p}_robust")
            b = part_row(p)
            r["before"] = dict(stiffness_gain=b["stiffness_gain"], stiffness_gain_by_class=b["stiffness_gain_by_class"],
                               topo2=b["topo2"])
        else:
            r = part_row(p)
        rows.append(r)
    json.dump(rows, open(os.path.join(RUNS, "results.json"), "w"), indent=1)
    pct = lambda x: f"{x * 100:+.0f}%"
    L = ["# topo2 vs your engine, same SPEC, same machine", "",
         "Your engine rerun here from each part's SPEC, then topo2 on the same SPEC. "
         "Stiffness gain is from compliance on the real load cases except local bolt cases (p-mean, P=6, worst case dominates), "
         "measured on the voxelised STLs with the same solver. Lower worst index = stronger.", "",
         "Any direction is the p-mean (8) of the compliance under your engine's tie loads (3 unit forces + 3 unit moments "
         "on each free drawn body) over the all-solid value: lower = stiffer against loads nobody modelled.", "",
         "| part | mass g (yours / topo2) | worst index | stiffness gain | any direction | overhang mm2 | time s |",
         "|---|---|---|---|---|---|---|"]
    for r in rows:
        y, t = r["yours"], r["topo2"]
        L.append(f"| {r['part']}{' (robust)' if 'before' in r else ''} | {y['mass_g']} / {t['mass_g']} | {y['worst']} / {t['worst']} "
                 f"| {pct(r['stiffness_gain'])} | {y['any_direction']} / {t['any_direction']} "
                 f"| {y['overhang_mm2']:.0f} / {t['overhang_mm2']:.0f} | {y['time_s']} / {t['time_s']} |")
    L += ["", "Stiffness gain by load class:", ""]
    for r in rows:
        L.append(f"- {r['part']}: " + ", ".join(f"{k} {pct(v)}" for k, v in r["stiffness_gain_by_class"].items()))
    bf = [r for r in rows if "before" in r]
    if bf:
        L += ["", "Before / after the worst-case row (topo2 without it vs with it):", ""]
        for r in bf:
            b = r["before"]
            L.append(f"- {r['part']}: stiffness gain {pct(b['stiffness_gain'])} -> {pct(r['stiffness_gain'])}, any direction "
                     f"{b['topo2']['any_direction']} -> {r['topo2']['any_direction']} (yours {r['yours']['any_direction']}), "
                     f"worst index {b['topo2']['worst']} -> {r['topo2']['worst']}, mass {b['topo2']['mass_g']} -> {r['topo2']['mass_g']} g")
    open(os.path.join(RUNS, "RESULTS.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
