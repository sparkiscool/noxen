"""Collect the side-by-side numbers into runs_topo2/RESULTS.md and runs_topo2/results.json.

    python -m topo2.report motor_mount overseer_arm_front_root ...

For each part it reads runs_topo2/<p>/vs_original/compare.json (his engine rerun on this box
against topo2, same SPEC) and both result.json files, and crops the iso view out of each preview.
"""
import argparse, json, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs_topo2")


def pmean(r, p=6.0):
    r = np.asarray(r, float)
    return float(np.mean(r ** p) ** (1 / p))


def _iters(res):
    lay = res.get("layout") or {}
    return lay.get("iterations") if isinstance(lay, dict) else None


def crop_iso(src, dst):
    from PIL import Image
    im = Image.open(src).convert("RGB")
    w, h = im.size
    box = (0, int(h * 0.14), w // 4, h)  # first panel, under the title lines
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


def part_row(p):
    cmp_path = os.path.join(RUNS, p, "vs_original", "compare.json")
    d = json.load(open(cmp_path))
    ra = json.load(open(os.path.join(RUNS, p, "original", "result.json")))
    rb = json.load(open(os.path.join(RUNS, p, "result.json")))
    A, B = d["a"], d["b"]
    ca, cb = np.array(A["compliance"]), np.array(B["compliance"])
    cls = {r["case"]: r["cls"] for r in A["strength"]["rows"]}
    groups = {}
    for name, x, y in zip(A["cases"], ca, cb):
        groups.setdefault("bolt" if "bolt" in name.lower() else cls.get(name, "other"), []).append(y / x)
    img = os.path.join(RUNS, "img")
    os.makedirs(img, exist_ok=True)
    crop_iso(os.path.join(RUNS, p, "original", "preview.png"), os.path.join(img, f"{p}_yours.png"))
    crop_iso(os.path.join(RUNS, p, "preview.png"), os.path.join(img, f"{p}_topo2.png"))
    side = lambda X, r: dict(mass_g=X["mass_g"], worst=X["strength"]["worst"], worst_case=X["strength"]["worst_case"],
                             overhang_mm2=round(X["overhang_mm2"], 1), time_s=r.get("total_s"), iterations=_iters(r),
                             solid_ok=r.get("solid_ok"))
    return dict(part=p, max_worst=d["max_worst"], gen_cm3=d["gen_cm3"], h=d["h"],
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
    rows = [part_row(p) for p in a.parts]
    json.dump(rows, open(os.path.join(RUNS, "results.json"), "w"), indent=1)
    pct = lambda x: f"{x * 100:+.0f}%"
    L = ["# topo2 vs your engine, same SPEC, same machine", "",
         "Your engine rerun here from each part's SPEC, then topo2 on the same SPEC. "
         "Stiffness gain is from compliance on the real load cases except local bolt cases (p-mean, P=6, worst case dominates), "
         "measured on the voxelised STLs with the same solver. Lower worst index = stronger.", "",
         "| part | mass g (yours / topo2) | worst index | stiffness gain | overhang mm2 | time s |",
         "|---|---|---|---|---|---|"]
    for r in rows:
        y, t = r["yours"], r["topo2"]
        L.append(f"| {r['part']} | {y['mass_g']} / {t['mass_g']} | {y['worst']} / {t['worst']} | {pct(r['stiffness_gain'])} "
                 f"| {y['overhang_mm2']:.0f} / {t['overhang_mm2']:.0f} | {y['time_s']} / {t['time_s']} |")
    L += ["", "Stiffness gain by load class:", ""]
    for r in rows:
        L.append(f"- {r['part']}: " + ", ".join(f"{k} {pct(v)}" for k, v in r["stiffness_gain_by_class"].items()))
    open(os.path.join(RUNS, "RESULTS.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
