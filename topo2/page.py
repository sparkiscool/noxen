"""Build the results page: runs_topo2/page/index.html (+ img/), from runs_topo2/results.json.

    python -m topo2.report <parts...>   # first: numbers + cropped iso views
    python -m topo2.page                 # then: the page
"""
import html, json, os, shutil, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs_topo2")
OUT = os.path.join(RUNS, "page")

LABEL = {"motor_mount": "Motor mount", "overseer_arm_front_root": "Overseer front arm root",
         "overseer_arm_rear": "Overseer rear arm", "overseer_cage_node_13": "Overseer cage node 13",
         "bench_mbb_beam": "Benchmark: MBB beam", "bench_cantilever": "Benchmark: cantilever", "bench_l_bracket": "Benchmark: L-bracket",
         "bench_bridge_3d": "Benchmark: 3D bridge", "bench_ge_bracket": "Benchmark: GE engine bracket"}
NOTES = json.load(open(os.path.join(RUNS, "notes.json"))) if os.path.exists(os.path.join(RUNS, "notes.json")) else {}


def esc(x):
    return html.escape(str(x), quote=True)


def chg(new, old, lower_better=True):
    """percent change, signed so positive = better for the drone"""
    if old in (None, 0) or new is None:
        return None
    d = (old - new) / old if lower_better else (new - old) / old
    return round(100 * d)


def main():
    rows = json.load(open(os.path.join(RUNS, "results.json")))
    os.makedirs(os.path.join(OUT, "img"), exist_ok=True)
    for r in rows:
        for s in ("yours", "topo2"):
            shutil.copy(os.path.join(RUNS, "img", f"{r['part']}_{s}.png"), os.path.join(OUT, "img", f"{r['part']}_{s}.png"))
    metrics = [("Stiffness", "flight and crash loads"), ("Any direction", "loads nobody listed"), ("Peak stress", "strength index"),
               ("Support area", "overhang"), ("Run time", "same machine"),
               ("Smoothness", "bump height")]
    data = []
    for r in rows:
        y, t = r["yours"], r["topo2"]
        data.append(dict(part=r["part"], label=LABEL.get(r["part"], r["part"]),
                         mass=[y["mass_g"], t["mass_g"]],
                         vals=[round(100 * r["stiffness_gain"]), chg(t.get("any_direction"), y.get("any_direction")),
                               chg(t["worst"], y["worst"]), chg(t["overhang_mm2"], y["overhang_mm2"]), chg(t["time_s"], y["time_s"]),
                               chg(t.get("bumps_um"), y.get("bumps_um"))],
                         raw=[["p-mean of " + str(r["n_cases"]) + " cases", ""], [y.get("any_direction"), t.get("any_direction")],
                              [y["worst"], t["worst"]], [round(y["overhang_mm2"]), round(t["overhang_mm2"])], [y["time_s"], t["time_s"]], [y.get("bumps_um"), t.get("bumps_um")]],
                         before=None if "before" not in r else dict(
                             stiff=round(100 * r["before"]["stiffness_gain"]),
                             anydir=chg(r["before"]["topo2"].get("any_direction"), y.get("any_direction")),
                             worst=chg(r["before"]["topo2"]["worst"], y["worst"]),
                             support=chg(r["before"]["topo2"]["overhang_mm2"], y["overhang_mm2"]),
                             mass=r["before"]["topo2"]["mass_g"]),
                         byclass=r["stiffness_gain_by_class"], note=NOTES.get(r["part"], {})))
    tpl = open(os.path.join(os.path.dirname(__file__), "page_template.html")).read()
    page = tpl.replace("/*DATA*/null", json.dumps(dict(rows=data, metrics=metrics, page=NOTES.get("_page", {}))))
    open(os.path.join(OUT, "index.html"), "w").write(page)
    print(os.path.join(OUT, "index.html"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
