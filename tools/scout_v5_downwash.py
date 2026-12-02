"""Scout v5 prop downwash (2 Dec, Spark: "make the design more friendly and conserve more thrust from the props by deleting material under it or
making it more aerodynamic"). ANALYSIS ONLY: what sits in each prop's slipstream, and the hover thrust it costs (the download).
  model   uniform actuator disc (momentum theory) at the hover thrust T = all-up / 4 on the swept disc r 64.7:
          induced velocity at the disc v_h = sqrt(T / 2 rho A); on the axis a depth z below the disc v = v_h (1 + x / sqrt(1 + x^2)), x = z / R
          (Froude's actuator disc: v_h at the disc, 2 v_h far down); the slipstream contracts by continuity, r_w = R sqrt(v_h / v), and an item
          is in it where its plan distance from the prop's axis is < r_w; above the disc the inflow v = v_h (1 - x / sqrt(1 + x^2)), r < R.
          The motor's own footprint (r < 12.3) is the prop's hub and not counted. Every item is a mesh (parts/*/part.stl, drone frame), cut in
          1 mm layers; each layer's section minus everything above it in the same prop's stream is what that item newly exposes there (a
          z-buffer: an item in another's shadow costs nothing). Drag per layer 0.5 rho v^2 Cd A (A its exposed plan area; a rod's tilt: x cos^2),
          Cd tagged E from the brief: flat plate face-on 2.0, round rod 1.2, rectangle 1.0-1.5 (a block's top, here 1.3), teardrop / ellipse
          along the flow 0.1-0.3; an arm with a rounded nose (ARM rt >= 6, fineness 0.8) 0.8 (0.6-1.0), the guess the saving rests on (--cd arm=1.3 for the old). The loss in % of hover is the drag / T; the hover power rises by 1.5 x that (P ~ T^1.5), the hover time falls by about as much.
    python tools/scout_v5_downwash.py [--mesh chassis=<file.stl>] [--cd arm=0.3] [--json out.json]
"""
import json, math, os, sys, time
import numpy as np, trimesh
import manifold3d as mf

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools")); sys.path.insert(0, ROOT)
import scout_v5_shape as S                                                         # noqa: E402

RHO, R, Z0, R_MOTOR = 1.2, S.PROP_R, S.Z_PROP, 12.3
MASS_G = 837.0                                                                     # all-up with extras (Spark)
T_HOVER = MASS_G * 9.81e-3 / 4.0                                                   # N a motor
VH = math.sqrt(T_HOVER / (2 * RHO * math.pi * (R * 1e-3) ** 2))                    # m/s
CD = dict(arm=0.8 if S.ARM.get("rt", 0.0) >= 6.0 else 1.3, pad=1.3, tub=1.3, rod=1.2, node=1.0, wire=1.2, body=1.3, plate=2.0)
HOVER_MIN = 8.4                                                                    # E: 22.2 Wh x 0.8 / (4 x 16.5 W induced / FM 0.65 / 0.8 eff): P ~ T^1.5
DZ = 1.0
SKIP = ("prop", "blades", "motor")
DETAIL = "--detail" in sys.argv                                                       # every rod and node by name


def v_at(z):
    """slipstream velocity m/s and radius mm at height z (below the disc: wake; above it: inflow)"""
    x = (Z0 - z) / R
    if x >= 0:
        v = VH * (1 + x / math.sqrt(1 + x * x)); return v, R * math.sqrt(VH / v)
    x = -x
    return VH * (1 - x / math.sqrt(1 + x * x)), R


def circle(c, r):
    return mf.CrossSection.circle(r, 64).translate([float(c[0]), float(c[1])])


def arm_masks():
    arms, pads = [], []
    for k in range(4):
        a, d, n, L = S.arm_frame(k); s2 = L - S.ARM["seat"]
        sf = S.ARM["flare"][0 if S.MOTORS[k][0] > 0 else 1][1]
        e = [(-1.0, S.arm_w(k, -1.0) / 2), (sf, S.arm_w(k, sf) / 2), (s2, S.arm_w(k, s2) / 2)]
        q = np.array([a + d * s_ + n * w_ for s_, w_ in e] + [a + d * s_ - n * w_ for s_, w_ in e[::-1]])
        if 0.5 * float(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])) < 0:
            q = q[::-1]
        arms.append(mf.CrossSection([q])); pads.append(circle(S.MOTORS[k], 15.0))               # the pad's rim as it was (O30 until 2 Dec): a slimmer pad leaves less of this in the stream
    U = lambda l: l[0] + l[1] + l[2] + l[3]
    return U(arms), U(pads)


def items(meshes):
    """[(name, kind, Manifold, cos2)]: every part but the props and motors; the cage's rods one by one"""
    A = json.load(open(os.path.join(ROOT, "systems", "scout_v5.assembly.json")))
    out = []
    for p in A["parts"]:
        n = p["id"][len("scout_v5_"):]
        if n.startswith(SKIP) or n == "cage_rods":
            continue
        f = meshes.get(n) or os.path.join(ROOT, p["mesh"])
        m = trimesh.load(f, force="mesh")
        if len(m.faces) < 4:
            continue
        kind = "node" if n.startswith("node") else "wire" if n.startswith("led_lead") or n.startswith("led_wire") else "chassis" if n == "chassis" else "body"
        out.append((n, kind, S.man(m), 1.0))
    K = json.load(open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")))["node_loads"]
    for nm, (a, b) in S.rod_ends(S.sockets(K)).items():
        a, b = np.array(a), np.array(b); c2 = 1.0 - ((b[2] - a[2]) / np.linalg.norm(b - a)) ** 2   # cos^2 of the rod's elevation
        out.append(("rod " + nm, "rod", S.man(trimesh.creation.cylinder(radius=S.ROD_R, segment=[a, b], sections=16)), c2))
    return out


def run(meshes=None, cd=None, log=print, geom=None):
    cd = {**CD, **(cd or {})}; its = items(meshes or {}); arm_m, pad_m = arm_masks()
    zs = np.arange(45.0, -54.0, -DZ); res = {}
    for pi, c in enumerate(S.MOTORS):
        shadow = mf.CrossSection(); disc_pad = circle(c, R)
        for z in zs:
            v, rw = v_at(z + DZ / 2)
            reg = circle(c, rw if z < Z0 else R) - circle(c, R_MOTOR)
            secs = []
            for name, kind, m, c2 in its:
                bb = m.bounding_box()
                if bb[2] > z + DZ / 2 or bb[5] < z + DZ / 2:
                    continue
                s = m.slice(z + DZ / 2) ^ reg
                if s.is_empty():
                    continue
                secs.append((name, kind, c2, s))
            for name, kind, c2, s in secs:
                e = s - shadow
                if e.is_empty() or e.area() < 1e-6:
                    continue
                parts = {kind: e}
                if kind == "chassis":                                              # the chassis by region: pad rim (beyond the motor), arm, the rest
                    pr = e ^ pad_m; rest = e - pad_m; ar = rest ^ arm_m
                    parts = {"pad": pr, "arm": ar, "tub": rest - arm_m}
                for k2, g in parts.items():
                    A = g.area()
                    if A < 1e-6:
                        continue
                    key = (k2 if k2 in ("pad", "arm", "tub") else name if (kind == "body" or DETAIL) else kind, "above" if z >= Z0 else "below")
                    cdv = cd.get(k2, cd["body"]) if kind != "rod" else cd["rod"]
                    F = 0.5 * RHO * v * v * cdv * c2 * A * 1e-6                    # N
                    r = res.setdefault((pi, key), dict(A=0.0, F=0.0, zA=0.0, vA=0.0))
                    if geom is not None:
                        geom[(pi, key)] = geom.get((pi, key), mf.CrossSection()) + g
                    r["A"] += A; r["F"] += F; r["zA"] += A * (Z0 - (z + DZ / 2)); r["vA"] += A * v
            for name, kind, c2, s in secs:
                shadow = shadow + s
    return res


def table(res):
    agg = {}
    for (pi, key), r in res.items():
        a = agg.setdefault(key, dict(A=0.0, F=0.0, zA=0.0, vA=0.0)); [a.__setitem__(k, a[k] + r[k]) for k in a]
    tot = sum(r["F"] for r in agg.values())
    rows = sorted(agg.items(), key=lambda kv: -kv[1]["F"])
    return rows, tot


if __name__ == "__main__":
    a = sys.argv[1:]; meshes, cd = {}, {}
    for i, x in enumerate(a):
        if x == "--mesh":
            k, v = a[i + 1].split("="); meshes[k] = v
        if x == "--cd":
            k, v = a[i + 1].split("="); cd[k] = float(v)
    t0 = time.time(); res = run(meshes, cd); rows, tot = table(res)
    print(f"hover T {T_HOVER:.3f} N a motor, v_h {VH:.2f} m/s, disc r {R}; q at the disc {0.5 * RHO * VH ** 2:.0f} Pa  ({time.time() - t0:.0f} s)")
    print(f"{'item':22s}{'where':7s}{'area mm2':>10s}{'mean depth':>11s}{'v m/s':>7s}{'drag mN':>9s}{'% hover':>9s}")
    for (k, w), r in rows[:(60 if DETAIL else 28)]:
        print(f"{k:22s}{w:7s}{r['A']:10.0f}{r['zA'] / r['A']:11.1f}{r['vA'] / r['A']:7.1f}{r['F'] * 1e3:9.1f}{100 * r['F'] / (4 * T_HOVER):9.2f}")
    below = sum(r["F"] for (k, w), r in rows if w == "below")
    print(f"total {tot * 1e3:.0f} mN of 4 x {T_HOVER * 1e3:.0f}: {100 * tot / (4 * T_HOVER):.2f} % of hover (below the disc {100 * below / (4 * T_HOVER):.2f}, above {100 * (tot - below) / (4 * T_HOVER):.2f}); "
          f"hover power +{150 * tot / (4 * T_HOVER):.1f} %, ~{HOVER_MIN * 1.5 * tot / (4 * T_HOVER):.2f} min of {HOVER_MIN}")
    if "--json" in a:
        json.dump({f"{k}|{w}": r for (k, w), r in rows}, open(a[a.index("--json") + 1], "w"), indent=1)
