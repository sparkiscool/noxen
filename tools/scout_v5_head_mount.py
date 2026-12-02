"""Scout v5 head mount: what holds the camera head, how stiff it is and where its modes lie against the props (2 Dec, Spark: "this camera mount
does not look stable at all ... is it just secured on by one rod ... make the camera mounted to an actual rod like a node").

Model (the cage's own beam frame, tools/cage_loads.py: Euler beams, rigid joints, carbon E 120 GPa as the frame model has it): every cage rod and node
of tools/scout_v5_shape.py, the core (chassis, keel, pack, electronics, 600 g) one rigid body clamped at its CG with the printed sockets on it, the
6 x 4 boom a beam from its socket's mouth in the nose block (x 43.4) to the head frame's socket mouth (x 79), the head frame a rigid body there with
the head (camera, cradle, horn, SG90, frame: 82 g) lumped at its CG with its own inertia, and the TIES: 3.0 rods from anchor points on the head frame
to cage nodes (tools/scout_v5_shape.py HEAD_TIES). Tags: E (the tube's E and G are the frame model's 120 GPa and E / 2.6: a roll-wrapped tube is
softer in torsion, so the torsion numbers read high until a bench tap test), C (the geometry).
Props: 2004 motors on 4S, 5.1 in 3-blade: hover ~8 000 rpm, full throttle ~22 000 rpm (E: KV not yet known, dimensions.md 19): 1x 133..367 Hz, 2x 267..733,
the blade pass (3x) 400..1100. A mode is "clear of 1x" when it lies above 1.15 x the 1x top (the strong line: a prop's residual unbalance); the 2x and 3x lines
cannot be cleared by any mount this size (they cover everything above 267 Hz), they are smaller (a balanced prop) and reported with their overlaps.
    python tools/scout_v5_head_mount.py [--ties HA-RF,HB-RF]
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE); sys.path.insert(0, ROOT)
import cage_loads as cl                                                          # noqa: E402
import scout_v5_shape as S                                                       # noqa: E402

cl.NU = 11.0                                                                     # the tube's torsion modulus G = E / (2 (1 + NU)) = 5 GPa (E: a roll-wrapped carbon tube, not the frame model's E / 2.6)
RPM = (8000.0, 22000.0)                                                          # hover .. full throttle (E)
BOOM_SEC = dict(E=cl.E_CARBON, A=math.pi * (3.0 ** 2 - 2.0 ** 2), I=math.pi / 4 * (3.0 ** 4 - 2.0 ** 4))
ROD_SEC = cl.RODS
HEAD_MASS_PARTS = ("camera", "servo", "horn", "cradle", "head_frame")
BOOM_ROOT_X, BOOM_FREE_X = S.BOOM["x0"] + S.BOOM["depth"], S.BOOM["x1"] - S.BOOM["depth"]     # mouth of the nose block's socket, mouth of the head frame's


def bands():
    f1 = [r / 60.0 for r in RPM]
    return {"1x": (f1[0], f1[1]), "2x": (2 * f1[0], 2 * f1[1]), "3x (blade pass)": (3 * f1[0], 3 * f1[1])}


def head_mass(extra=()):
    """(grams, cg, inertia tensor kg mm2 about the cg) of the head from the drawn meshes: the camera, SG90, horn, cradle, head frame (+ extra (g, point))"""
    import trimesh
    a = json.load(open(os.path.join(ROOT, "systems", "scout_v5.assembly.json")))
    M, C, I = [], [], []
    for p in a["parts"]:
        i = p["id"][len("scout_v5_"):]
        if i not in HEAD_MASS_PARTS:
            continue
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh")
        c = m.center_mass if (m.is_watertight and abs(m.volume) > 1e-6) else m.bounds.mean(0)
        Ic = (m.moment_inertia / max(abs(m.volume), 1e-9) * p["mass_g"]) if (m.is_watertight and abs(m.volume) > 1e-6) else np.diag([p["mass_g"] * 100.0] * 3)
        M.append(p["mass_g"]); C.append(c); I.append(Ic)
    for g, pt in extra:
        M.append(g); C.append(np.asarray(pt, float)); I.append(np.diag([g * 4.0] * 3))
    M = np.array(M); C = np.array(C); cg = (M[:, None] * C).sum(0) / M.sum()
    T = np.zeros((3, 3))
    for m_, c_, i_ in zip(M, C, I):
        d = c_ - cg; T += i_ + m_ * ((d @ d) * np.eye(3) - np.outer(d, d))
    return float(M.sum()), cg, T / 1000.0                                          # g mm2 -> kg mm2


def build(ties=(), tie_pts=None, extra_mass=()):
    """-> frame, point ids, load (g per node), rotary (per node 3 values g mm2 or None), names"""
    fr = cl.Frame(); pid = {}
    for k, p in S.NODES.items():
        if k in S.HEAD_PRINTED:
            continue                                                             # the stays are this model's ties
        pid[k] = fr.node(p, tol=1e-6)
    mass = {i: (5.0 if k in S.NODE_PARTS else 0.0) for k, i in pid.items()}
    for i, j in S.RODS:
        if (i, j) in S.HEAD_RODS:
            continue
        L = float(np.linalg.norm(S.P(i) - S.P(j)))
        fr.member(f"{i}-{j}", pid[i], pid[j], ROD_SEC, "rod"); g = S.ROD_G_MM * L / 2; mass[pid[i]] += g; mass[pid[j]] += g
    core_g = 600.0; ic = fr.node((0.0, 0.0, -1.0), tol=1e-6); mass[ic] = core_g
    for k in S.PRINTED:
        fr.member(f"core {k}", ic, pid[k], cl.STIFF, "stiff")
    # the boom: root at the nose block's socket mouth, free span to the head frame's socket mouth
    z = S.BOOM["z"]; xs = np.linspace(BOOM_ROOT_X, BOOM_FREE_X, 5)
    bp = [fr.node((x, 0.0, z), tol=1e-6) for x in xs]
    fr.member("core boom", ic, bp[0], cl.STIFF, "stiff")
    for a_, b_ in zip(bp[:-1], bp[1:]):
        fr.member("boom", a_, b_, BOOM_SEC, "boom")
        L = float(np.linalg.norm(fr.pts[a_] - fr.pts[b_])); g = 1.6 / (S.BOOM["x1"] - S.BOOM["x0"]) * L / 2; mass[a_] = mass.get(a_, 0) + g; mass[b_] = mass.get(b_, 0) + g
    hg, hcg, hI = head_mass(extra_mass)
    ih = bp[-1]; ihc = fr.node(hcg, tol=1e-6)
    fr.member("head frame", ih, ihc, cl.STIFF, "stiff"); mass[ihc] = hg
    anchors = {}
    for nm, (pt, far) in (tie_pts or {}).items():
        a_ = fr.node(pt, tol=1e-6); anchors[nm] = a_
        fr.member(f"{nm} anchor", ih, a_, cl.STIFF, "stiff")
        if isinstance(far, str):
            far_id = pid[far]; far_pt = S.P(far)
        else:                                                                    # a point on the core (a printed socket in the chassis or the keel)
            far_pt = np.asarray(far, float); far_id = fr.node(far_pt, tol=1e-6); fr.member(f"core {nm}", ic, far_id, cl.STIFF, "stiff")
        L = float(np.linalg.norm(np.asarray(pt, float) - far_pt))
        fr.member(f"{nm}-tie", a_, far_id, ROD_SEC, "tie"); g = S.ROD_G_MM * L / 2; mass[a_] = mass.get(a_, 0) + g; mass[far_id] = mass.get(far_id, 0) + g
    return fr, pid, mass, ic, ihc, hI, hg, hcg


def stays():
    """the drawn stays: {name: (point on the head frame, the keel point or the cage node it ends on)} from tools/scout_v5_shape.py HEAD_RODS"""
    return {f"{a}-{b}": (tuple(S.P(a)), (tuple(S.P(b)) if b in S.HEAD_PRINTED else b)) for a, b in S.HEAD_RODS}


def analyse(tie_pts=None, extra_mass=(), label=""):
    from scipy.linalg import eigh
    fr, pid, mass, ic, ihc, hI, hg, hcg = build(tie_pts=tie_pts, extra_mass=extra_mass)
    K, _ = fr.assemble(); n = len(fr.pts)
    M = np.zeros(6 * n)
    for i in range(n):
        m = max(mass.get(i, 0.0), 1e-3); M[6 * i:6 * i + 3] = m; M[6 * i + 3:6 * i + 6] = m * 25.0
    M[6 * ihc + 3:6 * ihc + 6] = np.diag(hI) * 1000.0 / 1.0                      # kg mm2 -> g mm2 (the head's own inertia)
    free = np.array([d for d in range(6 * n) if d // 6 != ic])
    w2, V = eigh(K[np.ix_(free, free)], np.diag(M[free]))
    f = np.sqrt(np.clip(w2, 0, None)) * 1000.0 / (2 * math.pi)
    hd = np.array([free.tolist().index(6 * ihc + k) for k in range(6)])
    modes = []
    for k in range(min(40, len(f))):
        v = V[:, k]; ke = M[free] * v * v; share = float(ke[hd].sum() / ke.sum())
        if share > 0.4:
            a6 = np.abs(v[hd]) * np.array([1, 1, 1, 25.0, 25.0, 25.0])                  # translations, rotations x 25 mm (the head's reach)
            kind = ("sway x", "sway y", "sway z", "roll about x", "pitch about y", "yaw about z")[int(np.argmax(a6))]
            modes.append(dict(hz=round(float(f[k]), 1), head_share=round(share, 2), kind=kind))
    # static stiffness at the head's CG (N/mm) and roll stiffness (N mm / rad)
    out = {}
    Kf = K[np.ix_(free, free)]
    for nm, dof in (("x", 0), ("y", 1), ("z", 2), ("roll", 3)):
        F = np.zeros(len(free)); F[free.tolist().index(6 * ihc + dof)] = 1.0
        u = np.linalg.solve(Kf, F); out[nm] = round(float(1.0 / u[free.tolist().index(6 * ihc + dof)]), 1)
    return dict(label=label, head_g=round(hg, 1), head_cg=[round(float(v), 1) for v in hcg], stiffness=out, modes=modes[:6])


G = 9.81e-3                                                                      # N per g per g


def tie_loads(tie_pts=None):
    """the stays' worst end force on the head frame and the keel over the head's cases: 35 g crash in 14 directions on the head's mass at its CG,
    flight 4 g down, the hand's 50 N on the camera's front (down, up, to each side, back); the core clamped. -> ({node: {rod name: dict(axial, side,
    moment, case)}}, {case: head frame socket forces}) in the frame model's node_loads form (tools/scout_v5_shape.py sockets())"""
    tie_pts = tie_pts or stays()
    fr, pid, mass, ic, ihc, hI, hg, hcg = build(tie_pts=tie_pts)
    tip = fr.node((S.AXIS[0] + S.CAM["back"] + S.CAM["depth"] + 3.0, 0.0, S.AXIS[2]), tol=1e-6)            # the camera's front, where a hand pushes
    fr.member("camera tip", ihc, tip, cl.STIFF, "stiff")
    K, cache = fr.assemble(); n = len(fr.pts); free = np.array([d for d in range(6 * n) if d // 6 != ic]); Kf = K[np.ix_(free, free)]
    cases = []
    for d in cl.crash_dirs():
        cases.append((f"crash 35 g {np.round(d, 2).tolist()}", ihc, np.asarray(d, float) * hg * G * 35.0))
    cases.append(("flight 4 g", ihc, np.array([0.0, 0.0, -hg * G * 4.0])))
    for nm, d in (("down", (0, 0, -1)), ("up", (0, 0, 1)), ("left", (0, 1, 0)), ("right", (0, -1, 0)), ("back", (-1, 0, 0))):
        cases.append((f"hand 50 N {nm} on the camera", tip, np.asarray(d, float) * 50.0))
    out = {}; forces = {}
    for nm, at, F in cases:
        f = np.zeros(6 * n); f[6 * at:6 * at + 3] = F
        u = np.zeros(6 * n); u[free] = np.linalg.solve(Kf, f[free])
        for m, (kl, T, idx) in zip(fr.members, cache):
            if m["kind"] != "tie":
                continue
            fl = kl @ (T @ u[idx]); R = T[:3, :3]; rod = m["name"][:-4]                               # "HT0-KT0-tie" -> "HT0-KT0"
            forces.setdefault(nm, {})[rod] = tuple((-R.T @ fl[o:o + 3]).tolist() for o in (0, 3))   # the stay's action on the head frame's socket: force, moment (global)
            for end, node, o in ((0, rod.split("-")[0], 0), (1, rod.split("-")[1], 6)):
                ax = abs(fl[o]); sh = float(np.hypot(fl[o + 1], fl[o + 2])); mo = float(np.hypot(fl[o + 4], fl[o + 5]))
                cur = out.setdefault(node, {}).setdefault(rod, dict(axial=0.0, side=0.0, moment=0.0, case=""))
                if ax + sh * 10 + mo / 10 > cur["axial"] + cur["side"] * 10 + cur["moment"] / 10:
                    cur.update(axial=round(float(ax), 1), side=round(sh, 1), moment=round(mo, 1), case=nm)
    tie_loads.cases = forces
    return out


def verdict(res):
    b = bands(); top1 = b["1x"][1]; need = 1.15 * top1
    first = min((m["hz"] for m in res["modes"]), default=0.0)
    return first, need, first >= need


if __name__ == "__main__":
    print({k: tuple(round(x) for x in v) for k, v in bands().items()}, "Hz")
    r0 = analyse(label="boom only")
    print(json.dumps(r0, indent=1)); print("first head mode %.0f Hz, need >= %.0f: %s" % verdict(r0))
