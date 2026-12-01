"""Scout v5 stress test (1 Dec, Spark: "do a full chassis like stress test Make sure like it's as strong as possible"; "I'm not going to do an
actual anti-crash test while keeping it live": this stands in for one, so it is conservative). ANALYSIS ONLY: the engine's voxel FE
(topo/fem.py, topo/part.py: the as-built strength check of topo/build.py) on the DRAWN meshes, nothing generated, no optimisation.

  parts     chassis (h 1.4, 296k cells), keel (h 1.2), the belly node K0 (h 0.6) and the head frame (h 0.75): each its own solve, one at a
            time. The lid is a 2.0 plate on three screws: a hand calculation (below); the cage's rods and sockets are the frame model's
            (tools/scout_cage_loads.py, systems/scout_v5.appendix.html).
  material  PCTG from topo/material.py at its LOWER bound (its own note: data sheets 40-50 MPa: Xt 40, Zt = S = 20 across the layers,
            x 0.85 knock-down), the classes' own factors: crash 1.1, flight 4.0 (the fatigue knock-down on every flying load).
  index     stress / allowable at each cell's centre AND its 8 Gauss points (the engine's gate reads the centre only: a wall two cells
            thick in bending reads half its surface stress there, 0.79 at the Gauss points), in-layer (von Mises) and across the layers
            (layer tension with interlayer shear), the larger. Cells touching a loaded or held node are left out, as in the engine.
  targets   0.5 flight (with the fatigue factor), 0.7 crash, handling and assembly (Spark: conservative; the standard is 1.0).
  cases     each its own, none guessed:
            flight    hover 1 g, 4 g on the thrust axis, 2 g lateral x / y (dimensions.md L); per motor full thrust 11.8 N x 1.5 with
                      0.13 N m torque and an 11 N imbalance across / along the arm (parts/scout_v4_frame/part.py's, EMAX's table)
            crash     per motor a prop strike (1.0 N m + a 17 N blow + thrust); every case of the frame model with its own socket forces
                      and end moments and 35 g (6 g landing) on every carried mass at its CG: 14 directions, a corner hit on every hull
                      node alone, the landing on the belly nodes, rough landings, a landing on each side; the pack's 175 g on its strap,
                      plate, walls and lips in each; the head's 82 g on the boom's socket in each (nose first: 28 N, 2.2 N m)
            handling  50 N on a motor pad up and down (dimensions.md L); 50 N on the keel's wall; a carry by one cage node is under a
                      seventh of that node's corner hit (7 N against 250 N)
            assembly  topo/handling.py's numbers: inserts set (30 N the iron's push), screws driven (M3 0.4, M2.5 0.25, M2 0.15 N m)
  supports  the faces a part bolts to: the chassis on its four keel bosses (the pack and keel, the heaviest mass, hang there; the keel
            bosses' own assembly cases on the motor pads), the keel on its four bolt holes, a node on its rods' bores, the head frame on
            the boom's bore.
Writes systems/scout_v5.stress.json and, with --field <file.npz>, each part's cell indices for the picture (--picture before.npz after.npz out.png).
    python tools/scout_v5_stress.py [chassis keel node_k0 head_frame] [--field f.npz] [--tag before|after] [--mesh chassis=<file.stl>]
"""
import json, math, os, sys, time
import numpy as np, trimesh
import manifold3d as mf

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools")); sys.path.insert(0, ROOT)
import scout_v5_shape as S                                                         # noqa: E402
from topo import material as TM                                                    # noqa: E402
from topo.part import Part, LoadCase                                               # noqa: E402
from topo.fem import Solver, LOCAL                                                 # noqa: E402
from topo import handling as HD                                                    # noqa: E402

TM.MATERIALS["PCTG-low"] = TM.Material("PCTG-low", E=2500.0, Ez=0.8 * 2500.0, nu=0.38, Xt=40.0, Zt=20.0, S=20.0, density=1.23)
MAT = TM.MATERIALS["PCTG-low"]
TARGET = {"flight": 0.5, "crash": 0.7}
G = 9.81e-3                                                                        # N per gram per g
T_MAX, DYN, Q_PEAK, F_IMB, Q_STRIKE, F_STRIKE = 11.8, 1.5, 130.0, 11.0, 1000.0, 17.0   # parts/scout_v4_frame/part.py
OUT = os.path.join(ROOT, "systems", "scout_v5.stress.json")
box, cyl, U, man, along = S.box, S.cyl, S.U, S.man, S.along


def gauss_B(h):
    """B (6 x 24) at the centre and the 8 Gauss points of the 8-node brick, LOCAL node order, Voigt xx yy zz xy yz zx"""
    s = 2.0 * np.array(LOCAL, float) - 1.0; g = 1.0 / math.sqrt(3.0); out = []
    for xi in [(0.0, 0.0, 0.0)] + [(a * g, b * g, c * g) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]:
        B = np.zeros((6, 24))
        for a in range(8):
            d = [s[a, i] * (1 + s[a, (i + 1) % 3] * xi[(i + 1) % 3]) * (1 + s[a, (i + 2) % 3] * xi[(i + 2) % 3]) / 8.0 * 2.0 / h for i in range(3)]
            B[0, 3 * a], B[1, 3 * a + 1], B[2, 3 * a + 2] = d
            B[3, 3 * a], B[3, 3 * a + 1] = d[1], d[0]
            B[4, 3 * a + 1], B[4, 3 * a + 2] = d[2], d[1]
            B[5, 3 * a + 2], B[5, 3 * a] = d[0], d[2]
        out.append(B)
    return out


class Model:
    def __init__(self, name, mesh, h, log=print):
        self.name, self.log = name, log
        m = man(mesh); far = box(900, 901, 900, 901, 900, 901)
        self.p = Part(name, h, m, far, m, build="+z", material="PCTG", log=lambda s_: None)
        self.cells = self.p.solid.copy(); self.cen = self.p.cell_centres(); self.cases = []; self.rate = np.ones(self.p.nel, bool)
        nx, ny, nz = self.p.nshape
        I, J, K = np.meshgrid(np.arange(nx), np.arange(ny), np.arange(nz), indexing="ij")
        o = np.array(self.p.origin); self.npos = o + np.stack([I.ravel(), J.ravel(), K.ravel()], 1) * h
        log(f"{name}: h {h}, grid {self.p.shape} = {self.p.nel:,} cells, {int(self.cells.sum()):,} of material ({self.cells.sum() * h ** 3 / 1000 * MAT.density:.1f} g)")

    def nodes(self, region, what):
        el = self.p.elems(region, self.cells, what=what)
        if not len(el):
            raise ValueError(f"{self.name}: {what}: no cells")
        return self.p.nodes_of(el)

    def support(self, name, region):
        self.p.support(name, region)

    def wrench(self, F, nodes, force, at=None, moment=None):
        """a force at a point and a moment, spread over the nodes as a rigid pattern: f_i = F / n + b x r_i with sum(r_i x f_i) = M"""
        x = self.npos[nodes]; c = x.mean(0); r = x - c; force = np.asarray(force, float)
        M = np.zeros(3) if moment is None else np.asarray(moment, float).copy()
        if at is not None:
            M += np.cross(np.asarray(at, float) - c, force)
        f = np.tile(force / len(nodes), (len(nodes), 1))
        if np.linalg.norm(M) > 1e-9:
            Jm = (r ** 2).sum() * np.eye(3) - r.T @ r
            b = np.linalg.lstsq(Jm, M, rcond=None)[0]; f += np.cross(b, r)
        for a in range(3):
            np.add.at(F, 3 * nodes + a, f[:, a])

    def case(self, name, cls, loads, support="default", accel=None, group=None):
        """loads: [(nodes, force, at, moment)]; accel: g vector on the part's own material"""
        F = np.zeros(self.p.ndof); alln = []
        for nd, force, at, mom in loads:
            self.wrench(F, nd, force, at, mom); alln.append(nd)
        net = F.reshape(-1, 3).sum(0) + (np.zeros(3) if accel is None else (self.cells & self.rate).sum() * MAT.density * 1e-6 * self.p.h ** 3 * 9.81 * np.asarray(accel, float))
        self.cases.append(dict(name=name, cls=cls, F=F, support=support, net=float(np.linalg.norm(net)), gross=float(np.abs(F).sum()), accel=None if accel is None else np.asarray(accel, float),
                               nodes=np.unique(np.concatenate(alln)) if alln else np.zeros(0, int), group=group or cls))

    def solve(self):
        p = self.p; t0 = time.time(); C = TM.stiffness(MAT, 2)
        sol = Solver(p.shape, p.h, C, p.supports, active=self.cells, backend="auto", log=lambda s_: self.log("  " + s_))
        g = sol.grid; A = self.cells
        F = np.zeros((p.ndof, len(self.cases)))
        for q, c in enumerate(self.cases):
            F[:, q] = c["F"]
            if c["accel"] is not None:
                fe = np.tile(MAT.density * 1e-6 * p.h ** 3 * 9.81 * c["accel"] / 8.0, 8)
                F[:, q] += g.to_flat(g.scatter((A.astype(float)[:, None] * fe[None, :])[None]))[:, 0]
        Uu = sol.solve(np.where(A, 1.0, 1e-9), F, [c["support"] for c in self.cases], keys=[c["name"] for c in self.cases])
        edof = g.edof(); enodes = edof[:, ::3] // 3
        fixed = np.zeros(p.nn, bool)
        for fx in p.supports.values():
            fixed |= fx.any(1)
        Bs = gauss_B(p.h); CB = [C @ B for B in Bs]
        Mv = np.array([[1, -.5, -.5, 0, 0, 0], [-.5, 1, -.5, 0, 0, 0], [-.5, -.5, 1, 0, 0, 0], [0, 0, 0, 3, 0, 0], [0, 0, 0, 0, 3, 0], [0, 0, 0, 0, 0, 3.]])
        idx_all = np.where(A)[0]; rows = []; field = {k: np.zeros(len(idx_all)) for k in TARGET}; fcase = {k: np.full(len(idx_all), -1) for k in TARGET}
        centre = np.zeros(len(self.cases))
        for q, c in enumerate(self.cases):
            hot = fixed.copy(); hot[c["nodes"]] = True
            keep = ~hot[enodes[idx_all]].any(1) & self.rate[idx_all]
            Axy, Az, As = TM.allowables(MAT, c["cls"])
            ue = Uu[:, q][edof[idx_all]]; best = np.zeros(len(idx_all))
            for k, cb in enumerate(CB):
                sg = ue @ cb.T
                vm = np.sqrt(np.maximum(np.einsum("ei,ij,ej->e", sg, Mv, sg), 0.0))
                f2 = np.sqrt((np.maximum(sg[:, 2], 0.0) / Az) ** 2 + (sg[:, 4] ** 2 + sg[:, 5] ** 2) / As ** 2)
                v = np.maximum(vm / Axy, f2) * keep
                if k == 0:
                    centre[q] = v.max()
                best = np.maximum(best, v)
            j = int(np.argmax(best))
            rows.append(dict(case=c["name"], cls=c["cls"], group=c["group"], index=round(float(best[j]), 3), centre=round(float(centre[q]), 3), at=self.cen[idx_all[j]].round(1).tolist()))
            up = best > field[c["cls"]]; field[c["cls"]][up] = best[up]; fcase[c["cls"]][up] = q
        self.log(f"  solved {len(self.cases)} cases in {time.time() - t0:.0f} s")
        return rows, idx_all, field, fcase


# ---- shared: the frame model's cases ---------------------------------------------------------------------------------------------
def frame_cases():
    A = json.load(open(os.path.join(ROOT, "systems", "scout_v5.assembly.json")))
    Mm = {p["id"][9:]: trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh") for p in A["parts"]}
    core = S.mass_cg(A["parts"], Mm, skip=("cage_rods", "node_"))
    rec, _ = S.frame_check(*core)
    K = S.sockets(rec["node_loads"])
    return A, Mm, rec, K


def mass_of(A, Mm, ids):
    g, s = 0.0, np.zeros(3)
    for p in A["parts"]:
        nm = p["id"][9:]
        if nm in ids:
            m = Mm[nm]; c = m.center_mass if (m.is_watertight and abs(m.volume) > 1e-6) else m.bounds.mean(0)
            g += p["mass_g"]; s += p["mass_g"] * np.asarray(c)
    return g, s / max(g, 1e-9)


def socket_loads(mdl, K, rec_case, part_id):
    """the rods' forces and end moments of one frame-model case on the sockets printed into this part"""
    out = []
    for k, pid in S.PRINTED.items():
        if pid != part_id:
            continue
        (nm, o, u), = S.members(k); s = K[(k, nm)]; mem = rec_case["members"][nm]
        nd = mdl.sock_nodes[k]
        out.append((nd, mem["N"] * u, S.P(k) + u * (s["s0"] + s["depth"] / 2), np.asarray(mem["Mv_i"], float)))
    return out


def crash_label(c):
    n = c["name"]
    return "landing" if "landing" in n else "corner hit" if "corner hit" in n else "crash 35 g"


# ---- the chassis -----------------------------------------------------------------------------------------------------------------
def chassis_model(h=1.4, log=print):
    import parts.scout_v5_lib as LB
    A, Mm, rec, K = frame_cases()
    mesh = trimesh.load(MESH.get("chassis") or os.path.join(ROOT, "parts", "scout_v5_chassis", "part.stl"), force="mesh")
    # the keel's top plate under the floor as a stand-in (a 2.8 slab 1.4 under the floor, joined to it only by an O10 column at each of the
    # four bolts): the pack's and the keel's inertia and the keel's sockets' cage forces reach the chassis through the four bolts, as built,
    # and every flight and crash case is a balanced free body (the one held patch at the slab's middle carries only what a hand does)
    slab = box(S.KX0, S.KX1, -S.YKW, S.YKW, -4.2, -1.4); cols = U([cyl(x, y, -1.5, 0.1, 5.0, 24) for x, y in S.KEEL_BOLTS])
    m = Model("scout_v5_chassis", S.tm(man(mesh) + slab + cols), h, log)
    m.rate = m.cen[:, 2] > -0.05                                                    # the stand-in is not rated, nor weighed
    m.support("default", box(-22.0, -8.0, -6.0, 6.0, -4.3, -1.3))
    Pn = m.nodes(slab, "the keel's plate (stand-in)")
    keel_side = [mass_of(A, Mm, (nm_,)) for nm_ in ("pack", "keel", "flow")]
    m.support("pads", U([cyl(mx, my, 0.0, S.PAD_T, 9.0, 32) for mx, my in S.MOTORS]))
    pad = [m.nodes(cyl(mx, my, S.PAD_T - 2.0, S.PAD_T + 1, 11.0, 32) - cyl(mx, my, -1, 20, 4.0, 16), f"pad {i}") for i, (mx, my) in enumerate(S.MOTORS)]
    fc = m.nodes(U([cyl(x, y, LB.FC_POST_Z - 2.5, LB.FC_POST_Z + 1, 3.7, 16) for x, y in LB.FC_POSTS]), "FC posts")
    rx = m.nodes(U([cyl(x, y, LB.RADXA_POST_Z - 2.5, LB.RADXA_POST_Z + 1, 3.8, 16) for x, y in LB.RADXA_POSTS]), "Radxa posts")
    kb = m.nodes(U([cyl(x, y, S.FLOOR + 3.0, S.FLOOR + 7.0, 3.6, 16) for x, y in S.KEEL_BOLTS]), "keel bosses")
    lb = m.nodes(U([cyl(x, y, S.WALL_Z - 3.0, S.WALL_Z + 1, 3.0, 16) for x, y in LB.LID_SCREWS]), "lid bosses")
    fl = m.nodes(box(-71, -22, -30, 30, -1, S.FLOOR + 0.1), "aft floor")
    blk = m.nodes(box(S.XO, S.XO + S.XT60["body"], S.PLUG_Y - 12, S.PLUG_Y + 12, 0, 20), "plug block")
    bs = m.nodes(along((S.XO, 0, S.BOOM["z"]), (1, 0, 0), 0.0, 1.0 + S.BOOM["depth"], S.BOOM_BORE + 3.2) - along((S.XO, 0, S.BOOM["z"]), (1, 0, 0), -5, 40, S.BOOM_BORE), "boom socket")
    m.sock_nodes = {}
    for k, pid in S.PRINTED.items():
        if pid == "scout_v5_chassis":
            (nm, o, u), = S.members(k); s = K[(k, nm)]
            m.sock_nodes[k] = m.nodes(along(S.P(k), u, s["s0"], s["s0"] + s["depth"], S.BORE_R + s["wall"] + 0.3) - along(S.P(k), u, -5, 40, S.BORE_R), f"socket {k}")
    head = mass_of(A, Mm, ("camera", "servo", "horn", "cradle", "head_frame", "boom", "led_strip_l", "led_strip_r"))
    head = (head[0] - 2 * 0.9, head[1])
    carried = [("motor %d" % (i + 1), pad[i], S.mass_cg([p for p in A["parts"] if p["id"][9:] in (f"motor_{i + 1}", f"blades_{i + 1}")], Mm)) for i in range(4)]
    carried += [("FC", fc, mass_of(A, Mm, ("fc",))), ("Radxa", rx, mass_of(A, Mm, ("radxa",))), ("UBEC, XR2, switch", fl, mass_of(A, Mm, ("ubec", "xr2", "led_switch"))),
                ("XT60", blk, mass_of(A, Mm, ("xt60",))), ("lid", lb, mass_of(A, Mm, ("lid",))), ("head and boom", bs, mass_of(A, Mm, ("camera", "servo", "horn", "cradle", "head_frame", "boom")))]
    mass_carried = sum(c[2][0] for c in carried)
    cage_g = sum(p["mass_g"] for p in A["parts"] if p["id"][9:].startswith(("node_", "cage_rods", "led_carrier", "led_strip", "led_lead")))
    all_g = sum(p["mass_g"] for p in A["parts"])
    log(f"  carried on the chassis: {mass_carried:.0f} g ({', '.join(f'{n} {c[0]:.0f}' for n, _, c in carried)}); cage {cage_g:.0f} g on the sockets; all up {all_g:.0f} g")

    def inertia(d, g_):
        return [(nd, c[0] * G * g_ * np.asarray(d, float), c[1], None) for _, nd, c in carried] + [(Pn, c[0] * G * g_ * np.asarray(d, float), c[1], None) for c in keel_side]

    def keel_sockets(rc):
        out = []
        for k, pid in S.PRINTED.items():
            if pid == "scout_v5_keel":
                (nm, o, u), = S.members(k); mem = rc["members"][nm]
                out.append((Pn, mem["N"] * u, S.P(k), np.asarray(mem["Mv_i"], float)))
        return out
    # flight: thrust on the four pads against every mass's weight; the cage's weight on the chassis' sockets (its 6 of the 16 printed sockets)
    def flight(name, az, lat=(0, 0)):
        d = np.array([lat[0], lat[1], -az], float); T = all_g * G * az / 4.0
        ld = [(pad[i], (0, 0, T), (S.MOTORS[i][0], S.MOTORS[i][1], S.Z_PROP), None) for i in range(4)] + inertia(d, 1.0)
        ld += [(nd, cage_g * G * d * (6 / 16.0) / len(m.sock_nodes), None, None) for nd in m.sock_nodes.values()] + [(Pn, cage_g * G * d * (10 / 16.0), (0.0, 0.0, 0.0), None)]
        m.case(name, "flight", ld, accel=d, group="flight")
    flight("hover 1 g", 1.0); flight("flight 4 g on the thrust axis", 4.0); flight("flight 1 g + 2 g lateral x", 1.0, (2, 0)); flight("flight 1 g + 2 g lateral y", 1.0, (0, 2))
    # one motor's load is balanced by the whole drone's inertia (inertia relief): every carried mass and the cage get their share of the rigid
    # body's acceleration; the pack's and the keel's share is the reaction at the keel bosses
    pts = [(p_["mass_g"], (Mm[p_["id"][9:]].center_mass if (Mm[p_["id"][9:]].is_watertight and abs(Mm[p_["id"][9:]].volume) > 1e-6) else Mm[p_["id"][9:]].bounds.mean(0))) for p_ in A["parts"] if p_["mass_g"] > 0]
    mt = sum(q[0] for q in pts); cgt = sum(q[0] * np.asarray(q[1]) for q in pts) / mt
    Ic = sum(q[0] * ((np.asarray(q[1]) - cgt) @ (np.asarray(q[1]) - cgt) * np.eye(3) - np.outer(np.asarray(q[1]) - cgt, np.asarray(q[1]) - cgt)) for q in pts)
    Ic += np.diag([1.0, 1.0, 1.0]) * sum(p_["mass_g"] for p_ in A["parts"] if p_["id"][9:].startswith(("node_", "cage_rods"))) * 110.0 ** 2 * 0.5   # the cage's spread about its own CG (r ~110), E
    cage_cg = np.array([0.0, 0.0, 0.0])

    def relief(force, at, moment):
        force = np.asarray(force, float); Mc = np.asarray(moment, float) + np.cross(np.asarray(at, float) - cgt, force)
        a = force / (mt * G); al = np.linalg.solve(Ic, Mc) / G                      # in g and g / mm
        out = [(nd, -c[0] * G * (a + np.cross(al, c[1] - cgt)), c[1], None) for _, nd, c in carried]
        fc_ = -cage_g * G * (a + np.cross(al, cage_cg - cgt)) * (6 / 16.0) / len(m.sock_nodes)
        out += [(Pn, -c[0] * G * (a + np.cross(al, c[1] - cgt)), c[1], None) for c in keel_side]
        out.append((Pn, -cage_g * G * (a + np.cross(al, cage_cg - cgt)) * (10 / 16.0), cage_cg, None))
        return out + [(nd, fc_, None, None) for nd in m.sock_nodes.values()]
    T = T_MAX * DYN
    for i, (mx, my) in enumerate(S.MOTORS):
        at = (mx, my, S.Z_PROP); u = np.array([mx, my, 0.0]) / math.hypot(mx, my); v = np.cross([0, 0, 1.0], u)
        for qs, lab, e in ((1, "across", v), (-1, "along", u)):
            m.case(f"motor {i + 1}: thrust {T:.1f} N + torque {qs * Q_PEAK / 1000:+.2f} N m + imbalance {F_IMB:.0f} N {lab} the arm", "flight",
                   [(pad[i], np.array([0, 0, T]) + F_IMB * e, at, (0, 0, qs * Q_PEAK))] + relief(np.array([0, 0, T]) + F_IMB * e, at, (0, 0, qs * Q_PEAK)), group="motor")
            m.case(f"motor {i + 1}: prop strike {qs * Q_STRIKE / 1000:+.1f} N m + {F_STRIKE:.0f} N blow + thrust", "crash",
                   [(pad[i], np.array([0, 0, T_MAX]) + qs * F_STRIKE * v, at, (0, 0, -qs * Q_STRIKE))] + relief(np.array([0, 0, T_MAX]) + qs * F_STRIKE * v, at, (0, 0, -qs * Q_STRIKE)), group="prop strike")
        for sg in (1, -1):
            m.case(f"handling: {HD.HAND_N:.0f} N {'up' if sg > 0 else 'down'} on motor pad {i + 1}", "crash", [(pad[i], (0, 0, sg * HD.HAND_N), (mx, my, S.PAD_T), None)], group="handling")
    for c in rec["cases"]:
        d = np.asarray(c["d"], float)
        m.case(c["name"], "crash" if c["g"] > 10 else "flight", socket_loads(m, K, c, "scout_v5_chassis") + keel_sockets(c) + inertia(d, c["g"]), accel=d * c["g"], group=crash_label(c))
    # assembly (topo/handling.py): the iron's push on each kind of insert boss, the driver's torque on each kind of screw boss
    one = lambda nd, f, mz: [(nd, f, None, (0, 0, mz))]
    for lab, nd, th, sup in (("FC posts' M3", fc, "M3", "default"), ("Radxa posts' M2.5", rx, "M2.5", "default"), ("keel bosses' M3", kb, "M3", "pads")):
        m.case(f"assembly: inserts set, {HD.INSTALL_N:.0f} N on each of the {lab}", "crash", [(nd, (0, 0, -4 * HD.INSTALL_N), None, None)], support=sup, group="assembly")
        m.case(f"assembly: screws driven, {HD.TORQUE_NM[th]} N m on each of the {lab}", "crash", one(nd, (0, 0, 0), 0.0)[:0] + per_boss(m, nd, HD.TORQUE_NM[th] * 1000.0), support=sup, group="assembly")
    m.case(f"assembly: lid screws driven, {HD.TORQUE_NM['M2']} N m on each boss", "crash", per_boss(m, lb, HD.TORQUE_NM["M2"] * 1000.0), group="assembly")
    for i in range(4):
        m.case(f"assembly: motor {i + 1}'s screws driven, 4 x {HD.TORQUE_NM['M2']} N m", "crash", [(pad[i], (0, 0, 0), None, (0, 0, 4 * HD.TORQUE_NM["M2"] * 1000.0))], group="assembly")

    def region(c):
        x, y, z = c
        for i, (mx, my) in enumerate(S.MOTORS):
            if math.hypot(x - mx, y - my) < 17.0:
                return "motor pads"
        for i, (ax, ay) in enumerate(S.ARM_ROOT):
            if math.hypot(x - ax, y - ay) < 13.0:
                return "arm roots"
        for k in m.sock_nodes:
            if np.linalg.norm(c - S.P(k)) < 11.0:
                return "cage sockets and the wall round them"
        if x > S.XO - 3.0 and abs(y) < 8.0 or (x > S.XO and abs(y) < 8.5):
            return "boom socket and the nose wall"
        if x > S.XO and y > 6.0:
            return "plug block"
        inside = (S.AFT_BAY[0] - 2.5 < x < S.AFT_BAY[1] + 2.5 and abs(y) < S.AFT_BAY[2] + 2.5) or (S.FC_BAY[0] - 2.5 < x < S.FC_BAY[1] + 2.5 and abs(y) < S.FC_BAY[2] + 2.5)
        if not inside:
            return "arms"
        for pts, r in ((LB.FC_POSTS, 6.0), (LB.RADXA_POSTS, 5.0), (S.KEEL_BOLTS, 5.0), (LB.LID_SCREWS, 5.0)):
            if any(math.hypot(x - px, y - py) < r for px, py in pts) and z > S.FLOOR:
                return "posts and bosses"
        return "tub floor" if z < S.FLOOR + 0.1 else "tub walls"
    return m, region


def per_boss(m, nd, torque):
    """the same torque about z on each boss of a set: the nodes split by boss (their xy clusters)"""
    x = m.npos[nd]; key = np.round(x[:, :2] / 12.0).astype(int); out = []
    lab = {}
    for i, k in enumerate(map(tuple, key)):
        lab.setdefault(k, []).append(i)
    groups = list(lab.values())
    # merge clusters split by the rounding (a boss on a cell border)
    merged = []
    for g_ in groups:
        c = x[g_][:, :2].mean(0)
        for mg in merged:
            if np.linalg.norm(x[mg][:, :2].mean(0) - c) < 9.0:
                mg.extend(g_); break
        else:
            merged.append(list(g_))
    for g_ in merged:
        out.append((nd[np.array(g_)], (0, 0, 0), None, (0, 0, torque)))
    return out


# ---- the keel --------------------------------------------------------------------------------------------------------------------
def keel_model(h=1.2, log=print):
    A, Mm, rec, K = frame_cases()
    mesh = trimesh.load(os.path.join(ROOT, "parts", "scout_v5_keel", "part.stl"), force="mesh")
    m = Model("scout_v5_keel", mesh, h, log)
    m.support("default", U([cyl(x, y, -S.KEEL_T - 0.1, 0.1, 5.5, 24) for x, y in S.KEEL_BOLTS]))
    x0, x1, yi, yo = S.KX0, S.KX1, S.PACK["W"] / 2 + 0.5, S.YKW
    px0, px1 = S.PACK_X - S.PACK["L"] / 2, S.PACK_X + S.PACK["L"] / 2; pz0 = S.PACK_TOP - S.PACK["H"]
    pk = mass_of(A, Mm, ("pack",))
    R = dict(strap=m.nodes(box(S.STRAP[0] - 3.0, S.STRAP[1] + 3.0, -yo - 1, yo + 1, -8.0, -2.0), "strap notches"),
             plate=m.nodes(box(px0, px1, -yi, yi, -S.KEEL_T - 0.1, 0.1), "plate over the pack"),
             wall_p=m.nodes(box(px0, px1, yi - 0.1, yo + 0.1, pz0, S.PACK_TOP), "+y wall"), wall_m=m.nodes(box(px0, px1, -yo - 0.1, -yi + 0.1, pz0, S.PACK_TOP), "-y wall"),
             lip_f=m.nodes(box(S.PX1 - 0.1, S.PX1 + S.KEEL_W + 0.1, -yo, yo, S.KEEL_Z0, -20.0), "front lip"), lip_a=m.nodes(box(x0 - 0.1, x0 + S.KEEL_W + 0.1, -yo, yo, S.KEEL_Z0, -24.0), "aft lip"))
    m.sock_nodes = {}
    for k, pid in S.PRINTED.items():
        if pid == "scout_v5_keel":
            (nm, o, u), = S.members(k); s = K[(k, nm)]
            m.sock_nodes[k] = m.nodes(along(S.P(k), u, s["s0"], s["s0"] + s["depth"], S.BORE_R + s["wall"] + 0.3) - along(S.P(k), u, -5, 40, S.BORE_R), f"socket {k}")
    log(f"  pack {pk[0]:.0f} g at {np.round(pk[1], 1).tolist()}")

    def pack(d, g_):
        """the pack's inertia where it bears: down on the strap (the walls' notches), up on the plate, sideways on a wall, fore and aft on a lip"""
        f = pk[0] * G * g_ * np.asarray(d, float); out = []
        for comp, pos, neg in ((0, "lip_f", "lip_a"), (1, "wall_p", "wall_m"), (2, "plate", "strap")):
            if abs(f[comp]) > 1e-6:
                v = np.zeros(3); v[comp] = f[comp]; at = pk[1].copy()
                if comp == 2:
                    at = None                                                       # the strap and the foam spread it: no couple from the CG's offset in x
                out.append((R[pos if f[comp] > 0 else neg], v, at if comp != 2 else None, None))
        return out
    for nm, d, g_ in (("hover 1 g: the pack on its strap", (0, 0, -1), 1.0), ("flight 4 g: the pack on its strap", (0, 0, -1), 4.0), ("flight 2 g lateral x: the pack on a lip", (1, 0, 0), 2.0),
                      ("flight 2 g lateral y: the pack on a wall", (0, 1, 0), 2.0)):
        m.case(nm, "flight", pack(d, g_), accel=np.asarray(d, float) * g_, group="flight")
    for c in rec["cases"]:
        d = np.asarray(c["d"], float)
        m.case(c["name"], "crash" if c["g"] > 10 else "flight", socket_loads(m, K, c, "scout_v5_keel") + pack(d, c["g"]), accel=d * c["g"], group=crash_label(c))
    for sg, w in ((1, "wall_p"), (-1, "wall_m")):
        m.case(f"handling: {HD.HAND_N:.0f} N a palm on the {'+' if sg > 0 else '-'}y wall, the pack out", "crash", [(R[w], (0, -sg * HD.HAND_N, 0), None, None)], group="handling")
    m.case(f"handling: the strap pulled tight, {HD.HAND_N:.0f} N on the notches", "crash", [(R["strap"], (0, 0, -HD.HAND_N), None, None)], group="handling")
    m.case(f"handling: the pack pushed up into the tray, {HD.HAND_N:.0f} N on the plate", "crash", [(R["plate"], (0, 0, HD.HAND_N), None, None)], group="handling")

    def region(c):
        x, y, z = c
        for k in m.sock_nodes:
            if np.linalg.norm(c - S.P(k)) < 10.0:
                return "cage sockets and the wall round them"
        if z > -S.KEEL_T - 0.05:
            return "top plate and bolt holes"
        if S.STRAP[0] - 4 < x < S.STRAP[1] + 4 and z > -9.0:
            return "strap notches"
        if abs(y) > yi - 0.05:
            return "side walls"
        return "lips, land and cross bar"
    return m, region


# ---- a belly node and the head frame -------------------------------------------------------------------------------------------
def node_model(k="K0", h=0.6, log=print):
    A, Mm, rec, K = frame_cases()
    mesh = trimesh.load(os.path.join(ROOT, "parts", f"scout_v5_node_{k.lower()}", "part.stl"), force="mesh")
    m = Model(f"scout_v5_node_{k.lower()}", mesh, h, log)
    c0 = S.P(k); regs = []; socks = {}
    for nm, o, u in S.members(k):
        s = K[(k, nm)]; rg = along(c0, u, s["s0"], s["s0"] + s["depth"], S.BORE_R + s["wall"] + 0.3) - along(c0, u, -5, 60, S.BORE_R)
        regs.append(rg); socks[nm] = (m.nodes(rg, f"socket {nm}"), u, s)
    m.support("default", U(regs))
    sole = m.nodes(cyl(c0[0], c0[1], c0[2] - S.SOLE[1] - 0.1, c0[2] - S.SOLE[1] + 1.0, S.SOLE[0] + 0.5, 32), "sole")
    all_g = sum(p["mass_g"] for p in A["parts"])
    for c in rec["cases"]:
        if k not in c["touch"]:
            continue
        r = abs(c["reactions"].get(k) or 0.0); d = np.asarray(c["d"], float)
        m.case(f"{c['name']}: {r:.0f} N on the sole", "crash" if c["g"] > 10 else "flight", [(sole, -r * d, None, None)], group=crash_label(c))
    m.case(f"handling: {HD.HAND_N:.0f} N sideways on the sole", "crash", [(sole, (HD.HAND_N, 0, 0), None, None)], group="handling")

    def region(c):
        return "sole and core" if c[2] < c0[2] - 2.0 else "collars"
    return m, region


def head_model(h=0.75, log=print):
    A, Mm, rec, K = frame_cases()
    mesh = trimesh.load(os.path.join(ROOT, "parts", "scout_v5_head_frame", "part.stl"), force="mesh")
    m = Model("scout_v5_head_frame", mesh, h, log)
    x1 = S.BOOM["x1"]; bore = along((x1 + 3.0, 0, S.BOOM["z"]), (-1, 0, 0), 0.0, 3.0 + S.BOOM["depth"], S.BOOM_BORE + 3.2) - along((x1 + 10, 0, S.BOOM["z"]), (-1, 0, 0), 0.0, 60.0, S.BOOM_BORE)
    m.support("default", bore)
    T = S.servo_T()[:3, :4]; sx = S.SG["x"] + 0.3
    sad = m.nodes((box(-sx - 2.3, sx + 2.3, S.SG["y"][0] - 3.9, S.SG["y"][1], -23.6, 5.1) - box(-sx + 0.4, sx - 0.4, S.SG["y"][0] + 0.4, 40.0, S.SG["body_z"][0] + 0.4, 40.0)).transform(T), "saddle")
    mv = mass_of(A, Mm, ("camera", "servo", "horn", "cradle"))
    log(f"  the saddle carries {mv[0]:.0f} g at {np.round(mv[1], 1).tolist()}")
    for nm, d in (("nose first", (1, 0, 0)), ("tail first", (-1, 0, 0)), ("left", (0, 1, 0)), ("right", (0, -1, 0)), ("roof", (0, 0, 1)), ("belly", (0, 0, -1))):
        m.case(f"crash 35 g, {nm}: the camera, cradle and SG90 ({mv[0]:.0f} g) on the saddle", "crash", [(sad, mv[0] * G * 35.0 * np.asarray(d, float), mv[1], None)], accel=np.asarray(d, float) * 35.0, group="crash 35 g")
    m.case("flight 4 g: the head on the saddle", "flight", [(sad, (0, 0, -mv[0] * G * 4.0), mv[1], None)], accel=(0, 0, -4.0), group="flight")
    m.case(f"handling: {HD.HAND_N:.0f} N a hand on the camera, down", "crash", [(sad, (0, 0, -HD.HAND_N), mv[1], None)], group="handling")
    m.case(f"assembly: the SG90's tab screw driven, {HD.TORQUE_NM['M2']} N m", "crash", [(sad, (0, 0, 0), None, tuple(T[:3, 1] * HD.TORQUE_NM["M2"] * 1000.0))], group="assembly")

    def region(c):
        return "boom socket and block" if c[0] < x1 + 6.0 else "saddle"
    return m, region


MESH = {}                                                                          # --mesh chassis=<file>: another mesh of the part (the prototype before the strengthening)
MODELS = {"chassis": chassis_model, "keel": keel_model, "node_k0": node_model, "head_frame": head_model}


def run(names, tag, field_file=None, log=print):
    res = json.load(open(OUT)) if os.path.exists(OUT) else {}
    fields = dict(np.load(field_file, allow_pickle=True)) if field_file and os.path.exists(field_file) else {}
    for nm in names:
        m, region = MODELS[nm](log=log)
        rows, idx, field, fcase = m.solve()
        cen = m.cen[idx]; reg = np.array([region(c) for c in cen])
        ratio = np.maximum(field["flight"] / TARGET["flight"], field["crash"] / TARGET["crash"])
        per = {}
        for r in sorted(set(reg)):
            sel = reg == r; row = {}
            for cls in TARGET:
                j = int(np.argmax(np.where(sel, field[cls], -1)))
                row[cls] = dict(index=round(float(field[cls][j]), 2), target=TARGET[cls], case=m.cases[int(fcase[cls][j])]["name"] if fcase[cls][j] >= 0 else None, at=cen[j].round(1).tolist())
            row["over"] = bool(row["flight"]["index"] > TARGET["flight"] or row["crash"]["index"] > TARGET["crash"])
            per[r] = row
        groups = {}
        for r in rows:
            g_ = groups.setdefault(r["group"], dict(cls=r["cls"], index=0.0, case=None))
            if r["index"] > g_["index"]:
                g_.update(index=r["index"], case=r["case"], at=r["at"])
        grams = float((m.cells & m.rate).sum() * m.p.h ** 3 / 1000 * MAT.density)
        bal = max((c["net"] / max(c["gross"], 1e-9), c["name"]) for c in m.cases if c["group"] in ("crash 35 g", "corner hit", "landing", "flight", "motor", "prop strike"))
        log(f"  balance: the worst flight / crash case's net force is {100 * bal[0]:.1f} % of its loads ({bal[1][:50]})")
        res.setdefault(nm, {})[tag] = dict(h=m.p.h, cells=int(m.p.nel), grams_voxel=round(grams, 1), regions=per, groups=groups, cases=rows,
                                           ok=not any(v["over"] for v in per.values()))
        log(f"{nm} [{tag}]: " + ("every region within its target" if res[nm][tag]["ok"] else "OVER: " + ", ".join(k for k, v in per.items() if v["over"])))
        for r, v in per.items():
            log(f"   {r:38} flight {v['flight']['index']:.2f} / 0.5 ({(v['flight']['case'] or '')[:46]}) | crash {v['crash']['index']:.2f} / 0.7 ({(v['crash']['case'] or '')[:60]}) at {v['crash']['at']}")
        if field_file:
            fields[f"{nm}_cen"] = cen.astype(np.float32); fields[f"{nm}_ratio"] = ratio.astype(np.float32)
    res["note"] = __doc__.strip().split("\n")[0]; res["material"] = dict(name=MAT.name, Xt=MAT.Xt, Zt=MAT.Zt, S=MAT.S, knockdown=TM.KNOCKDOWN, safety={k: TM.SAFETY[k] for k in TARGET}, targets=TARGET)
    json.dump(res, open(OUT, "w"), indent=1)
    if field_file:
        np.savez_compressed(field_file, **fields)
    return res


def picture(before, after, out):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fb, fa = dict(np.load(before)), dict(np.load(after)); res = json.load(open(OUT))
    names = [n for n in MODELS if f"{n}_cen" in fa]
    fig, axs = plt.subplots(2, len(names), figsize=(5.2 * len(names), 9.6), dpi=110, squeeze=False)
    for j, nm in enumerate(names):
        for i, (f, tag) in enumerate(((fb, "before"), (fa, "after"))):
            ax = axs[i][j]
            if f"{nm}_cen" not in f:
                ax.axis("off"); continue
            c, r = f[f"{nm}_cen"], f[f"{nm}_ratio"]; o = np.argsort(r)
            a, b = (0, 1) if nm in ("chassis",) else (0, 2)
            sc = ax.scatter(c[o, a], c[o, b], c=np.clip(r[o], 0, 1.5), s=3 if nm == "chassis" else 5, cmap="turbo", vmin=0, vmax=1.5, marker="s", linewidths=0)
            ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
            R = res[nm][tag]["regions"]; w = max(R.items(), key=lambda kv: max(kv[1]["flight"]["index"] / 0.5, kv[1]["crash"]["index"] / 0.7))
            cl = "crash" if w[1]["crash"]["index"] / 0.7 >= w[1]["flight"]["index"] / 0.5 else "flight"
            ax.set_title(f"{nm} {tag} ({res[nm][tag]['grams_voxel']:.1f} g): worst {w[1][cl]['index']:.2f} of {TARGET[cl]} ({cl})\n{w[0]}: {(w[1][cl]['case'] or '')[:54]}", fontsize=8)
            k = int(np.argmax(r)); ax.plot(c[k, a], c[k, b], "o", mfc="none", mec="k", ms=12)
    fig.colorbar(sc, ax=axs, shrink=0.6, label="index / target (1.0 = at its target: 0.5 flight, 0.7 crash); worst case per cell, seen from above (chassis) or the side")
    fig.suptitle("Scout v5 stress test: drawn parts, voxel FE, PCTG at its lower bound (Xt 40, across layers 20 MPa), before and after strengthening", fontsize=11)
    fig.savefig(out, bbox_inches="tight"); print("wrote", out)


if __name__ == "__main__":
    a = sys.argv[1:]
    if "--picture" in a:
        i = a.index("--picture"); picture(a[i + 1], a[i + 2], a[i + 3]); sys.exit(0)
    tag = a[a.index("--tag") + 1] if "--tag" in a else "after"
    ff = a[a.index("--field") + 1] if "--field" in a else None
    if "--mesh" in a:
        k_, v_ = a[a.index("--mesh") + 1].split("="); MESH[k_] = v_
    names = [x for x in a if x in MODELS] or list(MODELS)
    run(names, tag, ff)
