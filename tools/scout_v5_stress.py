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
  supports  the faces a part bolts to: the keel on its four bolt holes, a node on its rods' bores, the head frame on the boom's bore. The
            chassis carries the pack and keel on its four keel bosses (the keel's plate a stand-in under the floor) and is a free body in
            every flight and crash case; a hand's push on a pad is held at the bosses' insert bores.
  second pass (1 Dec, parts/scout_v5_chassis and _head_frame over target after the first): what was wrong in the cases, and is corrected here
            - one motor's thrust (the 1.56 at the arm roots): the 1.5 factor and the fatigue factor 4.0 were right; the free body was not in
              balance. The chassis' own mass had no inertia and the cage's share was a bare force through the origin, so 19 % of the force and
              about 70 % of the moment about the CG (1.0-1.6 N m of 1.8) were reacted at the one held patch under the keel's plate, through
              the keel bosses. Now every mass has the rigid body's acceleration where it sits and the cage's reaction comes from the frame
              model itself (its rods' end forces on the 16 printed sockets); the held patch carries nothing, and run() fails a free-body
              case that leaves more than 3 % of its force or moment there.
            - the lateral flight cases had nothing against their 2 g but the held patch: the props now push sideways too, trimmed about the CG.
            - a hand's 50 N on a pad hung on that same one patch, across a 2.8 plate: now held at the four bosses' insert bores.
            - the crash cases took each rod's end moment from the rod's i end whichever end the socket is on, and no side force: now the
              rod's own end, with its side force, and the frame model's lumped mass at each printed socket (the sockets' forces
              outweighed the core's inertia by 94 g x 35 g).
            - cells were left out round every support in every case (the motor pads' cores were never rated): now each case's own. The cells
              on the stand-in's four bolt columns are left out like those on any load point (rated, 8 of them at the front columns' edges
              on the floor's underside read 0.77 of 0.5 on the second-pass chassis: a bonded column's edge).
            - every part was rated with its layers along z; the head frame prints on its -y face (Model(layers=1)): a hand on the camera
              read 1.66 of 0.7 with the wrong layers, 2.14 with its own.
            No case, target or material bound was loosened or dropped. On the 1 Dec prototypes the corrected cases read 1.43 of 0.5 (one
            motor, 464 cells over) and 1.16 of 0.7 (a hand on a pad) on the chassis, 2.14 and 1.01 (belly crash) on the head frame.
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
    def __init__(self, name, mesh, h, log=print, layers=2):
        self.name, self.log = name, log
        self.layers = layers                                                        # the grid axis the layers stack along: the part's own print orientation (2: as it sits on the drone, z up)
        m = man(mesh); far = box(900, 901, 900, 901, 900, 901)
        self.p = Part(name, h, m, far, m, build="+z", material="PCTG", log=lambda s_: None)
        self.cells = self.p.solid.copy(); self.cen = self.p.cell_centres(); self.cases = []; self.rate = np.ones(self.p.nel, bool); self.hold = np.zeros(3); self.iface = np.zeros(0, int)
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

    def body(self, fun):
        """the part's own inertia as nodal forces: fun(cell centres) -> g vectors (n x 3), on the rated cells only (a stand-in weighs nothing)"""
        idx = np.where(self.cells & self.rate)[0]; f = MAT.density * 1e-6 * self.p.h ** 3 * 9.81 * fun(self.cen[idx]) / 8.0
        nx, ny, nz = self.p.shape; i, j, k = np.unravel_index(idx, (nx, ny, nz)); F = np.zeros(self.p.ndof)
        for di, dj, dk in LOCAL:
            nd = ((i + di) * (ny + 1) + (j + dj)) * (nz + 1) + (k + dk)
            for a in range(3):
                np.add.at(F, 3 * nd + a, f[:, a])
        return F

    def case(self, name, cls, loads, support="default", accel=None, group=None, body=None):
        """loads: [(nodes, force, at, moment)]; accel: g vector on the part's own material; body: its inertia as nodal forces (Model.body)"""
        F = np.zeros(self.p.ndof); alln = []
        for nd, force, at, mom in loads:
            self.wrench(F, nd, force, at, mom); alln.append(nd)
        if accel is not None:
            body = self.body(lambda c: np.tile(np.asarray(accel, float), (len(c), 1)))
        if body is not None:
            F += body
        # what the held faces must react: zero for a free body in balance (a flight or crash case), the hand's own force in a handling case
        f3 = F.reshape(-1, 3); net = f3.sum(0); mom = np.cross(self.npos - self.hold, f3).sum(0)
        gm = float((np.abs(f3).sum(1) * np.linalg.norm(self.npos - self.hold, axis=1)).sum())
        self.cases.append(dict(name=name, cls=cls, F=F, support=support, net=float(np.linalg.norm(net)), gross=float(np.abs(F).sum()), net_m=float(np.linalg.norm(mom)), gross_m=gm, accel=None,
                               nodes=np.unique(np.concatenate(alln)) if alln else np.zeros(0, int), group=group or cls))

    def solve(self):
        p = self.p; t0 = time.time(); C = TM.stiffness(MAT, self.layers); ax = self.layers; sh = [k for k, ij in TM.VOIGT_PAIRS.items() if ax in ij]
        sol = Solver(p.shape, p.h, C, p.supports, active=self.cells, backend="auto", log=lambda s_: self.log("  " + s_))
        g = sol.grid; A = self.cells
        F = np.zeros((p.ndof, len(self.cases)))
        for q, c in enumerate(self.cases):
            F[:, q] = c["F"]
        Uu = sol.solve(np.where(A, 1.0, 1e-9), F, [c["support"] for c in self.cases], keys=[c["name"] for c in self.cases])
        edof = g.edof(); enodes = edof[:, ::3] // 3
        fixed = {k: np.asarray(fx).reshape(p.nn, -1).any(1) for k, fx in p.supports.items()}   # per case: its own held nodes (until the second pass every support's, in every case: the motor pads' cores, held only for the keel bosses' assembly cases, were never rated)
        Bs = gauss_B(p.h); CB = [C @ B for B in Bs]
        Mv = np.array([[1, -.5, -.5, 0, 0, 0], [-.5, 1, -.5, 0, 0, 0], [-.5, -.5, 1, 0, 0, 0], [0, 0, 0, 3, 0, 0], [0, 0, 0, 0, 3, 0], [0, 0, 0, 0, 0, 3.]])
        idx_all = np.where(A)[0]; rows = []; field = {k: np.zeros(len(idx_all)) for k in TARGET}; fcase = {k: np.full(len(idx_all), -1) for k in TARGET}
        centre = np.zeros(len(self.cases))
        for q, c in enumerate(self.cases):
            hot = fixed[c["support"]].copy(); hot[c["nodes"]] = True; hot[self.iface] = True
            keep = ~hot[enodes[idx_all]].any(1) & self.rate[idx_all]
            Axy, Az, As = TM.allowables(MAT, c["cls"])
            ue = Uu[:, q][edof[idx_all]]; best = np.zeros(len(idx_all))
            for k, cb in enumerate(CB):
                sg = ue @ cb.T
                vm = np.sqrt(np.maximum(np.einsum("ei,ij,ej->e", sg, Mv, sg), 0.0))
                f2 = np.sqrt((np.maximum(sg[:, ax], 0.0) / Az) ** 2 + (sg[:, sh[0]] ** 2 + sg[:, sh[1]] ** 2) / As ** 2)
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


def rod_end(k, nm, mem):
    """a rod's action on node k: (axial N, side force vector, end moment vector) at ITS end of the rod (i or j: 'i-j' is the rod's name)"""
    e = "i" if nm.split("-")[0] == k else "j"
    return mem["N"], np.asarray(mem[f"Vv_{e}"], float), np.asarray(mem[f"Mv_{e}"], float)


def socket_loads(mdl, K, rec_case, part_id):
    """the rods' forces and end moments of one frame-model case on the sockets printed into this part"""
    out = []
    for k, pid in S.PRINTED.items():
        if pid != part_id:
            continue
        (nm, o, u), = S.members(k); s = K[(k, nm)]; N_, V_, M_ = rod_end(k, nm, rec_case["members"][nm])
        nd = mdl.sock_nodes[k]
        out.append((nd, N_ * u + V_, S.P(k), M_))                                # the frame model's node is the socket's point: force and moment there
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
    m.support("default", box(-22.0, -8.0, -6.0, 6.0, -4.3, -1.3)); m.hold = np.array([-15.0, 0.0, -2.8])
    # a hand's push on a pad is held where the chassis is bolted (CLAUDE.md: "supports are the faces it bolts to"): the four keel bosses' bores
    # round their M3 inserts, which the keel's screws pull on (the keel a stiff tray). Until 1 Dec (second pass) these cases hung on the one
    # patch at the slab's middle too, the hand's whole 50 N and its 5.8 N m crossing a 2.8 plate to it
    m.support("bolts", U([cyl(x, y, 0.0, 5.7, 3.6, 24) for x, y in S.KEEL_BOLTS]))
    Pn = m.nodes(slab, "the keel's plate (stand-in)")
    m.iface = m.nodes(cols, "the keel bolts' columns (stand-in)")                  # where the stand-in's reaction enters the floor: a bonded column's edge on the floor's underside is a load point like any other (the engine's rule: cells touching one are not rated)
    keel_side = [mass_of(A, Mm, (nm_,)) for nm_ in ("pack", "keel", "flow")]
    m.support("pads", U([cyl(mx, my, 0.0, S.PAD_T, 9.0, 32) for mx, my in S.MOTORS]))
    m.support("rim", S.poly_z(S.tub_outline(S.WALL + 3.0), S.WALL_Z - 1.5, S.WALL_Z + 0.5) - S.poly_z(S.tub_outline(-1.0), 0.0, 40.0))
    pad = [m.nodes(cyl(mx, my, S.PAD_T - 2.0, S.PAD_T + 1, 11.0, 32) - cyl(mx, my, -1, 20, 4.0, 16), f"pad {i}") for i, (mx, my) in enumerate(S.MOTORS)]
    fc = m.nodes(U([cyl(x, y, LB.FC_POST_Z - 2.5, LB.FC_POST_Z + 1, 3.7, 16) for x, y in LB.FC_POSTS]), "FC posts")
    rx = m.nodes(U([cyl(x, y, LB.RADXA_POST_Z - 2.5, LB.RADXA_POST_Z + 1, 3.8, 16) for x, y in LB.RADXA_POSTS]), "Radxa posts")
    kb = m.nodes(U([cyl(x, y, 0.0, S.KEEL_BORE, 3.6, 16) for x, y in S.KEEL_BOLTS]), "keel bosses")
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
    carried = [("motor %d" % (i + 1), pad[i], S.mass_cg([p for p in A["parts"] if p["id"][9:] in (f"motor_{i + 1}", f"blades_{i + 1}")], Mm, extras=False)) for i in range(4)]   # a motor and its blades: not the drone's extras (2 Dec: mass_cg added the extras to each, 57 g a motor, and the balance check failed at 4.0 %)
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
                (nm, o, u), = S.members(k); N_, V_, M_ = rod_end(k, nm, rc["members"][nm])
                out.append((Pn, N_ * u + V_, S.P(k), M_))
        return out

    def lumped(d, g_):
        """the frame model's own lumped mass at each printed socket's point (half its rod and a node's 5 g: tools/scout_cage_loads.py build), whose
        inertia reaches the part with the rod's end forces: without it the sockets' forces outweigh the core's inertia by 80 g x 35 g"""
        import scout_cage_loads as sl
        out = []
        for k, pid in S.PRINTED.items():
            (nm, o, u), = S.members(k); g = sl.NODE_G + sl.ROD_G_MM * float(np.linalg.norm(S.P(o) - S.P(k))) / 2
            out.append((m.sock_nodes[k] if pid == "scout_v5_chassis" else Pn, g * G * g_ * np.asarray(d, float), S.P(k), None))
        return out
    # one motor's load is balanced by the whole drone's inertia (inertia relief): every mass gets the rigid body's acceleration where it sits.
    # Until 1 Dec (second pass) this left most of the load on the held patch under the keel's plate: the chassis' own 112 g had no inertia (a
    # sixth of the thrust), and the cage's share came as a bare force through the origin although the cage holds most of the drone's
    # rotary inertia, so about 70 % of one motor's moment about the CG (1.0-1.6 N m) was reacted at that one patch, through the four keel
    # bosses. Now: each carried mass at its CG on its own seat, the chassis' material cell by cell, the pack and keel on the keel's plate, and
    # the cage through the frame model itself (tools/scout_cage_loads.py's frame, the core held): each node's and rod's inertia at its node,
    # the rods' end forces and moments on the 16 printed sockets as that frame shares them (6 in the chassis, 10 in the keel); no guessed
    # split. The held patch then carries nothing (the balance check in run() fails the test if it does).
    import scout_cage as sc, scout_cage_loads as sl
    core = S.mass_cg(A["parts"], Mm, skip=("cage_rods", "node_"))
    fr, lump, pid, keys = sl.build(sc.NODES, sc.RODS, sc.TIES, core); ic = fr.node(core[1], tol=1e-6)
    led_g = sum(p_["mass_g"] for p_ in A["parts"] if p_["id"][9:].startswith(("led_carrier", "led_strip", "led_lead")))
    cg_ = {k: lump[pid[k]] - (sl.NODE_G if k in S.PRINTED else 0.0) + led_g / 4.0 * sum(k in t_[1:] for t_ in S.LED_POSTS) for k in keys}   # g at each cage node: its own 5 and half of each rod; a printed socket's point: half its rod; the lights on their posts' nodes
    cpos = {k: np.asarray(fr.pts[pid[k]], float) for k in keys}
    log(f"  the cage as the frame model lumps it: {sum(cg_.values()):.0f} g (the parts weigh {cage_g:.0f} g)")
    own = np.where(m.cells & m.rate)[0]; own_g = MAT.density * 1e-3 * m.p.h ** 3
    pm = np.array([c[0] for _, _, c in carried] + [c[0] for c in keel_side] + [cg_[k] for k in keys] + [own_g] * len(own))
    px = np.vstack([np.array([c[1] for _, _, c in carried]), np.array([c[1] for c in keel_side]), np.array([cpos[k] for k in keys]), m.cen[own]])
    mt = float(pm.sum()); cgt = (pm[:, None] * px).sum(0) / mt; rr = px - cgt
    Ic = (pm * (rr ** 2).sum(1)).sum() * np.eye(3) - (pm[:, None, None] * rr[:, :, None] * rr[:, None, :]).sum(0)
    log(f"  free body: {mt:.0f} g at {np.round(cgt, 1).tolist()}, inertia about x, y, z {np.round(np.diag(Ic) / 1e5, 1).tolist()} kg cm2 (the cage {sum(cg_[k] * ((cpos[k] - cgt) @ (cpos[k] - cgt)) for k in keys) / np.trace(Ic) * 200:.0f} % of it)")
    r1, r2 = cpos["BT0"] - core[1], cpos["SA1"] - core[1]; e1 = np.cross(r1, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(r1, e1); e2 /= np.linalg.norm(e2); e3 = np.cross(r1, r2); e3 /= np.linalg.norm(e3)
    hold = [(ic, np.array([1.0, 0, 0])), (ic, np.array([0, 1.0, 0])), (ic, np.array([0, 0, 1.0])), (pid["BT0"], e1), (pid["BT0"], e2), (pid["SA1"], e3)]   # the core held as a rigid body (the printed sockets ride on it)

    def relief(force, at, moment):
        force = np.asarray(force, float); Mc = np.asarray(moment, float) + np.cross(np.asarray(at, float) - cgt, force)
        a = force / (mt * G); al = np.linalg.solve(Ic, Mc) / G                      # in g and g / mm
        acc = lambda x: -(a + np.cross(al, np.atleast_2d(x) - cgt))
        out = [(nd, c[0] * G * acc(c[1])[0], c[1], None) for _, nd, c in carried] + [(Pn, c[0] * G * acc(c[1])[0], c[1], None) for c in keel_side]
        Ff = np.zeros((len(fr.pts), 3))
        for k in keys:
            if k in S.PRINTED:                                                      # half a rod's inertia straight onto its socket
                out.append((m.sock_nodes[k] if S.PRINTED[k] == "scout_v5_chassis" else Pn, cg_[k] * G * acc(cpos[k])[0], cpos[k], None))
            else:
                Ff[pid[k]] = cg_[k] * G * acc(cpos[k])[0]
        mem = {mb["name"]: r_ for mb, r_ in zip(fr.members, fr.solve(Ff, hold)[1]) if mb["kind"] != "stiff"}
        for k, pid_ in S.PRINTED.items():
            (nm, o, u), = S.members(k); N_, V_, M_ = rod_end(k, nm, mem[nm])
            out.append((m.sock_nodes[k] if pid_ == "scout_v5_chassis" else Pn, N_ * u + V_, S.P(k), M_))
        return out, m.body(acc)

    # flight: the props' forces on the four pads against every mass's inertia (the same free body): the thrust for az g, shared so that it
    # has no moment about the CG (the controller's trim; the CG sits 1.5 behind the thrust centre), and a lateral case's force at the prop
    # plane too (a quad pushes sideways only with its props). Until 1 Dec (second pass) a lateral case's 2 g (14.9 N) had nothing against
    # it but the held patch.
    def flight(name, az, lat=(0, 0)):
        d = np.array([lat[0], lat[1], -az], float); W = mt * G
        px_ = np.array([(mx, my, S.Z_PROP) for mx, my in S.MOTORS]) - cgt; fl_ = -W * np.array([d[0], d[1], 0.0]) / 4.0
        Ml = np.cross(px_, np.tile(fl_, (4, 1))).sum(0)                              # the lateral forces' moment about the CG; the thrusts cancel its x and y
        Tz = np.linalg.lstsq(np.array([[1.0] * 4, list(px_[:, 1]), list(-px_[:, 0])]), np.array([W * az, -Ml[0], -Ml[1]]), rcond=None)[0]
        fp = [fl_ + np.array([0, 0, t]) for t in Tz]
        rl, bd = relief(sum(fp), cgt, np.cross(px_, np.array(fp)).sum(0))
        m.case(name, "flight", [(pad[i], fp[i], px_[i] + cgt, None) for i in range(4)] + rl, group="flight", body=bd)
    flight("hover 1 g", 1.0); flight("flight 4 g on the thrust axis", 4.0); flight("flight 1 g + 2 g lateral x", 1.0, (2, 0)); flight("flight 1 g + 2 g lateral y", 1.0, (0, 2))
    T = T_MAX * DYN
    for i, (mx, my) in enumerate(S.MOTORS):
        at = (mx, my, S.Z_PROP); u = np.array([mx, my, 0.0]) / math.hypot(mx, my); v = np.cross([0, 0, 1.0], u)
        for qs, lab, e in ((1, "across", v), (-1, "along", u)):
            rl, bd = relief(np.array([0, 0, T]) + F_IMB * e, at, (0, 0, qs * Q_PEAK))
            m.case(f"motor {i + 1}: thrust {T:.1f} N + torque {qs * Q_PEAK / 1000:+.2f} N m + imbalance {F_IMB:.0f} N {lab} the arm", "flight",
                   [(pad[i], np.array([0, 0, T]) + F_IMB * e, at, (0, 0, qs * Q_PEAK))] + rl, group="motor", body=bd)
            rl, bd = relief(np.array([0, 0, T_MAX]) + qs * F_STRIKE * v, at, (0, 0, -qs * Q_STRIKE))
            m.case(f"motor {i + 1}: prop strike {qs * Q_STRIKE / 1000:+.1f} N m + {F_STRIKE:.0f} N blow + thrust", "crash",
                   [(pad[i], np.array([0, 0, T_MAX]) + qs * F_STRIKE * v, at, (0, 0, -qs * Q_STRIKE))] + rl, group="prop strike", body=bd)
        for sg in (1, -1):
            m.case(f"handling: {HD.HAND_N:.0f} N {'up' if sg > 0 else 'down'} on motor pad {i + 1}", "crash", [(pad[i], (0, 0, sg * HD.HAND_N), (mx, my, S.PAD_T), None)], support="bolts", group="handling")
    for c in rec["cases"]:
        d = np.asarray(c["d"], float)
        m.case(c["name"], "crash" if c["g"] > 10 else "flight", socket_loads(m, K, c, "scout_v5_chassis") + keel_sockets(c) + lumped(d, c["g"]) + inertia(d, c["g"]), accel=d * c["g"], group=crash_label(c))
    # assembly (topo/handling.py): the iron's push on each kind of insert boss, the driver's torque on each kind of screw boss
    one = lambda nd, f, mz: [(nd, f, None, (0, 0, mz))]
    for lab, nd, th, sup in (("FC posts' M3", fc, "M3", "default"), ("Radxa posts' M2.5", rx, "M2.5", "default"), ("keel bosses' M3", kb, "M3", "pads")):
        up = lab.startswith("keel")                                                 # the keel bosses' inserts go in from below (blind bores, second pass): the chassis turned over on the bench, on its walls' tops
        m.case(f"assembly: inserts set, {HD.INSTALL_N:.0f} N on each of the {lab}" + (", from below" if up else ""), "crash", [(nd, (0, 0, (4 if up else -4) * HD.INSTALL_N), None, None)], support="rim" if up else sup, group="assembly")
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
    mesh = trimesh.load(MESH.get("head_frame") or os.path.join(ROOT, "parts", "scout_v5_head_frame", "part.stl"), force="mesh")
    # the head frame prints on its -y face (parts/scout_v5_head_frame/make.py): its layers stack along y. Until 1 Dec (second pass) every model
    # here was rated with its layers along z, so a hand's push down on the camera read as tension across this part's layers (20 MPa class, half
    # the in-layer strength) where it is bending within them
    m = Model("scout_v5_head_frame", mesh, h, log, layers=1)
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
    # the four stays (2 Dec, tools/scout_v5_head_mount.py): each case again with the stays' own end forces on their sockets, the boom's bore holding the rest
    import scout_v5_head_mount as HM
    HM.tie_loads(); K_ = S.sockets(json.load(open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")))["node_loads"])
    skt = {}
    for k_, pid_ in S.HEAD_PRINTED.items():
        if pid_ != "scout_v5_head_frame":
            continue
        (nm_, o_, u_), = S.members(k_); s_ = K_[(k_, nm_)]
        skt[nm_] = (m.nodes(along(S.P(k_), u_, s_["s0"], s_["s0"] + s_["depth"], S.BORE_R + s_["wall"] + 0.3) - along(S.P(k_), u_, -5, 40, S.BORE_R), f"stay socket {k_}"), S.P(k_))
    dirs = {tuple(np.round(d, 2).tolist()): d for d in HM.cl.crash_dirs()}
    for cname, fs in HM.tie_loads.cases.items():
        ld = [(skt[r_][0], np.asarray(f_[0]), skt[r_][1], tuple(f_[1])) for r_, f_ in fs.items()]
        if cname.startswith("crash"):
            d = np.asarray(eval(cname.split("g ", 1)[1]), float)
            m.case(f"stays on, {cname}: the head ({mv[0]:.0f} g) on the saddle", "crash", [(sad, mv[0] * G * 35.0 * d, mv[1], None)] + ld, accel=d * 35.0, group="crash 35 g")
        elif cname.startswith("flight"):
            m.case(f"stays on, {cname}: the head on the saddle", "flight", [(sad, (0, 0, -mv[0] * G * 4.0), mv[1], None)] + ld, accel=(0, 0, -4.0), group="flight")
        else:
            dd = {"down": (0, 0, -1), "up": (0, 0, 1), "left": (0, 1, 0), "right": (0, -1, 0), "back": (-1, 0, 0)}[cname.split(" on the")[0].split()[-1]]
            m.case(f"stays on, handling: {cname}", "crash", [(sad, np.asarray(dd, float) * HD.HAND_N, mv[1], None)] + ld, group="handling")

    def region(c):
        return "boom socket and block" if c[0] < x1 + 6.0 else "saddle"
    return m, region


FREE = {"chassis": ("crash 35 g", "corner hit", "landing", "flight", "motor", "prop strike")}   # the groups that are free bodies in balance (the keel, a node and the head frame are held at the faces they bolt or bond to)
BALANCE = 0.03                                                                     # the most of a free body's force or moment its held patch may carry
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
        free = [c for c in m.cases if c["group"] in FREE.get(nm, ())]
        if free:                                                                    # a free body's loads balance: what is left is reacted at the held patch, a load path the drone does not have
            bf = max((c["net"] / max(c["gross"], 1e-9), c["name"]) for c in free); bm = max((c["net_m"] / max(c["gross_m"], 1e-9), c["name"]) for c in free)
            log(f"  balance: the free-body cases leave at most {100 * bf[0]:.1f} % of their force ({bf[1][:40]}) and {100 * bm[0]:.1f} % of their moment ({bm[1][:40]}) on the held patch")
            if bf[0] > BALANCE or bm[0] > BALANCE:
                raise RuntimeError(f"{nm}: a free-body case is out of balance (force {100 * bf[0]:.1f} %, {bf[1]}; moment {100 * bm[0]:.1f} %, {bm[1]}): the held patch would carry it; limit {100 * BALANCE:.0f} %")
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
