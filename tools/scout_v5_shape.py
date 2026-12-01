"""Scout v5, the CONCEPT layout (1 Dec, Spark: "Pretty similar to the Overseer but now we have one camera ... we just put it on the
front and I want it on the servo ... some yaw up and down ... make it wrap around all the electronics and make it structurally and as
light as possible"; "for now let's just go non-topology generated ... do a layout first the structural layout of the cage"; on the
battery: "We can just make it a plug and we'll just have a little holder there that will hold"). The probe, the latch and the swap
funnel are gone. Nothing here is generated: every printed part is a drawn make.py (PROTOTYPE); this tool lays out where everything
sits, the cage's rods and nodes with a hand calculation each, and writes the concept envelopes the drawn parts replace.
Drone frame: x nose, y left, z up; z 0 = the chassis floor's underside (the face it prints on).

Taken from the Overseer (systems/overseer.assembly.json, parts/overseer_*):
  a closed box round the electronics (its two plates and arm roots: here a printed tub and a lid), the FC in the middle on its own
  posts, a base under it that the battery hangs from on 4 M3 into heat-set inserts (overseer_base / overseer_battery_tray: here
  the keel, a tray with a strap, no latch), a thin cover (overseer_top_cover), a carbon cage on printed socket nodes with the sensor
  at the nose, nothing in its view (the L2 / cameras); and its arm breakage (parts/overseer_arm_rear/feedback.md, 9 Nov: "the motor
  snapped off along with the place it mounted to"; "The ENTIRE motor mount must be solid"): a solid round motor pad, no lone bosses.
Body   chassis: a T-shaped tub (floor 2.0, walls 2.4 to z 15.2) with the four arms and motor pads in one flat print, the arms' and
       the forks' bending in its layers. FC bay x -19.5..25 (|y| 20): the FC MicoAir743 AIO on 4 M3 posts. Aft bay x -72.5..-19.5
       (|y| 33.5): the UBEC across the floor behind the FC, the Radxa Zero 3W across on 4 M2.5 posts with the XR2 flat on the floor
       under it. Lid: a 2.0 plate on the walls' top (z 17.2: 9 under the prop plane, 5 under the swept band).
       Arms from the tub's corners to solid O30 x 7 pads at (+-74.3, +-74.3): M2 x 10 up through the pad, 3 into the 2004's base.
       Hand calc (PCTG in-layer 45 MPa, topo/material.py; fatigue knock-down 0.25 for the motor's running loads):
         handling 50 N on a front pad, 60 from the root: 3000 N mm on 16 x 8 (Z 171 mm3) = 17.6 MPa: margin 2.6
         full thrust 7 N + 35 g x 21 g motor and prop 7.2 N, 60 arm: 852 N mm = 5.0 MPa against 0.25 x 45 = 11.3: margin 2.3
         pad: 4 x M2 on the 12 x 12 pattern, 6.5 from each hole to the pad's edge (3.2 d), solid 7.0 under the motor's whole base
Keel   under the floor on 4 M3 x 8 into inserts: the 4S 1500 pack (70 x 33 x 32, 165 g) between two side walls, up from below, one
       hook-and-loop strap round it; ahead of it the flow sensor MTF-02P under a land between the walls, looking down, nothing below it;
       four TPU 95A feet at its corners (the front pair ahead of the CG); the two nose fork sockets at its front bottom corners.
Plug   the drone's XT60W-M in a pocket block on the chassis' nose wall (slide fit, epoxied as latch v7's collar: 57 N pull on 2 x 17 x
       8.1 mm2 of glue = 0.2 MPa), the pack's lead comes up from the pack's front end to it; the wall behind it takes the push.
Head   the compact head of 29 Nov (41 wide: the SG90 behind the camera, direct drive, hard stops) on a 6 / 4 carbon tube out of the
       chassis' nose wall: the Arducam 12MP USB in its case, tilt axis along y at (114, 0, -8), pitch -20..+45 deg (Spark: "some"
       tilt; parked level). The lens is 6 inside the cage's nose flat at level and the whole nod stays 3 inside the cage.
       Boom hand calc: 35 g x 70 g = 24 N, 55 from the chassis socket's mouth to the head's CG: 1320 N mm; tube 6 / 4, I 51 mm4: 78 MPa
       (carbon 1.8 GPa flexural: margin 23); tip 0.2 mm; 70 g on 3 E I / L^3 = 110 N/mm: 200 Hz (sensor mounts >= 100); its sockets 15 deep.
Cage   kept (Spark 1 Dec: "the structural layout of the cage"). The v4 half cage on the same discs, 3.0 carbon rods only, every rod
       12 from the swept discs (r 64.7 + 4, prop plane +-4): the octagon ring at z ZR (flats at 155, open at the nose and tail
       flats), a flat roof in its plane (spine, hoop, nose and tail triangles), side fans and a tail V down to bottom nodes at z -6
       (under the CG) held by forks to sockets in the chassis' walls at z 5 (v4's bolt forks, 14 Nov), the nose V down to NB at z -44 held by
       two forks from the keel's front corners: NB is under the camera's view at every nod, and a nose-down landing meets it first.
       The roof's middle node RM stands on a mast of four rods from outriggers on the FC bay's walls (v4 had the probe's turret there).
       The frame model (tools/scout_cage_loads.py: 35 g crash in 14 directions, landing and rough landing 6 g; the core one rigid
       body at its CG) gives every rod its force, end moment and Euler ratio and every socket its depth and wall
       (parts/scout_v4_node_lib.py's G/flex and collar rules, by hand): systems/scout_v5.cage_loads.json, systems/scout_v5.appendix.html.
Writes parts/scout_v5_<part>/part.stl (never a folder that has a make.py: a drawn part's mesh is its own), systems/scout_v5.assembly.json,
systems/scout_v5.cage_loads.json, systems/scout_v5.appendix.html. Run: python tools/scout_v5_shape.py
"""
import json, math, os, re, sys
import numpy as np, trimesh
import manifold3d as mf

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools")); sys.path.insert(0, ROOT)
from topo import fit as FIT                                                       # noqa: E402

PCTG = 1.23e-3                                    # g / mm3 (topo/material.py)
# ---- props, motors (systems/dimensions.md A) -------------------------------------------------------------------------------
PROP_D, HUB = 129.4, 74.3
PROP_R = PROP_D / 2
MOTORS = [(HUB, -HUB), (-HUB, HUB), (HUB, HUB), (-HUB, -HUB)]                       # PX4 quad X, as v4
PAD_T, PAD_R = 7.0, 15.0                           # the solid motor pad: O30 x 7 (M2 x 10: 3 into the 2004's base)
MOTOR_H = 19.2                                     # ECO II 2004: pad top to the prop plane (listing, E)
Z_PROP = PAD_T + MOTOR_H                           # 26.2
R_KEEP, Z_SWEEP, KEEP = PROP_R + 4.0, 4.0, 12.0    # the cage rule's disc, every rod 12 from it (as v3 / v4)
BED = 89.3                                         # the A1 mini's 180 less 1.4: the chassis inside |x|, |y| <= 89.3
# ---- body --------------------------------------------------------------------------------------------------------------------
FLOOR, WALL, WALL_Z, LID_T = 2.0, 2.4, 15.2, 2.0
FC_BAY = (-19.5, 25.0, 20.0)                       # inside: x0, x1, |y|
AFT_BAY = (-72.5, -19.5, 33.5)
ARM = dict(w=16.0, h=8.0)                          # the arm's section at its root (to 14 x 7 at the pad)
ARM_ROOT = [(FC_BAY[1] + WALL - 6.0, -(FC_BAY[2] + WALL - 2.0)), (AFT_BAY[0] + 9.0, AFT_BAY[2] + WALL - 2.0),
            (FC_BAY[1] + WALL - 6.0, FC_BAY[2] + WALL - 2.0), (AFT_BAY[0] + 9.0, -(AFT_BAY[2] + WALL - 2.0))]   # per motor, inside the wall
KEEL_BOLTS = [(22.0, 12.0), (22.0, -12.0), (-52.0, 12.0), (-52.0, -12.0)]            # 4 x M3 x 8 up into inserts in O7 floor bosses
# ---- battery, keel -----------------------------------------------------------------------------------------------------------
PACK = dict(L=70.0, W=33.0, H=32.0, m=165.0, m_plug=10.0)                          # dimensions.md A (P); parts/latch7 geom
PACK_X = -46.0                                     # the pack's centre: set by the balance (printed below)
KEEL_T, FOAM, KEEL_W = 2.4, 2.0, 2.4
PACK_TOP = -KEEL_T - FOAM
RAIL_Z = -38.5                                     # the nose forks' sockets: the keel's bottom corners
NB_Z = -44.0                                       # the nose node: under the camera's view and the head's nod, the forks sloping 2 deg down to it
KEEL_Z0 = RAIL_Z - 4.2
FOOT_T = 9.0                                       # TPU feet: their soles 1.6 under NB's collar
XT60 = dict(W=15.5, D=8.1, body=17.0, tabs=3.5)    # Amass XT60W-M (parts/latch7/make.py XT60W, E)
PLUG_Y, PLUG_Z = 16.5, 7.6                         # the plug's axis along x on the nose wall
# ---- head ----------------------------------------------------------------------------------------------------------------------
AXIS = np.array([114.0, 0.0, -8.0])                # the tilt axis (along y)
NOD = (-20.0, 45.0)                                # deg, + up; parked 0
HFOV, VFOV = math.radians(61.0 / 2), math.radians(50.0 / 2)                       # Arducam 12MP AF USB (B0FLX58WKZ)
CAM = dict(half=18.0, back=14.0, depth=18.0, lens=(1.5, 6.0), fit=FIT.across(36.0, "slide") / 2 - 18.0, wall=2.2)   # the 29 Nov cradle's numbers
SG = dict(x=6.25, body_z=(-16.4, 6.0), y=(-9.25, 13.55), tab_z=(-21.2, 11.6), tab_y=(5.05, 7.55), lean=10.0)   # SG90 in its own frame (parts/scout_v4_head_lib, E)
BOOM = dict(z=6.1, r=3.0, x0=FC_BAY[1] + WALL + 1.0, x1=94.0, depth=15.0)          # 6 / 4 carbon tube along x at y 0, floor to floor
# ---- cage ------------------------------------------------------------------------------------------------------------------------
FLAT = HUB + R_KEEP + KEEP                         # 155.0
CH_LINE = 2 * HUB + (R_KEEP + KEEP) * math.sqrt(2)  # 262.7
YC = CH_LINE - FLAT                                # 107.7
ZR = math.ceil(Z_PROP + Z_SWEEP + 13.0)           # 44: the ring and the flat roof, 13 over the swept band
ZF, ZS, XR = -6.0, 5.0, 130.0                      # the side and tail bottom nodes (under the CG: a side or tail hit lands on a flat's own three nodes); their forks' sockets in the chassis' walls; the roof's nose / tail apexes
XO, YO = FC_BAY[1] + WALL, FC_BAY[2] + WALL        # the tub's outer faces
XA, YA = AFT_BAY[0] - WALL, AFT_BAY[2] + WALL
KY = PACK["W"] / 2 + 0.5 + KEEL_W + 2.3            # the keel's fork sockets' |y| (21.7: the collar clear of the pack)
KX1 = 28.0                                         # the keel's front face: its front feet ahead of the CG, the pack in its aft end, the flow sensor between
PX1 = PACK_X + PACK["L"] / 2 + 0.5                 # the pack's front lip's inner face
MAST = (14.0, 33.0, 9.0)                           # the mast legs' sockets: |x|, |y|, z (10.6 outside the wall: the legs pass 1.4 outside the lid's edge, the lid slides out aft between them)
NODES = {
    "R0": (FLAT, YC, ZR), "P1": (YC, FLAT, ZR), "P2": (-YC, FLAT, ZR), "P3": (-FLAT, YC, ZR),
    "P4": (-FLAT, -YC, ZR), "P5": (-YC, -FLAT, ZR), "P6": (YC, -FLAT, ZR), "R7": (FLAT, -YC, ZR),
    "RF": (XR, 0, ZR), "RM": (0.0, 0, ZR), "RB": (-XR, 0, ZR), "RS0": (0.0, XR, ZR), "RS1": (0.0, -XR, ZR),
    "TB": (-FLAT, 0, ZF), "S0": (0.0, FLAT, ZF), "S1": (0.0, -FLAT, ZF), "NB": (FLAT, 0, NB_Z),
    # the sockets printed into the chassis (z ZF, in its layers) and the keel (z RAIL_Z): the points on their outer faces
    "BN0": (KX1, KY, RAIL_Z), "BN1": (KX1, -KY, RAIL_Z), "BT0": (XA, 30.0, ZS), "BT1": (XA, -30.0, ZS),
    "SA0": (2.0, YO, ZS), "SA1": (2.0, -YO, ZS), "SB0": (-45.0, YA, ZS), "SB1": (-45.0, -YA, ZS),
    # the mast: four rods from outriggers on the FC bay's side walls up to RM, in the disc-free middle (the roof's vertical and sideways
    # path to the core: v4 had the probe's turret under RM; a flat roof on forks alone moved 20-33 mm in the frame model)
    "MA0": (MAST[0], MAST[1], MAST[2]), "MA1": (-MAST[0], MAST[1], MAST[2]), "MA2": (-MAST[0], -MAST[1], MAST[2]), "MA3": (MAST[0], -MAST[1], MAST[2]),
}
PRINTED = {"BN0": "scout_v5_keel", "BN1": "scout_v5_keel", "BT0": "scout_v5_chassis", "BT1": "scout_v5_chassis",
           "SA0": "scout_v5_chassis", "SA1": "scout_v5_chassis", "SB0": "scout_v5_chassis", "SB1": "scout_v5_chassis",
           "MA0": "scout_v5_chassis", "MA1": "scout_v5_chassis", "MA2": "scout_v5_chassis", "MA3": "scout_v5_chassis"}
NODE_PARTS = [k for k in NODES if k not in PRINTED]
RODS = [("R0", "P1"), ("P2", "P3"), ("P4", "P5"), ("P6", "R7"),                                                            # the ring, open at the nose and tail flats
        ("RF", "R0"), ("RF", "R7"), ("RF", "RM"), ("RM", "RB"), ("RB", "P3"), ("RB", "P4"), ("RM", "RS0"), ("RM", "RS1"),
        ("RS0", "P1"), ("RS0", "P2"), ("RS1", "P5"), ("RS1", "P6"),                                                         # the flat roof
        ("NB", "R0"), ("NB", "R7"), ("TB", "P3"), ("TB", "P4"), ("S0", "P1"), ("S0", "P2"), ("S1", "P6"), ("S1", "P5"),     # the end Vs and side fans
        ("BN0", "NB"), ("BN1", "NB"), ("BT0", "TB"), ("BT1", "TB"), ("SA0", "S0"), ("SB0", "S0"), ("SA1", "S1"), ("SB1", "S1"),   # the forks
        ("MA0", "RM"), ("MA1", "RM"), ("MA2", "RM"), ("MA3", "RM")]                                                         # the mast
ROD_R, BORE_R = 1.5, FIT.bore(3.0, "bond") / 2    # 3.0 rod in a 3.2 bore (the fit table's bond)
BOOM_BORE = FIT.bore(6.0, "bond") / 2
ROD_G_MM = 0.011
# the socket rules, by hand (parts/scout_v4_node_lib.py: G/flex 650, West System TDS; PCTG topo/material.py at the crash limit)
BOND_N_PER_MM = 12.0 * math.pi * 3.0 / 2.0         # 56.5 N per mm of bond past the 2.0 lip (12 MPa, x2 on the crash load)
LIP_MM, DEPTH_MIN = 2.0, 7.0
BEAR_MPA = 0.3 * 23.0 * 0.85 / 1.1                 # 5.3: the side force's bearing on the bore, across the layers
RESIN_BEAR_MPA = 36.3                              # G/flex compression yield: the end moment's bearing on the resin sleeve
XT_MPA, ZT_MPA = 46.0 * 0.85 / 1.1, 23.0 * 0.85 / 1.1
COLLAR_INDEX, MIN_WALL, MAX_WALL, GROOVE_D = 0.27, 2.55, 4.5, 0.5
ROD_M_CAP = 4850.0                                 # N mm: a 3.0 rod at its 1.83 GPa flexural strength
SOCK_FLOOR = 1.0                                   # a printed socket's bore floor, out from the wall's face (the wall behind it)


def socket_depth(axial, side, moment):
    """the bore's depth for its rod's worst loads: bond past the lip, the side force's bearing, the end moment's on the resin"""
    sD = RESIN_BEAR_MPA * 3.0
    dm = (4 * abs(side) + math.sqrt(16 * side * side + 24 * sD * abs(moment))) / (2 * sD)
    d = max(DEPTH_MIN, LIP_MM + abs(axial) / BOND_N_PER_MM, 4.0 * abs(side) / (2 * BORE_R * BEAR_MPA), dm)
    return math.ceil(d * 2.0) / 2.0


def collar_wall(moment, side, depth, rise=0.0):
    """the collar's wall for the end moment and side force at mid-bore, Me = M + V d / 2: the tube's bending at its root at
    COLLAR_INDEX x the crash strength along the socket (in-layer for a socket lying in the layers, across with its rise squared)"""
    di = 2.0 * (BORE_R + GROOVE_D); me = abs(moment) + abs(side) * depth / 2.0
    z = me / (COLLAR_INDEX * (XT_MPA + (ZT_MPA - XT_MPA) * rise ** 2)); lo, hi = di, 40.0
    for _ in range(60):
        D = 0.5 * (lo + hi)
        lo, hi = (D, hi) if math.pi * (D ** 4 - di ** 4) / (32.0 * D) < z else (lo, D)
    w = math.ceil((hi / 2.0 - BORE_R) * 20.0 - 1e-9) / 20.0
    return min(MAX_WALL, max(MIN_WALL, w)), me


# ---- geometry helpers (manifolds) ----------------------------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(x, y, z0, z1, r, n=48):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def man(t):
    return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))


def tm(m):
    o = m.to_mesh(); return trimesh.Trimesh(np.asarray(o.vert_properties)[:, :3], np.asarray(o.tri_verts), process=False)


def U(ms):
    return mf.Manifold.batch_boolean(list(ms), mf.OpType.Add)


def along(c, u, s0, s1, r, n=40):
    """a cylinder of radius r on the axis c + u s, from s0 to s1"""
    c = np.asarray(c, float); u = np.asarray(u, float) / np.linalg.norm(u)
    return man(trimesh.creation.cylinder(radius=r, segment=[c + u * s0, c + u * s1], sections=n))


def hull_pts(pts):
    return man(trimesh.convex.convex_hull(np.asarray(pts, float)))


def poly_z(pts, z0, z1):
    return mf.Manifold.extrude(mf.CrossSection([np.asarray(pts, float)]), z1 - z0).translate([0, 0, z0])


def P(k):
    return np.array(NODES[k], float)


def disc_dist(p):
    best = 1e9
    for mx, my in MOTORS:
        dr = max(0.0, math.hypot(p[0] - mx, p[1] - my) - R_KEEP)
        dz = max(0.0, (Z_PROP - Z_SWEEP) - p[2], p[2] - (Z_PROP + Z_SWEEP))
        best = min(best, math.hypot(dr, dz))
    return best


def seg(a, b, n=80):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a + (b - a) * np.linspace(0, 1, n)[:, None]


# ---- the cage: members, sockets, drawn nodes -----------------------------------------------------------------------------------
def members(k):
    """the rods that end at node k: [(rod name, far node, unit vector away from k)]"""
    out = []
    for i, j in RODS:
        if k in (i, j):
            o = j if k == i else i; u = P(o) - P(k)
            out.append((f"{i}-{j}", o, u / np.linalg.norm(u)))
    return out


def socket_start(k):
    """where each bore's floor is, out from the node's centre: far enough that two bores keep 2.0 of wall between them
    (2 s sin(theta / 2) >= 2 (bore + pocket) + 2.0), 4.5 at the least; a printed socket's floor is SOCK_FLOOR off its wall's face"""
    ms = members(k)
    if k in PRINTED:
        return {nm: SOCK_FLOOR for nm, _, _ in ms}
    out = {}
    for nm, _, u in ms:
        s = 4.5
        for nm2, _, u2 in ms:
            if nm2 != nm:
                th = math.acos(float(np.clip(u @ u2, -1, 1)))
                s = max(s, (BORE_R + 0.3 + 1.0) / math.sin(th / 2))
        out[nm] = math.ceil(s * 2.0) / 2.0
    return out


def sockets(loads=None):
    """every rod end: {(node, rod): dict(u, s0, depth, wall, loads and their indices)} from the frame model's loads (None: the least)"""
    out = {}
    for k in NODES:
        s0 = socket_start(k)
        for nm, o, u in members(k):
            f = (loads or {}).get(k, {}).get(nm) or {}
            ax, sd, mo = f.get("axial", 0.0), f.get("side", 0.0), f.get("moment", 0.0)
            d = socket_depth(ax, sd, mo)
            w, me = collar_wall(mo, sd, d, rise=float(u[2]) if k not in PRINTED else 0.0)
            sD = RESIN_BEAR_MPA * 3.0
            out[(k, nm)] = dict(u=u, s0=s0[nm], depth=d, wall=w, axial=ax, side=sd, moment=mo, case=f.get("case", ""),
                                bond=round(abs(ax) / (BOND_N_PER_MM * (d - LIP_MM)), 2),
                                bear=round((6 * abs(mo) / (3.0 * d * d) + 4 * abs(sd) / (3.0 * d)) / RESIN_BEAR_MPA, 2),
                                collar=round(me / (math.pi * ((2 * (BORE_R + w)) ** 4 - (2 * (BORE_R + GROOVE_D)) ** 4) / (32.0 * 2 * (BORE_R + w)))
                                             / (XT_MPA + (ZT_MPA - XT_MPA) * (float(u[2]) ** 2 if k not in PRINTED else 0.0)), 2))
    return out


def node_body(k, S):
    """a drawn cage node (concept: plain bores; its make.py adds the port, the pockets and the crown): each socket a collar from the
    centre to its mouth, the core between them the hull of a ball at the centre and one on each socket's axis at its floor"""
    c = P(k); col, cut, balls = [], [], [trimesh.creation.icosphere(subdivisions=2, radius=BORE_R + MIN_WALL).vertices + c]
    for nm, o, u in members(k):
        s = S[(k, nm)]; ro = BORE_R + s["wall"]
        col.append(along(c, u, 0.0, s["s0"] + s["depth"], ro))
        cut.append(along(c, u, s["s0"], s["s0"] + s["depth"] + 1.0, BORE_R))
        balls.append(trimesh.creation.icosphere(subdivisions=2, radius=ro).vertices + c + u * s["s0"])
    return U(col + [hull_pts(np.vstack(balls))]) - U(cut)


def printed_socket(k, S):
    """a socket printed into the chassis or the keel: (collar, bore) from 3.0 inside the wall's face to its mouth"""
    (nm, o, u), = members(k); s = S[(k, nm)]; ro = BORE_R + s["wall"]
    return along(P(k), u, -3.0, s["s0"] + s["depth"], ro), along(P(k), u, s["s0"], s["s0"] + s["depth"] + 30.0, BORE_R)


def rod_ends(S):
    """each rod floor to floor: {rod: (a, b)}"""
    return {f"{i}-{j}": (P(i) + S[(i, f"{i}-{j}")]["u"] * S[(i, f"{i}-{j}")]["s0"], P(j) + S[(j, f"{i}-{j}")]["u"] * S[(j, f"{i}-{j}")]["s0"]) for i, j in RODS}


def rods_mesh(S):
    return trimesh.util.concatenate([trimesh.creation.cylinder(radius=ROD_R, segment=[a, b], sections=24) for a, b in rod_ends(S).values()])


# ---- the body's concept envelopes ------------------------------------------------------------------------------------------------
def tub_outline(grow=0.0):
    (a0, a1, ay), (f0, f1, fy) = AFT_BAY, FC_BAY; g = grow
    return [(a0 - g, -ay - g), (a1 + g, -ay - g), (a1 + g, -fy - g), (f1 + g, -fy - g), (f1 + g, fy + g), (a1 + g, fy + g), (a1 + g, ay + g), (a0 - g, ay + g)]


def arm(k):
    mx, my = MOTORS[k]; a = np.array(ARM_ROOT[k]); b = np.array([mx, my]); d = (b - a) / np.linalg.norm(b - a); n = np.array([-d[1], d[0]])
    w0, w1 = ARM["w"] / 2, 7.0
    root = [list(a + n * s * w0) + [z] for s in (1, -1) for z in (0.0, ARM["h"])]
    tip = [list(b - d * PAD_R * 0.6 + n * s * w1) + [z] for s in (1, -1) for z in (0.0, PAD_T)]
    fil = [[mx + PAD_R * math.cos(t), my + PAD_R * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (0.0, PAD_T)]
    back = [list(b - d * (PAD_R + 14.0) + n * s * (w1 + 0.4)) + [z] for s in (1, -1) for z in (0.0, PAD_T)]   # the pad's ribs: its rim run tangent into the arm 14 back
    return hull_pts(root + tip) + hull_pts(fil + back)


def chassis(S):
    out_ = poly_z(tub_outline(WALL), 0.0, WALL_Z); room = poly_z(tub_outline(), FLOOR, WALL_Z + 1.0)
    solid = [out_] + [arm(k) for k in range(4)]
    cuts = [room]
    for (mx, my) in MOTORS:
        cuts += [cyl(mx + dx, my + dy, -1, PAD_T + 1, FIT.bore(2.0, "screw") / 2, 24) for dx in (-6.0, 6.0) for dy in (-6.0, 6.0)]
        cuts.append(cyl(mx, my, -1, PAD_T + 1, 3.0, 32))                           # the shaft's clip
    for x, y in KEEL_BOLTS:
        solid.append(cyl(x, y, 0.0, FLOOR + 6.0, 3.5, 32)); cuts.append(cyl(x, y, -1.0, FLOOR + 6.0 + 1.0, FIT.insert("M3") / 2, 24))
    for k in PRINTED:
        if PRINTED[k] == "scout_v5_chassis":
            c, b = printed_socket(k, S); solid.append(c); cuts.append(b)
    for sx in (1, -1):                                                              # the mast legs' outriggers: a block from the wall out under each socket
        for sy in (1, -1):
            solid.append(box(sx * MAST[0] - 5.0, sx * MAST[0] + 5.0, *sorted((sy * (YO - 0.1), sy * (MAST[1] + 3.0))), 0.0, MAST[2] + 2.0))
    ro = BOOM_BORE + 3.0                                                            # the boom's socket on the nose wall
    solid.append(along((XO, 0, BOOM["z"]), (1, 0, 0), -WALL, 1.0 + BOOM["depth"], ro)); cuts.append(along((BOOM["x0"], 0, BOOM["z"]), (1, 0, 0), 0.0, 60.0, BOOM_BORE))
    pw, pd = FIT.across(XT60["W"], "slide"), FIT.across(XT60["D"], "slide")         # the plug's pocket block, open on top (the plug drops in) and in front
    solid.append(box(XO - 0.1, XO + XT60["body"], PLUG_Y - pw / 2 - 2.0, PLUG_Y + pw / 2 + 2.0, 0.0, PLUG_Z + pd / 2))
    cuts += [box(XO, XO + XT60["body"] + 1.0, PLUG_Y - pw / 2, PLUG_Y + pw / 2, PLUG_Z - pd / 2, 40.0),
             box(XO - WALL - 1.0, XO + 0.1, PLUG_Y - 6.0, PLUG_Y + 6.0, PLUG_Z - 2.5, 40.0)]                         # its tabs and leads back through the wall
    m = (U(solid) - U(cuts)) - (room ^ box(-200, 200, -200, 200, FLOOR + 6.0 + 0.01, 100))                           # nothing of a collar inside the tub above the bosses
    return m ^ box(-BED, BED, -BED, BED, 0.0, 100)


def lid():
    return poly_z(tub_outline(WALL), WALL_Z, WALL_Z + LID_T)


def keel(S):
    x0, x1 = PACK_X - PACK["L"] / 2 - 0.5 - KEEL_W, KX1; yi = PACK["W"] / 2 + 0.5; yo = yi + KEEL_W
    solid = [box(min(x0, KEEL_BOLTS[2][0] - 6.0), max(x1, KEEL_BOLTS[0][0] + 6.0), -yo, yo, -KEEL_T, 0.0)]
    for s in (1, -1):
        solid.append(box(x0, x1, *sorted((s * yi, s * yo)), KEEL_Z0, 0.0))
    solid += [box(PX1, PX1 + KEEL_W, -yo, yo, KEEL_Z0, -20.0), box(x0, x0 + KEEL_W, -yo, yo, KEEL_Z0, -24.0),           # the pack's end lips (its lead passes over the front one)
              box(PX1, PX1 + 20.0, -yo, yo, -35.5, -33.1),                                                                # the flow sensor's tape land, wall to wall
              box(x1 - KEEL_W, x1, -yo, yo, KEEL_Z0, RAIL_Z + 4.2)]                                                       # the front cross bar between the fork sockets
    cuts = [box(x0 + 12.0, PX1 - 10.0, -40, 40, -31.0, -9.0), box(PX1 + 24.0, x1 - 12.0, -40, 40, -31.0, -9.0)]           # the side walls' windows
    cuts += [cyl(x, y, -10, 1, FIT.bore(3.0, "screw") / 2, 24) for x, y in KEEL_BOLTS]
    cuts.append(box(PACK_X - 10.0, PACK_X + 10.0, -yo - 1, yo + 1, -KEEL_T - 0.6, 0.1))                                 # the strap's gap: the plate open across its whole width, 3.0 under the chassis' floor
    for k in PRINTED:
        if PRINTED[k] == "scout_v5_keel":
            c, b = printed_socket(k, S); solid.append(c); cuts.append(b)
    return U(solid) - U(cuts)


def feet():
    x0, x1 = PACK_X - PACK["L"] / 2 - 0.5 - KEEL_W, KX1; yi = PACK["W"] / 2 + 0.5; yo = yi + KEEL_W
    return U([box(xa, xa + 10.0, *sorted((s * yi, s * (yo + 4.5))), KEEL_Z0 - FOOT_T, KEEL_Z0) for xa in (x0, x1 - 10.0) for s in (1, -1)])


def pose(d_deg):
    """the cradle's frame (x along the lens, the axis at the origin) at nod d, to the drone's"""
    T = trimesh.transformations.rotation_matrix(-math.radians(d_deg), [0, 1, 0]); T[:3, 3] = AXIS
    return T


def servo_T():
    T = trimesh.transformations.rotation_matrix(math.radians(SG["lean"]), [0, 1, 0]); T[:3, 3] = AXIS
    return T


def camera_local():
    h, b, d = CAM["half"], CAM["back"], CAM["depth"]
    lens = man(trimesh.creation.cylinder(radius=CAM["lens"][1], segment=[(b + d, 0, 0), (b + d + CAM["lens"][0], 0, 0)], sections=32))
    return box(b, b + d, -h, h, -h, h) + lens


def cradle_local():
    """the 29 Nov cradle's envelope: rails round the case, two arms back to the axis"""
    si = CAM["half"] + CAM["fit"]; so = si + CAM["wall"]; b = CAM["back"]
    ring = box(b, b + 16.0, -so, so, -so, so) - box(b - 1, b + 40.0, -si, si, -si, si) - box(b - 1, b + 40, -si + 3.0, si - 3.0, -40, 40)
    hub = lambda y0, y1: hull_pts([[x, y, z] for y in (y0, y1) for x, z in [(b, so), (b, -10.0)] + [(6.5 * math.cos(t), 6.5 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)]])
    return ring + hub(so - 3.9, so) + hub(-so, -so + 3.0) + box(b - 5.5, b, -so, so, si - 3.0, so)


def servo_local():
    x = SG["x"]
    return box(-x, x, SG["y"][0], SG["y"][1], *SG["body_z"]) + box(-x, x, SG["tab_y"][0], SG["tab_y"][1], *SG["tab_z"])


def head_frame():
    """the head frame's envelope: the saddle round the SG90 (2.2 walls, a floor), the block behind it and the boom's socket"""
    x = SG["x"] + 0.3; X = x + 2.2; T = servo_T()[:3, :4]
    sad = box(-X, X, SG["y"][0] - 3.8, SG["y"][1] - 0.3, -23.5, 5.0) - box(-x, x, SG["y"][0] - 0.3, 40.0, SG["body_z"][0] - 0.3, 40.0) \
        - box(-x, x, SG["tab_y"][0] - 0.3, SG["tab_y"][1] + 0.3, SG["tab_z"][0] - 0.3, 40.0)
    sad = sad.transform(T)
    ro = BOOM_BORE + 3.0; x1 = BOOM["x1"]
    sock = along((x1 + 3.0, 0, BOOM["z"]), (-1, 0, 0), 0.0, 3.0 + BOOM["depth"], ro)
    blk = hull_pts([[x1 + dx, y, z] for dx in (-3.0, 3.5) for y in (-8.0, 8.0) for z in (AXIS[2] - 10.0, BOOM["z"] + ro)]
                   + [[AXIS[0] + dx, y, AXIS[2] + z] for dx in (-11.0, -8.0) for y in (-8.0, 8.0) for z in (-22.0, 3.0)])   # from the socket down and forward to the saddle's back, under the cradle's sweep
    sv = servo_local().transform(T)
    grown = (box(-x, x, SG["y"][0] - 0.3, 40.0, SG["tab_z"][0] - 0.3, 40.0)).transform(T)                                   # the SG90's lane, down from above
    return (sad + sock + (blk - grown)) - along((x1, 0, BOOM["z"]), (-1, 0, 0), 0.0, 60.0, BOOM_BORE) - sv


# ---- bought parts ----------------------------------------------------------------------------------------------------------------
def tbox(x0, x1, y0, y1, z0, z1):
    return tm(box(x0, x1, y0, y1, z0, z1))


def place(src, rot=None, lo=(0, 0, 0), yc=0.0):
    """a bought part's mesh, turned (axis, deg) about its centre, its low corner at lo (x, z) and centred on yc"""
    m = trimesh.load(os.path.join(ROOT, "parts", src, "part.stl"), force="mesh")
    if rot:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot[1]), rot[0], m.bounds.mean(0)))
    b = m.bounds
    m.apply_translation([lo[0] - b[0][0], yc - (b[0][1] + b[1][1]) / 2, lo[1] - b[0][2]])
    return m


def prop(mx, my):
    disc = trimesh.creation.cylinder(radius=PROP_R, height=0.8, sections=96); disc.apply_translation([mx, my, Z_PROP])
    blades = []
    for k in range(3):
        a = math.radians(120 * k + (30 if mx * my > 0 else -30))
        b = box(0, PROP_R - 1, -6.0, 6.0, -1.2, 1.2).rotate([0, 0, math.degrees(a)]).translate([mx, my, Z_PROP]); blades.append(b)
    return disc, tm(U(blades + [cyl(mx, my, Z_PROP - 3, Z_PROP + 3, 7.0)]))


# ---- the frame model and the hand calculations -----------------------------------------------------------------------------------
def frame_check(core_g, core_cg):
    """tools/scout_cage_loads.py on this cage: 35 g crash on the hull face the CG ray leaves through (14 directions), landing 6 g on the
    feet, rough landing 6 g; the core one rigid body at its CG, the printed sockets and the feet stiff to it"""
    import io, contextlib, scout_cage as sc, scout_cage_loads as sl
    sc.NODES, sc.RODS, sc.TIES, sc.TIE_ROOTS = dict(NODES), list(RODS), [], {}
    sc.PRINTED = dict(PRINTED)
    x0, x1 = PACK_X - PACK["L"] / 2 - 0.5 - KEEL_W, KX1; yo = PACK["W"] / 2 + 0.5 + KEEL_W; zf = KEEL_Z0 - FOOT_T
    sc.BASE = {"G0": (x1, yo, zf), "G1": (x0, yo, zf), "G2": (x0, -yo, zf), "G3": (x1, -yo, zf)}
    sc.BRIDGES = []; sc.GROUPS = sc._groups(); sc.GROUP_OF = {k: g for g in sc.GROUPS for k in g}; sc.RODS_CARBON = list(RODS)
    sl.core_mass = lambda: (core_g, np.asarray(core_cg, float))
    log = []
    with contextlib.redirect_stdout(io.StringIO()):
        s_, rec = sl.run(nodes=sc.NODES, rods=sc.RODS, ties=sc.TIES, dry=True, log=lambda *a: log.append(" ".join(str(x) for x in a)))
    return rec, log


def in_view(p, nod):
    """is p inside the camera's frame at nod (deg)?"""
    T = pose(nod); lens = T[:3, 3] + T[:3, 0] * (CAM["back"] + CAM["depth"] + CAM["lens"][0])
    d = np.asarray(p, float) - lens; f, r, u = d @ T[:3, 0], d @ T[:3, 1], d @ T[:3, 2]
    return f > 0 and abs(math.atan2(r, f)) < HFOV and abs(math.atan2(u, f)) < VFOV


def checks(S, M):
    out = {}
    ends = rod_ends(S)
    w = min((min(disc_dist(p) for p in seg(a, b)), nm) for nm, (a, b) in ends.items())
    out["rods to discs"] = (round(w[0], 1), f"{w[1]} (need {KEEP:.0f}); the boom {min(disc_dist(p) for p in seg((BOOM['x0'], 0, BOOM['z']), (BOOM['x1'], 0, BOOM['z']))):.1f}")
    gaps = [math.dist(MOTORS[a], MOTORS[b]) - PROP_D for a in range(4) for b in range(a + 1, 4)]
    out["tip gap"] = (round(min(gaps), 1), "neighbour props, tip to tip")
    blk = set()
    for nod in np.arange(NOD[0], NOD[1] + 0.1, 2.5):
        for nm, (a, b) in ends.items():
            if any(in_view(p, nod) for p in seg(a, b, 60)):
                blk.add(f"{nm} at {nod:.0f}")
        for k in NODE_PARTS:
            if any(in_view(P(k) + 7.0 * np.array(o), nod) for o in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))):
                blk.add(f"node {k} at {nod:.0f}")
        for mx, my in MOTORS:
            if any(in_view((mx + PROP_R * math.cos(t), my + PROP_R * math.sin(t), Z_PROP), nod) for t in np.linspace(0, 2 * math.pi, 90)):
                blk.add(f"a prop at {nod:.0f}")
    out["camera view"] = ("clear" if not blk else "BLOCKED: " + ", ".join(sorted(blk)[:6]), f"61 x 50 deg over the nod {NOD[0]:.0f}..+{NOD[1]:.0f}: every rod, a 7 mm ball at every node, the disc rims")
    mov = tm(cradle_local() + camera_local())
    v = np.vstack([trimesh.transform_points(mov.vertices, pose(d)) for d in np.arange(NOD[0], NOD[1] + 0.1, 2.5)])
    out["head in the cage"] = (f"x <= {v[:, 0].max():.1f} (nose flat {FLAT:.0f}), z {v[:, 2].min():.1f}..{v[:, 2].max():.1f} (NB {NB_Z}, roof {ZR})",
                               "OK: 3 inside" if v[:, 0].max() <= FLAT - 3 and v[:, 2].max() <= ZR - 3 and v[:, 2].min() >= NB_Z + 3 else "OUTSIDE")
    out["head to discs"] = (round(min(disc_dist(p) for p in v[::7]), 1), "the nodding cradle and camera to the swept discs (r 64.7 + 4, +-4): need 5")
    top = max(M[k].bounds[1][2] for k in ("chassis", "lid"))
    out["body under the props"] = (round(Z_PROP - Z_SWEEP - top, 1), f"the lid's top z {top:.1f} under the swept band's bottom {Z_PROP - Z_SWEEP:.1f} (need 3)")
    e = M["chassis"].extents
    out["chassis on the bed"] = (f"{e[0]:.1f} x {e[1]:.1f} x {e[2]:.1f}", "OK" if max(e[:2]) <= 2 * BED + 0.01 else "TOO BIG for the A1 mini's 180")
    lens = (PX1 + 11.5, 0.0, -42.0)
    out["flow sensor"] = (f"lens ({lens[0]:.0f}, 0, {lens[2]:.0f}) at the keel's bottom", "nothing below it but the ground: the feet's soles are at z %.1f" % (KEEL_Z0 - FOOT_T))
    return out


def write(S):
    M = {}
    M["chassis"] = tm(chassis(S)); M["lid"] = tm(lid()); M["keel"] = tm(keel(S)); M["foot"] = tm(feet())
    M["head_frame"] = tm(head_frame()); M["cradle"] = tm(cradle_local().transform(pose(0.0)[:3, :4]))
    M["camera"] = tm(camera_local().transform(pose(0.0)[:3, :4])); M["servo"] = tm(servo_local().transform(servo_T()[:3, :4]))
    M["boom"] = trimesh.creation.cylinder(radius=BOOM["r"], segment=[(BOOM["x0"], 0, BOOM["z"]), (BOOM["x1"], 0, BOOM["z"])], sections=32)
    for k, (mx, my) in enumerate(MOTORS, 1):
        m = trimesh.load(os.path.join(ROOT, "parts", f"scout_motor_{k}", "part.stl"), force="mesh")
        m.apply_translation([np.sign(mx) * (HUB - 54.1), np.sign(my) * (HUB - 54.1), PAD_T - 22.0]); M[f"motor_{k}"] = m
        M[f"prop_{k}"], M[f"blades_{k}"] = prop(mx, my)
    M["fc"] = place("fc", lo=(-18.0, FLOOR + 0.5))
    M["ubec"] = place("ubec", lo=(-38.5, FLOOR))                                    # 17 along x, 61 across, on the floor behind the FC
    M["radxa"] = place("scout_v4_radxa_zero_3w", rot=([0, 0, 1], 90), lo=(-71.5, 6.6))   # 31.5 along x, 65 across, over the XR2
    M["xr2"] = place("scout_v4_xr2", rot=([0, 0, 1], 90), lo=(-71.0, FLOOR))
    M["flow"] = place("scout_v4_flow_mtf_02p", lo=(PX1 + 3.5, -42.0))
    px0 = PACK_X - PACK["L"] / 2
    M["pack"] = tbox(px0, px0 + PACK["L"], -PACK["W"] / 2, PACK["W"] / 2, PACK_TOP - PACK["H"], PACK_TOP)
    M["xt60"] = tm(box(XO + 0.3, XO + 0.3 + XT60["body"], PLUG_Y - XT60["W"] / 2, PLUG_Y + XT60["W"] / 2, PLUG_Z - XT60["D"] / 2, PLUG_Z + XT60["D"] / 2)
                   + U([along((XO + 0.3, PLUG_Y + s * 3.6, PLUG_Z), (-1, 0, 0), 0.0, XT60["tabs"], 1.8, 16) for s in (1, -1)]))
    M["cage_rods"] = rods_mesh(S)
    for k in NODE_PARTS:
        M[f"node_{k.lower()}"] = tm(node_body(k, S))
    hf = os.path.join(ROOT, "parts", "scout_v5_horn", "part.stl")                 # the SG90's horn: parts/scout_v5_head_frame/make.py draws it
    if os.path.exists(hf):
        M["horn"] = trimesh.load(hf, force="mesh")
    for nm, m in M.items():
        d = os.path.join(ROOT, "parts", f"scout_v5_{nm}"); os.makedirs(d, exist_ok=True)
        if nm == "horn":
            continue
        if os.path.exists(os.path.join(d, "make.py")):                              # a drawn part: its part.stl is its own
            M[nm] = trimesh.load(os.path.join(d, "part.stl"), force="mesh"); continue
        m.export(os.path.join(d, "part.stl"))
    return M


ARTIFACT = "https://claude.ai/artifact/AqA1sXuqfs4APM6zRdf2iL"   # the Scout's artifact (Spark 1 Dec: "update the Scout Artifact once that new version comes out"): v5 is what it shows, v4's line no longer points at it
A_SEARCH = "https://www.amazon.com/s?k="
BOUGHT = {   # every bought part with an Amazon listing (Spark 29 Oct): an ASIN each (the 6 x 4 tube, strap, M2 x 10 and G/flex found by search on 1 Dec, their pages not opened: check before buying)
    "motor": "on hand (EMAX ECO II 2004, from the Scout v3 / v4)", "prop": "https://www.amazon.com/dp/B094VKG28Q (Gemfan Hurricane SL 5125, 16 pack)",
    "camera": "https://www.amazon.com/dp/B0FLX58WKZ (Arducam 12MP autofocus USB, metal case; bought)", "servo": "https://www.amazon.com/dp/B0FGQ432JP (Miuzei SG90, 3 pack)",
    "rod3": "https://www.amazon.com/dp/B09N91J1FC (carbon rod O3 x 500; on hand: check the length)", "tube6": "https://www.amazon.com/dp/B0CTLJLDBH (4 x carbon tube 6 x 4 x 500, 3K roll wrapped, round; check the page before buying)",
    "xt60": "https://www.amazon.com/dp/B0DZ288QD2 (ELFCULB Amass XT60W pairs, bought 10 Nov)", "strap": "https://www.amazon.com/dp/B01F7MEDW6 (Apex RC 3020, 5 x 16 x 200 rubberized hook-and-loop pack straps)",
    "inserts": "https://www.amazon.com/dp/B0GYSWFVG7 (M2 / M2.5 / M3 heat-set insert kit)", "m2": "https://www.amazon.com/dp/B07CPG7YQC (100 x M2 x 10 socket head cap screws, DIN 912, class 12.9: 16 for the motors)",
    "resin": "https://www.amazon.com/dp/B00BAFB8NM (West System G/flex 650-8, 2 x 4 oz: the sockets' resin; on hand from the Overseer cage: check)",
}


def entries(M, S, rec):
    rows = []
    def add(nm, name, role, group, color, mass, tag, note, material=None, opacity=None, **kw):
        e = dict(id=f"scout_v5_{nm}", name=name, role=role, group=group, color=color, mesh=f"parts/scout_v5_{nm}/part.stl", mass_g=round(mass, 1), tag=tag, owner="scout v5",
                 version="concept 1 Dec", source="tools/scout_v5_shape.py", note=note, **kw)
        if material:
            e["material"] = material
        if opacity is not None:
            e["opacity"] = opacity
        rows.append(e)
    g = lambda nm: abs(M[nm].volume) * PCTG
    add("chassis", "chassis: the tub round the electronics, four arms and solid motor pads, the fork and boom sockets, the plug's holder (CONCEPT envelope; next: parts/scout_v5_chassis/make.py)", "structure", "frame", "#d9d2c3", g("chassis"), "C",
        f"one flat PCTG print inside the A1 mini's 180, floor down: floor {FLOOR}, walls {WALL} to z {WALL_Z}; arms {ARM['w']:.0f} x {ARM['h']:.0f} at the root to solid O{2 * PAD_R:.0f} x {PAD_T:.0f} pads with their rims run tangent into the arm (no lone bosses), "
        f"4 x M2 x 10 up into each 2004; hand calc: handling 50 N on a pad margin 2.6, thrust + 35 g with the 0.25 fatigue knock-down margin 2.3; the 6 fork sockets and the mast's 4 at z {ZS} / {MAST[2]}, the boom's 6.2 socket and the XT60's pocket block on the nose wall, "
        "4 M3 insert bosses for the keel; the FC's and the Radxa's posts and the lid's screws come with the drawn part", "PCTG", 0.9)
    add("lid", "lid: the cover over the electronics (CONCEPT envelope; next: make.py)", "structure", "frame", "#c9d6e2", g("lid"), "C",
        f"a {LID_T} PCTG plate on the walls' top, z {WALL_Z}..{WALL_Z + LID_T}: {Z_PROP - Z_SWEEP - WALL_Z - LID_T:.1f} under the props' swept band; with the tub it closes the box the arms root in (the Overseer's two plates); vents and screws with the drawn part", "PCTG", 0.45)
    add("keel", "keel: the battery tray under the floor, the flow sensor's land, the nose forks' sockets (CONCEPT envelope; next: make.py)", "structure", "battery", "#9fb4cc", g("keel"), "C",
        f"on 4 x M3 x 8 up into the chassis' inserts (the Overseer's tray on its base); the pack up from below between two {KEEL_W} walls, {FOAM:.0f} of foam over it, one 16 mm hook-and-loop strap through two slots and over the top plate; no latch; PCTG", "PCTG")
    add("foot", "four TPU 95A feet glued under the keel's bottom corners (CONCEPT envelope)", "structure", "battery", "#30343a", abs(M["foot"].volume) * 1.21e-3, "C", f"soles at z {KEEL_Z0 - FOOT_T:.1f}, {NB_Z - 4.15 - (KEEL_Z0 - FOOT_T):.1f} under the nose node NB's collar", "TPU")
    add("pack", f"battery: 4S 1500 LiPo ({PACK['L']:.0f} x {PACK['W']:.0f} x {PACK['H']:.0f}, {PACK['m']:.0f} g) and its lead ({PACK['m_plug']:.0f} g E)", "bought", "battery", "#3a3f47", PACK["m"] + PACK["m_plug"], "P",
        f"on hand; centred at x {PACK_X} for the balance, its lead out the front end up to the plug on the nose wall; strap: {BOUGHT['strap']}")
    add("xt60", "the drone's plug: Amass XT60W-M in its pocket on the chassis' nose wall", "bought", "battery", "#e0b020", 4.0, "E",
        f"{BOUGHT['xt60']}; dropped into the pocket from above (slide fit {FIT.across(XT60['W'], 'slide'):.1f} x {FIT.across(XT60['D'], 'slide'):.1f}) and epoxied; its tabs and leads back through the wall to the FC's pads; the pack's XT60W-F plugs in from the front, a thumb above and a finger below")
    add("head_frame", "head frame: the SG90's saddle and the boom's socket (CONCEPT envelope; next: make.py from the 29 Nov compact head)", "structure", "camera", "#56606a", g("head_frame"), "C",
        "the saddle of parts/scout_v4_head_frame (29 Nov, uncommitted compact head: SG90 behind the camera, its lower tab in a slot, one self-tapper, the two hard-stop lugs, the lead's relief) on a 6.2 x 15 socket for the boom instead of the blades' clip; PCTG", "PCTG")
    add("cradle", "camera cradle (CONCEPT envelope; next: make.py from the 29 Nov cradle)", "structure", "camera", "#3c6e57", g("cradle"), "C",
        f"41.3 wide: rails round the case, the horn's arm (+y) and the idler's (-y) back to the axis; nods {NOD[0]:.0f}..+{NOD[1]:.0f} deg about ({AXIS[0]:.0f}, 0, {AXIS[2]:.0f}), stop lugs 3 past each end; PCTG", "PCTG")
    add("camera", "camera: Arducam 12MP autofocus USB in its metal case", "bought", "camera", "#1d5e3a", 45.0, "listing", f"{BOUGHT['camera']}; 36 square, 18 deep (E), lens ({AXIS[0] + CAM['back'] + CAM['depth'] + CAM['lens'][0]:.0f}, 0, 0) parked level; 61 x 50 deg, nothing of the drone in it over the whole nod; its USB lead back along the boom to the Radxa")
    add("servo", "tilt servo: SG90", "bought", "camera", "#2f3b45", 10.0, "listing", f"{BOUGHT['servo']}; its shaft on the tilt axis, direct drive; signal from the FC, 5 V from the UBEC")
    if "horn" in M:
        add("horn", "the SG90's single-arm horn and its centre screw (from its bag), screwed to the cradle's +y arm", "bought", "camera", "#2f3b45", 0.4, "E", "on the SG90's spline; two of its small screws from outside through the arm's slot into its outer holes")
    add("boom", f"head boom: 6 x 4 carbon tube, {BOOM['x1'] - BOOM['x0']:.1f} long", "bought", "camera", "#2b2b2b", (BOOM["x1"] - BOOM["x0"]) * 0.024, "E",
        f"{BOUGHT['tube6']}; bonded 15 deep in the chassis' nose wall and in the head frame (G/flex); hand calc: 35 g on the 70 g head 24 N at 55: 1320 N mm, 78 MPa (margin 23), first mode ~200 Hz")
    for k in range(1, 5):
        add(f"motor_{k}", f"motor {k} (EMAX ECO II 2004)", "bought", "motors", "#8b8f96", 18.0, "listing", f"{BOUGHT['motor']}; on its pad at (+-{HUB}, +-{HUB}), base z {PAD_T}; 4 x M2 x 10: {BOUGHT['m2']}")
        add(f"prop_{k}", f"prop {k} disc (Gemfan 5125, O{PROP_D}, swept)", "bought", "props", "#9fd3ff", 0.0, "listing", f"prop plane z {Z_PROP:.1f}", opacity=0.18)
        add(f"blades_{k}", f"prop {k} (Gemfan Hurricane SL 5125, 3 blade)", "bought", "props", "#3b6ea8", 2.8, "listing", BOUGHT["prop"])
    add("fc", "FC MicoAir743 AIO", "bought", "electronics", "#1f6f3f", 10.0, "P", "on hand; 36 x 36 at the origin on 4 M3 posts (25.5 square, grommets), component side up; motor leads out through the walls at the arm roots")
    add("ubec", "UBEC", "bought", "electronics", "#2b5d8a", 15.0, "P", "on hand; across the floor behind the FC on tape")
    add("radxa", "Radxa Zero 3W", "bought", "electronics", "#2b5d8a", 10.0, "P", "on hand; across the aft bay on 4 M2.5 posts, its ports' edge at the aft wall's window (E: which way round is the drawn part's)")
    add("xr2", "XR2 receiver", "bought", "electronics", "#2b5d8a", 1.0, "P", "on hand; flat on the floor under the Radxa on tape")
    add("flow", "flow MTF-02P", "bought", "electronics", "#2b5d8a", 1.5, "P", "on hand; under its tape land at the keel's front bottom, looking down")
    L = sum(float(np.linalg.norm(b - a)) for a, b in rod_ends(S).values())
    add("cage_rods", f"half cage v5, rods (3.0 carbon): {len(RODS)} rods, {L / 1000:.2f} m, cut floor to floor", "cage", "cage", "#2b2b2b", L * ROD_G_MM, "C",
        f"{BOUGHT['rod3']}; resin {BOUGHT['resin']}; ring at z {ZR} (flats {FLAT:.0f}, open at the nose and tail), flat roof, side fans and tail V to bottom nodes at z {ZF}, the nose V to NB at z {NB_Z}; forks to the chassis' 6 sockets and the keel's 2, the mast's four legs from the chassis to RM; the cut list is in the appendix")
    for k in NODE_PARTS:
        ms = members(k)
        add(f"node_{k.lower()}", f"cage node {k}: {len(ms)} sockets (drawn; CONCEPT, next: make.py with the port, pockets and crown)", "structure", "cage", "#eef2f5", g(f"node_{k.lower()}"), "C",
            "; ".join(f"{nm} bore 3.2 x {S[(k, nm)]['depth']:.1f}, wall {S[(k, nm)]['wall']:.2f}, floor {S[(k, nm)]['s0']:.1f} from the centre" for nm, _, _ in ms) + "; PCTG", "PCTG", 0.95)
    for r in rows:                                                                 # a part with a make.py is the drawn prototype, not the envelope
        if os.path.exists(os.path.join(ROOT, "parts", r["id"], "make.py")):
            r["name"] = re.sub(r" ?\((CONCEPT envelope|drawn; CONCEPT)[^)]*\)", f" (drawn prototype, parts/{r['id']}/make.py)", r["name"]); r["version"] = "prototype 1 Dec"
    return rows


def appendix(S, rec, chk, mass, cg, core):
    """systems/scout_v5.appendix.html: the cage's structural layout, a hand calculation per rod and per socket"""
    ends = rod_ends(S); R = rec["rods"]
    h = ["<style>.v5 table{border-collapse:collapse;font-size:12px;margin:8px 0}.v5 td,.v5 th{border:1px solid #8884;padding:2px 6px;text-align:right}.v5 td:first-child,.v5 th:first-child{text-align:left}.v5 .bad{color:#c0392b;font-weight:600}</style>",
         "<div class='v5'><h2>Scout v5: the cage's structural layout (concept, 1 Dec)</h2>",
         f"<p>Nothing is generated. 3.0 carbon rods in drawn PCTG socket nodes; every rod at least {KEEP:.0f} mm from the swept discs. The ring and flat roof are at z {ZR} (13 over the props' swept band); the side and tail bottom nodes at z {ZF} (under the CG) hang on "
         f"forks to sockets in the chassis' walls; the nose node NB at z {NB_Z} on two forks from the keel, under the camera's view; the roof's middle RM on a mast of four rods from the chassis. The body: {mass:.0f} g all up (E), CG ({cg[0]:+.1f}, {cg[1]:+.1f}, {cg[2]:.1f}).</p>",
         f"<p>Loads: the frame model (tools/scout_cage_loads.py): the core ({core[0]:.0f} g, rigid, at its CG) inside the cage of beams with rigid joints; a 35 g stop in 14 directions onto the hull face the CG leaves through, a 6 g flat landing on the feet and "
         f"6 g rough landings tipped 20 deg. First elastic mode {rec['modes_hz'][0]:.0f} Hz; {rec['pin_jointed']['hinges']} hinge(s) the sockets hold (pin-jointed count).</p>",
         "<h3>Checks</h3><table><tr><th>check</th><th>value</th><th>note</th></tr>"]
    for k, (v, why) in chk.items():
        h.append(f"<tr><td>{k}</td><td>{v}</td><td style='text-align:left'>{why}</td></tr>")
    h.append("</table><h3>Cases</h3><table><tr><th>case</th><th>cage deflection mm</th><th>worst node</th><th>largest rod force N</th></tr>")
    for c in rec["cases"]:
        big = max(c["members"].items(), key=lambda kv: abs(kv[1]["N"]))
        h.append(f"<tr><td>{c['name']}</td><td>{c['deflection_mm']:.2f}</td><td>{c['worst_node']}</td><td>{big[0]} {big[1]['N']:.0f}</td></tr>")
    h.append("</table><h3>Rods: a hand calculation each</h3><p>Cut length floor to floor. Euler = worst compression / pi^2 E I / L^2 (pinned, E 120 GPa, I 3.98 mm4): under 1 stands. "
             f"Bending = worst end moment / {ROD_M_CAP:.0f} N mm (the 3.0 rod at 1.83 GPa flexural). Disc = least distance to a swept disc.</p>"
             "<table><tr><th>rod</th><th>cut mm</th><th>compression N</th><th>Euler</th><th>tension N</th><th>end moment N mm</th><th>bending</th><th>disc mm</th><th>worst case</th></tr>")
    for (i, j) in RODS:
        nm = f"{i}-{j}"; r = R[nm]; a, b = ends[nm]; L = float(np.linalg.norm(b - a)); pcr = math.pi ** 2 * 120e3 * (math.pi / 4 * 1.5 ** 4) / L ** 2
        eu = r["compression"] / pcr; bd = r["moment"] / ROD_M_CAP
        h.append(f"<tr><td>{nm}</td><td>{L:.1f}</td><td>{r['compression']:.0f}</td><td class='{'bad' if eu > 1 else ''}'>{eu:.2f}</td><td>{r['tension']:.0f}</td><td>{r['moment']:.0f}</td>"
                 f"<td class='{'bad' if bd > 1 else ''}'>{bd:.2f}</td><td>{min(disc_dist(p) for p in seg(a, b)):.1f}</td><td style='text-align:left'>{r['case'][:58]}</td></tr>")
    h.append("</table><h3>Nodes: a hand calculation per socket</h3><p>Depth: the largest of 7.0, the bond (56.5 N per mm past a 2.0 lip: G/flex 650 at 12 MPa, x2), the side force's bearing (5.3 MPa across the layers) and the end moment's bearing on the resin "
             "(36.3 MPa). Wall: the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55 to 4.5. Indices: load / capacity (under 1 holds). Printed = a socket in the chassis or the keel.</p>"
             "<table><tr><th>node</th><th>socket</th><th>axial N</th><th>side N</th><th>moment N mm</th><th>depth</th><th>wall</th><th>floor from centre</th><th>bond</th><th>resin bearing</th><th>collar</th></tr>")
    for k in NODES:
        for nm, o, u in members(k):
            s = S[(k, nm)]
            h.append(f"<tr><td>{k}{' (printed: ' + PRINTED[k][9:] + ')' if k in PRINTED else ''}</td><td>{nm}</td><td>{s['axial']:.0f}</td><td>{s['side']:.0f}</td><td>{s['moment']:.0f}</td><td>{s['depth']:.1f}</td><td>{s['wall']:.2f}</td><td>{s['s0']:.1f}</td>"
                     + "".join(f"<td class='{'bad' if s[q] > 1 else ''}'>{s[q]:.2f}</td>" for q in ("bond", "bear", "collar")) + "</tr>")
    h.append("</table></div>")
    open(os.path.join(ROOT, "systems", "scout_v5.appendix.html"), "w").write("\n".join(h) + "\n")


def mass_cg(rows, M, skip=()):
    g, s = 0.0, np.zeros(3)
    for r in rows:
        nm = r["id"][len("scout_v5_"):]
        if nm in skip or nm.startswith(skip):
            continue
        m = M[nm]; c = m.center_mass if (m.is_watertight and abs(m.volume) > 1e-6) else m.bounds.mean(0)
        g += r["mass_g"]; s += r["mass_g"] * np.asarray(c)
    return g, s / g


if __name__ == "__main__":
    S = sockets()
    M = write(S); rows = entries(M, S, None)
    core = mass_cg(rows, M, skip=("cage_rods", "node_"))
    rec, log = frame_check(*core)
    S = sockets(rec["node_loads"])                                                # the sockets at their loads; the masses barely move: one pass
    M = write(S); rows = entries(M, S, rec)
    mass, cg = mass_cg(rows, M)
    chk = checks(S, M)
    print(f"Scout v5 concept: props {PROP_D} on hubs +-{HUB}, pad top z {PAD_T}, prop plane z {Z_PROP:.1f}, ring and roof z {ZR}, flats {FLAT:.0f}; cage {len(NODE_PARTS)} drawn nodes + {len(PRINTED)} printed sockets, {len(RODS)} rods")
    for k, (v, why) in chk.items():
        print(f"  {k:22} {v}  ({why})")
    for ln in log:
        print("  | " + ln)
    eu = max(rec["rods"].items(), key=lambda kv: kv[1]["euler"]); mo = max(rec["rods"].items(), key=lambda kv: kv[1]["moment"])
    worst = {q: max(S.items(), key=lambda kv: kv[1][q]) for q in ("bond", "bear", "collar")}
    print(f"  rods: Euler <= {eu[1]['euler']:.2f} ({eu[0]}), end moment <= {mo[1]['moment']:.0f} N mm ({mo[0]}; rod {ROD_M_CAP:.0f}); sockets: "
          + ", ".join(f"{q} <= {v[1][q]:.2f} ({v[0][0]} {v[0][1]})" for q, v in worst.items()) + f"; deepest {max(s['depth'] for s in S.values()):.1f}, thickest wall {max(s['wall'] for s in S.values()):.2f}")
    json.dump(dict(note="Scout v5 frame model (tools/scout_v5_shape.py frame_check): per node and member the worst axial, side force and end moment over the 35 g crash set and the landings; the sockets sized from it",
                   model=rec["model"], modes_hz=rec["modes_hz"], pin_jointed=rec["pin_jointed"], node_loads=rec["node_loads"], rods=rec["rods"],
                   cases=[dict(name=c["name"], deflection_mm=c["deflection_mm"], worst_node=c["worst_node"], touch=c["touch"], reactions=c["reactions"]) for c in rec["cases"]],
                   sockets={f"{k} {nm}": {q: (round(float(v), 3) if not isinstance(v, str) else v) for q, v in s.items() if q != "u"} for (k, nm), s in S.items()}),
              open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json"), "w"), indent=1)
    appendix(S, rec, chk, mass, cg, core)
    F = os.path.join(ROOT, "systems", "scout_v5.assembly.json")
    old = json.load(open(F)) if os.path.exists(F) else {}
    lo = np.min([m.bounds[0] for m in M.values()], 0); hi = np.max([m.bounds[1] for m in M.values()], 0)
    printed_g = sum(r["mass_g"] for r in rows if r.get("material") in ("PCTG", "TPU"))
    a = dict(name="Scout v5", title="Scout v5", artifact=old.get("artifact") or ARTIFACT, machine="scout_v5", order=-1, readme_view="iso", appendix="systems/scout_v5.appendix.html",
             timeline="tools/scout_v5_fit.py:timeline",   # the drone still, the head nodding: the close-ups below then show what they name
             views={"head": [[230.0, -105.0, 45.0], [116.0, 0.0, -6.0]], "under": [[150.0, -200.0, -190.0], [0.0, 0.0, -15.0]], "body": [[60.0, -150.0, 120.0], [-10.0, 0.0, 5.0]]},
             note=f"Scout v5, drawn prototypes on the concept layout (1 Dec, Spark: like the Overseer, one camera on the front on a tilt servo, a body that wraps round the electronics, as light as possible; nothing generated; the cage's structural layout first; "
                  f"a plain plug in a small holder, no latch): {lo[0]:.0f}..{hi[0]:.0f} x {lo[1]:.0f}..{hi[1]:.0f} x {lo[2]:.0f}..{hi[2]:.0f} mm, ~{mass:.0f} g (E; printed {printed_g:.0f} g), "
                  f"CG ({cg[0]:+.1f}, {cg[1]:+.1f}, {cg[2]:.1f}). Every printed part is a drawn make.py (PROTOTYPE, parts/scout_v5_lib.py, parts/scout_v5_head_lib.py); print-ready when its solid check and the assembly check pass. tools/scout_v5_shape.py",
             mass_budget_g=None, parts=rows)
    a["assembly"] = dict(                                                          # this tool's own: the paths, fasteners and order are tools/scout_v5_fit.py's
        fit_tol_mm3=0.5, generate=["tools/scout_v5_fit.py:generate"],
        note="1 Dec: interference between every pair; every part's way in, in the build's order; a tool or a finger to every fastener; the head's nod; the pack and its plug with the whole drone built (tools/scout_v5_fit.py).",
        fixed=[dict(part="scout_v5_horn", to="scout_v5_servo", how="its own centre screw, on the bench", why="the horn goes on the SG90's spline before the SG90 goes into the saddle", order=23),
               dict(part="scout_v5_horn", to="scout_v5_cradle", how="two of its small screws through the cradle's +y arm", why="it turns with the cradle from then on", order=28),
               dict(part="scout_v5_foot", to="scout_v5_keel", how="CA glue under the keel's four corners", why="TPU pads, no fastener", order=31)],
        contacts=[dict(a="scout_v5_chassis", b="scout_v5_fc", allow_mm3=280.0, why="the FC's mesh draws its own 4 mm standoffs at its four corners; the chassis' posts stand where they are (the board sits on grommets on the posts)"),
                  dict(a="scout_v5_horn", b="scout_v5_servo", allow_mm3=2.0, why="the horn's hub on the SG90's spline, 0.25 off the case on the spline's shoulder (the spline itself not drawn)")],
        mates=[dict(a="scout_v5_cradle", b="scout_v5_head_frame", fit="mate", why="the cradle turns about the SG90's axis beside the saddle")], paths=[])
    open(F, "w").write(json.dumps(a, indent=0, ensure_ascii=False) + "\n")
    print(f"  mass            ~{mass:.0f} g all up (E): printed {printed_g:.0f}, rods {next(r['mass_g'] for r in rows if r['id'].endswith('cage_rods')):.0f}; core {core[0]:.0f} g")
    print(f"  balance         CG ({cg[0]:+.2f}, {cg[1]:+.2f}, {cg[2]:.1f}); the thrust centre (0, 0): {math.hypot(cg[0], cg[1]):.2f} off (move PACK_X)")
    for r in sorted(rows, key=lambda r: -r["mass_g"])[:10]:
        print(f"    {r['mass_g']:6.1f} g  {r['name'][:80]}")
    print("  written: systems/scout_v5.assembly.json, .cage_loads.json, .appendix.html, parts/scout_v5_*/part.stl")
