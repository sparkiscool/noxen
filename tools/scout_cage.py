"""Scout cage v21, the half cage (8 Nov, Spark: "why are we still keeping the lower half of the cage, it provides little value as the
bottom shape for the funnel already had plenty of material ... get rid of any ongoing full cage and focus on the new half cage design";
the Overseer's brief the same day: a half cage is fine, it protects the top: the electronics, the camera, the props; the bottom has the
base units). v20 (the light funnel cage, 39 rods and 4 ties in 17 printed structures) kept v19's skids; v21 drops them with their
A-frames, verticals, braces, skid nodes and TPU feet: the Scout lands on the nose and tail units' runners, the funnel covers the belly.
What is left is the top: the ring, the ridge with its waist hoop, the nose window, the nose and tail rods into the units, and at each
side one knee node under the ring's side mid (S0 / S1, at x 0 between the discs, under the plate's height) that holds the ring's side
to two arm-tip clips: a leg up to the side mid, a fan to the two ring corners of that side, and the two ties in from the clips.
31 rods (2 printed bridges) in 15 printed structures, 4 ties, 4 clips. A closed shell over the top of 3.0 carbon rods in printed PCTG
nodes, its bottom declared open. Drone frame = seat frame (x nose, y left, z up).
What sets the size, and only this:
  prop     every rod >= 12 from the four swept discs (r 44.45 + 4, z 41.2 +- 4): a rounded square of half-width 114.6 with corner
           arcs; the ring is the octagon tangent to it, flats at |y| 115, corner chamfers on x + y = 193.7. The rods stay out of the
           discs' plan too (disc_shadow; a 3.0 rod across a disc's inflow or wash costs thrust, E: a 90 mm rod is 4 % of a disc's area):
           only the last 51 mm of the two rear ridge rods and the four clip ties (under the arm tips, 25 under the disc) cross a plan
  nose     the camera just ahead of the front discs, 30 deg up (lens (130, 0, 38); 4 Nov, Spark: close-ups and ceilings): the nose flat
           at x 136, the window between the dipped front nodes (z 17) and the ring (z 58), nothing in the 89 x 73 deg view
  tail     the tail electronics sit on edge in the tail unit's bay over the tail runner (4 Nov, Spark: into the printed base): nothing
           behind the plate's tail but the tail node, so the tail flat comes in to x -116, the least the rear discs' 12 mm keep-out allows
  roof     one ring at z 58 is both the prop keep-out ring and the roof's edge, the roof a ridge of three nodes at z 70 (a 12 dome) with
           a triangle to the window's top and to the tail flat, and the waist hoop to the ring's side mids (the one transverse line that
           passes between the four discs). The roof's side panels are declared openings (ring to ridge, 70 x 110): a flat ceiling
           touches the ring and the ridge first at any roll under 46 deg and any pitch (the ring stands 12 outside and 13 above every
           disc edge), so only a poker can reach a disc through them
  sides    the side flats are planes at |y| 115, 12.4 outside every disc in plan, so the knee and its leg and fan stand in them at any
           height: the knee at z 12 (6.5 under the plate's underside, level with the clip roots, so the ties run level under the arm tips; at z 18 the leg is
           40 long and merges into a printed bridge, MERGE_MM). Without the knees the ring hangs on the four unit rods alone: 26 mm and
           2.6 N m over the socket's 2.0 in a side crash (8 Nov frame model); the leg alone 13.7 mm and 2.02 N m; with the fan 13.0 mm,
           1.86 N m. The yoke instead of the clips (a rod in at x 0 to the nose unit's side) put 2.9 N m on that rod's sockets
  bottom   open (the half cage): the Scout lands on the base units, the nose and tail runners' seat rims at z -44.3 (184 x 66.8,
           BASE: the frame model's contact points there, stiff to the core); the whole shell stays above z 0 over the funnel's wall
           tops (z -4.3) in every state of the descent: nose and tail bottom nodes at z 8 / 10 in the units, the window sill at z 17,
           the knees at z 12
  funnel   nothing of the cage inside the funnel's walls when seated or during the +-28 / +-20 descent (tools/seat_check.py)
  shell    closed over the top, mirror-exact, declared openings: the bottom (in planar pieces), the nose window, the roof panels
2 Dec (Spark: archive the old designs): the Scout v21 command line (the checks, the funnel descent, the cut list, the writes into
systems/scout.assembly.json) went to archive/tools/scout_cage.py with the old Scouts; what is left is the cage data and geometry that
tools/scout_v5_shape.py and tools/scout_v5_stress.py load as the frame model's starting cage (tools/scout_cage_loads.py).
"""
import json, math, os, sys
import numpy as np, trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

ZR, ZF, ZS, ZKN = 58.0, 17.0, 70.0, 12.0          # the ring (prop keep-out and roof edge), the dipped front nodes, the roof ridge, the side knees
XN, XT, YS, C = 136.0, -116.0, 115.0, 193.7          # nose flat, tail flat, side flats, the corner chamfer line |x| + |y| = C
NODES = {
    "P0": (XN, C - XN, ZF), "P7": (XN, -(C - XN), ZF),                                                         # front nodes, dipped: the window's bottom corners
    "R0": (XN, C - XN, ZR), "R7": (XN, -(C - XN), ZR),                                                         # front nodes, roof: the window's top corners
    "P1": (C - YS, YS, ZR), "PM0": (0.0, YS, ZR), "P2": (-(C - YS), YS, ZR), "P3": (XT, C + XT, ZR),             # the ring, left half (nose -> tail); PM0 the side flat's mid (the hoop's foot, the leg's top)
    "P4": (XT, -(C + XT), ZR), "P5": (-(C - YS), -YS, ZR), "PM1": (0.0, -YS, ZR), "P6": (C - YS, -YS, ZR),       # right half
    "RF": (70, 0, ZS), "RM": (0, 0, ZS), "RB": (-70, 0, ZS),                                                   # roof ridge; RM the hoop's apex
    "S0": (0.0, YS, ZKN), "S1": (0.0, -YS, ZKN),                                                               # the side knees (v21): under the side mids, in the side flats' planes, between the discs
    "NB": (114, 0, 8), "TB": (-112, 0, 10),                                                                    # nose and tail bottom nodes over the wall tops, printed into the nose and tail units (PRINTED)
}
BASE = {"G0": (93.5, 33.4, -44.3), "G1": (-90.5, 33.4, -44.3), "G2": (-90.5, -33.4, -44.3), "G3": (93.5, -33.4, -44.3)}   # what the Scout lands on: the runners' seat rim corners (parts/scout_units_lib: CX 1.5, SEAT_L 184, SEAT_W 66.8, SEAT_Z -44.3; the frame model's contact points, stiff to the core)
RODS = [("R0", "P1"), ("P1", "PM0"), ("PM0", "P2"), ("P2", "P3"), ("P3", "P4"), ("P4", "P5"), ("P5", "PM1"), ("PM1", "P6"), ("P6", "R7"), ("R7", "R0"),   # the ring at z 58 (the roof's edge), side flats in two
        ("P0", "R0"), ("P7", "R7"), ("P0", "P7"),                                                              # the window's posts (printed bridges) and sill (z 17, under the view)
        ("RF", "R0"), ("RF", "R7"), ("RF", "RM"), ("RM", "RB"), ("RB", "P3"), ("RB", "P4"),                     # the ridge: a triangle to the window's top, the spine in two, a triangle to the tail flat
        ("RM", "PM0"), ("RM", "PM1"),                                                                          # the waist hoop: ridge mid to the ring's side mids, between the discs (5.65 from their edges in plan, 19 above)
        ("NB", "P0"), ("NB", "P7"), ("TB", "P3"), ("TB", "P4"),                                                # nose and tail bottoms to the units' printed nodes
        ("PM0", "S0"), ("PM1", "S1"),                                                                          # the side legs (v21): side mid down to the knee, 46
        ("S0", "P1"), ("S0", "P2"), ("S1", "P6"), ("S1", "P5")]                                                # the side fans: knee to the ring's corners on that side (in the side flat's plane, 12.4 from the discs)
TIE_ROOTS = {"A0": (62, 62, 12.0), "A1": (-62, 62, 12.0), "A2": (-62, -62, 12.0), "A3": (62, -62, 12.0)}      # clips under the four arm tips (the motor's M2 screws), z 12 under the plate (4 Nov run 1: at 17 the collar's top was sheared by the plate; 8 Nov v21: at 13.5 the level tie's collar ran along under the plate and lost 6 % to its keep-out, clear from 12.5)
PRINTED = {"NB": "scout_nose_unit", "TB": "scout_tail_unit"}   # cage nodes printed into a unit bolted to the plate
TIES = [("A0", "S0"), ("A1", "S0"), ("A2", "S1"), ("A3", "S1")]   # 3.0 rods: from each arm-tip clip in under the disc to that side's knee (v21; v20 down to the skid ends), level at z 12, 25 under the disc
NODE_CLEAR = 20.0                                              # a rod passing a node it does not end at keeps its axis this far from the centre (a screen: the node library checks every collar exactly)
MERGE_MM = 45.0                                                # two nodes closer than this are one printed structure (5 Nov, Spark: "if any two nodes are too
BRIDGES = [(i, j) for i, j in RODS if np.linalg.norm(np.array(NODES[i], float) - np.array(NODES[j], float)) <= MERGE_MM]   # close together ... make that into
#   one structure, the same all across the scout"): the rod between them is printed PETG (a bridge), its two sockets are gone. At 45 (8 Nov,
#   Spark: "the nodes are super long") only the window posts P0-R0 / P7-R7 (41) merge. Frame model with the bridges as PETG O8: mass a wash
#   (a bridge O8 weighs what the rod, its two collars and the engine's material behind them did, +-1 g a pair).


def _groups():
    """the printed structures: nodes joined by bridges (union-find), the rest single; PRINTED nodes left out"""
    par = {k: k for k in NODES}
    def f(x):
        while par[x] != x:
            par[x] = par[par[x]]; x = par[x]
        return x
    for i, j in BRIDGES:
        par[f(i)] = f(j)
    out = {}
    for k in NODES:
        if k not in PRINTED:
            out.setdefault(f(k), []).append(k)
    return [tuple(sorted(g, key=list(NODES).index)) for g in out.values()]


GROUPS = _groups()
GROUP_OF = {k: g for g in GROUPS for k in g}
RODS_CARBON = [r for r in RODS if r not in BRIDGES]


def group_id(g):
    return "scout_cage_node_" + "_".join(k.lower() for k in g)


OPEN = [dict(ring=["NB", "P0", "S0"], what="bottom (the half cage: the base units and the funnel below), nose end"),   # every ring planar (system_check projects a ring onto one plane: a bent pentagon left sliver gaps along its folds, 8 Nov)
        dict(ring=["NB", "S0", "S1"], what="bottom, the belly between the knees, nose half"), dict(ring=["NB", "S1", "P7"], what="bottom, nose end"),
        dict(ring=["TB", "S0", "S1"], what="bottom, the belly between the knees, tail half"), dict(ring=["S0", "P3", "TB"], what="bottom, tail end"), dict(ring=["S1", "TB", "P4"], what="bottom, tail end"),
        dict(ring=["P0", "R0", "P1"], what="side, front left: under the ring between the window post and the fan"), dict(ring=["P0", "P1", "S0"], what="side, front left"),
        dict(ring=["S0", "P2", "P3"], what="side, rear left: under the ring behind the fan"),
        dict(ring=["P7", "R7", "P6"], what="side, front right"), dict(ring=["P7", "P6", "S1"], what="side, front right"), dict(ring=["S1", "P5", "P4"], what="side, rear right"),
        dict(ring=["P0", "R0", "R7", "P7"], what="nose window: the camera's view"),
        dict(ring=["P1", "PM0", "RM", "RF"], what="roof, front left panel: ring to ridge; a flat ceiling touches the ring and the ridge first"), dict(ring=["R0", "P1", "RF"], what="roof, front left corner"),
        dict(ring=["RM", "PM0", "P2", "RB"], what="roof, rear left panel"), dict(ring=["P2", "P3", "RB"], what="roof, rear left corner"),
        dict(ring=["P6", "PM1", "RM", "RF"], what="roof, front right panel"), dict(ring=["R7", "P6", "RF"], what="roof, front right corner"),
        dict(ring=["RM", "PM1", "P5", "RB"], what="roof, rear right panel"), dict(ring=["P5", "P4", "RB"], what="roof, rear right corner")]
MOTORS = [(54.1, 54.1), (-54.1, 54.1), (-54.1, -54.1), (54.1, -54.1)]
R_DISC, Z_DISC = 44.45 + 4.0, (37.2, 45.2)
LENS, TILT, HFOV, VFOV = np.array([130.0, 0.0, 38.0]), math.radians(30.0), math.radians(44.5), math.radians(36.5)   # lens and tilt: tools/scout_meshes.CAMERA_LENS / CAMERA_TILT (30 deg up, 4 Nov)
CAM_F, CAM_U, CAM_R = np.array([math.cos(TILT), 0, math.sin(TILT)]), np.array([-math.sin(TILT), 0, math.cos(TILT)]), np.array([0, 1.0, 0])


def seg_pts(a, b, n=60):
    a, b = np.array(a, float), np.array(b, float)
    return a + (b - a) * np.linspace(0, 1, n)[:, None]


def disc_dist(p):
    best = 1e9
    for mx, my in MOTORS:
        dr = max(0.0, math.hypot(p[0] - mx, p[1] - my) - R_DISC)
        dz = max(0.0, Z_DISC[0] - p[2], p[2] - Z_DISC[1])
        best = min(best, math.hypot(dr, dz))
    return best


def in_view(p):
    d = p - LENS; f, r, u = d @ CAM_F, d @ CAM_R, d @ CAM_U
    return f > 0 and abs(math.atan2(r, f)) < HFOV and abs(math.atan2(u, f)) < VFOV


def all_nodes():
    return {**NODES, **TIE_ROOTS}


def disc_shadow(rods=None, ties=None):
    """rod length whose plan projection lies inside a disc (over it in the inflow or under it in the wash): what a rod costs in thrust
    (8 Nov, Spark: material near the props takes thrust). (total mm, [(rod, mm in shadow)]). The ties under the arm tips are under the
    plate's arms anyway."""
    P = all_nodes(); tot = 0.0; which = []
    for i, j in (RODS if rods is None else rods) + (TIES if ties is None else ties):
        pts = seg_pts(P[i], P[j], 200); L = float(np.linalg.norm(np.array(P[j], float) - np.array(P[i], float)))
        inside = np.zeros(len(pts), bool)
        for mx, my in MOTORS:
            inside |= np.hypot(pts[:, 0] - mx, pts[:, 1] - my) < R_DISC
        if inside.any():
            tot += L * inside.mean(); which.append((f"{i}-{j}", L * inside.mean()))
    return tot, which
