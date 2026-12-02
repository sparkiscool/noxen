"""Scout v4 frame and probe base, ONE body (24 Nov, Spark: "merge the probe base (tape measure probe mount) and the drone's body into ONE
single printed part. Keep every part installable and serviceable (probe, arms, cage, battery mechanism, electronics); optimise the merged
part for the loads of the arms, half cage and probe"): the probe's turret (parts/scout_v4_probe_turret, retired as a print with its 4 M3
and their inserts) is this frame now. Its drawn attachments (parts/scout_v4_probe_turret_lib.py bodies(merged=True): the spool's two axle
bosses, the N20's face plate, cheeks, two press rails (no screws) and tip bearing, the roller's guides and leaf pocket, the drum's wall, the throat, RM's four rod
collars) stand on and over the deck; the room between them and the deck (the turret's O72 drum to z 67, the throat's to its seat at z 73)
is generated with the frame's. What goes in, in order (systems/scout_v4.assembly.json paths, each cut through the room: SPEC
assembly_paths, and rider_cuts for what rides on the spool), each out the same way with the cage on and every board in place:
the boards, then from below with the receiver off the 12 T pinion into its bay and the N20 (up 10.5 behind its seat, then forward: its
shaft through the face plate, pressed through the pinion and into the tip bearing's close-fit bore); from above the roller in from
behind (-x) through the spool's bay and out along its guides (free fit), the spool with its cable coil and the blades' ends in from behind
(level under RM-RB's collar, then down 0.85 over its last 7 mm: over the N20's face plate and the gear's bay), its M3 x 50 axle in from
-y (nyloc at +y, both ends' tools cut); the blades up the throat. The drum's wall is a U open to -x here (the coil's way in; a closed
ring on the bench turret).
Print (24 Nov): the right way up, build +z (was deck-top down): with the turret 48.5 over the deck top there is no flat face to lay on
the bed, the part stands on the nose and tail blocks' bottoms (z -13) and on supports under the deck (z 9.6) and the arms (z 8.5);
178.6 x 178.6 x 86.0 in the A1 mini's 180 cube, one piece. The layers are the deck's as before (thrust, torque and the arms' bending
in-layer); the sockets' crowns point +z (SockUp).
Grid: h 2.3 (was 2.0): 80 x 80 x 40 = 256,000 cells; at 2.0 the 86 tall box is 96 x 96 x 48 = 442,368, over the engine's 300,000.
The deck as the run models it (24 Nov, the design chat: the model is never thicker than the print; audit cell_thick): its underside is
DECK_Z 17.6 over the Radxa and the leads (6.9 = 3 cells, was 6.0 and 6.5 drawn and 6.9 in the run), and every ceiling that cannot come
down (the FC's window, the Radxa's USB-C and HDMI pockets) is raised until its cells round down (deck_ceiling: 22.0 and 19.7).
Probe loads (each its own case): the head-first crash on the throat's seat (systems/scout_v4.head_load.json); the mast's fold moments
there (probe lib FOLD_NM); the parked head's 35 g side crash with its CG's moment up to the fold; the N20's shaft pressed through the
pinion (50 N on the tip bearing); the N20's stall both ways (S.SPOOL_STALL 611 N mm at the spool: the tape's 44 N at the hub's tangent, the
mesh's 38 N across and 14 N apart at the 40 / 12 pitch point, on the axle bosses, and its equal and opposite on the N20's tip bearing and
its two rails; winding in on the parked head the tape's 44 N is on the seat too); the roller's leaf on the full coil; the parked
head, the spool with its blades and cable, the N20 and the roller as carried masses in every whole-drone case; RM's four rods.
Not a case (named, no force without the walls' stiffness): the axle's nyloc run in until the two walls close their 0.8 on the spool.
Before 24 Nov: Scout v4 frame, ONE body (9 Nov, Spark: "design the whole thing including the thing the battery latch bolts onto as one body and make
sure the motor isnt going to fracture and snap off like it did on the overseer arms"): the deck, the four arms, the motor pods, the side
lugs and the base (the yokes the battery mechanism's 4 M3 bolt up into, the nose block, the flow sensor's pod, the tail tray) in one
PCTG print. It replaces scout_v4_frame + scout_v4_base_nose + scout_v4_base_tail (and their 12 deck bolts).
Fit: inside |x|, |y| <= 89.3 (tools/scout_v4_shape.BED, the A1 mini's 180 less 1.4): the pods' room r 15 at +-74.3, and the nose and
tail sockets moved in to x +-75.5 so their collars (13 toward NB / TB) end at 89.2. No nose bay: the FC, the Radxa, the XR2 and the DRV8833
moved under the deck over the receiver (tools/scout_v4_shape.py write()).
Layers: the deck top and the four motor pads' tops are one face at z 24.5,
so each pad and its arm are printed in the same layers: thrust, torque and the arm's bending all run in-layer from the pad into the arm
(the Overseer v9 arms broke under thrust at 0.30 printed flat, where the pad sat on a tall web: the joint under it was loaded across the
layers; here there is no layer seam between a pad and its arm). The drawn pad is the deck's 6 thick (O28, M2 x 8.5 that come with the
motor: 6 + 2.5 into its base), with room under it to z 8 (z 2 at the arm's root) for the engine to gusset it in the same layers.
Drawn (attachments only): the motor pads (4 x M2 on 12 x 12, O8 centre), the battery mechanism's 4 O10 insert bosses (M3 x 5.7 up from
below, on the receiver's top z 9.6), the turret's 4 O10 insert bosses (M3 from the top), the FC's 4 O8 posts (M3 inserts, the FC on
grommets under them, component side up) and the Radxa's 4 O8 posts (M2.5 inserts), the tape lands of the UBEC (over it, in its pod under the tail tray),
the XR2 and the DRV8833 (over them) and the flow sensor (over it, open below), the 8 rod sockets (DN BN DT BT DS0 BS0 DS1 BS1).
Cuts: the receiver's box under the yokes, the boards (their meshes + the fit gap), their plugs and their ways in from below (assembly paths), the props' discs + 12, the motors and their screws' drivers
from below, the turret above the deck, its N20's pocket and its gear's slot, the bolt holes, the rods beyond the mouths.
Support: the battery mechanism's 4 bolts (the receiver, the cartridge and the pack, 266.5 g, hang there; everything else is carried
to them).
Loads (each its own case), the motors from EMAX's ECO II 2004 table (dimensions.md: KV open, sized for the 3000KV, the highest thrust on
4S: 1090 g at 30.2 A with the Gemfan SL5125 at 16 V; x (16.8 / 16)^2 = 1.20 kg = 11.8 N on a full pack):
  flight, per motor: full thrust x 1.5 (DYN: punch-outs reach full thrust in ~50 ms and the ESC's rpm overshoot and the 3-blade's
    blade-pass at 1.4 kHz ride on it; with the flight class's own 4.0 the pad is checked at 6 x the full thrust) with the torque
    reaction at peak current (Kt = 60 / (2 pi KV) = 3.2 mN m / A, 40 A bursts = 0.13 N m) both ways, each with a nicked prop's rotating
    imbalance (0.02 g lost at r 60 at 28,700 rpm: m e w^2 = 11 N in the prop plane) along and across the arm;
  crash, per motor: a prop strike (the rotor stopped on a cage rod: the SL5125's polycarbonate blade root carries ~0.6 N m before it
    breaks, so 1.0 N m about the shaft with the 17 N blow at the blade's r 60 in the prop plane, both ways) with full thrust;
  the whole drone in 35 g crashes (14 directions) and flight 4 g / 2 g x / 2 g y / landing 6 g: every carried mass at its CG on its own
    attachments at once (motors + props, the probe, FC, Radxa, UBEC, XR2, DRV8833, flow), the body's own inertia with them;
  the ground hit on the receiver's feet (2 m g h / 15 mm from 0.6 m: 80 g on everything the 4 bolts carry);
  the head-first crash (the parked head is the highest point: 261 N down the throat, the frame model);
  the 8 sockets' frame-model forces (systems/scout_v4.cage_loads.json).
The motor's forces enter through its 4 screws (each a column of the pad round its screw: the head under the pad, the motor's base on
it), split rigidly from where they act (the prop plane for thrust, imbalance and the strike's blow)."""
import os
import numpy as np, trimesh
from topo import Part
from topo.part import man
from topo import fit as FIT
from parts.scout_v4_units_lib import (S, ASM, box, cyl, along, U, unit, socks_of, socket_cases, socket_bodies, disc_cuts, region_top, region_bot,
                                      check_collars, rigid_split, SockDown, SockDown6, BraceSock, REC_BOLTS, DZ0, DZ1, DRONE_G, G, HIT_N, M3_INS, M3_CLR,
                                      M25_INS, BOSS_R, DIRS14, FLIGHT, ins_hole)
import parts.scout_v4_probe_turret_lib as TUR

SPEC = dict(h=2.3, gen_cm3=160.0, max_worst=0.3,   # 24 Nov: no build_pitch (0.38 changed nothing: the surface of 256,000 cells is capped at 6 x per cell, 0.383, either way); the refusals were the estimate summing the gate and the export (topo/audit.py build_estimate)
              # 24 Nov (one body with the probe base): h 2.0 -> 2.3 (256,000 cells; 442,368 at 2.0), the frame's 130 + the turret's 28 cm3
            assembly_paths=[f"scout_v4:{n}" for n in ("FC up onto its posts", "XR2 up onto its land", "DRV8833 up onto its land", "Radxa up onto its posts",
                                                      "UBEC up into its pod", "flow sensor up into its pod",   # 15 Nov: the boards' ways in, cut (topo/paths.py)
                                                      "pinion up into its bay", "N20 up behind its seat and forward", "N20's shaft down behind its seat", "N20's shaft into the tip bearing",
                                                      "roller in from behind", "spool in from behind")])   # 24 Nov: the probe's (the spool's M3 x 50 axle and its tools are drawn cuts)
BLK_Z0 = -13.0                                     # 24 Nov: the nose and tail blocks' room 1 deeper (was -12): the room is then 86 tall and the h 2.3 grid, centred on it, has a
                                                   # cell face at 18.5: the deck 18.5..24.5 was 3 cells (modelled 6.9, built 6.0: DECK_Z since). At -12 it was 2 cells (4.6) and the
                                                   # room filled solid read 0.42 in the Radxa front post's tighten case beside the N20's pocket (0.292 at h 2.0, 3 cells)
DECK_Z = round(DZ1 - 3 * SPEC["h"], 3)               # 24 Nov: 17.6, the deck's underside where a ceiling can come down to it: 3 cells of the run's grid (6.9), the print as modelled
BOARD_PATHS = 6                                    # the first of them are the boards' (ways_in: swept out the fit gap round each)
# 14 Nov, the fold of the bolt forks (rounds 7 / 7b, run of 8f97d87, scout_v4_frame_vl): 189.3 g, solid PASS, worst 0.211 (6 g landing on the
# nose bolts only), every motor case <= 0.20 in-layer / 0.17 across; latch v7's keep-out cut, the flow sensor forward, the boards on the grid.
# Rounds 1-6 (12-13 Nov) on the D / B cage: 0.46-0.83 from 150 g to 300 g, BT-TB's 550 N climb over the receiver's tail edge the floor   # E: the old frame's 36 + the units' 24 + 20, less the 12 deck bolts' pairs of bosses and the nose bay; PCTG at the nodes' 0.3
# 10 Nov (the NODES stream's socket-depth rule, units_lib.socket_depth): DN / DT 13.5 and BN / BT 11.5 deep (their 645 / 528 N), taken
# behind the standard floor (the mouths stay inside the 180; those 4 rods 3.5 / 1.5 longer), DS / BS 7.0 (their mouths 3 nearer).
# 10 Nov, run 186 (60 cm3, 18 % of the room): FAIL 1.515 (BN-NB 528 N), 117 g; the result read what the room filled solid thinned
# uniformly to the budget predicted (0.261 / 0.177 = 1.48): this many separate load paths leave the layout little to gain over
# uniform. Budget 60 -> 120 and the nose block |y| 26 -> 34 as the tail tray (the BN socket's room: 100 alone thinned to ~1.0), arms' room 26 -> 32 wide (motor 1's root 1.25 in-layer), the lugs' room x +-20 -> +-28
# (BS1-S1 1.28 across the layers: the lug bends as a column), the FC posts' clear ring r 6.5 -> 7.5 (one post off the main body).
# 11 Nov, run of a093523 (solid check PASS, 222.9 g): FAIL 0.821 ACROSS at BS0-S0 (175 N out along y at z -8.8, 33 under the deck: the lug
# x +-28 could only hang from the deck and bend across its layers), motors 0.35-0.65 in-layer, 0.25-0.55 across; the beta-4 check read
# 0.54 and the room thinned uniformly ~0.56: the layout gains nothing over uniform here. The lugs' wedge runs the receiver's length
# (a plate at the socket's height carries the pull along x in its layers to the nose and tail) and the budget 140 -> 180.
# Run of 071cc14: 274.1 g, solid PASS, FAIL 0.481 (motor 4's root; sockets <= 0.41 across, 0.40 in-layer): arms' root room 32 -> 48, 180 -> 200.
POD_R, POD_T, POD_ROOM = 14.0, 8.0, 15.0             # 11 Nov: pad 6 -> 8 (motors 0.29-0.53 in-layer, 0.33-0.39 across in run a25e31d); M2 x 10 screws
ARM_W0, ARM_W1 = 48.0, 30.0                         # the arms' room across, at the root and at the pod. 11 Nov, run of 071cc14 (274.1 g, 0.481): every
                                                   # pod's flight case worst at its root by the deck's corner (0.29-0.48 in-layer), each arm one ~10 wide bar
                                                   # in a 32 room: 48 at the root (was 32) lets the root spread into a V in its layers
POD_Z0 = DZ1 - 12.0                                 # 12 Nov (the design chat: <= 160 g, every fail by geometry): the arms' room a 12 deep band in the deck's layers,
                                                   # root to pod (was down to z 2 / 8): thrust bends a plate in its layers (a 10 x 34 section reads ~0.1 by hand), no
                                                   # web hung under the pad (run of 4b95423: motor 3 0.386 ACROSS at z 13.7 under its pad)
ARM_Z0 = POD_Z0 = DZ1 - 16.0                        # 13 Nov (variant vb of the round va / vb / vc): a flat 16 deep band, root to pod: 159.0 g, solid PASS, worst 0.59
                                                   # (BS0 compression across), every motor case <= 0.44, the engine's hold kept; the 12 band (va) 0.81 and the haunch at
                                                   # gen 130 (vc) 0.46 at 196 g. Was a haunch to z 6 at the root (0.83 across where its bottom chord met the body)
LATCH_V7 = True                                    # 14 Nov (the swap design chat): latch v7's Scout set (parts/latch7/result.json "scout_keepout": its receiver
                                                   # room, carrier and cap, the cartridge's path down, the lowered plug's tabs and its leads out the lead end) as
                                                   # the frame's keep-out in place of the receiver v3 box; the receiver's room x -48.3..63.1
FLOW_LO = None                                     # the flow sensor's low corner (x, z) when moved (it is 16 x 22.6 x 6.5 turned): None = its placed mesh
LANDING_ONE_END = True                             # the box's keys can hold one end only while a Scout slides down an end wall: 6 g on the nose bolts / the tail bolts
BRACES, BRACE_IN, BRACE_LO, BRACE_ROOM = False, 20.0, (42.0, 42.0, -8.0), 9.6   # the under-arm braces (off by default): the upper socket BRACE_IN
                                                   # inboard of the motor along the arm at the room's bottom, the lower at (+-x, +-y, z); room r round the rod
END_NODES, SIDE_NODES, TUBE_NODES = ("BN0", "BN1", "BT0", "BT1"), ("SA0", "SB0", "SA1", "SB1"), ()   # the frame's end sockets; those holding a 6 mm tube (6.2 bore, units_lib.SockDown6)
REC_SUPPORT = "insert"                              # 13 Nov round 5 (insert at 170 / 185 / 200: 246.7 / 265.5 / 284.2 g, 0.306 / 0.308 / 0.281)
                                                   # the battery bolts' support: "face" the boss's clamped bottom 1.5; "insert" with the insert's 6 mm
                                                   # bore lining (13 Nov: BT-TB's floor sits 3.6 over the face region's top, by the tail boss)
SIDE_Y1, FRONT_Z0 = 40.0, None                      # the rooms beside the receiver: out to |y| SIDE_Y1 (within the funnel's 55 deg profile); FRONT_Z0: their front
                                                   # part (x 20 to the nose block) down to that z (None: not)
                                                   # (12 Nov smoke: room filled solid 0.185 at motor 4's root with the 12 band)
PAD_T = 2.5                                         # the drawn motor seat: the pad's top skin (the motor's base on it); the 4 screw bosses the pad's depth
LUG_Y1 = 64.0                                      # the lugs' room: out to y 64 at the deck (9 Nov), along the receiver's whole length (11 Nov)
# the motor (EMAX ECO II 2004 3000KV, the table above; dimensions.md open item 19: the KV)
T_MAX, DYN, Q_PEAK, F_IMB, Q_STRIKE, F_STRIKE = 11.8, 1.5, 130.0, 11.0, 1000.0, 17.0   # N, -, N mm, N, N mm, N
M2_PATTERN = 6.0                                   # 12 x 12, 4 x M2
ROOT = S.ROOT
GAP = FIT.gap("slide")                              # 0.25: a bought board's drawn clearance to the frame (systems/fit_table.json)


class SockUp(SockDown):
    """SockDown printed the right way up (24 Nov: the one body with the probe base prints build +z): the crown points +z"""
    BUILD = (0.0, 0.0, 1.0)


class SockUp6(SockDown6):
    BUILD = (0.0, 0.0, 1.0)


def bounds(pid):
    return trimesh.load(os.path.join(ROOT, "parts", pid, "part.stl"), force="mesh").bounds


def probe_mass_cg():
    """the probe's mass (assembly rows) at its CG from the shape design (tools/scout_v4_shape.probe(), mast()), not from the parts'
    generated meshes: a probe part's result landing must not change this setup (9 Nov: run 180 was superseded by the cradle's)"""
    m = dict(S.probe()); m["probe_mast_a"], m["probe_mast_b"] = S.mast()
    g, s = 0.0, np.zeros(3)
    for k, t in m.items():
        pid = "scout_v4_" + k
        if pid not in ASM:
            continue
        mg = ASM[pid]["mass_g"]
        c = t.center_mass if (t.is_watertight and abs(t.volume) > 1e-6) else t.bounds.mean(0)
        g += mg; s += mg * np.asarray(c)
    return g, s / g


def hull_pts(pts):
    return man(trimesh.convex.convex_hull(np.array(pts)))


def funnel_room():
    """the room the walls-in funnel leaves (tools/scout_v4_shape.zmin_walls_in + 2), in 1 mm steps along x"""
    xs = np.arange(-S.BED - 1.0, S.BED + 1.0, 1.0)
    return U([box(x, x + 1.0, -S.BED - 1, S.BED + 1, min(S.zmin_walls_in(x), S.zmin_walls_in(x + 1.0)) + 2.0, DZ1 + 1.0) for x in xs])


def latch_keepout():
    """latch v7's Scout keep-out meshes (drone frame) and its receiver room's bounds"""
    k = __import__("json").load(open(os.path.join(ROOT, "parts", "latch7", "result.json")))["scout_keepout"]
    ms = [man(trimesh.load(os.path.join(ROOT, v["mesh"]), force="mesh")) for n, v in k["items"].items()]
    return U(ms), k["items"]["receiver_room"]["lo"], k["items"]["receiver_room"]["hi"], k["items"]["leads_out_E"]


def flow_bounds():
    if FLOW_LO is None:
        return bounds("scout_v4_flow_mtf_02p")
    x, z = FLOW_LO
    return np.array([[x, -11.3, z], [x + 16.0, 11.3, z + 6.5]])


def grid_snap(lo, hi, bb, h):
    """[lo, hi] grown out to the run's cell boundaries (topo.Part's grid: pad 1, a multiple of 8 cells, centred on the room's box), per axis
    (14 Nov: a cut face part-way into a cell leaves the layout's last cell and the exact cut 0.3-1.7 apart, a stair-stepped torn web at the
    window over the boards, the design chat on vh)"""
    blo, bhi = np.asarray(bb[:3], float), np.asarray(bb[3:], float)
    n = np.ceil((bhi - blo) / h).astype(int) + 2; n = (np.ceil(n / 8) * 8).astype(int)
    o = 0.5 * (blo + bhi) - n * h / 2.0
    return o + np.floor((np.asarray(lo) - o) / h) * h, o + np.ceil((np.asarray(hi) - o) / h) * h


def deck_ceiling(z, bb, h, tol=0.02):
    """a ceiling at z under the deck top (DZ1), raised if the run's grid (grid_snap's) would model the plate over it thicker than it is
    drawn: to just over the lowest cell centre the plate holds, so the cells round down (24 Nov, audit cell_thick: the model is never
    thicker than the print; the 3.5 over the FC's window was 2 cells of 2.3 = 4.6, read 0.58 of the print's bending stress)"""
    n = int(np.ceil((bb[5] - bb[2]) / h)) + 2; n = int(np.ceil(n / 8) * 8)
    c = 0.5 * (bb[2] + bb[5]) - n * h / 2.0 + (np.arange(n) + 0.5) * h
    c = c[(c > z) & (c < DZ1)]
    return float(z) if len(c) * h <= (1.0 + tol) * (DZ1 - z) else float(c[0] + 0.05)


def board_keepout(pid, g=None):
    """a bought board's body as the assembly check reads it (its placed mesh), grown by the fit table's slide gap: moved +-g along x and y
    and +g up (its way in, below it, is the declared assembly path's sweep)"""
    g = GAP if g is None else g
    M = man(trimesh.load(os.path.join(ROOT, "parts", pid, "part.stl"), force="mesh"))
    return U([M.translate(list(d)) for d in ((0, 0, 0), (g, 0, 0), (-g, 0, 0), (0, g, 0), (0, -g, 0), (0, 0, g))])


def ways_in(extra=0.08):
    """the boards' ways in (SPEC assembly_paths: each board pulled straight down out of its seat), swept exactly (topo/paths.sweep, no
    growth) from the board's mesh moved out GAP + extra in 16 directions across the pull (0.33: at a box's corner the preview read 0.874 of the offset): the
    declared path's own cut grows by a 12-segment sphere, 0.2415 of the 0.25 at a corner, and the assembly check read the faces 0.241 off (tight)"""
    from topo import paths as PATHS
    out = []
    g = GAP + extra
    for ref in SPEC["assembly_paths"][:BOARD_PATHS]:
        p, a = PATHS.declared(ref)
        if "out" not in p or p.get("body") is not None:
            continue
        M = PATHS.body(p, PATHS.piece_mesh(p, a))
        W = PATHS.sweep(p, M, grow=0.0)
        out += [W.translate([g * np.cos(t), g * np.sin(t), 0.0]) for t in np.arange(16) * np.pi / 8]
    return U(out)


def rider_cuts():
    """what rides on a declared path's piece (`with`: on the spool the cable's coil on its drum hub and the blades' ends), swept along that
    path and grown by its fit gap: the path's own cut (topo/paths.cut_of) is the piece's sweep alone (audit path_riders, 24 Nov: the coil
    met 288 mm3 of room behind the drum on the room filled solid)"""
    from topo import paths as PATHS
    out = []
    for ref in SPEC["assembly_paths"][BOARD_PATHS:]:
        p, a = PATHS.declared(ref)
        for rid in p.get("with", []):
            line = next(q for q in a["parts"] if q["id"] == rid)
            out.append(PATHS.sweep(p, man(trimesh.load(os.path.join(ROOT, line["mesh"]), force="mesh")), grow=max(0.0, FIT.gap(p.get("fit", "slide")))))
    return out


def board_post(x, y, z0, r, r_in, depth, K):
    """a post down from the deck onto a board's face at z0 round its insert (r_in x depth from z0) -> (post, insert cut). Where the board's
    grown body K stands inside the post's circle above the face (a connector beside the hole: the Radxa's USB-C 2 2.9 from its hole, the
    FC's USB-C 3.25), the post's foot up to K's top there is the half of its ring away from it (walls r - r_in = 2.0 the gate's floor, the
    insert hole open through it: the insert goes in past it), the insert above the foot, or from the deck top when it would leave a cap under 2 over it"""
    full = cyl(x, y, z0, DZ1, r)
    hit = (full ^ K) ^ box(x - r - 1, x + r + 1, y - r - 1, y + r + 1, z0 + GAP + 0.01, DZ1 + 1)   # a face it rests on is its seat, not in its way
    ins = lambda z1: ins_hole(x, y, z0 - 0.1, z1 + depth, r_in) if z1 + depth <= DZ1 - 2.0 else ins_hole(x, y, z0 - 0.1, DZ1 + 1, r_in, up=False)   # a cap under 2 over it:
    if hit.volume() < 1e-3:                                                           # through, the insert pressed in flush from the deck top
        return full, ins(z0)
    bb = np.asarray(hit.bounding_box(), float); zk = bb[5]
    d = unit(np.array([(bb[0] + bb[3]) / 2 - x, (bb[1] + bb[4]) / 2 - y, 0.0])); n = np.array([-d[1], d[0], 0.0])
    c0 = np.array([x, y, 0.0]); R = r + 1.0
    half = hull_pts([c0 + s_ * R * n + t_ * R * d + [0, 0, z] for s_ in (-1, 1) for t_ in (0.0, -1.0) for z in (z0 - 1, zk)])
    post = ((cyl(x, y, z0, zk, r) - cyl(x, y, z0 - 1, zk + 1, r_in)) ^ half) + cyl(x, y, zk, DZ1, r)
    assert ((post ^ K) ^ box(x - R, x + R, y - R, y + R, z0 + GAP + 0.01, DZ1 + 1)).volume() < 1e-3, f"post at ({x:.1f}, {y:.1f}) in the board's body"
    return post, ins(zk)


def screw_pts(mx, my, z):
    return [(mx + dx, my + dy, z) for dx in (-M2_PATTERN, M2_PATTERN) for dy in (-M2_PATTERN, M2_PATTERN)]


def bodies():
    x0, x1, yb = S.DECK
    rx0, rx1 = -51.3 + S.BX, 54.3 + S.BX                                             # the receiver v3 (C), not drawn: it bolts up under the yokes
    if LATCH_V7:
        ko, klo, khi, leads = latch_keepout(); rx0, rx1 = klo[0], khi[0]
    lb = flow_bounds()
    lx, ly0, ly1, lz = S.LUG
    yz = [(-ly0, lz), (ly0, lz), (ly1, lz), (ly1, lz + 1.2), (LUG_Y1, lz + 1.2 + 1.43 * (LUG_Y1 - ly1)), (LUG_Y1, DZ1), (-ly0, DZ1)]
    side_clip = U([hull_pts([(x, s_ * y, z) for x in (-S.BED, S.BED) for y, z in yz]) for s_ in (1, -1)])   # the side sockets' rooms stay inside the
    # lugs' old profile: under the discs' keep-out, the outer face up the funnel's 55 deg (12 Nov: the lug wedges and the belt along the receiver went
    # with BS moving to the nose block's corners, tools/scout_v4_shape.BS_X)
    env = [box(x0, x1, -yb, yb, S.REC_TOP, DZ1),                                      # the deck and the yokes over the receiver, one room
           box(-S.BED, rx0, -40.0, 40.0, -2.3, DZ1),                                  # the tail tray (DT / BT)
           box(-S.BED, rx0 + 0.5, -40.0, 40.0, BLK_Z0, -2.0), box(rx1 - 0.5, 78.0, -40.0, 40.0, BLK_Z0, -2.0),   # 12 Nov: the nose and tail blocks down to
           # -12 across |y| 40: BS0 / BS1 now sit in the nose block's corners (x 60, z -8.8) and pull in its layers; BT / BN turn the receiver's corners
           # in the same layers (run of 4b95423: BS1-S1 0.458 ACROSS, the lug hung from the deck mid-way along the receiver)
           box(rx1, S.BED, -40.0, 40.0, -2.3, DZ1), box(rx1, 78.0, -34.0, 34.0, -10.5, -2.0),   # the nose block (DN / BN) and its lower part to the flow pod (-10.5: into the flow land, not flush on it)
           box(rx1, lb[1][0] + 2.5, lb[0][1] - 2.5, lb[1][1] + 2.5, lb[0][2], -2.0),        # the flow sensor's pod (its bottom on the walls-in rule + 2)
           box(S.UBEC_LO[0] - 2.5, S.UBEC_LO[0] + 19.5, -33.0, 33.0, S.UBEC_LO[1], -2.0),   # 11 Nov: the UBEC's pod under the tail tray (S.UBEC_LO: off BT's path)
           (box(rx0 - 0.5, rx1 + 0.5, 33.8, SIDE_Y1, -2.3, S.REC_TOP + 0.5) ^ side_clip), (box(rx0 - 0.5, rx1 + 0.5, -SIDE_Y1, -33.8, -2.3, S.REC_TOP + 0.5) ^ side_clip)]   # 10 Nov: beside the receiver, so the end
    # sockets' loads climb to the battery bolts (z 9.6) on shallow in-layer diagonals; run 187 stopped early at 1.064 ACROSS the layers
    # (BT-TB 527 N at (-51, -33, 3.7)): with room only over the receiver and behind it, the path had to rise as a wall at its tail end.
    # 11 Nov (run of 0dd1778, the audit's parity check since): these rooms' tops flush under the deck's room (z 9.6) and the flow land
    # flush on the nose room's floor (z -10) stayed separate shells: 52 columns voxelised empty up to the deck (a 1 mm U slot round the
    # flow pod, 1.4 mm walls, two blobs on necks; the side rooms lost everything above 9.6 beside the receiver). Each now overlaps 0.5.
    for mx, my in S.MOTORS:
        a = np.array([np.sign(mx) * 30.0, np.sign(my) * 30.0, 0]); b = np.array([mx, my, 0])
        u = unit(b - a); n = np.array([-u[1], u[0], 0])
        env.append(hull_pts([p + s * n * w / 2 + [0, 0, z] for p, z0, w in ((a, ARM_Z0, ARM_W0), (b, POD_Z0, ARM_W1)) for s in (-1, 1) for z in (z0, DZ1)]))
        env.append(cyl(mx, my, POD_Z0, DZ1, POD_ROOM))
    if FRONT_Z0 is not None:
        env += [box(20.0, rx1 + 0.5, a_, b_, FRONT_Z0, -2.0) ^ side_clip for a_, b_ in ((33.8, SIDE_Y1), (-SIDE_Y1, -33.8))]
    drawn, cuts = [], []
    if LATCH_V7:                                                                      # latch v7's whole Scout set and the paths it needs
        cuts.append(ko)
        lx1, lz0, lz1 = leads["hi"][0], leads["lo"][2], leads["hi"][2]               # its 12 AWG pair leaves at x 75 (leads_out_E's end): forward,
        cuts += [box(lx1 - 6.0, lx1 + 0.5, -6.0, 6.0, lz0, DECK_Z), box(rx1 - 9.0, lx1 + 0.5, -6.0, 6.0, DECK_Z - 5.0, DECK_Z)]   # 24 Nov (audit cell_thick): 12.6..17.6, was 13..18 (the 6.5 over it was 3 cells, 6.9; the 3.4 under it 2 cells, 4.6)   # up and back over the receiver's top to the FC stack, unclamped
    else:
        cuts.append(box(rx0 - 0.1, rx1, -33.3, 33.3, -60.0, -2.6))                   # the battery mechanism (the receiver's box) under the yokes; above
        rr = 5.0                                                                      # z -2.6 its vertical corners round r 5 (10 Nov, run 188: 0.785 at the box's
        cuts.append(hull_pts([(x, y, z) for x in (rx0 - 0.1 + rr, rx1 - rr) for y in (-33.3 + rr, 33.3 - rr) for z in (-2.7, S.REC_TOP)]))   # tail corner; the
        cuts += [cyl(x, y, -2.7, S.REC_TOP, rr) for x in (rx0 - 0.1 + rr, rx1 - rr) for y in (-33.3 + rr, 33.3 - rr)]   # receiver v3 mesh is empty there, checked)
        cuts += [box(rx0 - 0.1 + rr, rx1 - rr, -33.3, 33.3, -2.7, S.REC_TOP), box(rx0 - 0.1, rx1, -33.3 + rr, 33.3 - rr, -2.7, S.REC_TOP)]
    # ---- the motor pods: the pad in the deck's layers, 4 x M2 up from below (the heads under the pad), the bell over it
    pods, pod_regs = [], []
    for mx, my in S.MOTORS:
        pods.append(U([cyl(mx, my, DZ1 - PAD_T, DZ1, POD_R)] + [cyl(x, y, DZ1 - POD_T, DZ1, 3.5) for x, y, _ in screw_pts(mx, my, 0.0)]))   # 12 Nov: the seat
        # skin and the 4 screw bosses (O7, 2.4 round the M2's 2.2), the rest of the pad generated (was a solid O28 x 8 disc: 18 g of the 44 g drawn)
        pod_regs.append(([cyl(x, y, DZ1 - POD_T, DZ1 - POD_T + 1.5, 2.6) for x, y, _ in screw_pts(mx, my, 0.0)],    # each screw head's seat on the pad's underside
                         [cyl(x, y, DZ1 - 1.5, DZ1, 3.5) for x, y, _ in screw_pts(mx, my, 0.0)]))                 # and the motor base on the pad's top round it
        cuts.append(cyl(mx, my, ARM_Z0 - 1, DZ1 + 1, 4.0))
        for x, y, _ in screw_pts(mx, my, 0.0):
            cuts.append(cyl(x, y, ARM_Z0 - 1, DZ1 + 1, 1.1))                          # M2 clearance
            cuts.append(cyl(x, y, ARM_Z0 - 30, DZ1 - POD_T, 2.6))                     # its head and the driver from below
        cuts.append(cyl(mx, my, DZ1, DZ1 + 60, POD_R + 1.0))                         # the motor
    drawn += pods
    # ---- the battery mechanism's 4 bolts: M3 up from below into inserts in O10 bosses on the receiver's top (the support)
    rec_regs = []
    for x, y in REC_BOLTS:
        drawn.append(cyl(x, y, S.REC_TOP, DZ0, BOSS_R))
        reg = region_bot(x, y, S.REC_TOP)                                             # the clamped face (the boss's bottom 1.5 on the receiver's top)
        if REC_SUPPORT == "insert":                                                   # and the insert's length: the M3's shear goes in along its 6 mm
            reg = U([reg, cyl(x, y, S.REC_TOP, S.REC_TOP + M3_INS[1], M3_INS[0] + 1.5) - cyl(x, y, S.REC_TOP - 1, S.REC_TOP + M3_INS[1] + 1, M3_INS[0])])
        rec_regs.append(reg)
        hole = ins_hole if REC_SUPPORT != "insert" else cyl                           # the insert support holds this lining: its install and
        cuts.append(hole(x, y, S.REC_TOP - 1, S.REC_TOP + M3_INS[1], M3_INS[0]))      # tighten would load fixed nodes only (audit held_load, 15 Nov)
    # ---- the probe's mechanism (24 Nov: one body with the probe base; parts/scout_v4_probe_turret_lib.py): its drawn attachments, its cuts
    # (the spool, gear, pinion and roller swept, the N20, the axle, the blades' path, the drum's cavity, RM's bores and ports) and its room
    T = TUR.bodies(merged=True)
    drawn.append(T["drawn"]); cuts.append(T["cuts"])
    cx, cz = S.SPOOL["c"]; g0 = S.N20_FACE; pz = cz - S.GEAR["c"]
    cuts.append(box(cx - 6.6, cx + 6.6, g0 - 27.6, g0 - 10.0, pz - 5.6, DZ1 + 1))     # the N20's pocket through the deck, behind its two rails (the lib cuts the gearbox's 12.3 between them)
    cuts.append(box(cx - 6.25, cx + 6.25, g0 - 27.0 - 10.5 - 0.25, g0 - 10.5 + 0.25, S.REC_TOP - 1.0, pz + 5.25))   # and its drop 10.5 behind the seat with the slide gap (its path's own cut is the rails' press fit)
    ya, yb_ = T["axle_y"]                                                             # the axle's M3 x 50 in from -y (its head and driver), its nyloc and a 5.5 socket at +y:
    cuts += [TUR.ycyl(cx, cz, 3.4, -200.0, yb_ - 1.5 - 0.01), TUR.ycyl(cx, cz, 4.6, ya + 1.5 + 0.01, 200.0)]   # beyond the bosses' outer faces, through whatever is generated there
    boss14 = TUR.ycyl(cx, cz, 7.0, ya - 1.5, ya + 1.5) - TUR.ycyl(cx, cz, 1.6, ya - 2.5, ya + 2.5)   # the +y boss O14 here (O10 on the bench): under the socket's O9.2 way in the
    # O10 boss was the hole's floor with a 0.4 rim, joined to the wall round it through cells that are room on one grid and not on the next (audit env_neck at BLK_Z0 -13)
    riders = rider_cuts()
    assert ((T["drawn"] - T["cuts"]) ^ U(riders)).volume() < 0.5, "a drawn probe attachment stands in the way of what rides on the spool"
    cuts += riders
    cuts += disc_cuts()
    # ---- the boards (bought meshes placed by tools/scout_v4_shape.py). 15 Nov (the assembly check, tools/assembly_check.py: frame x Radxa
    # 165 mm3, 4 posts 1.3-4.4 deep; frame x FC 75 mm3, 2.2 deep): the posts stood on guessed faces (the Radxa's PCB top 1.26 low, its holes
    # on the bounds' centre 0.8 off the STEP's, one post in its USB-C; the FC's on its FETs) and the generated rings round them on the FC's USB.
    # Now each board's own mesh, grown by the fit gap (board_keepout), is cut, the posts are drawn clear of it (board_post), and each board's
    # way in (systems/scout_v4.assembly.json "assembly" paths, SPEC assembly_paths: the boards up from below, the receiver off) is cut
    boards = []
    fb = bounds("scout_v4_fc"); fx, fy = fb[:, 0].mean(), fb[:, 1].mean()
    ftop = fb[0][2] + 4.0 + 1.6 + 1.8 + GAP                                          # the FETs' top (the drawing: 4 under the board, 1.6 board, FETs 1.8 over
    Kf = board_keepout("scout_v4_fc")                                                # the 25.5 holes) + the gap: the grommets' stack 2.05 (E)
    posts, pts, regs = [], [], []
    for dx in (-12.75, 12.75):
        for dy in (-12.75, 12.75):                                                    # 4 posts on its 25.5 holes (MicoAir spec), down from the deck
            p_, ins = board_post(fx + dx, fy + dy, ftop, 4.0, M3_INS[0], M3_INS[1], Kf)   # the one by its USB-C: the foot half a ring, insert from the top
            posts.append(p_); pts.append((fx + dx, fy + dy, ftop)); regs.append(region_bot(fx + dx, fy + dy, ftop, 4.0) ^ p_); cuts.append(ins)
    drawn += posts; bposts = list(posts)
    fc_rings = U([cyl(x, y, ftop - 1, DZ1 + 1, 7.5) for x, y, _ in pts])
    board_cuts = [((fb[0][0] - 0.5, fb[0][1] - 0.5, fb[0][2] - 0.5), (fb[1][0] + 0.5, fb[1][1] + 0.5, ftop), None),   # the FC, under it and its grommets,
                  ((fb[0][0] - 0.5, fb[0][1] - 0.5, ftop), (fb[1][0] + 0.5, fb[1][1] + 0.5, ("ceiling", fb[1][2] + 0.5)), fc_rings)]   # its top components but not within 6.5
    # of a hole (E: the grommets' zone): each post's room runs out past the board's edge; their y faces on the grid (grid_snap, at the end)
    cuts.append(Kf - U(posts))                                                        # and in those rings its body + the gap (the USB-C, the FETs)
    for x, y in REC_BOLTS:                                                            # 15 Nov (audit room_full, the FC posts' tighten cases: 0.40 in a
        if fb[0][0] < x < fb[1][0]:                                                   # fin of room one cell thin between the front receiver bosses and
            yb = y - np.sign(y) * (BOSS_R - 0.1)                                      # the FC bay's cut, its y face on the grid): the bay's cut runs
            ylo, yhi = (yb, fb[0][1]) if y < 0 else (fb[1][1], yb)                    # out to the boss's face, 0.1 short of it
            cuts.append(box(x - BOSS_R, x + BOSS_R, ylo, yhi, fb[0][2] - 0.5, ftop))
    boards.append(("FC MicoAir743", pts, regs, ASM["scout_v4_fc"]["mass_g"], tuple(fb.mean(0))))
    rb = bounds("scout_v4_radxa_zero_3w")                                            # 65 along x, the STEP's X 0 end forward (x = rb x1 - X), its Y 0 edge
    rtop = rb[0][2] + 2.86 + 1.6                                                     # (USB-C, micro HDMI) to +y, the HDMI 1.5 over it (y = rb y1 - 1.5 - Y);
    Kr = board_keepout("scout_v4_radxa_zero_3w")                                     # its PCB's top over the SD slot's 2.86 (dimensions.md H, the drawing)
    posts, pts, regs = [], [], []
    for X, Y in ((3.55, 3.60), (3.60, 26.45), (61.40, 3.60), (61.40, 26.50)):        # 4 M2.5 posts on the STEP's holes, down from the deck
        x, y = rb[1][0] - X, rb[1][1] - 1.5 - Y
        p_, ins = board_post(x, y, rtop, 3.75, M25_INS[0], M25_INS[1], Kr)          # 3.75: 2.0 round the insert; by USB-C 2 the foot half a ring
        posts.append(p_); pts.append((x, y, rtop)); regs.append(region_bot(x, y, rtop, 3.75) ^ p_); cuts.append(ins)
    drawn += posts; bposts += posts
    rminus = U(posts + T["n20"]["cheeks"] + T["n20"]["rails"] + [T["n20"]["face"]])
    # 24 Nov (the design chat: the model must never be thicker than the print; audit cell_thick): the bay's ceiling was the board's top + 0.5 (18.5),
    # the 6.0 deck over it 3 cells of 2.3 = 6.9 in the run. The ceiling is DECK_Z now (17.6: the deck 3 cells thick, drawn as the run models it; the
    # board's chips reach 16.1), with a pocket over each part of the board taller than that (its two USB-C and its micro HDMI, 18.0) whose ceiling the
    # grid rounds down (deck_ceiling: 19.7, the deck 4.8 there as 2 cells, 4.6)
    assert (Kr ^ box(-200, 200, -200, 200, DECK_Z, 200)).volume() > 1.0 and rtop + 1.3 + GAP < DECK_Z
    for c_ in (Kr ^ box(-200, 200, -200, 200, DECK_Z - 0.01, 200)).decompose():
        b_ = np.asarray(c_.bounding_box(), float)
        board_cuts.append(((b_[0] - 1.1, b_[1] - 0.5, DECK_Z - 0.5), (b_[3] + 1.1, min(b_[4], rb[1][1]) + 0.5, ("ceiling", b_[5])), rminus))
    board_cuts.append(((rb[0][0] - 0.2, rb[0][1] - 0.5, rb[0][2] - 0.5), (rb[1][0] + 2.4, rb[1][1] + 0.5, DECK_Z), rminus))   # 0.2 at its tail end; its front end
    # 2.4 on, into the turret's cut (13 Nov round 5: at gen 185 / 200 the engine filled the 1.9 gap between the two cuts, a 1.5-1.7 wall the gate refused)
    cuts.append(Kr - U(posts))
    cx_, g0_ = S.SPOOL["c"][0], S.N20_FACE                                         # 15 Nov (audit room_full, the Radxa front posts' tighten cases: 0.30
    xl_ = max(x for x, _, _ in pts) + 3.75 + 0.1
    cuts.append(box(xl_, cx_ + 6.6, S.DRUM["y0"] - 2.7, S.SPOOL["y0"] - 0.5, DZ1, S.SPOOL["c"][1] - S.DRUM["r"] - 2.9))   # 24 Nov (audit room_full, the same case, 0.53
    # in a fin): over the N20's pocket and this strip the room up to the drum wall's bottom (z 29.2) was one cell thin: void, 0.1 short of the wall
    cuts.append(box(cx_ - 6.6, cx_ + 6.6, g0_ - 0.1, S.GEAR["y"][0] - 0.1, S.REC_TOP - 1.0, S.SPOOL["c"][1] - S.GEAR["c"] - 5.6))   # and under the N20's face plate,
    # between the N20's way in and the pinion's (2.6 of room, one cell): void, 0.1 short of the plate
    cuts.append(box(xl_, cx_ - 6.5, g0_ - 27.6, g0_ - 10.0, DECK_Z - 0.1, DZ1 + 1))   # (behind the N20's -x rail, 24 Nov) in a fin of room one
    # cell thin between the posts' faces and the N20's pocket, over the board's cut): the pocket runs out to the posts, 0.1 short
    xc, zc = rb[1][0] - 41.55, rtop + 1.58                                           # one USB-C plug out the +y edge (its ports' edge), the camera's on
    cuts.append(box(xc - 6.2, xc + 6.2, rb[1][1] - 1.5, 41.0, zc - 3.3, zc + 3.3))   # USB-C 1 (X 37.1..46; 12 Nov: the board runs on the UBEC through its 5 V
    # pins, so the other port's cut, across motor 4's arm root, went: room filled solid 0.270 there); the plug's overmold 12.4 x 6.6 (E)
    boards.append(("Radxa Zero 3W", pts, regs, ASM["scout_v4_radxa_zero_3w"]["mass_g"], tuple(rb.mean(0))))
    rpath = box(rb[0][0] - 1.0, rb[1][0] + 1.0, rb[0][1] - 1.0, rb[1][1] + 1.0, -60.0, rb[0][2])   # the Radxa's way in from below, through the tail tray
    for pid, nm, below in (("scout_v4_ubec", "UBEC", False), ("scout_v4_xr2", "XR2", False), ("scout_v4_drv8833", "DRV8833", False)):
        b = bounds(pid)                                                               # tape lands (2.6: the gate's floor) over each: the UBEC hangs under its land in its pod (11 Nov)
        if below:
            land = box(b[0][0], b[1][0], b[0][1], b[1][1], b[0][2] - 2.6, b[0][2])
        else:
            land = box(b[0][0], b[1][0], b[0][1], b[1][1], b[1][2] + 0.5, b[1][2] + 3.1)
        land = land - rpath                                                           # 15 Nov: the UBEC's land in two, one at each end, clear of the Radxa's way in (the UBEC goes on after it)
        drawn.append(land); reg = land
        cuts.append(box(b[0][0] - 0.5, b[1][0] + 0.5, b[0][1] - 0.5, b[1][1] + 0.5, b[0][2] - (0.0 if below else 0.5), b[1][2] + 0.5))
        boards.append((nm, [tuple(b.mean(0))], [reg], ASM[pid]["mass_g"], tuple(b.mean(0))))
    ub = bounds("scout_v4_ubec")
    cuts += [box(ub[:, 0].mean() - 4, ub[:, 0].mean() + 4, ub[0][1] - 4, ub[0][1], ub[0][2] - 0.5, ub[1][2]), box(ub[:, 0].mean() - 4, ub[:, 0].mean() + 4, ub[1][1], ub[1][1] + 3, ub[0][2] - 0.5, ub[1][2])]   # its leads out its ends, in the pod's height only (11 Nov: up to the deck they cut the tray's sides through BT's path)
    drawn.append(box(lb[0][0] - 1.5, lb[1][0] + 1.5, lb[0][1] - 1.5, lb[1][1] + 1.5, lb[1][2], lb[1][2] + 2.6))   # the flow sensor's tape land over it
    cuts.append(box(lb[0][0] - 0.3, lb[1][0] + 0.3, lb[0][1] - 0.3, lb[1][1] + 0.3, lb[0][2] - 5, lb[1][2]))      # its body and window, open below
    if 0.0 < lb[0][0] - 0.3 - rx1 < 2.0:                                              # 24 Nov (audit cell_thick): 0.6 of room between the receiver's nose face and the
        cuts.append(box(rx1 - 0.6, lb[0][0] - 0.2, lb[0][1] - 0.3, lb[1][1] + 0.3, lb[0][2] - 5, lb[1][2]))   # sensor's cut was one cell (2.3) in the run: void
    cuts.append(box(lb[0][0] - 0.3, lb[0][0] + 4, -3, 3, lb[1][2] - 3, S.REC_TOP + 0.3))                          # its cable up the receiver's nose face
    reg = box(lb[0][0], lb[1][0], lb[0][1], lb[1][1], lb[1][2], lb[1][2] + 2.6)   # (the whole land: h 2.25)
    boards.append(("flow MTF-02P", [tuple(lb.mean(0))], [reg], ASM["scout_v4_flow_mtf_02p"]["mass_g"], tuple(lb.mean(0))))
    flow_reg = box(lb[0][0] - 1.5, lb[1][0] + 1.5, lb[0][1] - 1.5, lb[1][1] + 1.5, lb[1][2], lb[1][2] + 2.6)   # the whole land
    # ---- the 8 rod sockets (crowns down: the print's up)
    side = [s for k in SIDE_NODES for s in socks_of(k, cls=(SockUp6 if k in TUBE_NODES else SockUp))]
    ends = [s for k in END_NODES for s in socks_of(k, cls=(SockUp6 if k in TUBE_NODES else SockUp))]
    socks = side + ends
    d, c = socket_bodies(side, lambda s: np.array([1.0, 0.0, 0.0]))                      # ports out of the lugs along x (9 Nov: out the side they cut the crown, down in print)
    drawn += d; cuts += c
    d, c = socket_bodies(ends, lambda s: np.array([0.0, (np.sign(s.c[1]) if abs(s.c[1]) > 1.0 else (1.0 if s.c[2] > 10 else -1.0)), 0.0]))   # off the centre line: out its own side
    drawn += d; cuts += c
    from parts.scout_units_lib import BORE_R as _BR, WALL as _W
    env += [along(s.pt(-8.0), s.pt(s.t_mouth), getattr(s, "R", _BR) + _W + 5.0) for s in ends]       # room round each end socket and back into the body
    env += [along(s.pt(-8.0), s.pt(s.t_mouth), _BR + _W + 5.0) ^ side_clip for s in side]   # and round each side socket (DS in the deck, BS in the nose block)
    env += [along(s.pt(-8.0), np.array([s.c[0] - np.sign(s.c[0]) * 25.0, 0.0, 10.0]), 7.0) for s in ends]
    braces = []
    if BRACES:                                                                        # 13 Nov (Spark: "if adding a rod to the bottom of the motors can
        for i, (mx, my) in enumerate(S.MOTORS):                                       # prevent snapping we should do that"): per arm a 3.0 carbon rod from
            sx, sy = np.sign(mx), np.sign(my)                                         # a socket under the arm 20 inboard of the motor (clear of its 4 M2
            a = np.array([mx - sx * BRACE_IN / np.sqrt(2), my - sy * BRACE_IN / np.sqrt(2), POD_Z0])   # drivers and its O8 centre) down and in to a
            b = np.array([sx * BRACE_LO[0], sy * BRACE_LO[1], BRACE_LO[2]])          # socket beside the receiver: the arm a triangle, thrust in the rod
            up, lo = BraceSock(f"brace {i + 1}a", a, b), BraceSock(f"brace {i + 1}b", b, a)
            drawn += [up.collar(), lo.collar()]
            for s_ in (up, lo):
                cuts.append(s_.port(np.array([0.0, 0.0, -1.0]) if s_ is up else np.array([sx, sy, 0.0]) / np.sqrt(2), [lo if s_ is up else up]))
                cuts += s_.bores()
            env.append(along(up.pt(-6.0), lo.pt(-6.0), BRACE_ROOM))
            env.append(along(lo.pt(-6.0), np.array([sx * 40.0, sy * 35.0, 0.0]), 7.0))   # and from the lower socket into the room beside the receiver
            p0, p1 = up.pt(up.t_floor + 2.0), lo.pt(lo.t_floor + 2.0)                 # the rod as an insert, 2 short of each floor (a pin: the voxel rod's
            braces.append((f"brace {i + 1}", along(p0, p1, 2.0), float(np.linalg.norm(p1 - p0))))   # bending stiffness is overstated)
            socks += [up, lo]
    env = (U(env) ^ box(-S.BED, S.BED, -S.BED, S.BED, -60.0, DZ1) ^ funnel_room()) + T["env"]   # the A1 mini's 180; nothing below the walls-in funnel's line; the probe's room over the deck
    socks = socks + T["socks"]                                                        # RM's four (their collars, bores and ports are the probe lib's)
    bb = np.asarray((env + U(drawn)).bounding_box(), float)                          # the boards' cuts with their long (y) faces on the run's grid
    for lo, hi, minus in board_cuts:
        if isinstance(hi[2], tuple):                                                  # a ceiling under the deck: never modelled thicker than drawn
            hi = (hi[0], hi[1], deck_ceiling(hi[2][1], bb, SPEC["h"]))
        (sl, sh) = grid_snap(lo, hi, bb, SPEC["h"]); lo2 = (lo[0], sl[1], lo[2]); hi2 = (hi[0], sh[1], hi[2])
        c_ = box(lo2[0], hi2[0], lo2[1], hi2[1], lo2[2], hi2[2]); cuts.append(c_ - minus if minus is not None else c_)
    cuts.append(ways_in() - U(bposts))                                                # the boards' ways in (SPEC assembly_paths), 0.08 over the gap
    check_collars(socks, U(cuts) - U([b for s in socks for b in s.bores()]))
    return dict(drawn=(U(drawn) ^ box(-S.BED - 5, S.BED + 5, -S.BED - 5, S.BED + 5, -60.0, DZ1)) + T["drawn"] + boss14, cuts=U(cuts), env=env, flow_reg=flow_reg,   # the deck top: DN / DT's deeper collars rise to 24.8 at their back (10 Nov)
                pod_regs=pod_regs, rec_regs=rec_regs, probe=T, socks=[s_ for s_ in socks if not isinstance(s_, BraceSock)], boards=boards, braces=braces)


def whole_drone(p, masses, name, a, cls, accel=None, support="default"):
    """every carried mass at acceleration a (g, the drone's frame) on its own attachments, one case"""
    parts = []
    for nm, pts, regs, mg, cg in masses:
        f = rigid_split(pts, -mg * G * np.asarray(a, float), cg)
        parts += [(regs[i], f[i]) for i in range(len(pts))]
    p.load_multi(name, parts, cls=cls, accel=-np.asarray(a, float) if accel is None else accel, support=support)


def motor_parts(regs, mx, my, F, at, Q=0.0):
    """a force F acting at `at` and a torque Q about the motor's axis (+z), into the pad through its 4 screws: the pull away from the
    pad (+z) at each screw head's seat on its underside (the head bears up into the pad), the rest (lateral, torque, push) at the motor
    base on its top round each screw (11 Nov: a column through the pad's thickness pulled its layers apart, an across-layer artefact)"""
    pts = screw_pts(mx, my, DZ1 - POD_T / 2)
    f = rigid_split(pts, np.asarray(F, float), np.asarray(at, float))
    for i, (x, y, _) in enumerate(pts):
        r = np.array([x - mx, y - my, 0.0]); t = np.cross([0, 0, 1.0], r) / np.linalg.norm(r)
        f[i] = f[i] + Q / (4 * np.linalg.norm(r)) * t
    bot, top = regs
    out = []
    for i in range(4):
        up = max(0.0, f[i][2])
        out += [(bot[i], np.array([0.0, 0.0, up])), (top[i], f[i] - np.array([0.0, 0.0, up]))]
    return out


def probe_cases(p, T, head_g):
    """the probe's own cases on its attachments (24 Nov, from the retired turret's setup, with the gear's reactions, the parked head's
    side crash and the N20's press added)"""
    t = S.THROAT; cx, cz = S.SPOOL["c"]; pz = cz - S.GEAR["c"]; ya, yb_ = T["axle_y"]; g0 = S.N20_FACE
    p.load(f"head-first crash: {TUR.HEAD_N} N down the throat", T["seat"], (0, 0, -float(TUR.HEAD_N)), cls="crash")
    Fh = head_g / 1000.0 * 35.0 * G; Mh = Fh * (float(S.AXIS[2]) - t["z1"]) / 1000.0  # the parked head's 35 g side load at its CG, that far over the seat
    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        M = TUR.FOLD_NM[0] if d[0] else TUR.FOLD_NM[1]; Fm = M / ((t["z1"] - t["z0"]) / 1000.0)
        p.load(f"the mast's fold moment {M} N m at the throat ({d})", T["seat"], (Fm * d[0], Fm * d[1], 0), cls="misuse")
        Mc = min(M, Mh); Fc = Fh + Mc / ((t["z1"] - t["z0"]) / 1000.0)               # 24 Nov: in the whole-drone crashes the head is one point on the
        p.load(f"35 g side crash on the parked head ({d}): {Fh:.0f} N at its CG, its moment on the throat {Mc:.2f} N m (of {Mh:.2f}: the mast folds at {M})",   # seat, its
               T["seat"], (Fc * d[0], Fc * d[1], 0), cls="crash")                   # CG's lever lost: the moment up to the mast's fold, by the fold cases' rule (M over the throat's length, at the seat)
    Fp = 50.0                                                                         # topo/handling.HAND_N, a thumb's push: the N20's D shaft pressed through the pinion's
    p.load(f"assembly: the N20's shaft pressed through the pinion ({Fp:.0f} N on the tip bearing's boss, the pinion against it)", T["n20"]["tip"], (0, Fp, 0), cls="crash")   # D bore
    # the N20's stall (S.SPOOL_STALL at the spool, E: the listings' 2.2 kg cm through 40 / 12 at 85 %). The spool is in balance about its axle:
    # the tape's Ft at the hub's tangent (x + hub, along z) against the mesh's Fg across (x) at the pitch point under the axle, with the 20 deg
    # teeth's Fs pushing the gears apart (the spool up, the pinion down). The axle's two bosses carry the tape's and the mesh's forces by
    # their levers along y; the N20 carries the mesh's equal and opposite at the pitch point: rigidly on its shaft's tip bearing and its two
    # rails (so the motor's torque reaction is in the case). Winding in against the parked head (the head on the throat's
    # seat stops the tape) the tape pulls the spool up and the head down on the seat; paying out against a ceiling the tape pushes the
    # spool down and the push leaves through the support.
    hub = S.SPOOL["hub"]; rs, rp = S.GEAR["spool_t"] * S.GEAR["m"] / 2, S.GEAR["pinion_t"] * S.GEAR["m"] / 2
    Ft = S.SPOOL_STALL / hub; Fg = S.SPOOL_STALL / rs; Fs = Fg * np.tan(np.radians(20.0)); yg = sum(S.GEAR["y"]) / 2
    lever = lambda F, y: [np.asarray(F, float) * (y - yb_) / (ya - yb_), np.asarray(F, float) * (ya - y) / (ya - yb_)]   # on the +y and the -y boss
    npts = [(cx, S.GEAR["y"][1] + 2.8, pz), (cx - 8.15, g0 - 5.0, pz), (cx + 8.15, g0 - 5.0, pz)]   # its tip bearing and its two rails (no screws, 24 Nov)
    nregs = [T["n20"]["tip"]] + list(T["n20"]["rails"])
    for sg, lab in ((1, "winding in on the parked head"), (-1, "paying out against a ceiling")):
        Fgear = np.array([-sg * Fg, 0.0, Fs])                                         # the pinion on the spool's gear
        ax = [a_ + b_ for a_, b_ in zip(lever((0.0, 0.0, sg * Ft), 0.0), lever(Fgear, yg))]
        fn = rigid_split(npts, -Fgear, (cx, yg, pz + rp))
        parts = [(T["axle"][0], ax[0]), (T["axle"][1], ax[1])] + [(nregs[i], fn[i]) for i in range(3)]
        if sg > 0:
            parts.append((T["seat"], (0.0, 0.0, -Ft)))
        p.load_multi(f"the N20's stall, {lab}: tape {Ft:.0f} N, gear mesh {Fg:.0f} N across + {Fs:.0f} N apart", parts, cls="flight")
    u = T["roller_u"]; Fl = S.LEAF["F_case"]; fu = (Fl * u[0], 0.0, Fl * u[1])        # the leaf pushes the end wall out and the coil (the spool's axle) in
    p.load_multi(f"the roller's leaf on the full coil ({Fl:.0f} N)", [(T["roller_seats"][0], fu),
                 (T["axle"][0], (-fu[0] / 2, 0, -fu[2] / 2)), (T["axle"][1], (-fu[0] / 2, 0, -fu[2] / 2))], cls="flight")


def setup(h):
    B = bodies()
    p = Part("scout_v4_frame", h, B["drawn"], B["cuts"], B["env"], build="+z", material="PCTG")
    p.support("default", U(B["rec_regs"]))
    for nm, reg, L in B["braces"]:                                                    # carbon 110 GPa / PCTG 2.5 = 44, the 3.0 rod's 7.07 mm2
        p.insert(nm, reg, 110000.0 / 2500.0, area_mm2=np.pi * 1.5 ** 2, length_mm=L)
    zp = S.Z_PROP
    T = T_MAX * DYN
    for i, (mx, my) in enumerate(S.MOTORS):
        regs = B["pod_regs"][i]; at = (mx, my, zp); u = unit(np.array([mx, my, 0.0])); v = np.cross([0, 0, 1.0], u)
        for qs in (1, -1):
            for lab, e in ((("across", v),) if qs > 0 else (("along", u),)):   # 10 Nov: 2 a pod, not 4 (run 189 died on the runner at ~16 GB;
                p.load_multi(f"motor {i + 1}: thrust {T:.1f} N (1.20 kg x {DYN}) + torque {qs * Q_PEAK / 1000:+.2f} N m + imbalance {F_IMB:.0f} N {lab} the arm",
                             motor_parts(regs, mx, my, (0, 0, T) + F_IMB * e, at, qs * Q_PEAK), cls="flight")
            p.load_multi(f"motor {i + 1}: prop strike {qs * Q_STRIKE / 1000:+.1f} N m + {F_STRIKE:.0f} N blow + thrust {T_MAX:.1f} N",
                         motor_parts(regs, mx, my, (0, 0, T_MAX) + qs * F_STRIKE * v, at, -qs * Q_STRIKE), cls="crash")
    masses = []
    for i, (mx, my) in enumerate(S.MOTORS):
        mg = ASM[f"scout_v4_motor_{i + 1}"]["mass_g"] + ASM[f"scout_v4_blades_{i + 1}"]["mass_g"]
        masses.append((f"motor {i + 1}", screw_pts(mx, my, DZ1 - POD_T / 2), B["pod_regs"][i][1], mg, (mx, my, DZ1 + 11.0)))
    T = B["probe"]; t = S.THROAT; mx_ = S.MAST_X; cx, cz = S.SPOOL["c"]; pz = cz - S.GEAR["c"]; ya, yb_ = T["axle_y"]
    mass = lambda *ks: sum(ASM["scout_v4_" + k]["mass_g"] for k in ks)
    fpt = (cx, S.N20_FACE - 5.0, pz)
    masses += [("the parked head", [(mx_, 0.0, t["z1"])], [T["seat"]], mass("head_frame", "probe_servo", "probe_horn", "cradle", "probe_tilt", "probe_leds"), tuple(S.AXIS)),
               ("spool, blades and cable", [(cx, ya, cz), (cx, yb_, cz)], T["axle"], mass("probe_spool", "probe_drum", "probe_feed"), (cx, 0.0, cz)),
               ("N20 and pinion", [fpt], [U(T["n20"]["rails"])], mass("probe_motor", "probe_pinion"), fpt),
               ("roller", [tuple(bounds("scout_v4_probe_roller").mean(0))], [T["roller_seats"][0]], mass("probe_roller"), tuple(bounds("scout_v4_probe_roller").mean(0)))]
    masses += B["boards"]
    for k, d in enumerate(DIRS14):
        whole_drone(p, masses, f"crash {k} (35 g {np.round(d, 2).tolist()}): every carried mass", 35.0 * d, "crash")
    for nm, a in FLIGHT.items():
        whole_drone(p, masses, f"{nm}: every carried mass", a, "flight")
    if LANDING_ONE_END:                                                               # 14 Nov (the swap design chat): sliding down an end wall a Scout
        for lab, regs_ in (("nose", B["rec_regs"][:2]), ("tail", B["rec_regs"][2:])):  # rests one end on two of the box's keys until the walls back off
            p.support(lab, U(regs_))                                                  # (21.5 N a key at 6 g, through the receiver's foot blocks into the bolts)
            whole_drone(p, masses, f"landing 6 g on the {lab} bolts only (one end on the box's keys): every carried mass", FLIGHT["landing 6 g"], "flight", support=lab)
    a_hit = HIT_N / (DRONE_G * G)
    whole_drone(p, masses, f"ground hit on the receiver's feet ({a_hit:.0f} g on all the bolts carry)", (0, 0, a_hit), "crash")
    probe_cases(p, T, masses[4][3])
    socket_cases(p, B["socks"])
    for lab, F in (("up", (0, 0, 10.0)), ("side", (0, 10.0, 0))):                     # 10 Nov (run 188: the land on 1.8 mm necks): the frame's lowest, most
        p.load(f"handling: 10 N {lab} on the flow sensor's pod (a hand)", B["flow_reg"], F, cls="misuse")   # exposed printed feature, picked by hand
    return p
