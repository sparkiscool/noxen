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
       Arms from the tub's corners to solid O26.4 x 7 pads at (+-74.3, +-74.3): M2 x 10 up through the pad, 3 into the 2004's base.
       Hand calc (PCTG in-layer 45 MPa, topo/material.py; fatigue knock-down 0.25 for the motor's running loads):
         handling 50 N on a front pad, 60 from the root: 3000 N mm on 16 x 8 (Z 171 mm3) = 17.6 MPa: margin 2.6
         full thrust 7 N + 35 g x 21 g motor and prop 7.2 N, 60 arm: 852 N mm = 5.0 MPa against 0.25 x 45 = 11.3: margin 2.3
         pad: 4 x M2 on the 12 x 12 pattern, 6.5 from each hole to the pad's edge (3.2 d), solid 7.0 under the motor's whole base
Keel   under the floor on 4 M3 x 8 into inserts: the 4S 1500 pack (70 x 33 x 32, 165 g) between two side walls, up from below, one
       hook-and-loop strap round it; ahead of it the flow sensor MTF-02P under a land between the walls, looking down, nothing below it;
       the nose forks' two sockets at its front bottom corners and the belly spokes' six on its side walls (the drone lands on the cage's
       belly nodes: no feet under the keel).
Plug   the drone's XT60W-M in a pocket block on the chassis' nose wall (slide fit, epoxied as latch v7's collar: 57 N pull on 2 x 17 x
       8.1 mm2 of glue = 0.2 MPa), the pack's lead comes up from the pack's front end to it; the wall behind it takes the push.
Head   the compact head of 29 Nov (41 wide: the SG90 behind the camera, direct drive, hard stops) on a 6 / 4 carbon tube out of the
       chassis' nose wall: the Arducam 12MP USB in its case, tilt axis along y at (114, 0, -8), pitch -20..+45 deg (Spark: "some"
       tilt; parked level). The lens is 6 inside the cage's nose flat at level and the whole nod stays 3 inside the cage.
       Boom hand calc: 35 g x 70 g = 24 N, 55 from the chassis socket's mouth to the head's CG: 1320 N mm; tube 6 / 4, I 51 mm4: 78 MPa
       (carbon 1.8 GPa flexural: margin 23); tip 0.2 mm; 70 g on 3 E I / L^3 = 110 N/mm: 200 Hz (sensor mounts >= 100); its sockets 15 deep.
Cage   the FULL cage (Spark 1 Dec, from underneath: "it should be more of a full cage ... the bottom is not very supported right now
       It should be a full cage not just a half cage around the propeller"; the study: systems/scout_v5.appendix.html, half against full).
       3.0 carbon rods only, every rod 12 from the swept discs (r 64.7 + 4, prop plane +-4). Top: the octagon ring at z ZR 42.5 (flats at 155,
       open at the nose and tail flats for the camera) and the flat roof in its plane, now a truss: the diamond RF-RS0-RB-RS1 round the
       spine and the hoop, and a diagonal from RS0 / RS1 to the far ring corner of each quadrant (a push on one ring corner moved it 49 mm
       in the half cage's unbraced roof: the roof bent as a five-bar loop; braced 0.6). Middle: the side and tail nodes S0 / S1 / TB at
       z -6 on forks to sockets in the chassis' walls (v4's bolt forks, 14 Nov). Bottom: THE HUG (below). The top stays FLAT and loses its mast (Spark 1 Dec: "I just don't like the completely
       flat look Unless that's optimal"): every roof rod crosses a disc, so none may be under z 42.2, and the roof sits at 42.5 (was 44);
       a crown (RM 12 / 25 up) puts a ceiling hit on RM alone: 24 / 19 mm and Euler 2.7 / 1.4 against the flat truss' 0.2 mm and 0.9, 12-25
       taller and 31-35 g heavier; a rim curved down breaks the 12 mm rule (11.0) and moves 12 mm.
       The taper (Spark 1 Dec: "I don't know why the bottom couldn't be tapered in more This does not seem like it's very compact"; the study:
       the appendix): each belly node is the only cage point under its prop's tip, so the hull's face from the ring's corner down to it and
       its two posts must both pass 12 from the disc: +-119.1 is the least, and it stood at +-122. Now +-119.5 (hull 12.1, posts 12.1). The side
       and tail nodes stay at 155: their fans pass the discs' flanks at 12.0. Further in takes a second ring of four nodes under the props'
       tips (a 216 x 128 base stands, tip-over 49 deg) and costs 19 to 26 g of cage: not taken then, taken with the hug. The mast (v5's flat roof sagged 20-33 mm
       without it) is not needed over the truss and the posts: without it Euler 0.90, 1.3 mm, 6 g of cage and the chassis' four outriggers less.
       THE HUG (Spark 1 Dec: "this could definitely be more compact It needs to hug the body more tightly", the side profile as well as the
       bottom; mass may rise for it; the study: the appendix, "The hug"). Two tiers. The wide one is the props': the ring and roof at z 42.5
       (0.3 over the lowest a rod may cross a disc), the flats at 155 (a rod at the discs' level 12 from them: 155.0), and a WAIST of seven
       nodes at z -6: S0 / S1 / TB at the flats and W0..W3 under the props' tips at (+-131.5, +-131.5) (131.4 is the least: their posts up to
       the ring pass the tips at 12.0), as high as the hull rule lets seven nodes sit (props inside the hull 12.07: at z 0 it is 10.7). Below
       the waist the cage leaves the props and goes straight to the body: four HUBS K0..K3 beside the keel at (45 / -43, +-46, -45), each on
       two short rods from the keel (a socket on its wall under the chassis' floor and a low one where a cross wall holds the side wall), and the nose node K4 at (155, 0, -45) under
       the head (the head's lowest sweep is z -37.5; with its 3 inside the hull the nose can be no higher). All five stand on a sole 7 under
       their centres: the Scout LANDS ON THEM, z -52 (was -57), 88 x 92 between the hubs (was 239 square), the keel 9 clear of the ground. From each hub three rods run out to the waist
       (its tip node W, its side node S, the tail node TB or the nose node K4): every push on the waist or the belly goes down a straight
       rod of 119 to 129 mm into a hub and through 30 to 53 mm of rod into the keel. A belt S0-W0-K4-W3-S1-W2-TB-W1 closes the waist, two
       posts from every W up to its ring corners close the sides. No rod of this set comes out without a rod over Euler 1 or a corner hit
       over 1 mm. A higher waist needs a node under every ring corner as well (an octagon of eight at z 12): 28 nodes, ~300 g of cage,
       and it does not stand (corner hits 5 to 23 mm, the chassis' forks at 470 to 610 N): not taken.
       The frame model (tools/scout_cage_loads.py: 35 g crash in 14 directions, a 35 g corner hit on every hull node alone, landings 6 g
       on the belly nodes, rough and on a side; the core one rigid body at its CG) gives every rod its force, end moment and Euler ratio
       and every socket its depth and wall (parts/scout_v4_node_lib.py's G/flex and collar rules, by hand): systems/scout_v5.cage_loads.json,
       systems/scout_v5.appendix.html.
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
RIB_BACK = 29.0                                    # the pad's ribs end this far back from the motor's axis (15 + 14 until the pad was slimmed: the end of the rib is a step in the arm's bed corners, and moved 1.8 closer it read 1.05 of 0.5 there)
PAD_T, PAD_R = 7.0, 13.2                           # the solid motor pad: O26.4 x 7 under the 2004's whole base (r 12.3): 0.9 of rim, no flat ring in the slipstream (O30 until 2 Dec: tools/scout_v5_downwash.py). M2 x 10: 3 into the 2004's base
MOTOR_H = 19.2                                     # ECO II 2004: pad top to the prop plane (listing, E)
Z_PROP = PAD_T + MOTOR_H                           # 26.2
R_KEEP, Z_SWEEP, KEEP = PROP_R + 4.0, 4.0, 12.0    # the cage rule's disc, every rod 12 from it (as v3 / v4)
BED = 89.3                                         # the A1 mini's 180 less 1.4: the chassis inside |x|, |y| <= 89.3
# ---- body --------------------------------------------------------------------------------------------------------------------
FLOOR, WALL, WALL_Z, LID_T = 2.0, 2.4, 15.2, 2.0
FC_BAY = (-19.5, 25.0, 20.0)                       # inside: x0, x1, |y|
AFT_BAY = (-72.5, -19.5, 33.5)
ARM = dict(rt=7.0, w=18.0, w_aft=18.0, w1=15.0, w1_aft=14.5, h=15.2, h_aft=13.5, mid=12.5, mid_aft=12.0, mid_r=26.0, seat=14.0, cham=4.0, flare=((28.0, 25.0), (31.0, 16.0)))   # the arm: 16 wide and the wall's full 15.2 deep at its root, tapering (10.5 deep 24 from the motor's axis) to the pad's 7.0 where the motor's base (r 12.4) starts, 14 wide there; corners chamfered 4.0. 16 x 8 at first; 15 x 13.5 with a ramp up the wall after the first stress pass (0.83 of 0.5 in the arm, at the ramp's end)
ARM_ROOT = [(FC_BAY[1] + WALL - 6.0, -(FC_BAY[2] + WALL - 2.0)), (AFT_BAY[0] + 9.0, AFT_BAY[2] + WALL - 2.0),
            (FC_BAY[1] + WALL - 6.0, FC_BAY[2] + WALL - 2.0), (AFT_BAY[0] + 9.0, -(AFT_BAY[2] + WALL - 2.0))]   # per motor, inside the wall
KEEL_BOLTS = [(22.4, 6.0), (22.4, -6.0), (-48.0, 15.0), (-48.0, -15.0)]            # 4 x M3 x 8 up into inserts in O8.4 floor bosses (1 Dec: the aft pair was at x -52, inside the strap's gap: the plate had no hole there and the keel hung on the front two; the front pair at y +-12, the left boss half cut away by the plug's slot)
KEEL_BORE = 6.1                                    # the keel bosses' bores: blind, up from the floor's underside (the M3 x 5.7 insert set from below, flush; the M3 x 8 ends at 5.6), 2.0 of boss over them. Through bores with the insert set from above until the second stress pass: a hole through the top of the land the bolt's pull bends (1.3 of 0.5 at its edge), and the iron's way cut into the nose wall
# ---- battery, keel -----------------------------------------------------------------------------------------------------------
PACK = dict(L=70.0, W=33.0, H=32.0, m=165.0, m_plug=10.0)                          # dimensions.md A (P); parts/latch7 geom
PACK_X = -48.5                                     # the pack's centre: set by the balance (printed below); -57 until the hug (the hubs' pairs sit aft of the old belly nodes' and the nose forks are gone)
KEEL_T, FOAM, KEEL_W = 2.4, 2.0, 2.4
GUS = dict(front=7.0, z=-27.0, lip=(2.0, 11.0), flare=(3.0, 7.0))   # the keel's shape for the hubs' sockets: the front corners' gussets' leg and top; the gussets over the lip's ends, wide at the plate and at the lip's top; a cone round each low socket's root (how much wider than the collar at the wall, how far out it ends)
PACK_TOP = -KEEL_T - FOAM
STRAP = (-68.5, -51.5)                              # the strap's gap across the keel's plate (17 for the 16 strap), aft of the aft keel bolts
RAIL_Z = -38.5                                     # the nose forks' sockets: the keel's bottom corners
NB_Z = -45.0                                       # the nose node K4 and the four hubs: as high as the head's lowest sweep (z -37.5) lets the hull's nose come with 3 to spare (at -44 it is 2.7); -44 for the node NB until the hug
KEEL_Z0 = RAIL_Z - 4.2
TAB_L = {-1: 12.0, 1: 9.5}                         # the tab holes' lengths back from the wall's outer face: the outboard one (in line with the side wall) no longer than its lead needs to turn inboard
TAB_R = 2.3                                        # the plug's tab holes through the nose wall: O4.6 for the O3.6 tabs and a 12 AWG lead's 4.0 sleeve (E)
XT60 = dict(W=15.5, D=8.1, body=17.0, tabs=3.5)    # Amass XT60W-M (parts/latch7/make.py XT60W, E)
PLUG_ROOF = 13.0                                   # how far out from the nose wall the plug's pocket is roofed (a 16 bridge): the plug slides in from the front
PLUG_Y, PLUG_Z = 16.0, 7.6                         # the plug's axis along x on the nose wall
# ---- head ----------------------------------------------------------------------------------------------------------------------
AXIS = np.array([114.0, 0.0, -8.0])                # the tilt axis (along y)
NOD = (-20.0, 45.0)                                # deg, + up; parked 0
HFOV, VFOV = math.radians(61.0 / 2), math.radians(50.0 / 2)                       # Arducam 12MP AF USB (B0FLX58WKZ)
CAM = dict(half=18.0, back=14.0, depth=18.0, lens=(1.5, 6.0), fit=FIT.across(36.0, "slide") / 2 - 18.0, wall=2.2)   # the 29 Nov cradle's numbers
SG = dict(x=6.25, body_z=(-16.4, 6.0), y=(-9.25, 13.55), tab_z=(-21.2, 11.6), tab_y=(5.05, 7.55), lean=10.0)   # SG90 in its own frame (parts/scout_v4_head_lib, E)
BOOM = dict(z=6.1, r=3.0, x0=FC_BAY[1] + WALL + 1.0, x1=94.0, depth=15.0)          # 6 / 4 carbon tube along x at y 0, floor to floor
# ---- lights (Spark 1 Dec: "the light strips go on the front side on the left and right side of the camera at the edge of those nodes Going
# from top to bottom") -------------------------------------------------------------------------------------------------------------
LED = dict(w=8.0, t=1.5, cut=25.0, n=3, w_per_m=8.0,   # Clearhill 5 V COB (B0F1YPP6QS, the v4 probe's): 8 wide, cut every 25: three segments a side, 75 long
           floor=2.0, lip=(2.0, 2.2), off=1.8, sad=(8.0, 22.0), over=1.0, lead_r=1.0, up=0.0)   # the carrier: a 2.0 floor 1.8 in front of the rod's axis, the rod seated on it (5.8, clear of the nodes' collars, on the 101 posts until the hug: the bar was longer than their free 70), a 2.0 x 2.2 lip each side (the camera's side shades the lens), two 8 long saddles 22 either side of the middle
LED_POSTS = (("l", "K4", "R0"), ("r", "K4", "R7"))  # the two front members left and right of the camera, from the nose node up to the ring's front corners (139 long, in the nose flat's plane): a strip on each, facing forward. The posts K0-R0 / K3-R7 until the hug
# ---- cage ------------------------------------------------------------------------------------------------------------------------
FLAT = HUB + R_KEEP + KEEP                         # 155.0
CH_LINE = 2 * HUB + (R_KEEP + KEEP) * math.sqrt(2)  # 262.7
YC = CH_LINE - FLAT                                # 107.7
ZR = Z_PROP + Z_SWEEP + KEEP + 0.3                 # 42.5: the ring and the flat roof, as low as the 12 mm rule lets a rod cross a disc (44 until the full cage)
ZF, ZS, XR = -6.0, 5.0, 130.0                      # the side and tail bottom nodes (under the CG: a side or tail hit lands on a flat's own three nodes); their forks' sockets in the chassis' walls; the roof's nose / tail apexes
XO, YO = FC_BAY[1] + WALL, FC_BAY[2] + WALL        # the tub's outer faces
XA, YA = AFT_BAY[0] - WALL, AFT_BAY[2] + WALL
KY = PACK["W"] / 2 + 0.5 + KEEL_W + 2.3            # the keel's fork sockets' |y| (21.7: the collar clear of the pack)
KX1 = 28.0                                         # the keel's front face: the pack in its aft end, the flow sensor between
PX1 = PACK_X + PACK["L"] / 2 + 0.5                 # the pack's front lip's inner face
QW, ZW = 131.5, -7.0                               # the waist's tip nodes W0..W3: (+-QW, +-QW, ZW), under the props' tips, 1.0 under the side and tail nodes (level with them a belt rod's bore floor lay in the node's level plane: a zero-thickness shell in S0's and TB's mesh, the solid check); their posts up to the ring pass the tips at 12.0 (131.4 is the least)
ZB = NB_Z                                          # the belly: the four hubs K0..K3 beside the keel and the nose node K4, all on the landing plane's level
KF, KA = (45.0, 46.0), (-43.0, 46.0)               # the hubs: (x, |y|) of the front pair and the aft pair: beside the keel's front end and beside the aft keel bolts, 88 x 92 between them (42 is the least |y| that stands; 46 keeps free rod between a hub's sockets and the keel's)
SOLE = (8.0, 7.0)                                  # a belly node's sole pad: O16, its flat face 7.0 under the node's centre (z -52): the node prints on it
YKW = PACK["W"] / 2 + 0.5 + KEEL_W                 # the keel's side walls' outer faces
KX0 = PACK_X - PACK["L"] / 2 - 0.5 - KEEL_W        # the keel's aft face
BQ_AFT_X = KA[0]                                   # the aft hubs' upper sockets: beside the aft keel bolts, ahead of the strap's gap (aft of the gap the plate is cut through: sockets there, and a low socket on the pack's bare wall, read 2.9 of 0.7 in the stress test). Their low sockets: on the side walls at the pack's front lip, where the lip and the land hold the wall
SPOKE_Z = -5.0                                     # the belly spokes' upper sockets: under the chassis' floor, their collars' tops under z 0
NODES = {
    "R0": (FLAT, YC, ZR), "P1": (YC, FLAT, ZR), "P2": (-YC, FLAT, ZR), "P3": (-FLAT, YC, ZR),
    "P4": (-FLAT, -YC, ZR), "P5": (-YC, -FLAT, ZR), "P6": (YC, -FLAT, ZR), "R7": (FLAT, -YC, ZR),
    "RF": (XR, 0, ZR), "RM": (0.0, 0, ZR), "RB": (-XR, 0, ZR), "RS0": (0.0, XR, ZR), "RS1": (0.0, -XR, ZR),
    "TB": (-FLAT, 0, ZF), "S0": (0.0, FLAT, ZF), "S1": (0.0, -FLAT, ZF),
    "W0": (QW, QW, ZW), "W1": (-QW, QW, ZW), "W2": (-QW, -QW, ZW), "W3": (QW, -QW, ZW),
    # the sockets printed into the chassis (z ZS, in its layers): the points on their outer faces
    "BT0": (XA, 30.0, ZS), "BT1": (XA, -30.0, ZS), "SA0": (2.0, YO, ZS), "SA1": (2.0, -YO, ZS), "SB0": (-45.0, YA, ZS), "SB1": (-45.0, -YA, ZS),
    # the belly (the hug): the four hubs and the nose node, the five landing nodes; and the hubs' sockets on the keel: a front hub's on the
    # front face's bottom corner and on the side wall under the chassis' floor; an aft hub's on the side wall under the floor beside the aft
    # keel bolt and a low one at the pack's front lip
    "K0": (KF[0], KF[1], ZB), "K1": (KA[0], KA[1], ZB), "K2": (KA[0], -KA[1], ZB), "K3": (KF[0], -KF[1], ZB), "K4": (FLAT, 0, NB_Z),
    "BN0": (KX1, KY, RAIL_Z), "BN1": (KX1, -KY, RAIL_Z), "BQ0": (KX1 - 4.2, YKW, SPOKE_Z), "BQ3": (KX1 - 4.2, -YKW, SPOKE_Z),
    "BQ1": (BQ_AFT_X, YKW, SPOKE_Z), "BQ2": (BQ_AFT_X, -YKW, SPOKE_Z), "BL1": (PX1 + KEEL_W / 2, YKW, RAIL_Z), "BL2": (PX1 + KEEL_W / 2, -YKW, RAIL_Z),
    # the head's four stays (2 Dec, Spark: "this camera mount does not look stable at all ... make the camera mounted to an actual rod like a node"):
    # two pairs of 3.0 rods from sockets on the head frame's back to sockets on the keel's front wall, so the head hangs on the boom AND four
    # triangulated members into the keel (the boom alone: first mode 81 Hz, sway 25 N/mm; tools/scout_v5_head_mount.py)
    "HT0": (96.0, 9.4, 8.0), "HT1": (96.0, -9.4, 8.0), "HU0": (98.0, 6.0, -13.5), "HU1": (98.0, -6.0, -13.5),
    "KT0": (KX1 - 0.3, 18.2, -8.0), "KT1": (KX1 - 0.3, -18.2, -8.0),
}
HEAD_PRINTED = {"HT0": "scout_v5_head_frame", "HT1": "scout_v5_head_frame", "HU0": "scout_v5_head_frame", "HU1": "scout_v5_head_frame",
                "KT0": "scout_v5_keel", "KT1": "scout_v5_keel"}
HEAD_RODS = [("HT0", "KT0"), ("HT1", "KT1"), ("HU0", "K0"), ("HU1", "K3")]
PRINTED = {"BT0": "scout_v5_chassis", "BT1": "scout_v5_chassis", "SA0": "scout_v5_chassis", "SA1": "scout_v5_chassis", "SB0": "scout_v5_chassis", "SB1": "scout_v5_chassis",
           "BN0": "scout_v5_keel", "BN1": "scout_v5_keel", "BQ0": "scout_v5_keel", "BQ1": "scout_v5_keel", "BQ2": "scout_v5_keel", "BQ3": "scout_v5_keel", "BL1": "scout_v5_keel", "BL2": "scout_v5_keel"}
BELLY = ("K0", "K1", "K2", "K3", "K4")             # the landing nodes: a sole under each. The frame model's flat landing stands on the four hubs K0..K3 (the nose node shares it on the ground: less on each)
OBLIQUE = ("BN0", "BN1", "BQ0", "BQ3", "BL1", "BL2", "KT0", "KT1")            # sockets well off square to the keel's wall: their bores' floors at the wall's face (a floor 1.0 out left a 5 mm lump on the 2.4 wall: the solid check's neck rule)
NODE_PARTS = [k for k in NODES if k not in PRINTED and k not in HEAD_PRINTED]
PRINTED_ALL = {**PRINTED, **HEAD_PRINTED}
RODS = [("R0", "P1"), ("P2", "P3"), ("P4", "P5"), ("P6", "R7"),                                                            # the ring, open at the nose and tail flats
        ("RF", "R0"), ("RF", "R7"), ("RF", "RM"), ("RM", "RB"), ("RB", "P3"), ("RB", "P4"), ("RM", "RS0"), ("RM", "RS1"),
        ("RS0", "P1"), ("RS0", "P2"), ("RS1", "P5"), ("RS1", "P6"),                                                         # the flat roof
        ("RF", "RS0"), ("RF", "RS1"), ("RB", "RS0"), ("RB", "RS1"), ("RS0", "R0"), ("RS1", "R7"), ("RS0", "P3"), ("RS1", "P4"),   # the roof's truss: the diamond and a diagonal a quadrant
        ("K4", "R0"), ("K4", "R7"), ("TB", "P3"), ("TB", "P4"), ("S0", "P1"), ("S0", "P2"), ("S1", "P6"), ("S1", "P5"),     # the nose's V (the light strips' members) and the tail and side fans
        ("BT0", "TB"), ("BT1", "TB"), ("SA0", "S0"), ("SB0", "S0"), ("SA1", "S1"), ("SB1", "S1"),                           # the forks from the chassis
        ("W0", "R0"), ("W0", "P1"), ("W1", "P2"), ("W1", "P3"), ("W2", "P4"), ("W2", "P5"), ("W3", "P6"), ("W3", "R7"),     # the posts: every tip node up to its two ring corners
        ("S0", "W0"), ("S0", "W1"), ("TB", "W1"), ("TB", "W2"), ("S1", "W2"), ("S1", "W3"), ("K4", "W3"), ("K4", "W0"),     # the waist's belt
        ("BN0", "K0"), ("BQ0", "K0"), ("BN1", "K3"), ("BQ3", "K3"), ("BQ1", "K1"), ("BL1", "K1"), ("BQ2", "K2"), ("BL2", "K2"),   # each hub on the keel: two short rods
        ("K0", "W0"), ("K0", "K4"), ("K0", "S0"), ("K3", "W3"), ("K3", "K4"), ("K3", "S1"),                                 # a hub's three rods out to the waist: its tip node, the nose node (aft: the tail node), its side node
        ("K1", "W1"), ("K1", "TB"), ("K1", "S0"), ("K2", "W2"), ("K2", "TB"), ("K2", "S1")] + HEAD_RODS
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
    if k in PRINTED_ALL:
        return {nm: (0.0 if k in OBLIQUE else SOCK_FLOOR) for nm, _, _ in ms}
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
            w, me = collar_wall(mo, sd, d, rise=float(u[2]) if k not in PRINTED_ALL else 0.0)
            sD = RESIN_BEAR_MPA * 3.0
            out[(k, nm)] = dict(u=u, s0=s0[nm], depth=d, wall=w, axial=ax, side=sd, moment=mo, case=f.get("case", ""),
                                bond=round(abs(ax) / (BOND_N_PER_MM * (d - LIP_MM)), 2),
                                bear=round((6 * abs(mo) / (3.0 * d * d) + 4 * abs(sd) / (3.0 * d)) / RESIN_BEAR_MPA, 2),
                                collar=round(me / (math.pi * ((2 * (BORE_R + w)) ** 4 - (2 * (BORE_R + GROOVE_D)) ** 4) / (32.0 * 2 * (BORE_R + w)))
                                             / (XT_MPA + (ZT_MPA - XT_MPA) * (float(u[2]) ** 2 if k not in PRINTED_ALL else 0.0)), 2))
    return out


HUB_FLAT, SOLE_T = 0.05, 3.0                       # a node whose rods all lie within 3 deg of one level plane gets a puck for a hub; a belly node's sole pad's thickness
HUB_R_MAX = 8.0                                    # a ball no larger than O16: on a node whose every rod has a close neighbour (the waist's S0 / S1 / TB with eight rods, the nose node: nearest floor 8 to 11 out) a ball round the nearest floor is O22 to O24, 10 to 12 g, and buries the floors' resin ports in itself (a sealed void: the solid check); there every floor stands on its own collar
HUB_PUCK = ()                                      # nodes given a puck although their rods are not level (the nose node NB until the hug: K4 has a sole pad under its hub, as every landing node)


def node_hub(k, S):
    """a drawn node's hub (Spark 1 Dec: "the nodes look like it's generated ... We're still just building the structure": plain hubs with
    straight tubes, no hulls): dict(kind, R, ro). A BALL at the node's centre, or for a node whose rods all lie in one level plane (the roof's
    RF, RM, RB, RS0, RS1) and for the nose node NB (HUB_PUCK) a PUCK on z as tall as a collar is wide (flat on the bed). R: the hub holds the nearest socket's floor with its
    full collar round it (R^2 = s0^2 + ro^2 at the least s0, up to the next 0.1). A floor further out (pushed out by a close neighbour: the
    2.0 between two bores) stands on its own collar, solid from the hub to its floor: a hub round the furthest floor would be O50 on a node with a close pair. A ball is never
    larger than HUB_R_MAX: where even the nearest floor lies further out, that one stands on its own collar too."""
    ms = members(k); ro = max(BORE_R + S[(k, nm)]["wall"] for nm, _, _ in ms)
    R = math.ceil(math.hypot(min(S[(k, nm)]["s0"] for nm, _, _ in ms), ro) * 10.0 - 1e-9) / 10.0
    kind = "disc" if (k in HUB_PUCK or all(abs(u[2]) < HUB_FLAT for _, _, u in ms)) else "ball"
    return dict(kind=kind, R=min(R, HUB_R_MAX) if kind == "ball" else R, ro=ro)


def node_body(k, S):
    """a drawn cage node (concept: plain bores; its make.py adds the port, the pockets and the crown): the hub (node_hub) and one straight
    round collar a socket from the centre to its mouth, its outside diameter constant (bore + 2 x wall). Nothing between the collars. A
    belly node K0..K3 also its sole pad: a flat O16 x 3.0 disc under the hub, its face 7.0 under the centre, nothing below it"""
    c = P(k); H = node_hub(k, S); col, cut = [], []
    for nm, o, u in members(k):
        s = S[(k, nm)]
        col.append(along(c, u, 0.0, s["s0"] + s["depth"], BORE_R + s["wall"], 64))
        cut.append(along(c, u, s["s0"], s["s0"] + s["depth"] + 1.0, BORE_R))
    hub = mf.Manifold.sphere(H["R"], 96).translate(c.tolist()) if H["kind"] == "ball" else cyl(c[0], c[1], c[2] - H["ro"], c[2] + H["ro"], H["R"], 96)
    body = U(col + [hub])
    if k in BELLY:                                                                  # a landing node: the hub sits on its sole pad (the Overseer's foot nodes: one solid PCTG body, the landing face its own, nothing glued under it)
        body = (body - box(-400, 400, -400, 400, c[2] - 60.0, c[2] - SOLE[1])) + cyl(c[0], c[1], c[2] - SOLE[1], c[2] - SOLE[1] + SOLE_T, SOLE[0], 96)
    return body - U(cut)


def printed_socket(k, S, back=3.0):
    """a socket printed into the chassis or the keel: (collar, bore) from 3.0 inside the wall's face to its mouth"""
    (nm, o, u), = members(k); s = S[(k, nm)]; ro = BORE_R + s["wall"]
    return along(P(k), u, -back, s["s0"] + s["depth"], ro), along(P(k), u, s["s0"], s["s0"] + s["depth"] + 30.0, BORE_R)


def rod_ends(S):
    """each rod floor to floor: {rod: (a, b)}"""
    return {f"{i}-{j}": (P(i) + S[(i, f"{i}-{j}")]["u"] * S[(i, f"{i}-{j}")]["s0"], P(j) + S[(j, f"{i}-{j}")]["u"] * S[(j, f"{i}-{j}")]["s0"]) for i, j in RODS}


def rods_mesh(S):
    return trimesh.util.concatenate([trimesh.creation.cylinder(radius=ROD_R, segment=[a, b], sections=24) for a, b in rod_ends(S).values()])


# ---- the body's concept envelopes ------------------------------------------------------------------------------------------------
def tub_outline(grow=0.0):
    (a0, a1, ay), (f0, f1, fy) = AFT_BAY, FC_BAY; g = grow
    return [(a0 - g, -ay - g), (a1 + g, -ay - g), (a1 + g, -fy - g), (f1 + g, -fy - g), (f1 + g, fy + g), (a1 + g, fy + g), (a1 + g, ay + g), (a0 - g, ay + g)]


def arm_frame(k):
    """an arm's root point, unit vector to its motor, the normal across it, and the root-to-motor distance"""
    a = np.array(ARM_ROOT[k]); b = np.array(MOTORS[k]); L = float(np.linalg.norm(b - a)); d = (b - a) / L
    return a, d, np.array([-d[1], d[0]]), L


def arm_h(k, s):
    """the arm's depth s out from its root: the wall's full height at the root, 7.0 where it meets the motor's base (ARM["seat"] from the
    motor's axis), through ARM["mid"] at ARM["mid_r"] from the axis (a top that bulges: depth ~ the square root of the moment's arm)"""
    L = arm_frame(k)[3]; s1, s2 = L - ARM["mid_r"], L - ARM["seat"]; h0, hm = (ARM["h"], ARM["mid"]) if MOTORS[k][0] > 0 else (ARM["h_aft"], ARM["mid_aft"])
    return h0 + (hm - h0) * s / s1 if s <= s1 else hm + (PAD_T - hm) * min(1.0, (s - s1) / (s2 - s1))


def arm_w(k, s):
    """the arm's width s out from its root: flared at the root (ARM["flare"]: its width there, and how far out the flare runs), then a
    straight taper to ARM["w1"] at the motor's base"""
    f = MOTORS[k][0] > 0; w0, w1 = (ARM["w"], ARM["w1"]) if f else (ARM["w_aft"], ARM["w1_aft"])      # the aft arms are 42 long, the front ones 76
    L = arm_frame(k)[3]; s2 = L - ARM["seat"]; w = w0 + (w1 - w0) * min(s, s2) / s2; wf, sf = ARM["flare"][0 if f else 1]
    return w + (wf - w0) * max(0.0, 1.0 - s / sf)


def arm_section(k, s, w, h=None, grow=0.0):
    """the arm's section s out from its root: w wide, its four corners cut off (ARM["cham"] on top, 3.0 on the bed), so the corner where the
    thrust's and the imbalance's bending add up is not there"""
    a, d, n, L = arm_frame(k); h = arm_h(k, s) if h is None else h; ct = min(ARM["cham"], h / 3.0); cb = 3.0; q = a + d * s; w2 = w / 2 + grow
    rt = min(ARM.get("rt", 0.0), w2, h - cb - 1.0)                                    # a rounded nose (the flow's side) instead of the top chamfers: radius rt
    if rt > ct:
        arc = [(w2 - rt + rt * math.cos(t), h - rt + rt * math.sin(t)) for t in np.linspace(0.0, math.pi / 2, 7)]
        top = arc + [(-x, z) for x, z in arc[::-1]]
        return [list(q + n * t) + [z] for t, z in [(-w2 + cb, 0.0), (w2 - cb, 0.0), (w2, cb)] + top + [(-w2, cb)]]
    return [list(q + n * t) + [z] for t, z in ((-w2 + cb, 0.0), (w2 - cb, 0.0), (w2, cb), (w2, h - ct), (w2 - ct, h), (-w2 + ct, h), (-w2, h - ct), (-w2, cb))]


def arm(k):
    """a tapered arm (second stress pass, 1 Dec; Spark: fix by shape, not by beefing up): full wall height at the root down to the pad's 7.0 at
    the motor's base, no ramp and no step on it; chamfered corners; the pad's rim run tangent into it"""
    a, d, n, L = arm_frame(k); mx, my = MOTORS[k]; b = np.array([mx, my]); w1 = arm_w(k, L)
    s1, s2 = L - ARM["mid_r"], L - ARM["seat"]; wm = arm_w(k, s1); sf = ARM["flare"][0 if mx > 0 else 1][1]
    fil = [[mx + PAD_R * math.cos(t), my + PAD_R * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (0.0, PAD_T)]
    back = [list(b - d * RIB_BACK + n * s * (w1 / 2 + 0.4)) + [z] for s in (1, -1) for z in (0.0, PAD_T)]   # the pad's ribs: its rim run tangent into the arm 14 back
    e = 0.3                                                                          # each piece runs 0.3 into the next (two hulls that only share a face leave a zero-thickness shell in the union)
    sec = lambda s_: arm_section(k, s_, arm_w(k, s_), arm_h(k, max(s_, 0.0)))
    cuts_ = sorted({-1.0, sf, s1, s2}); pieces = [hull_pts(sec(a_) + sec(min(b_ + e, s2))) for a_, b_ in zip(cuts_[:-1], cuts_[1:])]
    return U(pieces + [hull_pts(fil + back)])


def chassis(S):
    out_ = poly_z(tub_outline(WALL), 0.0, WALL_Z); room = poly_z(tub_outline(), FLOOR, WALL_Z + 1.0)
    solid = [out_] + [arm(k) for k in range(4)]
    cuts = [room]
    for (mx, my) in MOTORS:
        cuts += [cyl(mx + dx, my + dy, -1, PAD_T + 1, FIT.bore(2.0, "screw") / 2, 24) for dx in (-6.0, 6.0) for dy in (-6.0, 6.0)]
        cuts.append(cyl(mx, my, -1, PAD_T + 1, 3.0, 32))                           # the shaft's clip
    for x, y in KEEL_BOLTS:
        solid.append(cyl(x, y, 0.0, KEEL_BORE + 2.0, 4.2, 32)); cuts.append(cyl(x, y, -1.0, KEEL_BORE, FIT.insert("M3") / 2, 24))
    for k in PRINTED:
        if PRINTED[k] == "scout_v5_chassis":
            c, b = printed_socket(k, S); solid.append(c); cuts.append(b)
    ro = BOOM_BORE + 3.0                                                            # the boom's socket on the nose wall
    solid.append(along((XO, 0, BOOM["z"]), (1, 0, 0), -WALL, 1.0 + BOOM["depth"], ro)); cuts.append(along((BOOM["x0"], 0, BOOM["z"]), (1, 0, 0), 0.0, 60.0, BOOM_BORE))
    pw, pd = FIT.across(XT60["W"], "slide"), FIT.across(XT60["D"], "slide")         # the plug's pocket block, open on top (the plug drops in) and in front
    solid.append(box(XO - 0.1, XO + XT60["body"], PLUG_Y - pw / 2 - 2.0, PLUG_Y + pw / 2, 0.0, PLUG_Z + pd / 2))            # the pocket's floor and inboard wall the plug's whole length; its outboard wall only as far as the roof (its far corner was a hard point 3 from the left arm's flank: 1.6 of 0.5)
    solid.append(box(XO - 0.1, XO + PLUG_ROOF, PLUG_Y - pw / 2 - 2.0, PLUG_Y + pw / 2 + 2.0, 0.0, PLUG_Z + pd / 2))
    solid.append(hull_pts([[x, y, z] for y in (PLUG_Y - pw / 2 - 2.0, PLUG_Y + pw / 2 + 2.0) for x, z in ((XO - 0.1, 0.0), (XO - 0.1, WALL_Z), (XO + PLUG_ROOF - 4.0, WALL_Z), (XO + PLUG_ROOF, PLUG_Z + pd / 2), (XO + PLUG_ROOF, 0.0))]))   # a roof over the pocket's inner end, to the wall's top and sloping down to the pocket's walls: there the nose beam is a closed box round the plug (the open pocket left the wall alone between the left arm's root and the boom: 2.6 of 0.5)
    cuts += [box(XO, XO + PLUG_ROOF, PLUG_Y - pw / 2, PLUG_Y + pw / 2, PLUG_Z - pd / 2, PLUG_Z + pd / 2), box(XO + PLUG_ROOF - 0.01, XO + XT60["body"] + 1.0, PLUG_Y - pw / 2, PLUG_Y + pw / 2, PLUG_Z - pd / 2, 40.0),
             *[along((XO + 0.5, PLUG_Y + s_ * 3.6, PLUG_Z), (-1, 0, 0), 0.0, TAB_L[s_], TAB_R, 24) for s_ in (1, -1)]]                 # its two tabs back through an O4.6 hole each (a slot to the wall's top until the stress test: it cut the beam between the front arms at the left arm's root)
    m = (U(solid) - U(cuts)) - (room ^ box(-200, 200, -200, 200, FLOOR + 6.0 + 0.01, 100))                           # nothing of a collar inside the tub above the bosses
    return m ^ box(-BED, BED, -BED, BED, 0.0, 100)


def lid():
    return poly_z(tub_outline(WALL), WALL_Z, WALL_Z + LID_T)


def keel(S):
    """the battery tray, as strengthened by the stress test (tools/scout_v5_stress.py, 1 Dec: with the belly spokes on it the first keel read 2.5 of
    0.7): side walls 3.2 at the plate tapering to 2.4 at the bottom, no windows beside the pack (35 g of pack on one wall), a full front wall
    (the shear panel that takes the low spokes' and the nose forks' side loads up to the plate) with a window for the pack's lead, a wedge
    ledge outside each wall under the strap's notch (the wall's top chord across the gap in the plate). The hug (1 Dec): its eight sockets are the
    four hubs': a front hub's on the front face's bottom corner and under the floor on the side wall, an aft hub's under the floor beside the
    aft keel bolt and low on the side wall at the pack's front lip (never aft of the strap's gap, never low on the pack's bare wall: 2.9 of
    0.7 there); a gusset in each front corner of the bay, the front lip's top a shallow U up the walls to the plate, a cone round each low
    socket's root, the lead's window with its corners cut off (1.05 of 0.7 without them, 0.66 with)"""
    x0, x1 = KX0, KX1; yi = PACK["W"] / 2 + 0.5; yo = YKW; wt = 0.8
    solid = [box(min(x0, KEEL_BOLTS[2][0] - 6.0), max(x1, KEEL_BOLTS[0][0] + 6.0), -yo - wt, yo + wt, -KEEL_T, 0.0)]
    for s in (1, -1):
        solid.append(box(x0, x1, *sorted((s * yi, s * yo)), KEEL_Z0, 0.0))
        solid.append(hull_pts([[x, s * y, z] for x in (x0, x1) for y, z in ((yo - 0.1, 0.0), (yo + wt, 0.0), (yo + wt, -6.0), (yo - 0.1, -30.0))]))          # the taper, outside
        solid.append(hull_pts([[x, s * y, z] for x in (STRAP[0] - 9.0, STRAP[1] + 9.0) for y, z in ((yo + wt - 0.1, -5.0), (yo + wt + 4.0, -9.0), (yo + wt - 0.1, -15.0))]))   # the ledge under the strap's notch
    solid += [box(PX1, PX1 + KEEL_W, -yo, yo, KEEL_Z0, -20.0), box(x0, x0 + KEEL_W, -yo, yo, KEEL_Z0, -24.0),           # the pack's end lips (its lead passes over the front one)
              box(PX1, PX1 + 20.0, -yo, yo, -35.5, -33.1),                                                                # the flow sensor's tape land, wall to wall
              box(x1 - KEEL_W, x1, -yo, yo, KEEL_Z0, 0.0)]                                                                # the front wall, full height
    solid += [box(PX1, x1, *sorted((s * (yi - 1.2), s * yi)), KEEL_Z0, -29.0) for s in (1, -1)]                           # the walls 3.6 low in the lead's bay, where the low spokes' sockets and the land pull on them (a rough landing)
    for s in (1, -1):                                                                                                    # the hug's hubs (stress test, 1 Dec: 1.05 and 0.89 of 0.7 without them): a gusset in each front corner of the bay, behind the front hub's low socket,
        solid.append(hull_pts([[x, s * y, z] for z in (KEEL_Z0, GUS["z"]) for x, y in ((x1 - KEEL_W + 0.1, yi + 0.1), (x1 - KEEL_W - GUS["front"], yi + 0.1), (x1 - KEEL_W + 0.1, yi - GUS["front"]))]))
        g0, g1 = GUS["lip"]                                                                                              # and one over each end of the pack's front lip, from its top up the wall to the plate, behind the aft hub's low socket (the pack's lead passes between them)
        solid.append(hull_pts([[x, s * y, z] for x in (PX1, PX1 + KEEL_W) for y, z in ((yi + 0.1, -KEEL_T + 0.1), (yi - g0, -KEEL_T + 0.1), (yi - g1, -20.1), (yi + 0.1, -20.1))]))
    cuts = [box(PX1 + 12.0, x1 - 16.0, *sorted((s * (yi - 1), s * (yo + 3))), -27.0, -11.0) for s in (1, -1)]             # a window each side of the lead's bay (none beside the pack)
    c_ = 3.0; wy, wz = (2.0, 14.0), (-20.0, -KEEL_T - 4.6)                                                               # the pack's lead out through the front wall, towards the plug: a window with its corners cut off 3.0 (square corners until the hug: 0.70 of 0.7 at one with a hub's rods on the wall)
    cuts.append(hull_pts([[x, y, z] for x in (x1 - KEEL_W - 1.0, x1 + 1.0) for y, z in ((wy[0] + c_, wz[0]), (wy[1] - c_, wz[0]), (wy[1], wz[0] + c_), (wy[1], wz[1] - c_), (wy[1] - c_, wz[1]), (wy[0] + c_, wz[1]), (wy[0], wz[1] - c_), (wy[0], wz[0] + c_))]))
    cuts += [cyl(x, y, -10, 1, FIT.bore(3.0, "screw") / 2, 24) for x, y in KEEL_BOLTS]
    cuts.append(box(STRAP[0], STRAP[1], -yo - wt - 6, yo + wt + 6, -KEEL_T - 0.6, 0.1))                                  # the strap's gap: the plate open across its whole width, 3.0 under the chassis' floor
    room = box(x0 + KEEL_W, x1 - KEEL_W, -yi, yi, KEEL_Z0 - 1.0, -KEEL_T)                                               # the pack's and the flow sensor's bay: no collar stands in it
    for k in PRINTED_ALL:
        if PRINTED_ALL[k] == "scout_v5_keel":
            c, b = printed_socket(k, S); solid.append(c - room if k[:2] in ("BQ", "BL", "KT", "KU") else c); cuts.append(b)
            if k[:2] in ("BN", "BL"):                                               # a low socket's root: a cone from the wall out onto the collar (the rod's end moment bends the collar at the wall: 0.93 of 0.7 on a plain root)
                (nm, o, u), = members(k); ro = BORE_R + S[(k, nm)]["wall"]; e1 = np.cross(u, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
                ring = lambda s_, r: [P(k) + u * s_ + r * (math.cos(t) * e1 + math.sin(t) * e2) for t in np.linspace(0, 2 * math.pi, 32, endpoint=False)]
                cone = hull_pts(ring(-3.0, ro + GUS["flare"][0]) + ring(GUS["flare"][1], ro))
                solid.append((cone - room) ^ box(x0, x1, -yo - 20, yo + 20, KEEL_Z0, 0.0))
    return U(solid) - U(cuts)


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


# ---- the lights ------------------------------------------------------------------------------------------------------------------
def led_frame(side):
    """a front post's frame: (the strip's middle on the rod's axis, u along the rod (up), f forward square to it, w across)"""
    _, a, b = next(t for t in LED_POSTS if t[0] == side); u = P(b) - P(a); L = float(np.linalg.norm(u)); u /= L
    f = np.array([1.0, 0, 0]) - u[0] * u; f /= np.linalg.norm(f)
    return (P(a) + P(b)) / 2 + u * LED["up"], u, f, np.cross(u, f)


def _led_T(side):
    c, u, f, w = led_frame(side); T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = f, w, u, c    # local x forward, y across, z along the rod
    return T


def led_carrier_local():
    """the strip's carrier in the post's frame (x forward, y across, z along the rod, the rod's axis at x = y = 0): a floor bar with a lip
    each side and two saddles pushed onto the rod from the front (a slot the fit table's slide wide, its round end on the rod), bonded with the
    cage's resin. The strip's adhesive sits on the floor's flat face."""
    ws = FIT.across(LED["w"], "slide"); W = ws / 2 + LED["lip"][0]; L = LED["n"] * LED["cut"] / 2 + LED["over"]; x0 = LED["off"]; x1 = x0 + LED["floor"]
    bar = box(x0, x1, -W, W, -L, L) + box(x1 - 0.1, x1 + LED["lip"][1], -W, -ws / 2, -L, L) + box(x1 - 0.1, x1 + LED["lip"][1], ws / 2, W, -L, L)
    sw = FIT.across(2 * ROD_R, "slide") / 2; sad = []; t = 2.0
    for zc in (-LED["sad"][1], LED["sad"][1]):                                      # a saddle: two 2.0 cheeks back past the rod; the rod seats on the floor bar itself (LED["off"] 1.8: the members K4-R0 / K4-R7 are 139 long, the 77 bar stands clear of both nodes' collars; 5.8 with a web of its own on the 101 posts until the hug)
        z0, z1 = zc - LED["sad"][0] / 2, zc + LED["sad"][0] / 2
        sad += [box(-ROD_R - 0.4, x0 + 0.1, sy * sw if sy > 0 else -sw - t, sw + t if sy > 0 else -sw, z0, z1) for sy in (1, -1)] + [box(sw, sw + t, -sw - 0.1, sw + 0.1, z0, z1)]
    return bar + U(sad)


def led_strip_local():
    x1 = LED["off"] + LED["floor"]; L = LED["n"] * LED["cut"] / 2
    return box(x1, x1 + LED["t"], -LED["w"] / 2, LED["w"] / 2, -L, L)


def led_carrier(side):
    return led_carrier_local().transform(_led_T(side)[:3, :4])


def led_strip(side):
    return led_strip_local().transform(_led_T(side)[:3, :4])


LEAD_WIN = dict(y=(-11.1, -6.4), z=(10.6, 12.8))    # where both leads cross the nose beam: a closed window through it beside the boom's socket, 2.6 of beam over it (no notch in the beam's top). Until the second stress pass a 5.6 x 2.6 notch in the wall's top over the boom's socket (1.1 of 0.7 at its corner under a hand's 50 N)
FLOW_HOLE = dict(x=(18.6, 24.6), y=(-1.5, 1.5))   # the flow sensor's lead (SH1.0-4P) up into the tub: 6 x 3 through the keel's top plate and the chassis' floor, on the axis between the front keel bosses (y +-6), in front of the FC (x 18)
USB_WIN = dict(x=(-15.9, -3.1), z0=8.4, slope=68.0)       # the FC's USB-C (E: on the -y edge, its battery pads on the nose edge, the 6P opposite; x of the port E): the -y wall notched from its top down to z 8.4, 12.8 wide through the corner gusset too, for a plug's overmold 12 x 6.5 x 22 with the lid off
LEAD_SLOT = (XO + 0.6, -7.5, 11.7)                 # the leads in the window, side by side
LEAD_RISE = (XO + 11.0 + 2.2, XO + 11.0 + 2.2)        # the two risers' x (left lead, right lead): in front of the boom block, beside the boom (off the plug block's outboard corner and over the block until its pocket was roofed)


def lead_runs(side):
    """a strip's two-wire lead as two runs of points: (on the cage: off the strip's lower end, round the bar's end over the member's top to
    behind it, down behind it, across to the rod from the nose node to the front hub and along its outboard side, across to the hub's rod
    up to the keel and up on top of it; clear of the nodes' collars, and every piece free to lift straight up: it is laid on from above),
    (on the body: under the nose, up in front of the boom block and in through the window beside the boom's socket)"""
    _, a, b = next(t for t in LED_POSTS if t[0] == side); sy = 1.0 if side == "l" else -1.0; hub_, bq = ("K0", "BQ0") if side == "l" else ("K3", "BQ3")
    c, u, f, w = led_frame(side); Lp = float(np.linalg.norm(P(b) - P(a))); lo = Lp / 2 + LED["up"] - LED["n"] * LED["cut"] / 2 - LED["over"]   # the bar's lower end, from the nose node
    top = lambda d: (lambda n: n / np.linalg.norm(n))(np.array([0, 0, 1.0]) - d[2] * d)                # square to a rod, as near up as it goes
    uk = P(hub_) - P(a); Lk = float(np.linalg.norm(uk)); uk /= Lk; us = P(bq) - P(hub_); Ls = float(np.linalg.norm(us)); us /= Ls
    out_ = np.cross(uk, [0, 0, 1.0]) * sy; out_ /= np.linalg.norm(out_); out_ *= np.sign(out_[1] * sy)   # level, square to the hub's rod, outboard
    o = 3.3; t_ = top(u)
    cage = [P(a) + u * (lo - 2.0) + f * (LED["off"] + LED["floor"]) + t_ * 5.6, P(a) + u * (lo - 4.0) + f * 0.5 + t_ * 5.0, P(a) + u * (lo - 6.0) - f * o + t_ * 2.5,   # off the strip's end pads at the bar's lower upper corner, over the member's top to behind it
            P(a) + u * (lo - 8.0) - f * o, P(a) + u * 27.0 - f * o,                                                                                 # down behind the member
            P(a) + uk * 27.0 + out_ * o, P(hub_) - uk * 24.0 + out_ * o,                                                                            # across to the hub's rod, along its outboard side
            P(hub_) + uk * (-14.0) + np.array([0, 0, 13.0]) + out_ * 0.0, P(hub_) + np.array([0, 0, 13.0]),                                           # up over the hub's top, above the stay's collar (2 Dec: it leaves the hub inboard and up)
            P(hub_) + us * 24.0 + top(us) * o, P(bq) - us * 12.0 + top(us) * o]                                                                     # across to the hub's upper rod and up on top of it
    k = 0 if side == "l" else 1; rx, ry = LEAD_RISE[k], LEAD_SLOT[1] - 2.5 * k; ux = XO + 6.0
    body = [cage[-1], np.array([ux + 4.4, 27.0 if side == "l" else -27.0, -1.1]), np.array([rx, ry, -1.1])]   # under the nose: taped under the plug block (left) or the nose beam (right)
    body += [np.array([rx, ry, LEAD_SLOT[2]]), np.array([XO - WALL - 5.5, ry, LEAD_SLOT[2]])]
    return cage, body


def lead_mesh(pts):
    r = LED["lead_r"]
    return U([man(trimesh.creation.cylinder(radius=r, segment=[a, b], sections=16)) for a, b in zip(pts[:-1], pts[1:])] + [mf.Manifold.sphere(r, 16).translate(list(map(float, q))) for q in pts])


SWITCH = dict(box=(20.0, 10.0, 3.5))                # the RC switch (3-5 V, 2 A, on over 1.5 ms: B0CQY4MH9G), E size


def switch_mesh():
    L, W, H = SWITCH["box"]
    return box(-36.0, -36.0 + W, -L / 2, L / 2, 10.3, 10.3 + H)                    # taped on the UBEC's top, under the lid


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
    """tools/scout_cage_loads.py on this cage: 35 g crash on the hull face the CG ray leaves through (14 directions), a 35 g corner hit on
    every hull node alone, landing 6 g on the four belly nodes, rough landings 6 g, a landing on each side face; the core one rigid body
    at its CG, the printed sockets stiff to it"""
    import io, contextlib, scout_cage as sc, scout_cage_loads as sl
    sc.NODES, sc.RODS, sc.TIES, sc.TIE_ROOTS = {("K%d" % BELLY.index(k) if k in BELLY else k): v for k, v in NODES.items() if k not in HEAD_PRINTED}, [r for r in RODS if r not in HEAD_RODS], [], {}   # the head's stays are tools/scout_v5_head_mount.py's
    sc.PRINTED = dict(PRINTED)
    sc.BASE = {}                                                                    # nothing of the body lands: the belly nodes K0..K3 are the model's skids
    sc.BRIDGES = []; sc.GROUPS = sc._groups(); sc.GROUP_OF = {k: g for g in sc.GROUPS for k in g}; sc.RODS_CARBON = list(sc.RODS)
    sl.core_mass = lambda: (core_g, np.asarray(core_cg, float))
    log = []
    with contextlib.redirect_stdout(io.StringIO()):
        s_, rec = sl.run(nodes=sc.NODES, rods=sc.RODS, ties=sc.TIES, dry=True, log=lambda *a: log.append(" ".join(str(x) for x in a)), node_hits=True, side_landing=True)
    return rec, log


def hull_clear():
    """a flat wall or floor from any direction (20,000) against the hull of the cage's nodes: how far inside it the swept props and the
    nodding head stay (negative: the wall meets a prop or the camera before the cage)"""
    H = np.array([NODES[k] for k in NODE_PARTS], float)
    pp = np.array([(mx + PROP_R * math.cos(t), my + PROP_R * math.sin(t), z) for mx, my in MOTORS for t in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (Z_PROP - Z_SWEEP, Z_PROP + Z_SWEEP)])
    mov = tm(cradle_local() + camera_local())
    hp = np.vstack([trimesh.transform_points(mov.vertices, pose(d)) for d in np.arange(NOD[0], NOD[1] + 0.1, 2.5)])
    D = np.random.default_rng(0).normal(size=(20000, 3)); D /= np.linalg.norm(D, axis=1)[:, None]
    h = (H @ D.T).max(0)
    return float((h - (pp @ D.T).max(0)).min()), float((h - (hp @ D.T).max(0)).min())


def in_view(p, nod):
    """is p inside the camera's frame at nod (deg)?"""
    T = pose(nod); lens = T[:3, 3] + T[:3, 0] * (CAM["back"] + CAM["depth"] + CAM["lens"][0])
    d = np.asarray(p, float) - lens; f, r, u = d @ T[:3, 0], d @ T[:3, 1], d @ T[:3, 2]
    return f > 0 and abs(math.atan2(r, f)) < HFOV and abs(math.atan2(u, f)) < VFOV


def checks(S, M, cg=None):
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
    out["head in the cage"] = (f"x <= {v[:, 0].max():.1f} (nose flat {FLAT:.0f}), z {v[:, 2].min():.1f}..{v[:, 2].max():.1f} (the nose node {NB_Z}, roof {ZR})",
                               "OK: 3 inside" if v[:, 0].max() <= FLAT - 3 and v[:, 2].max() <= ZR - 3 and v[:, 2].min() >= NB_Z + 3 else "OUTSIDE")
    out["head to discs"] = (round(min(disc_dist(p) for p in v[::7]), 1), "the nodding cradle and camera to the swept discs (r 64.7 + 4, +-4): need 5")
    top = max(M[k].bounds[1][2] for k in ("chassis", "lid"))
    out["body under the props"] = (round(Z_PROP - Z_SWEEP - top, 1), f"the lid's top z {top:.1f} under the swept band's bottom {Z_PROP - Z_SWEEP:.1f} (need 3)")
    e = M["chassis"].extents
    out["chassis on the bed"] = (f"{e[0]:.1f} x {e[1]:.1f} x {e[2]:.1f}", "OK" if max(e[:2]) <= 2 * BED + 0.01 else "TOO BIG for the A1 mini's 180")
    lens = (PX1 + 11.5, 0.0, -42.0)
    out["flow sensor"] = (f"lens ({lens[0]:.0f}, 0, {lens[2]:.0f}) at the keel's bottom", "nothing below it but the ground: the belly nodes' soles are at z %.1f" % (ZB - SOLE[1]))
    low = min(m.bounds[0][2] for nm, m in M.items() if not nm.startswith(("node_k", "cage_rods")))
    out["lands on the cage"] = (round(low - (ZB - SOLE[1]), 1), f"the lowest of everything but the belly nodes (z {low:.1f}) over their soles' plane z {ZB - SOLE[1]:.1f} (need 5: the frame model's 35 g belly crash moves them under 1)")
    lp = np.vstack([trimesh.transform_points(tm(led_carrier_local() + led_strip_local()).vertices, _led_T(sd)) for sd, _, _ in LED_POSTS])
    out["lights to discs"] = (round(min(disc_dist(p) for p in lp), 1), "the carriers and strips to the swept discs (need 8: they stand in front of members that are 12 off)")
    lv = [f"{nod:.0f}" for nod in np.arange(NOD[0], NOD[1] + 0.1, 2.5) if any(in_view(p, nod) for p in lp[::3])]
    behind = []
    for sd, _, _ in LED_POSTS:
        c_, u_, f_, w_ = led_frame(sd); face = c_ + f_ * (LED["off"] + LED["floor"] + LED["t"])
        for nod in np.arange(NOD[0], NOD[1] + 0.1, 2.5):
            T = pose(nod); lens = T[:3, 3] + T[:3, 0] * (CAM["back"] + CAM["depth"] + CAM["lens"][0]); behind.append(float((face - lens) @ f_))
    out["lights and the lens"] = (f"{'out of view' if not lv else 'IN VIEW at ' + ', '.join(lv)}; lens {min(behind):.1f} behind the strips' faces",
                                  "the strips emit forward of their faces: the lens is behind that plane at every nod (need > 0), so no direct light reaches it; the carriers' lips shade it too")
    hc = hull_clear()
    out["props inside the hull"] = (round(hc[0], 1), "a flat wall or floor from any direction meets the cage first by this much (the half cage: -5.8, a prop first on a tilted corner landing); need 12 (the belly nodes are as far in as this lets them come)")
    out["head inside the hull"] = (round(hc[1], 1), "the nodding camera and cradle, the same (need 3)")
    from scipy.spatial import ConvexHull
    ks = np.array([P(k)[:2] for k in BELLY]); cgz = cg[2] if cg is not None else 0.0; cgxy = np.asarray(cg[:2], float) if cg is not None else np.zeros(2); hh = cgz - (ZB - SOLE[1])
    hw = float(min(-(eq[:2] @ cgxy + eq[2]) for eq in ConvexHull(ks).equations))    # from the CG's plumb line to the nearest edge of the polygon the soles' centres stand on
    out["tip-over"] = (f"{math.degrees(math.atan(hw / hh)):.1f} deg", f"the slope (or a side load of {hw / hh:.2f} g) that tips it over the nearest edge of the polygon its {len(BELLY)} soles stand on ({ks[:, 0].max() - ks[:, 0].min():g} x {ks[:, 1].max() - ks[:, 1].min():g}; "
                       f"that edge {hw:.1f} from the CG's plumb line), the CG {hh:.1f} over them; need 35 deg; the frame model's rough landings come down 20 deg tipped: {(hw / hh) / math.tan(math.radians(20.0)):.1f} times that slope's tangent. Tipped over, it lies on the waist: every prop stays 12 inside the hull")
    return out


MOTOR_MESHES = ("parts/scout_motor_1/part.stl", "parts/scout_motor_2/part.stl", "parts/scout_motor_3/part.stl", "parts/scout_motor_4/part.stl")   # the EMAX 2004's CAD, named in full so tools/sweep.py sees them in use


def write(S):
    M = {}
    M["chassis"] = tm(chassis(S)); M["lid"] = tm(lid()); M["keel"] = tm(keel(S))
    M["head_frame"] = tm(head_frame()); M["cradle"] = tm(cradle_local().transform(pose(0.0)[:3, :4]))
    M["camera"] = tm(camera_local().transform(pose(0.0)[:3, :4])); M["servo"] = tm(servo_local().transform(servo_T()[:3, :4]))
    M["boom"] = trimesh.creation.cylinder(radius=BOOM["r"], segment=[(BOOM["x0"], 0, BOOM["z"]), (BOOM["x1"], 0, BOOM["z"])], sections=32)
    for k, (mx, my) in enumerate(MOTORS, 1):
        m = trimesh.load(os.path.join(ROOT, MOTOR_MESHES[k - 1]), force="mesh")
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
    for side, _, _ in LED_POSTS:
        M[f"led_carrier_{side}"] = tm(led_carrier(side)); M[f"led_strip_{side}"] = tm(led_strip(side))
        cg_, bd_ = lead_runs(side); M[f"led_lead_{side}"] = tm(lead_mesh(cg_)); M[f"led_wire_{side}"] = tm(lead_mesh(bd_))
    M["led_switch"] = tm(switch_mesh())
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
    "led": "https://www.amazon.com/dp/B0F1YPP6QS (Clearhill 5 V COB strip, 4000 K, CRI 90, 8 wide, cut every 25; bought for the v4 probe)",
    "switch": "https://www.amazon.com/dp/B0CQY4MH9G (Mwrode 3-5 V RC switch, 2 A, on over 1.5 ms; found by search on 1 Dec, the page not opened: check before buying)",
    "resin": "https://www.amazon.com/dp/B00BAFB8NM (West System G/flex 650-8, 2 x 4 oz: the sockets' resin; on hand from the Overseer cage: check)",
}

# the electronics' notes (2 Dec parts-list check: maker numbers M, estimates E; the electrical budget is tools/scout_v5_fit.py power(), the leads' routes its cables())
HARDWARE_NOTE = ' Hardware bill (fasteners the build uses, E counts; only the 16 motor screws have a listing, Spark picks one M2 / M2.5 / M3 screw kit with an Amazon listing): M2 x 10 socket cap 16 (motors, listed); M2 x 5 8 (props); M3 x 8 cap 9 (FC 4, keel 4, camera idler 1); M2.5 x 5 4 (Radxa); M2 x 8 self-tapper 3 (lid) + 1 (SG90 tab) + 2 (horn); M3 / M2.5 / M2 heat-set inserts 4 + 4 + 4 (kit B0GYSWFVG7); 220 uF 35 V cap 1 (on hand); 14 AWG silicone red / black 0.3 m, 22-26 AWG for the Radxa, servo and receiver leads, 28 AWG for the strips.'
NOTE_EXTRA = {'xt': "; the XT60W pair (M Amass XT60W-F manual): 35 A continuous at 12 AWG (one reseller says 30), 80 V, 20.2 x 15.5 x 8.1 each half, 33.0 mated; the leads are 14 AWG (O3.1 E: a 12 AWG's O4.0 does not bend inside the 7 mm between the nose wall and the FC); the pair is the same pin as a plain XT60", 'motor': "; M: 12 x 12 pattern, 1.5 mm T-mount shaft, 12N14P, 4-6S, 18 g with its leads (120 mm of 24 AWG silicone, about O1.3 E); KV is not on record (D19: 3000 KV is the worst: 1090 g and 30 A at 16 V with the 5125, 33 A at 16.8 V): Spark reads one motor's label; the M2 x 10 goes 3.0 into the base (C: 10 - 7.0 of pad): the base's thread depth is unread, a dry fit on one motor shows the tip clear of the winding", 'blades': "; check the page before buying: the 5125 is sold with a 1.5 mm T-mount hole and with a 5 mm hole, and this listing's title says 2204-2206: it must be the 1.5 mm one (M getfpv.com); 2 x M2 x 5 a prop (8: no listing yet, see the hardware note); 2.5 pitch, 5.1 in, 3 blade (M)", 'servo': "; SG90 (M typical datasheet): 22.2 x 11.8 x 31 over the ears, 9 g, 4.8-6 V, stall 0.65 A at 4.8 V, 1.8 kg cm; its 3-wire lead is cut: signal onto the FC's M5 pad, + and - onto the UBEC's pads (no plug)", 'camera': "; the listing's page could not be opened here (503): the size, the mass and the USB-C plug are E until Spark measures the camera (the repo's other camera numbers are for the DECXIN); powered from the Radxa's host port (500 mA at most, M)", 'led_switch': "; powered from the FC's 5 V with the strips (one rail, one ground); 3-5 V, 2 A, on above 1.5 ms is the class every 3-5 V RC switch listing gives (PowerHobby, Ayzeze: M), this listing's page is unread; M6's 3.3 V signal is inside its 3-5 V"}
FC_NOTE = "on hand; MicoAir743v2-AIO-35A (https://micoair.com/flightcontroller_micoair743v2_aio_35a/): 36 x 36 x 8, 10 g, 4 x O3 on 25.5 square (M); 4 x 35 A continuous ESC, 2-6S, DShot, 'good cooling required' (M); 5 V 2 A BEC for the FC, the XR2, the flow sensor and the lights (M, 0.64 A E); M5 / M6 are one output group (50 Hz PWM, 3.3 V): the SG90 on M5, the light switch on M6 (M). 36 x 36 at the origin on 4 M3 posts (grommets), component side up, its battery pads' edge to the nose: the XT60's two 14 AWG leads (tabs 7.2 apart at y 12.4 and 19.6) run 7 mm to them, a 220 uF 35 V cap lies flat across the pads; motor leads in over the arm-root grooves to the FC's corner pads (E: the pad layout is not on the maker's page, Spark: a photo of the board). Its USB-C (E: on the -y edge, the battery pads on the next edge; Spark: a photo of the board says which side and where along it) has its plug's way out through a 12.8 wide notch in the -y wall's top (x -15.9..-3.1, down to z 8.4, its forward end sloped, a sill under it): with the lid off and the cage on a plug's overmold 12 x 6.5 x 22 goes in and out (assembly check PLUG: mating length 6.5 + 5 of finger); the FC stays in to configure and flash"
UBEC_NOTE = "on hand; a 5 V 5 A UBEC: its label is unread (dimensions.md Q4: makers 43-50 x 17-25 x 7-10, 11-21 g; the drawn 17 x 61 x 8, 15 g is E): Spark reads its input range (it must take 4S, 16.8 V: a 2-6S label) and its size; across the floor behind the FC on tape; its 5 V to the Radxa's GPIO pads 2 / 4 and the SG90, its input from the FC's battery pads. Budget (assembly check POWER): Radxa 1.5 + camera 0.5 + SG90 stall 0.65 = 2.65 A of 5 (80 % = 4.0)"
RADXA_NOTE = "on hand; Radxa Zero 3W: 65 x 30, 4 x O2.8 on 57.85 x 22.85 (M Radxa STEP, 22 Oct); 5 V only (M docs.radxa.com: a 5 V 2 A source asked, the brief says 1 A), from the UBEC onto the header's pads 2 / 4 and 6 (the board has no header); USB-C 2 is the host for the camera, 500 mA at most (M); its UART to the FC's UART4 on the header's pads; across the aft bay on 4 M2.5 posts, its ports' edge at the aft wall's window (E: which way round is the drawn part's)"
XR2_NOTE = "on hand; RadioMaster XR2 Nano 2.4 GHz ELRS (M radiomasterrc.com, getfpv.com): 16 x 12 x 6, 0.8 g, an integrated tower antenna, 5 V, CRSF on the FC's GPS port (UART3, set RC_CRSF_PRT_CFG). The drawn mesh (34.5 x 13 x 4, the v4 'XR2 + antenna') is not that shape: Spark says which receiver it is. Flat on the floor under the Radxa on tape: its antenna sits under the Radxa's ground plane and inside the carbon cage (E, an RF risk that no check sees): a range test before the first flight; if the link drops, the XR2 goes on the lid's top in the central strip (|y| < 9.6: no disc reaches it) with a 6 x 2 slot for its leads"
FLOW_NOTE = "on hand; MicoAir MTF-02P: 21.6 x 16 x 6.5, 1.5 g, SH1.0-4P on a short edge, flow FOV 42 deg (M micoair.com), 5 V from the FC; under its tape land at the keel's front bottom, looking down. Its lead goes up through the land's slot into the keel's bay, then through a 6 x 3 hole in the keel's top plate and the chassis' floor (x 18.6..24.6, y +-1.5: between the front keel bosses, in front of the FC), to a plug in the FC's port"
PACK_NOTE = "on hand; centred at x {x} for the balance, its lead out the front end up to the plug on the nose wall; strap: {strap}. Unread on the pack (Spark, one look): the C rating (full throttle is 133 A = 89 C: a thrust cap, PX4 MPC_THR_MAX, keeps a 1500 mAh pack and the 35 A plug inside their ratings), its plug's gender (D17: the drone's plug is the M, so the pack must carry the F) and its lead's length (the route to the plug's back is 121 mm of 14 AWG: a 100 mm lead is too short)"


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
        f"one flat PCTG print inside the A1 mini's 180, floor down: floor {FLOOR}, walls {WALL} to z {WALL_Z}; arms {ARM['w']:.0f} x {ARM['h']:.1f} at the root, tapered, to solid O{2 * PAD_R:.0f} x {PAD_T:.0f} pads with their rims run tangent into the arm (no lone bosses), "
        f"4 x M2 x 10 up into each 2004; hand calc: handling 50 N on a pad margin 2.6, thrust + 35 g with the 0.25 fatigue knock-down margin 2.3; the 6 fork sockets at z {ZS}, the boom's 6.2 socket and the XT60's pocket block on the nose wall, "
        "4 M3 insert bosses for the keel; the FC's and the Radxa's posts and the lid's screws come with the drawn part", "PCTG", 0.9)
    add("lid", "lid: the cover over the electronics (CONCEPT envelope; next: make.py)", "structure", "frame", "#c9d6e2", g("lid"), "C",
        f"a {LID_T} PCTG plate on the walls' top, z {WALL_Z}..{WALL_Z + LID_T}: {Z_PROP - Z_SWEEP - WALL_Z - LID_T:.1f} under the props' swept band; with the tub it closes the box the arms root in (the Overseer's two plates); vents and screws with the drawn part", "PCTG", 0.45)
    add("keel", "keel: the battery tray under the floor, the flow sensor's land, the nose forks' sockets (CONCEPT envelope; next: make.py)", "structure", "battery", "#9fb4cc", g("keel"), "C",
        f"on 4 x M3 x 8 up into the chassis' inserts (the Overseer's tray on its base); the pack up from below between two {KEEL_W} walls, {FOAM:.0f} of foam over it, one 16 mm hook-and-loop strap through two slots and over the top plate; no latch; PCTG", "PCTG")
    add("pack", f"battery: 4S 1500 LiPo ({PACK['L']:.0f} x {PACK['W']:.0f} x {PACK['H']:.0f}, {PACK['m']:.0f} g) and its lead ({PACK['m_plug']:.0f} g E)", "bought", "battery", "#3a3f47", PACK["m"] + PACK["m_plug"], "P",
        PACK_NOTE.format(x=PACK_X, strap=BOUGHT["strap"]))
    add("xt60", "the drone's plug: Amass XT60W-M in its pocket on the chassis' nose wall", "bought", "battery", "#e0b020", 4.0, "E",
        f"{BOUGHT['xt60']}; slid into the pocket from the front (slide fit {FIT.across(XT60['W'], 'slide'):.1f} x {FIT.across(XT60['D'], 'slide'):.1f}) and epoxied; its two tabs back through their holes in the wall, the leads soldered on inside, to the FC's pads; the pack's XT60W-F plugs in from the front, a thumb above and a finger below")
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
    add("fc", "FC MicoAir743 AIO", "bought", "electronics", "#1f6f3f", 10.0, "P", FC_NOTE)
    add("ubec", "UBEC", "bought", "electronics", "#2b5d8a", 15.0, "P", UBEC_NOTE)
    add("radxa", "Radxa Zero 3W", "bought", "electronics", "#2b5d8a", 10.0, "P", RADXA_NOTE)
    add("xr2", "XR2 receiver", "bought", "electronics", "#2b5d8a", 1.0, "P", XR2_NOTE)
    add("flow", "flow MTF-02P", "bought", "electronics", "#2b5d8a", 1.5, "P", FLOW_NOTE)
    L = sum(float(np.linalg.norm(b - a)) for a, b in rod_ends(S).values())
    add("cage_rods", f"full cage v5, rods (3.0 carbon): {len(RODS)} rods, {L / 1000:.2f} m, cut floor to floor", "cage", "cage", "#2b2b2b", L * ROD_G_MM, "C",
        f"{BOUGHT['rod3']}; resin {BOUGHT['resin']}; ring at z {ZR} (flats {FLAT:.0f}, open at the nose and tail) and the roof's truss, the waist at z {ZF}: side and tail nodes at the flats and four tip nodes at (+-{QW:g}, +-{QW:g}) with a belt between them and two posts from each tip node up to the ring; "
        f"the belly hugs the body: four hubs beside the keel at ({KF[0]:g} / {KA[0]:g}, +-{KF[1]:g}, {ZB:.0f}) on two short rods each from the keel's 8 sockets, the nose node at ({FLAT:.0f}, 0, {NB_Z:.0f}), three rods from every hub out to the waist; "
        f"the drone lands on the five; forks to the chassis' 6 sockets; the cut list is in the appendix")
    for k in NODE_PARTS:
        ms = members(k)
        add(f"node_{k.lower()}", f"cage node {k}: a plain hub and {len(ms)} straight socket collars (drawn)", "structure", "cage", "#eef2f5", g(f"node_{k.lower()}"), "C",
            "; ".join(f"{nm} bore 3.2 x {S[(k, nm)]['depth']:.1f}, wall {S[(k, nm)]['wall']:.2f}, floor {S[(k, nm)]['s0']:.1f} from the centre" for nm, _, _ in ms) + "; PCTG", "PCTG", 0.95)
    amp = LED["n"] * LED["cut"] / 1000 * LED["w_per_m"] / 5.0
    for side, a_, b_ in LED_POSTS:
        sd = "left" if side == "l" else "right"
        add(f"led_carrier_{side}", f"light carrier, {sd}: the strip's channel on the front member {a_}-{b_} (CONCEPT envelope; next: make.py)", "structure", "lights", "#e8e2d0", g(f"led_carrier_{side}"), "C",
            f"a {LED['floor']} floor bar {2 * LED['n'] * LED['cut'] / 2 + 2 * LED['over']:.0f} long with a {LED['lip'][0]} x {LED['lip'][1]} lip each side (the strip's slot {FIT.across(LED['w'], 'slide'):.1f}, the fit table's slide), two saddles pushed onto the 3.0 rod from the front "
            f"(slot {FIT.across(2 * ROD_R, 'slide'):.1f}) and bonded with the cage's resin; the strip's adhesive on the floor's flat face, never on the rod; faces straight forward (the member lies in the nose flat's plane), leaning 39 deg in from the vertical beside the camera; PCTG", "PCTG")
        add(f"led_strip_{side}", f"light strip, {sd}: Clearhill 5 V COB, {LED['n']} x {LED['cut']:.0f} = {LED['n'] * LED['cut']:.0f} x {LED['w']:.0f}, 4000 K, CRI 90", "bought", "lights", "#fff4c2", LED["n"] * LED["cut"] * 0.012, "E",
            f"{BOUGHT['led']}; {LED['n'] * LED['cut'] / 1000 * LED['w_per_m']:.1f} W, {amp * 1000:.0f} mA at 5 V a side ({2 * amp * 1000:.0f} mA both: the FC's 5 V BEC gives 2 A); on the carrier's flat floor by its own adhesive, top to bottom of the front member, "
            "behind the lens' plane at every nod (no direct light into the lens) and outside its view")
        add(f"led_lead_{side}", f"light lead, {sd}, on the cage: two 28 AWG silicone wires from the strip's lower end down its member, along the rod from the nose node to the front hub and up the hub's rod to the keel", "bought", "lights", "#c0392b", 0.9, "E",
            "tied on top of the rods with the cage's resin dabs or 2.5 mm ties")
        add(f"led_wire_{side}", f"light lead, {sd}, on the body: under the nose, up in front of the boom block and in through the window in the nose beam beside the boom's socket to the switch", "bought", "lights", "#c0392b", 0.6, "E",
            "taped under the nose beam and the plug block; in the tub it runs with the XT60's leads past the FC to the switch on the UBEC")
    add("led_switch", "light switch: 3-5 V RC switch (on over 1.5 ms) on a spare FC output", "bought", "lights", "#2b5d8a", 2.0, "E",
        f"{BOUGHT['switch']}; the DRV8833 is gone with the probe: the strips' + on the FC's 5 V, their - through this switch, its signal on a spare FC PWM output (M5..M8: an RC AUX passthrough in PX4, so a transmitter switch or the Radxa turns the lights on); "
        f"{2 * amp * 1000:.0f} mA of its 2 A; taped on the UBEC's top under the lid (size E)")
    for r in rows:                                                                 # the 2 Dec parts-list check's notes (maker numbers M, estimates E)
        r["note"] += NOTE_EXTRA.get(r["id"][len("scout_v5_"):].rstrip("_0123456789"), "")
    for r in rows:                                                                 # a part with a make.py is the drawn prototype, not the envelope
        if os.path.exists(os.path.join(ROOT, "parts", r["id"], "make.py")):
            r["name"] = re.sub(r" ?\((CONCEPT envelope|drawn; CONCEPT)[^)]*\)", f" (drawn prototype, parts/{r['id']}/make.py)", r["name"]); r["version"] = "prototype 1 Dec"
    return rows


# the study behind the full cage (1 Dec; the same frame model, the same 35 g set with a corner hit on every hull node alone, landings 6 g). Half = the v5 half cage
# as queued (17 nodes, 36 rods, flat roof on a mast, sized without the corner hits); thrust from dimensions.md A (EMAX's table, Gemfan SL5125, 16 V).
STUDY = """<h3>Half cage against full cage (1 Dec)</h3>
<table><tr><th>same frame model, same cases</th><th>half cage (as queued)</th><th>full cage (this design)</th></tr>
<tr><td>cage: rods + nodes</td><td>36 rods 3.31 m 36 g + 17 nodes 55 g = 92 g</td><td>62 rods 6.6 m 73 g + 21 nodes 105 g = 178 g (+86)</td></tr>
<tr><td>chassis / keel / feet / lights</td><td>98 g (with the mast's outriggers) / 38 g / 4 g / none</td><td>114 g / 59 g / none (lands on the cage) / 15 g: +48 g, of it +33 g the stress test's strengthening, +15 g the lights</td></tr>
<tr><td>the drone, all up (E)</td><td>622 g</td><td>760 g (+138 g: cage +86, strengthening +33, lights +15, feet -4, longer keel +8)</td></tr>
<tr><td>worst deflection, 35 g on a face (14 directions)</td><td>7.4 mm</td><td>1.3 mm</td></tr>
<tr><td>35 g on ONE ring corner (a wall's edge, a beam)</td><td>49 mm: the ring folds into the prop (16 mm away)</td><td>0.4 mm</td></tr>
<tr><td>stiffness per gram of cage (35 g load / deflection / cage mass)</td><td>0.32 N/mm/g on a face, 0.05 on a corner</td><td>1.1 N/mm/g on a face, 3.9 on a corner</td></tr>
<tr><td>landing 6 g from below / on a side face</td><td>0.6 mm, on the keel's four feet 19 mm apart / 0.36 mm</td><td>0.2 mm, on four belly nodes 244 mm square (239 since the taper) / 0.03 mm</td></tr>
<tr><td>worst rod: Euler (pinned) / bending</td><td>0.77 / 0.18 on the faces; 1.03 / 0.70 with the corner hits (fails)</td><td>0.84 floor to floor (0.94 node to node) / 0.02, corner hits included</td></tr>
<tr><td>sockets: bond / resin bearing / collar</td><td>0.73 / 0.98 / 0.27</td><td>0.96 / 0.13 / 0.07 (the bond index is what the depth is sized to)</td></tr>
<tr><td>first mode of the frame</td><td>64 Hz</td><td>103 Hz</td></tr>
<tr><td>a flat floor or wall, any direction (20,000)</td><td>meets a PROP first in 1.4 % of them (diagonally down, a tilted corner landing: 5.8 mm proud of the hull); the camera 1.0 inside</td><td>meets the cage first everywhere: props 12.6 inside, the camera 4.6</td></tr>
<tr><td>the largest ball that reaches a prop: from below / diagonally from below / from above</td><td>O68 / O82 / O118</td><td>O64 / O39 to O45 / O71</td></tr>
<tr><td>thrust / weight (4 x 1090 g at 3000 KV; 850 g at 2400; 670 g at 2000: the KV is not recorded, dimensions.md D 19)</td><td>7.0 / 5.5 / 4.3</td><td>5.7 / 4.5 / 3.5</td></tr>
<tr><td>hover (momentum theory as dimensions.md A: 128 W at 730 g)</td><td>101 W, ~10.5 min on the 4S 1500</td><td>136 W, ~7.8 min (-26 %)</td></tr></table>
<h3>The top: flat, a crown, or curved down (1 Dec, Spark: "I just don't like the completely flat look Unless that's optimal")</h3>
<table><tr><th>top (full cage, no mast unless said)</th><th>top of the nodes z</th><th>cage g</th><th>worst Euler</th><th>worst deflection mm</th><th>a ceiling hit mm</th><th>rods to discs</th></tr>
<tr><td>flat at 44 with the mast</td><td>48.2</td><td>190</td><td>0.96</td><td>0.44</td><td>0.01</td><td>12.0</td></tr>
<tr><td><b>flat at 42.5, no mast (chosen)</b></td><td>46.7</td><td>184</td><td>0.90</td><td>1.3</td><td>0.23</td><td>12.0</td></tr>
<tr><td>crown: the middle 12 up</td><td>60.2</td><td>220</td><td>2.73</td><td>23.6</td><td>23.6</td><td>12.0</td></tr>
<tr><td>crown: the middle 25 up</td><td>73.2</td><td>215</td><td>1.43</td><td>19.3</td><td>19.3</td><td>12.0</td></tr>
<tr><td>crown: the middle 18, the four mid nodes 8 up</td><td>66.2</td><td>227</td><td>3.18</td><td>37.3</td><td>28.4</td><td>12.0</td></tr>
<tr><td>curved down: the rim's corners 1.5 lower (all the 12 mm rule allows a rod that crosses a disc)</td><td>46.7</td><td>217</td><td>0.95</td><td>12.0</td><td>10.0</td><td>11.0 (breaks the rule)</td></tr>
<tr><td>the middle open (no spine, hoop or middle node)</td><td>46.7</td><td>175</td><td>1.05</td><td>2.4</td><td>0.45</td><td>12.0</td></tr></table>
<p>Why flat: every roof rod crosses a prop disc, and a rod over a disc may not be under z 42.2 (12 over the swept band), so the roof cannot come down, only up. A crown lands a ceiling on its one middle node: its rods buckle (Euler 1.4 to 3.2) and it
moves 19 to 37 mm, 12 to 25 mm taller and 31 to 43 g heavier. What the roof is for: it braces the ring (with the diagonals a 35 g push on one ring corner moves it 0.4 mm, without them 49) and keeps a pipe or a wire in a ceiling void off the props; v4's
also carried the probe. The mast was there because the unbraced flat roof sagged 20 to 33 mm; over the truss it is not needed and is gone (-6 g of cage, -8 g of chassis).</p>
<h3>The taper: how far in the bottom can come (1 Dec, Spark: "I don't know why the bottom couldn't be tapered in more This does not seem like it's very compact")</h3>
<table><tr><th>same frame model, same cases; cage g on the concept nodes</th><th>bottom (sole centres)</th><th>all up g</th><th>cage g</th><th>props inside the hull (need 12)</th><th>rods to discs (need 12)</th><th>worst rod: Euler floor to floor / node to node / bending</th>
<th>sockets: bond / bearing / collar</th><th>a corner hit mm</th><th>a face mm</th><th>tip-over</th><th>verdict</th></tr>
<tr><td>as it was: belly nodes at +-122</td><td>244 x 244</td><td>782</td><td>183.7</td><td>12.3</td><td>12.0 (the fans), posts 13.0</td><td>0.86 / 0.98 / 0.02</td><td>0.99 / 0.13 / 0.07</td><td>0.38</td><td>1.30</td><td>65.7 deg (2.22 g)</td><td>passes</td></tr>
<tr><td><b>one tier at its limit: +-119.5 (chosen)</b></td><td>239 x 239</td><td>782</td><td>183.3</td><td>12.1</td><td>12.0 (the fans), posts 12.1</td><td>0.82 / 0.93 / 0.02</td><td>0.99 / 0.13 / 0.07</td><td>0.38</td><td>1.29</td><td>65.3 deg (2.17 g)</td><td>passes: the tightest that does</td></tr>
<tr><td>one tier, 12 further in: +-110</td><td>220 x 220</td><td>778</td><td>179.6</td><td class='bad'>9.0</td><td class='bad'>9.0 (the posts)</td><td>0.68 / 0.89 / 0.02</td><td>0.96 / 0.13 / 0.06</td><td>0.41</td><td>1.28</td><td>63.4 deg (2.00 g)</td><td>fails: a tilted corner landing 3 mm closer to a prop than the rule, the posts 3 mm inside it</td></tr>
<tr><td>two tiers: a second ring of four nodes under the props' tips (132.5, 132.5, -6), the belly nodes at (+-108, +-64), every belt kept</td><td>216 x 128</td><td>808</td><td class='bad'>210.0 (+26)</td><td>12.2</td><td>12.0</td><td>0.67 / 0.95 / 0.02</td><td>1.00 / 0.13 / 0.07</td><td>0.47</td><td>1.24</td><td>49.3 deg (1.16 g)</td>
<td>stands, 26 g heavier; the light strips' posts become 49 mm long (the strips are 75)</td></tr>
<tr><td>two tiers, every rod taken out that can be (one pair of side forks; nothing else comes out without a rod over Euler 1 or a corner hit over 1 mm)</td><td>216 x 128</td><td>801</td><td class='bad'>202.5 (+19)</td><td>12.2</td><td>12.0</td><td>0.85 / 0.95 / 0.02</td><td>1.00 / 0.13 / 0.07</td><td>0.48</td><td>1.24</td><td>49.3 deg (1.16 g)</td><td>stands, 19 g heavier</td></tr>
<tr><td>two tiers without the waist's belts, or without the second ring's posts (8 variants)</td><td>216 x 128</td><td>806 to 843</td><td class='bad'>208 to 245</td><td>7.8 to 11.9</td><td>12.0</td><td class='bad'>1.3 to 2.2 / 1.7 to 3.1 / 0.13 to 0.70</td><td>1.0 / 0.75 to 1.0 / 0.27 to 1.0</td><td class='bad'>3.4 to 52</td><td>1.5 to 8.5</td><td>49 deg</td><td>fails</td></tr>
<tr><td>the side and tail nodes slid in down the 12 mm cone (146 at z -6 to 139 at z -45), hung from the roof instead of their fans</td><td>239 x 239 (277 across the side nodes when they are low)</td><td>786 to 791</td><td class='bad'>188 to 193</td><td class='bad'>10.4 to 12.0</td><td>12.1</td><td class='bad'>0.78 to 1.07 / 0.89 to 1.29 / 0.40</td><td>0.99 / 1.0 / 0.7</td><td class='bad'>5 to 30</td><td>7.3 to 8.7</td><td>65 deg</td><td>fails</td></tr></table>
<p>Why it was that wide, and why it stays nearly so: the props are near the top, but a flat floor at any tilt has to meet the cage 12 mm before a prop. Under each prop's tip the cage has one point, its belly node, so the hull's face from the ring's
corner edge (16 out from the tip, 20 above its swept band) down to that node may lean in 10.6 deg and no more: at z -50 that is +-119.1, and the two posts up from the node pass the disc at 12.0 there too. It stood at +-122, 2.9 from both limits; it is now at +-119.5.
The side and tail nodes cannot follow: their fans run along the flats past the discs' flanks at exactly 12.0. The bottom can only come in under the props below a second ring of nodes (z -6 to +10, where the rule no longer reaches): that works
(a 216 x 128 base, every case within its target) but is four more nodes and 19 to 26 g, a tip-over angle of 49 deg instead of 65 (the slope that tips it over an edge of its base, the CG 55 over the soles), and front posts too short for the light strips. Not taken then (the cage was not to get heavier); taken with the hug, below.</p>
<h3>The hug: how tightly the cage can follow the body (1 Dec, Spark: "this could definitely be more compact It needs to hug the body more tightly"; the side profile as well as the bottom; mass may rise for it)</h3>
<table><tr><th>same frame model, same cases; alternatives' cage g on the concept nodes (the drawn ones weigh 3 % less)</th><th>outline: top / front / side (node centres, mm)</th><th>nodes / rods</th><th>cage g</th><th>all up g</th>
<th>worst rod: Euler floor to floor / node to node / bending</th><th>sockets: bond / bearing / collar</th><th>a corner hit mm</th><th>a face mm</th><th>tip-over</th><th>props: rods / hull (need 12)</th><th>camera inside the hull (need 3); view</th><th>verdict</th></tr>
<tr><td>the cage as it was: one tier, belly nodes at +-119.5</td><td>310 x 310 octagon / 310 wide from z 42.5 to -6, 239 at -50, soles -57 / the same</td><td>21 / 62</td><td>171.7 (176.0 concept)</td><td>776</td><td>0.82 / 0.93 / 0.02</td><td>0.99 / 0.13 / 0.07</td><td>0.38</td><td>1.29</td>
<td>65.3 deg</td><td>12.0 / 12.4</td><td>4.6; clear</td><td>passes; a box 239 square under a body 42 wide</td></tr>
<tr><td>two tiers, the lower ring round the keel and the head: a waist S0 / S1 / TB + four tip nodes at z -6, belly nodes at the nose (155, +-40) and beside the keel's aft end (-82, +-40), every waist and belly node on spokes from the keel</td>
<td>310 x 310 / 310 wide to z -6, 80 at -43, soles -50 / 310 long to -6, 237 at -43</td><td>24 / 75</td><td class='bad'>217.2 (+41)</td><td>820</td><td>0.73 / <span class='bad'>1.08</span> / 0.03</td><td>0.99 / 0.20 / 0.09</td><td>0.58</td><td>1.22</td><td>39.4 deg</td><td>12.0 / 12.1</td><td>4.7; clear</td>
<td>stands floor to floor only, and two rods meet the aft tip nodes 13 deg apart (their floors 55 mm out): not buildable as a plain node. Without that pair: Euler 1.18, a corner hit 2.6 mm, the chassis' forks 372 N (their sockets hold 282): fails</td></tr>
<tr><td><b>the hug (chosen; the tightest that passes): the same waist, tip nodes at z -7; four hubs beside the keel at (45 / -43, +-46, -45), two short rods each from the keel, three rods each out to the waist; the nose node at (155, 0, -45); the five land</b></td>
<td>310 x 310 / 310 wide to z -6, 92 at -45, soles -52 / 310 long to -6, 88 at -45 with the nose node at 155</td><td>25 / 74</td><td>194.3 (+22.6; 200.9 concept)</td><td>797 (+21)</td><td>0.65 / 0.93 / 0.09</td><td>1.00 / 0.64 / 0.27</td><td>0.72</td><td>1.24</td><td>40.1 deg</td><td>12.0 / 12.3</td><td>4.1; clear</td>
<td>passes; no rod of it comes out without a rod over Euler 1 or a corner hit over 1 mm</td></tr>
<tr><td>a higher waist: a node under every ring corner as well (an octagon of eight at z 12, the side and tail nodes raised to it), the same belly</td><td>310 x 310 / 310 wide to z +12 only, 80 at -43 / the same</td><td>28 / 81</td><td class='bad'>264.4 (+88)</td><td>867</td>
<td class='bad'>1.55 / 1.85 / 0.34</td><td>1.00 / 0.99 / 0.90</td><td class='bad'>4.8 (5 to 23 without the panels' diagonals)</td><td>1.15</td><td>39.0 deg</td><td>12.0 / 12.6</td><td>4.7; clear</td>
<td>fails: the corners are 189 mm from the keel, no spoke reaches them; the chassis' forks carry 470 to 610 N (their sockets hold 282), so the chassis would be redrawn as well</td></tr></table>
<p>What limits the hug, face by face. <b>Top</b>: every roof rod crosses a disc, and a rod over a disc may not be under z 42.2: the roof is at 42.5 and stays. <b>Sides, nose, tail at the props' level</b>: a rod level with a disc must be 12 from it: the flats
are at 155.0 and the tip nodes at 131.5 (131.4), and stay; the nose flat is also 4.3 in front of the lens. <b>The waist</b> (how far down the wide tier comes): the hull between the ring and seven waist nodes must pass 12 from the discs' flanks: with the
side and tail nodes at z -6 (their forks are printed into the chassis) and the tip nodes at -7 it is 12.3; at z 0 it is 10.7. Higher takes the octagon above, which does not stand. <b>Below the waist</b> nothing of the props reaches, and the cage goes
straight to the body: the base is 88 x 92 between the hubs (it was 239 square). <b>Bottom</b>: the head's lowest sweep is z -37.5 and it must stay 3 inside the hull, so the nose node is at -45 (at -44 it is 2.7); the hubs stand on the same plane, soles at
-52 (they were at -57), the keel 9 over the ground. <b>The base's width</b>: 42 a side is the least that stands; at 46 a hub's low rod from the keel still has free length between its sockets. Tip-over is 40 deg (65 before; 35 needed): past it
the Scout lies on its waist, every prop still 12 inside the hull. The cost: four more nodes and twelve more rods, 22.6 g of cage, 21 g all up (the keel is 0.5 g lighter, the light carriers 1 g).</p>"""


def stress_html():
    f = os.path.join(ROOT, "systems", "scout_v5.stress.json")
    if not os.path.exists(f):
        return ""
    r = json.load(open(f)); h = ["<h3>Stress test of the drawn parts (tools/scout_v5_stress.py, 1 Dec)</h3><p>Voxel FE of the drawn meshes, analysis only. PCTG at its lower bound (Xt 40, across the layers 20 MPa, x 0.85), the classes' factors (crash 1.1, "
         "flight 4.0 for fatigue), read at each cell's centre and Gauss points. Targets: 0.5 flight and landing, 0.7 crash, handling and assembly (Spark: no live crash test, so conservative; the standard is 1.0). Before = the part as first drawn for "
         "the full cage, after = as strengthened.</p><table><tr><th>part</th><th>region</th><th>flight before</th><th>after</th><th>its case</th><th>crash before</th><th>after</th><th>its case</th></tr>"]
    for p in ("chassis", "keel", "node_k0", "head_frame"):
        if p not in r or "after" not in r[p]:
            continue
        A_, B_ = r[p]["after"], r[p].get("before", r[p]["after"])
        for reg, v in A_["regions"].items():
            b = B_["regions"].get(reg, v); c = lambda x, t: f"<td class='{'bad' if x > t else ''}'>{x:.2f}</td>"
            h.append(f"<tr><td>{p} ({B_['grams_voxel']:.0f} -> {A_['grams_voxel']:.0f} g)</td><td>{reg}</td>{c(b['flight']['index'], 0.5)}{c(v['flight']['index'], 0.5)}<td style='text-align:left'>{(v['flight']['case'] or '')[:60]}</td>"
                     f"{c(b['crash']['index'], 0.7)}{c(v['crash']['index'], 0.7)}<td style='text-align:left'>{(v['crash']['case'] or '')[:60]}</td></tr>")
    h.append("</table><p>Met after the strengthening: every 35 g crash and corner hit, the landings, flight at 4 g and 2 g lateral, the prop strikes and the assembly cases, in the chassis, the keel and the belly node. NOT met (red): in the chassis one motor's "
             "full thrust x 1.5 with the fatigue factor (the tub round the front keel bosses and the nose) and a hand's 50 N on one motor pad (the keel bolts stand 12 to 30 mm apart across, so a pad's lever pulls 115 to 130 N on a boss); in the head frame "
             "(the 29 Nov head, not redrawn here) the belly crash 0.79 and a hand's 50 N on the camera, at the saddle's root. What this cannot tell: impact dynamics (35 g is a static stand-in for a stop over ~15 mm), layer adhesion and print defects "
             "(the strengths are E until a coupon), the resin bonds, fatigue itself. A cheap bench check: drop the bare printed frame and cage with dummy masses (pack, motors, head), no electronics, from 0.5 to 1 m onto each face and one corner.</p>")
    return "".join(h)


def appendix(S, rec, chk, mass, cg, core):
    """systems/scout_v5.appendix.html: the cage's structural layout, a hand calculation per rod and per socket"""
    ends = rod_ends(S); R = rec["rods"]
    h = ["<style>.v5 table{border-collapse:collapse;font-size:12px;margin:8px 0}.v5 td,.v5 th{border:1px solid #8884;padding:2px 6px;text-align:right}.v5 td:first-child,.v5 th:first-child{text-align:left}.v5 .bad{color:#c0392b;font-weight:600}</style>",
         "<div class='v5'><h2>Scout v5: the cage's structural layout (concept, 1 Dec)</h2>",
         f"<p>Nothing is generated. 3.0 carbon rods in drawn PCTG socket nodes; every rod at least {KEEP:.0f} mm from the swept discs. The full cage (Spark 1 Dec): the ring and the flat roof's truss at z {ZR} (the lowest a rod may cross a disc), "
         f"the side and tail nodes at z {ZF} on forks to sockets in the chassis' walls, and four tip nodes under the props' tips at (+-{QW:g}, +-{QW:g}, {ZW:g}), a belt between them and two posts from each tip node up to the ring: the waist. Below it the cage hugs the body (Spark 1 Dec): four hubs beside the keel at "
         f"({KF[0]:g} / {KA[0]:g}, +-{KF[1]:g}, {ZB:.0f}), each on two short rods from the keel, and the nose node at ({FLAT:.0f}, 0, {NB_Z:.0f}) under the head; three rods from every hub out to the waist; the drone lands on the five. The body: {mass:.0f} g all up (E), CG ({cg[0]:+.1f}, {cg[1]:+.1f}, {cg[2]:.1f}).</p>" + STUDY + stress_html(),
         f"<p>Loads: the frame model (tools/scout_cage_loads.py): the core ({core[0]:.0f} g, rigid, at its CG) inside the cage of beams with rigid joints; a 35 g stop in 14 directions onto the hull face the CG leaves through, a 35 g corner hit on every hull node alone, a 6 g flat landing on the belly nodes, 6 g on each side face and "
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


# what the drawn assembly has no mesh for, counted in the balance (E, 2 Dec: Spark "make sure the weight balance is perfect"): (g, point)
EXTRAS = {"hook-and-loop strap (Apex RC 3020, 16 x 200)": (5.0, (PACK_X, 0.0, -20.0)), "the camera's USB lead and plug, 330 over the lid and round the tail to the Radxa (E)": (8.5, (-5.0, -22.0, 17.0)),
          "the SG90's lead": (1.5, (40.0, -8.0, 9.0)), "G/flex in 156 sockets (0.08 g each)": (12.5, (0.0, 0.0, 0.0)), "screws, inserts, tape": (9.0, (0.0, 0.0, 5.0))}


def mass_cg(rows, M, skip=(), extras=None):
    g, s = 0.0, np.zeros(3)
    for r in rows:
        nm = r["id"][len("scout_v5_"):]
        if nm in skip or nm.startswith(skip):
            continue
        m = M[nm]; c = m.center_mass if (m.is_watertight and abs(m.volume) > 1e-6) else m.bounds.mean(0)
        g += r["mass_g"]; s += r["mass_g"] * np.asarray(c)
    if (not skip) if extras is None else extras:                                   # the whole drone: the extras too (the core's and the cage's own sums, and a motor's own mass, leave them out)
        for gx, at in EXTRAS.values():
            g += gx; s += gx * np.asarray(at, float)
    return g, s / g


if __name__ == "__main__":
    S = sockets()
    M = write(S); rows = entries(M, S, None)
    core = mass_cg(rows, M, skip=("cage_rods", "node_"))
    rec, log = frame_check(*core)
    import scout_v5_head_mount as HM
    rec["node_loads"].update(HM.tie_loads())                                      # the head's stays at the head's cases (35 g crash, the hand's 50 N on the camera)
    S = sockets(rec["node_loads"])                                                # the sockets at their loads; the masses barely move: one pass
    M = write(S); rows = entries(M, S, rec)
    mass, cg = mass_cg(rows, M)
    chk = checks(S, M, cg)
    print(f"Scout v5 concept: props {PROP_D} on hubs +-{HUB}, pad top z {PAD_T}, prop plane z {Z_PROP:.1f}, ring and roof z {ZR}, flats {FLAT:.0f}; cage {len(NODE_PARTS)} drawn nodes + {len(PRINTED)} printed sockets, {len(RODS)} rods")
    for k, (v, why) in chk.items():
        print(f"  {k:22} {v}  ({why})")
    for ln in log:
        print("  | " + ln)
    ends = rod_ends(S)
    for a_, b_ in HEAD_RODS:                                                         # the head's stays: the head mount model's worst end force (a push either way), not the cage's
        nm = f"{a_}-{b_}"; ld = rec["node_loads"][a_][nm]
        rec["rods"][nm] = dict(compression=ld["axial"], tension=ld["axial"], axial=ld["axial"], moment=ld["moment"], euler=0.0, case=ld["case"], note="tools/scout_v5_head_mount.py tie_loads")
    for nm, (a_, b_) in ends.items():                                               # Euler on the cut length, floor to floor, pinned (the appendix's; the frame model's own line takes node to node)
        rec["rods"][nm]["euler_node"] = rec["rods"][nm]["euler"]; L_ = float(np.linalg.norm(b_ - a_))
        rec["rods"][nm]["euler"] = round(rec["rods"][nm]["compression"] / (math.pi ** 2 * 120e3 * (math.pi / 4 * 1.5 ** 4) / L_ ** 2), 2)
    eu = max(rec["rods"].items(), key=lambda kv: kv[1]["euler"]); mo = max(rec["rods"].items(), key=lambda kv: kv[1]["moment"])
    worst = {q: max(S.items(), key=lambda kv: kv[1][q]) for q in ("bond", "bear", "collar")}
    print(f"  rods: Euler <= {eu[1]['euler']:.2f} ({eu[0]}; floor to floor, pinned; node to node {eu[1]['euler_node']:.2f}), end moment <= {mo[1]['moment']:.0f} N mm ({mo[0]}; rod {ROD_M_CAP:.0f}); sockets: "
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
             views={"head": [[230.0, -105.0, 45.0], [116.0, 0.0, -6.0]], "under": [[250.0, -330.0, -320.0], [0.0, 0.0, -10.0]], "body": [[60.0, -150.0, 120.0], [-10.0, 0.0, 5.0]]},
             note=f"Scout v5, drawn prototypes on the concept layout (1 Dec, Spark: like the Overseer, one camera on the front on a tilt servo, a body that wraps round the electronics, as light as possible; nothing generated; the cage's structural layout first; "
                  f"a plain plug in a small holder, no latch): {lo[0]:.0f}..{hi[0]:.0f} x {lo[1]:.0f}..{hi[1]:.0f} x {lo[2]:.0f}..{hi[2]:.0f} mm, ~{mass:.0f} g (E; printed {printed_g:.0f} g), "
                  f"CG ({cg[0]:+.1f}, {cg[1]:+.1f}, {cg[2]:.1f}). Every printed part is a drawn make.py (PROTOTYPE, parts/scout_v5_lib.py, parts/scout_v5_head_lib.py); print-ready when its solid check and the assembly check pass. tools/scout_v5_shape.py" + HARDWARE_NOTE,
             mass_budget_g=None, parts=rows)
    a["assembly"] = dict(                                                          # this tool's own: the paths, fasteners and order are tools/scout_v5_fit.py's
        fit_tol_mm3=0.5, generate=["tools/scout_v5_fit.py:generate"],
        note="1 Dec: interference between every pair; every part's way in, in the build's order; a tool or a finger to every fastener; the head's nod; the pack and its plug with the whole drone built (tools/scout_v5_fit.py).",
        fixed=[dict(part="scout_v5_horn", to="scout_v5_servo", how="its own centre screw, on the bench", why="the horn goes on the SG90's spline before the SG90 goes into the saddle", order=23),
               dict(part="scout_v5_horn", to="scout_v5_cradle", how="two of its small screws through the cradle's +y arm", why="it turns with the cradle from then on", order=28)]
              + [dict(part=f"scout_v5_led_strip_{sd}", to=f"scout_v5_led_carrier_{sd}", how="its own adhesive on the carrier's flat floor, on the bench", why="the strip rides in on the carrier", order=59) for sd, _, _ in LED_POSTS],
        contacts=[dict(a="scout_v5_chassis", b="scout_v5_fc", allow_mm3=280.0, why="the FC's mesh draws its own 4 mm standoffs at its four corners; the chassis' posts stand where they are (the board sits on grommets on the posts)"),
                  dict(a="scout_v5_horn", b="scout_v5_servo", allow_mm3=2.0, why="the horn's hub on the SG90's spline, 0.25 off the case on the spline's shoulder (the spline itself not drawn)")],
        mates=[dict(a="scout_v5_cradle", b="scout_v5_head_frame", fit="mate", why="the cradle turns about the SG90's axis beside the saddle")], paths=[])
    open(F, "w").write(json.dumps(a, indent=0, ensure_ascii=False) + "\n")
    print(f"  mass            ~{mass:.0f} g all up (E): printed {printed_g:.0f}, rods {next(r['mass_g'] for r in rows if r['id'].endswith('cage_rods')):.0f}; core {core[0]:.0f} g")
    print(f"  balance         CG ({cg[0]:+.2f}, {cg[1]:+.2f}, {cg[2]:.1f}); the thrust centre (0, 0): {math.hypot(cg[0], cg[1]):.2f} off (move PACK_X)")
    for r in sorted(rows, key=lambda r: -r["mass_g"])[:10]:
        print(f"    {r['mass_g']:6.1f} g  {r['name'][:80]}")
    print("  written: systems/scout_v5.assembly.json, .cage_loads.json, .appendix.html, parts/scout_v5_*/part.stl")
