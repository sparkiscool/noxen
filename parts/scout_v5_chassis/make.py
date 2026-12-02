"""Scout v5 chassis, PROTOTYPE (1 Dec, drawn; Spark: "make it wrap around all the electronics and make it structurally and as light as
possible"; his main worry: cracking round the motors; "I don't want to just beef things up"). One flat PCTG print, floor down, inside the
A1 mini's 180: the tub round the FC, the UBEC, the Radxa and the XR2 (floor 2.0, walls 2.4 to z 15.2), the four arms and motor pads, the
cage's 6 fork sockets, the head boom's socket and the XT60W-M's pocket on the nose. Layout and interfaces: tools/scout_v5_shape.py;
geometry: parts/scout_v5_lib.py chassis(). Drawn: python parts/scout_v5_chassis/make.py writes part.stl, print/scout_v5_chassis.stl, preview.png.
Motor mounts (the Overseer's arm broke at the motor, parts/overseer_arm_rear/feedback.md: "The ENTIRE motor mount must be solid"): a solid
O26.4 x 7.0 pad (O30 until 2 Dec) under the 2004's whole base (r 12.3), 4 x O2.4 (the fit table's screw) on the 12 x 12 pattern, an O6 hole for the shaft's clip, the
pad's rim run tangent into the arm. M2 x 10 socket caps up from below, 3.0 into the motor's base. The layers lie along every arm.
Second stress pass (1 Dec, tools/scout_v5_stress.py with its cases corrected, its docstring; voxel FE of this mesh, PCTG at its lower bound,
targets 0.5 flight with the fatigue factor / 0.7 crash and handling; systems/scout_v5.stress.json). The 114 g chassis read 1.43 of 0.5 under
one motor's full thrust x 1.5 (464 cells over) and 1.16 of 0.7 under a hand's 50 N on a pad. What the field asked for, by shape:
  - arms tapered: the wall's full 15.2 deep and 28 wide at a front root (flared over 25), 12.5 deep 26 from the motor, the pad's 7.0 where
    the motor's base starts; 4.0 chamfers on top, 3.0 on the bed (the corner where the thrust's and the imbalance's bending add is cut
    off). The ramps up the walls are gone (0.83 at their ends). The aft arms (42 long) 13.5 deep, 18 wide. Every corner between an arm
    and the tub rounded to R 12 in plan, full depth.
  - the nose is one beam the wall's full height between the front arms' roots: the plug's pocket roofed for 13 (a closed box round the
    plug, which slides in from the front; the open pocket left a 2.4 wall alone beside the left root: 2.6 of 0.5), the boom's block and a
    block on the -y side run into the right arm's flank. Nothing is cut from its top: the lights' leads cross it through a closed 4.7 x 2.2
    window beside the boom's socket (a notch in the wall's top until now: 1.1 of 0.7 at its corner), the motor leads lie in a 5 x 1.0
    groove along each front arm's top. The plug sits 0.5 inboard and its outboard tab's hole is 9.5 long: it ran 12 along the inside of
    the side wall, under the left root's top.
  - the FC bay's side walls are I-beams (a 2.2 flange along the top outside, its underside 45 deg, and one along the foot); a gusset across
    each inside corner at a front root, as far as the FC's corner lets it; the floor there 2.5; the floor's opening under the FC rounded.
  - the keel bosses: one motor's thrust reaches the cage mostly through the keel (its belly spokes), so each bolt carries 20-40 N up or
    down and as much along the floor (the keel's plate works as the tub's bottom flange). Their bores are now blind, up from the floor's
    underside (the M3 x 5.7 inserts go in from below, flush): no hole through the top of what the bolt's pull bends, and no iron's way cut
    into the nose wall. The front pair in one block their own height, on the nose beam. The aft pair on lands 7.6 deep (6.2 ribs before;
    the Radxa's board is at 9.46), fanned out to the side walls and joined across the floor, their free edges sloped to the floor; the left
    one 6.2 under the Radxa's card slot with an 8.6 rib beside the slot to the Radxa's post.
  - the aft wall's window: its ends sloped up to the wall's top (a square corner beside each aft root: 1.6 of 0.5), a flange along its sill.
  Now: one motor's thrust 0.49 of 0.5, a hand on a pad 0.69 of 0.7, every 35 g crash 0.41, corner hits 0.26, landings 0.25, flight 4 g 0.21,
  prop strike 0.13, assembly 0.54. 134.4 g (113.6): the front arms, their roots and the FC bay's flanges +10 g, the keel bosses' lands +4,
  the nose beam +3.5, the aft arms' roots and the sill +3, the floor +1.5; the nose wall's inner 2.0 and the ramps came off. It is not as
  light as it was: the flight target is 0.5 of a fatigue allowable that is a quarter of the lower-bound strength (4.25 MPa in-layer), and
  at that the front arms' own section reads 0.47.
Third pass (2 Dec, Spark: lighter arms "while being strong"): each front arm hollow, walls 3.6 all round (its own section offset in, chamfers too), from 26 out
from the root to 21 from the motor's axis, an O3.0 vent up from the bed face at its pad end: 131.1 g (-3.3), arms 0.48 of 0.5, hand 0.69 of 0.7, every case as before.
Compared at their lightest passing size (voxel FE): a T 1.31, an I 0.65, a U 2.8, a closed box with square corners 0.59, a top-open pocket 1.3; a brace or a spar saves less than it weighs.
Fourth pass (2 Dec, Spark: "conserve more thrust from the props by deleting material under it or making it more aerodynamic"; tools/scout_v5_downwash.py): the props' slipstream
(momentum theory, 2.05 N a motor) pushes on everything under the discs: 8.9 % of hover thrust, the arms' flat tops 2.2 %, the pads' rims 0.8 %. Now the pad O26.4 (0.9 of rim beyond the
motor's r 12.3; its ribs' ends kept where they were, a step 1.8 nearer read 1.05 of 0.5 at an aft arm's bed corner) and the arms' tops rounded to R 7 instead of the 4.0 chamfers: 125.6 g (-5.5),
every region as before (arms 0.48 of 0.5, hand 0.69 of 0.7). Narrower arms (w 14 -> 11 at the tip, 0.67) and three slots through each front arm (0.81) fail the flight target, an arm
deeper than the bed's z 0 allows would hang below the print bed: not taken. Hand calc, pad: M2 edge distance 13.2 - 8.5 = 4.7 (2.4 d), 13 N a screw into 84 mm2 of shear cone: margin 9.
Hand calc (PCTG lower bound 40 MPa in-layer, 20 across; x 0.85; flight / 4 for fatigue: 8.5 MPa in-layer, target 0.5: 4.25 MPa):
  - a front arm's root, one motor at 17.7 N, 75.5 out: 1336 N mm on 28 x 15.2 (Z 1078 mm3): 1.2 MPa; with the 11 N imbalance and 0.13 N m
    across it (960 N mm on Z 1986): 1.7 MPa at the corner the chamfer removes. Margin 2.5 on the target; 26 from the motor (17 x 12.5,
    460 and 416 N mm): 1.0 + 0.7 = 1.7 MPa. Margin 2.5. The FE's 0.47 is at the flank's edge where the arm meets the nose beam.
  - a hand's 50 N on a front pad: 3775 N mm on the root: 3.5 MPa of 0.7 x 30.9 = 21.6. Margin 6.
  - the pad's bolts: (17.7 / 4 + 11 x 19 / 24) = 13 N a screw into 7.0 of solid pad (shear cone 84 mm2): 0.16 MPa across the layers of
    0.5 x 4.25. Margin 13.
  - an aft keel boss's land: the bolt's 40 N, 18 from the side wall: 720 N mm on 24 x 7.6 (Z 231): 3.1 MPa of 4.25. Margin 1.4.
Boards: the FC on 4 O7.2 posts with M3 x 5.7 inserts (grommets, M3 x 8 from above), each post run into the floor by a 45 deg foot and
tied to its side wall by a low web; the Radxa on 4 O7.5 posts with M2.5 inserts, each tied to its side wall by a 2.4 web.
Plug: the XT60W-M (15.5 x 8.1 x 17, E) slid from the front into a pocket 16.1 x 8.7 (the fit table's slide), epoxied; the wall behind
it (4.0) takes the push, the glue the pull.
Sockets: bores 3.2 (bond), depth and wall per socket from the frame model (systems/scout_v5.cage_loads.json), each with its O2.5 port
on top and three 0.3 pockets; the boom's 6.2 x 15, its port up through the block's full height.
Print: floor down, no supports (the sockets' crowns are teardrops; the plug's pocket roof is a 16 bridge), the repo's print profile (print/profiles: 0.12 layers, 3 walls, 100 % infill, solid as the stress test rates it; the sliced file is what prints, whatever a queue line says); ~11 h E (5 min a gram,
the slicer's own times for v4 parts). Inserts: the FC's and the Radxa's from above, the four keel bosses'
Fifth pass (2 Dec, the electronics check, tools/scout_v5_fit.py windows / plugs): the motor leads' groove 1.6 deep (three O1.3 wires abreast, E; 1.0 before: they did not fit under the lid);
a 6 x 3 hole through the floor (and the keel's plate) for the flow sensor's lead, between the front keel bosses; a 12.8 wide notch from the -y wall's top down to z 8.4 (through the corner gusset
behind it) for the FC's USB-C plug, lid off, cage on, its forward end sloped 22 deg off the horizontal and a 4 thick sill under it to the foot's flange (a square end beside the socket SA1 read 1.96 of 0.7, 40 deg 0.94, 60 deg
with no sill 0.75 of 0.5; with the sill 52 deg 0.51, 68 deg 0.47). 124.0 g (-1.6). Every region within its target (systems/scout_v5.stress.json).
from below (the chassis turned over)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import chassis, tm, save, laid                              # noqa: E402

if __name__ == "__main__":
    t = tm(chassis())
    ok = save("scout_v5_chassis", laid(t), t, "floor down, no supports, solid (100 % infill, print profile), ~11 h")
    sys.exit(0 if ok == "PASS" else 1)
