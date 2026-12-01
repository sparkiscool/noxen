"""Scout v5 chassis, PROTOTYPE (1 Dec, drawn; Spark: "make it wrap around all the electronics and make it structurally and as light as
possible"; his main worry: cracking round the motors). One flat PCTG print, floor down, inside the A1 mini's 180: the tub round the FC,
the UBEC, the Radxa and the XR2 (floor 2.0, walls 2.4 to z 15.2), the four arms and motor pads, the cage's 6 fork sockets,
the head boom's socket and the XT60W-M's pocket block on the nose wall. Layout and interfaces: tools/scout_v5_shape.py; geometry:
parts/scout_v5_lib.py chassis(). Drawn: python parts/scout_v5_chassis/make.py writes part.stl, print/scout_v5_chassis.stl, preview.png.
Motor mounts (the Overseer's arm broke at the motor, parts/overseer_arm_rear/feedback.md: "The ENTIRE motor mount must be solid"; the v4
frame's weak spot was a 2.5 skin with lone 8 mm bosses): a solid O30 x 7.0 pad under the 2004's whole base, 4 x O2.4 (the fit table's
screw) on the 12 x 12 pattern, 6.5 from each hole's centre to the pad's edge (2.7 d of ligament), an O6 hole for the shaft's clip; the
pad's rim runs tangent into the arm over 14 mm (two ribs the pad's own height, no step, no lone boss); the arm 16 x 8 at the root to
14 x 7 at the pad, solid; the layers lie along the arm. M2 x 10 socket caps up from below, 3.0 into the motor's base.
Hand calc (PCTG, topo/material.py: 45 MPa in-layer, ~20 across; knock-down 0.25 on the motor's running loads for fatigue):
  - handling: 50 N on a front pad, 60 from the arm's root: 3000 N mm on 16 x 8 (Z 171 mm3): 17.6 MPa in-layer. Margin 2.6.
  - flight: full thrust 7 N + 35 g on the 21 g motor and prop 7.2 N, 60 arm: 852 N mm: 5.0 MPa against 0.25 x 45 = 11.3. Margin 2.3.
  - motor torque 0.13 N m + imbalance 11 N across the arm (the v4 frame's own case): 11 x 60 + 130 = 790 N mm about z on 8 x 16
    (Z 341 mm3): 2.3 MPa against 11.3. Margin 4.9.
  - the pad's bolts: thrust 7 N + the 11 N imbalance's couple on the 12 pattern, 2 screws: (7 / 4 + 11 x 13 / 24) = 7.7 N a screw
    pulling its head into 7.0 of solid pad: shear cone pi x 3.8 x 7.0 = 84 mm2: 0.1 MPa across the layers against 0.25 x 20. Margin > 50.
  - the ligament from a hole to the pad's edge, 5.3 x 7.0, a head's 7.7 N: under 1 MPa. Margin > 20.
Boards: the FC on 4 O7.2 posts with M3 x 5.7 inserts (grommets, M3 x 8 from above), each post run into the floor by a 45 deg foot;
the Radxa on 4 O7.5 posts with M2.5 inserts, each tied to its side wall by a 2.4 web (no lone posts: the 15 Nov SG90 tab post snapped).
Plug: the XT60W-M (15.5 x 8.1 x 17, E) dropped from above into a pocket 16.1 x 8.7 (the fit table's slide), epoxied; the wall behind it
takes the push (60 N on 16 x 8.7 of wall: 0.4 MPa), the glue the pull (57 N on 2 x 17 x 8.1 = 275 mm2: 0.2 MPa).
Sockets: bores 3.2 (bond), depth and wall per socket from the frame model (systems/scout_v5.cage_loads.json), each with its O2.5 port
on top and three 0.3 pockets; the boom's 6.2 x 15. Stress test (1 Dec, tools/scout_v5_stress.py; Spark: "do a full chassis like stress test Make sure like it's as strong as possible"; voxel FE of this
mesh, PCTG at its lower bound, targets 0.5 flight / 0.7 crash; systems/scout_v5.stress.json, the table in systems/scout_v5.appendix.html). What it changed:
  - arms 15 x 13.5 at the root (16 x 8: one motor's full thrust x 1.5 read 1.38 of 0.5 in the arm itself), each root run up the wall: a ramp
    from the wall's top down onto the arm over 18 and a full-height fillet each side (the 8 deep root met a 2.4 wall and a 2.0 floor);
  - the nose wall 4.4 with a 5 high floor strip behind it and one block across its outside (the plug's, the boom's and a third): the beam
    between the front arms; the plug's slot to the wall's top is two O4.6 holes for its tabs (the plug slides in from the front);
  - the keel bosses O8.4 on floor pads (3.6 front, 5.0 aft), the aft pair tied to the side walls, the arm roots and each other by floor ribs;
    the front pair moved to y +-6 (the left one stood half in the plug's slot), the aft pair to x -48 (they were in the keel's strap gap);
  - the T's shoulder walls and the aft wall 3.6, the aft side walls 4.8 between the arm roots and the T, the T's corners filleted;
  - the mast's four outriggers gone (-8 g). 90 g without all this, 114 g with it.
  Met: every 35 g crash and corner hit 0.61 (1.50 before), landings 0.38, flight 4 g 0.45, prop strike 0.32, assembly 0.54. NOT met: one motor's
  full thrust x 1.5 with the fatigue factor 1.56 of 0.5 (1.67 before) and a hand's 50 N on one pad 1.25 of 0.7 (2.21), both in the tub round the
  keel bosses and the nose: the next step is a deeper nose block or a wider keel bolt pattern, and a bench drop of the bare frame.
Print: floor down, no supports (the sockets' crowns are teardrops), 0.2 layers,
4 walls, 40 % infill, 100 % under the motor pads (a modifier O30 at each); ~7 h E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import chassis, tm, save, laid                              # noqa: E402

if __name__ == "__main__":
    t = tm(chassis())
    ok = save("scout_v5_chassis", laid(t), t, "floor down, no supports, 100 % infill under the motor pads, ~7 h")
    sys.exit(0 if ok == "PASS" else 1)
