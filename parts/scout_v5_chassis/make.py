"""Scout v5 chassis, PROTOTYPE (1 Dec, drawn; Spark: "make it wrap around all the electronics and make it structurally and as light as
possible"; his main worry: cracking round the motors). One flat PCTG print, floor down, inside the A1 mini's 180: the tub round the FC,
the UBEC, the Radxa and the XR2 (floor 2.0, walls 2.4 to z 15.2), the four arms and motor pads, the cage's 6 fork sockets and the mast's 4,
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
on top and three 0.3 pockets; the boom's 6.2 x 15. Print: floor down, no supports (the sockets' crowns are teardrops), 0.2 layers,
4 walls, 40 % infill, 100 % under the motor pads (a modifier O30 at each); ~7 h E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import chassis, tm, save, laid                              # noqa: E402

if __name__ == "__main__":
    t = tm(chassis())
    ok = save("scout_v5_chassis", laid(t), t, "floor down, no supports, 100 % infill under the motor pads, ~7 h")
    sys.exit(0 if ok == "PASS" else 1)
