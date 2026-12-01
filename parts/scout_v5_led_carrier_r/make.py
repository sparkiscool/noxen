"""Scout v5 light carrier, right, PROTOTYPE (1 Dec, drawn; Spark: "the light strips go on the front side on the left and right side of the
camera at the edge of those nodes Going from top to bottom"). The channel one Clearhill 5 V COB strip (B0F1YPP6QS, 8 wide, three 25 mm
segments = 75 long) sticks in, on the full cage's front right post (K3-R7), facing forward. Layout: tools/scout_v5_shape.py
(LED, led_carrier_local); the two carriers are the same part.
Drawn: a 2.0 floor bar 77 x 12.6 standing 5.8 in front of the rod's axis (it is longer than the post's free 70: it passes in front of the
nodes' collars); a 2.0 x 2.2 lip along each long edge (the strip's slot 8.6 wide:
the fit table's slide on 8.0; the lip on the camera's side shades the lens); two saddles 8 long, 22 either side of the middle, each two 2.0
cheeks 3.6 apart (the fit table's slide on the 3.0 rod) back past the rod and a 2.0 web the rod seats on: a box section, every wall 2.0. Pushed onto the post from the
front after the cage is bonded, a dab of the cage's G/flex in each saddle. The strip's own adhesive goes on the floor's flat printed
face, never on the round rod.
Hand calc (PCTG 45 MPa in-layer, topo/material.py): the carrier and strip weigh 5 g; 35 g: 1.7 N on two saddles; a finger's 20 N push on
the bar's end, 16.5 past its saddle: 330 N mm on the floor and lips' section (Z ~ 20 mm3): 16 MPa. Margin 2.8. The saddle's cheeks,
2.0 x 8 each: 20 N / 32 mm2 = 0.6 MPa. Margin > 30.
Print: on its side (a lip, the bar's edge and the saddles' sides flat on the bed, the layers along its length), tree supports in the two
saddle slots, 0.2 layers, 4 walls, 100 % infill; ~25 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
import numpy as np, trimesh                                                        # noqa: E402
from parts.scout_v5_lib import led_carrier, tm, save, laid, S                       # noqa: E402

if __name__ == "__main__":
    pr = laid(tm(led_carrier()), trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    sys.exit(0 if save("scout_v5_led_carrier_r", pr, tm(S.led_carrier("r")), "on its side, tree supports in the saddle slots, ~25 min") == "PASS" else 1)
