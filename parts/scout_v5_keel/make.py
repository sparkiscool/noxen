"""Scout v5 keel, PROTOTYPE (1 Dec, drawn; the Overseer's battery tray on its base's 4 M3: "don't generate anything, zip ties"; Spark
1 Dec: "We can just make it a plug and we'll just have a little holder there that will hold": no latch, no receiver). The tray under
the chassis' floor: a 2.4 top plate on 4 x M3 x 8 button heads up into the chassis' inserts (O3.4 holes, the fit table's screw), two
2.4 side walls 34.0 apart (the 33 pack + 0.5 a side) down to z -42.7 with windows, the pack's end lips (it goes up from below, 2 of
foam over it, one 16 mm hook-and-loop strap through a 20 x 3.0 gap across the plate, under the chassis' floor), ahead of the pack the flow sensor
MTF-02P under a tape land between the walls (looking down, nothing below it), a front cross bar, and the two nose fork sockets
(3.2 bores, port and pockets) at the front bottom corners. No feet: the Scout lands on the cage's belly nodes.
Geometry: parts/scout_v5_lib.py keel() on tools/scout_v5_shape.py keel().
Hand calc (PCTG 45 MPa in-layer, ~20 across; topo/material.py):
  - landing 6 g x 0.62 kg = 37 N on four feet, 9.2 N each down a 2.4 x 10 wall end: 0.4 MPa. Margin > 50.
  - 35 g crash of the pack (175 g): 60 N sideways on one wall, held along its top edge, 20 below it: 1200 N mm on 74 x 2.4^2 / 6 =
    71 mm3: 16.9 MPa in-layer (the wall prints standing: across its layers 20): margin 1.2 across, so the strap and the lips share it.
  - 35 g down (the strap): 60 N on a 16 mm strap over two slot edges 20 long x 2.4: bearing 60 / (2 x 20 x 2.4) = 0.6 MPa. Margin > 30.
  - the nose forks: 186 N along a rod (frame model, 35 g diagonal) into its socket on the corner: shear on the wall's 2.4 x 8.4 root
    and the cross bar's 2.4 x 8.4: 186 / 40 = 4.6 MPa against 20 across. Margin 4.3.
  - the 4 M3: the nose node's 186 N x 2 at z -38.5 about the plate: 14.3 N m over the bolts' 74 pitch: 97 N a bolt pair, 48 N an insert
    (an M3 insert in PCTG holds > 300 N, E). Margin > 6.
Full cage and stress test (1 Dec, tools/scout_v5_stress.py; systems/scout_v5.stress.json): the keel now also carries the belly's six spokes
(the drone lands on the cage's belly nodes: no feet), so it was redrawn: the pack 11 aft (the balance with the lights), the aft bolts at x -48
ahead of the strap's gap (at -52 they were inside it: no hole in the plate), the front pair at y +-6; side walls 3.2 at the plate tapering to
2.4, no windows beside the pack; a full front wall (the shear panel for the low spokes' and the nose forks' side loads) with a 12 x 13
window for the pack's lead; a wedge ledge outside each wall under the strap's notch; the low walls 3.6 in the lead's bay; the oblique
sockets' bores floored at the wall's face. 37.9 g before, 58.6 g now. Worst index 0.59 of 0.7 (a 35 g hit on one side node; 2.53 before the
redraw), 0.36 of 0.5 landing (1.12 before; the belly nodes at +-119.5 since the taper); the pack's 175 g at 35 g on a wall 0.40, on its strap 0.27.
Print: top plate down (upside down), tree supports under the land and the cross bar, 0.2 layers, 4 walls, 40 % infill; ~3 h E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
import numpy as np, trimesh                                                        # noqa: E402
from parts.scout_v5_lib import keel, tm, save, laid                                 # noqa: E402

if __name__ == "__main__":
    t = tm(keel())
    pr = laid(t, trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
    sys.exit(0 if save("scout_v5_keel", pr, t, "top plate down, tree supports under the land and the cross bar, ~3 h") == "PASS" else 1)
