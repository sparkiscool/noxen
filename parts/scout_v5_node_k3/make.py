"""Scout v5 cage node K3, PROTOTYPE (1 Dec, drawn): a BELLY node of the full cage (Spark 1 Dec: "It should be a full cage not just a half
cage around the propeller"), one of the four the Scout lands on, at (119.5, -119.5, -50) under a prop's outer half. 6 sockets for the 3.0 rods
S1-K3, NB-K3, K3-P6, K3-R7, BQ3-K3, BL3-K3 (the belt, two posts up to the ring, the keel's spokes), as tools/scout_v5_shape.py lays them out.
Geometry: parts/scout_v5_lib.py node("K3"): each socket a collar from the node's centre to its mouth (bore 3.2, the fit table's bond; two
resin grooves, a lead-in, three 0.3 pockets, an O2.5 port 1.5 above its floor out between the members: parts/cage_node_lib.py), the core
the hull of a ball at the centre, one on each socket's axis at its floor, and the SOLE: a flat O16, 7.0 under the centre (z -57), the
lowest thing on the drone by 8.8. The Overseer's foot nodes (parts/overseer_cage_node_2/feedback.md: PETG, thin webs between sockets,
"it pretty much just snaps everywhere") taught: PCTG, one solid body, the landing face the body's own, nothing glued under it.
Hand calc (the frame model, systems/scout_v5.cage_loads.json; PCTG 45 MPa in-layer, ~20 across, topo/material.py):
  - landing 6 g x 0.70 kg = 41 N on four soles, 10 N each on 201 mm2: 0.05 MPa. Margin > 100.
  - 35 g belly crash 240 N on four, 60 N a sole; a corner hit 35 g on this node alone 240 N on its sole: 1.2 MPa of bearing, and through
    the 16 wide core to the sockets: shear 240 / (pi x 8^2) = 1.2 MPa against 20 across the layers. Margin 16.
  depth = max(7.0, 2.0 + N / 56.5, the side force's bearing at 5.3 MPa, the end moment's bearing on the resin at 36.3 MPa)
  wall  = the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55..4.5
  this node's sockets, loads and indices: the row "K3" of systems/scout_v5.appendix.html; python parts/scout_v5_node_k3/make.py prints them.
Print: on its sole (as it sits on the drone, z up: the largest flat face down), tree supports under the collars, 0.2 layers, 5 walls,
100 % infill; ~40 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import node, node_report, tm, save, laid                    # noqa: E402

if __name__ == "__main__":
    t = tm(node("K3")); print(node_report("K3"))
    sys.exit(0 if save("scout_v5_node_k3", laid(t), t, "on its sole, tree supports, ~40 min") == "PASS" else 1)
