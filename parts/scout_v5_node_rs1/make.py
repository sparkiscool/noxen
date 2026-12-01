"""Scout v5 cage node RS1, PROTOTYPE (1 Dec, drawn; Spark: "for now let's just go non-topology generated"): 7 sockets for the 3.0 rods
RM-RS1, RS1-P5, RS1-P6, RF-RS1, RB-RS1, RS1-R7, RS1-P4, as tools/scout_v5_shape.py lays them out.
Geometry: parts/scout_v5_lib.py node("RS1"), drawn plainly (Spark 1 Dec: "the nodes look like it's generated ... We're still just building
the structure"): ONE hub, a PUCK O18.2 x 8.3 on z at the node's centre (its rods all lie in one level plane: flat on the bed), sized to hold the nearest socket's floor with its full collar
round it; and ONE straight round collar a socket from the hub to its mouth, O8.3 outside all the way (bore 3.2 + 2 x wall). Nothing else:
no hull, web or cone between the collars (until 1 Dec the core was a convex hull over a ball on every floor: it read as generated).
The floors of RS1-P5, RS1-P6, RF-RS1, RB-RS1, RS1-R7, RS1-P4 lie beyond the hub (pushed out by a close neighbour: 2.0 between two bores): each on its own collar, solid
from the hub to its floor (as a bar in bending at the hub: the "stem" index below).
Every bore: the fit table's bond 3.2, two resin grooves, a lead-in, three 0.3 pockets (socket_cuts(pockets=3)) and an O2.5 port 1.5 above its
floor, straight up (port_cut, parts/cage_node_lib.py).
Depth, wall and where each floor is: by hand from the frame model's loads (systems/scout_v5.cage_loads.json; the rules of
parts/scout_v4_node_lib.py, G/flex 650):
  depth = max(7.0, 2.0 + N / 56.5, the side force's bearing at 5.3 MPa, the end moment's bearing on the resin at 36.3 MPa)
  wall  = the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55..4.5
  stem  = the collar as a solid bar at the hub carrying M + V (s0 + d / 2), load / capacity
  this node's sockets, loads and indices (load / capacity; under 1 holds): the row "RS1" of systems/scout_v5.appendix.html;
  python parts/scout_v5_node_rs1/make.py prints them.
Print: as it sits on the drone (z up, the puck's flat face on the bed), tree supports, 0.2 layers, 5 walls, 100 % infill (it is a few grams); ~30 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import node, node_report, tm, save, laid                    # noqa: E402

if __name__ == "__main__":
    t = tm(node("RS1")); print(node_report("RS1"))
    sys.exit(0 if save("scout_v5_node_rs1", laid(t), t, "as on the drone, tree supports, ~30 min") == "PASS" else 1)
