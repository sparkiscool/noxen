"""Scout v5 cage node K4, PROTOTYPE (1 Dec, drawn): a BELLY node of the hugging cage (Spark 1 Dec: "this could definitely be more compact It needs to hug
the body more tightly"), one of the five the Scout lands on: the NOSE node of the hug, at (155, 0, -45) under the head (the head's lowest sweep is z -37.5: with its 3 inside the hull the nose can be no higher).
6 sockets for the 3.0 rods K4-R0, K4-R7, K4-W3, K4-W0, K0-K4, K3-K4, as tools/scout_v5_shape.py lays them out.
Geometry: parts/scout_v5_lib.py node("K4"), drawn plainly (Spark 1 Dec: "the nodes look like it's generated ... We're still just building
the structure"): ONE hub, a BALL O16.0 at the node's centre, sized to hold the nearest socket's floor with its full collar
round it; and ONE straight round collar a socket from the hub to its mouth, O8.3 outside all the way (bore 3.2 + 2 x wall). Nothing else:
no hull, web or cone between the collars (until 1 Dec the core was a convex hull over a ball on every floor: it read as generated).
The floors of K4-R0, K4-R7, K4-W3, K4-W0 lie beyond the hub (pushed out by a close neighbour: 2.0 between two bores): each on its own collar, solid
from the hub to its floor (as a bar in bending at the hub: the "stem" index below).
Every bore: the fit table's bond 3.2, two resin grooves, a lead-in, three 0.3 pockets (socket_cuts(pockets=3)) and an O2.5 port 1.5 above its
floor out between the members, clear of every other bore by 2.0 (port_cut, parts/cage_node_lib.py).
The SOLE: a flat round pad O16 x 3.0 under the hub, the hub sitting on it, its face 7.0 under the centre (z -52), the lowest
thing on the drone by 6.0. The Overseer's foot nodes (parts/overseer_cage_node_2/feedback.md: PETG, thin webs between sockets, "it pretty
much just snaps everywhere") taught: PCTG, one solid body, the landing face the body's own, nothing glued under it.
Hand calc (the frame model, systems/scout_v5.cage_loads.json; PCTG 40 MPa in-layer, 20 across at its lower bound, topo/material.py):
  - landing 6 g x 0.80 kg = 47 N on the four hubs' soles (the nose node shares it on the ground), 12 N each on 201 mm2: 0.06 MPa. Margin > 100.
  - a corner hit, 35 g on this node alone: 274 N on its sole, 1.4 MPa of bearing; from the pad into the hub through the ball's section at
    the pad's top (O13.9, 151 mm2): shear 1.8 MPa against 20 across the layers. Margin 11.0.
  - the stress test (tools/scout_v5_stress.py node_k0, voxel FE at h 0.6 on the hub K0, every landing and corner-hit case, a hand's 50 N): crash 0.50 of
    0.7, flight 0.07 of 0.5; K4 is drawn by the same rule and its sockets carry the loads in its own row.
  depth = max(7.0, 2.0 + N / 56.5, the side force's bearing at 5.3 MPa, the end moment's bearing on the resin at 36.3 MPa)
  wall  = the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55..4.5
  stem  = the collar as a solid bar at the hub carrying M + V (s0 + d / 2), load / capacity
  this node's sockets, loads and indices: the row "K4" of systems/scout_v5.appendix.html; python parts/scout_v5_node_k4/make.py prints them.
Print: on its sole pad (as it sits on the drone, z up: the largest flat face down), tree supports under the collars, 0.2 layers, 5 walls,
100 % infill; ~40 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import node, node_report, tm, save, laid                    # noqa: E402

if __name__ == "__main__":
    t = tm(node("K4")); print(node_report("K4"))
    sys.exit(0 if save("scout_v5_node_k4", laid(t), t, "on its sole, tree supports, ~40 min") == "PASS" else 1)
