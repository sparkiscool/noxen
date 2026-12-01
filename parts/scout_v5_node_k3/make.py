"""Scout v5 cage node K3, PROTOTYPE (1 Dec, drawn): a BELLY node of the full cage (Spark 1 Dec: "It should be a full cage not just a half
cage around the propeller"), one of the four the Scout lands on, at (119.5, -119.5, -50) under a prop's outer half. 6 sockets for the 3.0 rods
S1-K3, NB-K3, K3-P6, K3-R7, BQ3-K3, BL3-K3 (the belt, two posts up to the ring, the keel's spokes), as tools/scout_v5_shape.py lays them out.
Geometry: parts/scout_v5_lib.py node("K3"), drawn plainly (Spark 1 Dec: "the nodes look like it's generated ... We're still just building
the structure"): ONE hub, a BALL O14.6 at the node's centre, sized to hold the nearest socket's floor with its full collar
round it; and ONE straight round collar a socket from the hub to its mouth, O8.3 outside all the way (bore 3.2 + 2 x wall). Nothing else:
no hull, web or cone between the collars (until 1 Dec the core was a convex hull over a ball on every floor: it read as generated).
The floors of K3-P6, K3-R7, BQ3-K3, BL3-K3 lie beyond the hub (pushed out by a close neighbour: 2.0 between two bores): each on its own collar, solid
from the hub to its floor (as a bar in bending at the hub: the "stem" index below).
Every bore: the fit table's bond 3.2, two resin grooves, a lead-in, three 0.3 pockets (socket_cuts(pockets=3)) and an O2.5 port 1.5 above its
floor out between the members, clear of every other bore by 2.0 (port_cut, parts/cage_node_lib.py).
The SOLE: a flat round pad O16 x 3.0 under the hub, the hub sitting on it, its face 7.0 under the centre (z -57), the lowest
thing on the drone by 8.8. The Overseer's foot nodes (parts/overseer_cage_node_2/feedback.md: PETG, thin webs between sockets, "it pretty
much just snaps everywhere") taught: PCTG, one solid body, the landing face the body's own, nothing glued under it.
Hand calc (the frame model, systems/scout_v5.cage_loads.json; PCTG 40 MPa in-layer, 20 across at its lower bound, topo/material.py):
  - landing 6 g x 0.70 kg = 41 N on four soles, 10 N each on 201 mm2: 0.05 MPa. Margin > 100.
  - a corner hit, 35 g on this node alone: 296 N on its sole, 1.5 MPa of bearing; from the pad into the hub through the ball's section at
    the pad's top (O12.2, 117 mm2): shear 2.5 MPa against 20 across the layers. Margin 8.
  - the stress test (tools/scout_v5_stress.py node_k0, voxel FE at h 0.6, every landing and corner-hit case, a hand's 50 N): crash 0.46 of
    0.7 (the corner hit, in the hub over the pad), flight 0.06 of 0.5; 0.20 and 0.02 on the hull core it replaces.
  depth = max(7.0, 2.0 + N / 56.5, the side force's bearing at 5.3 MPa, the end moment's bearing on the resin at 36.3 MPa)
  wall  = the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55..4.5
  stem  = the collar as a solid bar at the hub carrying M + V (s0 + d / 2), load / capacity
  this node's sockets, loads and indices: the row "K3" of systems/scout_v5.appendix.html; python parts/scout_v5_node_k3/make.py prints them.
Print: on its sole pad (as it sits on the drone, z up: the largest flat face down), tree supports under the collars, 0.2 layers, 5 walls,
100 % infill; ~40 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import node, node_report, tm, save, laid                    # noqa: E402

if __name__ == "__main__":
    t = tm(node("K3")); print(node_report("K3"))
    sys.exit(0 if save("scout_v5_node_k3", laid(t), t, "on its sole, tree supports, ~40 min") == "PASS" else 1)
