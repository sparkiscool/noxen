"""Scout v5 cage node RM, PROTOTYPE (1 Dec, drawn; Spark: "for now let's just go non-topology generated"): 8 sockets for the 3.0 rods
RF-RM, RM-RB, RM-RS0, RM-RS1, MA0-RM, MA1-RM, MA2-RM, MA3-RM, as tools/scout_v5_shape.py lays them out. Geometry: parts/scout_v5_lib.py node("RM"): each socket a collar from the
node's centre to its mouth (bore 3.2, the fit table's bond; two resin grooves, a lead-in, three 0.3 pockets, an O2.5 port 1.5 above
its floor out between the members: parts/cage_node_lib.py socket_cuts / port_cut), the core between them the hull of a ball at the
centre and one on each socket's axis at its floor: no web thinner than a collar. Depth, wall and where each floor is: by hand from
the frame model's loads (systems/scout_v5.cage_loads.json; the rules of parts/scout_v4_node_lib.py, G/flex 650):
  depth = max(7.0, 2.0 + N / 56.5, the side force's bearing at 5.3 MPa, the end moment's bearing on the resin at 36.3 MPa)
  wall  = the collar as a tube carrying Me = M + V d / 2 at 0.27 of PCTG's crash strength along the socket, 2.55..4.5
  this node's sockets, loads and indices (load / capacity; under 1 holds): the row "RM" of systems/scout_v5.appendix.html;
  python parts/scout_v5_node_rm/make.py prints them.
Print: as it sits on the drone (z up), tree supports, 0.2 layers, 5 walls, 100 % infill (it is a few grams); ~30 min E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import node, node_report, tm, save, laid                    # noqa: E402

if __name__ == "__main__":
    t = tm(node("RM")); print(node_report("RM"))
    sys.exit(0 if save("scout_v5_node_rm", laid(t), t, "as on the drone, tree supports, ~30 min") == "PASS" else 1)
