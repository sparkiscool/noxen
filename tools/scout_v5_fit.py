"""Scout v5's assembly-check geometry (tools/assembly_check.py, systems/scout_v5.assembly.json "assembly" -> "generate"), from the
layout's own numbers (tools/scout_v5_shape.py):
  generate(a)  one assembly path per rod end: the rod's end (O3, its bore floor to the mouth) pulled out of its socket along the rod, the
               socket's depth + 1: every bore open from its floor past its mouth (a node's own collars, a neighbour's, the chassis, the
               keel). The rods and nodes go on after the body is built (order 50). The boom's two ends the same way (order 20).
               The head's nod: the cradle and the camera turned over the whole range through everything else.
CONCEPT (1 Dec): the printed parts are envelopes, so the paths of the boards, the pack, the plug, the lid and the keel and a tool to every
fastener come with the drawn parts (PROTOTYPE); until then the check reports "fasteners: none declared".
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p in (HERE, ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)


def generate(a):
    import scout_v5_shape as S
    L = json.load(open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")))["node_loads"]
    K = S.sockets(L); paths = []
    R = lambda p: [round(float(v), 3) for v in p]
    for (k, nm), s in K.items():
        f0 = S.P(k) + s["u"] * s["s0"]; f1 = S.P(k) + s["u"] * (s["s0"] + s["depth"])
        into = S.PRINTED.get(k, f"scout_v5_node_{k.lower()}")
        paths.append(dict(name=f"rod {nm} out of {k}", part="scout_v5_cage_rods", order=50, fit="bond", body={"cylinder": {"p0": R(f0), "p1": R(f1), "r": S.ROD_R}},
                          out=R(s["u"]), length_mm=round(s["depth"] + 1.0, 2), into=[into],
                          why="the rod's end slides out of its socket along the rod: the bore open from its floor past the mouth"))
    z = S.BOOM["z"]; d = S.BOOM["depth"]
    for nm, x0, u, into in (("the chassis' nose wall", S.BOOM["x0"], 1, "scout_v5_chassis"), ("the head frame", S.BOOM["x1"], -1, "scout_v5_head_frame")):
        paths.append(dict(name=f"boom out of {nm}", part="scout_v5_boom", order=20, fit="bond", body={"cylinder": {"p0": [x0, 0, z], "p1": [x0 + u * d, 0, z], "r": S.BOOM["r"]}},
                          out=[u, 0, 0], length_mm=d + 1.0, into=[into], why="the 6 x 4 tube's end out of its 6.2 x 15 socket along the tube"))
    paths.append(dict(name=f"head nods {S.NOD[0]:.0f}..+{S.NOD[1]:.0f} deg", part="scout_v5_cradle", order=100, **{"with": ["scout_v5_camera"]},
                      turn={"axis": [0, 1, 0], "at": R(S.AXIS), "deg": [-S.NOD[1], -S.NOD[0]]}, fit="mate", into=["scout_v5_head_frame", "scout_v5_servo"],
                      why="the cradle and the camera about the SG90's axis over the whole nod, parked level: through the head frame, the boom, the cage's nose and the props"))
    return dict(paths=paths, order={"scout_v5_node_*": 50, "scout_v5_prop_*": 200, "scout_v5_blades_*": 200})
