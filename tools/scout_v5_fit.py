"""Scout v5's assembly-check geometry (tools/assembly_check.py, systems/scout_v5.assembly.json "assembly" -> "generate"), from the
layout's and the drawn parts' own numbers (tools/scout_v5_shape.py, parts/scout_v5_lib.py, parts/scout_v5_head_lib.py). The build's order:
   0  the bare chassis: 12 heat-set inserts from above (4 M3 FC posts, 4 M3 keel bosses, 4 M2.5 Radxa posts)
   5  the XT60W-M dropped into its pocket (epoxy); 6 the motors down on their pads, 4 x M2 x 10 each up from below
   8  the XR2 and the UBEC taped to the floor; 10 the FC down on its posts, 4 x M3 x 8; 12 the Radxa over the XR2, 4 x M2.5 x 5
  20  the boom bonded into the nose wall and the head frame onto it; 24 the SG90 (horn on) lowered into the saddle, its tab screw
  26  the camera slid into the cradle in hand, its two side screws; 28 the cradle lowered onto the horn at nod 0, the horn's two screws, the idler
  30  the keel up under the floor, 4 x M3 x 8 from below; the feet glued; 32 the flow sensor taped under its land
  40  the lid down, 3 x M2 self-tappers
  50  the cage: every rod end out of its socket along the rod (each bore open from its floor past its mouth)
 100  the head's nod, through everything
 200  the props (2 x M2 each from above, through the roof)
 205  what is done with the whole drone built, every flight: the pack up into the keel from below and strapped, its plug pushed into
      the drone's (a thumb and a finger: one clear way to the plug is enough); 206 the lid off aft between the mast's legs (service)
Taped or glued, no fastener: the XR2, the UBEC, the flow sensor (tape lands), the plug (epoxy), the feet (CA), the rods and the boom (G/flex).
"""
import json, os, sys
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p in (HERE, ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)
R = lambda p: [round(float(v), 3) for v in p]
CH, LID, KEEL, HF, SV, CR, CAM, HORN = ("scout_v5_" + n for n in ("chassis", "lid", "keel", "head_frame", "servo", "cradle", "camera", "horn"))
HORN_HOLES = (14.5, 12.5, 10.5)                    # E: the SG90 single arm's outer holes from its centre


def paths():
    import scout_v5_shape as S
    import parts.scout_v5_head_lib as H
    L = json.load(open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")))["node_loads"]
    K = S.sockets(L); P = []
    for (k, nm), s in K.items():
        f0 = S.P(k) + s["u"] * s["s0"]; f1 = S.P(k) + s["u"] * (s["s0"] + s["depth"])
        P.append(dict(name=f"rod {nm} out of {k}", part="scout_v5_cage_rods", order=50, fit="bond", body={"cylinder": {"p0": R(f0), "p1": R(f1), "r": S.ROD_R}},
                      out=R(s["u"]), length_mm=round(s["depth"] + 1.0, 2), into=[S.PRINTED.get(k, f"scout_v5_node_{k.lower()}")],
                      why="the rod's end slides out of its socket along the rod: the bore open from its floor past the mouth"))
    z = S.BOOM["z"]; d = S.BOOM["depth"]
    for nm, x0, u, into in (("the chassis' nose wall", S.BOOM["x0"], 1, CH), ("the head frame", S.BOOM["x1"], -1, HF)):
        P.append(dict(name=f"boom out of {nm}", part="scout_v5_boom", order=20, fit="bond", body={"cylinder": {"p0": [x0, 0, z], "p1": [x0 + u * d, 0, z], "r": S.BOOM["r"]}},
                      out=[u, 0, 0], length_mm=d + 1.0, into=[into], why="the 6 x 4 tube's end out of its 6.2 x 15 socket along the tube"))
    up = R(H.servo_T()[:3, 2])
    down = lambda part, order, L_, fit, into, why, **kw: dict(name=f"{part[9:]} {'up from below' if kw.get('below') else 'down from above'}", part=part, order=order,
                                                             out=[0, 0, -1 if kw.pop("below", False) else 1], length_mm=L_, fit=fit, into=into, why=why, **kw)
    P += [down("scout_v5_xt60", 5, 14, "slide", [CH], "the XT60W-M dropped into its pocket from above, its tabs and leads down the wall's slot; epoxied"),
          down("scout_v5_xr2", 8, 15, "slide", [CH], "flat on the floor on tape, before the Radxa goes over it"),
          down("scout_v5_ubec", 8, 15, "slide", [CH], "across the floor behind the FC on tape"),
          down("scout_v5_fc", 10, 20, "slide", [CH], "down onto its 4 posts between the side walls"),
          down("scout_v5_radxa", 12, 15, "slide", [CH], "down onto its 4 posts, over the XR2"),
          down(KEEL, 30, 20, "mate", [CH], "the keel up under the floor from below, its top plate on the floor", below=True),
          down("scout_v5_flow", 32, 12, "slide", [KEEL], "the flow sensor up under its tape land between the keel's walls", below=True),
          down(LID, 40, 25, "mate", [CH], "the lid down onto the walls' top, its three ears on the bosses (before the cage's rods)"),
          down("scout_v5_pack", 205, 45, "slide", [KEEL], "every flight, the whole drone built: the pack up into the keel from below between the walls and the end lips, then the strap", below=True),
          dict(name="lid off aft between the mast's legs (service, the cage on)", part=LID, order=206, moves=[{"out": [0, 0, 1], "length_mm": 0.4}, {"out": [-1, 0, 0], "length_mm": 150}], fit="mate",
               into=[CH], why="with the roof and the mast over it the lid lifts 0.4 off its screws' bosses and slides out aft, under the roof and over the tail fork")]
    for k in range(1, 5):
        P.append(down(f"scout_v5_motor_{k}", 6, 10, "slide", [CH], "the 2004 down on its pad"))
    P += [dict(name="SG90 (horn on) down into the head frame's saddle", part=SV, order=24, out=up, length_mm=30, fit="slide", into=[HF], **{"with": [HORN]},
               why="step 2 (parts/scout_v5_head_lib.py): lowered along its own long side, its lower tab into the floor's slot"),
          dict(name="camera into the cradle (in hand)", part=CAM, order=26, out=[1, 0, 0], length_mm=50, fit="slide", against=[CR], into=[CR],
               why="step 3: the case slid in from the front until its back meets the rear lip, the cradle still off the head"),
          dict(name="cradle lowered onto the horn", part=CR, order=28, out=[0, 0, 1], length_mm=45, fit="mate", into=[HF, SV, HORN], **{"with": [CAM]},
               why="step 4: the cradle with the camera at nod 0 lowered straight down, an arm each side of the SG90, the horn up its channel from the open bottom edge"),
          dict(name=f"head nods {S.NOD[0]:.0f}..+{S.NOD[1]:.0f} deg", part=CR, order=100, **{"with": [CAM, HORN]},
               turn={"axis": [0, 1, 0], "at": R(S.AXIS), "deg": [-S.NOD[1], -S.NOD[0]]}, fit="mate", into=[HF, SV],
               why="the cradle, the camera and the horn about the SG90's axis over the whole nod, parked level: through the head frame, the boom, the cage's nose and the props")]
    return P


def fasteners():
    import scout_v5_shape as S
    import parts.scout_v5_lib as LB
    import parts.scout_v5_head_lib as H
    F = []
    for nm, pts, z, kind, L_ in (("FC post's M3", LB.FC_POSTS, LB.FC_POST_Z, "M3 insert", 5.7), ("keel boss's M3", S.KEEL_BOLTS, S.FLOOR + 6.0, "M3 insert", 5.7), ("Radxa post's M2.5", LB.RADXA_POSTS, LB.RADXA_POST_Z, "M2.5 insert", 4.0)):
        for k, (x, y) in enumerate(pts):
            F.append(dict(name=f"{nm} insert {k + 1}", part=CH, kind=kind, order=0, against=[CH], at=R((x, y, z)), approach=[0, 0, 1], len_mm=L_, why="the iron from above into the bare chassis"))
    for i, (mx, my) in enumerate(S.MOTORS):
        for k, (dx, dy) in enumerate([(a_, b_) for a_ in (-6.0, 6.0) for b_ in (-6.0, 6.0)]):
            F.append(dict(name=f"motor {i + 1} screw {k + 1}", part=CH, kind="M2 cap", order=6, at=R((mx + dx, my + dy, -2.0)), approach=[0, 0, -1], len_mm=6,
                          why="M2 x 10 up through the solid pad into the motor's base, the hex key from below"))
    for k, (x, y) in enumerate(LB.FC_POSTS):
        F.append(dict(name=f"FC screw {k + 1}", part="scout_v5_fc", kind="M3 cap", order=10, at=R((x, y, LB.FC_POST_Z + 1.6 + 2.0 + 3.0)), approach=[0, 0, 1], len_mm=5.7,
                      why="M3 x 8 down through the FC's grommet into the post's insert"))
    for k, (x, y) in enumerate(LB.RADXA_POSTS):
        F.append(dict(name=f"Radxa screw {k + 1}", part="scout_v5_radxa", kind="M2.5 screw", order=12, at=R((x, y, LB.RADXA_POST_Z + 1.6 + 1.7)), approach=[0, 0, 1], len_mm=4,
                      why="M2.5 x 5 down through the board into the post's insert"))
    # the head (parts/scout_v5_head_lib.py's steps)
    par = lambda p: R(trimesh.transform_points([p], H.pose(0.0))[0]); sv = lambda p: R(trimesh.transform_points([p], H.servo_T())[0]); up = R(H.servo_T()[:3, 2])
    a_ = H.SO - H.ARM_P + H.CH
    F += [dict(name="horn's centre screw (on the bench)", part=HORN, kind="M2 screw", order=23, against=[SV], ignore=[HORN], at=par((0.0, a_ + 1.4, 0.0)), approach=[0, 1, 0], len_mm=4,
               why="step 1, in hand: the horn on the SG90's spline before the SG90 goes in"),
          dict(name="SG90 lowered into its saddle and held", part=SV, kind="hold", order=24, at=sv((0.0, H.YB + 6.0, H.SG["body_z"][1])), approach=up, why="fingers on the SG90's top as it goes down, and while its tab screw goes in"),
          dict(name="SG90 lower tab screw", part=HF, kind="M2 self-tapper", tool="ph1", order=24, at=sv((0.0, H.YS - H.SG["tab_y"][0], H.HOLE_Z)), approach=[0, 1, 0], len_mm=8,
               why="step 2: -y through the lower tab into the floor's pilot, the driver from +y along the floor's channel (the cradle not on yet)")]
    for sy in (1, -1):
        F.append(dict(name=f"camera side screw {'+y' if sy > 0 else '-y'}", part=CR, kind="M2.5 screw", order=26, against=[CR, CAM], at=par((H.R0 + 6.0, sy * (H.SO + 2.25), 0.0)), approach=[0, sy, 0], len_mm=4,
                      why="step 3, in hand: the case's own side screw through the rail's slot"))
    for k in range(2):
        F.append(dict(name=f"horn screw {k + 1} through the cradle's arm", part=CR, kind="M2 self-tapper", order=28, len_mm=4,
                      ways=[dict(at=par((0.0, H.SO - 0.9, r)), approach=[0, 1, 0]) for r in HORN_HOLES[k:]],
                      why="step 4: a PH0 from +y, outside, through the arm's slot into one of the horn's outer holes"))
    F += [dict(name="cradle held while the horn's screws go in", part=CR, kind="hold", order=28, at=par((H.F1, 0.0, 12.0)), approach=[1, 0, 0], why="a finger on the case's front, over the lens"),
          dict(name="idler M3 x 8 through the cradle's -y arm", part=CR, kind="M3 cap", order=28, at=par((0.0, -H.SO + 3.1, 0.0)), approach=[0, -1, 0], len_mm=8,
               why="step 5: from -y, outside, cutting its thread in the boss's pilot, its end in the saddle's bore")]
    for k, (x, y) in enumerate(S.KEEL_BOLTS):
        F.append(dict(name=f"keel bolt M3 x 8 {k + 1}", part=KEEL, kind="M3 cap", order=30, at=R((x, y, -S.KEEL_T - 1.7)), approach=[0, 0, -1], len_mm=5.7,
                      why="up from below through the keel's top plate into the chassis' insert, the pack out"))
    for k, (x, y) in enumerate(LB.LID_SCREWS):
        F.append(dict(name=f"lid screw {k + 1}", part=LID, kind="M2 self-tapper", order=40, len_mm=8,
                      ways=[dict(at=R((x, y, S.WALL_Z + S.LID_T + 1.3)), approach=[0, 0, 1]), dict(at=R((x, y, S.WALL_Z + S.LID_T + 1.3)), approach=[0, 0, 1], order=206)],
                      why="M2 x 8 down through the lid's ear into the boss's pilot; the second way is the same screw with the whole cage on (service)"))
    for i, (mx, my) in enumerate(S.MOTORS):
        for k, dx in enumerate((-2.5, 2.5)):
            F.append(dict(name=f"prop {i + 1} screw {k + 1}", part=f"scout_v5_blades_{i + 1}", kind="M2 screw", order=200, at=R((mx + dx, my, S.Z_PROP + 3.5)), approach=[0, 0, 1], len_mm=5,
                          ignore=[f"scout_v5_{n}_{i + 1}" for n in ("prop", "motor", "blades")], why="last: the T-mount's two M2 from above, the driver down through the roof"))
    px = S.XO + 0.3 + S.XT60["body"]; pt = (px, S.PLUG_Y, S.PLUG_Z)
    dirs = [(1, 0, 0), (0.94, 0, 0.34), (0.87, 0.5, 0), (0.8, 0.45, 0.4), (0.7, 0, -0.7), (0.7, 0.5, -0.5), (0, 0, -1), (0, 0, 1), (0.5, 0.8, 0.3)]
    F.append(dict(name="pack's plug pushed into the drone's (and pulled)", part="scout_v5_xt60", kind="push", order=205, ignore=["scout_v5_xt60"],
                  ways=[dict(at=R(np.array(pt) + np.array([8.0, 0, 0])), approach=R(np.array(d) / np.linalg.norm(d))) for d in dirs],
                  why="every flight, the whole drone built: a finger's way to the pack's XT60W-F 8 ahead of the holder's face (a thumb and a finger grip it top and bottom; one clear way in is the check)"))
    F.append(dict(name="pack held up while the strap closes", part="scout_v5_pack", kind="hold", order=205, at=R((S.PACK_X, 0.0, S.PACK_TOP - S.PACK["H"])), approach=[0, 0, -1],
                  why="a hand under the pack, the strap round it and over the keel's top plate"))
    return F


def generate(a):
    return dict(paths=paths(), fasteners=fasteners(), order={"scout_v5_node_*": 50, "scout_v5_prop_*": 200, "scout_v5_blades_*": 200, HF: 20, "scout_v5_foot": 31})


def timeline(a):
    """the page's motion (tools/build_site.py "timeline"): the drone stands still (the view buttons then show what they name: on the default
    turntable the "head" close-up looked wherever the spin had got to) and the head nods level -> +45 -> -20 -> level in 12 s"""
    import scout_v5_shape as S
    names = [p["name"] for p in a["parts"]]; by = {p["id"]: p["name"] for p in a["parts"]}
    head = [by[i] for i in (CR, CAM, HORN) if i in by]
    key = [(0.0, 0.0), (1.0, 0.0), (4.0, S.NOD[1]), (5.0, S.NOD[1]), (9.0, S.NOD[0]), (10.0, S.NOD[0]), (12.0, 0.0)]

    def poses(t):
        d = float(np.interp(t % 12.0, [k[0] for k in key], [k[1] for k in key]))
        N = trimesh.transformations.rotation_matrix(-np.radians(d), [0, 1, 0], S.AXIS)
        P = {n: np.eye(4) for n in names}
        P.update({n: N for n in head})
        return P
    return poses, 12.0, []
