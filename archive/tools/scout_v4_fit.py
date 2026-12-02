"""Scout v4's assembly-check geometry (tools/assembly_check.py, systems/scout_v4.assembly.json "assembly"):
  rods(line)   the cage rods as they are cut: each from its bore floor to the far bore floor (parts/scout_v4_node_lib SOCKET_START, "rod
               end on the bore floor, s0 to s0"); the page's rods mesh runs 3 mm short of the node centres and stood 8.5 mm into every node.
  generate(a)  one assembly path per rod end: the rod's end (O3, from its bore floor to the mouth) pulled out of its socket along the rod,
               the socket's depth + 1: every bore open from its floor out past its mouth (the node's own generated material, a
               neighbour's collar, another rod, the frame). The rods go on after the probe's mechanism and before the head (order 50).
  fasteners    (29 Nov, tools/assembly_check.py tools rule) every screw, nut, insert and held part of the Scout v4 with its tool and the
               way it comes, from the drawings' own numbers: head_fasteners (the probe's head, on the drone and on the bench kit),
               frame_fasteners (the one-body frame: inserts, motors, boards, the battery mechanism's bolts, the spool's axle, the
               props), bench_fasteners (the bench kit: its base's inserts, the axle, the 4 bolts down into the base). Taped or pressed,
               no fastener: the XR2, DRV8833, UBEC and flow sensor (tape lands), the N20 (two press rails), the pinion (pressed on the
               shaft), the roller (its leaf), the rods (bonded).
"""
import importlib.util, os, sys
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if HERE not in sys.path:
    sys.path.insert(0, HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)


def _cage():
    import parts.scout_v4_node_lib as N
    return N


def _ends():
    """[(rod name, node, u away from the node, floor s0, depth)] for both ends of every rod"""
    N = _cage(); S = N.S; L = N.L
    P = {k: np.asarray(v, float) for k, v in S.NODES.items()}
    depth = {}
    for k in S.NODES:
        try:
            for m in N.members(k):
                depth[(k, m["name"])] = float(m["depth"])
        except Exception:
            pass
    out = []
    for i, j in list(S.RODS) + list(getattr(S, "TIES", [])):
        nm = f"{i}-{j}"; u = P[j] - P[i]; u = u / np.linalg.norm(u)
        for k, uk in ((i, u), (j, -u)):
            s0 = L.SOCKET_START.get((k, nm), L.NODE_R)
            if k == "RM" and hasattr(S, "RM_MOUTH"):
                s0 = float(S.RM_MOUTH.get(j if k == i else i, s0))
            out.append((nm, k, uk, float(s0), depth.get((k, nm), float(getattr(L, "DEPTH", 7.0)))))
    return P, out


def rods(line=None):
    P, ends = _ends()
    by = {}
    for nm, k, u, s0, d in ends:
        by.setdefault(nm, []).append(P[k] + u * s0)
    ms = [trimesh.creation.cylinder(radius=1.5, segment=[a, b], sections=24) for a, b in by.values()]
    return trimesh.util.concatenate(ms)


def generate(a):
    P, ends = _ends()
    paths = []
    node_of = {k: f"scout_v4_node_{k.lower()}" for k in P}
    for nm, k, u, s0, d in ends:
        f0, f1 = P[k] + u * s0, P[k] + u * (s0 + d)
        into = node_of[k]
        if not os.path.exists(os.path.join(ROOT, "parts", into)):
            into = "scout_v4_frame"                                # RM's sockets too (24 Nov: the probe's base is the frame)
        paths.append(dict(name=f"rod {nm} out of {k}", part="scout_v4_cage_rods", order=50, fit="bond",
                          body={"cylinder": {"p0": f0.round(3).tolist(), "p1": f1.round(3).tolist(), "r": 1.5}},
                          out=u.round(5).tolist(), length_mm=round(d + 1.0, 2), into=[into],
                          why="the rod's end slides out of its socket along the rod: the bore open from its floor past the mouth"))
    return dict(paths=paths + head_paths(a), fasteners=frame_fasteners(a) + head_fasteners(a), order={"scout_v4_receiver_bolts": 6.9})


def head_paths(a=None):
    """what the head's meshes do not draw and its fasteners need a way for (29 Nov): blade B's pin (an M2 x 6 and its nut, made fast on
    the blade in hand) up the clip's slot and channel as the sleeve goes down over it; the SG90's lead (either end face, E) down a
    column's relief as the SG90 is lowered into its saddle. Bodies from parts/scout_v4_head_frame/make.py"""
    spec = importlib.util.spec_from_file_location("hf_make", os.path.join(ROOT, "parts", "scout_v4_head_frame", "make.py"))
    HF = importlib.util.module_from_spec(spec); spec.loader.exec_module(HF)
    R = lambda p: [round(float(v), 3) for v in p]
    (p0, p1, r), nut = HF.pin_bodies()
    P = [dict(name="blade B's pin up the clip's slot (its shank)", part="scout_v4_probe_mast_b", order=60, out=[0, 0, -1], length_mm=16, fit="screw",
              body={"cylinder": {"p0": R(p0), "p1": R(p1), "r": r}}, into=["scout_v4_head_frame"], against=["scout_v4_head_frame"],
              why="the M2 x 6 fixed on blade B in hand: the sleeve slides down over it, the shank up the -x wall's slot from its open bottom edge"),
         dict(name="blade B's pin up the clip's channel (its nut)", part="scout_v4_probe_mast_b", order=60, out=[0, 0, -1], length_mm=16, fit="slide",
              body={"box": R(nut)}, into=["scout_v4_head_frame"], against=["scout_v4_head_frame"],
              why="its M2 nut on the blade's outer face, up the channel in the wall's inner face")]
    for k, b in enumerate(HF.lead_bodies()):
        P.append(dict(name=f"SG90's lead down a column's relief ({'+x' if k == 0 else '-x'} end)", part="scout_v4_probe_servo", order=70, moves=[{"out": [0, -1, 0], "length_mm": 0.5}, {"out": [0, 0, 1], "length_mm": 30}], fit="slide",
                      body={"box": R(b)}, into=["scout_v4_head_frame"], against=["scout_v4_head_frame"],
                      why="the SG90's three wires where they leave the case (E: 4.3 from its bottom, either end face): down with the SG90, seated in the relief"))
    return P


HEAD_GROUP = ["scout_v4_cradle", "scout_v4_probe_tilt", "scout_v4_probe_leds", "scout_v4_probe_horn"]
HORN_HOLES = (14.5, 12.5, 10.5)                    # E: the SG90 single arm's outer holes from its centre (2 mm pitch, the last ~14.5)


def head_fasteners(a=None):
    """the probe head's fasteners in the order of parts/scout_v4_head_lib.py (head frame 55, blades 60, SG90 70, camera 75, cradle 80)"""
    import parts.scout_v4_head_lib as H
    S = H.S; ax, ay, az = (float(v) for v in S.AXIS); mx = S.MAST_X; hz = S.THROAT["z1"]; top = hz + S.HEAD["clip"]
    cw = S.LENS_HALF + 0.4 + 2.2; hx = H.hole_x(); b0, b1 = ay - H.Y_BRK - H.INSERT[1], ay - H.Y_BRK
    tilt = float(np.degrees(S.TILT)); R = lambda p: [round(float(v), 3) for v in p]
    par = lambda p: R(trimesh.transform_points([p], H.pose(tilt))[0])          # a cradle point, parked
    par_u = lambda u: R(H.pose(tilt)[:3, :3] @ np.asarray(u, float))
    nod0 = [{"parts": HEAD_GROUP, "turn": {"axis": [0, 1, 0], "at": R(S.AXIS), "deg": tilt}}]   # the head at nod 0, as the cradle is lowered
    HF, SV, CR, CAM, HORN = "scout_v4_head_frame", "scout_v4_probe_servo", "scout_v4_cradle", "scout_v4_probe_tilt", "scout_v4_probe_horn"
    F = [dict(name="idler bracket's M3 insert set", part=HF, kind="M3 insert", order=0, against=[HF], len_mm=H.INSERT[1],
              ways=[dict(at=R((ax, b0, az)), approach=[0, -1, 0]), dict(at=R((ax, b1, az)), approach=[0, 1, 0])],
              why="in hand, before the frame goes on the blades: the iron from outside the bracket (or from the cradle's room)"),
         dict(name="blade A's M2 through the clip's +x wall", part=HF, kind="M2 screw", order=60, at=R((mx + cw, 5.0, top - 3.0)), approach=[1, 0, 0], len_mm=6,
              why="the head frame on the blades' tip: a PH0 from +x under the plate's edge"),
         dict(name="blade B's pin: its M2 x 6", part=HF, kind="M2 screw", order=59, against=[], at=R((mx - 1.88 + 0.13 + 1.6, -5.0, hz + 7.5)), approach=[1, 0, 0], len_mm=6,
              why="in hand, before the sleeve goes on (the blades' tips spread): from blade B's curved-in face out through its hole"),
         dict(name="blade B's pin: its M2 nut", part=HF, kind="M2 nut", order=59, against=[], at=R((mx - 1.88 - 1.6, -5.0, hz + 7.5)), approach=[-1, 0, 0], len_mm=2,
              why="in hand, before the sleeve goes on: pliers on the nut on the blade's outer face (inside the lens, as drawn until 29 Nov, no tool reached it with the sleeve on)"),
         dict(name="horn's centre screw (on the bench)", part=HORN, kind="M2 screw", order=69, against=[SV], ignore=[HORN],
              at=R((ax, ay + H.WY - H.CH - 1.4, az)), approach=[0, -1, 0], len_mm=4, why="step 1, in hand: the horn on the SG90's spline before the SG90 goes in")]
    F.append(dict(name="SG90 lowered into its saddle", part=SV, kind="hold", order=70, at=R((ax + H.SG["xc"], ay + H.YS + H.SG["body_y"] / 2, az + H.SG["half_z"])), approach=[0, 0, 1],
                  why="fingers on the SG90's top as it goes down between the columns"))
    for k, x in enumerate(hx):
        F.append(dict(name=f"SG90 tab screw {k + 1}", part=HF, kind="M2 self-tapper", tool="ph1", order=70, at=R((x, ay + H.YS + H.SG["tab_y"][0], az)), approach=[0, -1, 0],
                      len_mm=8, why="step 2: +y through the tab into the ring's column, the driver from -y through the cradle's room (the cradle not on yet), past the bracket"))
    F.append(dict(name="SG90 held in its ring", part=SV, kind="hold", order=70, at=R((ax + H.SG["xc"], ay + H.YS + H.SG["body_y"], az)), approach=[0, 1, 0],
                  why="a finger on the SG90's far end while its two tab screws go in"))
    for sy in (1, -1):
        F.append(dict(name=f"camera side screw {'+y' if sy > 0 else '-y'}", part=CR, kind="M2.5 screw", order=75, against=[CR, CAM],
                      at=par((H.F0 - 6.0, sy * (H.Y_BOSS - 0.1), 0.0)), approach=par_u((0, sy, 0)), len_mm=4,
                      why="step 3, in hand, the cradle off the head: the case's own side screw through the wall's slot, its head in the recess (to 22.9 off the axis)"))
    for k in range(2):
        F.append(dict(name=f"horn screw {k + 1} into the cradle's wall", part=CR, kind="M2 self-tapper", order=80, len_mm=3,
                      ways=[dict(at=R((ax, ay + H.WY - H.CH + 1.5 + 1.0, az + r)), approach=[0, 1, 0], moved=nod0) for r in HORN_HOLES[k:]],
                      why="step 4, the cradle down on the horn at nod 0 (its arm up): a PH0 from +y over the SG90's case and the ring's top bar, through one of the arm's outer holes into the slot pilot"))
    F.append(dict(name="cradle held while the horn's screws go in", part=CR, kind="hold", order=80, moved=nod0, at=R((ax + H.F0 - 6.0, ay, az + H.SO)), approach=[0, 0, 1],
                  why="a finger on the sleeve's top"))
    F.append(dict(name="idler M3 x 10 through the bracket's insert", part=CR, kind="M3 cap", order=80, at=R((ax, b0 - 3.0, az)), approach=[0, -1, 0], len_mm=10,
                  why="step 5: from -y through the bracket's insert into the cradle's bore"))
    return F


def _axle(present, y_head, y_nut, order, part):
    import scout_v4_shape as S
    cx, cz = S.SPOOL["c"]
    return [dict(name="spool axle M3 x 50: its head (-y)", part=part, kind="M3 cap", order=order, at=[cx, y_head, cz], approach=[0, -1, 0], len_mm=6, against=present,
                 why="the hex key on the axle's head while the nyloc is run on"),
            dict(name="spool axle's M3 nyloc (+y)", part=part, kind="M3 nyloc", order=order, at=[cx, y_nut, cz], approach=[0, 1, 0], len_mm=6, against=present,
                 why="a 5.5 nut driver over the nyloc on the +y boss's face (the screw's end runs into its hollow shaft)")]


def _probe_holds(present, part, order, below=True):
    import scout_v4_shape as S
    cx, cz = S.SPOOL["c"]; pz = cz - S.GEAR["c"]; gy0, gy1 = S.GEAR["y"]; m = S.MOTOR
    ye = S.N20_FACE - 27.0                                                     # the can's end, seated
    return [dict(name="pinion held on the tip bearing's boss", part=part, kind="hold", order=order, against=present,
                 ways=[dict(at=[cx, (gy0 + gy1) / 2, pz - 5.71], approach=[0, 0, -1]), dict(at=[cx, (gy0 + gy1) / 2, pz - 5.71], approach=[0, 0, -1], tool="ph0")],
                 why="a fingertip under the pinion in its bay's open bottom while the N20's shaft is pressed through its D bore; where the bay is deeper "
                     "than a fingertip (the frame), a driver's tip turns its flat to the shaft (the pinion rests on the tip bearing's boss, the frame upside down)"),
            dict(name="N20 pushed home", part=part, kind="push", order=order, against=present,
                 ways=[dict(at=[cx, ye, pz], approach=[0, -1, 0]), dict(at=[cx, ye - 5.3, pz], approach=[0, 0, -1]), dict(at=[cx, ye - 2.3, pz], approach=[0, 0, -1], tool="ph1")],
                 why="a finger on the can's end pressing the gearbox between its rails and the shaft through the pinion: from behind (the bench turret), from "
                     "below behind the can, or a driver's shaft levered behind it where the pocket is narrower than a finger")]


def frame_fasteners(a=None):
    """the one-body frame's fasteners, from the numbers its setup draws them with (parts/scout_v4_frame/part.py, read only)"""
    import scout_v4_shape as S
    from parts.scout_v4_units_lib import DZ1, REC_BOLTS
    FR = "scout_v4_frame"; R = lambda p: [round(float(v), 3) for v in p]
    bounds = lambda pid: trimesh.load(os.path.join(ROOT, "parts", pid, "part.stl"), force="mesh").bounds
    F = []
    # heat-set inserts first (order 0, the bare frame): the battery mechanism's 4 from below; the boards' posts from below, or from the deck's top
    for k, (x, y) in enumerate(REC_BOLTS):
        F.append(dict(name=f"battery mechanism's M3 insert {k + 1}", part=FR, kind="M3 insert", order=0, against=[FR], at=R((x, y, S.REC_TOP)), approach=[0, 0, -1], len_mm=5.7,
                      why="up from below into the yoke's O10 boss, the bare frame upside down"))
    fb = bounds("scout_v4_fc"); fx, fy = fb[:, 0].mean(), fb[:, 1].mean(); ftop = fb[0][2] + 4.0 + 1.6 + 1.8 + 0.25
    fc = [(fx + dx, fy + dy) for dx in (-12.75, 12.75) for dy in (-12.75, 12.75)]
    rb = bounds("scout_v4_radxa_zero_3w"); rtop = rb[0][2] + 2.86 + 1.6
    rx = [(rb[1][0] - X, rb[1][1] - 1.5 - Y) for X, Y in ((3.55, 3.60), (3.60, 26.45), (61.40, 3.60), (61.40, 26.50))]
    for nm, pts, z, kind in (("FC", fc, ftop, "M3"), ("Radxa", rx, rtop, "M2.5")):
        for k, (x, y) in enumerate(pts):
            F.append(dict(name=f"{nm} post's {kind} insert {k + 1}", part=FR, kind=f"{kind} insert", order=0, against=[FR], len_mm=5.7 if kind == "M3" else 4.0,
                          ways=[dict(at=R((x, y, z)), approach=[0, 0, -1]), dict(at=R((x, y, DZ1)), approach=[0, 0, 1])],
                          why="into the post's foot from below (the bare frame upside down), or from the deck's top where the setup opens the hole there"))
    # the motors: 4 x M2 x 10 each, up through the pad from below
    for i, (mx, my) in enumerate(S.MOTORS):
        for k, (dx, dy) in enumerate([(a_, b_) for a_ in (-6.0, 6.0) for b_ in (-6.0, 6.0)]):
            F.append(dict(name=f"motor {i + 1} screw {k + 1}", part=FR, kind="M2 cap", order=0.5, at=R((mx + dx, my + dy, DZ1 - 8.0 - 2.0)), approach=[0, 0, -1], len_mm=6,
                          why="M2 x 10 up through the pad into the motor's base, the hex key from below"))
    # the boards' screws, from below with the battery mechanism off
    for k, (x, y) in enumerate(fc):
        F.append(dict(name=f"FC screw {k + 1}", part="scout_v4_fc", kind="M3 cap", order=1, at=R((x, y, fb[0][2] - 3.0)), approach=[0, 0, -1], len_mm=5.7,
                      why="M3 up through the FC's grommet into the post's insert, its head under the board"))
    for k, (x, y) in enumerate(rx):
        F.append(dict(name=f"Radxa screw {k + 1}", part="scout_v4_radxa_zero_3w", kind="M2.5 cap", order=4, at=R((x, y, rtop - 1.6 - 2.5)), approach=[0, 0, -1], len_mm=4,
                      why="M2.5 up through the board into the post's insert, its head under the board"))
    F += _probe_holds(None, FR, 6.4)
    for f in F[-2:]:
        f.pop("against")
    cx, cz = S.SPOOL["c"]
    ax = _axle(None, -24.5, S.GEAR["y"][1] + 0.8 + 3.0, 9, FR)
    for f in ax:
        f.pop("against")
    F += ax
    for k, (x, y) in enumerate(REC_BOLTS):
        F.append(dict(name=f"battery mechanism's M3 x 35 bolt {k + 1}", part=FR, kind="M3 cap", order=6.9, ignore=["scout_v4_receiver_bolts"], at=R((x, y, S.REC_TOP - 32.6)),
                      approach=[0, 0, -1], len_mm=5.4, why="up from below through the receiver's boss into the yoke's insert, after the boards and the probe's motor"))
    for i in range(4):
        pb = bounds(f"scout_v4_prop_{i + 1}"); mx, my = S.MOTORS[i]
        F.append(dict(name=f"prop {i + 1} nut", part=f"scout_v4_prop_{i + 1}", kind="M5 nyloc", order=200, at=R((mx, my, pb[1][2])), approach=[0, 0, 1], len_mm=5,
                      ignore=[f"scout_v4_{n}_{i + 1}" for n in ("prop", "motor", "blades")],
                      why="last: the prop's M5 nyloc from above, an 8 mm nut driver (the cage's roof is clear of the discs)"))
    return F


def bench_fasteners(a=None):
    """the probe bench kit's own fasteners (systems/scout_v4_bench.assembly.json "generate") and the head's"""
    import scout_v4_shape as S
    from parts.scout_v4_units_lib import DZ1, TURRET_BOLTS
    BASE, TUR = "scout_v4_probe_bench_base", "scout_v4_probe_bench_turret"
    inhand = [TUR, "scout_v4_probe_pinion", "scout_v4_probe_motor", "scout_v4_probe_roller", "scout_v4_probe_spool", "scout_v4_probe_drum", "scout_v4_probe_feed"]
    F = []
    for k, (x, y) in enumerate(TURRET_BOLTS):
        F.append(dict(name=f"bench base's M3 insert {k + 1}", part=BASE, kind="M3 insert", order=0, against=[BASE], at=[x, y, DZ1], approach=[0, 0, 1], len_mm=5.7,
                      why="down into the post's top, the base alone"))
    F += _probe_holds([TUR, "scout_v4_probe_pinion", "scout_v4_probe_motor"], TUR, 12)
    F += _axle(inhand, -26.0 - 3.0, S.GEAR["y"][1] + 0.8 + 3.0, 32, TUR)
    for k, (x, y) in enumerate(TURRET_BOLTS):
        F.append(dict(name=f"turret bolt M3 x 8 {k + 1}", part=TUR, kind="M3 cap", order=50, at=[x, y, DZ1 + 4.0 + 3.0], approach=[0, 0, 1], len_mm=5.7,
                      why="down through the turret's floor boss into the base's insert, the mechanism in it, the head not on yet: the hex key from above"))
    return dict(fasteners=F + head_fasteners(a), paths=head_paths(a))
