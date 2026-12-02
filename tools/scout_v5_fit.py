"""Scout v5's assembly-check geometry (tools/assembly_check.py, systems/scout_v5.assembly.json "assembly" -> "generate"), from the
layout's and the drawn parts' own numbers (tools/scout_v5_shape.py, parts/scout_v5_lib.py, parts/scout_v5_head_lib.py). The build's order:
   0  the bare chassis: 12 heat-set inserts from above (4 M3 FC posts, 4 M3 keel bosses, 4 M2.5 Radxa posts)
   5  the XT60W-M slid into its pocket from the front (epoxy); 6 the motors down on their pads, 4 x M2 x 10 each up from below
   8  the XR2 and the UBEC taped to the floor; 10 the FC down on its posts, 4 x M3 x 8; 12 the Radxa over the XR2, 4 x M2.5 x 5
  20  the boom bonded into the nose wall and the head frame onto it; 24 the SG90 (horn on) lowered into the saddle, its tab screw
  26  the camera slid into the cradle in hand, its two side screws; 28 the cradle lowered onto the horn at nod 0, the horn's two screws, the idler
  30  the keel up under the floor, 4 x M3 x 8 from below; 32 the flow sensor taped under its land
  40  the lid down, 3 x M2 self-tappers
   9  the light switch taped on the UBEC
  50  the cage: every rod end out of its socket along the rod (each bore open from its floor past its mouth)
  60  the lights: each carrier (its strip stuck in) pushed onto its front member (K4-R0 / K4-R7) from the front; 61 each lead laid on top of
      the member, the rod to the front hub and the hub's rod up to the keel, then under the nose, up in front of the boom block and in through the window beside the boom's socket (drawn
      back out forward)
 100  the head's nod, through everything
 200  the props (2 x M2 each from above, through the roof)
 205  what is done with the whole drone built, every flight: the pack up into the keel from below, through the cage's belly, and strapped,
      its plug pushed into the drone's (a thumb and a finger: one clear way to the plug is enough); 206 the lid off aft under the roof (service)
Taped or glued, no fastener: the XR2, the UBEC, the flow sensor, the light switch (tape lands), the plug (epoxy), the rods, the boom and the light carriers (G/flex), the strips (their own adhesive).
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
    P += [dict(name="xt60 into its pocket from the front", part="scout_v5_xt60", order=5, out=[1, 0, 0], length_mm=24, fit="slide", into=[CH],
               why="the XT60W-M slid back into its pocket from the front, its tabs through the wall's window (the leads soldered on inside afterwards); epoxied"),
          down("scout_v5_xr2", 8, 15, "slide", [CH], "flat on the floor on tape, before the Radxa goes over it"),
          down("scout_v5_ubec", 8, 15, "slide", [CH], "across the floor behind the FC on tape"),
          down("scout_v5_fc", 10, 20, "slide", [CH], "down onto its 4 posts between the side walls"),
          down("scout_v5_radxa", 12, 15, "slide", [CH], "down onto its 4 posts, over the XR2"),
          down(KEEL, 30, 20, "mate", [CH], "the keel up under the floor from below, its top plate on the floor", below=True),
          down("scout_v5_flow", 32, 12, "slide", [KEEL], "the flow sensor up under its tape land between the keel's walls", below=True),
          down(LID, 40, 25, "mate", [CH], "the lid down onto the walls' top, its three ears on the bosses (before the cage's rods)"),
          down("scout_v5_pack", 205, 45, "slide", [KEEL], "every flight, the whole drone built: the pack up into the keel from below between the walls and the end lips, then the strap", below=True),
          dict(name="lid off aft under the roof (service, the cage on)", part=LID, order=206, moves=[{"out": [0, 0, 1], "length_mm": 0.4}, {"out": [-1, 0, 0], "length_mm": 150}], fit="mate",
               into=[CH], why="with the roof over it the lid lifts 0.4 off its screws' bosses and slides out aft, under the roof and over the tail fork"),
          down("scout_v5_led_switch", 9, 8, "close", [CH], "the RC switch taped on the UBEC's top, under the lid")]
    for side, a_, b_ in S.LED_POSTS:
        c_, u_, f_, w_ = S.led_frame(side); cage, body = S.lead_runs(side)
        P += [dict(name=f"light carrier {side} pushed onto its member from the front", part=f"scout_v5_led_carrier_{side}", order=60, out=R(f_), length_mm=9.0, fit="slide", into=["scout_v5_cage_rods"],
                   **{"with": [f"scout_v5_led_strip_{side}"]}, why="the strip already stuck in its channel on the bench; the saddles' slots over the 3.0 rod, a dab of G/flex in each"),
              dict(name=f"light lead {side} laid on its member, the nose node's rod to the front hub and the hub's rod up to the keel", part=f"scout_v5_led_lead_{side}", order=61, out=[0, 0, 1], length_mm=8.0, fit="close", into=["scout_v5_cage_rods"],
                   why="the two-wire lead from the strip's lower end round its member, down it, along the rod to the front hub and up the hub's rod to the keel: laid on top of each rod from above and tied"),
              dict(name=f"light lead {side} under the nose and in through the plug's slot", part=f"scout_v5_led_wire_{side}", order=61, out=[1, 0, 0], length_mm=4.0, fit="close", into=[CH],
                   why="taped under the nose, up in front of the boom block and through the window in the nose beam beside the boom's socket: it draws back out forward")]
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
    for nm, pts, z, kind, L_ in (("FC post's M3", LB.FC_POSTS, LB.FC_POST_Z, "M3 insert", 5.7), ("Radxa post's M2.5", LB.RADXA_POSTS, LB.RADXA_POST_Z, "M2.5 insert", 4.0)):
        for k, (x, y) in enumerate(pts):
            F.append(dict(name=f"{nm} insert {k + 1}", part=CH, kind=kind, order=0, against=[CH], at=R((x, y, z)), approach=[0, 0, 1], len_mm=L_, why="the iron from above into the bare chassis"))
    for k, (x, y) in enumerate(S.KEEL_BOLTS):                                        # blind bores, open under the floor
        F.append(dict(name=f"keel boss's M3 insert {k + 1}", part=CH, kind="M3 insert", order=0, against=[CH], at=R((x, y, 0.0)), approach=[0, 0, -1], len_mm=5.7, why="the iron from below into the bare chassis, turned over on the bench"))
    for i, (mx, my) in enumerate(S.MOTORS):
        for k, (dx, dy) in enumerate([(a_, b_) for a_ in (-6.0, 6.0) for b_ in (-6.0, 6.0)]):
            F.append(dict(name=f"motor {i + 1} screw {k + 1}", part=CH, kind="M2 cap", order=6, at=R((mx + dx, my + dy, -2.0)), approach=[0, 0, -1], len_mm=6,
                          why="M2 x 10 up through the solid pad into the motor's base, the hex key from below"))
            t = np.array([-np.sign(my), np.sign(mx), 0.0]) / np.sqrt(2.0)                # across the arm's diagonal: the hub's rod to the tip node runs under it
            F.append(dict(name=f"motor {i + 1} screw {k + 1}, the cage on (a motor changed after a crash)", part=CH, kind="M2 cap", order=206, len_mm=6,
                          ways=[dict(at=R((mx + dx, my + dy, -2.0)), approach=R(v / np.linalg.norm(v))) for v in ([0, 0, -1.0], t * 0.21 + [0, 0, -1.0], -t * 0.21 + [0, 0, -1.0], t * 0.47 + [0, 0, -1.0], -t * 0.47 + [0, 0, -1.0])],
                          why="the same screw with the whole cage built: the hex key up through the belly, straight, or 12 or 25 deg off beside the hub's rod to the tip node (a ball-end key)"))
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
    for side, a_, b_ in S.LED_POSTS:
        c_, u_, f_, w_ = S.led_frame(side)
        F.append(dict(name=f"light carrier {side} pushed home", part=f"scout_v5_led_carrier_{side}", kind="push", order=60, ignore=[f"scout_v5_led_strip_{side}"],
                      at=R(c_ + f_ * (S.LED["off"] + S.LED["floor"] + S.LED["lip"][1] + 0.1)), approach=R(f_), why="a finger on the channel's lips pushes the saddles onto the rod"))
    px = S.XO + 0.3 + S.XT60["body"]; pt = (px, S.PLUG_Y, S.PLUG_Z)
    dirs = [(1, 0, 0), (0.94, 0, 0.34), (0.87, 0.5, 0), (0.8, 0.45, 0.4), (0.7, 0, -0.7), (0.7, 0.5, -0.5), (0, 0, -1), (0, 0, 1), (0.5, 0.8, 0.3)]
    F.append(dict(name="pack's plug pushed into the drone's (and pulled)", part="scout_v5_xt60", kind="push", order=205, ignore=["scout_v5_xt60"],
                  ways=[dict(at=R(np.array(pt) + np.array([8.0, 0, 0])), approach=R(np.array(d) / np.linalg.norm(d))) for d in dirs],
                  why="every flight, the whole drone built: a finger's way to the pack's XT60W-F 8 ahead of the holder's face (a thumb and a finger grip it top and bottom; one clear way in is the check)"))
    F.append(dict(name="pack held up while the strap closes", part="scout_v5_pack", kind="hold", order=205, at=R((S.PACK_X, 0.0, S.PACK_TOP - S.PACK["H"])), approach=[0, 0, -1],
                  why="a hand under the pack, the strap round it and over the keel's top plate"))
    return F


def sweeps():
    """each prop's disc +-2 mm of z against everything (2 Dec): the disc's own motor, prop and blades ignored"""
    import scout_v5_shape as S
    return [dict(name=f"prop {i + 1} disc, z +-2", body={"cylinder": {"p0": R((mx, my, S.Z_PROP - 2.0)), "p1": R((mx, my, S.Z_PROP + 2.0)), "r": S.PROP_R}},
                 ignore=[f"scout_v5_{n}_{i + 1}" for n in ("prop", "motor", "blades")], why="the swept disc of the 5.1 in prop with 2 mm of z each way, against every part: strips, wires, carriers, the cage's rods, the lid")
            for i, (mx, my) in enumerate(S.MOTORS)]


def loops():
    """the camera's USB lead over the nod (E: O3.0, 24 AWG with its shield): from a clip on the head frame's block to the camera's back"""
    import scout_v5_shape as S
    return [dict(name="camera USB lead, the nod's service loop", d_mm=3.0, length_mm=LEAD_LOOP_MM, a=R(LEAD_CLIP), b_local=R(S.AXIS + np.array([14.0, 0.0, 0.0])),
                 turn={"axis": [0, 1, 0], "at": R(S.AXIS), "deg": [-S.NOD[1], -S.NOD[0]]}, ride=[CR, CAM, HORN], ends=[CR, CAM, HF], ignore=[],
                 blame=[CR, HF], up=[0, 0, 1], why="the lead leaves the camera's back (turns with the cradle) and is clipped to the head frame's block: its bend radius at the shortest chord over the nod must be 3 x its diameter")]


MOTOR_WIRE_D = 1.3                                  # E: the ECO II 2004's 24 AWG silicone wire (EMAX / racedayquads: 120 mm, 24 AWG); Spark: one reading with calipers
MOTOR_LEAD_MM = 120.0                               # M: the lead the motor brings (listing)


def motor_cables():
    """each motor's three wires (a bundle: they run together) from the base's rim over the arm's top to the groove (z LEAD_Z + half a wire: lying on its floor), through the wall
    and over the tub's parts to the FC's corner pad (E: the AIO's 4 ESC pads sit at its corners, board top z 8.1)"""
    import scout_v5_shape as S
    import parts.scout_v5_lib as LB
    out = []
    for k, (mx, my) in enumerate(S.MOTORS):
        a = np.array(S.ARM_ROOT[k]); m = np.array([mx, my]); d = (m - a) / np.linalg.norm(m - a)
        zg = LB.LEAD_Z + MOTOR_WIRE_D / 2; zt = 13.6
        rim = m - d * 12.3; inn = a - d * 8.0; pad = np.array([np.sign(mx) * 15.0, np.sign(my) * 15.0])
        pts = [(rim[0], rim[1], S.PAD_T + 0.7), (a[0], a[1], zg), (inn[0], inn[1], zt)]
        dd = np.linalg.norm(pad - inn)
        if dd > 12.0:                                                                  # an aft lead crosses the Radxa and the UBEC at z 13.6 and comes down only at the FC
            pre = pad + (inn - pad) / dd * 7.0; pts.append((pre[0], pre[1], zt))
        pts.append((pad[0], pad[1], 9.0))
        out.append(dict(name=f"motor {k + 1} lead to the FC's corner pad", d_mm=MOTOR_WIRE_D, route=[R(q) for q in pts], order=62, bundle=f"motor{k + 1}", lead_mm=MOTOR_LEAD_MM, slack_mm=8.0,
                        ends=[f"scout_v5_motor_{k + 1}", "scout_v5_fc", CH], ignore=[CH], bend_k=3.0,
                        why="three 24 AWG wires flat side by side, lying on the groove's floor under the lid, then down to the pad: the route plus 8 to strip and solder within the motor's own 120"))
    return out


PACK_LEAD_MM = None                                 # nobody has read the pack's lead (a 4S 1500's is typically 100 mm of 14 AWG): the check reports the length the route needs


def pack_cable():
    """the pack's lead (14 AWG, O3.1, 3 x O bends) from its front end through the keel's front-wall window, forward under the plug's block, up in front of it and back to the XT60W-F's back, the F pushed
    home on the drone's M (every flight, with the whole drone built)"""
    import scout_v5_shape as S
    x0 = S.PX1 - 0.5; xb = S.XO + 0.3 + 33.0                                      # the lead's root on the pack's front end; the home F's back (the mated pair 33.0 long: M, Amass manual)
    pts = [(x0, 8.0, -13.5), (S.KX1 - 2.0, 8.0, -13.5), (xb + 14.0, 16.0, -13.5), (xb + 14.0, 16.0, S.PLUG_Z), (xb + 3.0, S.PLUG_Y, S.PLUG_Z)]
    return dict(name="pack lead to the XT60W-F at the plug", d_mm=3.1, route=[R(q) for q in pts], order=205, bend_k=3.0, lead_mm=PACK_LEAD_MM, slack_mm=0.0, ends=["scout_v5_pack", "scout_v5_xt60"], ignore=[CH, KEEL],
                why="out of the pack's front end over its lip, through the keel's front-wall window (y 2..14, z -20..-7), forward under the plug's block, up in front of it and back into the F's back")


def cables():
    return motor_cables() + [pack_cable()] + [dict(name="camera USB lead over the lid to the Radxa", d_mm=3.0, route=usb_route(), order=62, ends=[CR, CAM, HF, "scout_v5_radxa"], blame=[LID],
                 why="the lead runs outside the tub (the FC bay has 2.2 over the board and 2.0 beside it: no room for O3): over the lid, round the tail, plugged in from behind")]


def plugs():
    import scout_v5_shape as S
    ux = S.USB_WIN["x"]; cx = (ux[0] + ux[1]) / 2
    return [dict(name="USB-C plug into the FC's port (lid off, cage on)", body={"box": [cx - 6.0, cx + 6.0, -18.0 - 22.0, -18.0, 8.85, 15.35]}, out=[0, -1, 0], len_mm=6.5, ends=["scout_v5_fc"], ignore=[LID],
                 why="E: the FC's USB-C on its -y edge (the maker's page: USB-C on one edge, the battery pads on the next; which side and where along it: Spark's photo), a plug's overmold 12 x 6.5 x 22 centred on the port (board top 10.5 + the receptacle's half), out through the wall's notch, 6.5 of shell and 5 of finger"),
            dict(name="USB-C plug into the Radxa's port (before the lid)", body={"box": [-93.5, -71.5, -18.0, -6.0, 9.6, 16.1]}, out=[-1, 0, 0], len_mm=6.5, ends=["scout_v5_radxa"],
                 why="E: a USB-C plug's 8.4 x 2.6 shell 6.5 into the port on the Radxa's aft edge (port at y -12, E), its overmold 12 x 6.5 x 22 through the aft wall's window, then 5 mm of finger")]


def windows():
    import scout_v5_shape as S
    import parts.scout_v5_lib as LB
    lw = S.LEAD_WIN
    return [dict(name="arm-root groove under the lid (each of the four)", w_mm=5.0, h_mm=round(S.WALL_Z - LB.LEAD_Z, 2),
                 leads=[dict(name="motor lead, wire 1", w=MOTOR_WIRE_D, h=MOTOR_WIRE_D), dict(name="motor lead, wire 2", w=MOTOR_WIRE_D, h=MOTOR_WIRE_D), dict(name="motor lead, wire 3", w=MOTOR_WIRE_D, h=MOTOR_WIRE_D)]),
            dict(name="nose beam window", w_mm=lw["y"][1] - lw["y"][0], h_mm=lw["z"][1] - lw["z"][0],
                 leads=[dict(name="SG90 lead", w=3.6, h=1.2), dict(name="light lead l", w=2.0, h=1.0), dict(name="light lead r", w=2.0, h=1.0)]),
            dict(name="flow lead hole (keel plate and floor)", w_mm=S.FLOW_HOLE["x"][1] - S.FLOW_HOLE["x"][0], h_mm=S.FLOW_HOLE["y"][1] - S.FLOW_HOLE["y"][0], leads=[dict(name="flow lead", w=5.0, h=1.5)]),
            dict(name="aft wall window (the Radxa's ports)", w_mm=54.0, h_mm=30.0, leads=[dict(name="camera USB lead", w=12.0, h=6.5)])]


# the electrical budget (2 Dec, tools/assembly_check.py power()): amps at the battery's 16.8 V, tags M maker, E estimate
MASS_KG, N_MOT = 0.811, 4
I_HOV = 2.6                                         # E per motor at 203 g (811 g / 4): EMAX's 3000 KV table, Gemfan SL5125, 16 V: 1090 g at 30.2 A, power ~ thrust^1.5 -> 30.2 x (203/1090)^1.5 = 2.4, 2.6 with the 5 % for 16.8 V; a lower KV is lower
I_FULL = 33.3                                       # E per motor at full throttle, 3000 KV (the worst KV): 30.2 A at 16 V x (16.8 / 16)^2
AVIONICS_A = 1.0                                    # E at the battery: the UBEC's ~3 A x 5 V / 14.8 V / 0.9 at its mean (Radxa 1.2, camera 0.4, servo 0.2) + the FC 0.15


def power():
    hov = N_MOT * I_HOV + AVIONICS_A; dyn = N_MOT * I_HOV * 1.5 ** 1.5 + AVIONICS_A         # 1.5 x hover thrust (dimensions.md L's dynamic case): power ~ thrust^1.5
    return [dict(name="battery -> XT60W-M -> FC pads: hover", supply_a=35.0, loads=[dict(name="4 motors", a=round(N_MOT * I_HOV, 1), tag="E"), dict(name="UBEC + FC", a=AVIONICS_A, tag="E")],
                 why="the XT60W's 35 A continuous (M: Amass XT60W-F manual, 12 AWG; a reseller says 30) x 0.8; hover 811 g"),
            dict(name="battery -> XT60W-M -> FC pads: 1.5 x hover thrust", supply_a=35.0, derate=1.0, loads=[dict(name="4 motors", a=round(N_MOT * I_HOV * 1.5 ** 1.5, 1), tag="E"), dict(name="UBEC + FC", a=AVIONICS_A, tag="E")],
                 why="the dynamic case for seconds: the connector's full continuous rating"),
            dict(name="battery -> XT60W-M: full throttle (needs a thrust cap or the XT60W's burst rating)", supply_a=None, loads=[dict(name="4 motors", a=round(N_MOT * I_FULL, 0), tag="E"), dict(name="UBEC + FC", a=AVIONICS_A, tag="E")],
                 why="133 A is 89 C of a 1500 mAh pack and 3.8 x the XT60W's 35 A: nobody has read the pack's C rating or a burst rating for the W plug; PX4's thrust limit (MPC_THR_MAX) keeps it under both"),
            dict(name="one ESC channel at full throttle (3000 KV)", supply_a=35.0, derate=1.0, loads=[dict(name="motor", a=I_FULL, tag="E")], why="MicoAir743v2-AIO-35A: 35 A continuous x 4 (M, micoair.com), 'good cooling required'"),
            dict(name="FC 5 V BEC (2 A, M micoair.com)", supply_a=2.0, loads=[dict(name="FC itself", a=0.2, tag="E"), dict(name="XR2 (ESP32-C3 + LR1121)", a=0.12, tag="E"), dict(name="MTF-02P flow", a=0.07, tag="E"),
                                                                 dict(name="2 LED strips (0.6 W each, listing)", a=0.24, tag="E"), dict(name="LED switch", a=0.01, tag="E")],
                 why="the receiver, the flow sensor and the lights: the strips' + and the switch's supply on this one rail, the servo and the Radxa not"),
            dict(name="UBEC 5 V (5 A: the label has not been read)", supply_a=5.0, loads=[dict(name="Radxa Zero 3W, loaded", a=1.5, tag="E"), dict(name="camera on the Radxa's host port (its 0.5 A limit, M radxa)", a=0.5, tag="M"),
                                                                                     dict(name="SG90 at its stall", a=0.65, tag="M")],
                 why="the SG90 at its hard stop is 0.65 A (M datasheet, 4.8 V); Radxa docs ask for a 5 V 2 A source (M)")]


def leads_needed():
    return [dict(lead="motor lead, wire 1", window="arm-root groove under the lid (each of the four)"), dict(lead="motor lead, wire 2", window="arm-root groove under the lid (each of the four)"),
            dict(lead="motor lead, wire 3", window="arm-root groove under the lid (each of the four)"), dict(lead="SG90 lead", window="nose beam window"), dict(lead="light lead l", window="nose beam window"), dict(lead="light lead r", window="nose beam window"),
            dict(lead="camera USB lead", window="aft wall window (the Radxa's ports)"),
            dict(lead="flow lead", window="flow lead hole (keel plate and floor)")]


def rods_rule():
    import scout_v5_shape as S
    L = json.load(open(os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")))["node_loads"]
    K = S.sockets(L); ends = S.rod_ends(K); lst = []
    for nm, (a_, b_) in ends.items():
        i, j = nm.split("-")
        lst.append(dict(name=nm, length_mm=float(np.linalg.norm(b_ - a_)), depth_a=K[(i, nm)]["depth"], depth_b=K[(j, nm)]["depth"]))
    return dict(list=lst, cap_strain_pct=1.5, rod_d_mm=3.0, gate=False, method=None,
                note="E: a 3.0 carbon rod's flexural strain at its 1.83 GPa strength / 120 GPa. Every rod goes between two bonded sockets; the cage is a closed frame, so the last rod of every loop is put in with both nodes fixed. Unproven: a coupon (three nodes, three rods, the shortest rod) decides the method (dry-fit expanded and squeezed home with the resin wet, or one deeper telescoping socket a rod).")


def usb_route():
    """the camera's USB lead (E: Arducam B0FLX58WKZ, listing not opened; a UVC camera's lead, O3.0 with its shield, a straight USB-C plug whose overmold is
    12 x 6.5 x 22) from the clip on the head frame over the lid (z 19, 1.8 over its top) to the tail, down behind the aft wall, a U-turn in plan (R10) and
    forward into the Radxa's port through the aft window; the plug goes in before the lid, the lid has a notch for its overmold"""
    pts = [LEAD_CLIP, (40.0, -10.0, 19.0), (-60.0, -32.0, 19.0), (-80.0, -32.0, 19.0), (-100.0, -32.0, 12.9), (-107.07, -29.07, 12.9), (-110.0, -22.0, 12.9),
           (-107.07, -14.93, 12.9), (-100.0, -12.0, 12.9), (PLUG_EXIT[0], -12.0, 12.9)]
    return [R(p_) for p_ in pts]


PLUG_EXIT = (-93.5, -12.0, 12.9)
LEAD_CLIP = (84.5, 0.0, 15.0)                      # the clip on the head frame's block (E): the USB lead's fixed end
LEAD_LOOP_MM = 55.0


def generate(a):
    return dict(paths=paths(), fasteners=fasteners(), sweeps=sweeps(), loops=loops(), cables=cables(), plugs=plugs(), windows=windows(), leads_needed=leads_needed(), rods=rods_rule(), power=power(), order={"scout_v5_node_*": 50, "scout_v5_prop_*": 200, "scout_v5_blades_*": 200, HF: 20})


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
