"""Scout v5 head frame, PROTOTYPE (1 Dec, drawn): the 29 Nov compact head's saddle (uncommitted head_compact worktree) on the boom's
socket instead of the probe's clip. It carries the SG90 and the cradle's idler at the nose, 41 wide with the cradle on.
Interfaces, assembly order: parts/scout_v5_head_lib.py. Drawn: python parts/scout_v5_head_frame/make.py writes part.stl (the drone's
frame), print/scout_v5_head_frame.stl, preview.png, the horn's page mesh (parts/scout_v5_horn/part.stl), and runs its own checks.
  Saddle: a box round the SG90's body, open at its top and at its shaft's end (+y): 3.2 walls on its two broad sides (2.2 on 29 Nov: the stop lugs on them were necks under the solid check's 3 mm), a 3.5 rear wall
    with the idler's 3.3 bore (the fit table's free) on the axis, a floor 6.8 thick. The SG90 (horn on) is lowered into it along its own
    long side, leaned 10 deg forward at the top; its lower tab goes down into a slot across the floor, which holds that end both ways
    along y; one mounting self-tapper (its bag's, M2 x 8, E) +y through the tab into an O1.6 pilot (the fit table's tap), the driver
    along a channel in the floor's front. The lead leaves through a 4.6 x 3.2 relief in the floor, open behind, under the boom's block.
  Stops: the saddle's front and back walls each run on 2.65 in +y over 8 of their height; the cradle's lug lands flat on the front one
    at nod -23 and on the back one at +48: the SG90's gears are not the end stop.
  Boom: a 6.2 x 15 socket (the fit table's bond, 3.0 wall, an O2.5 port on top, three 0.3 pockets) behind and above the saddle, its
    axis the boom's (y 0, z 6.1), joined to the saddle's back wall by a block under the cradle's sweep: 14 wide at the socket, fanned out
    to the saddle's full 26.3 where it meets it (second stress pass, 1 Dec, tools/scout_v5_stress.py with this part's own layers, along y:
    a 14 wide block met the saddle's back in a square corner each side: a hand's 50 N on the camera 2.15 of 0.7 there, the belly crash
    1.01; fanned: 0.58 and 0.27, +1.8 g. A fan 21 wide still left the corner: 0.92).
  Stays (2 Dec, Spark: "this camera mount does not look stable at all ... make the camera mounted to an actual rod like a node"): four 3.0 carbon rods
    from sockets on this part's back (two on top at y +-9.4, z 8; two low at y +-6, z -14: HT0 / HT1, HU0 / HU1; collars out of the block's aft face) to
    sockets in the keel's front wall (KT0 / KT1 at z -8, KU0 / KU1 at z -17.5, y +-19), 3.2 bores 7.0 deep, the port, the three pockets and the grooves of
    every node socket (parts/scout_v5_lib.py socket_details), sized from tools/scout_v5_head_mount.py's worst end force (the hand's 50 N, 125 N a rod).
    The boom's first mode alone is 81 Hz (sway y), with the stays 516 Hz (roll about the boom; tools/scout_v5_head_mount.py).
  Lead clip (2 Dec): the camera's USB lead (O3, E) is tied to a post on the block's top, x 80.5..88.5, 4 wide each side, 6.2 high over the block, a 3.4 x 1.6 slot
    across it (2.0 under, 2.6 over, 2.3 each side of it): its service loop to the camera's back over the nod has a bend radius of 18 mm at its shortest
    chord (tools/assembly_check.py loops; the lead's keep-out was never drawn in v5).
Hand calc (PCTG 45 MPa in-layer, ~20 across the layers, topo/material.py):
  - 35 g crash of the head beyond the socket (SG90 10 g, camera 45, cradle 10, frame 12 = 77 g): 26 N, its CG 22 ahead of the socket's
    floor and 14 under the boom: 26 x 26 = 690 N mm on the block's least section, 14 x 12 at the saddle's back (Z 336 mm3): 2.1 MPa
    across the layers. Margin 9.
  - the socket: the boom's end moment 26 N x 30 = 780 N mm in 15 of bore: resin bearing 6 M / (D d^2) = 3.5 MPa of 36.3; the collar as a
    tube 12.2 / 7.2: Z 157 mm3: 5.0 MPa of 0.27 x 35.5 in-layer = 9.6. Margin 1.9 at the node rule's own 0.27.
  - a hand on the SG90's top 20 N along y, 28 over the floor: a couple on the lower tab in its slot: 2.0 MPa. Margin 10 across.
  - SG90 stall 0.18 N m about the shaft on the two broad walls: 6.7 MPa in-layer. Margin 6.7.
  - the stops: 400 N mm (35 g on the cradle and camera) at r 7.65: 52 N on a lug's top face: bearing 11.6 MPa in-layer: margin 3.9.
Print: its -y face (the saddle's back) on the bed; tree supports under the block and the socket; the idler's bore and the tab's
pilot stand upright; the repo's print profile (print/profiles: 0.12 layers, 3 walls, 100 % infill, solid as the stress test rates it; the sliced file is what prints, whatever a queue line says) (E ~1.5 h)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "parts"))
import numpy as np, trimesh                                                                     # noqa: E402
from parts.scout_v5_head_lib import (S, V5, box, U, ycyl, to_tm, man, place, in_L, gap, camera_local, horn_local, servo_local, servo_frame, servo_T, lead_local,   # noqa: E402
                                     stop_lugs_local, STOP, YS, YB, Y_W0, SG, SAD, CLR, BORE, TAP2, HOLE_Z, PCTG)
from parts.cage_node_lib import socket_cuts, port_cut                                           # noqa: E402
from parts.scout_v5_lib import SOCK, socket_details                                              # noqa: E402

PILOT = 5.6                                                                                     # the tab pilot's depth (an M2 x 8 through the 2.5 tab)
BLOCK_Y = 7.0


def lead_bodies():
    """the SG90's lead where it leaves the case, seated, in the drone's frame: (p0, p1, r) at each end, for the assembly check's paths"""
    T = servo_T()
    return [(trimesh.transform_points([p0], T)[0].tolist(), trimesh.transform_points([p1], T)[0].tolist(), r) for p0, p1, r in lead_local()]


def saddle_local():
    """the SG90's saddle in the SG90's own frame L (parts/scout_v5_head_lib.py): (solid, cuts)"""
    X, y1, z0, z1 = SAD["x"], SAD["y1"], SAD["z0"], SAD["z1"]; px = SG["x"] + CLR; bz0 = SG["body_z"][0] - CLR
    ty0, ty1 = YS - SG["tab_y"][1], YS - SG["tab_y"][0]
    ly = YB + 4.3
    cuts = [box(-px, px, YB - CLR, y1 + 1.0, bz0, z1 + 1.0),                                    # the body's pocket, open at the top (its way in) and at the shaft's end
            box(-px, px, ty0 - CLR, ty1 + CLR, SG["tab_z"][0] - CLR, z1 + 1.0),                 # the lower tab's slot across the floor
            ycyl(0, HOLE_Z, TAP2 / 2, ty0 - PILOT, ty0 + 0.1),                                  # its screw's O1.6 pilot
            ycyl(0, HOLE_Z, 2.2, ty1 - 0.1, y1 + 1.0), box(-2.2, 2.2, ty1 - 0.1, y1 + 1.0, HOLE_Z, bz0 + 0.1),   # the screw's head and the driver from +y
            box(-X - 30.0, 2.3, ly - 2.3, ly + 2.3, bz0 - 3.2, bz0 + 0.1),                      # the lead's relief in the floor, open behind (through under the block)
            ycyl(0, 0, BORE / 2, Y_W0 - 1.0, YB)]                                               # the idler's journal
    return box(-X, X, Y_W0, y1, z0, z1) + stop_lugs_local(), U(cuts)


def frame():
    sad, scut = saddle_local(); X = SAD["x"]
    B = V5.BOOM; ro = V5.BOOM_BORE + 3.0; c = (B["x1"], 0.0, B["z"]); u = (-1.0, 0, 0)
    sock = V5.along((B["x1"] + 3.0, 0, B["z"]), u, 0.0, 3.0 + B["depth"], ro)
    blk = V5.hull_pts([[B["x1"] + dx, y, z] for dx in (-2.0, 3.0) for y in (-BLOCK_Y, BLOCK_Y) for z in (B["z"] - ro, B["z"] + ro)]
                      + trimesh.transform_points([[x, y, z] for x in (-X - 0.05, -X + 0.5) for y in (Y_W0, SAD["y1"]) for z in (-14.0, 2.0)], servo_T()).tolist())   # the block fans out to the saddle's full width (14 wide all the way until the second stress pass: a square corner each side where it met the saddle's back, 2.1 of 0.7 under a hand's 50 N on the camera)
    cuts = socket_cuts(c, u, 0.0, B["depth"], V5.BOOM_BORE, build=(0, -1.0, 0), pockets=3, pocket_dir=(0, 0, 1.0)) + [port_cut(c, u, 0.0, (0, 0, 1.0), length=ro + 2.0)]
    pocket = in_L(box(-SG["x"] - CLR, SG["x"] + CLR, YB - CLR, 40.0, SG["tab_z"][0] - CLR, 60.0))   # the SG90's lane, down from above: nothing of the block in it
    from parts.scout_v5_head_lib import H, R0
    case = U([place(box(R0 - 0.4, R0 + 19.0, -H - 0.4, H + 0.4, -H - 0.4, H), float(d)) for d in (S.HEAD["range"][0] - STOP["over"] - 1.0, S.HEAD["range"][0] - STOP["over"])])   # the case's back bottom edge on the low stop: the front wall's foot relieved 0.4 round it
    K = SOCK(); stays = [k for k in V5.PRINTED_ALL if V5.PRINTED_ALL[k] == "scout_v5_head_frame"]
    collars = [V5.printed_socket(k, K)[0] for k in stays]                                      # the four stays' sockets (2 Dec): collars out of the block's aft face toward the keel
    for k in stays:
        (nm, _, _), = V5.members(k); cuts += socket_details(k, nm, K)
    lug = box(80.5, 88.5, -4.0, 4.0, 9.0, 18.4) - box(82.8, 86.2, -5.0, 5.0, 14.2, 15.8)            # the USB lead's clip: a post on the block's top with a 3.4 x 1.6 slot across it for a 2.5 zip tie (tools/scout_v5_fit.py LEAD_CLIP)
    return (in_L(sad) + sock + U(collars) + lug + (blk - pocket)) - in_L(scut) - U(cuts) - case


if __name__ == "__main__":
    fr = frame()
    from parts.scout_v5_cradle.make import cradle_local
    cr = cradle_local(); cam = camera_local(leds=False); horn = horn_local(); sv = servo_frame()
    d0, d1 = S.HEAD["range"]; ov = STOP["over"]
    boom = V5.along((V5.BOOM["x0"], 0, V5.BOOM["z"]), (1, 0, 0), 0.0, V5.BOOM["x1"] - V5.BOOM["x0"], V5.BOOM["r"])
    fine = max(gap(place(cr + cam + horn, float(d)), fr + sv + boom) for d in np.arange(d0 - ov, d1 + ov + 0.01, 1.0))
    lo_stop, hi_stop = float(place(cr, d0 - ov).min_gap(fr, 3.0)), float(place(cr, d1 + ov).min_gap(fr, 3.0))
    lo_in, hi_in = float(place(cr, d0).min_gap(fr, 3.0)), float(place(cr, d1).min_gap(fr, 3.0))
    past = min(gap(place(cr, d0 - ov - 1.0), fr), gap(place(cr, d1 + ov + 1.0), fr))
    lean = servo_T()[:3, 2]
    chk = {"the stops land 3 past each end and stand clear inside the nod": 0.0 if (lo_stop < 0.02 and hi_stop < 0.02 and min(lo_in, hi_in) >= 0.2 and past > 0.05) else 1.0,
           "the cradle, camera and horn at every 1 deg of the nod (to the stops; under 0.1 mm3 is the lugs landed) vs the frame, the SG90 and the boom": 0.0 if fine < 0.1 else fine,
           "the SG90 seated vs the frame": gap(sv, fr),
           "the SG90 and its horn lowered 30 along its long side vs the frame": max(gap(in_L(servo_local(), t) + place(horn, 0.0).translate((lean * t).tolist()), fr) for t in np.arange(0.0, 30.1, 1.0)),
           "the cradle (camera in) lowered from 45 above onto the horn at nod 0 vs the frame and the SG90": max(gap(place(cr + cam, 0.0, (0, 0, t)), fr + sv) for t in np.arange(0.0, 45.1, 1.0)),
           "the cradle lowered onto the horn vs the horn": max(gap(place(cr, 0.0, (0, 0, t)), place(horn, 0.0)) for t in np.arange(0.0, 45.1, 1.0)),
           "the camera slid in from 50 ahead vs the cradle": max(gap(cam.translate([t, 0, 0]), cr) for t in np.arange(0.0, 50.1, 1.0))}
    print(f"  stops: {lo_stop:.2f} off the front lug at nod {d0 - ov:.0f}, {hi_stop:.2f} off the back lug at {d1 + ov:.0f} (landed); {lo_in:.2f} / {hi_in:.2f} off at {d0:.0f} / {d1:.0f}; 1 deg past they overlap {past:.2f} mm3")
    ok = all(v < 1e-3 for v in chk.values())
    for k, v in chk.items():
        print(f"  check: {k}: {'clear' if v < 1e-3 else f'OVERLAP {v:.2f} mm3'}")
    tm = to_tm(fr)
    pr = tm.copy(); pr.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); pr.apply_translation(-pr.bounds[0])   # its -y face on the bed
    from parts.scout_v5_lib import save                                                         # noqa: E402
    res = save("scout_v5_head_frame", pr, tm, f"-y face (the saddle's back) down, tree supports under the block and the socket, solid (100 % infill, print profile), ~1.5 h; its checks {'PASS' if ok else 'FAIL'}")
    os.makedirs(os.path.join(ROOT, "parts", "scout_v5_horn"), exist_ok=True)
    to_tm(place(horn, 0.0)).export(os.path.join(ROOT, "parts", "scout_v5_horn", "part.stl"))     # the SG90's horn, a part of its own: it turns with the cradle
    sys.exit(0 if ok and res == "PASS" else 1)
