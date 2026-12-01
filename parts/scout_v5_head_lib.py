"""Scout v5 head: the interfaces the drawn head frame and cradle share. The compact head of 29 Nov (parts/scout_v5_head_lib.py in the
uncommitted head_compact worktree; Spark: "the widest part should just be pretty much the camera itself") carried over as it was drawn:
41.3 wide, the SG90 behind the camera on the tilt axis (direct drive, the horn screwed to the cradle's +y arm, an M3 idler in the -y
arm), its lower tab in a slot across the saddle's floor with one self-tapper, hard stops 3 past each end of the nod. What changes for
v5 (tools/scout_v5_shape.py): the head stands on the 6 x 4 boom out of the chassis' nose wall, not on the probe's blades (the clip is
gone: parts/scout_v5_head_frame/make.py); the nod is -20..+45 deg, parked level; no LED bars, no ribbon: the SG90's lead and the
camera's USB lead run back along the boom (E, taped), so the leads' keep-outs are not drawn.
Frame of reference: the cradle's own (x forward along the lens, y along the tilt axis, z up; the axis at the origin), posed at nod d by
turning it -d about y and moving it to tools/scout_v5_shape.AXIS. The SG90's own frame L (servo_T): its long side along z, leaned LEAN
(10 deg) forward at the top; x across its 12.5, y the shaft.
Assembly (each step's path is checked on the meshes, tools/scout_v5_fit.py):
  1. the horn on the SG90's spline with its own centre screw (on the bench), its arm along the cradle's +z;
  2. the SG90 lowered into the frame's saddle along its own long side, its lower tab down into the floor's slot; one of its mounting
     self-tappers +y through the lower tab into the floor (a PH1 from +y);
  3. the camera slid into the cradle from the front until its back meets the rear lip, its own two side screws through the rails' slots;
  4. the cradle lowered straight down (nod 0), an arm each side of the SG90, the horn entering the +y arm's channel from its open bottom
     edge; two small screws from +y through the arm into the horn;
  5. the M3 x 8 from -y through the -y arm's boss into the saddle's bore (the idler)."""
import math, os, sys
import numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools"))
import scout_v5_shape as V5                                                                      # noqa: E402


class S:                                                                                         # the layout's numbers under the names the 29 Nov lib reads
    CAM = dict(case=(V5.CAM["back"], V5.CAM["back"] + V5.CAM["depth"]), side=2 * V5.CAM["half"], lens=(V5.CAM["back"] + V5.CAM["depth"], V5.CAM["back"] + V5.CAM["depth"] + V5.CAM["lens"][0], V5.CAM["lens"][1]), fit=0.45, wall=V5.CAM["wall"])
    CAM_DEPTH = (12.0, V5.CAM["depth"])
    AXIS = V5.AXIS
    TILT = 0.0
    HEAD = dict(range=V5.NOD, lean=V5.SG["lean"])
    pick = staticmethod(lambda k: {"A": FIT_BORE_FREE}[k])

from topo import fit as FIT                                                                     # noqa: E402
FIT_BORE_FREE = FIT.bore(3.0, "free")
box, U = V5.box, V5.U
_UNUSED = 0                                                                     # noqa: E402

PCTG = 1.23                                       # g/cm3 (topo/material.py)
# the camera and the cradle's rails (tools/scout_v5_shape.CAM, the coupon's C: the case 36 square, 12..18 deep)
H = S.CAM["side"] / 2                             # 18
SI = H + S.CAM["fit"]                             # 18.45: inside the rails (0.45 a side: printed holes come out small)
SO = SI + S.CAM["wall"]                           # 20.65: the cradle's outer faces, all four
R0 = S.CAM["case"][0]                             # 14.0: the case's back on the rear lip, any depth
D0, D1 = S.CAM_DEPTH                              # 12, 18
F1 = R0 + D1                                      # 32: the deepest case's front
RAIL, RING, LIP = 16.0, 3.5, 3.0                  # the side rails' length, the closed ring round the case's back end, the lips' and returns' width
# the arms and the axis
ARM_P, ARM_M = 3.9, 3.0                           # the +y arm (the horn's), the -y arm's plate (its boss on to Y_ARM)
CH, CHW = 1.0, 7.6                                # the horn's channel: 1.0 deep, 7.6 wide (the hub O7 and the arm's root ~6.6, E)
HORN = 4.2                                        # SG90 horn: its arm's outer face to the servo's output face (hub 4.2 over the spline, E)
YS = SO - ARM_P + CH - HORN                       # 13.55: the SG90's output face, its body toward -y
CLR = 0.3                                         # the SG90's cut's clearance
# the SG90 (typical drawing and the DORHEA listing, E), in its own frame L off the axis
SG = dict(x=6.25, body_z=(-16.4, 6.0), body_y=22.8, tab_z=(-21.2, 11.6), tab_y=(6.0, 8.5), holes=27.7, zc=-5.2)
YB = YS - SG["body_y"]                            # -9.25: the SG90's back
WALL = 3.5                                        # the saddle's rear wall, the idler's journal
Y_W0 = YB - CLR - WALL                            # -13.05: the frame's -y face (flat: the bed)
Y_ARM = Y_W0 - 0.5                                # -13.55: the -y arm's boss face
SAD = dict(x=SG["x"] + CLR + 3.2, y1=YS - CLR, z0=-23.5, z1=5.0)   # the saddle's outside in L: 2.2 walls, its floor 2.0 under the tab's slot, its rim 1 under the body's top (r 10.1: inside the tab's sweep)
BORE = S.pick("A")                                # 3.3: the coupon's A1, turns free on an M3
TAP3, TAP2 = FIT.bore(3.0, "tap"), FIT.bore(2.0, "tap")   # 2.6, 1.6: a screw cutting its own thread
HOLE_Z = SG["zc"] - SG["holes"] / 2               # -19.05: the lower tab's hole
LEAN = S.HEAD["lean"]
# the nod's hard stops (29 Nov: a 35 g crash puts 406 N mm on the SG90, 2.3 x its stall; its gears are not the stop): a lug on the +y
# arm's inner face, between the arm and the SG90's output face, lands flat on the top face of a lug on the saddle's front wall OVER past
# the low end of the nod and of one on its back wall OVER past the high end. Both saddle lugs are the walls run on 2.65 in +y (the frame
# prints with +y up), short of the horn's arm
STOP = dict(over=3.0, t1=-3.0, t2=3.5, h=8.0, y1=YS - CLR + 2.65, s=(5.0, 10.5))   # the lugs' top faces (z in L): front t1, back t2; their height; their +y end (15.9); the cradle lug's radial reach
# the leads (29 Nov; all E, tools/scout_v5_fit.py head_paths): the head's ribbon comes up through the clip's cap, flat up the saddle's
# front wall, over the SG90's top and down the saddle's back to a bay behind it, where it is spliced to the SG90's lead and its 470 uF
# capacitor, the camera's USB pigtail and the two LED leads. Those three are gathered flat on the case's back (LEAD_M, turning with the
# cradle) and hop from there to the SG90's top front corner: the service loop. All of it in y LEAD_Y, beside the SG90's upper tab
LEAD_Y = (-8.0, 3.0)
LEAD_M = (R0 - 2.0, R0, -6.0, 6.0)                # the gathered leads on the case's back: x, z in the cradle's frame


def ycyl(x, z, r, y0, y1, n=48):
    import manifold3d as mf
    return mf.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def zcyl(x, y, r, z0, z1, n=32):
    import manifold3d as mf
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def to_tm(m):
    o = m.to_mesh()
    return trimesh.Trimesh(np.asarray(o.vert_properties)[:, :3], np.asarray(o.tri_verts), process=False)


def man(t):
    import manifold3d as mf
    return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))


def pose(d_deg):
    """the cradle's frame at nod d (deg) to the drone's"""
    T = trimesh.transformations.rotation_matrix(-math.radians(d_deg), [0, 1, 0]); T[:3, 3] = S.AXIS
    return T


def place(m, d_deg, shift=(0.0, 0.0, 0.0)):
    T = pose(d_deg); T[:3, 3] += np.asarray(shift, float)
    return m.transform(T[:3, :4])


def servo_T():
    """the SG90's frame L to the drone's: its long side leaned LEAN forward at the top, the shaft on the axis"""
    T = trimesh.transformations.rotation_matrix(math.radians(LEAN), [0, 1, 0]); T[:3, 3] = S.AXIS
    return T


def in_L(m, shift=0.0):
    """a manifold drawn in L, to the drone's frame, `shift` out along the SG90's long side (its way in)"""
    T = servo_T(); T[:3, 3] += shift * T[:3, 2]
    return m.transform(T[:3, :4])


def camera_local(leds=True):
    """the camera in its metal case (the deepest, 18), its lens and the two LED bars on the case's top and bottom fronts"""
    lens = S.CAM["lens"]
    lens_m = man(trimesh.creation.cylinder(radius=lens[2], segment=[(lens[0], 0, 0), (lens[1], 0, 0)], sections=32))
    body = box(R0, F1, -H, H, -H, H) + lens_m
    return body + leds_local() if leds else body


def leds_local(t=0.0):
    """the two LED bars, t off the case's top and bottom"""
    return box(F1 - 8.0, F1, -12.5, 12.5, H + t, H + 1.2 + t) + box(F1 - 8.0, F1, -12.5, 12.5, -H - 1.2 - t, -H - t)


def horn_local():
    """the SG90's horn and its centre screw, in the cradle's frame with the arm along +z (E: hub O7, arm 6.6 wide at the root, 1.5 thick, to r 16)"""
    a = SO - ARM_P + CH                                                                       # 17.75: the arm's outer face, on the channel's floor
    return (ycyl(0, 0, 3.5, YS + 0.25, a) + box(-3.3, 3.3, a - 1.5, a, 0, 16.0)                # the hub on the spline, riding its shoulder 0.25 off the SG90's case (E)
            + ycyl(0, 0, 2.0, a, a + 1.4))                                                    # the centre screw's head proud of the hub, in the arm's slot


def servo_local():
    """the SG90's body and tabs in L, the horn excluded"""
    x, (z0, z1), (t0, t1), (ty0, ty1) = SG["x"], SG["body_z"], SG["tab_z"], SG["tab_y"]
    return box(-x, x, YB, YS, z0, z1) + box(-x, x, YS - ty1, YS - ty0, t0, t1)


def servo_frame():
    """the SG90 in the drone's frame (seated)"""
    return in_L(servo_local())


def lead_local():
    """the SG90's lead where it leaves the case (E: 3 wires O1.2 side by side, 4.3 +- 1.3 from the case's bottom, on either end face):
    a O4 x 2 round off each end, (p0, p1, r) in L, for the assembly check's paths"""
    y = YB + 4.3; (z0, z1) = SG["body_z"]
    return [((0.0, y, z0 - 2.0), (0.0, y, z0), 2.0), ((0.0, y, z1), (0.0, y, z1 + 2.0), 2.0)]


def _dir(deg):
    return np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])


def stop_local():
    """the cradle's stop lug in the cradle's frame: a wedge whose two flanks lie flat on the saddle lugs' top faces at the two ends
    (flank 1 at nod range[0] - over on the front wall's, flank 2 at range[1] + over on the back wall's), from the +y arm in to 0.3 off
    the SG90's output face"""
    d0, d1 = S.HEAD["range"]; s0, s1 = STOP["s"]
    a1 = 90.0 - LEAN - (d0 - STOP["over"]); a2 = 90.0 - LEAN - (d1 + STOP["over"])           # the SG90's long side in the cradle's frame at the two stops
    pts = [STOP["t1"] * _dir(a1) + s * _dir(a1 - 90.0) for s in (s0, s1)] + [STOP["t2"] * _dir(a2) + s * _dir(a2 + 90.0) for s in (s0, s1)]
    return man(trimesh.convex.convex_hull(np.array([[x, y, z] for (x, z) in pts for y in (YS + CLR, SO - ARM_P + 0.05)])))


def stop_lugs_local():
    """the saddle's two stop lugs in L: its front and back walls run on in +y"""
    xi, xo = SG["x"] + CLR, SAD["x"]
    return (box(xi, xo, SAD["y1"] - 0.05, STOP["y1"], STOP["t1"] - STOP["h"], STOP["t1"])
            + box(-xo, -xi, SAD["y1"] - 0.05, STOP["y1"], STOP["t2"] - STOP["h"], STOP["t2"]))


def harness_local():
    """the fixed leads' keep-out in L (E): the ribbon flat up the saddle's front (1.2), the bundle over the SG90's top (2.0) and down the
    saddle's back (2.75), and the bay behind the saddle for the splice, the SG90's lead and the 470 uF capacitor (7.5 x 24 x 17)"""
    X = SAD["x"]; y0, y1 = LEAD_Y; zt = SG["body_z"][1]
    return (box(X, X + 1.2, y0, y1, -19.0, SAD["z1"] + 1.2) + box(SG["x"] + CLR, X + 1.2, y0, y1, SAD["z1"], SAD["z1"] + 1.2)   # up the front wall and over its rim
            + box(-X, SG["x"], y0, y1, zt, zt + 2.0)
            + box(-X - 2.75, -X, y0, y1, -6.0, zt + 2.0) + box(-X - 7.5, -X, -12.0, 12.0, -23.0, -6.0))


def pigtail_local():
    """the camera's USB pigtail and the two LED leads gathered flat on the case's back, in the cradle's frame (E)"""
    return box(LEAD_M[0], LEAD_M[1], LEAD_Y[0], LEAD_Y[1], LEAD_M[2], LEAD_M[3])


def loop_span(step=1.0):
    """the service loop: the distance from the middle of the gathered leads' back face on the case to the SG90's top front corner (where
    the fixed bundle starts; r 8.7 at 34 deg, the middle of the nod) over the nod: (least, most), each with its nod"""
    T = servo_T(); f = trimesh.transform_points([[SG["x"], 0.0, SG["body_z"][1] + 1.0]], T)[0]
    out = []
    for d in np.arange(S.HEAD["range"][0], S.HEAD["range"][1] + 0.01, step):
        m = trimesh.transform_points([[LEAD_M[0], 0.0, 0.0]], pose(float(d)))[0]
        out.append((float(np.linalg.norm(m - f)), float(d)))
    return min(out), max(out)


def gap(a, b):
    """the overlap volume (mm3) of two manifolds: 0 when they clear"""
    return float((a ^ b).volume())


def sweep_hull(local_tm, d0, d1, step=2.5, grow=0.5):
    """the union of the convex hulls of a local mesh's bodies posed over the nod d0..d1, each grown by `grow` along the axes (a check volume)"""
    off = np.array([[grow, 0, 0], [-grow, 0, 0], [0, grow, 0], [0, -grow, 0], [0, 0, grow], [0, 0, -grow]])
    out = None
    for piece in (local_tm if isinstance(local_tm, (list, tuple)) else [local_tm]):
        vv = (piece.vertices[:, None, :] + off[None]).reshape(-1, 3)
        for d in np.arange(d0, d1 + 1e-6, step):
            h = man(trimesh.convex.convex_hull(trimesh.transform_points(vv, pose(d))))
            out = h if out is None else out + h
    return out


def _make(name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name + "_make", os.path.join(HERE, name, "make.py"))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


def nod_check(step=2.0):
    """the cradle, camera, LED bars and horn at every `step` deg of the nod against the head frame and the SG90: (the least gap mm,
    the nods that touch). tools/scout_v5_shape.py's head tilt sweep"""
    fixed = _make("scout_v5_head_frame").frame() + servo_frame()
    fixed = fixed + in_L(harness_local())
    moving = _make("scout_v5_cradle").cradle_local() + camera_local() + horn_local() + pigtail_local()
    worst, hit = 1e9, []
    for d in np.arange(S.HEAD["range"][0], S.HEAD["range"][1] + 0.1, step):
        m = place(moving, float(d))
        if gap(m, fixed) > 1e-3:
            hit.append(int(d))
        worst = min(worst, float(m.min_gap(fixed, 5.0)))
    return round(worst, 2), hit


def shape_parts(split=False):
    """tools/scout_v5_shape.head_parts: the head parked, from the drawn parts themselves (29 Nov: the shape tool drew its own boxes)"""
    tilt = float(np.degrees(S.TILT))
    fr = to_tm(_make("scout_v5_head_frame").frame()); sv = to_tm(servo_frame())
    cr = to_tm(place(_make("scout_v5_cradle").cradle_local(), tilt)); cam = to_tm(place(camera_local(leds=False), tilt)); led = to_tm(place(leds_local(), tilt))
    if split:
        return dict(head_frame=fr, probe_servo=sv, cradle=cr, probe_tilt=cam, probe_leds=led,
                    probe_harness=to_tm(in_L(harness_local())), probe_pigtail=to_tm(place(pigtail_local(), tilt)))
    return trimesh.util.concatenate([fr, sv]), trimesh.util.concatenate([cr, cam, to_tm(place(horn_local(), tilt))]), led
