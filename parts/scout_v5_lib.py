"""Scout v5 drawn parts (PROTOTYPE, 1 Dec, Spark: "for now let's just go non-topology generated"): what the make.py files share. The layout,
every interface and the cage's loads are tools/scout_v5_shape.py's (S); a part here is that tool's concept envelope with its own details.
  chassis()   the tub, arms and solid motor pads, the fork / mast / boom sockets with their resin ports and pockets, the plug's pocket block,
              the FC's 4 M3 posts and the Radxa's 4 M2.5 posts (each tied to a side wall by a web: no lone posts), 3 outside bosses for the
              lid's M2 self-tappers, the motor leads' notches at the arm roots, the Radxa's ports' window in the aft wall
  lid()       the 2.0 plate with its 3 ears and the vent slots over the FC
  keel()      the tray: top plate on 4 M3, side walls, the pack's lips, the flow sensor's land, the strap's slots, the nose forks' sockets
  foot()      one TPU 95A foot (printed 4 x), a pad glued under a keel corner
  node(k)     a cage node: collars and a hull core, every bore with socket_cuts(pockets=3) and a port_cut (parts/cage_node_lib.py)
  save()      part.stl (drone frame), print/<name>.stl (as laid on the bed), the solid check, preview.png
"""
import json, math, os, subprocess, sys
import numpy as np, trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
for p in (ROOT, os.path.join(ROOT, "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)
import scout_v5_shape as S                                                         # noqa: E402
from topo import fit as FIT                                                        # noqa: E402
from parts.cage_node_lib import socket_cuts, port_cut, PORT_S, PORT_R              # noqa: E402

box, cyl, U, tm, man, along, hull_pts = S.box, S.cyl, S.U, S.tm, S.man, S.along, S.hull_pts
PCTG, TPU = 1.23, 1.21                                                             # g / cm3
FC_POSTS = [(sx * 12.75, sy * 12.75) for sx in (1, -1) for sy in (1, -1)]          # MicoAir743 AIO: 25.5 square, M3
FC_POST_Z = S.FLOOR + 0.5 + 6.4                                                    # under the FC's grommets (parts/fc: its corners' underside)
RADXA_POSTS = [(x, sy * 28.9) for x in (-66.4, -43.55) for sy in (1, -1)]          # the Zero 3W's holes as placed (ports aft), M2.5
RADXA_POST_Z = 6.6 + 2.86                                                          # its PCB's underside
LID_SCREWS = [(-30.0, S.YA + 0.6), (-30.0, -S.YA - 0.6), (S.XO + 1.2, -14.0)]      # 3 x M2 self-tappers down into bosses outside the walls
TAP2 = FIT.bore(2.0, "tap")
ROOT_RIB = 6.0                                                                     # the arm roots' ribs inside the tub: under the FC's corners and the Radxa


def SOCK():
    f = os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")
    return S.sockets(json.load(open(f))["node_loads"])


def _port_dir(k, u, K):
    """the port's direction: square to the bore, away from the node's other members (out between them); a printed socket's: up"""
    if k in S.PRINTED:
        d = np.array([0, 0, 1.0])
    else:
        d = -sum((u2 for nm2, _, u2 in S.members(k)), np.zeros(3))
        if np.linalg.norm(d - (d @ u) * u) < 0.2:
            d = np.cross(u, [0, 0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0, 0])
    d = d - (d @ u) * u
    return d / np.linalg.norm(d)


def socket_details(k, nm, K, build=(0, 0, 1.0)):
    """a bore's cuts past the plain cylinder: the two resin grooves, the lead-in, the crown, three pockets, the O2.5 port"""
    s = K[(k, nm)]; c = S.P(k); d = _port_dir(k, s["u"], K)
    cuts = socket_cuts(c, s["u"], s["s0"], s["depth"], S.BORE_R, build=build, pockets=3, pocket_dir=d)
    cuts.append(port_cut(c, s["u"], s["s0"], d, length=S.BORE_R + s["wall"] + 3.0))
    return cuts


def chassis():
    K = SOCK(); m = S.chassis(K)
    solid, cuts = [], []
    for x, y in FC_POSTS:                                                           # the FC's posts, each run into the floor with a 45 deg foot
        solid += [cyl(x, y, 0.0, FC_POST_Z, 3.6, 32), mf.Manifold.cylinder(3.0, 5.6, 3.6, 32).translate([x, y, S.FLOOR - 0.1])]
        cuts.append(cyl(x, y, -1.0, FC_POST_Z + 1.0, FIT.insert("M3") / 2, 24))
    yi = S.AFT_BAY[2]
    for x, y in RADXA_POSTS:                                                        # the Radxa's posts and their webs to the side walls
        solid += [cyl(x, y, 0.0, RADXA_POST_Z, 3.75, 32), box(x - 1.2, x + 1.2, *sorted((y, np.sign(y) * (yi + 0.1))), 0.0, RADXA_POST_Z)]
        cuts.append(cyl(x, y, RADXA_POST_Z - 5.0, RADXA_POST_Z + 1.0, FIT.insert("M2.5") / 2, 24))
    for x, y in LID_SCREWS:
        solid.append(box(x - 7.0, x + 7.0, y - 2.4, y + 2.4, 0.0, S.WALL_Z) if abs(y) > 20 else box(x - 2.4, x + 2.4, y - 7.0, y + 7.0, 0.0, S.WALL_Z))   # a 14 long thickening of the wall, not a round boss
        cuts.append(cyl(x, y, S.WALL_Z - 9.0, S.WALL_Z + 1.0, TAP2 / 2, 16))
    for s in (1, -1):                                                               # the side walls 3.6 where the arms, the sockets and the lid's bosses load them (the solid check's 3 mm neck rule)
        solid.append(box(S.FC_BAY[0], S.FC_BAY[1], *sorted((s * (S.FC_BAY[2] - 1.2), s * (S.FC_BAY[2] + 0.1))), 0.0, S.WALL_Z))
        solid.append(box(S.XA, S.AFT_BAY[1] + S.WALL, *sorted((s * (S.YA - 0.1), s * (S.YA + 1.2))), 0.0, S.WALL_Z))
    for k, (mx, my) in enumerate(S.MOTORS):                                         # each arm's root run 12 on into the tub along the floor (6 tall), and the motor leads' notch through the wall over it
        a = np.array(S.ARM_ROOT[k]); d = (np.array([mx, my]) - a); d /= np.linalg.norm(d); ang = math.degrees(math.atan2(d[1], d[0]))
        solid.append(box(-12.0, 2.0, -6.0, 6.0, 0.0, ROOT_RIB).rotate([0, 0, ang]).translate([a[0], a[1], 0]))
        cuts.append(box(-6.0, 9.0, -3.5, 3.5, S.ARM["h"] + 0.5, 40.0).rotate([0, 0, ang]).translate([a[0], a[1], 0]))
    cuts.append(box(S.XA - 1.0, S.AFT_BAY[0] + 0.5, -27.0, 27.0, RADXA_POST_Z, 40.0))   # the Radxa's ports' window in the aft wall
    cuts.append(S.poly_z([(-10, -10), (10, -10), (10, 10), (-10, 10)], -1.0, S.FLOOR + 1.0))   # the floor open under the FC's ESC side
    for k in S.PRINTED:
        if S.PRINTED[k] == "scout_v5_chassis":
            (nm, _, _), = S.members(k); cuts += socket_details(k, nm, K)
    bc = (S.BOOM["x0"], 0.0, S.BOOM["z"])                                           # the boom's socket: its grooves, pockets and port too
    cuts += socket_cuts(bc, (1.0, 0, 0), 0.0, S.BOOM["depth"], S.BOOM_BORE, pockets=3, pocket_dir=(0, 0, 1.0)) + [port_cut(bc, (1.0, 0, 0), 0.0, (0, 0, 1.0), length=S.BOOM_BORE + 5.0)]
    cuts.append(box(S.XO - S.WALL - 4.0, S.XO + 0.1, S.PLUG_Y - 6.0, S.PLUG_Y + 6.0, S.PLUG_Z - 2.5, 40.0))   # the plug's tabs and leads through the thickened wall
    out = (m + U(solid)) - U(cuts)
    return out ^ box(-S.BED, S.BED, -S.BED, S.BED, 0.0, 100.0)


def lid():
    z0, z1 = S.WALL_Z, S.WALL_Z + S.LID_T
    ears = [cyl(x, y, z0, z1, 3.4, 32) for x, y in LID_SCREWS]
    cuts = [cyl(x, y, z0 - 1, z1 + 1, FIT.bore(2.0, "screw") / 2, 16) for x, y in LID_SCREWS]
    cuts += [box(x - 1.5, x + 1.5, -12.0, 12.0, z0 - 1, z1 + 1) for x in (-12.0, -4.0, 4.0, 12.0)]   # vents over the FC
    cuts += [box(x - 1.5, x + 1.5, -24.0, 24.0, z0 - 1, z1 + 1) for x in (-62.0, -54.0, -46.0)]      # and over the Radxa
    return (S.lid() + U(ears)) - U(cuts)


def keel():
    K = SOCK(); m = S.keel(K); cuts = []
    for k in S.PRINTED:
        if S.PRINTED[k] == "scout_v5_keel":
            (nm, _, _), = S.members(k); cuts += socket_details(k, nm, K)
    fx = S.PX1 + 3.5                                                               # the flow sensor's window is the open bottom; its lead up through the land
    cuts.append(box(fx + 5.0, fx + 11.0, 9.0, 13.0, -36.0, -32.0))
    return m - U(cuts)


FOOT = (12.0, 6.9)                                                                 # one foot: 12 along x, 6.9 across (the wall and 2 a side)


def foot():
    return box(0, FOOT[0], 0, FOOT[1], 0, S.FOOT_T)


def node(k, build=(0, 0, 1.0)):
    K = SOCK(); m = S.node_body(k, K); cuts = []
    for nm, _, _ in S.members(k):
        cuts += socket_details(k, nm, K, build)
    return m - U(cuts)


def node_report(k):
    K = SOCK()
    return "\n".join(f"  {nm}: axial {s['axial']:.0f} N, side {s['side']:.0f} N, moment {s['moment']:.0f} N mm -> bore 3.2 x {s['depth']:.1f}, wall {s['wall']:.2f}, floor {s['s0']:.1f} from the centre; "
                     f"bond {s['bond']:.2f}, resin bearing {s['bear']:.2f}, collar {s['collar']:.2f}" for (kk, nm), s in K.items() if kk == k)


def save(name, m_print, m_drone, note, grams=None):
    """parts/<name>/part.stl in the drone's frame, print/<name>.stl as laid on the bed, the solid check, preview.png; returns PASS / FAIL"""
    assert m_print.is_watertight and m_print.is_volume, name
    d = os.path.join(ROOT, "parts", name); os.makedirs(d, exist_ok=True)
    m_drone.export(os.path.join(d, "part.stl"))
    os.makedirs(os.path.join(ROOT, "print"), exist_ok=True)
    p = os.path.join(ROOT, "print", f"{name}.stl"); m_print.export(p)
    sc = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "solid_check.py"), p], capture_output=True, text=True)
    ok = "PASS" if sc.returncode == 0 else "FAIL"
    g = grams if grams is not None else m_print.volume / 1000 * PCTG
    print(f"{name}: {m_print.volume / 1000:.2f} cm3, {g:.1f} g, {np.round(m_print.extents, 1).tolist()} mm as printed, solid check {ok}; {note}")
    if ok == "FAIL":
        print(sc.stdout[-1500:], sc.stderr[-600:])
    from topo.build import render
    render(m_print, os.path.join(d, "preview.png"), title=f"{name} (drawn prototype)", info=f"{g:.1f} g | solid check {ok} | as printed")
    return ok


def laid(t, R=None):
    """the print mesh: turned by R (4 x 4) and set on the bed at the origin"""
    p = t.copy()
    if R is not None:
        p.apply_transform(R)
    p.apply_translation(-p.bounds[0]); return p
