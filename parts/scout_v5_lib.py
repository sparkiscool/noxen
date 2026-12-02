"""Scout v5 drawn parts (PROTOTYPE, 1 Dec, Spark: "for now let's just go non-topology generated"): what the make.py files share. The layout,
every interface and the cage's loads are tools/scout_v5_shape.py's (S); a part here is that tool's concept envelope with its own details.
  chassis()   the tub, arms and solid motor pads, the fork and boom sockets with their resin ports and pockets, the plug's pocket block,
              the FC's 4 M3 posts and the Radxa's 4 M2.5 posts (each tied to a side wall by a web: no lone posts), 3 outside bosses for the
              lid's M2 self-tappers, the motor leads' notches at the arm roots, the Radxa's ports' window in the aft wall
  lid()       the 2.0 plate with its 3 ears and the vent slots over the FC
  keel()      the tray: top plate on 4 M3, side walls, the pack's lips, the flow sensor's land, the strap's gap, the nose forks' and the belly spokes' sockets
  node(k)     a cage node: a plain hub (a ball, or a puck on a flat node) and a straight round collar a socket, every bore with
              socket_cuts(pockets=3) and a port_cut (parts/cage_node_lib.py); a belly node K0..K3 (the landing gear) on its flat sole pad
  led_carrier()  a light strip's carrier, in its own frame (printed on its side)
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
from parts.cage_node_lib import socket_cuts, port_cut, seg_dist, PORT_S, PORT_R             # noqa: E402

box, cyl, U, tm, man, along, hull_pts = S.box, S.cyl, S.U, S.tm, S.man, S.along, S.hull_pts
PCTG, TPU = 1.23, 1.21                                                             # g / cm3
FC_POSTS = [(sx * 12.75, sy * 12.75) for sx in (1, -1) for sy in (1, -1)]          # MicoAir743 AIO: 25.5 square, M3
FC_POST_Z = S.FLOOR + 0.5 + 6.4                                                    # under the FC's grommets (parts/fc: its corners' underside)
RADXA_POSTS = [(x, sy * 28.9) for x in (-66.4, -43.55) for sy in (1, -1)]          # the Zero 3W's holes as placed (ports aft), M2.5
RADXA_POST_Z = 6.6 + 2.86                                                          # its PCB's underside
LID_SCREWS = [(-30.0, S.YA + 0.6), (-30.0, -S.YA - 0.6), (S.XO + 1.2, -14.0)]      # 3 x M2 self-tappers down into bosses outside the walls
TAP2 = FIT.bore(2.0, "tap")
SILL = 5.5                                                                         # the window sill's flange, out from the aft wall
ROOT_R = 12.0                                                                      # the plan radius every corner between an arm and the tub's walls is rounded to, the arm's full depth
LEAD_Z = S.WALL_Z - 1.6                                                            # the motor leads' groove's floor: 1.6 under the lid for three O1.3 wires side by side (E) with 0.3 to spare (1.0 until the electronics check, 2 Dec)
RIB_Z = 7.6                                                                        # the aft keel bosses' lands under the Radxa (its board's underside at 9.46; 6.2 until the second stress pass: depth is what the keel's pull on a bolt needs there)
ROOT_RIB = 6.0                                                                     # the arm roots' ribs inside the tub: under the FC's corners and the Radxa


def SOCK():
    f = os.path.join(ROOT, "systems", "scout_v5.cage_loads.json")
    return S.sockets(json.load(open(f))["node_loads"])


PORT_REACH, PORT_WALL = 12.0, 2.0                                                 # the tip's way to a port: clear this far out from the collar; a port's channel this far from any other bore


def _port_dir(k, u, K, nm=None):
    """the port's direction, square to the bore. A printed socket's: up. A node's: as near as the room allows to away from the node's other
    members (out between them; up on a node with a puck for its hub), with its channel PORT_WALL from every other bore and the
    tip's way to it clear of the other collars and the sole for PORT_REACH and out of the hub within the cut's length (until the plain nodes the direction was taken blind:
    on RF, RB, RS0, RS1, K0 and K3 a port ran into the next socket's bore). No such direction: the make fails."""
    u = np.asarray(u, float)
    if k in S.PRINTED_ALL:
        d = np.array([0, 0, 1.0]) - u[2] * u
        return d / np.linalg.norm(d)
    c = S.P(k); H = S.node_hub(k, K); ms = S.members(k); s = K[(k, nm)]; ro = S.BORE_R + s["wall"]
    pref = np.array([0, 0, 1.0]) if H["kind"] == "disc" else -sum((u2 for _, _, u2 in ms), np.zeros(3))
    e1 = pref - (pref @ u) * u
    if np.linalg.norm(e1) < 0.2:
        e1 = np.cross(u, [0, 0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0, 0]) - u[0] * u
    e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1); p0 = c + u * (s["s0"] + PORT_S)
    oth = [(c, u2, K[(k, n2)]) for n2, _, u2 in ms if n2 != nm]

    def free(d):
        for c2, u2, s2 in oth:                                                      # the channel off the other bores; the tip's way off the other collars
            if seg_dist(p0, p0 + d * (ro + 3.0), c2 + u2 * s2["s0"], c2 + u2 * (s2["s0"] + s2["depth"] + 1.0)) < PORT_R + S.BORE_R + 0.3 + PORT_WALL:
                return False
            if seg_dist(p0 + d * (ro + 0.3), p0 + d * (ro + PORT_REACH), c2, c2 + u2 * (s2["s0"] + s2["depth"])) < PORT_R + S.BORE_R + s2["wall"]:
                return False
        for t in np.arange(0.0, ro + PORT_REACH, 0.25):                             # through the hub if it must (the cut is that long), never into the sole pad
            q = p0 + d * t - c
            if t > ro + 2.7 and ((np.linalg.norm(q) < H["R"] + PORT_R) if H["kind"] == "ball" else (math.hypot(q[0], q[1]) < H["R"] + PORT_R and abs(q[2]) < H["ro"] + PORT_R)):
                return False
            if t > ro + 0.3 and k in S.BELLY and (q[2] < -S.SOLE[1] + PORT_R or (math.hypot(q[0], q[1]) < S.SOLE[0] + PORT_R and q[2] < -S.SOLE[1] + S.SOLE_T + PORT_R)):
                return False
        return True
    for a in sorted(np.radians(np.arange(0, 360, 5)), key=lambda a: -math.cos(a)):  # nearest the preferred direction first
        d = math.cos(a) * e1 + math.sin(a) * e2
        if free(d):
            return d
    raise ValueError(f"node {k}, socket {nm}: no direction for its resin port clears the other bores by {PORT_WALL} and reaches the open air")


def socket_details(k, nm, K, build=(0, 0, 1.0)):
    """a bore's cuts past the plain cylinder: the two resin grooves, the lead-in, the crown, three pockets, the O2.5 port"""
    s = K[(k, nm)]; c = S.P(k); d = _port_dir(k, s["u"], K, nm)
    cuts = socket_cuts(c, s["u"], s["s0"], s["depth"], S.BORE_R, build=build, pockets=3, pocket_dir=d)
    cuts.append(port_cut(c, s["u"], s["s0"], d, length=S.BORE_R + s["wall"] + 3.0))
    return cuts


def root_fillets():
    """every re-entrant corner between an arm and the tub's walls, in plan, filled to a ROOT_R radius over the arm's full depth there (the
    outline rolled by a ROOT_R disc): no sharp corner at a root"""
    arms = []
    for k in range(4):
        a, d, n, L = S.arm_frame(k); s2 = L - S.ARM["seat"]
        sf = S.ARM["flare"][0 if S.MOTORS[k][0] > 0 else 1][1]; e = [(-1.0, S.arm_w(k, -1.0) / 2), (sf, S.arm_w(k, sf) / 2), (s2, S.arm_w(k, s2) / 2)]
        q = np.array([a + d * s_ + n * w_ for s_, w_ in e] + [a + d * s_ - n * w_ for s_, w_ in e[::-1]])
        ar = 0.5 * float(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1]))
        arms.append(mf.CrossSection([q if ar > 0 else q[::-1]]))
    cs = mf.CrossSection([np.asarray(S.tub_outline(S.WALL), float)])
    pw = FIT.across(S.XT60["W"], "slide")
    for c in arms + [mf.CrossSection.square([S.PLUG_ROOF, pw + 4.0]).translate([S.XO, S.PLUG_Y - pw / 2 - 2.0]), mf.CrossSection([np.array([(S.XO, -S.YO), (42.5, -28.0), (S.XO + 11.0, -12.0), (S.XO + 11.0, -4.0), (S.XO + 9.0, -2.0), (S.XO + 9.0, 6.6), (S.XO, 6.6)])])]:   # and the plug's block and the nose beam
        cs = cs + c
    fill = cs.offset(ROOT_R, mf.JoinType.Round, 2.0, 48).offset(-ROOT_R, mf.JoinType.Round, 2.0, 48) - cs.offset(-0.05, mf.JoinType.Miter)
    out = []
    for k in range(4):
        a, d, n, L = S.arm_frame(k)
        near = mf.CrossSection.circle(34.0, 48).translate([float(a[0]), float(a[1])])
        roof = hull_pts(S.arm_section(k, -14.0, 80.0, S.arm_h(k, 0.0)) + S.arm_section(k, L - S.ARM["mid_r"], 80.0))
        out.append(mf.Manifold.extrude(fill ^ near, S.WALL_Z) ^ roof)
    return U(out)


ARM_WALL, ARM_CAV_S, ARM_CAV_R, VENT_R = 3.6, 26.0, 21.0, 1.5                    # the front arms' closed cavity: walls 3.6 all round (the slab's own octagon offset in), from 26 out from the root to 21 from the motor's axis, a O3.0 vent up from the bed face at its pad end (a closed void fails the solid check)


def arm_cavity(k):
    """the hollow of a front arm: the arm's section (its chamfers too) offset in by ARM_WALL, lofted along the arm in convex pieces. The voxel FE (tools/scout_v5_stress.py,
    2 Dec) reads the arms 0.48 of 0.5 with it (0.47 solid), 3.3 g lighter; walls 3.3 read 0.49-0.51, 3.0 0.50, 2.6 0.53; a cavity open at the top, a T, an I and a U fail (1.3, 1.3, 0.65, 2.8), a box with square corners 0.59"""
    a, d, n, L = S.arm_frame(k); s1 = L - ARM_CAV_R; out = []
    def inner(s):
        q = a + d * s; sec = S.arm_section(k, s, S.arm_w(k, s))
        pc = np.array([[(np.array(p_[:2]) - q) @ n, p_[2]] for p_ in sec])
        pol = mf.CrossSection([pc]).offset(-ARM_WALL, mf.JoinType.Miter, 2.0, 8).to_polygons()[0]
        return [list(a + d * s + n * float(x)) + [float(z)] for x, z in pol]
    ss = np.linspace(ARM_CAV_S, s1, 8)
    for sa, sb in zip(ss[:-1], ss[1:]):                                              # each piece runs 0.3 into the next (pieces that only share a face leave slivers in the union)
        out.append(hull_pts(inner(sa) + inner(min(sb + 0.3, s1))))
    c = a + d * (s1 - 3.0)
    out.append(cyl(float(c[0]), float(c[1]), -1.0, ARM_WALL + 2.0, VENT_R, 16))
    return U(out)


def chassis():
    K = SOCK(); m = S.chassis(K)
    solid, cuts = [], []
    for x, y in FC_POSTS:                                                           # the FC's posts, each run into the floor with a 45 deg foot
        solid += [cyl(x, y, 0.0, FC_POST_Z, 3.6, 32), mf.Manifold.cylinder(3.0, 5.6, 3.6, 32).translate([x, y, S.FLOOR - 0.1])]
        cuts.append(cyl(x, y, -1.0, FC_POST_Z + 1.0, FIT.insert("M3") / 2, 24))
        solid.append(box(x - 5.0, x + 5.0, *sorted((y, np.sign(y) * (S.FC_BAY[2] + 0.1))), 0.0, 3.0))                               # and tied to its side wall by a web (the floor's neck between the post's foot and the wall: 1.3 of 0.5)
    yi = S.AFT_BAY[2]
    for x, y in RADXA_POSTS:                                                        # the Radxa's posts and their webs to the side walls
        solid += ([mf.Manifold.cylinder(1.8, 5.5, 3.75, 32).translate([x, y, RIB_Z - 0.1])] if (x > -50.0 and y < 0) else []) + [cyl(x, y, 0.0, RADXA_POST_Z, 3.75, 32), box(x - 1.2, x + 1.2, *sorted((y, np.sign(y) * (yi + 0.1))), 0.0, RADXA_POST_Z)]
        cuts.append(cyl(x, y, RADXA_POST_Z - 5.0, RADXA_POST_Z + 1.0, FIT.insert("M2.5") / 2, 24))
    for x, y in LID_SCREWS:
        solid.append(box(x - 5.0, x + 5.0, y - 2.4, y + 2.4, 0.0, S.WALL_Z) if abs(y) > 20 else box(x - 2.4, x + 2.4, y - 5.0, y + 5.0, 0.0, S.WALL_Z))   # a 14 long thickening of the wall, not a round boss
        cuts.append(cyl(x, y, S.WALL_Z - 9.0, S.WALL_Z + 1.0, TAP2 / 2, 16))
    for s in (1, -1):                                                               # the side walls 3.6 where the arms, the sockets and the lid's bosses load them (the solid check's 3 mm neck rule)
        solid.append(box(S.FC_BAY[0], S.FC_BAY[1], *sorted((s * (S.FC_BAY[2] - 1.2), s * (S.FC_BAY[2] + 0.1))), 0.0, S.WALL_Z))
        solid.append(box(S.XA, S.AFT_BAY[1] + S.WALL, *sorted((s * (S.YA - 0.1), s * (S.YA + 1.2))), 0.0, S.WALL_Z))
    for s in (1, -1):                                                               # the FC bay's side walls as I-beams between the front arms' roots and the T: a flange along the top (its underside 45 deg) and one along the foot, outside
        x0, x1, y0 = S.AFT_BAY[1] + S.WALL, S.XO, S.YO - 0.1
        solid.append(hull_pts([[x, s * y, z] for x in (x0, x1) for y, z in ((y0, S.WALL_Z - 5.4), (y0, S.WALL_Z), (y0 + 2.2, S.WALL_Z), (y0 + 2.2, S.WALL_Z - 3.2))]))
        solid.append(hull_pts([[x, s * y, z] for x in (x0, x1) for y, z in ((y0, 0.0), (y0 + 3.6, 0.0), (y0 + 3.6, 1.5), (y0, 5.1))]))
    for k, (mx, my) in enumerate(S.MOTORS):                                         # each arm's root run 12 on into the tub along the floor (6 tall), and the motor leads' notch through the wall over it
        a = np.array(S.ARM_ROOT[k]); d = (np.array([mx, my]) - a); d /= np.linalg.norm(d); ang = math.degrees(math.atan2(d[1], d[0]))
        put = lambda m_: m_.rotate([0, 0, ang]).translate([a[0], a[1], 0])
        solid.append(put(box(-12.0, 2.0, -6.0, 6.0, 0.0, ROOT_RIB)) if mx > 0 else put(hull_pts([[x, y, z] for y in (-6.0, 6.0) for x, z in ((2.0, 0.0), (2.0, RIB_Z), (-2.0, RIB_Z), (-13.0, S.FLOOR), (-13.0, 0.0))])) - (box(-73.0, -47.1, 0.0, 40.0, 6.2, 40.0) if my > 0 else mf.Manifold()))   # an aft arm's: a wedge down to the floor (no step at its end), the left one 6.2 under the Radxa's card slot
        cuts.append(put(box(-6.0, 40.0, -2.5, 2.5, LEAD_Z, 40.0)))                  # the motor leads' groove: along the arm's top through the wall, running out where the top has come down to it (nothing across the arm)
    solid.append(root_fillets())
    for s in (1, -1):
        (bx, by) = S.KEEL_BOLTS[2]; px = RADXA_POSTS[2][0]; ar = np.array(S.ARM_ROOT[1]); d = np.array(S.MOTORS[1]) - ar; d /= np.linalg.norm(d); e = ar - d * 11.0   # the aft arm root rib's inner end
        ring = lambda r: [(bx + r * math.cos(t), by + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 32, endpoint=False)]
        yw = S.AFT_BAY[2] + 0.1; xr2 = box(-72.0, -57.5, -17.7, 17.7, S.FLOOR, 40.0); ubec = box(-39.2, 0.0, -40.0, 40.0, -1.0, 40.0)   # the UBEC's edge
        sdc = hull_pts([[x, y, 6.2] for x in (-73.0, -47.1) for y in (20.5, 40.0)] + [[x, y, 9.4] for x in (-73.0, -43.9) for y in (11.0, 40.0)])   # the Radxa's card slot under its +y end, down to 6.6: the left land 6.2 under it, ramped down to it from the boss (1 in 3), its sides sloped
        zt = lambda x: RIB_Z + 0.9 * min(1.0, max(0.0, (px + 4.0 - x) / 20.0))   # the land's top: 7.6 under the Radxa's header row, rising 0.9 to the west (the board's underside is at 9.46)
        # each aft keel boss's land (under the Radxa, round its post): the bolt's pull (40 N, one motor's thrust) crosses 18 of floor to the side
        # wall and to the arm's root in it. Full depth at the boss and along the wall, its free edges sloped down to the floor (no step for the
        # floor's strain to climb), clear of the XR2. Two 6.2 ribs until the second pass: 1.7 of 0.5 along their tops.
        solid.append(hull_pts([[x, s * y, 0.0] for x, y in ring(13.0) + [(-68.0, yw), (px + 6.0, yw)]] + [[x, s * y, zt(x)] for x, y in [(bx + 1.5 + 7.0 * math.cos(t), by + 7.0 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 32, endpoint=False)] + [(-64.5, yw), (px + 4.0, yw)]]) - xr2 - ubec - (sdc if s > 0 else mf.Manifold()))
        if s > 0:                                                                   # the left land is only 6.2 deep under the Radxa's card slot: a deep rib (8.6, under the board's 9.46) beside the slot, from the boss to the Radxa's post and the wall
            cir = lambda cx, cy, r: [(cx + r * math.cos(t), cy + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)]
            solid.append(hull_pts([[x, y, 0.0] for x, y in cir(bx, by, 9.0) + cir(px, 28.9, 6.0) + [(-47.0, yw), (px + 4.3, yw)]]
                                  + [[x, y, 8.6] for x, y in cir(bx + 1.0, by, 5.5) + cir(px, 28.9, 4.2) + [(-47.0, yw), (px + 4.3, yw)]]) - ubec - box(-62.9, -47.1, 25.2, 40.0, 6.2, 40.0))
        (fx, fy) = S.KEEL_BOLTS[0]
        solid.append(box(-58.0, -22.0, *sorted((s * (S.YA + 1.1), s * (S.YA + 2.4))), 0.0, S.WALL_Z))                      # the aft side walls 4.8 between the arm's root and the T (the beam between them)
        solid.append(box(fx - 1.8, fx + 1.8, *sorted((s * fy, s * (S.FC_BAY[2] + 0.1))), 0.0, 4.0))
        solid.append(hull_pts([[x, s * y, z] for (x, y) in ((S.AFT_BAY[1] + S.WALL - 0.1, S.YO - 0.1), (S.AFT_BAY[1] + S.WALL - 0.1, S.YO + 13.0), (S.AFT_BAY[1] + S.WALL + 13.0, S.YO - 0.1)) for z in (0.0, S.WALL_Z)]))   # the T's inside corners filleted, full height
        solid.append(box(S.XA - 1.2, S.XA + 0.1, *sorted((s * 27.0, s * (S.YA + 1.2))), 0.0, S.WALL_Z))                       # the aft wall 3.6 from the Radxa's window out to each corner, where the aft arms root
    solid.append(hull_pts([[x, y, z] for x, y in ((S.XO - 0.1, -S.YO), (42.5, -28.0), (S.XO + 11.0, -12.0), (S.XO + 11.0, -4.0), (S.XO + 9.0, -2.0), (S.XO - 0.1, -2.0)) for z in (0.0, S.WALL_Z)]))                                                          # and a block outside it on the -y side: with the boom's and the plug's blocks one beam across the nose
    solid.append(box(S.FC_BAY[0], 19.0, -S.FC_BAY[2], S.FC_BAY[2], 0.0, 2.5))                                                      # the FC bay's floor 2.5 (all there is under the FC): the tub's bottom fibre through its neck, round the opening
    solid.append(box(S.FC_BAY[1] - 1.6, S.FC_BAY[1] + 0.1, -11.0, S.FC_BAY[2] - 1.2, 0.0, S.WALL_Z))                              # the nose wall 4.0 behind the plug's pocket and the boom's socket (the pocket's back wall with the tabs' holes in it: 0.70 of 0.7 under a hand's 50 N at 2.4)
    solid.append(box(18.5, S.FC_BAY[1] + 0.1, -11.0, 11.0, 0.0, S.KEEL_BORE + 2.0))                                                    # the two front keel bosses in one block, their own height (the 5 high strip between two bolts that pull opposite ways: 1.5 of 0.5)
    solid.append(box(19.0, S.FC_BAY[1] + 0.1, -S.FC_BAY[2], S.FC_BAY[2], 0.0, 5.0))                                               # and the floor 4.0 along it (an L with the wall), in front of the FC
    solid.append(box(S.XO - 0.1, S.XO + 9.0, -9.0, 6.6, 0.0, S.WALL_Z) - S.along((S.XO, 0, S.BOOM["z"]), (1, 0, 0), -5.0, 60.0, S.BOOM_BORE))         # the boom's socket on a block down to the floor's level, joined to the plug's block
    (bx, by) = S.KEEL_BOLTS[2]; rg = lambda r, s_: [(bx + r * math.cos(t), s_ * by + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 32, endpoint=False)]
    solid.append(hull_pts([[x, y, 0.0] for x, y in rg(13.0, 1) + rg(13.0, -1)] + [[x, y, RIB_Z] for x, y in rg(8.0, 1) + rg(8.0, -1)]) - box(-72.0, -57.5, -17.7, 17.7, S.FLOOR, 40.0) - box(-39.2, 0.0, -40.0, 40.0, -1.0, 40.0))   # the two aft bosses' lands joined across the floor (the two bolts pull opposite ways), sloped the same way
    for s_ in (1, -1):                                                              # the tub's two inside corners at the front arms' roots: a gusset across each, full height, as far as the FC's corner lets it (a square corner with the plug's tab hole in it: 2.0 of 0.5)
        xi, yi, g = S.FC_BAY[1], S.FC_BAY[2] - 1.2, 7.3
        solid.append(hull_pts([[x, s_ * y, z] for x, y in ((xi + 0.1, yi + 0.1), (xi - g, yi + 0.1), (xi + 0.1, yi - g)) for z in (0.0, S.WALL_Z)]))
    for s_ in (1, -1):                                                              # the flange up to the wall's top at each corner, sloped like the window's end
        solid.append(hull_pts([[S.XA - 1.1, s_ * 27.0, RADXA_POST_Z - 2.0], [S.XA - 1.1, s_ * 27.0, RADXA_POST_Z], [S.XA - 1.2 - SILL, s_ * 27.0, RADXA_POST_Z], [S.XA - 1.2 - SILL, s_ * 27.0, RADXA_POST_Z - 2.0]]
                              + [[x, s_ * y, z] for y in (33.0, S.YA + 1.2) for x, z in ((S.XA - 1.1, RADXA_POST_Z - 2.0), (S.XA - 1.1, S.WALL_Z), (S.XA - 1.2 - SILL, S.WALL_Z), (S.XA - 1.2 - SILL, RADXA_POST_Z - 2.0))]))
    solid.append(hull_pts([[x, y, z] for y in (-S.YA - 1.2, S.YA + 1.2) for x, z in ((S.XA - 1.1, RADXA_POST_Z - 6.5), (S.XA - 1.1, RADXA_POST_Z), (S.XA - 1.2 - SILL, RADXA_POST_Z), (S.XA - 1.2 - SILL, RADXA_POST_Z - 3.0))]))   # a flange along the window sill's top, outside (its underside 45 deg): the sill is the beam between the aft arms' roots
    solid.append(box(S.XA - 1.2, S.XA + 0.1, -27.5, 27.5, 0.0, RADXA_POST_Z))                                                 # the aft wall 3.6 under the Radxa's window
    solid += [box(S.AFT_BAY[1] + S.WALL - 0.1, S.AFT_BAY[1] + S.WALL + 1.2, *sorted((s_ * (S.YO - 0.1), s_ * S.YA)), 0.0, S.WALL_Z) for s_ in (1, -1)]   # the T's shoulder walls 3.6
    solid += [cyl(x, y, 0.0, 5.0, 12.0, 40) ^ box(18.5, 40, -40, 40, -1, 6) for x, y in S.KEEL_BOLTS if x > 0]                                                         # the floor 3.6 for 10 round each keel boss (a hand's 50 N on a pad pulled the boss out of a 2.0 floor: 2.3 of 0.7)
    cuts.append(box(S.XA - 2.0, S.AFT_BAY[0] + 0.5, -27.0, 27.0, RADXA_POST_Z, 40.0))   # the Radxa's ports' window in the aft wall
    cuts.append(mf.Manifold.extrude(mf.CrossSection.square([10.0, 10.0], True).offset(5.0, mf.JoinType.Round, 2.0, 48), S.FLOOR + 3.0).translate([0, 0, -1.0]))   # the floor open under the FC's ESC side
    for k in S.PRINTED:
        if S.PRINTED[k] == "scout_v5_chassis":
            (nm, _, _), = S.members(k); cuts += socket_details(k, nm, K)
    bc = (S.BOOM["x0"], 0.0, S.BOOM["z"])                                           # the boom's socket: its grooves, pockets and port too
    cuts += socket_cuts(bc, (1.0, 0, 0), 0.0, S.BOOM["depth"], S.BOOM_BORE, pockets=3, pocket_dir=(0, 0, 1.0)) + [port_cut(bc, (1.0, 0, 0), 0.0, (0, 0, 1.0), length=20.0)]   # the port through the block's full height
    cuts += [S.along((S.XO + 0.5, S.PLUG_Y + s_ * 3.6, S.PLUG_Z), (-1, 0, 0), 0.0, S.TAB_L[s_], S.TAB_R, 24) for s_ in (1, -1)]         # the plug's two tabs through a hole each in the thickened wall
    pw, pd = FIT.across(S.XT60["W"], "slide"), FIT.across(S.XT60["D"], "slide")                                              # what the stress test's added solids may not fill: the plug's pocket, the keel bolts' holes and the iron's way to them, the sockets' bores
    cuts += [box(S.XO, S.XO + S.PLUG_ROOF, S.PLUG_Y - pw / 2, S.PLUG_Y + pw / 2, S.PLUG_Z - pd / 2, S.PLUG_Z + pd / 2), box(S.XO + S.PLUG_ROOF - 0.01, S.XO + S.XT60["body"] + 1.0, S.PLUG_Y - pw / 2, S.PLUG_Y + pw / 2, S.PLUG_Z - pd / 2, 40.0)]
    cuts.append(box(*S.FLOW_HOLE["x"], *S.FLOW_HOLE["y"], -1.0, S.FLOOR + 3.0))    # the flow sensor's lead up through the floor (the keel's plate has the same hole under it)
    ux = S.USB_WIN["x"]; z0 = S.USB_WIN["z0"]; y0 = S.YO - 0.1; solid.append(box(ux[0], ux[1] + 2.0, -(y0 + 4.0), -y0, 0.0, z0))   # a sill under the notch, outside the wall to the foot's flange: the notch took the top flange beside the socket SA1 (1.96 of 0.7 at its corner), the sill carries what the flange did
    ux = S.USB_WIN["x"]; z0 = S.USB_WIN["z0"]; xs_ = ux[1] + (16.0 - z0) * math.tan(math.radians(S.USB_WIN["slope"]))
    cuts.append(hull_pts([[x, y, z] for y in (-S.YO - 14.0, -(S.FC_BAY[2] - 1.5)) for x, z in ((ux[0], z0), (ux[1], z0), (xs_, 16.0), (ux[0], 16.0))]))   # the FC's USB-C plug's way out through the -y wall: a notch from the wall's top down to the plug's underside (lid off), its forward end sloped 30 deg off the vertical (a square corner read 1.96 of 0.7 beside the socket SA1)
    cuts += [cyl(x, y, -1.0, S.KEEL_BORE, FIT.insert("M3") / 2, 24) for x, y in S.KEEL_BOLTS]   # the keel bosses' blind bores (inserts set from below)
    cuts += [S.printed_socket(k, K)[1] for k in S.PRINTED if S.PRINTED[k] == "scout_v5_chassis"]
    lw = S.LEAD_WIN; cuts.append(box(S.XO - S.WALL - 4.0, S.XO + 15.0, lw["y"][0], lw["y"][1], lw["z"][0], lw["z"][1]))   # the lights' leads' window through the nose beam beside the boom's socket (nothing cut from the beam's top)
    cuts.append(hull_pts([[x, y, z] for x in (S.XA - 1.3, S.AFT_BAY[0] + 0.01) for y, z in ((26.9, RADXA_POST_Z), (26.9, 40.0), (33.0, 40.0), (33.0, S.WALL_Z))]))   # the window's ends sloped up to the wall's top (a square corner beside each aft arm's root: 1.6 of 0.5)
    cuts.append(hull_pts([[x, -y, z] for x in (S.XA - 1.3, S.AFT_BAY[0] + 0.01) for y, z in ((26.9, RADXA_POST_Z), (26.9, 40.0), (33.0, 40.0), (33.0, S.WALL_Z))]))
    cuts += [arm_cavity(k) for k in range(4) if S.MOTORS[k][0] > 0]               # the front arms' hollows (2 Dec)
    out = (m + U(solid)) - U(cuts)
    return out ^ box(-S.BED, S.BED, -S.BED, S.BED, 0.0, 100.0)


def lid():
    z0, z1 = S.WALL_Z, S.WALL_Z + S.LID_T
    ears = [cyl(x, y, z0, z1, 3.4, 32) for x, y in LID_SCREWS]
    cuts = [cyl(x, y, z0 - 1, z1 + 1, FIT.bore(2.0, "screw") / 2, 16) for x, y in LID_SCREWS]
    cuts += [box(x - 1.5, x + 1.5, -12.0, 12.0, z0 - 1, z1 + 1) for x in (-12.0, -4.0, 4.0, 12.0)]   # vents over the FC
    cuts += [box(x - 1.5, x + 1.5, -24.0, 24.0, z0 - 1, z1 + 1) for x in (-62.0, -54.0, -46.0)]      # and over the Radxa
    cuts.append(box(-77.0, -70.5, -19.0, -5.0, z0 - 1, z1 + 1))                                       # the USB plug's overmold 12 x 6.5 (16.1 high) under the lid's aft edge (2 Dec)
    return (S.lid() + U(ears)) - U(cuts)


def keel():
    K = SOCK(); m = S.keel(K); cuts = []
    for k in S.PRINTED_ALL:
        if S.PRINTED_ALL[k] == "scout_v5_keel":
            (nm, _, _), = S.members(k); cuts += socket_details(k, nm, K)
    fx = S.PX1 + 3.5                                                               # the flow sensor's window is the open bottom; its lead up through the land
    cuts.append(box(fx + 5.0, fx + 11.0, 9.0, 13.0, -36.0, -32.0))
    cuts.append(box(*S.FLOW_HOLE["x"], *S.FLOW_HOLE["y"], -S.KEEL_T - 1.0, 0.1))     # and up through the top plate, under the chassis' floor hole
    return m - U(cuts)


def led_carrier():
    return S.led_carrier_local()


def node(k, build=(0, 0, 1.0)):
    """a cage node, drawn plainly (Spark 1 Dec: "the nodes look like it's generated ... We're still just building the structure"): ONE hub
    (a ball at the centre; a puck on the five roof nodes whose rods lie in one level plane and on the nose node) and ONE straight round collar a socket, bore + 2 x
    wall outside from the hub to its mouth (tools/scout_v5_shape.py node_hub / node_body). No hull, web or cone between them. A belly node
    sits on its flat O16 x 3.0 sole pad. Every bore: socket_cuts(pockets=3) and a port_cut. Until 1 Dec the core was the convex hull of a
    ball at the centre and one on each socket's axis at its floor: swept, faceted blobs that read as generated."""
    K = SOCK(); m = S.node_body(k, K); cuts = []
    for nm, _, _ in S.members(k):
        cuts += socket_details(k, nm, K, build)
    return m - U(cuts)


def node_stem(s):
    """a collar as a solid round bar from the hub to its socket's floor, in bending at the node's centre under the rod's end moment and side
    force (M + V (s0 + d / 2), the hub's own section left out): load / capacity at PCTG's crash strength along the socket"""
    D = 2.0 * (S.BORE_R + s["wall"]); u = s["u"]
    return (abs(s["moment"]) + abs(s["side"]) * (s["s0"] + s["depth"] / 2.0)) / (math.pi * D ** 3 / 32.0) / (S.XT_MPA + (S.ZT_MPA - S.XT_MPA) * float(u[2]) ** 2)


def node_report(k):
    K = SOCK(); H = S.node_hub(k, K)
    return (f"  hub: a {'ball' if H['kind'] == 'ball' else 'puck'} O{2 * H['R']:.1f}" + (f" x {2 * H['ro']:.1f}" if H["kind"] == "disc" else "") + (f" on its O{2 * S.SOLE[0]:.0f} x {S.SOLE_T:.1f} sole pad" if k in S.BELLY else "") + "\n"
            + "\n".join(f"  {nm}: axial {s['axial']:.0f} N, side {s['side']:.0f} N, moment {s['moment']:.0f} N mm -> bore 3.2 x {s['depth']:.1f}, wall {s['wall']:.2f} (collar O{2 * (S.BORE_R + s['wall']):.1f}), floor {s['s0']:.1f} from the centre; "
                         f"bond {s['bond']:.2f}, resin bearing {s['bear']:.2f}, collar {s['collar']:.2f}, stem at the hub {node_stem(s):.2f}" for (kk, nm), s in K.items() if kk == k))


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
