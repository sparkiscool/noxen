"""Does the drone go together? (15 Nov, Spark's Scout v4 bench print: an SG90 tab post snapped, the camera could not slide into its
sleeve, the head frame and the cradle would not assemble; earlier the frame and the turret clashed, latch v7 clashed with the frame,
caught only by hand. Every part had passed its own gates.) The gate on the parts of a drone together, from systems/<drone>.assembly.json:

  interference  every pair of placed parts (printed with printed, printed with bought; two bought parts only when declared in
                `mates`): the volume they share, from the meshes as placed. Over fit_tol_mm3 (0.5) FAILS, unless the pair is a declared
                `contacts` entry (an insert pressed in, a gear mesh, a cable coiled in its drum: allow_mm3 and why). Each failing pair
                is reported piece by piece: mm3, where, extent, depth (its smallest extent: how far one stands in the other).
  mates         declared mating pairs {"a", "b", "fit"}: the least gap between them (manifold3d min_gap) must be at least the fit
                table's gap for the kind (topo/fit.py: the printer's own numbers from the Scout v4 coupon), and they must not interfere.
  paths         declared assembly paths (topo/paths.py), in `order`: the piece (with the parts that ride on it, `with`) stepped out the
                way it goes in (0.5 mm / 0.5 deg a step), through every part already placed (every part with no path, and the paths of
                lower order; `ignore` lists what it may pass). Blocked: at some step it stands in a part over the tolerance more than it
                does seated: FAILS (how much, where, how far along). Tight: at some step past the seat its gap to a part is under the
                path's fit gap (topo/fit.py): FAILS. A pair touching seated (a horn on its spline) is held to the volume rule only.
  riders        (24 Nov, Spark's bench turret: the spool could not enter the closed drum ring, the pinion had no way into its bay, the
                N20's screws no driver line; the kit's one path moved the turret `with` all of them onto the base.) A part that rides
                on a path (`with`) must have got onto its carrier: a path of its own, of the same or a lower order, whose `into` or
                `against` names the carrier or another rider of that path, or a `fixed` entry (it is made fast in place: pressed on,
                bonded, wound on, screwed on) to one of them, with how and why, and after it the parts it must come `before`.
                Neither: FAILS. A rider's own path is swept through its carrier and the riders that went in before it, whatever
                its `against` says.
  tools         (29 Nov, Spark: "check that every part can really be fitted and assembled, with room for hands, tools and bolts"; the
                bench guide's 24 Nov find, M1.6 screws with no driver line, was caught by hand.) Every fastener (`fasteners`: a screw, a
                nut, a heat-set insert, a part a finger holds or pushes while it is made fast) has a tool (TOOLS, by its `kind`: KIND)
                and the way the tool comes (`approach`, from the head out). The tool's whole body (shaft and handle, a hex key's swung
                arm, the iron's tip and grip), its tip on the head (`at`), is set against every part in place at that step (`order`:
                the parts whose first path, or `order`, is not later; `against` for a step done in hand; `moved` for parts in another
                pose then, a head nodded). Standing in a part over the tolerance: FAILS, with where along the tool (shaft / handle).
                `ways` lists alternatives (from above or from below, a nut driver or pliers): one clear way passes.
                A drone with paths and no fasteners is reported (tool access unchecked), not failed.
  setup room    a generated part with no mesh of its current setup (a run pending or refused) is checked as its setup's room, the
                page's placeholder (parts/<p>/placeholder.stl, tools/build_site.py: everything the run may fill, less every cut),
                not as the last run's mesh of an older setup; the report's "setup_room" says so. Where a tool passes, a skin of the
                room under ROOM_SKIN thick (two cuts a hair apart) is no material.
  sweeps        (2 Dec, Spark: "a final installation and collisions check ... every electric component": the pair rule only sees pairs with a printed
                part, so a prop's disc never met the light strips, the wires or the carbon rods.) Declared swept volumes (a prop's disc with its
                +-2 mm of z, the nod's envelope: "body" as a path's) against EVERY part, bought, cage or printed, `ignore` its own: any overlap
                over the tolerance FAILS; the nearest part's gap is reported.
  cables        (2 Dec) a cable has a route (a polyline), a diameter, and a bend: every corner must fit a bend radius of 3 x its diameter inside
                the route's own segments (tangent length r tan(turn / 2) within half of each neighbouring segment), and the tube of its diameter
                along the route stands clear of every part in place at its `order` and of the other cables, `ends` (the parts it is made fast
                to) and `ignore` excepted. `loops`: a cable between a fixed point and a point that turns with a part (the camera's USB lead over
                the nod): its length L must give a bend radius of at least 3 x its diameter at the SHORTEST chord of the turn (the arc of
                length L on that chord), reach the longest, and the arc, bulged toward `up`, stands clear of every part at every nod.
                `plugs`: a connector's body swept out from its mated seat along its way out for its mating length plus 5 mm
                (a finger's room): clear of every part in place.
  rods          (2 Dec) a rod bonded in a socket at each end of a closed frame: the last rod of a loop has to be put in with both nodes fixed. A
                rod can be sprung in only when the chord it must shorten by the shallower socket's depth costs a bending strain under half its
                cap (`rods`: cap_strain 1.5 %, E: a 3.0 carbon rod); a rod that cannot is reported with its strain and the method the drone
                declares for it ("method": spring | telescope | squeeze). `gate: false` reports without failing (a bench coupon decides).
  print-ready   a printed part named in any failing pair, mate, path or fastener is not print-ready (the page says so on its line and in the
                drone's assembly report; tools/build_site.py), whatever its own gates say.

Format (systems/<drone>.assembly.json, top level):
  "assembly": {"fit_tol_mm3": 0.5,
               "contacts": [{"a": id, "b": id, "allow_mm3": 5, "why": "..."}],
               "mates":    [{"a": id, "b": id, "fit": "slide", "why": "..."}],
               "paths":    [ see topo/paths.py ],
               "fixed":    [{"part": id, "to": id | [ids], "how": "pressed on in place", "why": "...", "order": n, "before": [ids]}],
               "fasteners":[{"name": "...", "part": id (what it makes fast), "kind": one of KIND, "order": n, "at": [x, y, z] (the
                             head's top, a nut's seat, an insert hole's mouth, where the finger rests), "approach": [ux, uy, uz] (from
                             the head out, the way the tool comes), "tool": one of TOOLS (default by kind), "len_mm": the length driven
                             (the tool starts that far out), "against": [ids], "ignore": [ids], "moved": [{"parts": [ids], "turn":
                             {"axis", "at", "deg"} | "out": [..], "length_mm": n}], "ways": [{at, approach, tool, moved, ...}], "why"}]
               "order":    {"<id or fnmatch pattern>": n}       # when a part with no path of its own goes in (default 0: placed first)
               "generate": ["tools/<file>.py:<function>"]     # function(assembly dict) -> {"paths", "contacts", "mates", "fasteners": [...], "order": {...}}
              }
  a part line may carry "fit_mesh": "tools/<file>.py:<function>" (function(line) -> trimesh, world frame): the geometry the check
  uses instead of the page's mesh (the Scout v4 rods: cut to their socket floors, the page draws them node to node).
  role "placeholder" parts are left out, and "exclude": [ids] (a second drawing of a part already placed, e.g. a page's cut-away copy).
  a generated part's line may carry "prototype": "<folder of a make.py>" (tools/make_parts.py): the drawn prototype it replaces. The
  generated part is placed (here and on the page) only when its own gates pass on the current setup and, placed, it is named in no
  failing pair, mate or path; otherwise the prototype is, and the report's "placed" says which ({id: {src, stage, why}}).

    python tools/assembly_check.py <drone> [<drone> ...] | --all   [--write]  [--quiet]
      --all: every drone file not archived; each gates, with or without an "assembly" block (without one: interference alone, every
      overlap a clash until its owner declares the contacts, mates and paths).
      --write: systems/<drone>.assembly_check.json, and each printed part's result.json "assembly" (its verdict, the lines that name it)
      exit 1 when a gated drone fails.
"""
import importlib.util, json, os, sys, time
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from topo import fit as FIT                                     # noqa: E402
from topo import paths as PATHS                                 # noqa: E402
sys.path.insert(0, HERE)
import make_parts as MAKE                                       # noqa: E402
import print_mesh                                               # noqa: E402

PRINTED_MAT = ("PCTG", "PETG", "TPU", "PLA")


def _fn(spec):
    mod, fn = spec.rsplit(":", 1)
    path = os.path.join(ROOT, mod)
    sp = importlib.util.spec_from_file_location("ac_" + os.path.basename(mod)[:-3], path)
    m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m)
    return getattr(m, fn)


def pose_matrix(pose):
    if pose is None:
        return np.eye(4)
    if isinstance(pose, list):
        return np.array(pose, float)
    T = np.eye(4)
    rpy = np.radians(pose.get("rpy_deg", [0, 0, 0]))
    cr, sr, cp, sp, cy, sy = np.cos(rpy[0]), np.sin(rpy[0]), np.cos(rpy[1]), np.sin(rpy[1]), np.cos(rpy[2]), np.sin(rpy[2])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]); Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]); Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    T[:3, :3] = Rz @ Ry @ Rx; T[:3, 3] = pose.get("t", [0, 0, 0])
    return T


def is_printed(line):
    src = line.get("part", line.get("id"))
    return (line.get("role") not in ("bought", "cage", "placeholder") and
            (line.get("material") in PRINTED_MAT or os.path.exists(os.path.join(ROOT, "parts", src, "part.py"))
             or os.path.exists(os.path.join(ROOT, "parts", src, "make.py")) or line.get("role") == "structure"))


def load_mesh(line):
    if line.get("fit_mesh"):
        return _fn(line["fit_mesh"])(line)
    src = line.get("part", line.get("id"))
    cands = [line.get("mesh"), f"parts/{src}/part.stl"]
    for c in cands:
        if c and os.path.exists(os.path.join(ROOT, c)):
            m = trimesh.load(os.path.join(ROOT, c), force="mesh")
            m.apply_transform(pose_matrix(line.get("pose")))
            return m
    return None


def to_man(m):
    import manifold3d as mf
    from topo.part import man
    mm = man(m)
    if mm.status() != mf.Error.NoError or mm.is_empty():
        m = m.copy(); m.merge_vertices(); m.update_faces(m.nondegenerate_faces()); trimesh.repair.fill_holes(m)
        mm = man(m)
        if mm.status() != mf.Error.NoError:
            raise ValueError(f"not a solid ({mm.status()})")
    return mm


def pieces(I, n=4):
    out = []
    for p in sorted(I.decompose(), key=lambda q: -q.volume())[:n]:
        bb = np.asarray(p.bounding_box(), float); ext = bb[3:] - bb[:3]
        out.append(dict(mm3=round(float(p.volume()), 2), at=[round(float(v), 1) for v in (bb[:3] + bb[3:]) / 2],
                        extent_mm=[round(float(v), 1) for v in ext], depth_mm=round(float(ext.min()), 2)))
    return out


# ---- tools and hands (29 Nov) ------------------------------------------------------------------------------------------------------
# a tool's body from its tip out along its approach: (from mm, to mm, diameter) per length of it, the name of that length; "swing": a
# hex key's short arm turned round the screw (a disc). Sizes: Spark's brief of 29 Nov (PH0 / PH1 shaft O3-4 x 75 and an O25 handle,
# nut driver O10 x 60, iron tip O6 x 40 and an O20 grip), ISO 2936 L-keys (long arm x short arm, across corners), a fingertip (E)
TOOLS = {
    "ph0":    dict(what="PH0 screwdriver", body=[(0, 75, 3.0, "shaft"), (75, 175, 25.0, "handle")]),
    "ph1":    dict(what="PH1 screwdriver", body=[(0, 75, 4.0, "shaft"), (75, 175, 25.0, "handle")]),
    "hex1.5": dict(what="1.5 mm hex key", body=[(0, 45, 1.8, "long arm")], swing=(43.5, 45, 14.0)),
    "hex2":   dict(what="2 mm hex key", body=[(0, 50, 2.3, "long arm")], swing=(48, 50, 16.0)),
    "hex2.5": dict(what="2.5 mm hex key", body=[(0, 56, 2.9, "long arm")], swing=(53.5, 56, 18.0)),
    "hex2.5d": dict(what="2.5 mm hex driver", body=[(0, 75, 4.0, "shaft"), (75, 175, 25.0, "handle")]),
    "nut5.5": dict(what="5.5 mm nut driver", body=[(0, 60, 10.0, "socket"), (60, 160, 25.0, "handle")]),
    "nut7":   dict(what="7 mm nut driver", body=[(0, 60, 10.0, "socket"), (60, 160, 25.0, "handle")]),
    "nut8":   dict(what="8 mm nut driver", body=[(0, 60, 12.0, "socket"), (60, 160, 25.0, "handle")]),
    "pliers": dict(what="needle-nose pliers", body=[(0, 40, 8.0, "jaws"), (40, 140, 30.0, "grips")]),
    "iron":   dict(what="insert iron", body=[(0, 40, 6.0, "tip"), (40, 140, 20.0, "grip")]),
    "finger": dict(what="a finger", body=[(0, 15, 10.0, "fingertip"), (15, 70, 16.0, "finger")]),
}
KIND = {"M1.6 screw": "ph0", "M2 screw": "ph0", "M2 self-tapper": "ph0", "M2 cap": "hex1.5", "M2.5 screw": "ph1", "M2.5 cap": "hex2", "M3 screw": "ph1",
        "M3 cap": "hex2.5", "M2 nut": "pliers", "M2.5 nut": "pliers", "M3 nut": "nut5.5", "M3 nyloc": "nut5.5", "M4 nut": "nut7", "M4 nyloc": "nut7",
        "M5 nyloc": "nut8", "M2 insert": "iron", "M2.5 insert": "iron", "M3 insert": "iron", "hold": "finger", "push": "finger"}


def _unit(v):
    v = np.asarray(v, float); return v / np.linalg.norm(v)


def _zto(u, at):
    """3 x 4: local z onto u, the origin onto `at`"""
    u = _unit(u); a = np.array([1.0, 0, 0]) if abs(u[0]) < 0.9 else np.array([0, 1.0, 0])
    x = _unit(np.cross(a, u)); y = np.cross(u, x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, u, np.asarray(at, float)
    return T[:3, :].tolist()


def tool_body(tool, at, approach, len_mm=0.0, off=0.05):
    """the tool as a manifold, its tip `off` clear of `at` (resting on a head is no clash), its body out along `approach`; the handle
    end longer by the length driven (the tool starts that far out, on the same line)"""
    import manifold3d as mf
    t = TOOLS[tool]; segs = list(t["body"]); pcs = []
    for k, (s0, s1, d, _) in enumerate(segs):
        s1 = s1 + (float(len_mm) if k == len(segs) - 1 else 0.0)
        pcs.append(mf.Manifold.cylinder(s1 - s0 - (off if k == 0 else 0.0), d / 2, d / 2, 48).translate([0, 0, s0 + (off if k == 0 else 0.0)]))
    if t.get("swing"):
        s0, s1, r = t["swing"]
        pcs.append(mf.Manifold.cylinder(s1 - s0 + float(len_mm), r, r, 64).translate([0, 0, s0]))
    return mf.Manifold.batch_boolean(pcs, mf.OpType.Add).transform(_zto(approach, at))


def _seg_name(tool, s):
    t = TOOLS[tool]
    if t.get("swing") and s >= t["swing"][0] - 1e-6:
        return "swung arm"
    for s0, s1, d, nm in t["body"]:
        if s <= s1 + 1e-6:
            return nm
    return t["body"][-1][3]


def _moved(mv):
    """4 x 4 of a `moved` entry: a turn about an axis, or a pull along `out`"""
    if "turn" in mv:
        t = mv["turn"]; return PATHS._rot(t["axis"], t["at"], float(t["deg"]))
    T = np.eye(4); T[:3, 3] = _unit(mv["out"]) * float(mv["length_mm"]); return T


ROOM_SKIN = 0.5          # mm: a piece of a setup's room thinner than this where a tool passes is no material (two cuts a hair apart; a run's floor is 2 mm)


def fasteners(A, M, MM, first, tol, bad, rooms=()):
    """the tools rule: a row per fastener, ok when one of its ways is clear of every part in place at its step"""
    import manifold3d as mf
    rows = []
    for f in A.get("fasteners", []):
        order = f.get("order", 0)
        ways = f.get("ways") or [{}]
        row = dict(name=f["name"], part=f.get("part"), kind=f.get("kind"), order=order, ok=False, ways=[], why=f.get("why"))
        for w in ways:
            w = dict({k: v for k, v in f.items() if k != "ways"}, **w)
            tool = w.get("tool") or KIND.get(w.get("kind"))
            wr = dict(tool=tool, what=TOOLS.get(tool, {}).get("what"), at=w.get("at"), approach=w.get("approach"), blocked_by=[])
            row["ways"].append(wr)
            if tool not in TOOLS or w.get("at") is None or w.get("approach") is None:
                wr["why"] = f"no tool for kind {w.get('kind')!r}" if tool not in TOOLS else "no at or approach"; wr["ok"] = False
                continue
            u = _unit(w["approach"]); at = np.asarray(w["at"], float)
            body = tool_body(tool, at, u, w.get("len_mm", 0.0))
            bb = np.asarray(body.bounding_box(), float)
            present = [i for i in M if first.get(i, -1e9) <= order] if w.get("against") is None else [i for i in w["against"] if i in M]
            mv = {i: _moved(m_) for m_ in w.get("moved", []) for i in m_["parts"]}
            for i in present:
                if i in w.get("ignore", []):
                    continue
                Pm = MM[i].transform(mv[i][:3, :].tolist()) if i in mv else MM[i]
                bi = np.asarray(Pm.bounding_box(), float)
                if np.any(np.minimum(bi[3:], bb[3:]) <= np.maximum(bi[:3], bb[:3])):
                    continue
                I = body ^ Pm; v = float(I.volume())
                if v > tol and i in rooms:
                    keep = [q for q in I.decompose() if float((np.asarray(q.bounding_box(), float)[3:] - np.asarray(q.bounding_box(), float)[:3]).min()) >= ROOM_SKIN]
                    I = mf.Manifold.batch_boolean(keep, mf.OpType.Add) if keep else mf.Manifold(); v = float(I.volume()) if keep else 0.0
                if v <= tol:
                    continue
                V = np.asarray(I.to_mesh().vert_properties, float)[:, :3]
                s = float(((V - at) @ u).min())
                wr["blocked_by"].append(dict(part=i, mm3=round(v, 2), from_mm=round(s, 1), on=_seg_name(tool, s), pieces=pieces(I, 2)))
            wr["ok"] = not wr["blocked_by"]
        row["ok"] = any(w_.get("ok") for w_ in row["ways"])
        if not row["ok"]:
            w0 = row["ways"][0]
            for b_ in w0["blocked_by"]:
                msg = f"fastener '{f['name']}': the {w0['what']}'s {b_['on']} stands in {{}} ({b_['mm3']:.1f} mm3, {b_['from_mm']:.0f} mm from the head)"
                bad(b_["part"], msg.format("it")); bad(f.get("part"), msg.format(b_["part"]))
            if not w0["blocked_by"]:
                bad(f.get("part"), f"fastener '{f['name']}': {w0.get('why')}")
        rows.append(row)
    return rows


# ---- swept volumes, cables, plugs, rods (2 Dec) -----------------------------------------------------------------------------------------
def _pcs(I, n=2):
    return pieces(I, n)


def sweeps(A, M, MM, tol, bad):
    """a declared swept volume against every part there is (bought and cage parts too): (rows)"""
    import manifold3d as mf
    rows = []
    for sw in A.get("sweeps", []):
        body = PATHS.body(sw); bb = np.asarray(body.bounding_box(), float)
        row = dict(name=sw["name"], ok=True, hits=[], nearest=None, why=sw.get("why"))
        near = (1e9, None)
        for i in M:
            if i in sw.get("ignore", []):
                continue
            bi = M[i].bounds
            if np.any(np.minimum(bi[1], bb[3:] + 20.0) <= np.maximum(bi[0], bb[:3] - 20.0)):
                continue
            I = body ^ MM[i]; v = float(I.volume())
            if v > tol:
                row["hits"].append(dict(part=i, mm3=round(v, 2), pieces=_pcs(I)))
                bad(i, f"sweep '{sw['name']}': {v:.1f} mm3 inside it")
            else:
                g = float(body.min_gap(MM[i], 20.0))
                if g < near[0]:
                    near = (g, i)
        row["nearest"] = dict(part=near[1], gap_mm=round(near[0], 2)) if near[1] else None
        row["ok"] = not row["hits"]
        rows.append(row)
    return rows


def _tube(pts, r, n=24):
    import manifold3d as mf
    import trimesh
    pcs = []
    for a, b in zip(pts[:-1], pts[1:]):
        if np.linalg.norm(np.asarray(b) - np.asarray(a)) > 1e-6:
            pcs.append(PATHS._man(trimesh.creation.cylinder(radius=r, segment=[a, b], sections=n)))
    pcs += [mf.Manifold.sphere(r, n).translate([float(v) for v in q]) for q in pts]
    return mf.Manifold.batch_boolean(pcs, mf.OpType.Add)


def bend_issues(route, d, k=3.0):
    """the corners of a polyline whose bend radius k x d does not fit: [(vertex index, turn deg, tangent length needed, room)]"""
    P = np.asarray(route, float); out = []
    for j in range(1, len(P) - 1):
        a, b = P[j] - P[j - 1], P[j + 1] - P[j]; la, lb = np.linalg.norm(a), np.linalg.norm(b)
        th = float(np.arccos(np.clip(a @ b / (la * lb), -1, 1)))
        if th < 1e-3:
            continue
        t = k * d * np.tan(th / 2.0)
        room = min(la if j == 1 else la / 2.0, lb if j == len(P) - 2 else lb / 2.0)
        if t > room + 1e-9:
            out.append((j, round(float(np.degrees(th)), 1), round(float(t), 1), round(float(room), 1)))
    return out


def loop_radius(chord, length):
    """the radius of the circular arc of `length` on a chord (the loop a cable makes between two points), from L = R phi, c = 2 R sin(phi / 2)"""
    if length <= chord + 1e-9:
        return float("inf")
    lo, hi = 1e-6, 2 * np.pi - 1e-6                                   # phi: c / L = sin(phi / 2) / (phi / 2), falling from 1 at 0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if np.sin(mid / 2) / (mid / 2) > chord / length:
            lo = mid
        else:
            hi = mid
    return float(length / (0.5 * (lo + hi)))


def _arc(a, b, length, up, n=24):
    """points of the circular arc of `length` from a to b, bulged toward `up`"""
    a, b = np.asarray(a, float), np.asarray(b, float); c = float(np.linalg.norm(b - a)); R = loop_radius(c, length)
    if not np.isfinite(R):
        return [a, b], R
    phi = length / R; u = (b - a) / c; w = np.asarray(up, float) - (np.asarray(up, float) @ u) * u
    w = w / np.linalg.norm(w) if np.linalg.norm(w) > 1e-6 else np.cross(u, [0, 0, 1.0]) / np.linalg.norm(np.cross(u, [0, 0, 1.0]))
    cen = (a + b) / 2 - w * (R * np.cos(phi / 2)) if phi < np.pi else (a + b) / 2 - w * (R * np.cos(phi / 2))
    th = np.linspace(-phi / 2, phi / 2, n)
    return [cen + R * (np.sin(t) * u + np.cos(t) * w) for t in th], R


def cables(A, M, MM, first, tol, bad):
    """routes, loops and plugs: (cable rows, loop rows, plug rows)"""
    import manifold3d as mf
    crow, lrow, prow = [], [], []
    tubes = {}
    for c in A.get("cables", []):
        d = float(c["d_mm"]); k = float(c.get("bend_k", 3.0)); r = d / 2.0
        row = dict(name=c["name"], d_mm=d, bend_k=k, ok=True, bends=[], hits=[], why=c.get("why"))
        R_ = np.asarray(c["route"], float); row["len_mm"] = round(float(np.linalg.norm(np.diff(R_, axis=0), axis=1).sum()), 1)
        if "lead_mm" in c:                                         # the lead the part brings (a motor's 120): the route plus the stripping and soldering slack must be within it; null = nobody has read it: the length it needs is reported
            row["slack_mm"] = float(c.get("slack_mm", 8.0)); row["needs_mm"] = round(row["len_mm"] + row["slack_mm"], 1)
            row["lead_mm"] = None if c["lead_mm"] is None else float(c["lead_mm"]); row["short"] = bool(row["lead_mm"] is not None and row["needs_mm"] > row["lead_mm"] + 1e-9)
            if row["short"]:
                for i in c.get("blame", []):
                    bad(i, f"lead '{c['name']}': its route is {row['len_mm']} mm, plus {row['slack_mm']:g} to strip and solder, of the {row['lead_mm']:g} the part brings")
        for j, th, t, room in bend_issues(c["route"], d, k):
            row["bends"].append(dict(vertex=j, turn_deg=th, tangent_mm=t, room_mm=room))
        tube = _tube(c["route"], r); tubes[c["name"]] = tube
        tb = np.asarray(tube.bounding_box(), float)
        present = [i for i in M if first.get(i, -1e9) <= c.get("order", 0) and i not in c.get("ends", []) and i not in c.get("ignore", [])]
        if c.get("against") is not None:
            present = [i for i in c["against"] if i in M]
        for i in present:
            bi = M[i].bounds
            if np.any(np.minimum(bi[1], tb[3:]) <= np.maximum(bi[0], tb[:3])):
                continue
            I = tube ^ MM[i]; v = float(I.volume())
            if v > tol:
                row["hits"].append(dict(part=i, mm3=round(v, 2), pieces=_pcs(I)))
                bad(i, f"cable '{c['name']}' (O{d:g}) runs through it: {v:.1f} mm3")
        row["ok"] = not row["bends"] and not row["hits"] and not row.get("short")
        if row["bends"]:
            for b_ in row["bends"]:
                for i in c.get("blame", []):
                    bad(i, f"cable '{c['name']}': corner {b_['vertex']} needs {b_['tangent_mm']} mm of straight for its {k:g} x O{d:g} bend, has {b_['room_mm']}")
        crow.append(row)
    names = list(tubes)
    for x in range(len(names)):
        for y in range(x + 1, len(names)):
            v = float((tubes[names[x]] ^ tubes[names[y]]).volume())
            cx = next(c for c in A["cables"] if c["name"] == names[x]); cy = next(c for c in A["cables"] if c["name"] == names[y])
            if v > tol and not (cx.get("bundle") and cx.get("bundle") == cy.get("bundle")):
                for rw in crow:
                    if rw["name"] in (names[x], names[y]):
                        rw["ok"] = False; rw["hits"].append(dict(part=f"cable {names[y] if rw['name'] == names[x] else names[x]}", mm3=round(v, 2)))
    for lp in A.get("loops", []):
        d = float(lp["d_mm"]); k = float(lp.get("bend_k", 3.0)); Lc = float(lp["length_mm"]); r = d / 2.0
        a = np.asarray(lp["a"], float); bl = np.asarray(lp["b_local"], float); t = lp["turn"]
        row = dict(name=lp["name"], d_mm=d, length_mm=Lc, ok=True, why=lp.get("why"), hits=[])
        chords, rads, hits = [], [], []
        degs = np.arange(float(min(t["deg"])), float(max(t["deg"])) + 0.01, float(lp.get("step_deg", 5.0)))
        ride = [i for i in lp.get("ride", []) if i in M]
        for dg in degs:
            T = PATHS._rot(t["axis"], t["at"], float(dg)); b = (T @ np.r_[bl, 1.0])[:3]
            chords.append(float(np.linalg.norm(b - a)))
            pts, R = _arc(a, b, Lc, lp.get("up", [0, 0, 1]))
            rads.append(R)
            tube = _tube(pts, r); tb = np.asarray(tube.bounding_box(), float)
            for i in M:
                if i in lp.get("ends", []) or i in lp.get("ignore", []):
                    continue
                Mi = MM[i].transform(T[:3, :].tolist()) if i in ride else MM[i]
                bi = np.asarray(Mi.bounding_box(), float)
                if np.any(np.minimum(bi[3:], tb[3:]) <= np.maximum(bi[:3], tb[:3])):
                    continue
                v = float((tube ^ Mi).volume())
                if v > tol:
                    hits.append((i, round(v, 2), float(dg)))
        row.update(chord_min=round(min(chords), 1), chord_max=round(max(chords), 1), radius_min=round(min(rads), 1), radius_need=round(k * d, 1))
        row["too_short"] = Lc < max(chords) * 1.02
        seen = {}
        for i, v, dg in hits:
            seen[i] = max(seen.get(i, (0, 0)), (v, dg))
        row["hits"] = [dict(part=i, mm3=v, at_nod=dg) for i, (v, dg) in seen.items()]
        row["ok"] = bool(min(rads) >= k * d - 1e-9 and not row["too_short"] and not row["hits"])
        for i in lp.get("blame", []):
            if not row["ok"]:
                bad(i, f"loop '{lp['name']}': bend radius {row['radius_min']} of {row['radius_need']} at its shortest chord {row['chord_min']}, longest {row['chord_max']}, length {Lc:g}"
                    + (f", through {', '.join(h['part'] for h in row['hits'])}" if row["hits"] else ""))
        lrow.append(row)
    for pg in A.get("plugs", []):
        body = PATHS.body(pg); u = _unit(pg["out"]); L = float(pg.get("len_mm", 0.0)) + float(pg.get("finger_mm", 5.0))
        row = dict(name=pg["name"], ok=True, hits=[], sweep_mm=round(L, 1), why=pg.get("why"))
        steps = [body.translate((u * s_).tolist()) for s_ in np.arange(0.0, L + 0.01, 1.0)]
        for i in M:
            if i in pg.get("ends", []) or i in pg.get("ignore", []):
                continue
            worst = 0.0
            for st in steps:
                bb = np.asarray(st.bounding_box(), float); bi = M[i].bounds
                if np.any(np.minimum(bi[1], bb[3:]) <= np.maximum(bi[0], bb[:3])):
                    continue
                v = float((st ^ MM[i]).volume())
                worst = max(worst, v)
            if worst > tol:
                row["hits"].append(dict(part=i, mm3=round(worst, 2)))
                bad(i, f"plug '{pg['name']}' blocked by it ({worst:.1f} mm3 within its mating length + 5)")
        row["ok"] = not row["hits"]
        prow.append(row)
    return crow, lrow, prow


def power(A):
    """the electrical budget (2 Dec, Spark: "the electrical system adds up"): `power`: [{name, supply_a, derate, loads: [{name, a, tag}], why}]; a rail or link passes when its loads
    sum to at most supply_a x derate (default 0.8: nothing runs its rating continuously); supply_a null = the rating is not known: reported as unknown, it does not pass silently"""
    rows = []
    for p in A.get("power", []):
        tot = round(sum(float(l["a"]) for l in p.get("loads", [])), 3); sup = p.get("supply_a"); der = float(p.get("derate", 0.8))
        known = sup is not None
        rows.append(dict(name=p["name"], supply_a=sup, derate=der, load_a=tot, limit_a=round(float(sup) * der, 3) if known else None, unknown=not known,
                         ok=bool(not known or tot <= float(sup) * der + 1e-9), loads=[(l["name"], l["a"], l.get("tag", "E")) for l in p.get("loads", [])], why=p.get("why")))
    return rows


def windows(A):
    """the leads rule (2 Dec): every lead that goes into an enclosure goes through a declared opening, and the leads through one opening must pack into it:
    `windows`: [{name, w_mm, h_mm, leads: [{name, w, h}]}]; leads are laid in shelves (rows across the width, the rows stacked), the stack must be within h.
    A lead named in `leads_needed` (the drone's list: [{lead, window}]) with no window, or a window it does not fit, FAILS."""
    rows = []
    byw = {w["name"]: w for w in A.get("windows", [])}
    for w in A.get("windows", []):
        shelf, used_w, stack, hmax = [], 0.0, 0.0, 0.0
        for l in sorted(w.get("leads", []), key=lambda q: -q["h"]):
            if used_w + l["w"] > w["w_mm"] + 1e-9:
                stack += hmax; used_w, hmax = 0.0, 0.0
            used_w += l["w"]; hmax = max(hmax, l["h"])
        stack += hmax
        rows.append(dict(name=w["name"], w_mm=w["w_mm"], h_mm=w["h_mm"], stack_mm=round(stack, 2), leads=[l["name"] for l in w.get("leads", [])],
                         ok=bool(stack <= w["h_mm"] + 1e-9 and all(l["w"] <= w["w_mm"] for l in w.get("leads", [])))))
    for n in A.get("leads_needed", []):
        w = byw.get(n.get("window"))
        if w is None or n["lead"] not in [l["name"] for l in w.get("leads", [])]:
            rows.append(dict(name=f"lead '{n['lead']}'", ok=False, why="no route into its enclosure: no declared window carries it"))
    return rows


def rod_fit(A):
    """the rods rule: [(row)], gate. Each rod is `rods.list` {name, length_mm (floor to floor), depth_a, depth_b}: the strain of bowing it in"""
    R = A.get("rods")
    if not R:
        return [], True, None
    cap = float(R.get("cap_strain_pct", 1.5)); dia = float(R.get("rod_d_mm", 3.0)); rows = []
    for q in R.get("list", []):
        L = float(q["length_mm"]); sh = min(float(q["depth_a"]), float(q["depth_b"]))
        s = float(np.sqrt(3.0 * sh * L / 8.0)); eps = 100.0 * (dia / 2.0) * 8.0 * s / L ** 2
        rows.append(dict(name=q["name"], length_mm=round(L, 1), shorten_mm=sh, sag_mm=round(s, 1), strain_pct=round(eps, 2), springs_in=bool(eps <= cap / 2.0)))
    return rows, bool(R.get("gate", True)), R.get("method")


def setup_room(src):
    """(trimesh, manifold, label) of a generated part's setup room when the page draws its placeholder (tools/build_site.py
    setup_placeholder: no mesh of its current setup, and placeholder.stl is of that setup), else None"""
    f = os.path.join(ROOT, "parts", src, "placeholder.stl")
    if not os.path.exists(f) or not os.path.exists(os.path.join(ROOT, "parts", src, "part.py")):
        return None
    import manifold3d as mf
    import build_site as SITE
    use = SITE.setup_placeholder(src, MAKE.part_state(src))
    if not use:
        return None
    rec = np.frombuffer(open(f, "rb").read()[84:], SITE.PH_REC)
    v = rec["v"][rec["a"] == 0].reshape(-1, 3).astype(float)                # the room: the envelope with the drawn bodies, less every cut
    m = trimesh.Trimesh(v, np.arange(len(v)).reshape(-1, 3), process=False)
    m.merge_vertices(digits_vertex=4); m.update_faces(m.nondegenerate_faces()); m.remove_unreferenced_vertices()
    me = mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)); me.merge()
    mm = mf.Manifold(me)
    if mm.status() != mf.Error.NoError or mm.is_empty():
        return None
    return m, mm, use[1]


def riders(A):
    """the riders rule on an "assembly" block (no meshes): (rows, own) with a row per part that rides on a path, ok or not and why;
    own: each part's first own path's order (when it goes onto its carrier)"""
    paths = list(A.get("paths", []))
    own = {}
    for q in paths:
        own[q["part"]] = min(own.get(q["part"], 1e9), q.get("order", 0))
    fixed = {}
    for f in A.get("fixed", []):
        fixed.setdefault(f["part"], []).append(f)
    rows = []
    for p in paths:
        grp = [p["part"]] + list(p.get("with", []))
        for x in p.get("with", []):
            others = set(grp) - {x}
            q = next((q for q in paths if q is not p and q["part"] == x and q.get("order", 0) <= p.get("order", 0)
                      and others & (set(q.get("into", [])) | set(q.get("against", []) or []))), None)
            f = next((f for f in fixed.get(x, []) if others & set([f["to"]] if isinstance(f.get("to"), str) else f.get("to") or [])), None)
            r = dict(part=x, on=p["part"], path=p["name"], ok=True)
            if q is not None:
                r["by"] = f"its own path '{q['name']}'"
            elif f is not None:
                r["by"] = f"fixed: {f.get('how')}"
                if not f.get("how") or not f.get("why"):
                    r.update(ok=False, why="its fixed entry gives no how or why")
                late = [b for b in f.get("before", []) if own.get(b, 1e9) <= f.get("order", -1e9) or b not in own]
                if f.get("before") and ("order" not in f or late):
                    r.update(ok=False, why=f"fixed before {f['before']}, but " + ("it gives no order" if "order" not in f else f"{late} have no later path of their own"))
            else:
                r.update(ok=False, why=f"rides with {p['part']} on the path '{p['name']}' with no path of its own onto it and no fixed-in-place reason")
            rows.append(r)
    return rows, own


def run(drone, log=print, _proto=None):
    f = os.path.join(ROOT, "systems", f"{drone}.assembly.json")
    a = json.load(open(f))
    A = dict(a.get("assembly") or {})
    for g in A.get("generate", []):
        extra = _fn(g)(a)
        for k in ("paths", "contacts", "mates", "fasteners", "sweeps", "cables", "loops", "plugs", "windows", "leads_needed", "power"):
            A[k] = list(A.get(k, [])) + list(extra.get(k, []))
        if extra.get("rods"):
            A["rods"] = extra["rods"]
        if extra.get("order"):
            A["order"] = dict(A.get("order") or {}, **extra["order"])
    tol = float(A.get("fit_tol_mm3", 0.5))
    t0 = time.time()
    lines = [p for p in a["parts"] if p.get("role") != "placeholder" and (p.get("id") or p["name"]) not in A.get("exclude", [])]
    stage_of = {}
    for k, p in enumerate(lines):                                  # a generated part on its prototype's line: placed only when its gates pass
        if not p.get("prototype"):
            continue
        i = p.get("id") or p["name"]; gen = p.get("part", i); st = MAKE.part_state(gen)
        if not st["own_ok"] or i in (_proto or ()):
            why = f"{gen}: {st['status']}" if not st["own_ok"] else f"{gen}: passes its own gates, fails the assembly check: {'; '.join(_proto[i][:2])}"
            lines[k] = dict(p, part=p["prototype"], mesh=f"parts/{p['prototype']}/part.stl")
            stage_of[i] = dict(src=p["prototype"], stage="prototype", why=why)
        else:
            stage_of[i] = dict(src=gen, stage="optimised", why=None)
    ids = [p.get("id") or p["name"] for p in lines]
    by = dict(zip(ids, lines))
    M, MM, skipped, rooms = {}, {}, [], {}
    for i, p in zip(ids, lines):
        try:
            sr = setup_room(p.get("part", i)) if not p.get("fit_mesh") else None
            if sr is not None:                                     # no mesh of its current setup: its setup's room stands for it
                T = pose_matrix(p.get("pose"))
                M[i] = sr[0].copy().apply_transform(T); MM[i] = sr[1].transform(T[:3, :].tolist()); rooms[i] = sr[2]
                continue
            m = load_mesh(p)
            if m is None:
                skipped.append(dict(part=i, why="no mesh")); continue
            M[i] = m; MM[i] = to_man(m)
        except Exception as e:
            skipped.append(dict(part=i, why=str(e)[:160])); M.pop(i, None)
    printed = {i for i in M if is_printed(by[i])}
    key = lambda x, y: tuple(sorted((x, y)))
    contacts = {key(c["a"], c["b"]): c for c in A.get("contacts", [])}
    mates = {key(c["a"], c["b"]): c for c in A.get("mates", [])}
    blame = {}

    def bad(part, what):
        if part in printed:
            blame.setdefault(part, []).append(what)

    # interference
    pairs = []
    have = [i for i in ids if i in M]
    for x in range(len(have)):
        for y in range(x + 1, len(have)):
            i, j = have[x], have[y]
            k = key(i, j)
            if i not in printed and j not in printed and k not in mates and k not in contacts:
                continue
            bi, bj = M[i].bounds, M[j].bounds
            if np.any(np.minimum(bi[1], bj[1]) <= np.maximum(bi[0], bj[0])):
                continue
            I = MM[i] ^ MM[j]; v = float(I.volume())
            if v <= 1e-3 and k not in contacts:
                continue
            c = contacts.get(k)
            lim = float(c["allow_mm3"]) if c else tol
            row = dict(a=i, b=j, mm3=round(v, 2), limit_mm3=lim, contact=c.get("why") if c else None, ok=bool(v <= lim))
            if not row["ok"] or v > tol:
                row["pieces"] = pieces(I)
            pairs.append(row)
            if not row["ok"]:
                bad(i, f"clashes with {j}: {v:.1f} mm3"); bad(j, f"clashes with {i}: {v:.1f} mm3")
    for k, c in contacts.items():
        if not any(key(r["a"], r["b"]) == k for r in pairs) and all(x in M for x in k):
            pairs.append(dict(a=k[0], b=k[1], mm3=0.0, limit_mm3=float(c["allow_mm3"]), contact=c.get("why"), ok=True))

    # mates
    mrows = []
    for k, c in mates.items():
        if not all(x in M for x in k):
            mrows.append(dict(a=c["a"], b=c["b"], fit=c.get("fit"), ok=False, why="a part has no mesh")); continue
        need = FIT.gap(c.get("fit", "slide"))
        I = MM[c["a"]] ^ MM[c["b"]]; v = float(I.volume())
        g = 0.0 if v > 1e-3 else float(MM[c["a"]].min_gap(MM[c["b"]], max(2.0, need + 1.0)))
        ok = (v <= tol and g >= need) if need >= 0 else True
        r = dict(a=c["a"], b=c["b"], fit=c.get("fit", "slide"), need_mm=need, gap_mm=round(g, 3), overlap_mm3=round(v, 2), ok=bool(ok), why=c.get("why"))
        if v > 1e-3:
            r["pieces"] = pieces(I)
        mrows.append(r)
        if not ok:
            msg = f"mate with {{}} ({r['fit']}): gap {g:.2f} mm, the fit table asks {need:.2f}" + (f", overlapping {v:.1f} mm3" if v > 1e-3 else "")
            bad(c["a"], msg.format(c["b"])); bad(c["b"], msg.format(c["a"]))

    # paths
    prow = []
    plist = sorted(A.get("paths", []), key=lambda p: p.get("order", 0))
    movers = {}                                                    # when each part goes in: its path's order, else the "order" map's, else 0 (first)
    import fnmatch
    for i in M:
        for pat, o in (A.get("order") or {}).items():
            if fnmatch.fnmatch(i, pat):
                movers[i] = o
    for p in plist:
        for r in [p["part"]] + list(p.get("with", [])):
            movers[r] = p.get("order", 0)
    rrows, own = riders(A)
    for f in A.get("fixed", []):                                   # a part made fast in place is there from its order on
        if "order" in f:
            own[f["part"]] = min(own.get(f["part"], 1e9), f["order"])
    for r in rrows:
        if not r["ok"]:
            bad(r["part"], f"{r['why']}"); bad(r["on"], f"{r['part']}: {r['why']}")
    for p in plist:
        nm = p["name"]; mv = p["part"]
        ride = [mv] + list(p.get("with", []))
        try:
            import manifold3d as mf
            if p.get("body") is not None:
                piece = PATHS.body(p)
            else:
                ms = [MM[r] for r in ride if r in MM]
                if p.get("min_body_mm3"):                       # leave out a part's small loose bodies (a screw drawn with it that goes in later)
                    ms = [b_ for m_ in ms for b_ in m_.decompose() if b_.volume() >= float(p["min_body_mm3"])]
                piece = mf.Manifold.batch_boolean(ms, mf.OpType.Add)
            Ts = PATHS.poses(p)
        except Exception as e:
            prow.append(dict(name=nm, part=mv, ok=False, why=f"sweep failed: {str(e)[:160]}")); bad(mv, f"path '{nm}': sweep failed"); continue
        g = FIT.gap(p.get("fit", "slide"))
        order = p.get("order", 0)
        placed = [i for i in M if i not in ride and i not in p.get("ignore", []) and movers.get(i, -1e9) < order]
        if p.get("against") is not None:                       # a step done in hand off the drone: only these are in its way
            placed = [i for i in p["against"] if i in M]
        for P in plist:                                        # a rider's own path: its carrier and the riders that went in before it are in its way
            if P is not p and mv in P.get("with", []) and order <= P.get("order", 0):
                placed += [i for i in [P["part"]] + list(P["with"]) if i in M and i not in ride and i not in placed and i not in p.get("ignore", [])
                           and (i == P["part"] or own.get(i, 1e9) < order)]
        into = set(p.get("into", []))
        Ps = [piece.transform(T[:3, :].tolist()) for T in Ts]
        BB = [np.asarray(q.bounding_box(), float) for q in Ps]
        lo = np.min([b_[:3] for b_ in BB], 0) - max(g, 0); hi = np.max([b_[3:] for b_ in BB], 0) + max(g, 0)
        blocked, tight = [], []
        for i in placed:
            bi = M[i].bounds
            if np.any(np.minimum(bi[1], hi) <= np.maximum(bi[0], lo)):
                continue
            rest = float((piece ^ MM[i]).volume())                 # what it shares with it seated is the interference check's
            worst, wk = 0.0, None
            near = [k for k, b_ in enumerate(BB) if not np.any(np.minimum(bi[1], b_[3:] + max(g, 0)) <= np.maximum(bi[0], b_[:3] - max(g, 0)))]
            for k in near:
                v = float((Ps[k] ^ MM[i]).volume()) - rest
                if v > worst:
                    worst, wk = v, k
            if worst > tol:
                blocked.append(dict(part=i, mm3=round(worst, 2), at_step=wk, of_steps=len(Ts), along=PATHS.step_label(p, wk),
                                    pieces=pieces(Ps[wk] ^ MM[i])))
                continue
            if g > 0 and rest <= 1e-3:                               # a joint touching at rest (a horn on its spline) has no gap to keep
                gmin, gk = 1e9, None
                for k in near:
                    if k == 0:
                        continue                                    # seated: resting on its stop is the seat, not the way in
                    d = float(Ps[k].min_gap(MM[i], g + 0.5))
                    if d < gmin:
                        gmin, gk = d, k
                if gk is not None and gmin < g:
                    tight.append(dict(part=i, gap_mm=round(gmin, 3), need_mm=g, at_step=gk, of_steps=len(Ts), along=PATHS.step_label(p, gk), into=i in into))
        ok = not blocked and not tight
        r = dict(name=nm, part=mv, order=order, fit=p.get("fit", "slide"), gap_mm=g, steps=len(Ts),
                 move={k: p[k] for k in ("turn", "moves", "out", "length_mm") if k in p}, into=sorted(into), blocked_by=blocked, tight=tight,
                 ok=bool(ok), why=p.get("why"))
        prow.append(r)
        for b_ in blocked:
            bad(b_["part"], f"blocks the path '{nm}' ({b_['mm3']:.1f} mm3 {b_['along']})"); bad(mv, f"path '{nm}' blocked by {b_['part']} ({b_['mm3']:.1f} mm3 {b_['along']})")
        for b_ in tight:
            bad(b_["part"], f"tight on the path '{nm}' (gap {b_['gap_mm']:.2f} of {g:.2f} {b_['along']})"); bad(mv, f"path '{nm}' tight on {b_['part']} (gap {b_['gap_mm']:.2f} of {g:.2f} {b_['along']})")

    # tools and hands
    first = {}                                                     # when each part is first in place: its earliest path (its own or its carrier's), else the "order" map's
    for i in M:
        for pat, o in (A.get("order") or {}).items():
            if fnmatch.fnmatch(i, pat):
                first[i] = o
    seen = set()
    for p in plist:
        for r in [p["part"]] + list(p.get("with", [])):
            first[r] = p.get("order", 0) if r not in seen else min(first[r], p.get("order", 0)); seen.add(r)
    frows = fasteners(A, M, MM, first, tol, bad, rooms)
    swrows = sweeps(A, M, MM, tol, bad)
    crows, lrows, plrows = cables(A, M, MM, first, tol, bad)
    rodrows, rod_gate, rod_method = rod_fit(A)
    winrows = windows(A)
    pwrows = power(A)
    rods_ok = (not rodrows) or (not rod_gate) or all(r["springs_in"] for r in rodrows) or bool(rod_method)

    ok = (all(r["ok"] for r in swrows) and all(r["ok"] for r in crows) and all(r["ok"] for r in lrows) and all(r["ok"] for r in plrows) and all(r["ok"] for r in winrows) and all(r["ok"] for r in pwrows) and rods_ok
          and all(r["ok"] for r in pairs) and all(r["ok"] for r in mrows) and all(r["ok"] for r in prow) and all(r["ok"] for r in rrows)
          and all(r["ok"] for r in frows))
    gate = not a.get("archived")                              # every live drone gates (design chat 15 Nov: project-wide); archived ones only report
    rep = dict(drone=drone, ok=bool(ok), gate=gate, fit_tol_mm3=tol, fit_table=FIT.table(), grow_mm=FIT.GROW, parts_checked=len(M), printed=sorted(printed),
               skipped=skipped, pairs=sorted(pairs, key=lambda r: (r["ok"], -r["mm3"])), mates=mrows, paths=prow, riders=rrows, fasteners=frows,
               sweeps=swrows, cables=crows, loops=lrows, plugs=plrows, windows=winrows, power=pwrows, rods=dict(rows=rodrows, method=rod_method, gate=rod_gate, ok=rods_ok),
               setup_room=rooms, tools_unchecked=bool(A.get("paths")) and not A.get("fasteners"),
               not_print_ready={k: v for k, v in sorted(blame.items())} if gate else {},
               would_block={} if gate else {k: v for k, v in sorted(blame.items())}, seconds=round(time.time() - t0, 1), placed=stage_of)
    back = {i: blame[i] for i, v in stage_of.items() if v["stage"] == "optimised" and i in blame}
    if back and _proto is None:                                    # the generated part does not go together: its prototype stays on the drone
        log(f"assembly {drone}: {', '.join(back)} fail the check placed; their prototypes stay")
        return run(drone, log, _proto=back)
    return rep


def summary(rep):
    L = [f"assembly {rep['drone']}: {'PASS' if rep['ok'] else 'FAIL'}{'' if rep.get('gate', True) else ' (report only: archived)'} "
         f"({rep['parts_checked']} parts, {rep['seconds']} s)"]
    for r in rep["pairs"]:
        if not r["ok"]:
            pc = r.get("pieces") or [{}]
            L.append(f"  CLASH {r['a']} x {r['b']}: {r['mm3']} mm3 (limit {r['limit_mm3']}), worst piece {pc[0].get('mm3')} mm3 at {pc[0].get('at')} "
                     f"depth {pc[0].get('depth_mm')}")
    for r in rep["mates"]:
        if not r["ok"]:
            L.append(f"  MATE  {r['a']} x {r['b']} ({r.get('fit')}): gap {r.get('gap_mm')} < {r.get('need_mm')}, overlap {r.get('overlap_mm3')} mm3")
    for r in rep["paths"]:
        if not r["ok"]:
            for b in r.get("blocked_by", []):
                pc = b["pieces"][0] if b["pieces"] else {}
                L.append(f"  PATH  '{r['name']}' ({r['part']}) blocked by {b['part']}: {b['mm3']} mm3 {b['along']}, at {pc.get('at')} depth {pc.get('depth_mm')}")
            for b in r.get("tight", []):
                L.append(f"  PATH  '{r['name']}' ({r['part']}) tight on {b['part']}: gap {b['gap_mm']} of {r['gap_mm']} {b['along']}")
            if r.get("why", "").startswith("sweep failed"):
                L.append(f"  PATH  '{r['name']}': {r['why']}")
    for r in rep.get("riders", []):
        if not r["ok"]:
            L.append(f"  RIDER {r['part']}: {r['why']}")
    for r in rep.get("fasteners", []):
        if not r["ok"]:
            for w in r["ways"]:
                for b in w["blocked_by"]:
                    L.append(f"  TOOL  '{r['name']}' ({r['part']}): {w['what']} along {[round(float(x), 2) for x in w['approach']]}, its {b['on']} in {b['part']}: "
                             f"{b['mm3']} mm3, {b['from_mm']} mm from the head, at {(b['pieces'] or [{}])[0].get('at')}")
                if not w["blocked_by"]:
                    L.append(f"  TOOL  '{r['name']}' ({r['part']}): {w.get('why')}")
    for r in rep.get("sweeps", []):
        for h in r["hits"]:
            L.append(f"  SWEEP '{r['name']}' through {h['part']}: {h['mm3']} mm3 at {(h['pieces'] or [{}])[0].get('at')}")
    for r in rep.get("cables", []):
        for b in r["bends"]:
            L.append(f"  CABLE '{r['name']}' (O{r['d_mm']:g}): corner {b['vertex']} ({b['turn_deg']} deg) needs {b['tangent_mm']} mm of straight route for {r['bend_k']:g} x O, has {b['room_mm']}")
        for h in r["hits"]:
            L.append(f"  CABLE '{r['name']}' (O{r['d_mm']:g}) runs through {h['part']}: {h['mm3']} mm3")
    for r in rep.get("loops", []):
        if not r["ok"]:
            L.append(f"  LOOP  '{r['name']}' (O{r['d_mm']:g}, {r['length_mm']:g} long): chord {r['chord_min']}..{r['chord_max']}, bend radius {r['radius_min']} of {r['radius_need']}"
                     + (", too short for its longest chord" if r.get("too_short") else "") + "".join(f", through {h['part']} ({h['mm3']} mm3 at nod {h['at_nod']:g})" for h in r["hits"]))
    for r in rep.get("plugs", []):
        for h in r["hits"]:
            L.append(f"  PLUG  '{r['name']}' blocked by {h['part']}: {h['mm3']} mm3 within {r['sweep_mm']} mm of its way out")
    for r in rep.get("windows", []):
        if not r["ok"]:
            L.append(f"  LEADS {r['name']}: " + (r.get("why") or f"{', '.join(r['leads'])} stack {r['stack_mm']} mm in a {r['w_mm']} x {r['h_mm']} opening"))
    for r in rep.get("power", []):
        if r.get("unknown"):
            L.append(f"  POWER {r['name']}: {r['load_a']} A against a rating nobody has read yet (needs the label)")
        elif not r["ok"]:
            L.append(f"  POWER {r['name']}: {r['load_a']} A of {r['supply_a']} A x {r['derate']:g} = {r['limit_a']} A ({', '.join(f'{n} {a:g}' for n, a, _ in r['loads'])})")
    for r in rep.get("cables", []):
        if r.get("short"):
            L.append(f"  LEAD  '{r['name']}': route {r['len_mm']} mm + {r['slack_mm']:g} of the {r['lead_mm']:g} the part brings")
        elif "lead_mm" in r and r["lead_mm"] is None:
            L.append(f"  LEAD  '{r['name']}': needs {r['needs_mm']} mm of lead (route {r['len_mm']} + {r['slack_mm']:g}); nobody has read the part's own")
    rd = rep.get("rods") or {}
    if rd.get("rows"):
        bad_ = [r for r in rd["rows"] if not r["springs_in"]]
        L.append(f"  RODS  {len(bad_)} of {len(rd['rows'])} rods cannot be sprung in (bowing strain over half the rod's cap: {max(r['strain_pct'] for r in rd['rows']):.2f} % at most, "
                 f"{min(r['strain_pct'] for r in rd['rows']):.2f} % least); method declared: {rd.get('method') or 'none'}" + ("" if rd.get("gate", True) else " (reported, not gated)"))
    for i, why in (rep.get("setup_room") or {}).items():
        L.append(f"  {i}: checked as its setup's room ({why})")
    n = sum(1 for r in rep["paths"] if r["ok"]); fr = rep.get("fasteners", [])
    L.append(f"  paths {n} / {len(rep['paths'])} clear, mates {sum(1 for r in rep['mates'] if r['ok'])} / {len(rep['mates'])}, "
             + (f"tools reach {sum(1 for r in fr if r['ok'])} / {len(fr)} fasteners, " if fr else "fasteners: none declared (tool access unchecked), " if rep.get("tools_unchecked") else "")
             + f"not print-ready: {', '.join(rep['not_print_ready']) or 'none'}")
    for s in rep["skipped"]:
        L.append(f"  skipped {s['part']}: {s['why']}")
    return "\n".join(L)


def write(rep):
    out = os.path.join(ROOT, "systems", f"{rep['drone']}.assembly_check.json")
    old = json.load(open(out)) if os.path.exists(out) else None
    strip = lambda r: {k: v for k, v in (r or {}).items() if k != "seconds"}
    if strip(old) != strip(rep):
        json.dump(rep, open(out, "w"), indent=1)
    for pid in rep["printed"]:
        src = (rep.get("placed") or {}).get(pid, {}).get("src", pid)
        rj = print_mesh.record(src)                            # result.json (generated), print.json (drawn: tools/make_parts.py)
        if not rj or not os.path.exists(rj):
            continue
        r = json.load(open(rj))
        v = dict(drone=rep["drone"], ok=pid not in rep["not_print_ready"], why=rep["not_print_ready"].get(pid, []))
        if r.get("assembly") != v:
            r["assembly"] = v
            json.dump(r, open(rj, "w"), indent=1)


def drones():
    out = []
    for f in sorted(os.listdir(os.path.join(ROOT, "systems"))):
        if f.endswith(".assembly.json"):
            a = json.load(open(os.path.join(ROOT, "systems", f)))
            if not a.get("archived"):   # check_only files (a bench kit) too
                out.append(f[:-len(".assembly.json")])
    return out


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    w = "--write" in argv; q = "--quiet" in argv
    names = [x for x in argv if not x.startswith("--")]
    if "--all" in argv:
        names = drones()
    fail = False
    for d in names:
        rep = run(d)
        print(summary(rep))
        if w:
            write(rep)
        fail |= rep.get("gate", True) and not rep["ok"]
    return 1 if fail else 0


if __name__ == "__main__":
    sys.exit(main())
