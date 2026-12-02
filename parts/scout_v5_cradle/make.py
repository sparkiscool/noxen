"""Scout v5 camera cradle, PROTOTYPE (1 Dec, drawn): the 29 Nov compact cradle (uncommitted head_compact worktree) as it was drawn, on the
v5 head (parts/scout_v5_head_lib.py). Holds the Arducam 12MP AF camera in its metal case (36 square, 12..18 deep) and nods -20..+45 deg
on the SG90's horn (+y) and the idler screw (-y); 41.3 wide.
  Rails: a 2.2 wall each side of the case, 16 long from its back, 3 mm returns over its top and bottom edges, a strip across the top at
    its back end and a 5.5 x 5.2 rear beam tie them; the case slides in from the FRONT until its back meets the rear lip, its own side
    screws clamp it through a 3.4 slot along each rail.
  +y arm, 3.9 thick: the horn's arm in a 1.0 x 7.6 channel open at the bottom edge (the cradle drops onto the horn), a slot for the
    horn's centre screw head and a 2.4 slot for two small screws from outside into the horn's holes, their heads 0.9 sunk.
  Stop lug on the +y arm's inner face: lands flat on the saddle's front lug at nod -23 and on its back lug at +48 (3 past each end).
  -y arm, a 3.0 plate with an O11 boss: the idler's M3 x 8 cap screw cuts its thread in a 2.6 pilot (the fit table's tap), its end
    turning in the saddle's 3.3 bore.
Hand calc (PCTG 45 MPa in-layer, ~20 across; topo/material.py):
  - SG90 stall 0.18 N m through the horn: 15 N on the channel's flanks and two screws: bearing < 1 MPa. Margin > 20.
  - 35 g crash of the camera (45 g): 15.4 N at the case's middle, 23 ahead of the axis, half an arm: 7.7 x 23 = 177 N mm on the -y arm's
    3.0 x 30 section: 0.4 MPa. Margin > 100.
  - the stops: 35 g on the camera and cradle is 400 N mm about the axis (2.2 x the SG90's stall), on the lug at r 7.65: 52 N. Bearing on
    the 2.2 x 2.05 face it shares with the saddle's lug: 11.6 MPa in-layer: margin 3.9. The lug as a 2.9 stub, 100 N mm on its
    5.5 x 7 root across the layers: 2.8 MPa. Margin 7.
  - handling: a 20 N finger on the lens, 33 ahead of the axis: 330 N mm an arm on 3.0 x 30^2 / 6: 0.7 MPa. Margin > 50. Sideways on a
    rail's front end, 16 out: 320 N mm on a 2.2 x 41 wall: 9.7 MPa in-layer. Margin 4.6 (the case, once in, carries it).
Print: on its +y face (the horn's side) flat on the bed: the arms' and rails' bending is in their layers; tree supports under the -y
rail and arm (37 up); the repo's print profile (print/profiles: 0.12 layers, 3 walls, 100 % infill, solid as the stress test rates it; the sliced file is what prints, whatever a queue line says) (E ~1 h)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "parts"))
import numpy as np, trimesh                                                                     # noqa: E402
from parts.scout_v5_head_lib import (S, box, U, ycyl, to_tm, man, place, stop_local, SI, SO, R0, RAIL, RING, LIP, ARM_P, ARM_M, CH, CHW, Y_ARM,   # noqa: E402
                                     TAP3, PCTG)
from topo import fit as FIT                                                                    # noqa: E402

BEAM = 5.5                                                                                      # the top rear lip's depth behind the case (r 17.7 off the axis at the least: outside the SG90's tab, 13.2)
HUB_R = 6.5                                                                                     # the arms' round end on the axis
SLOT = (R0 + 1.5, R0 + RAIL - 2.0)                                                              # the side screws' slots along x


def _arm(y0, y1, pts):
    """an arm: the convex outline `pts` (x, z) and the round end on the axis, from y0 to y1"""
    ring = [(HUB_R * np.cos(a), HUB_R * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 49)[:-1]]
    return man(trimesh.convex.convex_hull(np.array([[x, y, z] for (x, z) in list(pts) + ring for y in (y0, y1)])))


def cradle_local():
    """the cradle in its own frame (the axis at the origin), as a manifold"""
    x1 = R0 + RAIL
    solid = [box(R0, x1, s * SI if s > 0 else -SO, SO if s > 0 else -SI, -SO, SO) for s in (1, -1)]                       # the side rails
    solid += [box(R0, x1, *((SI - LIP, SO) if sy > 0 else (-SO, -SI + LIP)), *((SI, SO) if sz > 0 else (-SO, -SI)))       # their returns over the case's edges
              for sy in (1, -1) for sz in (1, -1)]
    solid += [box(R0, R0 + RING, -SO, SO, SI, SO),                                                                        # the tie across the case's top at its back end
              box(R0 - BEAM, R0, -SO, SO, SI - LIP, SO)]                                                                   # the rear lip across the top: the beam that ties the two sides
    solid += [box(R0 - 2.2, R0, *((SI - LIP, SO) if sy > 0 else (-SO, -SI + LIP)), -SO, SO) for sy in (1, -1)]            #   and down both sides
    solid += [_arm(SO - ARM_P, SO, [(-5.0, 19.5), (R0, SO), (R0, -10.0)]),                                                # the +y arm: the horn's
              _arm(-SO, -SO + ARM_M, [(R0, SO), (R0, -10.0)]), ycyl(0, 0, 5.5, -SO, Y_ARM)]                               # the -y arm and its boss: the idler's
    a = SO - ARM_P
    cuts = [box(R0, 80.0, -SI, SI, -SI, SI)]                                                                              # the case's lane, in from the front
    for s in (1, -1):
        cuts.append(box(SLOT[0], SLOT[1], *((SI - 1, SO + 1) if s > 0 else (-SO - 1, -SI + 1)), -1.7, 1.7))               # the side screw's slot
    cuts += [box(-CHW / 2, CHW / 2, a - 1, a + CH, -14.0, 17.5),                                                          # the horn's channel, open at the bottom edge
             box(-2.6, 2.6, a - 1, SO + 1, -14.0, 0.0), ycyl(0, 0, 2.6, a - 1, SO + 1),                                   # its centre screw's head, in from the bottom edge
             box(-FIT.across(2.0, "screw") / 2, FIT.across(2.0, "screw") / 2, a - 1, SO + 1, 8.5, 15.5),                  # the horn screws' slot (2.4), from outside
             box(-2.1, 2.1, SO - 0.9, SO + 1, 8.0, 16.0),                                                                 # their heads, 0.9 sunk
             ycyl(0, 0, TAP3 / 2, -SO - 1, Y_ARM + 1), ycyl(0, 0, 3.0, -SO - 1, -SO + 3.1)]                               # the idler's pilot and its head's counterbore
    lane = box(-CHW / 2 - 0.3, CHW / 2 + 0.3, a - 1.5 - 0.3, SO, -14.0, 17.5)                                             # the horn's arm and 0.3: with the nod ending at +45 the lug's wedge spans it
    return U(solid) - U(cuts) + (stop_local() - lane)                                                                             # the stop lug, after the cuts: it stands clear of the channel


if __name__ == "__main__":
    c = cradle_local()
    drone = to_tm(place(c, np.degrees(S.TILT)))
    pr = to_tm(c); pr.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])); pr.apply_translation(-pr.bounds[0])   # +y face on the bed
    from parts.scout_v5_lib import save                                                    # noqa: E402
    res = save("scout_v5_cradle", pr, drone, "+y face (the horn's side) down, tree supports under the -y rail and arm, solid (100 % infill, print profile), ~1 h")
    sys.exit(0 if res == "PASS" else 1)
