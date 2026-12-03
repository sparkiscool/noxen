"""Shared shapes for the standard benchmark problems in bench/ (textbook cases for judging the engine, not drone parts).

Every benchmark is the textbook problem built at a printable mm scale in PCTG, with small drawn pads where the textbook
puts a point load or a pin (a point load on a voxel grid is a stress singularity, and both engines see the same pads).
"""
import manifold3d as mf


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_x(x0, x1, y, z, r, n=48):
    """cylinder along x"""
    return mf.Manifold.cylinder(x1 - x0, r, r, n).rotate([0, 90, 0]).translate([x0, y, z])


def cyl_y(y0, y1, x, z, r, n=48):
    """cylinder along y"""
    return mf.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_z(z0, z1, x, y, r, n=48):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def free_dofs(part, name, keep):
    """turn a full fix into a roller: keep only the listed axes fixed (0 x, 1 y, 2 z) on support `name`"""
    fx = part.supports[name]
    for a in range(3):
        if a not in keep:
            fx[:, a] = False


NONE = box(1e4, 1e4 + 1, 1e4, 1e4 + 1, 1e4, 1e4 + 1)      # an empty cut far away (the Part wants a manifold)
