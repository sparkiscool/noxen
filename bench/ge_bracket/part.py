"""Benchmark: GE jet engine bracket (GE / GrabCAD challenge 2013; Carter et al. 2014, ASME IDETC DETC2014-34813).

The challenge's own interface and four load cases on an approximate envelope (the CAD file sits behind a GrabCAD sign-in):
178 x 108 x 63 mm, four bolt pads on the base, a clevis with a 19 mm pin at one end. Loads as in the brief (8000 lbf up,
8500 lbf along, 9500 lbf at 42 deg from vertical, 5000 lbf-in torsion), scaled 1/80 for PCTG instead of Ti-6Al-4V.
Generated volume 75 cm3, about the winning design's (327 g of Ti-6Al-4V).
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bench_lib import box, cyl_y, cyl_z
from topo.part import Part

LX, LY, LZ = 178.0, 108.0, 63.0
BOLTS = [(16.0, 16.0), (16.0, LY - 16.0), (96.0, 16.0), (96.0, LY - 16.0)]
PX, PZ, PR = 150.0, 44.0, 9.5            # pin axis along y
LUGS = [(22.0, 40.0), (68.0, 86.0)]      # lug y spans
S = 1.0 / 80.0
LBF = 4.448
SPEC = dict(h=3.0, gen_cm3=75.0, max_worst=1.0)


def setup(h):
    pads = [cyl_z(0, 8, x, y, 12.0) for x, y in BOLTS]
    lugs = [cyl_y(y0, y1, PX, PZ, 17.0) for y0, y1 in LUGS]       # 7.5 mm wall round the pin
    drawn = pads[0]
    for q in pads[1:] + lugs:
        drawn += q
    cuts = cyl_y(-1, LY + 1, PX, PZ, PR)
    for x, y in BOLTS:
        cuts += cyl_z(-1, 9, x, y, 5.0) + cyl_z(8, LZ + 1, x, y, 11.0)        # bolt + socket wrench access from above
    cuts += box(PX - 28, LX + 1, LUGS[0][1], LUGS[1][0], PZ - 22, LZ + 1)     # the clevis slot the mating lug sits in
    env = box(0, LX, 0, LY, 0, LZ)
    p = Part("ge_bracket", h, drawn, cuts, env, build="+z", material="PCTG")
    sup = None
    for x, y in BOLTS:
        s = cyl_z(-1, 0.6 * h, x, y, 12.0)
        sup = s if sup is None else sup + s
    p.support("default", sup)
    lug = lugs[0] + lugs[1]
    a = np.radians(42.0)
    p.load("vertical 8000 lbf (scaled)", lug, (0, 0, 8000 * LBF * S), cls="flight")
    p.load("horizontal 8500 lbf (scaled)", lug, (8500 * LBF * S, 0, 0), cls="flight")
    p.load("42 deg 9500 lbf (scaled)", lug, (9500 * LBF * S * np.sin(a), 0, 9500 * LBF * S * np.cos(a)), cls="flight")
    f = 5000 * 0.113 * S / (2 * 0.023)        # 5000 lbf-in about x as two opposite pushes on the lugs, 23 mm off centre
    p.load_multi("torsion 5000 lbf-in (scaled)", [(lugs[0], (0, 0, f)), (lugs[1], (0, 0, -f))], cls="flight")
    return p
