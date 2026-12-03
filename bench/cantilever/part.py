"""Benchmark: short cantilever (Bendsoe & Sigmund 2003, ch. 1; top3d, Liu & Tovar 2014), 2:1 plate, 20 mm thick.

100 x 50 mm, the left edge clamped to a wall (a 3 mm drawn mounting plate), one load at the middle of the free edge.
The known answer is a Michell-type truss. 25 % of the box by volume.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bench_lib import box, NONE
from topo.part import Part

L, H, T = 100.0, 50.0, 20.0
SPEC = dict(h=1.5, gen_cm3=0.25 * L * H * T / 1000.0 - 3.6, max_worst=1.0)


def setup(h):
    wall, pad = box(0, 3, 0, H, 0, T), box(L - 6, L, H / 2 - 3, H / 2 + 3, 0, T)
    p = Part("cantilever", h, wall + pad, NONE, box(0, L, 0, H, 0, T), build="+z", material="PCTG")
    p.support("default", box(-1, 0.6 * h, 0, H, 0, T))
    p.load("tip load 250 N down", pad, (0, -250.0, 0), cls="flight")
    return p
