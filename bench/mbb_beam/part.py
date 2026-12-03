"""Benchmark: MBB beam (Olhoff, Bendsoe & Rasmussen 1991; Sigmund 2001 "99-line" code), full span, as a 10 mm slab.

180 x 30 mm, simply supported at the two bottom corners (pin left, roller right), one load at mid-span on top.
Printed flat (+z), layers in the beam's plane. 40 % of the box by volume, the classic range (99-line: 50 %).
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bench_lib import box, free_dofs, NONE
from topo.part import Part

L, H, T = 180.0, 30.0, 10.0
SPEC = dict(h=1.25, gen_cm3=0.40 * L * H * T / 1000.0 - 0.9, max_worst=1.0)


def setup(h):
    left, right, top = box(0, 10, 0, 3, 0, T), box(L - 10, L, 0, 3, 0, T), box(L / 2 - 5, L / 2 + 5, H - 3, H, 0, T)
    drawn = left + right + top
    p = Part("mbb_beam", h, drawn, NONE, box(0, L, 0, H, 0, T), build="+z", material="PCTG")
    p.support("default", box(0, 10, -1, 0.6 * h, 0, T) + box(L - 10, L, -1, 0.6 * h, 0, T))
    nd = p.nodes_of(p.elems(box(L - 10, L, -1, 0.6 * h, 0, T)))
    p.supports["default"][nd, 0] = False            # the right support is a roller: free along the span
    p.load("mid-span load 150 N down", top, (0, -150.0, 0), cls="flight")
    return p
