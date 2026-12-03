"""Benchmark: 3D bridge under a deck load (Beckers 1999; Aage, Andreassen, Lazarov & Sigmund 2017 Nature 550:84 at small scale).

160 x 40 x 40 mm. A 3 mm drawn deck on top carries a uniform 400 N down; the four bottom corners are pinned (12 x 12 mm pads).
12 % of the space under the deck by volume. The known answer is an arch with hangers.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bench_lib import box, NONE
from topo.part import Part

L, W, H = 160.0, 40.0, 40.0
SPEC = dict(h=2.0, gen_cm3=0.12 * L * W * (H - 3) / 1000.0, max_worst=1.0)
CORNERS = [(0, 12, 0, 12), (L - 12, L, 0, 12), (0, 12, W - 12, W), (L - 12, L, W - 12, W)]


def setup(h):
    deck = box(0, L, 0, W, H - 3, H)
    pads = [box(x0, x1, y0, y1, 0, 3) for x0, x1, y0, y1 in CORNERS]
    drawn = deck
    for q in pads:
        drawn += q
    p = Part("bridge_3d", h, drawn, NONE, box(0, L, 0, W, 0, H), build="+z", material="PCTG")
    sup = None
    for x0, x1, y0, y1 in CORNERS:
        s = box(x0, x1, y0, y1, -1, 0.6 * h)
        sup = s if sup is None else sup + s
    p.support("default", sup)
    p.load("deck load 400 N down", deck, (0, 0, -400.0), cls="flight")
    return p
