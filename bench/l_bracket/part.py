"""Benchmark: L-bracket (Le, Norato, Bruns, Ha & Tortorelli 2010, SMO 41:605; Holmberg et al. 2013), the standard stress case.

100 x 100 mm L with a 60 x 60 corner removed, 10 mm thick. Clamped along the top of the upright, a load at the tip of the arm.
The re-entrant corner is a stress singularity in the full design: a good optimiser rounds it off. 35 % of the L by volume.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bench_lib import box, NONE
from topo.part import Part

A, B, T = 100.0, 40.0, 10.0
SPEC = dict(h=1.25, gen_cm3=0.35 * (A * B * 2 - B * B) * T / 1000.0 - 1.0, max_worst=1.0)


def setup(h):
    env = box(0, B, 0, A, 0, T) + box(0, A, 0, B, 0, T)
    clamp, pad = box(0, B, A - 3, A, 0, T), box(A - 8, A, B - 8, B, 0, T)
    p = Part("l_bracket", h, clamp + pad, NONE, env, build="+z", material="PCTG")
    p.support("default", box(0, B, A - 0.6 * h, A + 1, 0, T))
    p.load("tip load 80 N down", pad, (0, -80.0, 0), cls="flight")
    return p
