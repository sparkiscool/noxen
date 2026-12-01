"""Scout v5 lid, PROTOTYPE (1 Dec, drawn): the cover over the electronics, with the chassis' tub the closed box the arms root in (the
Overseer's two plates). A 2.0 PCTG plate on the walls' top (z 15.2..17.2, 5.0 under the props' swept band), three ears over the
chassis' outside bosses for 3 x M2 x 8 self-tappers (O2.4 holes, the fit table's screw; O1.6 pilots in the bosses, its tap), vent
slots 3 wide over the FC and the Radxa. Geometry: parts/scout_v5_lib.py lid(). It goes on before the cage's rods; with the cage on
it comes off aft, between the mast's legs (the assembly check sweeps both).
Hand calc (PCTG 45 MPa in-layer): a 50 N thumb on its middle over the FC bay, the plate a 40 wide strip between the side walls,
simply held: M = 50 x 40 / 4 = 500 N mm on the 44 long strip less its 4 slots (32 x 2.0^2 / 6 = 21 mm3): 23 MPa. Margin 1.9.
Print: flat, top face down, no supports, 0.2 layers, 100 % infill; ~1 h E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import lid, tm, save, laid                                  # noqa: E402

if __name__ == "__main__":
    t = tm(lid())
    sys.exit(0 if save("scout_v5_lid", laid(t), t, "flat, no supports, ~1 h") == "PASS" else 1)
