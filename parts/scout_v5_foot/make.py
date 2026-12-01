"""Scout v5 foot, PROTOTYPE (1 Dec, drawn): one TPU 95A pad, 12 x 6.9 x 9, printed 4 x, glued (CA) under each bottom corner of the keel:
the soles at z -51.7, 3.5 under the nose node's collar, so the Scout stands on its feet. Geometry: parts/scout_v5_lib.py foot();
part.stl draws the four in place (tools/scout_v5_shape.py feet()).
Hand calc: landing 6 g x 0.62 kg on four: 9.2 N on 83 mm2 = 0.11 MPa; TPU 95A (E ~26 MPa) squashes 0.04 mm. Margin > 50.
Print: flat, no supports, 0.2 layers, 100 % infill, TPU 95A; 4 x, ~10 min each E."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, ROOT)
from parts.scout_v5_lib import foot, tm, save, S, TPU                               # noqa: E402

if __name__ == "__main__":
    pr = tm(foot())
    sys.exit(0 if save("scout_v5_foot", pr, tm(S.feet()), "TPU 95A, flat, 4 x", grams=pr.volume / 1000 * TPU) == "PASS" else 1)
