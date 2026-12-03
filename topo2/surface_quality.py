"""Surface quality of a built part: how lumpy its free (generated) skin is, one number per mesh (lower = smoother).

    python -m topo2.surface_quality part.stl [more.stl ...]

lumpiness: the area-weighted RMS of how much the mean curvature H wobbles about its own average over r_mm (4 mm), seen at fine_mm (1 mm),
in 1/m (1000 x 1/mm). A smooth bone-like surface bends slowly: a tube, a fillet or a saddle has an H that drifts
gently, so it reads near 0 however curved it is. A lump, dimple, ridge or voxel step a grid cell wide flips H up and
down within a few mm and reads high. H is the cotangent-Laplacian mean curvature. Given the part (compare.py), the
surface within 1.5 mm of a drawn body or a cut (exact holes, contact faces and their edges) is left out, so only
the surface the engine shaped counts. lumpy_pct: the share of that area where the wobble is over 0.05 /mm.
"""
import sys
import numpy as np
import scipy.sparse as sp
import trimesh
from scipy import ndimage as ndi


def _cotan_H(v, f):
    """signed mean curvature per vertex (1/mm) from the cotangent Laplacian with mixed (barycentric) areas"""
    n = len(v)
    L = sp.csr_matrix((n, n))
    rows, cols, vals = [], [], []
    for k in range(3):
        i, j, o = f[:, k], f[:, (k + 1) % 3], f[:, (k + 2) % 3]
        e1, e2 = v[i] - v[o], v[j] - v[o]
        cot = (e1 * e2).sum(1) / (np.linalg.norm(np.cross(e1, e2), axis=1) + 1e-12)
        cot = np.clip(cot, -50, 50)
        rows += [i, j]; cols += [j, i]; vals += [0.5 * cot, 0.5 * cot]
    W = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
    L = W - sp.diags(np.asarray(W.sum(1)).ravel())
    A = np.zeros(n)
    fa = 0.5 * np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1)
    np.add.at(A, f.ravel(), np.repeat(fa / 3.0, 3))
    Hn = (L @ v) / (2.0 * A[:, None] + 1e-12)
    return Hn, A


def lumpiness(mesh, part=None, passes=60, pre=3, edge_mm=1.5, lump_um=20.0):
    """bump height on the free generated surface, in micrometres RMS (lower = smoother).

    The mesh is low-passed twice with Taubin's lambda|mu filter (no shrink): `pre` passes drop the facet noise of the
    triangles, `passes` passes also iron out lumps a few mm across. The bump height of each vertex is how far the first
    sits off the second along the normal. Only the free surface counts: vertices more than edge_mm + h/2 from the
    drawn interfaces, the cuts and the envelope (those are flat on purpose). Checked on the L-bracket against renders:
    it ranks dimpled > smooth the same way the eye does, where a mean-curvature version did not."""
    import trimesh
    m = mesh
    v = np.asarray(m.vertices)
    keep = np.ones(len(v), bool)
    if part is not None:
        fixed = (part.solid | part.void).reshape(part.shape)
        d = ndi.distance_transform_edt(~fixed) * part.h
        idx = np.clip(np.floor((v - np.asarray(part.origin)) / part.h).astype(int), 0, np.array(part.shape) - 1)
        keep = d[idx[:, 0], idx[:, 1], idx[:, 2]] > edge_mm + 0.5 * part.h
    fine = m.copy()
    trimesh.smoothing.filter_taubin(fine, lamb=0.5, nu=0.53, iterations=pre)
    coarse = fine.copy()
    trimesh.smoothing.filter_taubin(coarse, lamb=0.5, nu=0.53, iterations=passes)
    bump = np.einsum("ij,ij->i", np.asarray(fine.vertices) - np.asarray(coarse.vertices), np.asarray(coarse.vertex_normals))
    A = np.zeros(len(v))
    np.add.at(A, np.asarray(m.faces).ravel(), np.repeat(np.asarray(m.area_faces) / 3.0, 3))
    w = A * keep
    w = w / w.sum()
    return dict(lumpiness=round(float(1000 * np.sqrt((w * bump ** 2).sum())), 1),
                lumpy_pct=round(float(100 * w[np.abs(bump) * 1000 > lump_um].sum()), 2), area_mm2=round(float((A * keep).sum())))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("meshes", nargs="+")
    ap.add_argument("--part", help="part folder: leave its drawn interfaces and cuts out")
    a = ap.parse_args()
    part = None
    if a.part:
        import topo.run as R
        spec = R.load_part_dir(a.part)
        part = spec["setup"](spec["h"])
    for fn in a.meshes:
        print(fn, lumpiness(trimesh.load(fn, force="mesh"), part), flush=True)
