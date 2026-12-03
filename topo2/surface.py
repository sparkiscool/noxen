"""topo2's surface: the original engine's organic build (topo.build._organic_surface) with the generated region's
distance field smoothed before the iso-surface, so the part reads as one smooth bone-like body with no grid-cell lumps.

Lumps and dimples on the built parts are one grid cell wide (1.25 to 3 mm): the iso-surface follows the filtered
density, cubic-interpolated between cell centres, and every cell-to-cell wobble in it shows on the skin. The fix is
the standard one for density-based results (smooth the level-set function, then extract: Swierstra et al. 2020,
SMO 62:1009; Vogiatzis et al. 2018, Int J Adv Manuf Technol; Liu et al. 2018, SMO 57:2457), done here as a Gaussian of
the signed distance (a short mean-curvature flow), with the mass held by the existing volume bisection and the mesh
then Taubin-smoothed (Taubin 1995, SIGGRAPH). The drawn interfaces stay exact (assemble() cuts them after).

    topo2.run patches it in (topo.build._organic_surface = organic_surface) unless --smooth 0.
"""
import time
import numpy as np
from scipy import ndimage as ndi
from topo.build import _fmm, _mask_dist, skin_field, _smin, _smax
from topo.part import voxelise, tm

SMOOTH_CELLS = 0.6        # Gaussian sigma of the distance-field smoothing, in grid cells (h)
SMOOTH_MM = None          # or a fixed sigma in mm
TAUBIN_ITERS = 6      # as his build; 16 left streaks on flat faces in the L-bracket test

def organic_surface(layout, xf, axes, p, up, clip_margin, t0, log, taubin_iters=None):
    """one smooth field: the generated region (eta_n level set of the filtered field, redistanced from the continuous
    field, held clip_margin inside env - cuts with a rounded fillet) smooth-unioned with the functional skins
    (fillet_mm), the skins' free rims rounded by skin_round_mm (a morphological opening); the skins run 1 mm into the
    cuts and past the envelope so the exact booleans in assemble() cut the holes and contact faces flat and true."""
    import trimesh
    from skimage import measure
    part, s = layout.part, layout.s
    eta_n = s.eta[1]
    band = 2.0 * max(s.fillet_mm, s.skin_round_mm, clip_margin) + 4.0 * p + 2.0
    d_gen = -_fmm(xf - eta_n, p, band)                                     # > 0 outside the generated material
    del xf
    sm = SMOOTH_MM if SMOOTH_MM is not None else SMOOTH_CELLS * part.h
    if sm > 0:
        # topo2: smooth the generated part's distance field before the iso-surface. A Gaussian of a signed distance is
        # a short mean-curvature flow (it moves each point of the surface by about sigma^2 x its curvature / 2): it
        # irons out bumps and dimples a grid cell wide and leaves members, fillets and joints, which bend over many
        # cells, nearly where they were. The flow shrinks convex members a little; the volume bisection below puts
        # that volume back with one level offset, so the part keeps the optimised mass.
        d_gen = ndi.gaussian_filter(d_gen, sm / p, mode="nearest")
    A = voxelise(tm(part.env_m - part.cuts_m), *axes)
    d_off = clip_margin - _mask_dist(A, p, band)                          # > 0 within clip_margin of a keep-out
    K, C, O = skin_field(part, axes, p, s.skin_mm)
    Kx = K | ((C | O) & (ndi.distance_transform_edt(~K) * p <= 1.0))
    r = s.skin_round_mm
    # the part of the skin the function check holds to: all of it but the free rim that the rounding may take
    Kc = K & (ndi.distance_transform_edt(K | C | O) * p > r + p) if r > 0 else K
    del C, O
    d_skin = -_mask_dist(Kx, p, band)
    del Kx
    if r > 0:                                                             # opening: round the skins' free convex rims
        d_skin = -_fmm(-(d_skin + r), p, band) - r
    # the build keeps the layout's volume: one level offset t (mm) of the generated field before it is held off the
    # keep-outs (edge rounded, not creased), so the clip, the rounding and the fillets neither thin nor fatten the
    # optimised design (organic-v2: -6 % without it)
    target = float(layout.result["rho_n"].sum()) * part.h ** 3
    field = lambda t: _smin(_smax(d_gen - t, d_off, 2.0 * clip_margin), d_skin, s.fillet_mm)
    vol = lambda t: float(((field(t) < 0) & A).sum()) * p ** 3
    lo_t, hi_t = -1.0, 1.5
    if vol(lo_t) > target:
        t = lo_t
    elif vol(hi_t) < target:
        t = hi_t
    else:
        for _ in range(18):
            t = 0.5 * (lo_t + hi_t)
            lo_t, hi_t = (t, hi_t) if vol(t) < target else (lo_t, t)
        t = 0.5 * (lo_t + hi_t)
    d = field(t)
    vt = float(((d < 0) & A).sum()) * p ** 3
    del d_gen, d_skin, d_off, A
    F = np.pad(-d, 1, constant_values=-band)
    del d
    # samples exactly on the level give degenerate marching-cubes faces; Taubin then pulls spikes off them through
    # the keep-out margin and the exact cut leaves voxel slivers (holder organic-v2: 27 shells, 5 voxel bodies)
    F[np.abs(F) < 1e-4] = -1e-4
    gen_vox = float((F > 0).sum()) * p ** 3
    v, fc, _, _ = measure.marching_cubes(F.astype(np.float32), 0.0, spacing=(p, p, p))
    del F
    o = np.asarray(part.origin)
    v += o - p / 2.0 + np.array([1.1e-4, 0.7e-4, 0.9e-4])
    mesh = trimesh.Trimesh(v, fc, process=True)
    if mesh.volume < 0:
        mesh.invert()
    it = TAUBIN_ITERS if taubin_iters is None else taubin_iters
    if it:
        # Taubin (1995) lambda|mu: a low-pass filter on the mesh that does not shrink it, for the facet noise marching
        # cubes leaves under a cell
        trimesh.smoothing.filter_taubin(mesh, lamb=0.5, nu=0.53, iterations=it)
    layout._skin_fine = (Kc, axes, p)
    log(f"build: organic surface at pitch {p:.3f} mm (x{up}), skins {K.sum() * p ** 3 / 1000:.2f} cm3, field "
        f"{gen_vox / 1000:.2f} cm3, in env - cuts {vt / 1000:.2f} cm3 (layout {target / 1000:.2f}, level offset {t:+.3f} mm), "
        f"fillet {s.fillet_mm} mm, rims {r} mm, smoothed {sm:.2f} mm + Taubin x{it}, mesh {len(mesh.faces):,} faces, "
        f"{time.time() - t0:.0f} s")
    return mesh
