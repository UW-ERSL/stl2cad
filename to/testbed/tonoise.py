"""TO-like versions of an exact part: the chain a density-based TO result goes through before it is an STL.

  1. Element densities: the part's volume fraction in each element of a grid of size e (supersampled 3^3).
  2. Density filter: a Gaussian of sigma x e, normalized within the domain (a TO filter does not erode the part
     where it meets the domain boundary), densities outside the domain 0.
  3. Isosurface at level iso (marching cubes): iso < 0.5 grows the part, iso > 0.5 shrinks it.
  4. Taubin smoothing (taubin iterations), as TO exports do.
  5. Density noise: a random field smoothed over one element, std `noise` in density units, added after the
     filter (TO densities vary at the element scale; independent vertex noise folds the surface, which a TO
     export does not).
  6. Debris: islands (small balls outside the part, each debris x the part volume) and pinholes (small voids
     inside thick regions), n_debris of each.

The element grid fills the domain's box exactly (per-axis sizes near e). The element size is set from the part's
thinnest member: e = t_min / per_t (per_t elements across it; a TO
filter does not leave members thinner than about two elements). t_min: see thinnest().

  to_like(dom_tris, part_tris, per_t=3, sigma=0.8, iso=0.5, taubin=10, noise=0.1, n_debris=0, debris=1e-3, seed=0)
  -> triangles (n, 3, 3) in the part's coordinates.
"""
import math, os, sys
import numpy as np
from scipy import ndimage as ndi

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import analyze


def thinnest(dom, part, res=250):
    """25th percentile of the medial thickness 2 r of the part (fine grid; ridge points at least 2 voxels deep:
    points next to the surface are spurious)."""
    p = np.vstack([dom.reshape(-1, 3), part.reshape(-1, 3)])
    lo, hi = p.min(0), p.max(0)
    h = np.linalg.norm(hi - lo) / res
    lo = lo - 2 * h
    shape = tuple(int(x) for x in np.ceil((hi + 2 * h - lo) / h))
    V, _ = analyze.voxelize(part, lo, shape, h)
    DT = ndi.distance_transform_edt(np.pad(V, 1))[1:-1, 1:-1, 1:-1]
    ridge = V & (DT >= ndi.maximum_filter(DT, 3) - 0.5) & (DT >= 2.0)
    return float(np.percentile(2 * DT[ridge] * h, 25))


def to_like(dom, part, per_t=3.0, sigma=0.8, iso=0.5, taubin=10, noise=0.1, n_debris=0, debris=1e-3, seed=0,
            t_min=None):
    import trimesh
    from skimage.measure import marching_cubes
    rng = np.random.default_rng(seed)
    t_min = t_min or thinnest(dom, part)
    e0 = t_min / per_t
    # the element grid fills the domain's box exactly (a TO mesh fills its domain): per-axis element size
    dlo, dhi = dom.reshape(-1, 3).min(0), dom.reshape(-1, 3).max(0)
    ne = np.maximum(np.round((dhi - dlo) / e0).astype(int), 1)
    ev = (dhi - dlo) / ne
    P = 3                                                       # pad elements outside the domain's box
    lo = dlo - P * ev
    shape = tuple(int(x) for x in ne + 2 * P)
    e = float(np.mean(ev))
    # 1. element densities (3^3 supersampling) and the domain's elements, in element units
    s = 3
    fine = tuple(n * s for n in shape)
    Vf, _ = analyze.voxelize((part - lo) / ev, np.zeros(3), fine, 1.0 / s)
    Df, _ = analyze.voxelize((dom - lo) / ev, np.zeros(3), fine, 1.0 / s)
    rho = Vf.reshape(shape[0], s, shape[1], s, shape[2], s).mean((1, 3, 5))
    Dm = Df.reshape(shape[0], s, shape[1], s, shape[2], s).mean((1, 3, 5)) >= 0.5
    # 6b. pinholes: small voids in thick regions (before the filter, as a TO would leave them)
    vol = float(Vf.sum()) * float(np.prod(ev)) / s ** 3
    if n_debris:
        DT = ndi.distance_transform_edt(rho >= 0.5)
        cand = np.argwhere(DT >= 3)
        rb = max(1.0, (debris * vol * 3 / (4 * math.pi)) ** (1 / 3) / e)
        g = np.indices(shape).reshape(3, -1).T
        for c in cand[rng.choice(len(cand), min(n_debris, len(cand)), replace=False)] if len(cand) else []:
            m = (np.sum((g - c) ** 2, 1) <= rb * rb).reshape(shape)
            rho[m] = 0.0
    # 2. density filter, normalized within the domain
    D = Dm.astype(float)
    num = ndi.gaussian_filter(rho * D, sigma)
    den = ndi.gaussian_filter(D, sigma)
    rf = np.where(Dm, num / np.maximum(den, 1e-9), 0.0)
    # 6a. islands: small balls in the domain, away from the part
    if n_debris:
        far = Dm & (ndi.distance_transform_edt(rf < 0.5) >= 4)
        cand = np.argwhere(far)
        rb = max(1.2, (debris * vol * 3 / (4 * math.pi)) ** (1 / 3) / e)
        g = np.indices(shape).reshape(3, -1).T
        for c in cand[rng.choice(len(cand), min(n_debris, len(cand)), replace=False)] if len(cand) else []:
            d2 = np.sum((g - c) ** 2, 1).reshape(shape)
            rf = np.maximum(rf, np.clip(1.0 - np.sqrt(d2) / (2 * rb), 0, 1) * Dm)
    # 5. density noise: a random field smoothed over one element, std `noise` (in density units), in the domain
    if noise:
        z = ndi.gaussian_filter(rng.normal(0, 1, shape), 1.0)
        rf = np.where(Dm, np.clip(rf + noise * z / max(z.std(), 1e-9), 0, 1), 0.0)
    # 3. isosurface
    rf = np.pad(rf, 1)
    v, f, _, _ = marching_cubes(rf, iso, spacing=tuple(ev))
    v = v + lo - 0.5 * ev                 # padded index j: element j - 1, centred at lo + (j - 1/2) e
    m = trimesh.Trimesh(v, f, process=True)
    # 4. Taubin smoothing
    if taubin:
        trimesh.smoothing.filter_taubin(m, iterations=taubin)
    return m.vertices[m.faces], dict(element=e, t_min=t_min, faces=len(m.faces))
