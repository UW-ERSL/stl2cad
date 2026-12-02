"""Freeform side surface between two flat caps (an approximation, not an exact reconstruction): a solid bounded by
two parallel planar faces (the caps) and one smooth side surface that is not a prism wall or a quadric, every
section of it a closed loop around one straight axis (gen_random.g_mass lumpy blocks: a smooth loft through closed
spline sections).

A smooth loft's sections are not edges of its B-rep, so the STL holds no vertices on them and they cannot be
recovered. The side is fitted instead with a B-spline surface: x and y as tensor-product cubic B-splines of the
angle u about the axis (periodic, uniform knots) and the height v (clamped, uniform knots), z linear in v, by linear
least squares on the side's vertices with a small second-difference penalty (it keeps poles with few vertices near
them in place). The numbers of poles are chosen by the error on held-out vertices. The fit is within about 1e-2 mm
of the vertices and 1e-4 of the part's volume.
"""
import time

import numpy as np

FLAT = 1e-6             # x size: cap vertices this close to the cap plane
SIZES = ((32, 12), (48, 16), (64, 20), (80, 24), (96, 28), (128, 32))
LAM = 1e-8              # weight of the smoothing penalty
K = 3


def _frame(mesh, size):
    """(R, z0, z1): rotation to the frame whose z is the caps' normal, and the caps' levels, or None. The caps
    are the two largest flat groups of faces, with opposite normals."""
    import trimesh
    N, F, V, A = mesh.face_normals, mesh.faces, mesh.vertices, mesh.area_faces
    adj = mesh.face_adjacency[mesh.face_adjacency_angles < 1e-6]
    groups = []
    for g in trimesh.graph.connected_components(adj, nodes=np.arange(len(F)), min_len=2):
        g = np.asarray(g)
        a = float(A[g].sum())
        if a > 0.02 * mesh.area:
            groups.append((a, g))
    if len(groups) != 2:
        return None
    (_, g1), (_, g2) = groups
    n1, n2 = N[g1].mean(0), N[g2].mean(0)
    n1 /= np.linalg.norm(n1)
    n2 /= np.linalg.norm(n2)
    if n1 @ n2 > -1 + 1e-9:
        return None
    z = n1 if n1[2] > n2[2] or (n1[2] == n2[2] and n1 @ [1, 1, 1] > 0) else n2
    x = np.cross([0, 1.0, 0] if abs(z[1]) < 0.9 else [1.0, 0, 0], z)
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(z, x), z])
    P = V @ R.T
    za, zb = [float(np.mean(P[np.unique(F[g])][:, 2])) for g in (g1, g2)]
    for g, zz in ((g1, za), (g2, zb)):
        if np.abs(P[np.unique(F[g])][:, 2] - zz).max() > FLAT * size:
            return None
    return R, min(za, zb), max(za, zb)


def _per_basis(x, nu):
    from scipy.interpolate import BSpline
    h = 2 * np.pi / nu
    t = np.arange(-K, nu + K + 1) * h
    B = BSpline.design_matrix(np.mod(x, 2 * np.pi), t, K, extrapolate=False).toarray()
    out = B[:, :nu].copy()
    out[:, :K] += B[:, nu:nu + K]
    return out


def _v_knots(nv):
    return np.r_[[0.0] * K, np.linspace(0, 1, nv - K + 1), [1.0] * K]


def _clamp_basis(x, nv):
    from scipy.interpolate import BSpline
    return BSpline.design_matrix(np.clip(x, 0, 1 - 1e-12), _v_knots(nv), K).toarray()


def _design(u, v, nu, nv):
    """Sparse design matrix: row i holds the products of the u and v basis functions at vertex i."""
    import scipy.sparse as sp
    Bu, Bv = _per_basis(u, nu), _clamp_basis(v, nv)
    rows, cols, vals = [], [], []
    for i in range(len(u)):
        iu, iv = np.flatnonzero(Bu[i]), np.flatnonzero(Bv[i])
        rows.append(np.full(len(iu) * len(iv), i))
        cols.append((iu[:, None] * nv + iv[None, :]).ravel())
        vals.append((Bu[i, iu][:, None] * Bv[i, iv][None, :]).ravel())
    return sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                         shape=(len(u), nu * nv))


def _penalty(nu, nv, m):
    import scipy.sparse as sp

    def d2(n, per):
        D = sp.lil_matrix((n if per else n - 2, n))
        for i in range(D.shape[0]):
            for o, w in ((0, 1), (1, -2), (2, 1)):
                D[i, (i + o) % n] = w
        return D.tocsr()
    return sp.vstack([sp.kron(d2(nu, True), sp.identity(nv)), sp.kron(sp.identity(nu), d2(nv, False))]) \
        * np.sqrt(LAM * m)


def _fit(u, v, X, nu, nv):
    """Least squares with the penalty, by the normal equations (sparse)."""
    from scipy.sparse.linalg import spsolve
    A = _design(u, v, nu, nv)
    P = _penalty(nu, nv, len(u))
    M = (A.T @ A + P.T @ P).tocsc()
    return np.column_stack([spsolve(M, A.T @ X[:, k]) for k in range(X.shape[1])])


def detect(mesh, tol, log=print):
    t0 = time.time()
    size = float(np.linalg.norm(mesh.extents))
    fr = _frame(mesh, size)
    if fr is None:
        return None
    R, z0, z1 = fr
    H = z1 - z0
    V = np.asarray(mesh.vertices, float) @ R.T
    F = np.asarray(mesh.faces)
    Nz = mesh.face_normals @ R[2]
    side = np.abs(Nz) < 1 - 1e-9
    if np.abs(Nz[side]).max() < 0.05:              # vertical walls: a prism (2.5D)
        return None
    sv = np.unique(F[side])
    S = V[sv]
    # the side is not a quadric (a cylinder, cone or sphere between the caps)
    from to2cad.exact.quadshell import _fit_quadric
    A_, b_, c_ = _fit_quadric(S)
    g = 2 * S @ A_ + b_
    if np.max(np.abs(np.einsum("ij,jk,ik->i", S, A_, S) + S @ b_ + c_) / np.linalg.norm(g, axis=1)) < 1e-5 * size:
        return None
    # an axis: the line through the centroids of the side's vertices by height
    zb = np.linspace(z0, z1, 9)
    cz, zc = [], []
    for a, b in zip(zb[:-1], zb[1:]):
        s = S[(S[:, 2] >= a) & (S[:, 2] <= b)]
        if len(s):
            cz.append(s[:, :2].mean(0))
            zc.append(0.5 * (a + b))
    axis = np.polyfit(zc, np.array(cz), 1)
    c = np.c_[np.polyval(axis[:, 0], S[:, 2]), np.polyval(axis[:, 1], S[:, 2])]
    d = S[:, :2] - c
    u = np.mod(np.arctan2(d[:, 1], d[:, 0]), 2 * np.pi)
    v = (S[:, 2] - z0) / H
    # not a surface of revolution about the axis (the radius varies with the angle at every height)
    rr = np.linalg.norm(d, axis=1)
    vb = np.minimum((v * 8).astype(int), 7)
    if all(np.ptp(rr[vb == i]) < tol for i in range(8) if (vb == i).sum() > 3):
        return None
    # every section a loop around the axis: no side facet folds over in (u, v)
    idx = {k: i for i, k in enumerate(sv)}
    T = np.array([[idx[k] for k in f] for f in F[side]])
    du = u[T] - u[T[:, :1]]
    du = (du + np.pi) % (2 * np.pi) - np.pi
    dv = v[T] - v[T[:, :1]]
    cross = du[:, 1] * dv[:, 2] - du[:, 2] * dv[:, 1]
    big = np.abs(cross) > 1e-12
    if big.sum() and min((cross[big] > 0).mean(), (cross[big] < 0).mean()) > 0:
        log(f"  freeform side: {min((cross[big] > 0).sum(), (cross[big] < 0).sum())} facet(s) fold over about the axis")
        return None
    # the numbers of poles: the least error on held-out vertices (one in five)
    X = S[:, :2]
    hold = np.arange(len(S)) % 5 == 0
    best = None
    for nu, nv in SIZES:
        if nu * nv > 0.8 * (~hold).sum():
            break
        C = _fit(u[~hold], v[~hold], X[~hold], nu, nv)
        dd = np.linalg.norm(_design(u[hold], v[hold], nu, nv) @ C - X[hold], axis=1)
        e = float(np.sqrt(np.mean(dd ** 2)))                # rms: the max is set by one sparse spot
        if best is None or e < best[0]:
            best = (e, nu, nv)
    if best is None:
        return None
    _, nu, nv = best
    C = _fit(u, v, X, nu, nv)
    err = float(np.linalg.norm(_design(u, v, nu, nv) @ C - X, axis=1).max())
    if err > 5 * tol:
        log(f"  freeform side: the fitted surface is {err:.4f} mm from the side's vertices (> 5 x tolerance)")
        return None
    t = _v_knots(nv)
    gz = np.array([t[j + 1:j + K + 1].mean() for j in range(nv)]) * H + z0
    model = dict(R=R.tolist(), nu=nu, nv=nv, z=[z0, z1], gz=gz.tolist(),
                 cx=C[:, 0].reshape(nu, nv).tolist(), cy=C[:, 1].reshape(nu, nv).tolist(), fit=err)
    log(f"  freeform side: B-spline surface {nu} x {nv} poles between two caps, within {err:.4f} mm of the "
        f"side's vertices (an approximation; {time.time() - t0:.1f}s)")
    return model


RUNTIME = r'''
def surface(m):
    """The side: periodic in u (angle, uniform knots 0 to 2 pi), clamped in v (height 0 to 1), cubic."""
    from OCP.TColgp import TColgp_Array2OfPnt
    from OCP.TColStd import TColStd_Array1OfReal, TColStd_Array1OfInteger
    from OCP.gp import gp_Pnt
    from OCP.Geom import Geom_BSplineSurface
    nu, nv = m["nu"], m["nv"]
    P = TColgp_Array2OfPnt(1, nu, 1, nv)
    for i in range(nu):
        for j in range(nv):
            P.SetValue(i + 1, j + 1, gp_Pnt(m["cx"][i][j], m["cy"][i][j], m["gz"][j]))
    uk, um = TColStd_Array1OfReal(1, nu + 1), TColStd_Array1OfInteger(1, nu + 1)
    for i in range(nu + 1):
        uk.SetValue(i + 1, 2 * np.pi * i / nu)
        um.SetValue(i + 1, 1)
    kv = np.linspace(0, 1, nv - 2)
    vk, vm = TColStd_Array1OfReal(1, len(kv)), TColStd_Array1OfInteger(1, len(kv))
    for i, x in enumerate(kv):
        vk.SetValue(i + 1, float(x))
        vm.SetValue(i + 1, 4 if i in (0, len(kv) - 1) else 1)
    return Geom_BSplineSurface(P, uk, vk, um, vm, 3, 3, True, False)


def build(m):
    """The side face, the two caps made from its boundary loops, one solid, turned to the part's frame."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.ShapeFix import ShapeFix_Solid
    side = cq.Face(BRepBuilderAPI_MakeFace(surface(m), 1e-7).Face())
    H = m["z"][1] - m["z"][0]
    caps = [cq.Face.makeFromWires(cq.Wire.assembleEdges([e])) for e in side.Edges()
            if e.BoundingBox().zlen < 1e-3 * H]
    s = cq.Solid.makeSolid(cq.Shell.makeShell([side] + caps))
    s = cq.Shape.cast(ShapeFix_Solid(s.wrapped).Solid())
    R = np.asarray(m["R"])                            # rows: the frame's axes in the part's coordinates
    return s.transformGeometry(cq.Matrix([[*R[:, 0], 0], [*R[:, 1], 0], [*R[:, 2], 0]])) \
        if not np.allclose(R, np.eye(3)) else s
'''
_NS = {}


def _runtime():
    if not _NS:
        import cadquery as cq
        _NS.update(np=np, cq=cq)
        exec(RUNTIME, _NS)
    return _NS


def build(model):
    return _runtime()["build"](model)


def reconstruct(mesh, tol, log=print):
    from to2cad.core import Result
    model = detect(mesh, tol, log=log)
    if model is None:
        return None
    shape = build(model)
    res = Result(shape=shape, mode="exact")
    vol_err = abs(shape.Volume() / float(mesh.volume) - 1)
    res.extras = dict(freeform=model, tolerance=tol, volume_error=vol_err, valid=shape.isValid(),
                      passed=bool(shape.isValid() and vol_err < 0.05))
    return res


def cadquery_code(model, name):
    import json
    return (f'"""{name}: solid between two flat caps and a freeform side, fitted to the STL (an approximation:\n'
            f"within {model['fit']:.4f} mm of the STL's side vertices).\nGenerated by to2cad (freeform side). The "
            f"side is a cubic B-spline surface with {model['nu']} x {model['nv']} poles: periodic in u (angle about "
            "the axis),\nclamped in v (height); cx, cy are the poles' x and y, gz their heights; R turns the frame "
            '(z along the caps\' normal) to the part."""\nimport json\nimport sys\n\nimport numpy as np\n'
            "import cadquery as cq\n\nDATA = json.loads(r'''" + json.dumps(model) + "''')\n" + RUNTIME + '''

part = build(DATA)

if __name__ == "__main__":
    cq.exporters.export(cq.Workplane().add(part), sys.argv[1] if len(sys.argv) > 1 else "part.step")
''')
