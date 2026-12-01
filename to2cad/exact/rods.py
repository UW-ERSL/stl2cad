"""Rod frames: straight round rods between nodes, a sphere at each node (exact mode).

The rods' axes come from the strut detector's centre lines (struts.find_struts); each rod is then fitted to
the mesh vertices on its surface (axis and radius by least squares), the rods' ends are grouped into nodes,
and a sphere is fitted at each node to the vertices that lie on no rod. The model is the rods from node
centre to node centre (a free end keeps its flat end) and the node spheres; it uses the strut model's
format, so struts.build, struts.cadquery_code and struts.solidworks_code make the solid and the scripts.
"""
import time

import numpy as np

from to2cad.exact import struts

ON_SURFACE = 3.0       # x tol: a vertex this close to a fitted surface lies on it
NODE_GAP = 3.5         # x rod radius: rod ends closer than this share a node
SPHERE_REACH = 3.0     # x rod radius: sphere vertices are looked for within this of the node
SPIN_ROD = 61.0       # deg: rod seams turned off the sphere seams (with seams on seams the STEP was invalid)
MIN_SPHERE = 1.05      # x rod radius: a node sphere smaller than this is not a sphere (a bare joint)


def _fit_cylinder(X, p, u, r):
    """Least-squares cylinder through the points X, from the axis (p, u) and radius r."""
    from scipy.optimize import least_squares
    e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)

    def axis(x):
        q = p + x[0] * e1 + x[1] * e2
        w = u + x[2] * e1 + x[3] * e2
        return q, w / np.linalg.norm(w)

    def res(x):
        q, w = axis(x)
        D = X - q
        return np.linalg.norm(D - np.outer(D @ w, w), axis=1) - x[4]
    s = least_squares(res, [0, 0, 0, 0, r])
    q, w = axis(s.x)
    return q, w, float(s.x[4]), float(np.abs(s.fun).max())


def _fit_sphere(X, c, R):
    from scipy.optimize import least_squares
    s = least_squares(lambda x: np.linalg.norm(X - x[:3], axis=1) - x[3], [*c, R])
    return s.x[:3], float(s.x[3]), float(np.abs(s.fun).max())


def _classes(values, gap):
    """Values grouped where sorted neighbours are within gap; each value -> its group's mean (6 decimals)."""
    v = sorted(values)
    groups = [[v[0]]]
    for x in v[1:]:
        if x - groups[-1][-1] <= gap:
            groups[-1].append(x)
        else:
            groups.append([x])
    means = [round(float(np.mean(g)), 6) for g in groups]
    return means, lambda x: means[min(range(len(groups)), key=lambda k: min(abs(x - y) for y in groups[k]))]


def _orient(us, turn=0):
    """Pole and seam directions of a node sphere away from its rods' directions us (unit, outward): the
    pole farthest from every rod axis, the seam half plane farthest from every rod (turn: the seam moved
    by turn x 37 deg). A sphere seam or pole meeting a rod made a STEP that reads back without volume."""
    k = np.arange(400) + 0.5                     # Fibonacci points on the sphere
    z_ = 1 - 2 * k / 400
    ph = np.pi * (1 + 5 ** 0.5) * k
    C = np.c_[np.sqrt(1 - z_ ** 2) * np.cos(ph), np.sqrt(1 - z_ ** 2) * np.sin(ph), z_]
    U = np.asarray(us, float).reshape(-1, 3)
    z = C[int(np.argmax((1 - np.abs(C @ U.T)).min(1)))] if len(U) else np.array([0, 0, 1.0])
    a = np.cross(z, [1.0, 0, 0] if abs(z[0]) < 0.9 else [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(z, a)
    th = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    X = np.outer(np.cos(th), a) + np.outer(np.sin(th), b)
    i = int(np.argmax(np.arccos(np.clip(X @ U.T, -1, 1)).min(1))) if len(U) else 0
    x = np.cos(th[i] + np.radians(37 * turn)) * a + np.sin(th[i] + np.radians(37 * turn)) * b
    return z, x


def detect(mesh, tol, log=print, n_samples=30000):
    """Rods and node spheres of a rod frame, or None when the mesh is not one (a vertex on no fitted surface)."""
    t0 = time.time()
    P, N, d = struts._rays(mesh, n_samples)
    ok = np.isfinite(d) & (d < 0.08 * float(np.linalg.norm(mesh.extents)))
    C = P[ok] - 0.5 * d[ok][:, None] * N[ok]
    segs = struts.find_struts(C, 0.5 * d[ok], n_samples / float(mesh.area), log=lambda *a: None)
    if not segs:
        return None
    V = np.asarray(mesh.vertices, float)
    F, FN = np.asarray(mesh.faces), np.asarray(mesh.face_normals)
    rods = []
    on = np.zeros(len(V), bool)
    for s in segs:
        p0, p1 = np.asarray(s["p0"], float), np.asarray(s["p1"], float)
        L = float(np.linalg.norm(p1 - p0))
        u = (p1 - p0) / L
        D = V - p0
        t = D @ u
        rad = np.linalg.norm(D - np.outer(t, u), axis=1)
        # the rod's own triangles: long (they run from one end circle to the other) with normals across the
        # axis; their vertices lie on the cylinder exactly (sphere triangles are short)
        Fc = np.asarray(mesh.triangles_center) - p0
        Ft = Fc @ u
        Fd = np.linalg.norm(Fc - np.outer(Ft, u), axis=1)
        tv = (V[F] - p0) @ u
        span = tv.max(1) - tv.min(1)
        fsel = (np.abs(FN @ u) < 0.05) & (span > 0.5 * L) & (Fd < 1.5 * s["r"]) & (Ft > 0) & (Ft < L)
        sel = np.zeros(len(V), bool)
        sel[F[fsel].ravel()] = True
        if sel.sum() < 12:                  # a finer tessellation: the vertices near the cylinder
            sel = (np.abs(rad - s["r"]) < max(ON_SURFACE * tol, 0.05 * s["r"])) & (t > -3 * s["r"]) \
                & (t < L + 3 * s["r"])
        if sel.sum() < 12:
            log(f"  rods: {int(sel.sum())} vertices on a strut's surface")
            return None
        X = V[sel]
        q, w, r, err = _fit_cylinder(X, p0, u, float(s["r"]))
        for _ in range(30):                 # vertices of a node sphere next to the rod's end circles: dropped
            if err <= 1e-4 * tol:
                break
            D = X - q
            f = np.abs(np.linalg.norm(D - np.outer(D @ w, w), axis=1) - r)
            keep = f < max(min(0.5 * f.max(), 3 * np.median(f)), 1e-4 * tol)
            if keep.sum() < 12:
                break
            X = X[keep]
            q, w, r, err = _fit_cylinder(X, q, w, r)
        if err > tol:
            log(f"  rods: a rod fits its vertices to {err:.4f} mm only (tol {tol:.4f})")
            return None
        if w @ u < 0:
            w = -w
        D = V - q
        t = D @ w
        rad = np.linalg.norm(D - np.outer(t, w), axis=1)
        ts = t[sel]
        tq = t[(np.abs(rad - r) < ON_SURFACE * tol) & (t > ts.min() - 2 * r) & (t < ts.max() + 2 * r)]
        rods.append(dict(q=q, u=w, r=r, t0=float(tq.min()), t1=float(tq.max())))
        D = V - q
        t = D @ w
        on |= (np.abs(np.linalg.norm(D - np.outer(t, w), axis=1) - r) < ON_SURFACE * tol) \
            & (t >= tq.min() - tol) & (t <= tq.max() + tol)
    rmean = float(np.mean([x["r"] for x in rods]))
    # nodes: rod ends within NODE_GAP r of each other (union-find)
    ends = [(i, k, rods[i]["q"] + rods[i]["t" + str(k)] * rods[i]["u"]) for i in range(len(rods)) for k in (0, 1)]
    parent = list(range(len(ends)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for a in range(len(ends)):
        for b in range(a + 1, len(ends)):
            if np.linalg.norm(ends[a][2] - ends[b][2]) < NODE_GAP * rmean:
                parent[find(a)] = find(b)
    groups = {}
    for a in range(len(ends)):
        groups.setdefault(find(a), []).append(a)
    nodes, end_node = [], {}
    rest = ~on
    for g in sorted(groups.values(), key=len, reverse=True):
        members = [ends[a] for a in g]
        if len(members) > 1:
            c0 = struts._ls_point([(rods[i]["q"], rods[i]["u"]) for i, _, _ in members])
        else:                                           # a single rod end: the sphere centre lies on its axis
            i, k, e = members[0]
            c0 = e + (1 if k else -1) * 0.5 * rods[i]["r"] * rods[i]["u"]
        # ends whose node already has its sphere (a rod that stopped short of it): joined to that node
        old = [j for j, nd in enumerate(nodes) if nd["sphere"] is not None
               and np.linalg.norm(c0 - nd["sphere"]["c"]) < nd["sphere"]["r"]]
        if old:
            for a in g:
                end_node[(ends[a][0], ends[a][1])] = old[0]
            nodes[old[0]]["rods"] += [i for i, _, _ in members]
            continue
        near = rest & (np.linalg.norm(V - c0, axis=1) < SPHERE_REACH * rmean)
        sphere = None
        if near.sum() < 12:
            log(f"  rods: {int(near.sum())} vertices near a node at {np.round(c0, 3)}")
        if near.sum() >= 12:
            c, R, err = _fit_sphere(V[near], c0, 1.5 * rmean)
            if err <= tol and R > MIN_SPHERE * max(rods[i]["r"] for i, _, _ in members):
                sphere = dict(c=c, r=R)
                rest[near] = False
                rest &= np.abs(np.linalg.norm(V - c, axis=1) - R) > ON_SURFACE * tol   # its far side too
        for a in g:
            end_node[(ends[a][0], ends[a][1])] = len(nodes)
        nodes.append(dict(c=sphere["c"] if sphere else c0, sphere=sphere, rods=[i for i, _, _ in members]))
    if rest.sum() > max(3, 1e-4 * len(V)):          # a few stray vertices: left to the deviation check
        far = V[rest]
        log(f"  rods: {int(rest.sum())} vertices lie on no rod or node sphere (e.g. {np.round(far[0], 3)})")
        return None
    # radii: one value per class
    classes, of = _classes([x["r"] for x in rods], 0.1 * tol)
    for x in rods:
        x["r"] = of(x["r"])
    sph = [nd["sphere"] for nd in nodes if nd["sphere"]]
    if sph:
        sc, sof = _classes([s["r"] for s in sph], 0.1 * tol)
        for s in sph:
            s["r"] = sof(s["r"])
    out = []
    for i, x in enumerate(rods):
        pts = []
        for k in (0, 1):
            nd = nodes[end_node[(i, k)]]
            if nd["sphere"] is not None or len(nd["rods"]) > 1:
                pts.append(np.asarray(nd["c"], float))      # to the node centre
            else:
                pts.append(x["q"] + x["t" + str(k)] * x["u"])   # a free, flat end
        out.append(dict(p0=pts[0], p1=pts[1], r=x["r"], r0=x["r"], r1=x["r"], taper=False, spin=SPIN_ROD))
    for nd in nodes:
        if nd["sphere"] is not None:
            c = np.asarray(nd["c"], float)
            us = [(o["p1"] - o["p0"]) / np.linalg.norm(o["p1"] - o["p0"]) * (1 if np.allclose(o["p0"], c) else -1)
                  for o in out if np.allclose(o["p0"], c) or np.allclose(o["p1"], c)]
            nd["sphere"]["us"] = us
            nd["sphere"]["pole"], nd["sphere"]["seam"] = _orient(us)
    log(f"  rods: {len(out)} rods, radii {', '.join('%g' % c for c in classes)}; {len(nodes)} nodes, "
        f"{len(sph)} sphere(s) r {', '.join('%g' % c for c in (sc if sph else []))} ({time.time() - t0:.1f}s)")
    return dict(segs=out, nodes=[], free=[], classes=classes, tubes=[], spheres=sph, fillet=None, joints=[])


def _reads_back(shape):
    """True if the shape's STEP reads back valid with the same volume."""
    import os
    import tempfile
    import cadquery as cq
    fd, path = tempfile.mkstemp(suffix=".step")
    os.close(fd)
    try:
        shape.exportStep(path)
        v = cq.importers.importStep(path).val()
        return v.isValid() and abs(v.Volume() - shape.Volume()) < 1e-7 * abs(shape.Volume())
    except Exception:
        return False
    finally:
        os.remove(path)


def reconstruct(mesh, tol, log=print):
    """Result with the fused rod-frame solid, or None."""
    from to2cad.core import Result
    model = detect(mesh, tol, log=log)
    if model is None:
        return None
    for turn in range(6):
        shape = struts.build(model)
        if _reads_back(shape):
            break
        log(f"  rods: the STEP of the model reads back with another volume; sphere and rod seams turned "
            f"({turn + 1})")
        for sp in model["spheres"]:
            sp["pole"], sp["seam"] = _orient(sp["us"], turn + 1)
        for sg in model["segs"]:
            sg["spin"] = SPIN_ROD + 29.0 * (turn + 1)
    res = Result(shape=shape, mode="exact")
    vol_err = abs(shape.Volume() / float(mesh.volume) - 1)
    res.extras = dict(rods=model, tolerance=tol, volume_error=vol_err, valid=shape.isValid(),
                      passed=bool(shape.isValid() and vol_err < 0.01))
    return res
