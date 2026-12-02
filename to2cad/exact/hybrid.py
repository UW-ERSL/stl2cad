"""Hybrids of a base body and a rod frame (exact mode): straight rods and node spheres on a base that the other
detectors build alone (a plate: gen_random.g_hybrid, plate and rods to a node).

1. The rods are found as for a rod frame (rods.fit_rods: medial points, then a cylinder fitted to each rod's
   vertices), and the node spheres where rod ends meet (rods._assemble), without asking that every vertex lie on
   them: the vertices on no rod or sphere belong to the base.
2. The base's faces are the faces not on a rod (all three vertices on its cylinder or its end disc) or a node
   sphere. They leave openings where the rods enter the base; each opening is a planar loop, closed with a fan of
   triangles. The closed mesh is rebuilt by the exact detectors (exact.reconstruct): a plate by the 2.5D method.
3. A rod end that does not reach a node: if its end disc shows (faces normal to the rod at its end), the end stays
   where it is; else the rod enters the base and is extended into it until its end disc lies inside the base.
4. The base, the rods and the spheres are fused; the result is checked by the pipeline as any other.
"""
import time

import numpy as np


def _base_faces(mesh, rods, spheres, tol):
    """Faces of the base: not on a rod's cylinder (within its extent) or end disc, nor on a node sphere."""
    from to2cad.exact.rods import ON_SURFACE
    V, F = np.asarray(mesh.vertices, float), np.asarray(mesh.faces)
    N = np.asarray(mesh.face_normals)
    on_any = np.zeros(len(F), bool)
    for x in rods:
        q, u, r = x["q"], x["u"], x["r"]
        D = V - q
        t = D @ u
        d = np.linalg.norm(D - np.outer(t, u), axis=1)
        cyl = (np.abs(d - r) < ON_SURFACE * tol) & (t > x["t0"] - tol) & (t < x["t1"] + tol)
        disc = np.zeros(len(V), bool)
        for tt in (x["t0"], x["t1"]):
            disc |= (np.abs(t - tt) < ON_SURFACE * tol) & (d < r + ON_SURFACE * tol)
        f_cyl = cyl[F].all(1) & (np.abs(N @ u) < 0.2)
        f_disc = disc[F].all(1) & (np.abs(N @ u) > 1 - 1e-6)
        on_any |= f_cyl | f_disc
    for s in spheres:
        on_s = np.abs(np.linalg.norm(V - s["c"], axis=1) - s["r"]) < ON_SURFACE * tol
        on_any |= on_s[F].all(1)
    return ~on_any


def _close(mesh, keep, log):
    """The sub-mesh of the faces keep with each boundary loop closed by a fan from its centroid (the openings
    where rods enter the base are planar loops), or None if a loop is not planar."""
    import trimesh
    sub = trimesh.Trimesh(mesh.vertices, mesh.faces[keep], process=False)
    sub.remove_unreferenced_vertices()
    V = np.asarray(sub.vertices, float)
    F = [np.asarray(sub.faces)]
    edges = sub.edges_sorted
    uniq, count = np.unique(edges, axis=0, return_counts=True)
    if not (count == 1).any():
        return sub
    # boundary edges with the orientation of their face, chained into loops
    E = sub.edges[np.isin(sub.edges_sorted.view([("a", int), ("b", int)]).ravel(),
                          uniq[count == 1].view([("a", int), ("b", int)]).ravel())]
    nxt = {a: b for a, b in E}
    seen, loops = set(), []
    for a in nxt:
        if a in seen:
            continue
        loop, v = [], a
        while v not in seen:
            seen.add(v)
            loop.append(v)
            v = nxt.get(v)
            if v is None:
                return None
        loops.append(loop)
    for loop in loops:
        P = V[loop]
        c = P.mean(0)
        n = np.linalg.svd(P - c)[2][2]
        if np.abs((P - c) @ n).max() > 1e-6 * float(np.linalg.norm(mesh.extents)) * 10:
            log(f"  hybrid: an opening of {len(loop)} vertices is not planar")
            return None
        k = len(V)
        V = np.vstack([V, c])
        # the loop runs along its faces' edges, so the fan runs the other way round
        F.append(np.array([[loop[(i + 1) % len(loop)], loop[i], k] for i in range(len(loop))]))
    out = trimesh.Trimesh(V, np.vstack(F), process=True)
    trimesh.repair.fix_normals(out)
    return out


def _extend_into(base, x, k, log):
    """Extend rod x's end k into the base solid until the end disc (sampled) lies inside it; the new end point,
    or None if it never does within 4 rod diameters."""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    u, r = x["u"], x["r"]
    out = x["out"][k]                                      # away from the rod past this end
    e = np.asarray(x["ends"][k], float)
    a = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(u, a)
    rim = [r * (np.cos(t) * a + np.sin(t) * b) for t in np.linspace(0, 2 * np.pi, 16, endpoint=False)]

    def inside(p):
        c = BRepClass3d_SolidClassifier(base.wrapped, gp_Pnt(*map(float, p)), 1e-7)
        return c.State() == TopAbs_IN
    for step in range(1, 81):
        p = e + out * (0.1 * r * step)
        if inside(p) and all(inside(p + w) for w in rim):
            return p
    return None


def reconstruct(mesh, opts, log=print):
    tol = opts["tol"]
    from to2cad.core import Result
    from to2cad.exact import rods as R, struts
    t0 = time.time()
    found = R.fit_rods(mesh, tol, log=lambda *a: None)
    if found is None:
        return None
    V, rods, on = found
    rest = np.zeros(len(V), bool)
    model = R._assemble(V, rods, on, tol, lambda *a: None, t0, rest_out=rest)
    if model is None:
        return None
    spheres = [dict(c=np.asarray(s["c"], float), r=s["r"]) for s in model["spheres"]]
    keep = _base_faces(mesh, rods, spheres, tol)
    if mesh.area_faces[keep].sum() < 0.05 * mesh.area:     # a rod frame alone: the rod detector's
        return None
    sub = _close(mesh, keep, log)
    if sub is None or not sub.is_watertight:
        log("  hybrid: the base does not close")
        return None
    log(f"  hybrid: {len(model['segs'])} rod(s), {len(spheres)} node sphere(s) on a base of "
        f"{int(keep.sum())} faces")
    from to2cad.exact import exact
    try:
        bres = exact.reconstruct(sub, dict(opts, symmetry_hint=None), spec=None,
                                log=lambda m: log("    base: " + str(m).strip()))
    except Exception as e:
        log(f"  hybrid: the base was not rebuilt ({type(e).__name__})")
        return None
    if bres is None or bres.shape is None or not bres.shape.isValid():
        return None
    base = bres.shape
    # rod ends that enter the base
    F, N = np.asarray(mesh.faces), np.asarray(mesh.face_normals)
    for i, sg in enumerate(model["segs"]):
        x = rods[i]
        for k, key in ((0, "p0"), (1, "p1")):
            if not np.allclose(sg[key], x["ends"][k]):    # it goes to a node
                continue
            # the end disc shows: faces normal to the rod at its end
            tt = x["t0"] if k == 0 else x["t1"]
            fc = np.asarray(mesh.triangles_center) - x["q"]
            fd = np.linalg.norm(fc - np.outer(fc @ x["u"], x["u"]), axis=1)
            shows = ((np.abs(N @ x["u"]) > 1 - 1e-6) & (np.abs(fc @ x["u"] - tt) < 1e-3) & (fd < x["r"])).any()
            if shows:
                continue
            p = _extend_into(base, x, k, log)
            if p is None:
                log("  hybrid: a rod end neither shows nor lies inside the base")
                return None
            sg[key] = p
    frame = struts.build(model)
    shape = base.fuse(frame).clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        log("  hybrid: the fused solid is not one valid solid")
        return None
    res = Result(shape=shape, mode="exact")
    vol_err = abs(shape.Volume() / float(mesh.volume) - 1)
    res.extras = dict(hybrid=dict(rods=model, base=bres), tolerance=tol,
                      volume_error=vol_err, valid=shape.isValid(), passed=bool(vol_err < 0.01))
    log(f"  hybrid: base and {len(model['segs'])} rod(s) fused, volume error {100 * vol_err:.3f} % "
        f"({time.time() - t0:.1f}s)")
    return res


def cadquery_code(hy, name, tol, log=print):
    """CadQuery script: the base's own script and the rod frame's, each run as a piece, fused. None if the base
    has no verified script."""
    from to2cad.codegen.exact import generate
    from to2cad.exact import struts
    base_code, kind, msg = generate(hy["base"], name + "_base", tol, log=log)
    if base_code is None:
        return None, "base: " + msg
    frame_code = struts.cadquery_code(hy["rods"], name + "_rods")
    head = (f'"""{name}: a base body ({kind} script) with {len(hy["rods"]["segs"])} rod(s) and '
            f'{len(hy["rods"]["spheres"])} node sphere(s) fused to it.\nGenerated by to2cad (hybrid). BASE and '
            'RODS are the two pieces\' own scripts; each is run and its part taken."""\nimport sys\n\n'
            'import cadquery as cq\n\n')
    return (head + "BASE = r'''" + base_code.replace("'''", '"""') + "'''\n\nRODS = r'''" +
            frame_code.replace("'''", '"""') + "'''\n\n\n" +
            '''def piece(src):
    ns = {"__name__": "piece"}
    exec(src, ns)
    return ns["part"] if "part" in ns else ns["result"]


part = piece(BASE).fuse(piece(RODS)).clean()

if __name__ == "__main__":
    cq.exporters.export(cq.Workplane().add(part), sys.argv[1] if len(sys.argv) > 1 else "part.step")
'''), "ok"
