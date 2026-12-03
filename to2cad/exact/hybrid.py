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

Without rods, a body stacked on a base (a plate with an ellipsoidal shell dome on it): the part is cut by the
plane of a large flat face into the piece on its side and the piece behind it; each is rebuilt alone (the
ellipsoid detector, else exact.reconstruct) and the two are fused.
"""
import time

import numpy as np


def _base_faces(mesh, rods, segs, spheres, tol):
    """Faces of the base: not on the rods and node spheres. A face is on them if each of its vertices lies on a
    rod's cylinder (within its extent), a rod's end disc or a node sphere, and the face itself runs along one of
    the rods it touches (normal across the axis), lies in an end disc (normal along the axis) or on a sphere.
    Faces where two rods meet have vertices on both cylinders."""
    from to2cad.exact.rods import ON_SURFACE
    V, F = np.asarray(mesh.vertices, float), np.asarray(mesh.faces)
    N = np.asarray(mesh.face_normals)
    on_v = np.zeros(len(V), bool)
    face_ok = np.zeros(len(F), bool)
    for x, sg in zip(rods, segs):
        q, u, r = x["q"], x["u"], x["r"]
        D = V - q
        t = D @ u
        d = np.linalg.norm(D - np.outer(t, u), axis=1)
        # the rod's extent: its vertices', and to its model ends (a node's centre, where rods meeting without a
        # sphere end in discs through it)
        ends = [float((np.asarray(sg[k], float) - q) @ u) for k in ("p0", "p1")]
        lo, hi = min([x["t0"]] + ends), max([x["t1"]] + ends)
        cyl = (np.abs(d - r) < ON_SURFACE * tol) & (t > lo - tol) & (t < hi + tol)
        disc = np.zeros(len(V), bool)
        for tt in set([x["t0"], x["t1"]] + ends):
            disc |= (np.abs(t - tt) < ON_SURFACE * tol) & (d < r + ON_SURFACE * tol)
        # an end disc short of the vertex extent (a slanted rod ending in the base, its disc's edge showing)
        inner = (d < r + ON_SURFACE * tol) & (t > x["t0"] - tol) & (t < x["t1"] + tol)
        on_v |= cyl | disc
        face_ok |= (cyl[F].any(1) & (np.abs(N @ u) < 0.2)) | (disc[F].all(1) & (np.abs(N @ u) > 1 - 1e-3))
        flat = inner[F].all(1) & (np.abs(N @ u) > 1 - 1e-3)
        on_v[F[flat].ravel()] = True
        face_ok |= flat
    for sp in spheres:
        on_s = np.abs(np.linalg.norm(V - sp["c"], axis=1) - sp["r"]) < ON_SURFACE * tol
        on_v |= on_s
        C = np.asarray(mesh.triangles_center) - sp["c"]
        face_ok |= on_s[F].any(1) & (np.abs(np.einsum("ij,ij->i", C, N)) > 0.5 * np.linalg.norm(C, axis=1))
    face_ok |= np.asarray(mesh.area_faces) < 1e-12 * mesh.area   # degenerate (a sphere's pole): no normal
    return ~(on_v[F].all(1) & face_ok)


def _ear_clip(P2):
    """Triangles (index triples) of the simple polygon P2 (2D, counterclockwise), by ear clipping."""
    idx = list(range(len(P2)))
    tris = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    guard = 0
    while len(idx) > 3 and guard < 10 * len(P2) ** 2:
        guard += 1
        n = len(idx)
        for k in range(n):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % n]
            a, b, c = P2[i0], P2[i1], P2[i2]
            if cross(a, b, c) <= 1e-12:
                continue
            ok = True
            for j in idx:
                if j in (i0, i1, i2):
                    continue
                p = P2[j]
                if cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0:
                    ok = False
                    break
            if ok:
                tris.append((i0, i1, i2))
                idx.pop(k)
                break
        else:
            return None
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


def _close(mesh, keep, log):
    """The sub-mesh of the faces keep with each boundary loop closed (the openings where rods enter the base are
    planar loops, triangulated by ear clipping), or None if a loop is not planar or not simple."""
    import trimesh
    sub = trimesh.Trimesh(mesh.vertices, mesh.faces[keep], process=False)
    sub.remove_unreferenced_vertices()
    V = np.asarray(sub.vertices, float)
    F = [np.asarray(sub.faces)]
    uniq, count = np.unique(sub.edges_sorted, axis=0, return_counts=True)
    if not (count == 1).any():
        return sub
    single = uniq[count == 1]
    # loops: walk the boundary graph (every boundary vertex has two boundary edges), then orient each loop as
    # the edges of its faces run
    adj = {}
    for a, b in single:
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)
    if any(len(v) != 2 for v in adj.values()):
        log("  hybrid: the base's boundary touches itself")
        return None
    directed = set(map(tuple, sub.edges))
    seen, loops = set(), []
    for a in adj:
        if a in seen:
            continue
        loop, prev, v = [a], None, a
        seen.add(a)
        while True:
            w = adj[v][0] if adj[v][0] != prev else adj[v][1]
            if w == a:
                break
            loop.append(w)
            seen.add(w)
            prev, v = v, w
        if len(loop) < 3:
            log("  hybrid: the base's boundary has a loop of fewer than 3 vertices")
            return None
        if (loop[0], loop[1]) not in directed:
            loop = loop[::-1]
        loops.append(loop)
    size = float(np.linalg.norm(mesh.extents))
    for loop in loops:
        P = V[loop]
        c = P.mean(0)
        n = np.linalg.svd(P - c)[2][2]
        if np.abs((P - c) @ n).max() > 1e-5 * size:
            log(f"  hybrid: an opening of {len(loop)} vertices is not planar")
            return None
        a = np.linalg.svd(P - c)[2][0]
        b = np.cross(n, a)
        P2 = np.c_[(P - c) @ a, (P - c) @ b]
        area = 0.5 * np.sum(P2[:, 0] * np.roll(P2[:, 1], -1) - np.roll(P2[:, 0], -1) * P2[:, 1])
        order = list(range(len(loop))) if area > 0 else list(range(len(loop)))[::-1]
        tris = _ear_clip(P2[order]) if len(loop) >= 3 else None
        if not tris:
            log(f"  hybrid: an opening of {len(loop)} vertices could not be closed")
            return None
        L = np.asarray(loop)[order]
        T = np.array([[L[i], L[j], L[k]] for i, j, k in tris])
        F.append(T[:, ::-1] if area > 0 else T)       # the loop runs along its faces' edges: the cap the other way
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


def _piece(mesh, piece, n, d, opts, log):
    """A solid for one piece of a split (the side of the plane n.x = d that n points to when on_front), or None:
    the ellipsoid detector (its ellipsoids refitted to the whole mesh's vertices, its cap on the cut snapped to
    the plane), else the exact detectors on the piece if it is closed."""
    from to2cad.exact import quadshell
    tol = opts["tol"]
    md = quadshell.detect(piece, tol, log=lambda *a: None, cut=(n, d))
    if md is not None:
        quadshell.refit(md, mesh.vertices)
        for p in md["planes"]:                   # the cut: exactly the face's plane
            pn = np.asarray(p["n"], float)
            if abs(abs(pn @ n) - 1) < 1e-6 and abs(abs(p["d"]) - abs(d)) < tol:
                p["n"] = list(np.sign(pn @ n) * n)
                p["d"] = float(np.sign(pn @ n) * d)
        return quadshell.build(md), "ellipsoids", md
    if not piece.is_watertight:
        return None, None, None
    from to2cad.exact import exact
    try:
        r = exact.reconstruct(piece, dict(opts, symmetry_hint=None), spec=None, log=lambda *a: None)
    except Exception:
        return None, None, None
    if r is None or r.shape is None or not r.shape.isValid() or not r.extras.get("passed", False):
        return None, None, None
    return r.shape, "exact", r


def split(mesh, opts, log=print):
    """Result of a part cut by the plane of a large flat face into two pieces, each rebuilt alone, or None."""
    import trimesh
    from to2cad.core import Result
    from to2cad.exact.quadshell import _flat_groups
    t0 = time.time()
    tol = opts["tol"]
    size = float(np.linalg.norm(mesh.extents))
    groups = sorted(((float(mesh.area_faces[g].sum()), n, d) for n, d, g in _flat_groups(mesh, size)
                     if mesh.area_faces[g].sum() > 0.02 * mesh.area), key=lambda x: -x[0])
    V = np.asarray(mesh.vertices, float)
    for _, n, d in groups:
        h = V @ n - d
        if h.max() < 0.05 * size or h.min() > -1e-6 * size:     # nothing in front, or the face is not inside
            continue
        try:
            front = trimesh.intersections.slice_mesh_plane(mesh, n, n * d, cap=True)
            back = trimesh.intersections.slice_mesh_plane(mesh, -n, n * d, cap=True)
        except Exception:
            continue
        if front is None or back is None or len(front.faces) == 0 or len(back.faces) == 0:
            continue
        if abs(front.volume + back.volume - mesh.volume) > 1e-6 * mesh.volume:
            continue
        a, ka, pa = _piece(mesh, front, n, d, opts, log)
        if a is None:
            continue
        b, kb, pb = _piece(mesh, back, n, d, opts, log)
        if b is None:
            continue
        shape = None
        for f in (lambda: b.fuse(a).clean(), lambda: a.fuse(b).clean(), lambda: b.fuse(a), lambda: a.fuse(b)):
            try:                                   # OCC can drop a piece in one order (hybrid_031's script)
                f = f()
            except Exception:
                continue
            if f.isValid() and len(f.Solids()) == 1 and \
                    f.Volume() > max(a.Volume(), b.Volume()) + 0.5 * min(a.Volume(), b.Volume()):
                shape = f
                break
        if shape is None:
            continue
        vol_err = abs(shape.Volume() / float(mesh.volume) - 1)
        if vol_err > 0.01:
            continue
        log(f"  hybrid: cut at the plane {np.round(n, 4).tolist()} . x = {d:.4f} into two pieces ({kb} behind, "
            f"{ka} in front), fused; volume error {100 * vol_err:.3f} % ({time.time() - t0:.1f}s)")
        res = Result(shape=shape, mode="exact")
        res.extras = dict(split=dict(n=n.tolist(), d=float(d), pieces=[(kb, pb), (ka, pa)]), tolerance=tol,
                          volume_error=vol_err,
                          valid=True, passed=True)
        return res
    return None


def reconstruct(mesh, opts, log=print):
    res = _rods_on_base(mesh, opts, log)
    return res if res is not None else split(mesh, opts, log)


def _rods_on_base(mesh, opts, log=print):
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
    keep = _base_faces(mesh, rods, model["segs"], spheres, tol)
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
            # the end disc shows, wholly or its edge only (a slanted rod ending in the base): the end is its plane
            tt = x["t0"] if k == 0 else x["t1"]
            fc = np.asarray(mesh.triangles_center) - x["q"]
            ft = fc @ x["u"]
            fd = np.linalg.norm(fc - np.outer(ft, x["u"]), axis=1)
            disc = (np.abs(N @ x["u"]) > 1 - 1e-6) & (fd < x["r"]) & (np.abs(ft - tt) < 2 * x["r"]) & \
                ((N @ x["u"]) * (1 if k == 1 else -1) > 0)
            if disc.any():
                sg[key] = x["q"] + float(np.median(ft[disc])) * x["u"]
                continue
            e = np.asarray(x["ends"][k], float)
            joined = False                                 # it meets other rods: at a node, or inside another rod
            for j, y in enumerate(rods):
                if j == i:
                    continue
                if min(np.linalg.norm(e - np.asarray(z)) for z in y["ends"]) < R.NODE_GAP * x["r"]:
                    joined = True
                tt = (e - y["q"]) @ y["u"]
                if y["t0"] - y["r"] < tt < y["t1"] + y["r"] and \
                        np.linalg.norm(e - y["q"] - tt * y["u"]) < y["r"] + x["r"]:
                    joined = True
            if joined:
                continue
            p = _extend_into(base, x, k, log)
            if p is None:
                log("  hybrid: a rod end neither shows nor lies inside the base")
                return None
            sg[key] = p
    # rods fused one at a time: the one-shot fuzzy fuse of a truss whose diagonals end inside the chord (their
    # end discs' rims on its surface) kept 71 mm^3 of overlap (hybrid_072)
    model["sequential"] = True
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
    for k in ("part", "result"):
        if k in ns:
            return ns[k]
    if callable(ns.get("build")):          # a construction script: build() makes the part
        return ns["build"]()
    raise KeyError("the piece's script defines no part (names: " + ", ".join(sorted(k for k in ns if not k.startswith("_")))[:300] + ")")


part = piece(BASE).fuse(piece(RODS)).clean()

if __name__ == "__main__":
    cq.exporters.export(cq.Workplane().add(part), sys.argv[1] if len(sys.argv) > 1 else "part.step")
'''), "ok"


def split_code(sp, name, tol, log=print):
    """CadQuery script of a split: each piece's own script, run and fused. None if a piece has none."""
    from to2cad.codegen.exact import generate
    from to2cad.exact import quadshell
    srcs = []
    for k, (kind, payload) in enumerate(sp["pieces"]):
        if kind == "ellipsoids":
            # its face on the cut reaches 1e-3 mm into the other piece: the other piece's script rounds its
            # levels (to 1e-4 mm), and a gap between the two would leave both faces in the fused solid
            import copy
            md = copy.deepcopy(payload)
            n = np.asarray(sp["n"], float)
            for p in md["planes"]:
                if abs(abs(np.asarray(p["n"]) @ n) - 1) < 1e-6 and abs(abs(p["d"]) - abs(sp["d"])) < 1e-6:
                    p["d"] = float(p["d"]) + 1e-3
            code = quadshell.cadquery_code(md, f"{name}_piece{k + 1}")
        else:
            code, _, msg = generate(payload, f"{name}_piece{k + 1}", tol, log=log)
            if code is None:
                return None, f"piece {k + 1}: {msg}"
        srcs.append(code.replace("'''", '"""'))
    head = (f'"""{name}: two pieces on either side of the plane {np.round(sp["n"], 6).tolist()} . x = '
            f'{sp["d"]:.6f}, fused.\nGenerated by to2cad (hybrid). PIECES holds each piece\'s own script; each is '
            'run and its part taken."""\nimport sys\n\nimport cadquery as cq\n\nPIECES = [\n')
    body = "".join("r'''" + c + "''',\n" for c in srcs)
    return (head + body + ''']


def piece(src):
    ns = {"__name__": "piece"}
    exec(src, ns)
    for k in ("part", "result"):
        if k in ns:
            return ns[k]
    if callable(ns.get("build")):          # a construction script: build() makes the part
        return ns["build"]()
    raise KeyError("the piece's script defines no part (names: " + ", ".join(sorted(k for k in ns if not k.startswith("_")))[:300] + ")")


def fuse(a, b):
    """a and b fused: the first of these that gives one valid solid holding the larger piece and most of the
    smaller (they overlap in a thin layer only), with no sliver face: each order, cleaned or not, then fuzzy
    fuses (OCC can drop a piece or leave an invalid solid, differently on Windows and Linux; faces of the two
    pieces a few 1e-6 mm apart leave sliver faces, valid here but not once written to STEP)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.TopTools import TopTools_ListOfShape

    def fuzzy(x, y, v):
        A, B = TopTools_ListOfShape(), TopTools_ListOfShape()
        A.Append(x.wrapped)
        B.Append(y.wrapped)
        op = BRepAlgoAPI_Fuse()
        op.SetArguments(A)
        op.SetTools(B)
        op.SetFuzzyValue(v)
        op.Build()
        return cq.Shape.cast(op.Shape())
    tries = [lambda: a.fuse(b).clean(), lambda: b.fuse(a).clean(), lambda: a.fuse(b), lambda: b.fuse(a),
             lambda: fuzzy(a, b, 1e-5).clean(), lambda: fuzzy(a, b, 1e-4).clean(), lambda: fuzzy(a, b, 1e-3).clean()]
    sliver = 1e-7 * a.BoundingBox().add(b.BoundingBox()).DiagonalLength ** 2
    for t in tries:
        try:
            f = t()
        except Exception:
            continue
        if f.isValid() and len(f.Solids()) == 1 and min(x.Area() for x in f.Faces()) > sliver and \
                f.Volume() > max(a.Volume(), b.Volume()) + 0.5 * min(a.Volume(), b.Volume()):
            return f
    return a.fuse(b).clean()


part = piece(PIECES[0])
for src in PIECES[1:]:
    part = fuse(part, piece(src))

if __name__ == "__main__":
    cq.exporters.export(cq.Workplane().add(part), sys.argv[1] if len(sys.argv) > 1 else "part.step")
'''), "ok"
