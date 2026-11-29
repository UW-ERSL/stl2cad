"""Feature-count routes for exact input (a CAD tessellation; classify.coplanar_fraction >= classify.EXACT_CF).

For each frame axis, three candidate CAD sequences are built on the voxel grid and their features counted:

  extrude   one of the longest runs of identical layers along the axis is the sketch; it is extruded over the part's
            extent; every region of the part outside it (a boss) and every region of it outside the part (a
            pocket, a side hole) is one more feature.
  stepped   every run of at least STEP_MIN identical layers is one extrusion of its own section (thinner runs take
            the nearest such section); leftover regions are features as above.
  revolve   the rings about the axis that the part fills to RING revolved (the envelope); leftover regions are
            features as above, a cut also tested along the radius and the tangent through it (a circular pattern).

A leftover region counts as one feature only when it is one prism along a frame axis clipped by the model (a hole, a
boss, a slot, a pocket, a groove of rectangular section; prism_axis), or, in an extrude or stepped route, one
revolved feature about an axis along the route axis (a groove, a counterbore, a round boss; revolved_about). A route with any other leftover region does not
recreate the part with simple features and is rejected. Every fit must also be exact to one voxel: the voxels
by which a feature misses its region may hold no region thicker than one voxel (thin), so a feature cannot absorb a
member, a rib or a step of the part, whatever their share of the volume. A cut must be reachable by a tool: a
prism cut open at an end along its axis (ends_open), a revolved or radial cut bordering the outside
(touches_outside), and a stack of prism cuts open at an end and narrowing inward from it (nested: a counterbore,
not a hole into a wider cavity). Extrude and stepped models copy layers of the part, so their
leftovers are exact; the revolved image differs from the part by lattice skins on curved faces, which are dropped
(regions thinner than two voxels). A route is rejected when its skins exceed SKIN_TOL of the part's surface voxels, or when the
voxels by which its leftover features miss their regions exceed REC_TOL of the part. 'dropped' reports both together
as a share of the part's volume (the recreate error). The route with the fewest features is the type; ties go to
extrude, then revolve, then stepped. Circular patterns are not merged: n tooth gaps count n features.
"""
import numpy as np
from scipy import ndimage as ndi

STEP_MIN = 2        # voxels: thinnest run of identical layers that is a step of its own
SIMPLE = 0.95       # a leftover region is one prism feature along a frame axis, clipped by the model (prism_axis)
REC_TOL = 0.03      # misfit of the leftover features (voxels they miss by): at most this share of the part
SKIN_TOL = 0.6      # dropped skins (thinner than two voxels): at most this share of the part's surface voxels
SIMPLE_OBL = 0.90   # the same along a direction off the grid (prism_dir)
SIMPLE_REV = 0.97   # a revolved leftover feature: IoU with its rings (revolved_about)
SKETCHES = 6        # extrude: the longest runs of identical layers tried as the sketch
STACK_MAX = 4       # a leftover region may be at most this many stacked prisms
RING = 0.25         # revolve: a ring at least this full is in the revolved envelope (cuts are leftovers)
BOSS_MAX = 0.5      # bosses: at most this share of the part (the base carries the part)
MIN_VOX = 8         # leftover regions under this many voxels are dropped (counted in the skins)
MAX_FEAT = 40       # a route with more features is not reported

EXACT_CF = 0.5      # exact input: at least this share of the area on triangles with an exactly coplanar
                    # neighbour (CAD tessellations of flat-faced parts 0.8..1; TO isosurfaces <= 0.37)

OFF_TOL = 0.05      # off_axis: |n . axis| within this of 0 or 1 (about 3 deg)
LEVEL_TOL = 0.001    # level_planes: a level face is normal to the axis to |n . axis| > 1 - this (2.5 deg)
OFF_MAX = 0.03      # extrude, stepped: at most this share of the area on faces off every frame axis

ORDER = {1: 0, 5: 1, 2: 2}
NAMES = {1: 'extrude', 2: 'stepped', 5: 'revolve'}


def coplanar_fraction(tris):
    """Share of the surface area on triangles with an exactly coplanar neighbour (0.05 deg), as
    stl2cad.pipeline.coplanar_fraction."""
    import trimesh
    m = trimesh.Trimesh(vertices=tris.reshape(-1, 3), faces=np.arange(3 * len(tris)).reshape(-1, 3), process=True)
    if len(m.faces) == 0 or m.area <= 0:
        return 0.0
    adj = m.face_adjacency[m.face_adjacency_angles < np.radians(0.05)]
    flat = np.zeros(len(m.faces), bool)
    flat[adj.ravel()] = True
    return float(m.area_faces[flat].sum() / m.area)


def thin(M):
    """M holds no region thicker than one voxel (what is left after an opening by a 2 x 2 x 2 cube is under
    MIN_VOX): a misfit from rasterization, not a missing member, rib or step."""
    return int(ndi.binary_opening(M, np.ones((2, 2, 2), bool)).sum()) < MIN_VOX


def prism_dir(C, R, cut, d):
    """prism_axis along an arbitrary unit direction d (crop coordinates): C against the voxels of its bounding box
    whose projection normal to d falls on C's projection and whose position along d lies within C's extent."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    e1 = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(d, e1)
    Q = np.argwhere(np.ones(C.shape, bool)).astype(float)
    t, a, b = Q @ d, np.round(Q @ e1).astype(int), np.round(Q @ e2).astype(int)
    c = C.ravel()
    key = (a - a.min()) * (b.max() - b.min() + 1) + (b - b.min())
    hit = np.isin(key, np.unique(key[c])) & (t >= t[c].min() - 0.5) & (t <= t[c].max() + 0.5)
    ref = hit & (R.ravel() if cut else ~R.ravel())
    if c.sum() < SIMPLE_OBL * ref.sum() or not thin((ref ^ c).reshape(C.shape)):
        return None
    return int((ref ^ c).sum())


def revolved_about(C, R, cut, ax):
    """The leftover region C is one revolved feature about an axis along ax (crop axis index) through its centroid
    (a groove, a counterbore, a round boss), clipped by the model: IoU of C with (C's rings filled to half) & R
    (cut) or minus R (boss) >= SIMPLE_REV. Returns the voxels it misses by, or None."""
    W, Rm = np.moveaxis(C, ax, -1), np.moveaxis(R, ax, -1)
    c = np.argwhere(W).mean(0)
    I, J = np.meshgrid(np.arange(W.shape[0]), np.arange(W.shape[1]), indexing='ij')
    rg = np.round(np.hypot(I - c[0], J - c[1])).astype(int)
    Nl = np.bincount(rg.ravel())
    rev = np.zeros_like(W)
    for z in range(W.shape[2]):
        o = np.bincount(rg[W[..., z]], minlength=len(Nl))
        rev[..., z] = (o >= 0.5 * Nl)[rg]
    rev &= Rm if cut else ~Rm
    if (W & rev).sum() < SIMPLE_REV * (W | rev).sum() or not thin(W ^ rev):
        return None
    return int((W ^ rev).sum())


def ends_open(C, ctx, a):
    """(low end open, high end open) of the cut region C along crop axis a: the model layer just past C's extent
    holds at most a tenth of C's projection (or lies past the grid). ctx = (model, slice of C's bounding box)."""
    model, sl = ctx
    P = C.any(a)
    out = []
    for idx in (sl[a].start - 1, sl[a].stop):
        if idx < 0 or idx >= model.shape[a]:
            out.append(True)
            continue
        full = list(sl)
        full[a] = idx
        out.append(bool((model[tuple(full)] & P).sum() <= 0.1 * P.sum()))
    return tuple(out)


def touches_outside(C, ctx):
    """The cut region C borders space outside the model (or the grid's edge): a cut a tool can reach."""
    model, sl = ctx
    if any(s_.start == 0 or s_.stop == n for s_, n in zip(sl, model.shape)):
        return True
    pad = tuple(slice(s_.start - 1, s_.stop + 1) for s_ in sl)
    Cp = np.zeros([s_.stop - s_.start for s_ in pad], bool)
    Cp[1:-1, 1:-1, 1:-1] = C
    ring = ndi.binary_dilation(Cp) & ~Cp
    return bool((ring & ~model[pad]).any())


def nested(S, lo, hi):
    """Sections S (in order along the axis) of a stacked cut entered from its open end(s): each section deeper
    in lies within the one before it (a counterbore, a stepped hole), else the cut is an undercut no tool reaches."""
    def inside(A, B):                        # B within A, to rasterization
        return (B & ~A).sum() <= 0.05 * B.sum() + 2
    k = len(S)
    down = [inside(S[i], S[i + 1]) for i in range(k - 1)]          # from the low end inward
    up = [inside(S[i + 1], S[i]) for i in range(k - 1)]            # from the high end inward
    if lo and all(down) or hi and all(up):
        return True
    return lo and hi and any(all(down[:m]) and all(up[m:]) for m in range(k))


def prism_axis(C, R, cut, dirs=(), ctx=None):
    """(voxels by which the best single feature misses the leftover region C, its crop axis: the prism's axis or
    the axis of a revolved feature; None along a radius), or None when no feature fits: a prism
    along a frame axis clipped by the model (a cut is C = (the box over its projection along the axis) & model, a
    boss C = that box minus the model, to SIMPLE), else along one of dirs (prism_dir; 'rev<axis>': revolved_about).
    C and R (the model) are cropped to C's bounding box."""
    n = int(C.sum())
    best = None
    for a in range(3):
        box = np.broadcast_to(np.expand_dims(C.any(a), a), C.shape)
        ref = (box & R) if cut else (box & ~R)
        if n >= SIMPLE * ref.sum() and thin(ref & ~C) and (not cut or ctx is None or any(ends_open(C, ctx, a))):
            e = int(ref.sum()) - n
            if best is None or e < best[0]:
                best = (e, a)
    if best is not None:
        return best
    if cut and ctx is not None and not touches_outside(C, ctx):
        return None
    for d in dirs:
        e = revolved_about(C, R, cut, int(d[3])) if isinstance(d, str) else prism_dir(C, R, cut, d)
        if e is not None and (best is None or e < best[0]):
            best = (e, int(d[3]) if isinstance(d, str) else None)
    return best


def stacked(C, R, cut, ctx=None):
    """Fewest stacked prism features (prism_axis on each run of identical layers along one axis) that make up C,
    or None when no axis gives at most STACK_MAX. A stacked cut must be open at an end along the axis and narrow
    inward from it (nested)."""
    best = None
    for a in range(3):
        Ca, Ra = np.moveaxis(C, a, -1), np.moveaxis(R, a, -1)
        n, err, S = 0, 0, []
        for z0, z1 in runs(Ca):
            if not Ca[..., z0].any():
                continue
            e = prism_axis(Ca[..., z0:z1], Ra[..., z0:z1], cut)
            n, err = (n + 1, err + e[0]) if e is not None else (STACK_MAX + 1, err)
            S.append(Ca[..., z0])
            if n > STACK_MAX:
                break
        if n > STACK_MAX:
            continue
        if cut and ctx is not None and not nested(S, *ends_open(C, ctx, a)):
            continue
        if best is None or n < best[0]:
            best = (n, err, a)
    return best


def leftovers(M, model, cut, skins, dirs=None):
    """Simple features in the leftover mask M (model & ~part: cuts; part & ~model: bosses): (count, dropped voxels,
    misfit, ok, boss volume, partial: features along the route axis, crop axis 2, that do not run its whole
    extent, each adding a level plane). skins: drop regions thinner than two voxels first (revolve: ring rasterization);
    dropped counts those and regions under MIN_VOX, misfit the voxels by which the features miss their regions."""
    M2 = ndi.binary_opening(M, np.ones((2, 2, 2), bool)) if skins else M
    dropped = int(M.sum() - M2.sum())
    lab, n = ndi.label(M2, np.ones((3, 3, 3)))
    count, vol, misfit, partial = 0, 0, 0, 0
    for k, sl in enumerate(ndi.find_objects(lab), 1):
        C = lab[sl] == k
        if C.sum() < MIN_VOX:
            dropped += int(C.sum())
            continue
        vol += int(C.sum())
        e = prism_axis(C, model[sl], cut, tuple(dirs(sl, C)) if dirs else (), (model, sl))
        if e is None:
            e = stacked(C, model[sl], cut, (model, sl))   # touching features (a face pocket and an end step)
            if e is None:
                return count, dropped, misfit, False, vol, partial
            nf, e = e[0], (e[1], e[2])
        else:
            nf = 1
        count += nf
        misfit += e[0]
        if e[1] == 2 and C.shape[2] < model.shape[2]:     # along the route axis, not over its whole extent:
            partial += nf                                 # a step (a pocket, a boss) adds a level plane
    return count, dropped, misfit, True, vol, partial


def runs(W):
    """Runs of identical consecutive layers of W (last axis): list of (start, stop)."""
    L = W.shape[-1]
    out, s = [], 0
    for z in range(1, L + 1):
        if z == L or not np.array_equal(W[..., z], W[..., s]):
            out.append((s, z))
            s = z
    return out


def finish(kind, ax, base_feats, model, W, nV, why, skins=False, dirs=None):
    c1, d1, m1, ok1, v1, p1 = leftovers(W & ~model, model, False, skins, dirs)
    c2, d2, m2, ok2, _, p2 = leftovers(model & ~W, model, True, skins, dirs)
    surf = max(int((W & ~ndi.binary_erosion(W)).sum()), 1)
    drop, mis = (d1 + d2) / surf, (m1 + m2) / max(nV, 1)
    ok = ok1 and ok2 and drop <= SKIN_TOL and mis <= REC_TOL and v1 <= BOSS_MAX * nV
    n = base_feats + c1 + c2
    return dict(type=kind, axis=ax, features=n, bosses=c1, cuts=c2, base=base_feats, partial=p1 + p2,
                skins=round(drop, 4),
                dropped=round(mis + (d1 + d2) / max(nV, 1), 4),
                ok=bool(ok and n <= MAX_FEAT), note=why)


def along(sl, C):                            # leftovers of an extrude or stepped route: also revolved about
    return ('rev2',)                         # an axis along the route axis (crop axis 2)


def extrude_route(V, ax):
    """The best of the SKETCHES longest runs of identical layers as the sketch (fewest features, valid first)."""
    W = np.moveaxis(V, ax, -1)
    ext = np.flatnonzero(W.any((0, 1)))
    W = W[..., ext[0]:ext[-1] + 1]
    best = None
    for r in sorted(runs(W), key=lambda t: t[0] - t[1])[:SKETCHES]:
        model = np.repeat(W[..., r[0]][..., None], W.shape[-1], -1)
        x = finish(1, ax, 1, model, W, int(W.sum()), 'sketch = layers %d..%d of %d' % (r[0], r[1], W.shape[-1]),
                   dirs=along)
        if best is None or (not best['ok'], best['features']) > (not x['ok'], x['features']):
            best = x
    return best


def stepped_route(V, ax):
    W = np.moveaxis(V, ax, -1)
    ext = np.flatnonzero(W.any((0, 1)))
    W = W[..., ext[0]:ext[-1] + 1]
    rs = runs(W)
    thick = [r for r in rs if r[1] - r[0] >= STEP_MIN]
    if len(thick) < 2:
        return None
    mid = np.array([(r[0] + r[1] - 1) / 2 for r in thick])
    model = np.zeros_like(W)
    for z in range(W.shape[-1]):
        inside = [r for r in thick if r[0] <= z < r[1]]
        r = inside[0] if inside else thick[int(np.argmin(np.abs(mid - z)))]
        model[..., z] = W[..., r[0]]
    return finish(2, ax, len(thick), model, W, int(W.sum()), '%d steps' % len(thick), dirs=along)


def revolve_route(V, D, ax):
    u = [k for k in range(3) if k != ax]
    best = None
    for c in (np.argwhere(D).mean(0), np.argwhere(V).mean(0)):
        W = np.moveaxis(V, (u[0], u[1], ax), (0, 1, 2))
        I, J = np.meshgrid(np.arange(W.shape[0]), np.arange(W.shape[1]), indexing='ij')
        rg = np.round(np.hypot(I - c[u[0]], J - c[u[1]])).astype(int)
        m = int(rg.max()) + 2
        g = np.arange(-m, m + 1)
        rr = np.round(np.hypot(g[:, None] - c[u[0]] % 1, g[None, :] - c[u[1]] % 1)).astype(int).ravel()
        N = np.bincount(rr[rr <= m], minlength=m + 1)[:m + 1]
        model = np.zeros_like(W)
        for z in range(W.shape[2]):
            S = W[..., z]
            if not S.any():
                continue
            o = np.bincount(rg[S], minlength=m + 1)[:m + 1]
            model[..., z] = (o >= RING * N)[rg]
        iou = (model & W).sum() / max((model | W).sum(), 1)
        if best is None or iou > best[0]:
            best = (iou, model, W, (c[u[0]], c[u[1]]))
    cx, cy = best[3]

    def radial(sl, C):                       # a cut in a circular pattern runs along the radius through it
        p = np.argwhere(C).mean(0) + [s_.start for s_ in sl]
        v = np.array([p[0] - cx, p[1] - cy, 0.0])
        if np.hypot(v[0], v[1]) < 1:
            return ()
        v /= np.linalg.norm(v)
        return (v, np.array([-v[1], v[0], 0.0]))
    r = finish(5, ax, 1, best[1], best[2], int(best[2].sum()), 'revolved envelope IoU %.3f' % best[0], skins=True,
               dirs=radial)
    return r


def exact_routes(V, D, axes_axisym=()):
    """Candidate routes along the frame axes; revolve only about the axes in axes_axisym."""
    out = []
    for ax in range(3):
        out.append(extrude_route(V, ax))
        s = stepped_route(V, ax)
        if s:
            out.append(s)
    for ax in axes_axisym:
        out.append(revolve_route(V, D, ax))
    return out


def off_axis(tris):
    """Area share of the part's faces (triangles, in the frame) whose normal is neither parallel nor perpendicular
    to some frame axis, to OFF_TOL. An extrusion with prism cuts and bosses along frame axes, chamfers and fillets
    on edges along frame axes included, has none; a round rod lying across the extrusion, or any face sloped in two
    directions, has many. Voxels cannot tell a round rod from a square bar of the same width at a few voxels."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    a = np.linalg.norm(n, axis=1)
    ok = a > 0
    n, a = n[ok] / a[ok, None], a[ok]
    c = np.abs(n)                                            # |n . e_k| for the three frame axes
    good = ((c < OFF_TOL) | (c > 1 - OFF_TOL)).any(1)
    return float(a[~good].sum() / max(a.sum(), 1e-12))


def pick(rs, tris=None):
    """The valid route with the fewest features (ties: extrude, revolve, stepped). With the part's triangles in
    the frame (tris), extrude and stepped routes also need off_axis(tris) <= OFF_MAX."""
    if tris is not None and off_axis(tris) > OFF_MAX:
        rs = [r for r in rs if r['type'] == 5]
    ok = [r for r in rs if r['ok']]
    if not ok:
        return None
    return min(ok, key=lambda r: (r['features'], ORDER[r['type']]))


def level_planes(tris, ax, h):
    """Distinct planes normal to frame axis ax that carry faces of the part (normal to the axis to LEVEL_TOL: a facet of a coarsely tessellated cylinder within
    OFF_TOL is not a level face), at
    least (2 h)^2 of area and 2 h of mean width (area / span) each, planes within h merged: 2 for an extrude, 3 or more for a stepped part (a step, a
    pocket or a boss along the axis adds one, however its route fits it)."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    a = np.linalg.norm(n, axis=1)
    ok = a > 0
    n, a, c = n[ok] / a[ok, None], a[ok] / 2, tris[ok].mean(1)
    m = np.abs(n[:, ax]) > 1 - LEVEL_TOL
    if not m.any():
        return 0
    z, w, q = c[m, ax], a[m], np.delete(c[m], ax, axis=1)
    o = np.argsort(z)
    z, w, q = z[o], w[o], q[o]
    cut = np.flatnonzero(np.diff(z) > h) + 1                 # clusters of face positions along the axis
    k = 0
    for wg, qg in zip(np.split(w, cut), np.split(q, cut)):
        A = wg.sum()
        if A < (2 * h) ** 2:
            continue
        span = float(np.ptp(qg, axis=0).max()) if len(qg) > 1 else 0.0
        if A / max(span, h) >= 2 * h:                        # a face, not the facet strip along a cylinder's
            k += 1                                           # top or bottom line (a side hole, a side boss)
    return k


def route_type(r):
    """Type of a route by its level planes along the route axis (slide definitions): an extrude has two; with
    three or more (r['levels'], from level_planes on the mesh) an extrude route is stepped."""
    return 2 if r['type'] == 1 and r.get('levels', 2) >= 3 else r['type']


def describe(r):
    return '%s along %s: %d feature(s) (%d base, %d boss(es), %d cut(s)%s), %s' % (
        NAMES[r['type']], 'xyz'[r['axis']], r['features'], r['base'], r['bosses'], r['cuts'],
        ', %d level planes' % r['levels'] if r.get('levels', 2) >= 3 and r['type'] == 1 else '',
        r['note'])
