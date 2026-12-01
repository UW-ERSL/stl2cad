"""Randomized exact test models with known types: N instances per generator, written as case folders
OUT/NN_TYPE/NAME_SEED/ holding NAME_SEED_design.stl (and NAME_SEED_envelope.stl with --envelope) and truth.json
(type, parameters, and cad_check: 'exact' when the script reproduces both solids). The true model goes to the case's
truth folder under out/ (cadtrace.truth_dir): NAME_SEED.step (the design as an exact B-rep) and NAME_SEED_cad.py (a
CadQuery script that rebuilds design and envelope; cadtrace.py). Units mm.

Each generator draws its dimensions, counts and placements from a seeded RNG, so a case is reproduced from
(generator, seed). The type is known by construction. Boundary generators sit near a decision between two
tests (a gear or near-round thin plate: extrude, not axisymmetric; a revolved cup: axisymmetric); they are drawn
within the extrude and axisymmetric sets (mixed). 840 models: 80 per basic type, 20 masses, 100 hybrids.

Usage (from the repository root):  python -m to2cad.testbed.gen_random [OUT] [--jobs N] [--only NAME ...]   (OUT: data/exact-generated)
"""
import argparse, json, math, os, sys, traceback
import numpy as np
import cadquery as cq

from to2cad.testbed import cadtrace
from to2cad.testbed import exact_models
from to2cad.testbed.exact_models import TYPES, sphere, torus, circle, box, rod


OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'exact-generated')


def wp(s):
    return s.val() if isinstance(s, cq.Workplane) else s


def holes_in(rng, x0, y0, x1, y1, n, rmin, rmax, avoid=()):
    """Up to n non-overlapping circles (x, y, r) inside the rectangle, clear of each other and of `avoid`."""
    out = list(avoid)
    res = []
    for _ in range(40 * n):
        if len(res) == n:
            break
        r = rng.uniform(rmin, rmax)
        if x1 - x0 < 4 * r or y1 - y0 < 4 * r:
            continue
        x, y = rng.uniform(x0 + 2 * r, x1 - 2 * r), rng.uniform(y0 + 2 * r, y1 - 2 * r)
        if all(math.hypot(x - a, y - b) > r + c + 3 for a, b, c in out):
            out.append((x, y, r))
            res.append((x, y, r))
    return res


def outline(rng, L, W):
    """A 2D outline in [0, L] x [0, W]: rectangle, rounded rectangle, L-shape or random convex polygon."""
    k = rng.integers(4)
    if k == 0:
        return cq.Workplane('XY').rect(L, W, centered=False), 'rectangle'
    if k == 1:
        r = rng.uniform(0.1, 0.35) * min(L, W)
        return cq.Workplane('XY').center(L / 2, W / 2).rect(L, W).extrude(1).edges('|Z').fillet(r).faces('<Z') \
            .wires().toPending(), 'rounded rectangle'
    if k == 2:
        a, b = rng.uniform(0.35, 0.7) * L, rng.uniform(0.35, 0.7) * W
        return cq.Workplane('XY').polyline([(0, 0), (L, 0), (L, b), (a, b), (a, W), (0, W)]).close(), 'L-shape'
    n = rng.integers(5, 9)
    ang = np.sort(rng.uniform(0, 2 * np.pi, n))
    pts = [(L / 2 + 0.5 * L * math.cos(t), W / 2 + 0.5 * W * math.sin(t)) for t in ang]
    return cq.Workplane('XY').polyline(pts).close(), 'convex polygon'


def prism(rng, L, W, H, nh):
    o, kind = outline(rng, L, W)
    s = wp(o.extrude(H))
    hs = holes_in(rng, 0.15 * L, 0.15 * W, 0.85 * L, 0.85 * W, nh, 2.0, max(2.5, min(L, W) / 7))
    for x, y, r in hs:
        s = s.cut(cq.Solid.makeCylinder(r, H + 2, cq.Vector(x, y, -1)))
    return s, kind, len(hs)


# ------------------------------------------------------------------------------------------ basic types
def g_extrude(rng):
    L, W, H = rng.uniform(60, 160), rng.uniform(30, 90), rng.uniform(8, 40)
    s, kind, nh = prism(rng, L, W, H, int(rng.integers(0, 8)))
    info = dict(regions=['%s, %d holes, depth %.1f' % (kind, nh, H)])
    dom = box(L, W, H)
    if rng.random() < 0.15:                                    # tilted in its box (sheared, clipped)
        deg = rng.uniform(10, 40)
        k = math.tan(math.radians(deg))
        s = s.transformGeometry(cq.Matrix([[1, 0, k, 0], [0, 1, 0, 0], [0, 0, 1, 0]])).intersect(wp(dom))
        info.update(direction=[k / math.hypot(k, 1), 0.0, 1 / math.hypot(k, 1)], tilt_deg=deg)
    return dom, s, info


EDGE_M = 2.0       # g_stepped: margin (mm) between a feature and the base's outer edge


def g_stepped(rng):
    """Base prism with bosses to one or two higher levels, bores, blind pockets and through holes, all along z.
    Every boss, bore, pocket and hole lies inside the base's outline with a margin of EDGE_M (no feature straddles
    an outer edge: a boss hanging over the edge is no easy case for a human)."""
    L, W = rng.uniform(60, 150), rng.uniform(30, 90)
    t0 = rng.uniform(4, 10)
    base, kind, _ = prism(rng, L, W, t0, 0)

    def inside(x, y, r, square=False):                       # the footprint, grown by EDGE_M, within the base
        e = r + EDGE_M
        fp = cq.Solid.makeBox(2 * e, 2 * e, t0, cq.Vector(x - e, y - e, 0)) if square else \
            cq.Solid.makeCylinder(e, t0, cq.Vector(x, y, 0))
        return abs(base.intersect(fp).Volume() - fp.Volume()) <= 1e-6 * fp.Volume()

    levels = sorted(set(round(t0 + rng.uniform(4, 20), 1) for _ in range(rng.integers(1, 3))))
    nb = int(rng.integers(1, 5))
    for _ in range(50):                                      # bosses inside the outline (at least one)
        bs = [(x, y, r, rng.random() >= 0.6) for x, y, r in
              holes_in(rng, 0.1 * L, 0.1 * W, 0.9 * L, 0.9 * W, nb, 4, max(5, min(L, W) / 5))]
        bs = [b for b in bs if inside(*b)]
        if bs:
            break
    else:
        raise ValueError('no boss fits inside the base outline')
    s = base
    for i, (x, y, r, sq) in enumerate(bs):
        h = levels[i % len(levels)]
        boss = cq.Solid.makeBox(2 * r, 2 * r, h, cq.Vector(x - r, y - r, 0)) if sq else \
            cq.Solid.makeCylinder(r, h, cq.Vector(x, y, 0))
        s = s.fuse(boss)
        if rng.random() < 0.5:                                 # bore through the boss
            s = s.cut(cq.Solid.makeCylinder(0.5 * r, h + 2, cq.Vector(x, y, -1)))
    avoid = [(x, y, r) for x, y, r, _ in bs]
    for x, y, r in holes_in(rng, 0.1 * L, 0.1 * W, 0.9 * L, 0.9 * W, int(rng.integers(0, 3)), 3, 8, avoid=avoid):
        if not inside(x, y, r):
            continue
        if rng.random() < 0.5:                                 # blind pocket from the top of the base
            s = s.cut(cq.Solid.makeCylinder(r, t0, cq.Vector(x, y, 0.5 * t0)))
        else:
            s = s.cut(cq.Solid.makeCylinder(r, t0 + 2, cq.Vector(x, y, -1)))
    H = max(levels)
    return box(L, W, H), s.clean(), dict(regions=['%s base %.1f' % (kind, t0), '%d bosses to %s' % (len(bs), levels)],
                                         levels=[t0] + levels)


def g_height(rng):
    """Plate whose thickness varies continuously in x and in y (ruled loft of sections along x, each with a top
    edge that varies along y), centred or anchored, with optional holes: not a prism along any axis. The loft is
    ruled: a smooth loft through the sections overshoots between them (an anchored plate dipped up to 11 below its
    flat base and rose to 33 at a largest thickness of 19)."""
    L, W = rng.uniform(80, 160), rng.uniform(30, 80)
    nx, ny = int(rng.integers(4, 8)), int(rng.integers(3, 6))
    while True:
        T = rng.uniform(4, 20, (nx, ny))
        if T.max() / T.min() >= 1.8 and np.ptp(T, axis=1).max() >= 4 and np.ptp(T, axis=0).max() >= 4:
            break
    H = T.max()
    anchored = rng.random() < 0.5
    ys = np.linspace(0, W, ny)
    secs = []
    for i in range(nx):
        x = L * i / (nx - 1)
        bot = [cq.Vector(x, y, 0.0 if anchored else H / 2 - t / 2) for y, t in zip(ys, T[i])]
        top = [cq.Vector(x, y, (t if anchored else H / 2 + t / 2)) for y, t in zip(ys, T[i])]
        e = [cq.Edge.makeSpline(bot), cq.Edge.makeLine(bot[-1], top[-1]),
             cq.Edge.makeSpline(top[::-1]), cq.Edge.makeLine(top[0], bot[0])]
        secs.append(cq.Wire.assembleEdges(e))
    s = cq.Solid.makeLoft(secs, ruled=True)
    for x, y, r in holes_in(rng, 0.1 * L, 0.15 * W, 0.9 * L, 0.85 * W, int(rng.integers(0, 4)), 3, W / 5):
        s = s.cut(cq.Solid.makeCylinder(r, H + 2, cq.Vector(x, y, -1)))
    bb = s.BoundingBox()
    return box(L, W, bb.zmax - min(0, bb.zmin), 0, 0, min(0, bb.zmin)), s, dict(
        regions=['plate, thickness %.1f to %.1f varying in x and y, %s' % (T.min(), T.max(),
                                                                         'anchored' if anchored else 'centred')])


def g_sandwich(rng):
    L, W, H = rng.uniform(80, 160), rng.uniform(30, 80), rng.uniform(15, 40)
    t, wt = rng.uniform(2, 4), rng.uniform(2, 4)
    faces = box(L, W, t).union(box(L, W, t, 0, 0, H - t))
    for x, y, r in holes_in(rng, 0.1 * L, 0.15 * W, 0.9 * L, 0.85 * W, int(rng.integers(0, 6)), 3, W / 5):
        faces = faces.cut(cq.Workplane().add(cq.Solid.makeCylinder(r, H, cq.Vector(x, y, 0))))
    webs = box(L, wt, H - 2 * t, 0, 0, t).union(box(L, wt, H - 2 * t, 0, W - wt, t))
    nw = int(rng.integers(2, 6))
    for k in range(nw):
        webs = webs.union(box(wt, W, H - 2 * t, k * (L - wt) / (nw - 1), 0, t))
    return box(L, W, H), wp(faces.union(webs)), dict(regions=['faces %.1f' % t, 'webs %.1f, %d cross webs' % (wt, nw)])


def revolve(pts):
    return wp(cq.Workplane('XZ').polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0)))


def g_axisym(rng):
    n = int(rng.integers(3, 7))
    z = np.sort(rng.uniform(0, 1, n - 1)) * rng.uniform(20, 80)
    z = np.concatenate([[0], z, [z[-1] + rng.uniform(5, 30)]])
    R = rng.uniform(15, 60)
    while True:
        r = rng.uniform(0.35, 1.0, n) * R
        if r.max() / r.min() > 1.3:
            break
    ri = rng.uniform(0.1, 0.6) * r.min() if rng.random() < 0.6 else 0.0
    pts = [(ri, z[0])]
    for i in range(n):
        pts += [(r[i], z[i]), (r[i], z[i + 1])]
    pts += [(ri, z[-1])]
    if ri == 0:
        pts = [(0, z[0])] + pts[1:-1] + [(0, z[-1])]
    s = revolve(pts)
    bb = s.BoundingBox()
    return box(bb.xlen, bb.ylen, bb.zlen, bb.xmin, bb.ymin, bb.zmin), s, dict(
        regions=['%d radius steps, bore %.1f' % (n, ri)], axis='z')


STRIP = 8          # g_plates: a plate cut by another keeps at least this many thicknesses on each side


def g_plates(rng):
    S = rng.uniform(80, 150, 3)
    t = rng.uniform(3, 8)
    parts = []
    for ax in range(3):                                        # one plate per axis, at an edge of the box or far
        m = STRIP * t                                          # enough in that the plates it crosses keep strips
        inner = rng.random() < 0.5 and S[ax] - t - 2 * m > 0  # of >= STRIP t on both sides (a strip of 1.5 to 4 t
        lo = rng.uniform(m, S[ax] - t - m) if inner else (0 if rng.random() < 0.5 else S[ax] - t)  # is no plate)
        d = list(S); o = [0, 0, 0]
        d[ax] = t; o[ax] = lo
        parts.append(box(*d, *o))
    s = parts[0].union(parts[1]).union(parts[2])
    # a brace plate inclined to all three axes (else every face is parallel or normal to z and the part is a
    # stack of prisms along z, which is fewer features than its plates)
    tilt = rng.uniform(20, 45)
    br = cq.Workplane().box(math.hypot(S[0], S[1]) * 0.9, t, S[2] * 0.8).val() \
        .rotate(cq.Vector(), cq.Vector(1, 0, 0), tilt) \
        .rotate(cq.Vector(), cq.Vector(0, 0, 1), math.degrees(math.atan2(S[1], S[0]))) \
        .translate(cq.Vector(S[0] / 2, S[1] / 2, S[2] / 2))
    s = s.union(cq.Workplane().add(br))
    s = wp(s.intersect(box(*S)))
    return box(*S), s, dict(regions=['3 plates, one per axis, t %.1f, brace tilted %.0f deg' % (t, tilt)])


def seg_dist(p, q, a, b):
    """Shortest distance between segments pq and ab (sampled)."""
    t = np.linspace(0, 1, 41)
    X = p + np.outer(t, q - p)
    Y = a + np.outer(t, b - a)
    return float(np.linalg.norm(X[:, None] - Y[None], axis=2).min())


def g_frame(rng):
    """Random 3D frame of straight rods: a spanning tree of short edges plus a few chords between random nodes.
    Members are kept apart as a designer would: nodes at least 16 r apart (rods of 5 diameters or more between
    node spheres), rods meeting at a node at least 30 deg apart, and rods that share no node at least 4 r apart."""
    S = rng.uniform(110, 170, 3)
    r = rng.uniform(2, 3.5)
    n = int(rng.integers(6, 12))
    tries = 0
    while True:                                                 # nodes at least 16 r apart: rods >= 5 diameters
        P = rng.uniform(0.08, 0.92, (n, 3)) * S
        D = np.linalg.norm(P[:, None] - P[None], axis=2)
        if D[np.triu_indices(n, 1)].min() > 16 * r:
            break
        tries += 1
        if tries % 200 == 0 and n > 5:
            n -= 1
        if tries % 2000 == 0:
            r *= 0.9

    def ok(e, edges):
        i, j = e
        for k, l in edges:
            sh = {i, j} & {k, l}
            if sh:
                c = sh.pop()
                u = P[j if c == i else i] - P[c]
                v = P[l if c == k else k] - P[c]
                if np.dot(u, v) / np.linalg.norm(u) / np.linalg.norm(v) > math.cos(math.radians(30)):
                    return False
            elif seg_dist(P[i], P[j], P[k], P[l]) < 4 * r:
                return False
        return all(seg_dist(P[i], P[j], P[m], P[m]) >= 4 * r for m in range(n) if m not in (i, j))

    edges, inT = [], {0}
    while len(inT) < n:                                         # random spanning tree, short edges that fit
        out = [j for j in range(n) if j not in inT]
        cand = sorted(((i, j) for i in inT for j in out), key=lambda e: D[e] * rng.uniform(1, 1.6))
        e = next((e for e in cand if ok(e, edges)), None)
        if e is None:
            break
        edges.append(e); inT.add(e[1])
    keep = sorted(inT)
    for _ in range(int(rng.integers(1, n // 2 + 1)) * 4):
        if len(edges) >= len(keep) - 1 + n // 2:
            break
        i, j = (int(x) for x in rng.choice(keep, 2, replace=False))
        if (i, j) not in edges and (j, i) not in edges and ok((i, j), edges):
            edges.append((i, j))
    assert len(keep) >= 4, 'too few nodes fit'
    s = rod(P[edges[0][0]], P[edges[0][1]], r)
    for i, j in edges[1:]:
        s = s.fuse(rod(P[i], P[j], r))
    for m in keep:
        s = s.fuse(sphere(1.5 * r).translate(cq.Vector(*P[m])))
    s = s.clean()
    Q = P[keep]
    mn = Q.min(0) - 2 * r; mx = Q.max(0) + 2 * r
    return box(*(mx - mn), *mn), s, dict(regions=['%d rods r %.1f, %d nodes' % (len(edges), r, len(keep))])


def arc_rod(a, m, b, r):
    e = cq.Edge.makeThreePointArc(cq.Vector(*a), cq.Vector(*m), cq.Vector(*b))
    w = cq.Wire.assembleEdges([e])
    prof = circle(r, e.startPoint(), e.tangentAt(0))
    return cq.Solid.sweep(prof, [], w, isFrenet=True)


def g_curved(rng):
    if rng.random() < 0.5:                                      # helical rods between two rings
        R, h, r = rng.uniform(25, 60), rng.uniform(60, 140), rng.uniform(2, 4)
        k = int(rng.integers(2, 7)); turn = rng.uniform(0.2, 0.4)
        parts = []
        for i in range(k):
            hx = cq.Wire.makeHelix(pitch=(h - 2 * r) / turn, height=h - 2 * r, radius=R) \
                .rotate(cq.Vector(), cq.Vector(0, 0, 1), 360.0 * i / k).translate(cq.Vector(0, 0, r))
            parts.append(cq.Solid.sweep(circle(r, hx.startPoint(), hx.tangentAt(0)), [], hx,
                                        isFrenet=True))
        for zz in (r, h - r):
            parts.append(torus(R, r).translate(cq.Vector(0, 0, zz)))
        s = parts[0]
        for p in parts[1:]:
            s = s.fuse(p).clean()
        assert s.Volume() > 0.85 * sum(p.Volume() for p in parts), 'fuse lost a member'
        dom = box(2 * R + 4 * r, 2 * R + 4 * r, h, -R - 2 * r, -R - 2 * r, 0)
        return dom, s, dict(regions=['%d helical rods r %.1f, turn %.2f, 2 rings' % (k, r, turn)])
    S = rng.uniform(110, 170, 3)                                # bent arcs between nodes, kept apart
    r = rng.uniform(2, 3.5)
    n = int(rng.integers(4, 7))
    tries = 0
    while True:
        P = rng.uniform(0.15, 0.85, (n, 3)) * S
        D = np.linalg.norm(P[:, None] - P[None], axis=2)
        if D[np.triu_indices(n, 1)].min() > 16 * r:
            break
        tries += 1
        if tries % 300 == 0:
            n, r = max(3, n - 1), r * 0.95
    arcs, polys = [], []
    for i in range(n - 1 + int(rng.integers(0, 2))):
        a, b = P[i % n], P[(i + 1) % n]
        for _ in range(20):
            d = b - a
            v = np.cross(d, rng.normal(size=3)); v /= np.linalg.norm(v)
            m = (a + b) / 2 + v * np.linalg.norm(d) * rng.uniform(0.15, 0.3)
            t = np.linspace(0, 1, 31)[:, None]                  # quadratic through a, m, b (close to the arc)
            Q = (1 - t) ** 2 * a + 2 * t * (1 - t) * (2 * m - (a + b) / 2) + t ** 2 * b
            inner = Q[3:-3]
            far_nodes = [p for k, p in enumerate(P) if k not in (i % n, (i + 1) % n)]
            ok = all(np.linalg.norm(inner - p, axis=1).min() >= 4 * r for p in far_nodes) and \
                all(np.linalg.norm(inner[:, None] - R[3:-3][None], axis=2).min() >= 4 * r for R in polys)
            for R in polys:                                     # arcs leaving a shared node >= 30 deg apart
                for e0, e1 in ((Q[0], Q[1]), (Q[-1], Q[-2])):
                    for g0, g1 in ((R[0], R[1]), (R[-1], R[-2])):
                        u, w = e1 - e0, g1 - g0
                        if np.allclose(e0, g0) and np.dot(u, w) / np.linalg.norm(u) / np.linalg.norm(w) > \
                                math.cos(math.radians(30)):
                            ok = False
            if ok:
                arcs.append((a, m, b)); polys.append(Q)
                break
    assert arcs, 'no arc fits'
    s = None
    used = set()
    for (a, m, b) in arcs:
        p = arc_rod(a, m, b, r)
        s = p if s is None else s.fuse(p)
    for k in range(n):
        if any(np.allclose(P[k], A[0]) or np.allclose(P[k], A[2]) for A in arcs):
            s = s.fuse(sphere(1.5 * r).translate(cq.Vector(*P[k])))
    s = s.clean()
    assert s.Volume() > 0.85 * sum(arc_rod(a, m, b, r).Volume() for a, m, b in arcs), 'fuse lost a member'
    bb = s.BoundingBox()
    return box(bb.xlen, bb.ylen, bb.zlen, bb.xmin, bb.ymin, bb.zmin), s, dict(
        regions=['%d bent rods r %.1f, nodes 16 r apart' % (len(arcs), r)])


def g_shell(rng):
    S = rng.uniform(80, 140)
    t = rng.uniform(2, 4)
    a, b = S * rng.uniform(0.55, 0.8), S * rng.uniform(0.55, 0.8)
    while abs(a / b - 1) < 0.15:
        b = S * rng.uniform(0.45, 0.85)
    c = rng.uniform(30, 60); zc = -rng.uniform(0.2, 0.6) * c
    H = c + zc + 2
    def ell(k):
        return sphere(1.0).transformGeometry(cq.Matrix([[a - k, 0, 0, S / 2], [0, b - k, 0, S / 2], [0, 0, c - k, zc]]))
    dom = box(S, S, H)
    s = ell(0).cut(ell(t)).intersect(wp(dom))
    return dom, s, dict(regions=['ellipsoidal cap shell %.1f, semi-axes %.0f %.0f %.0f' % (t, a, b, c)])


def g_mass(rng):
    """Lumpy block (a smooth loft through 4 to 6 closed spline sections of varying size, shape and offset) or 3 to 5
    overlapping lobes. A lumpy block close enough to a prism to pass the extrude test may be read as an extrude
    (accept). Both are CAD solids (no mesh), so each has a STEP file and a CadQuery script."""
    if rng.random() < 0.5:
        ns, H = int(rng.integers(4, 7)), rng.uniform(40, 80)
        a0, b0 = rng.uniform(20, 40, 2)
        secs = []
        for z in np.linspace(0, H, ns):
            a, b = a0 * rng.uniform(0.8, 1.2), b0 * rng.uniform(0.8, 1.2)
            cx, cy = rng.uniform(-0.1, 0.1) * a0, rng.uniform(-0.1, 0.1) * b0
            th = np.linspace(0, 2 * np.pi, 9)[:-1]
            rr = 1 + 0.15 * rng.uniform(-1, 1, 8)
            pts = [cq.Vector(cx + a * r * math.cos(t), cy + b * r * math.sin(t), z) for t, r in zip(th, rr)]
            secs.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
        s = cq.Solid.makeLoft(secs, False)
        bb = s.BoundingBox()
        return box(bb.xlen, bb.ylen, bb.zlen, bb.xmin, bb.ymin, bb.zmin), s, \
            dict(regions=['lumpy block, %d sections' % ns], accept=[1])          # an extrude is also right
    k = int(rng.integers(3, 6))
    C = rng.uniform(0, 1, (k, 3)) * [40, 30, 20]
    R = rng.uniform(12, 22, k)
    s = sphere(R[0]).translate(cq.Vector(*C[0]))
    for c, r in zip(C[1:], R[1:]):
        s = s.fuse(sphere(r).translate(cq.Vector(*c)))
    s = s.clean()
    bb = s.BoundingBox()
    return box(bb.xlen, bb.ylen, bb.zlen, bb.xmin, bb.ymin, bb.zmin), s, dict(regions=['%d lobes' % k])


TRUSS_D = 6        # g_hybrid planar truss: every rod piece between nodes at least this many diameters


def g_hybrid(rng):
    k = rng.integers(3)
    if k == 0:                                                  # plate + rods to a node
        S = rng.uniform(80, 140); t = rng.uniform(4, 8); r = rng.uniform(2.5, 5)
        node = (S / 2 + rng.uniform(-15, 15), S / 2 + rng.uniform(-15, 15), rng.uniform(0.6, 0.9) * S)
        m = int(rng.integers(3, 6))
        s = wp(box(S, S, t))
        for i in range(m):
            a = 2 * math.pi * i / m + rng.uniform(-0.3, 0.3)
            p = (S / 2 + 0.4 * S * math.cos(a), S / 2 + 0.4 * S * math.sin(a), t - 1)
            s = s.fuse(rod(p, node, r))
        s = s.fuse(sphere(2 * r).translate(cq.Vector(*node))).clean()
        return box(S, S, S), s, dict(regions=['plate %.1f' % t, '%d rods r %.1f to a node' % (m, r)])
    if k == 1:                                                  # plate + ellipsoidal shell dome
        dom, sh, info = g_shell(rng)
        bb = wp(dom).BoundingBox()
        t = rng.uniform(4, 8)
        s = sh.translate(cq.Vector(0, 0, t)).fuse(wp(box(bb.xlen, bb.ylen, t))).clean()
        return box(bb.xlen, bb.ylen, bb.zlen + t), s, dict(regions=['base plate %.1f' % t] + info['regions'])
    S = rng.uniform(100, 160); t = rng.uniform(4, 8); r = rng.uniform(2.5, 4)   # two plates + a planar truss
    s = wp(box(S, S * 0.6, t).union(box(t, S * 0.6, S * 0.6)))
    y = S * 0.3
    top = S * 0.55
    nmax = 1 + int((S - t - 9) // (2 * TRUSS_D * 2 * r))         # apexes >= 2 TRUSS_D diameters apart: every rod
    xs = np.linspace(t + 3, S - 6, int(rng.integers(2, max(2, nmax) + 1)))   # piece between nodes >= TRUSS_D d
    for i in range(len(xs) - 1):
        s = s.fuse(rod((xs[i], y, t - 1), ((xs[i] + xs[i + 1]) / 2, y, top), r))
        s = s.fuse(rod(((xs[i] + xs[i + 1]) / 2, y, top), (xs[i + 1], y, t - 1), r))
    s = s.fuse(rod((t - 1, y, top), ((xs[-2] + xs[-1]) / 2, y, top), r)).clean()
    return box(S, S * 0.6, S * 0.6), s, dict(regions=['base plate, wall', 'planar truss r %.1f' % r])


# ------------------------------------------------------------------------------------------ boundary cases
def g_gear(rng):
    """Spur gear of constant thickness: an extrude (with a circular pattern), not axisymmetric."""
    R, n, d = rng.uniform(30, 80), int(rng.integers(12, 61)), rng.uniform(6, 25)
    h = rng.uniform(0.06, 0.12) * R
    w = math.pi * R / n * rng.uniform(0.4, 0.6)
    s = cq.Solid.makeCylinder(R - h, d)
    for i in range(n):
        s = s.fuse(cq.Solid.makeBox(h + 1, w, d, cq.Vector(R - h - 1, -w / 2, 0))
                   .rotate(cq.Vector(), cq.Vector(0, 0, 1), 360.0 * i / n))
    s = s.cut(cq.Solid.makeCylinder(rng.uniform(0.1, 0.3) * R, d, cq.Vector(0, 0, 0)))
    return box(2 * R, 2 * R, d, -R, -R, 0), s.clean(), dict(regions=['gear, %d teeth, depth %.1f' % (n, d)],
                                                            pattern=dict(circular=dict(axis='z', n=n)))


def g_roundplate(rng):
    """Thin regular polygon plate (8 to 32 sides) with holes: an extrude, not axisymmetric."""
    R, n, d = rng.uniform(40, 180), int(rng.integers(6, 33)), rng.uniform(1.5, 8)
    pts = [(R * math.cos(2 * math.pi * i / n), R * math.sin(2 * math.pi * i / n)) for i in range(n)]
    s = wp(cq.Workplane('XY').polyline(pts).close().extrude(d))
    for x, y, r in holes_in(rng, -0.6 * R, -0.6 * R, 0.6 * R, 0.6 * R, int(rng.integers(0, 6)), 2, R / 8):
        s = s.cut(cq.Solid.makeCylinder(r, d + 2, cq.Vector(x, y, -1)))
    return box(2 * R, 2 * R, d, -R, -R, 0), s, dict(regions=['%d-gon plate R %.0f, %.1f thick' % (n, R, d)])


def g_cup(rng):
    """Revolved thin-walled cup or cap: axisymmetric."""
    R, h, t = rng.uniform(15, 50), rng.uniform(10, 60), rng.uniform(1.5, 4)
    lip = rng.random() < 0.5
    pts = [(0, 0), (R, 0), (R, h), (R - t, h), (R - t, t), (0, t)]
    if lip:
        pts = [(0, 0), (R, 0), (R, h - t), (R + 0.3 * R, h - t), (R + 0.3 * R, h), (R - t, h), (R - t, t), (0, t)]
    s = revolve(pts)
    bb = s.BoundingBox()
    return box(bb.xlen, bb.ylen, bb.zlen, bb.xmin, bb.ymin, bb.zmin), s, dict(
        regions=['cup R %.0f h %.0f wall %.1f%s' % (R, h, t, ', lip' if lip else '')], axis='z')


def mixed(rng, gs):
    """Draw one of gs (generator, probability; the first takes the rest) for this case: the boundary cases (gears
    and near-round thin plates among the extrudes, revolved cups among the axisymmetric parts) at a few per set
    instead of sets of their own. Module-level generators, so that jobs pickle (Windows spawns its workers)."""
    u, acc = rng.random(), 0.0
    for f, pr in gs[1:]:
        acc += pr
        if u < acc:
            d, s, info = f(rng)
            return d, s, dict(info, variant=f.__name__[2:])
    return gs[0][0](rng)


def g_extrude_mix(rng):
    return mixed(rng, ((g_extrude, 0), (g_gear, 0.1), (g_roundplate, 0.1)))


def g_axisym_mix(rng):
    return mixed(rng, ((g_axisym, 0), (g_cup, 0.15)))


GENS = [('extrude', 1, g_extrude_mix, 80), ('stepped', 2, g_stepped, 80),
        ('heightfield', 3, g_height, 80), ('sandwich', 4, g_sandwich, 80),
        ('axisym', 5, g_axisym_mix, 80), ('plates', 6, g_plates, 80),
        ('rodframe', 7, g_frame, 80), ('curved', 8, g_curved, 80), ('shell', 9, g_shell, 80),
        ('mass', 10, g_mass, 20), ('hybrid', 11, g_hybrid, 100)]


SPINS = 6                                                      # builds tried with the seams moved


def make(job):
    """One model: OUT/NN_TYPE/NAME_SEED/ with NAME_SEED_design.stl (NAME_SEED_envelope.stl with --envelope), NAME_SEED.step (the
    design), NAME_SEED_cad.py (a CadQuery script that rebuilds design and envelope, checked against them) and
    truth.json."""
    name, t, g, seed, out = job
    base = '%s_%03d' % (name, seed)
    d = os.path.join(out, '%02d_%s' % (t, name), base)
    if os.path.exists(os.path.join(d, 'truth.json')):
        return d, 'exists'
    def draw(attempts):
        for attempt in attempts:                               # a draw OCC cannot fuse is redrawn
            rng = np.random.default_rng([sum(map(ord, name)), seed, attempt])
            try:
                with cadtrace.Tracing(g, sys.modules[__name__], exact_models) as tr:
                    dom_t, part_t, info = g(rng)
                part = wp(cadtrace.unwrap(part_t))
                if part.isValid() and len(part.Solids()) == 1:
                    break
            except Exception:
                if attempt == attempts[-1]:
                    raise
        return tr, dom_t, part_t, info, attempt

    try:
        os.makedirs(d, exist_ok=True)
        good, why, first = None, [], None
        for spin in range(SPINS):                              # the STEP file must read back as written
            exact_models.SPIN = spin
            try:
                # spin 0 picks the draw; later spins rebuild that draw only, so the shape stays the same
                tr, dom_t, part_t, info, attempt = draw(range(4) if spin == 0 else [first])
                dom, part = wp(cadtrace.unwrap(dom_t)), wp(cadtrace.unwrap(part_t))
                ns = len(part.Solids())
                if spin == 0:
                    first = attempt
                assert part.isValid() and ns == 1, 'invalid or %d solids' % ns
            except Exception as e:                             # a turned seam OCC cannot fuse: try the next
                if spin == 0:
                    raise
                why.append('spin %d: %r' % (spin, e))
                continue
            info.update(attempt=attempt, spin=spin)
            info.update(cadtrace.save(d, base, tr, part_t, dom_t, 'gen_random.%s, seed %d, attempt %d%s' %
                                      (g.__name__, seed, attempt, ', spin %d' % spin if spin else '')))
            good = info, dom, part, ns                         # the files on disk are this build's
            if info['step_check'] == 'exact':
                break
        if good is None:
            raise RuntimeError('; '.join(why))
        info, dom, part, ns = good
        for o, f in ((dom, '_envelope.stl'), (part, '_design.stl'))[0 if want_envelope() else 1:]:
            cq.exporters.export(cq.Workplane().add(o), os.path.join(d, base + f), tolerance=0.02,
                                angularTolerance=0.1)
        info.update(type=t, type_name=TYPES[t], generator=name, seed=seed, volume=part.Volume(),
                    domain_volume=dom.Volume(), solids=ns)
        json.dump(info, open(os.path.join(d, 'truth.json'), 'w'), indent=1)
        return d, status(info)
    except Exception as e:
        return d, 'FAIL ' + repr(e)[:160]
    finally:
        exact_models.SPIN = 0


def status(info):
    """The line printed for a finished case."""
    s = 'ok' if info['cad_check'] == 'exact' else 'ok, CAD script differs: ' + info['cad_check']
    if info['step_check'] != 'exact':
        s += '; STEP read back differs: ' + info['step_check']
    elif info.get('spin'):
        s += ' (spin %d)' % info['spin']
    return s


def type_folder(t):
    """The folder of type t in the generated set (the first generator of that type names it: 01_extrude ...);
    gen_hybrid and exact_models write their cases into the same folders."""
    n = next(n for n, t_, g, k in GENS if t_ == t)
    return '%02d_%s' % (t, n)


def want_envelope():
    """Write <case>_envelope.stl too (--envelope): only the TO classifier's tests (run_random, run_classify,
    run_noise) read it; to2cad reads the design STL alone. Passed to the workers through the environment."""
    return os.environ.get('TO2CAD_ENVELOPE') == '1'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?', default=OUT)
    ap.add_argument('--envelope', action='store_true', help='also write <case>_envelope.stl (TO classifier tests)')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1)); ap.add_argument('--only', nargs='*')
    a = ap.parse_args()
    if a.envelope:
        os.environ['TO2CAD_ENVELOPE'] = '1'
    jobs = [(n, t, g, s, a.out) for n, t, g, k in GENS if not a.only or n in a.only for s in range(k)]
    from multiprocessing import Pool
    with Pool(a.jobs) as p:
        for d, st in p.imap_unordered(make, jobs):
            print(os.path.basename(d), st, flush=True)


if __name__ == '__main__':
    main()
