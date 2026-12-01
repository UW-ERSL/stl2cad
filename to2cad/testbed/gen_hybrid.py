"""Randomized hybrid (type 11) test models built from clearly separated members: flat plates, straight rods
(single struts and planar trusses), curved rods (arches and bent legs) and thin doubly curved shells (ellipsoidal
domes and bowls). Ten templates, each a different combination of two or three member kinds.

Clear cases only, as a person would label them at a glance:
  - every rod is at least 8 diameters long between its end nodes and is inclined at least 15 deg to every
    coordinate axis (no axis-parallel posts, which make the part a stack of prisms);
  - a curved rod bends by a sagitta of 0.15 to 0.3 of its chord;
  - a plate has width / thickness >= 10, a shell has radius / thickness >= 8 and semi-axes differing by >= 15 %;
  - every plate or shell kind holds at least 12 % of the part's volume, every rod kind (at least 3 rods) at
    least 4 % (thin trusses, as in TO results); members are measured before they are fused;
  - members that do not share a node stay at least 4 rod radii apart.
truth.json lists the members by kind with their volume shares, for a later structure layer.

Usage (from the repository root):  python -m to2cad.testbed.gen_hybrid [OUT] [--n 50] [--jobs N] [--only NAME ...]   (OUT: data/exact-generated;
                           cases OUT/TEMPLATE/TEMPLATE_SEED/ with _design.stl (_envelope.stl with --envelope) and truth.json; .step and _cad.py in the truth folder under out/)
"""
import argparse, json, math, os, sys
import numpy as np
import cadquery as cq

from to2cad.testbed import cadtrace
from to2cad.testbed import exact_models
from to2cad.testbed import gen_random
from to2cad.testbed.exact_models import sphere, box, rod
from to2cad.testbed.gen_random import arc_rod, wp

MIN_SHARE, MIN_SHARE_ROD, ROD_LD, AXIS_DEG = 0.12, 0.04, 8.0, 15.0


class Bad(Exception):
    pass


def inclined(a, b):
    d = np.asarray(b, float) - np.asarray(a, float)
    d /= np.linalg.norm(d)
    return all(math.degrees(math.acos(min(1.0, abs(x)))) >= AXIS_DEG for x in d)


def strut(a, b, r):
    """A straight rod member, checked for length and inclination."""
    if np.linalg.norm(np.subtract(b, a)) < ROD_LD * 2 * r + 3 * r or not inclined(a, b):
        raise Bad('rod too short or axis-parallel')
    return ('rod', rod(a, b, r))


def bent(rng, a, b, r, out=None):
    """A curved rod member from a to b, bulging by 0.15 to 0.3 of the chord, outward along `out` if given."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    L = np.linalg.norm(d)
    if L < ROD_LD * 2 * r + 3 * r:
        raise Bad('curved rod too short')
    v = np.asarray(out, float) if out is not None else rng.normal(size=3)
    v = v - d * (v @ d) / (L * L)
    if np.linalg.norm(v) < 1e-3:                               # bulge direction along the chord: any normal
        v = np.cross(d, rng.normal(size=3))
    v /= np.linalg.norm(v)
    m = (a + b) / 2 + v * L * rng.uniform(0.15, 0.3)
    s = arc_rod(a, m, b, r)
    if not 0.9 * math.pi * r * r * L < s.Volume() < 1.6 * math.pi * r * r * L:   # a 3-point arc OCC got wrong
        raise Bad('arc sweep failed')
    return ('curved rod', s)


def node(p, r):
    return ('node', sphere(1.5 * r).translate(cq.Vector(*p)))


def plate(L, W, t, x=0, y=0, z=0, rng=None, holes=0):
    if min(L, W) / t < 10:
        raise Bad('plate too thick')
    s = wp(box(L, W, t, x, y, z))
    if rng is not None:
        for _ in range(holes):
            r = rng.uniform(4, min(L, W) / 10)
            s = s.cut(cq.Solid.makeCylinder(r, t + 2, cq.Vector(x + rng.uniform(0.15, 0.85) * L,
                                                                y + rng.uniform(0.15, 0.85) * W, z - 1)))
    return ('plate', s)


def dome(c, a, b, h, t, down=False):
    """Ellipsoidal cap shell: rim ellipse (a, b) at c, rising h (or falling, down=True), wall t."""
    if abs(a / b - 1) < 0.15 or min(a, b, h) / t < 8:
        raise Bad('dome too round or too thick')
    def ell(k):
        return sphere(1.0).transformGeometry(cq.Matrix([[a - k, 0, 0, c[0]], [0, b - k, 0, c[1]],
                                                        [0, 0, h - k, c[2]]]))
    cut = cq.Solid.makeBox(2 * a + 2, 2 * b + 2, h + 1, cq.Vector(c[0] - a - 1, c[1] - b - 1,
                                                                    c[2] - h - 1 if down else c[2]))
    return ('shell', ell(0).cut(ell(t)).intersect(cut))


def on_dome(c, a, b, h, t, th, z_frac, down=False):
    """A point on a dome's mid-surface at azimuth th and height fraction z_frac (0 rim, 1 apex)."""
    phi = math.asin(min(z_frac, 0.999))
    k = t / 2
    s = -1 if down else 1
    return (c[0] + (a - k) * math.cos(phi) * math.cos(th), c[1] + (b - k) * math.cos(phi) * math.sin(th),
            c[2] + s * (h - k) * math.sin(phi))


# ------------------------------------------------------------------------------------------ templates
def t_plate_rods(rng):
    """Base plate, a pyramid of 3 to 6 inclined struts to an apex node, sometimes a second apex and a tie rod."""
    L, W, t = rng.uniform(100, 160), rng.uniform(100, 160), rng.uniform(4, 8)
    r = rng.uniform(3, 5)
    M = [plate(L, W, t, rng=rng, holes=int(rng.integers(0, 3)))]
    k = 2 if rng.random() < 0.4 else 1
    apex = [(L * (0.35 + 0.3 * i) if k == 2 else L * rng.uniform(0.4, 0.6), W * rng.uniform(0.35, 0.65),
             rng.uniform(0.6, 0.9) * max(L, W)) for i in range(k)]
    for p in apex:
        m = int(rng.integers(3, 6))
        a0 = rng.uniform(0, 2 * math.pi)
        for i in range(m):
            th = a0 + 2 * math.pi * i / m + rng.uniform(-0.2, 0.2)
            q = (min(max(p[0] + 0.45 * L * math.cos(th), 0.08 * L), 0.92 * L),
                 min(max(p[1] + 0.45 * W * math.sin(th), 0.08 * W), 0.92 * W), t - 1)
            M.append(strut(q, p, r))
        M.append(node(p, r))
    if k == 2:
        M.append(('rod', rod(apex[0], apex[1], r)))           # horizontal tie between apexes (joint-bounded)
    return M


def t_plate_arches(rng):
    """Base plate, 3 to 5 curved legs bulging outward from the plate to an apex node."""
    L, W, t = rng.uniform(100, 160), rng.uniform(100, 160), rng.uniform(4, 8)
    r = rng.uniform(3, 5)
    p = (L * rng.uniform(0.4, 0.6), W * rng.uniform(0.4, 0.6), rng.uniform(0.6, 0.9) * max(L, W))
    M = [plate(L, W, t, rng=rng, holes=int(rng.integers(0, 3)))]
    m = int(rng.integers(3, 6))
    a0 = rng.uniform(0, 2 * math.pi)
    for i in range(m):
        th = a0 + 2 * math.pi * i / m
        q = (L / 2 + 0.42 * L * math.cos(th), W / 2 + 0.42 * W * math.sin(th), t - 1)
        M.append(bent(rng, q, p, r, out=(math.cos(th), math.sin(th), 0)))
    M.append(node(p, r))
    return M


def t_plate_dome(rng):
    """Base plate with an ellipsoidal dome shell standing on it (or a bowl hanging under it)."""
    L, W, t = rng.uniform(120, 180), rng.uniform(120, 180), rng.uniform(4, 7)
    a, b = rng.uniform(0.25, 0.4) * L, rng.uniform(0.25, 0.4) * W
    while abs(a / b - 1) < 0.15:
        b = rng.uniform(0.2, 0.42) * W
    st = rng.uniform(2.5, 4)
    down = rng.random() < 0.3
    c = (L / 2 + rng.uniform(-0.1, 0.1) * L, W / 2 + rng.uniform(-0.1, 0.1) * W, 0.5 if down else t - 0.5)
    M = [plate(L, W, t, rng=rng, holes=0)]
    if down:                                                   # bowl: the plate gets the opening
        M[0] = ('plate', M[0][1].cut(cq.Solid.makeCylinder(1, 1).transformGeometry(
            cq.Matrix([[a - st, 0, 0, c[0]], [0, b - st, 0, c[1]], [0, 0, t + 2, -1]]))))
    M.append(dome(c, a, b, rng.uniform(0.6, 1.2) * min(a, b), st, down=down))
    return M


def legs(rng, c, a, b, h, st, r, curved, z0=0.0, spread=1.6):
    """3 to 6 legs from a dome's lower region outward and down to ground points at height z0."""
    m = int(rng.integers(3, 7))
    a0 = rng.uniform(0, 2 * math.pi)
    M = []
    for i in range(m):
        th = a0 + 2 * math.pi * i / m
        top = on_dome(c, a, b, h, st, th, rng.uniform(0.2, 0.4))
        g = (c[0] + spread * a * math.cos(th), c[1] + spread * b * math.sin(th), z0)
        M.append(bent(rng, g, top, r, out=(math.cos(th), math.sin(th), -0.3)) if curved else strut(g, top, r))
    return M


def t_dome_legs(rng, curved):
    a, b = rng.uniform(40, 70), rng.uniform(40, 70)
    while abs(a / b - 1) < 0.15:
        b = rng.uniform(35, 75)
    h, st, r = rng.uniform(0.6, 1.1) * min(a, b), rng.uniform(2.5, 4), rng.uniform(3, 5)
    c = (0.0, 0.0, rng.uniform(1.0, 1.6) * max(a, b))
    return [dome(c, a, b, h, st)] + legs(rng, c, a, b, h, st, r, curved, spread=rng.uniform(1.4, 1.9))


def t_plate_struts_dome(rng, curved):
    """Base plate, a dome raised above it on 3 to 6 struts or curved legs."""
    L, W, t = rng.uniform(160, 220), rng.uniform(160, 220), rng.uniform(3, 5)
    a, b = rng.uniform(0.25, 0.35) * L, rng.uniform(0.25, 0.35) * W
    while abs(a / b - 1) < 0.15:
        b = rng.uniform(0.22, 0.38) * W
    h, st, r = rng.uniform(0.7, 1.0) * min(a, b), rng.uniform(2.5, 3.5), rng.uniform(2.5, 4)
    c = (L / 2, W / 2, t + rng.uniform(0.8, 1.3) * max(a, b))
    M = [plate(L, W, t, rng=rng, holes=int(rng.integers(0, 3))), dome(c, a, b, h, st)]
    M += legs(rng, c, a, b, h, st, r, curved, z0=t - 1, spread=rng.uniform(1.3, 1.7))
    return M


def t_plate_truss_arch(rng):
    """Base plate, a pyramid of struts, and a curved arch spanning the plate beside it."""
    L, W, t = rng.uniform(180, 240), rng.uniform(110, 150), rng.uniform(3, 5)
    r = rng.uniform(2.5, 3.5)
    M = [plate(L, W, t)]
    p = (L * 0.25, W * 0.5, rng.uniform(0.5, 0.8) * W)
    for i in range(int(rng.integers(3, 5))):
        th = 2 * math.pi * i / 4 + rng.uniform(-0.3, 0.3)
        M.append(strut((p[0] + 0.2 * L * math.cos(th), p[1] + 0.4 * W * math.sin(th), t - 1), p, r))
    M.append(node(p, r))
    y = W * rng.uniform(0.3, 0.7)
    y = W * rng.uniform(0.15, 0.3)
    M.append(bent(rng, (0.5 * L, y, t - 1), (0.95 * L, y + rng.uniform(-0.05, 0.05) * W, t - 1), r, out=(0, -0.3, 1)))
    M.append(bent(rng, (0.5 * L, W - y, t - 1), (0.95 * L, W - y, t - 1), r, out=(0, 0.3, 1)))
    return M


def t_two_plates_truss(rng):
    """Bottom plate and top plate joined by a zigzag of inclined struts along two opposite sides."""
    L, W, t = rng.uniform(120, 180), rng.uniform(80, 130), rng.uniform(4, 7)
    H, r = rng.uniform(0.6, 1.0) * L, rng.uniform(3, 5)
    M = [plate(L, W, t), plate(L, W, t, 0, 0, H)]
    n = int(rng.integers(3, 5))
    xs = np.linspace(0.1 * L, 0.9 * L, n + 1)
    for y in (0.15 * W, 0.85 * W):
        for i in range(n):
            a = (xs[i], y + rng.uniform(-0.05, 0.05) * W, t - 1) if i % 2 == 0 else (xs[i], y, H + 1)
            b = (xs[i + 1], y, H + 1) if i % 2 == 0 else (xs[i + 1], y + rng.uniform(-0.05, 0.05) * W, t - 1)
            M.append(strut(a, b, r))
    return M


def t_truss_arches(rng):
    """A tetrahedral space frame of struts with two curved arches from its base nodes over the top."""
    S, r = rng.uniform(120, 170), rng.uniform(3, 5)
    g = [(0, 0, 0), (S, rng.uniform(-0.2, 0.2) * S, 0), (S * rng.uniform(0.3, 0.7), S * 0.9, 0)]
    apex = (np.mean([q[0] for q in g]), np.mean([q[1] for q in g]), S * rng.uniform(0.6, 0.9))
    M = [strut(q, apex, r) for q in g] + [node(apex, r)] + [node(q, r) for q in g]
    for i in range(3):
        a, b = g[i], g[(i + 1) % 3]
        M.append(('rod', rod(a, b, r)))                        # base ring (horizontal, between nodes)
    mid = np.mean(g, axis=0)
    for i in range(2):
        a, b = g[i], g[(i + 2) % 3]
        out = np.subtract((np.add(a, b)) / 2, mid)
        M.append(bent(rng, a, b, r, out=(out[0], out[1], 1.5 * np.linalg.norm(out))))
    return M


TEMPLATES = [('plate_rods', t_plate_rods, ['plate', 'rod']),
             ('plate_arches', t_plate_arches, ['plate', 'curved rod']),
             ('plate_dome', t_plate_dome, ['plate', 'shell']),
             ('dome_struts', lambda g: t_dome_legs(g, False), ['shell', 'rod']),
             ('dome_arches', lambda g: t_dome_legs(g, True), ['shell', 'curved rod']),
             ('plate_struts_dome', lambda g: t_plate_struts_dome(g, False), ['plate', 'rod', 'shell']),
             ('plate_arches_dome', lambda g: t_plate_struts_dome(g, True), ['plate', 'curved rod', 'shell']),
             ('plate_truss_arch', t_plate_truss_arch, ['plate', 'rod', 'curved rod']),
             ('two_plates_truss', t_two_plates_truss, ['plate', 'rod']),
             ('truss_arches', t_truss_arches, ['rod', 'curved rod'])]


OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'exact-generated')


def build(name, fn, kinds, seed, attempts=range(12)):
    for attempt in attempts:
        rng = np.random.default_rng([sum(map(ord, name)), seed, attempt, 11])
        try:
            M = fn(rng)
        except Bad:
            continue
        vol = {}
        for k, s in M:
            if k != 'node':
                vol[k] = vol.get(k, 0.0) + s.Volume()
        tot = sum(vol.values())
        share = {k: v / tot for k, v in vol.items()}
        if set(share) != set(kinds) or any(v < (MIN_SHARE_ROD if 'rod' in k else MIN_SHARE) for k, v in share.items()):
            continue
        s = M[0][1]
        for _, p in M[1:]:
            s = s.fuse(p)
        s = s.clean()
        if not s.isValid() or len(s.Solids()) != 1 or s.Volume() < 0.85 * tot:   # OCC can drop members silently
            continue
        return s, share, attempt, [k for k, _ in M if k != 'node']
    raise RuntimeError('no valid draw in attempts %s' % list(attempts))


def make(job):
    """One hybrid: OUT/TEMPLATE/TEMPLATE_SEED/ with TEMPLATE_SEED_design.stl (_envelope.stl with --envelope); .step, _cad.py in the truth folder under out/ (checked
    against the solids) and truth.json."""
    name, seed, out = job
    fn, kinds = next((f, k) for n, f, k in TEMPLATES if n == name)
    base = '%s_%03d' % (name, seed)
    d = os.path.join(out, gen_random.type_folder(11), base)      # with gen_random's hybrids
    if os.path.exists(os.path.join(d, 'truth.json')):
        return d, 'exists'
    try:
        os.makedirs(d, exist_ok=True)
        good, why, first = None, [], None
        for spin in range(gen_random.SPINS):                   # the STEP file must read back as written
            exact_models.SPIN = spin
            try:
                # spin 0 picks the draw; later spins rebuild that draw only, so the shape stays the same
                with cadtrace.Tracing(fn, build, sys.modules[__name__], gen_random, exact_models) as tr:
                    s_t, share, attempt, members = build(name, fn, kinds, seed,
                                                         range(12) if spin == 0 else [first])
                    bb = s_t.BoundingBox()
                    dom_t = box(bb.xlen + 2, bb.ylen + 2, bb.zlen + 2, bb.xmin - 1, bb.ymin - 1, bb.zmin - 1)
            except Exception as e:                             # a turned seam OCC cannot fuse: try the next
                if spin == 0:
                    raise
                why.append('spin %d: %r' % (spin, e))
                continue
            first = attempt if spin == 0 else first
            s, dom = wp(cadtrace.unwrap(s_t)), wp(cadtrace.unwrap(dom_t))
            info = dict(type=11, type_name='hybrid', generator='hyb_' + name, template=name, seed=seed,
                        attempt=attempt, spin=spin, kinds=kinds, shares={k: round(v, 3) for k, v in share.items()},
                        members=members, volume=s.Volume())
            info.update(cadtrace.save(d, base, tr, s_t, dom_t, 'gen_hybrid.%s, seed %d, attempt %d%s' % (
                name, seed, attempt, ', spin %d' % spin if spin else '')))
            good = info, dom, s                                # the files on disk are this build's
            if info['step_check'] == 'exact':
                break
        if good is None:
            raise RuntimeError('; '.join(why))
        info, dom, s = good
        for o, f in ((dom, '_envelope.stl'), (s, '_design.stl'))[0 if gen_random.want_envelope() else 1:]:
            cq.exporters.export(cq.Workplane().add(o), os.path.join(d, base + f), tolerance=0.02,
                                angularTolerance=0.1)
        json.dump(info, open(os.path.join(d, 'truth.json'), 'w'), indent=1)
        return d, gen_random.status(info)
    except Exception as e:
        return d, 'FAIL ' + repr(e)[:160]
    finally:
        exact_models.SPIN = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?', default=OUT); ap.add_argument('--n', type=int, default=50)
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--only', nargs='*')
    ap.add_argument('--envelope', action='store_true', help='also write <case>_envelope.stl (TO classifier tests)')
    a = ap.parse_args()
    if a.envelope:
        os.environ['TO2CAD_ENVELOPE'] = '1'
    jobs = [(n, s, a.out) for n, f, k in TEMPLATES if not a.only or n in a.only for s in range(a.n)]
    from multiprocessing import Pool
    with Pool(a.jobs) as p:
        for d, st in p.imap_unordered(make, jobs):
            print(os.path.basename(d), st, flush=True)


if __name__ == '__main__':
    main()
