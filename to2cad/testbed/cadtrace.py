"""Record the CadQuery calls a generator makes and write them as a standalone CadQuery script.

    with cadtrace.Tracing(gen_random, exact_models) as tr:
        dom, part, info = g(rng)
    script = tr.script({'part': part, 'envelope': dom}, header)

Inside the block, the modules' `cq` is a proxy: every CadQuery constructor, static method and method call whose result
is a CadQuery object (a shape, a workplane, a vector, a location, a plane, a matrix) is recorded as one line
`vN = <call>`, with its arguments written as literals (numbers in full precision) or as earlier variables, and the
proxy returns the real result wrapped. Results that are not CadQuery objects (volumes, bounding boxes, booleans) pass
through unrecorded, and so do the decisions the generator takes from them. The script keeps only the lines the
outputs depend on (rejected draws and overlap checks drop out), so it rebuilds the outputs by the same calls with the
same numbers. check() runs a script and compares its solids with the originals.
"""
import math
import numbers

import cadquery
import numpy as np

CQ_TYPES = (cadquery.Shape, cadquery.Workplane, cadquery.Vector, cadquery.Location, cadquery.Plane, cadquery.Matrix,
            cadquery.Sketch)


class _Rec:
    def __init__(self):
        self.lines = {}                       # name -> (expression, dependencies)
        self.order = []
        self.n = 0
        self.ids = {}                         # id(real object) -> (name, object): a recorded object met unwrapped

    def add(self, expr, deps):
        name = 'v%d' % self.n
        self.n += 1
        self.lines[name] = (expr, set(deps))
        self.order.append(name)
        return name


_CURRENT = []                                 # the active recorders (innermost last)


class T:
    """A recorded CadQuery object: the real object and the code (a variable) that rebuilds it."""
    __slots__ = ('_o', '_c', '_d', '_r')

    def __init__(self, o, code, deps, rec):
        object.__setattr__(self, '_o', o)
        object.__setattr__(self, '_c', code)
        object.__setattr__(self, '_d', set(deps))
        object.__setattr__(self, '_r', rec)

    def __getattr__(self, a):
        v = getattr(self._o, a)
        if callable(v):
            return _Call(self._r, '%s.%s' % (self._c, a), v, self._d)
        return _wrap(self._r, v, '%s.%s' % (self._c, a), self._d)

    def __getitem__(self, i):
        return _wrap(self._r, self._o[i], '%s[%s]' % (self._c, _enc(i)[0]), self._d)

    def __iter__(self):
        return iter([self[i] for i in range(len(self._o))])

    def __len__(self):
        return len(self._o)

    def __repr__(self):
        return 'T(%s: %r)' % (self._c, self._o)


def _binop(op, sym, rev=False):
    def f(self, other):
        a, b = (other, self) if rev else (self, other)
        (ca, da), (cb, db) = _enc(a), _enc(b)
        return _wrap(self._r, op(_un(a), _un(b)), '(%s %s %s)' % (ca, sym, cb), da | db)
    return f


for _n, _op, _s in (('add', lambda a, b: a + b, '+'), ('sub', lambda a, b: a - b, '-'),
                    ('mul', lambda a, b: a * b, '*'), ('truediv', lambda a, b: a / b, '/')):
    setattr(T, '__%s__' % _n, _binop(_op, _s))
    setattr(T, '__r%s__' % _n, _binop(_op, _s, rev=True))
T.__neg__ = lambda self: _wrap(self._r, -self._o, '(-%s)' % self._c, self._d)


def _un(x):
    if isinstance(x, T):
        return x._o
    if isinstance(x, (list, tuple)):
        return type(x)(_un(y) for y in x)
    if isinstance(x, dict):
        return {k: _un(v) for k, v in x.items()}
    return x


def _enc(x):
    """(code, dependencies) of an argument."""
    if isinstance(x, T):
        return x._c, set(x._d)
    if isinstance(x, _Class):
        return x._p, set()
    if x is None or isinstance(x, (bool, str)):
        return repr(x), set()
    if isinstance(x, numbers.Integral):
        return repr(int(x)), set()
    if isinstance(x, numbers.Real):
        v = float(x)
        return (repr(v) if math.isfinite(v) else 'float(%r)' % repr(v)), set()
    if isinstance(x, np.ndarray):
        return _enc(x.tolist())
    if isinstance(x, (list, tuple)):
        parts = [_enc(y) for y in x]
        body = ', '.join(p[0] for p in parts)
        code = '[%s]' % body if isinstance(x, list) else '(%s%s)' % (body, ',' if len(parts) == 1 else '')
        return code, set().union(*[p[1] for p in parts]) if parts else set()
    if isinstance(x, dict):
        parts = [(_enc(k), _enc(v)) for k, v in x.items()]
        return '{%s}' % ', '.join('%s: %s' % (k[0], v[0]) for k, v in parts), \
            set().union(*[k[1] | v[1] for k, v in parts]) if parts else set()
    if isinstance(x, CQ_TYPES) and _CURRENT and id(x) in _CURRENT[-1].ids and _CURRENT[-1].ids[id(x)][1] is x:
        name = _CURRENT[-1].ids[id(x)][0]                    # a recorded object that came back unwrapped
        return name, {name.split('[')[0]}                    # (a method returning its own workplane)
    if isinstance(x, cadquery.Vector):                       # made outside the recording
        return 'cq.Vector(%r, %r, %r)' % (x.x, x.y, x.z), set()
    raise TypeError('cadtrace: cannot write %r (%s) into the script' % (x, type(x).__name__))


def _wrap(rec, res, expr, deps):
    if isinstance(res, CQ_TYPES):
        name = rec.add(expr, deps)
        rec.ids[id(res)] = (name, res)
        return T(res, name, [name], rec)
    if isinstance(res, (list, tuple)) and res and all(isinstance(r, CQ_TYPES) for r in res):
        name = rec.add(expr, deps)
        for i, r in enumerate(res):
            rec.ids.setdefault(id(r), ('%s[%d]' % (name, i), r))
        return type(res)(T(r, '%s[%d]' % (name, i), [name], rec) for i, r in enumerate(res))
    return res


class _Call:
    def __init__(self, rec, path, fn, deps):
        self.rec, self.path, self.fn, self.deps = rec, path, fn, deps

    def __call__(self, *args, **kw):
        res = self.fn(*_un(args), **_un(kw))
        try:
            pa = [_enc(a) for a in args]
            pk = [(k, _enc(v)) for k, v in kw.items()]
        except TypeError as e:
            raise TypeError('%s, in a call to %s (CadQuery %s)' % (e, self.path, cadquery.__version__)) from None
        code = '%s(%s)' % (self.path, ', '.join([p[0] for p in pa] + ['%s=%s' % (k, v[0]) for k, v in pk]))
        deps = set(self.deps).union(*[p[1] for p in pa], *[v[1] for _, v in pk])
        return _wrap(self.rec, res, code, deps)


class _Class:
    """cq.<name> (a class or a submodule): constructors and static methods are recorded."""

    def __init__(self, rec, path, real):
        self._r, self._p, self._real = rec, path, real

    def __getattr__(self, a):
        v = getattr(self._real, a)
        if isinstance(v, type) or type(v).__name__ == 'module':
            return _Class(self._r, '%s.%s' % (self._p, a), v)
        if callable(v):
            return _Call(self._r, '%s.%s' % (self._p, a), v, set())
        return v

    def __call__(self, *args, **kw):
        return _Call(self._r, self._p, self._real, set())(*args, **kw)

    def __instancecheck__(self, inst):
        return isinstance(_un(inst), self._real)


class _CQ:
    def __init__(self, rec):
        self._r = rec

    def __getattr__(self, a):
        return _Class(self._r, 'cq.%s' % a, getattr(cadquery, a))


class Tracing:
    """Replace `cq` with the recording proxy for the duration of the block, in each target: a module, a function
    (its __globals__) or a globals dict. Pass the generator functions themselves: a worker started by spawn (Windows)
    can hold two copies of the main module, and only the generator's own globals are the ones it reads."""

    def __init__(self, *targets):
        self.rec = _Rec()
        self.dicts = []
        for t in targets:
            d = t if isinstance(t, dict) else t.__globals__ if callable(t) and hasattr(t, '__globals__') else t.__dict__
            if 'cq' in d and all(d is not x for x in self.dicts):
                self.dicts.append(d)

    def __enter__(self):
        _CURRENT.append(self.rec)
        self.saved = [d['cq'] for d in self.dicts]
        proxy = _CQ(self.rec)
        for d in self.dicts:
            d['cq'] = proxy
        return self

    def __exit__(self, *exc):
        for d, c in zip(self.dicts, self.saved):
            d['cq'] = c
        _CURRENT.remove(self.rec)
        return False

    def script(self, outputs, header=''):
        """Standalone script defining each output name ({name: T}); a workplane output is reduced to its solid."""
        need, stack = set(), [d for t in outputs.values() for d in _enc(t)[1]]
        while stack:
            v = stack.pop()
            if v in need:
                continue
            need.add(v)
            stack.extend(self.rec.lines[v][1])
        body = ['%s = %s' % (v, self.rec.lines[v][0]) for v in self.rec.order if v in need]
        tail = []
        for name, t in outputs.items():
            code = _enc(t)[0]
            tail.append('%s = %s' % (name, code + '.val()' if isinstance(_un(t), cadquery.Workplane) else code))
        return '\n'.join(([header] if header else []) + ['import cadquery as cq', ''] + body + [''] + tail) + '\n'


def unwrap(x):
    return _un(x)


def _bbox(shape):
    """Exact bounding box (BRepBndLib.AddOptimal, not from a triangulation): a shape that has been meshed for an
    STL export and its unmeshed copy have the same box."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, b, False, False)
    return b.Get()


def check(script, originals, tol=1e-6):
    """Run the script; for each output name ({name: solid}) compare volume, area, bounding box and centre of mass
    with the original. Returns a list of mismatches (empty: the script rebuilds the originals)."""
    ns = {}
    exec(compile(script, '<script>', 'exec'), ns)
    bad = []
    for name, o in originals.items():
        o = o.val() if isinstance(o, cadquery.Workplane) else o
        s = ns[name]
        s = s.val() if isinstance(s, cadquery.Workplane) else s
        L = max(o.BoundingBox().DiagonalLength, 1e-9)
        if abs(s.Volume() - o.Volume()) > tol * max(abs(o.Volume()), L ** 3 * 1e-6):
            bad.append('%s volume %.9g != %.9g' % (name, s.Volume(), o.Volume()))
        if abs(s.Area() - o.Area()) > tol * max(o.Area(), L ** 2 * 1e-6):
            bad.append('%s area %.9g != %.9g' % (name, s.Area(), o.Area()))
        if max(abs(a - b) for a, b in zip(_bbox(o), _bbox(s))) > 1e-6 * L:
            bad.append('%s bounding box differs' % name)
        co, cs = o.Center(), s.Center()
        if (co - cs).Length > 1e-6 * L:
            bad.append('%s centre differs' % name)
    return bad


def step_check(path, shape, tol=1e-6):
    """Read the STEP file back and compare it with the shape it was written from: as many solids, valid, volume and
    the sorted face areas (each to tol of the total area), integrated to 1e-9. Returns '' (they agree) or the
    differences. OCC's STEP reader can rebuild a face whose trimming wire crosses the seam of a sphere or torus
    on the wrong side of that wire; the solid then has the wrong volume or is invalid."""
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp

    def vol(x):
        g = GProp_GProps(); BRepGProp.VolumeProperties_s(x.wrapped, g, 1e-9, True); return g.Mass()

    def areas(x):
        out = []
        for f in x.Faces():
            g = GProp_GProps(); BRepGProp.SurfaceProperties_s(f.wrapped, g, 1e-9); out.append(g.Mass())
        return sorted(out)
    try:
        r = cadquery.importers.importStep(path)
    except Exception as e:
        return 'STEP not read: %r' % e
    bad = []
    r = r.val()
    if len(r.Solids()) != len(shape.Solids()):
        bad.append('%d solids read, %d written' % (len(r.Solids()), len(shape.Solids())))
    if not r.isValid():
        bad.append('invalid solid read')
    vp, vr = vol(shape), vol(r)
    if abs(vp - vr) > tol * vp:
        bad.append('volume %.9g != %.9g' % (vr, vp))
    ap, ar = areas(shape), areas(r)
    if len(ap) != len(ar):
        bad.append('%d faces read, %d written' % (len(ar), len(ap)))
    elif max(abs(a - b) for a, b in zip(ap, ar)) > tol * sum(ap):
        bad.append('face areas differ by up to %.3g' % max(abs(a - b) for a, b in zip(ap, ar)))
    return '; '.join(bad)


def truth_dir(case):
    """Where a generated case's true model lives: <output folder of the case>/truth/ (to2cad.paths.out_for);
    the case folder under data/ holds only the design STL and truth.json."""
    import os
    from to2cad.paths import out_for
    return os.path.join(out_for(case), 'truth')


def save(d, base, tr, part, envelope, source):
    """Write base.step (the design) and base_cad.py (a script that rebuilds the design as `part` and the
    envelope as `envelope`) into truth_dir(d), run the script and compare its solids with the originals. Returns
    the truth.json entries: the file names (in truth_dir), 'cad_check' ('exact' or the mismatches between script and originals) and
    'step_check' ('exact' or the differences between the STEP file read back and the design)."""
    import os
    header = ('"""%s: the design (part) and its envelope, rebuilt by the CadQuery calls of %s.\n\n'
              'Run as a script to write %s.step, or give the output path."""' % (base, source, base))
    s = tr.script({'part': part, 'envelope': envelope}, header)
    s += ("\nif __name__ == '__main__':\n    import sys\n"
          "    cq.exporters.export(cq.Workplane().add(part), sys.argv[1] if len(sys.argv) > 1 else %r)\n"
          % (base + '.step'))
    t = truth_dir(d)
    os.makedirs(t, exist_ok=True)
    open(os.path.join(t, base + '_cad.py'), 'w').write(s)
    p, e = unwrap(part), unwrap(envelope)
    p = p.val() if isinstance(p, cadquery.Workplane) else p
    e = e.val() if isinstance(e, cadquery.Workplane) else e
    cadquery.exporters.export(cadquery.Workplane().add(p), os.path.join(t, base + '.step'))
    bad = check(s, {'part': p, 'envelope': e})
    sb = step_check(os.path.join(t, base + '.step'), p)
    return dict(step=base + '.step', cad_script=base + '_cad.py', cad_check='exact' if not bad else '; '.join(bad),
                step_check=sb or 'exact')
