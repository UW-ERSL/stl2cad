"""Verify the generated CAD files of every case, independently of the generators.

For each case folder below ROOT (a truth.json with cad_script), in a worker process that imports only CadQuery,
NumPy and trimesh (never the generators), with fresh globals for each script:

  1. script  <id>_cad.py runs and defines `part` and `envelope`, each one valid solid;
  2. step    <id>.step against the script's part: volume of the symmetric difference (part - step, step - part)
             at most XOR_TOL of the part's volume;
  3. stl     <id>_design.stl against the script's part tessellated as the STL was written (linear tolerance
             0.02 mm, angular 0.1 rad): points sampled on each mesh (N_SAMPLE) lie within STL_TOL of the other,
             both ways (the facets of either may lie up to the export's chord error from the true surface);
             <id>_envelope.stl has the bounding box of the script's envelope, tessellated the same way, to STL_TOL.

A case passes when all three hold. Results are appended to ROOT/verify_results.jsonl (an interrupted run resumes;
--redo starts over), and a summary with the failures is printed and written to ROOT/verify_report.txt.

Usage (from to/testbed/):  python verify_cad.py [ROOT] [--jobs N] [--redo]     (ROOT: ../../data/generated)
"""
import argparse, glob, json, os, sys, time, traceback

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'generated')
XOR_TOL = 1e-6          # symmetric difference / part volume
STL_TOL = 0.01          # mm: distance between the design STL and the script's part, same tessellation
N_SAMPLE = 3000         # points sampled on each surface


def solid(x, cq):
    return x.val() if isinstance(x, cq.Workplane) else x


def mesh_of(shape, tol=0.02, ang=0.1):        # the settings the generators export the STLs with
    import numpy as np, trimesh
    v, f = shape.tessellate(tol, ang)
    return trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f), process=False)


def one(case):
    import numpy as np, trimesh, runpy
    import cadquery as cq
    t0 = time.time()
    tr = json.load(open(os.path.join(case, 'truth.json')))
    base = tr['cad_script'][:-len('_cad.py')]
    out = dict(case=case, ok=False)
    try:
        # 1. the script, with fresh globals
        ns = runpy.run_path(os.path.join(case, tr['cad_script']), run_name='verify_cad')
        part, env = solid(ns['part'], cq), solid(ns['envelope'], cq)
        for name, s in (('part', part), ('envelope', env)):
            if not s.isValid() or len(s.Solids()) != 1:
                raise ValueError('script %s: valid %s, %d solids' % (name, s.isValid(), len(s.Solids())))
        V = part.Volume()
        out.update(script=True, volume=V)
        # 2. the STEP file
        step = solid(cq.importers.importStep(os.path.join(case, tr['step'])), cq)
        xor = part.cut(step).Volume() + step.cut(part).Volume()
        out.update(step_xor=xor / V, step=xor <= XOR_TOL * V)
        # 3. the STL files
        stl = trimesh.load(os.path.join(case, base + '_design.stl'), force='mesh')
        pm = mesh_of(part)
        rng = np.random.default_rng(0)
        a = stl.sample(N_SAMPLE, seed=rng) if 'seed' in stl.sample.__code__.co_varnames else stl.sample(N_SAMPLE)
        b = pm.sample(N_SAMPLE)
        d1 = np.abs(trimesh.proximity.signed_distance(pm, a)).max()
        d2 = np.abs(trimesh.proximity.signed_distance(stl, b)).max()
        el = trimesh.load(os.path.join(case, base + '_envelope.stl'), force='mesh')
        de = float(np.abs(el.bounds - mesh_of(env).bounds).max())     # the same tessellation
        out.update(stl_dist=float(max(d1, d2)), envelope_dist=de,
                   stl=bool(max(d1, d2) <= STL_TOL and de <= STL_TOL))
        out['ok'] = bool(out['step'] and out['stl'])
    except Exception as e:
        out['error'] = repr(e)[:300]
        out['trace'] = traceback.format_exc(limit=2)[-600:]
    out['seconds'] = round(time.time() - t0, 1)
    return out


def report(root, rows):
    bad = [r for r in rows if not r['ok']]
    L = ['CAD verification of %d cases below %s' % (len(rows), os.path.abspath(root)),
         'script runs: %d, STEP matches (xor <= %g): %d, STL matches (<= %g mm): %d, all three: %d' % (
             sum(1 for r in rows if r.get('script')), XOR_TOL, sum(1 for r in rows if r.get('step')), STL_TOL,
             sum(1 for r in rows if r.get('stl')), len(rows) - len(bad))]
    ok = [r for r in rows if r['ok']]
    if ok:
        L.append('largest STEP xor %.2e (%s), largest STL distance %.4f mm (%s)' % (
            max(r['step_xor'] for r in ok), os.path.relpath(max(ok, key=lambda r: r['step_xor'])['case'], root),
            max(r['stl_dist'] for r in ok), os.path.relpath(max(ok, key=lambda r: r['stl_dist'])['case'], root)))
    L.append('')
    L.append('failures:' if bad else 'no failures')
    for r in sorted(bad, key=lambda r: r['case']):
        L.append('  %-40s %s' % (os.path.relpath(r['case'], root), r.get('error') or
                 'step xor %.2e, stl %.4f mm, envelope %.4f mm' % (r.get('step_xor', -1), r.get('stl_dist', -1),
                                                                 r.get('envelope_dist', -1))))
    text = '\n'.join(L) + '\n'
    open(os.path.join(root, 'verify_report.txt'), 'w').write(text)
    print(text)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?', default=ROOT)
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--redo', action='store_true')
    a = ap.parse_args()
    res = os.path.join(a.root, 'verify_results.jsonl')
    if a.redo and os.path.exists(res):
        os.remove(res)
    rows = [json.loads(l) for l in open(res)] if os.path.exists(res) else []
    done = {r['case'] for r in rows}
    cases = sorted(os.path.dirname(f) for f in glob.glob(os.path.join(a.root, '**', 'truth.json'), recursive=True))
    cases = [c for c in cases if 'cad_script' in json.load(open(os.path.join(c, 'truth.json'))) and c not in done]
    print('%d to verify, %d done, %d jobs' % (len(cases), len(rows), a.jobs), flush=True)
    from multiprocessing import Pool
    with Pool(a.jobs, maxtasksperchild=50) as p, open(res, 'a') as f:
        for i, out in enumerate(p.imap_unordered(one, cases), 1):
            f.write(json.dumps(out) + '\n'); f.flush()
            rows.append(out)
            print('%-45s %s' % (os.path.relpath(out['case'], a.root), 'ok' if out['ok'] else
                                'FAIL ' + (out.get('error') or 'step xor %.2e, stl %.4f mm' % (
                                    out.get('step_xor', -1), out.get('stl_dist', -1)))), flush=True)
            if i % 50 == 0 or i == len(cases):
                print('---- %d/%d verified, %d failed so far' % (i, len(cases), sum(1 for r in rows if not r['ok'])),
                      flush=True)
    report(a.root, rows)


if __name__ == '__main__':
    main()
