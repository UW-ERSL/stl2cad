"""Classify the randomized test models (gen_random.py) once each, in a random rotation (seeded by the case name),
and compare with truth.json. Results are appended to DIR/random_results.jsonl, so an interrupted run resumes.

Usage (from to/testbed/):  python run_random.py DIR [--jobs 2]
       python run_random.py DIR --report        (summary by generator, list of failures)
"""
import argparse, glob, json, math, os, sys, zlib
from collections import defaultdict
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import analyze, classify


def one(case):
    tr = json.load(open(os.path.join(case, 'truth.json')))
    fd, ft = analyze.find_pair(case)
    R = Rotation.random(random_state=zlib.crc32(os.path.basename(case).encode())).as_matrix()
    try:
        r = classify.classify(analyze.load_stl(fd) @ R.T, analyze.load_stl(ft) @ R.T, classify.RES)
        out = dict(case=os.path.basename(case), generator=tr['generator'], truth=tr['type'], found=r['type'],
                   accept=tr.get('accept', []), components=r.get('topology', {}).get('components'),
                   seconds=r['seconds'], reason=r['reason'], shares=r.get('shares'),
                   tests=[{k: t[k] for k in ('axis', 'axisym', 'core_full', 'one', 'full80', 'slab', 'two_layers',
                                             'through', 'step_levels', 'centred', 'anchored') if k in t}
                          for t in r.get('tests', [])])
        if tr.get('direction') is not None and r.get('direction') is not None:
            c = abs((R.T @ np.array(r['direction'])) @ np.array(tr['direction']))
            out['direction_deg'] = math.degrees(math.acos(min(1.0, c)))
    except Exception as e:
        out = dict(case=os.path.basename(case), generator=tr['generator'], truth=tr['type'], found=None,
                   seconds=None, reason='ERROR ' + repr(e)[:200])
    return out


def right(r):
    """The type found is the truth, or one the truth also accepts (a lumpy block that is an extrude)."""
    return r['found'] == r['truth'] or r['found'] in r.get('accept', [])


def report(d):
    rows = [json.loads(l) for l in open(os.path.join(d, 'random_results.jsonl'))]
    for r in rows:                           # accepts recorded after the run
        tr = json.load(open(os.path.join(d, r['case'], 'truth.json')))
        r['accept'] = tr.get('accept', [])
    multi = [r for r in rows if (r.get('components') or 1) > 1]    # several bodies: an assembly, no single type
    rows = [r for r in rows if (r.get('components') or 1) <= 1]
    by = defaultdict(list)
    for r in rows:
        by[r['generator']].append(r)
    lines = ['%-12s %4s %4s %5s   wrong as' % ('generator', 'n', 'pass', 'rate')]
    for g, rs in sorted(by.items(), key=lambda kv: kv[1][0]['truth']):
        ok = sum(right(r) for r in rs)
        wrong = defaultdict(int)
        for r in rs:
            if not right(r):
                wrong[r['found']] += 1
        lines.append('%-12s %4d %4d %4.0f%%   %s' % (g, len(rs), ok, 100 * ok / len(rs),
                                                    ', '.join('%s x%d' % (classify.TYPES.get(k, k), v)
                                                              for k, v in sorted(wrong.items(), key=lambda kv: -kv[1]))))
    n, ok = len(rows), sum(right(r) for r in rows)
    lines.append('total        %4d %4d %4.0f%%   (%.0f s classification)' % (n, ok, 100 * ok / n,
                                                                         sum(r['seconds'] or 0 for r in rows)))
    if multi:
        lines.append('left out: %d with several bodies (%s)' % (len(multi), ', '.join(r['case'] for r in multi)))
    lines.append('\nfailures:')
    for r in sorted(rows, key=lambda r: r['case']):
        if not right(r):
            lines.append('  %-22s -> %s  %s' % (r['case'], r['found'], r['reason']))
    txt = '\n'.join(lines)
    open(os.path.join(d, 'random_report.txt'), 'w').write(txt + '\n')
    print(txt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir'); ap.add_argument('--jobs', type=int, default=2); ap.add_argument('--report', action='store_true')
    ap.add_argument('--redo', nargs='*', default=[], help='generators to classify again (their old rows are dropped)')
    a = ap.parse_args()
    if a.report:
        return report(a.dir)
    res = os.path.join(a.dir, 'random_results.jsonl')
    if a.redo and os.path.exists(res):
        keep = [l for l in open(res) if json.loads(l)['generator'] not in a.redo]
        open(res, 'w').writelines(keep)
    done = {json.loads(l)['case'] for l in open(res)} if os.path.exists(res) else set()
    cases = [c for c in sorted(glob.glob(os.path.join(a.dir, '*', 'truth.json')))]
    cases = [os.path.dirname(c) for c in cases if os.path.basename(os.path.dirname(c)) not in done]
    from multiprocessing import Pool
    with Pool(a.jobs) as p, open(res, 'a') as f:
        for out in p.imap_unordered(one, cases):
            f.write(json.dumps(out) + '\n'); f.flush()
            print('%-22s %2s %s' % (out['case'], out['truth'], out['found']), flush=True)


if __name__ == '__main__':
    main()
