"""Where inputs and outputs live. data/ holds inputs only; every output goes to out/, in the same layout:

    data/exact-generated/<set>/<type>/<case>/   ->  out/exact-generated/<set>/<type>/<case>/
    data/exact-real/<part>/                     ->  out/exact-real/<part>/
    data/to-casestudies/<study>/[<case>/]       ->  out/to-casestudies/<study>/[<case>/]

A folder outside data/ (a copy elsewhere) gets its outputs in <folder>/results/.
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'data')
OUT = os.path.join(ROOT, 'out')
EXACT_GENERATED = os.path.join(DATA, 'exact-generated')
EXACT_REAL = os.path.join(DATA, 'exact-real')
TO_CASESTUDIES = os.path.join(DATA, 'to-casestudies')


def out_for(path):
    """The output folder for an input folder (see the module note)."""
    p = os.path.abspath(path)
    rel = os.path.relpath(p, DATA)
    if rel == '.':
        return OUT
    if not rel.startswith('..') and not os.path.isabs(rel):
        return os.path.join(OUT, rel)
    return os.path.join(p, 'results')
