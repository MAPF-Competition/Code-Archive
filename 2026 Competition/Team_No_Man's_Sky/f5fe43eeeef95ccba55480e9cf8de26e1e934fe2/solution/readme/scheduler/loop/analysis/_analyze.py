import csv, glob, collections, statistics, os, math

LOOPDIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def load(name):
    return list(csv.DictReader(open(os.path.join(LOOPDIR, name))))

def f(r, k):
    v = r.get(k, '')
    if v is None:
        return float('nan')
    v = v.strip()
    try:
        return float(v)
    except Exception:
        return float('nan')

def group_of(scn):
    g = scn.split('-')[0]
    if g == 'simple':
        return 'simple'
    if g == 'tunnel':
        return 'tunnel'
    if g in ('maze', 'rand', 'room'):
        return 'dense'
    return 'other'

def subgroup(scn):
    return scn.split('-')[0]

def scn_key(scn):
    grp = scn.split('-')[0]
    order = {'simple': 0, 'tunnel': 1, 'maze': 2, 'rand': 3, 'room': 4}
    p = scn.split('-')[1]
    num = int(p) if p.isdigit() else ord(p)
    return (order.get(grp, 9), num)
