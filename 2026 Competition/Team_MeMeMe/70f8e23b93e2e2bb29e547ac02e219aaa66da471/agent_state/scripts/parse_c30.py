import sys, re, json, glob, os

NOMINAL_TL = 1475  # approx nominal per-call time budget

def parse_log(path):
    lines = []
    for ln in open(path):
        if 'LACAM stats' not in ln:
            continue
        d = {}
        for m in re.finditer(r'(\w+)=(-?[\d.]+)', ln):
            k, v = m.group(1), m.group(2)
            d[k] = float(v) if ('.' in v) else int(v)
        lines.append(d)
    return lines

def classify(tasks):
    if tasks < 220: return 'LOW'
    if tasks >= 230: return 'HIGH'
    return 'MID'

def analyze(tag):
    base = f'bench/results/{tag}/mock26'
    log = f'{base}/CITY-10.log'
    js = f'{base}/CITY-10.json'
    if not os.path.exists(log): return None
    L = parse_log(log)
    tasks = None
    if os.path.exists(js):
        tasks = json.load(open(js)).get('numTaskFinished')
    # events
    overruns = []   # (call_idx, ms, tl)
    docks = []      # next call tl below nominal after an overrun
    exits = []      # (call_idx, tl) exit=1
    warmspikes = [] # (call_idx, warmms)
    bgflip = None
    cum_iters = 0
    prev_bg = None
    for i, d in enumerate(L):
        cum_iters += d.get('iters', 0)
        if d.get('ms', 0) > d.get('tl', 0) and d.get('tl', 0) > 0:
            overruns.append((i, d['ms'], d['tl']))
        if d.get('exit') == 1 and i > 0:  # beyond first cold-start
            exits.append((i, d.get('tl')))
        if d.get('warmms', 0) > 300:
            warmspikes.append((i, d['warmms']))
        bg = d.get('bg')
        if prev_bg is not None and prev_bg == 0 and bg == 1 and bgflip is None:
            bgflip = i
        if bg == 1 and bgflip is None and (prev_bg is None or prev_bg == 0):
            # bg already 1 from first line
            if i == 0 and bg == 1:
                bgflip = 0
        prev_bg = bg
    # tl-below-nominal calls (dock victims)
    low_tl = [(i, d['tl']) for i, d in enumerate(L) if 0 < d.get('tl', NOMINAL_TL) < NOMINAL_TL - 50]
    return dict(tag=tag, tasks=tasks, klass=classify(tasks) if tasks else '?',
                ncalls=len(L), cum_iters=cum_iters, overruns=overruns,
                exits=exits, warmspikes=warmspikes, bgflip=bgflip, low_tl=low_tl, L=L)

if __name__ == '__main__':
    tags = sys.argv[1:] or sorted(glob.glob('bench/results/c30-diag-r*'))
    tags = [os.path.basename(t) if t.startswith('bench') else t for t in tags]
    results = []
    for t in tags:
        r = analyze(t)
        if r: results.append(r)
    print(f"{'tag':16} {'tasks':>5} {'cls':>4} {'calls':>5} {'cumIt':>7} {'#over':>5} {'#exit':>5} {'#wspk':>5} {'bgflip':>6} {'#lowTL':>6}")
    for r in results:
        print(f"{r['tag']:16} {str(r['tasks']):>5} {r['klass']:>4} {r['ncalls']:>5} {r['cum_iters']:>7} "
              f"{len(r['overruns']):>5} {len(r['exits']):>5} {len(r['warmspikes']):>5} {str(r['bgflip']):>6} {len(r['low_tl']):>6}")
    print("\n=== EVENT DETAIL (call_idx) ===")
    for r in results:
        print(f"\n## {r['tag']}  tasks={r['tasks']} [{r['klass']}]  cum_iters={r['cum_iters']}")
        print(f"  overruns(idx,ms,tl): {r['overruns'][:12]}")
        print(f"  exits(idx,tl): {r['exits'][:12]}")
        print(f"  warmspikes(idx,warmms): {r['warmspikes'][:12]}")
        print(f"  bgflip_idx: {r['bgflip']}")
        print(f"  low_tl calls(idx,tl): {r['low_tl'][:12]}")
