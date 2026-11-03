import json, re, sys

# HOW FAR IS THE ERRAND EACH PLANNER CHOSE? One measurement, both planners, out of the output
# JSON alone -- no instrumentation in either, so neither can be argued with.
#
# THE ENCODING, TAKEN FROM THE WRITER (src/Simulator.cpp:522-700), NOT FROM GUESSWORK:
#   * record_actual_movements() is called ONCE PER TICK and merges consecutive ticks carrying
#     the SAME action into one (action, duration) run. So "F 15" is fifteen TICKS of forward,
#     which at counter_max=3 is five forward MOVES -- not one move that took fifteen ticks.
#   * The bracket header is chunked_actual_snapshot_states[i][0] -- index [0], INSIDE the
#     chunk loop. It is the agent's START state, repeated verbatim in every chunk, NOT its
#     state at that tick. An earlier version of this script "verified" itself against that
#     constant and learned nothing from it.
#   * The instances DELAY (pDelay=0.01, 1-4 ticks). A delayed tick does not advance the
#     action, so dividing a run by 3 drifts. delayIntervals[agent] says which ticks, and the
#     intervals are HALF-OPEN: [lo, hi).
#   * The counter CARRIES ACROSS runs -- it is the agent's, not the run's.
#
# THE RECEIPT: with those two conventions and no others, 400 agents x 3000 ticks replay
# without a single robot passing through a wall. The other three combinations walk through
# 94,670 / 110,307 / 127,039 of them. This script REFUSES to print a mean unless the walk is
# legal on every cell, because a number from a broken replay is not a weak number, it is not
# a number.
CHUNK = re.compile(r'\[\(\d+,\d+,\d+,\d+,\d+\):\(([^)]*)\)\]')
DR, DC = [0, 1, 0, -1], [1, 0, -1, 0]        # E S W N
ORI = {'E': 0, 'S': 1, 'W': 2, 'N': 3}

def load_map(p):
    L = open(p).read().splitlines()
    h = int(next(l for l in L if l.startswith('height')).split()[1])
    w = int(next(l for l in L if l.startswith('width')).split()[1])
    i = L.index('map') + 1
    return [r.ljust(w) for r in L[i:i + h]], h, w

def runs(s):
    out = []
    for m in CHUNK.finditer(s):
        for tok in m.group(1).split(','):
            tok = tok.strip()
            if not tok: continue
            p = tok.split()
            a, n = p[0], (int(p[1]) if len(p) > 1 else 1)
            if out and out[-1][0] == a: out[-1][1] += n
            else: out.append([a, n])
    return out

def replay(s, start, d, grid, h, w, delays):
    stalled = set()
    for lo, hi in delays:
        stalled.update(range(lo, hi))          # HALF-OPEN
    r, c, o = start
    pos, illegal, t, prog, fw = {}, 0, 0, 0, 0
    for a, n in runs(s):
        for _ in range(n):
            pos[t] = (r, c)
            if a in 'FRC' and t not in stalled:
                prog += 1                       # the counter is the AGENT's: it carries
                if prog == d:
                    prog = 0
                    if a == 'F':
                        r += DR[o]; c += DC[o]; fw += 1
                        if not (0 <= r < h and 0 <= c < w) or grid[r][c] in '@T':
                            illegal += 1
                    elif a == 'R': o = (o + 1) % 4
                    elif a == 'C': o = (o + 3) % 4
            t += 1
    pos[t] = (r, c)
    return pos, illegal, fw

def analyse(path, mapfile):
    j = json.load(open(path))
    grid, h, w = load_map(mapfile)
    d = int(j.get('agentMaxCounter', 3))
    DI = j.get('delayIntervals') or [[]] * len(j['actualPaths'])
    P, ILL, FW = [], 0, 0
    for i, s in enumerate(j['actualPaths']):
        st = j['start'][i]
        p, ill, fw = replay(s, (st[0], st[1], ORI[st[2]]), d, grid, h, w, DI[i])
        P.append(p); ILL += ill; FW += fw
    tasks = {t[0]: t[2] for t in j['tasks']}
    first, chain = [], []
    for ts, agent, tid, seq in j['events']:
        locs = tasks.get(tid)
        if not locs or seq >= len(locs): continue
        g = locs[seq]
        p = P[agent]
        if ts not in p: continue
        r, c = p[ts]
        first.append(abs(r - g // w) + abs(c - g % w))
        if seq == 0:
            chain.append(sum(abs(locs[k] // w - locs[k+1] // w) + abs(locs[k] % w - locs[k+1] % w)
                             for k in range(len(locs) - 1)))
    n = j['numTaskFinished']
    return n, first, chain, ILL, FW

for arg in sys.argv[1:]:
    label, path, mapfile = arg.split(':')
    n, first, chain, ill, fw = analyse(path, mapfile)
    if ill:
        print(f"  {label:<8} REPLAY ILLEGAL ({ill} wall crossings) -- NOT A RESULT")
        continue
    mf = sum(first) / len(first) if first else 0
    mc = sum(chain) / len(chain) if chain else 0
    print(f"  {label:<8} tasks={n:<5} | DEADHEAD (robot->errand at assignment) = {mf:6.1f}"
          f" | errand CHAIN (intrinsic) = {mc:6.1f} | forwards/task = {fw/max(n,1):6.1f}")
