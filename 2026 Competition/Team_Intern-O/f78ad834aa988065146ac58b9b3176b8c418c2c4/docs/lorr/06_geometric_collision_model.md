# 06 — Geometric Square-Bubble Collision Model (LoRR 2026)

> **Closes audit-register item B1** (`docs/lorr/05_audit_register.md`).
> Derives the axis-aligned bubble overlap predicate that the LoRR 2026
> simulator uses, demonstrates strict strength vs. v/edge MAPF +
> edge-swap, cross-references the C++ start-kit's collision check
> verbatim, maps the predicate to substrate constraints over pairs of
> `y`-variables, and lists every section of `01_problem_formulation.md`
> and `02_mapf_notes_anchor_faithful.md` that needs revision.
>
> Anchors: `docs/anchors/02_engg_anchor.md` §12 (time-expanded ILP),
> `docs/lorr/01_problem_formulation.md` §5.4, §6.1–§6.3,
> `docs/lorr/02_mapf_notes_anchor_faithful.md` note 1 §3, §4(a).
> Source: `start-kit/Input_Output_Format.md` (`agentSize`),
> `start-kit/inc/States.h`, `start-kit/inc/Counter.h`,
> `start-kit/src/ActionModel.cpp` (the canonical collision check).

---

## 0. Why this document exists

The 2026 problem statement (<https://www.leagueofrobotrunners.org/problem>
§"Motions and Collisions") replaces the 2024 vertex/edge MAPF model with
a **continuous-time geometric square-bubble** model:

- Each robot has an **axis-aligned square safety bubble** of side
  `agentSize` (default `1.0`, per `Input_Output_Format.md` line 40).
- The bubble **does not rotate** with orientation.
- A collision is bubble–bubble or bubble–obstacle overlap at any
  point during the continuous-time motion within a single execution
  tick (not just at the discrete tick boundaries).

The vertex-occupancy + edge-swap encoding currently used in
`02_mapf_notes_anchor_faithful.md` note 1 §3–§4(a) is a *projection* of
this model to the integer-cell, instantaneous-transition subspace — it
loses every conflict that lives strictly inside a tick when one or both
robots are mid-action. §2 below shows a concrete two-agent example
where the v/edge model returns *no collision* but the geometric model
returns *collide*. The substrate must be re-derived against the
geometric predicate; the v/edge encoding is not even an admissible
relaxation, because it under-constrains the feasible set.

Per `CLAUDE.md` §4 #1 (internality) and §5 (no soft penalties), the
collision predicate is a hard constraint on `Σ_Π`, **not** a sidecar
penalty.

---

## 1. The bubble overlap predicate

### 1.1 Continuous state and the real position

Per `start-kit/inc/States.h` lines 7–14, the C++ simulator's per-agent
state is

```
State = (location, timestep, orientation, counter, delay, current_action)
```

with `location ∈ {0,…,rows·cols-1}` row-major flat (so `row =
location/cols`, `col = location % cols`), `orientation ∈ {0:E,
1:S, 2:W, 3:N}`, `counter ∈ {0,…,maxCount}` per `Counter.h`
lines 4–22, `current_action ∈ {FW, CR, CCR, W, NA}`. `maxCount` is
`agentCounter` from the JSON (default `10`,
`Input_Output_Format.md` line 41); we write $d := \mathrm{maxCount}$.

Define $\theta(\mathrm{ori}) \in \{(+1,0),(0,+1),(-1,0),(0,-1)\}$ for
$\mathrm{ori} \in \{E, S, W, N\}$ (matches the C++ axes:
$+x = $ east, $+y = $ south).

Per `start-kit/src/ActionModel.cpp` lines 520–550
(`get_real_locations`), the **continuous "real position"** of agent $i$
in state $s_i$ is the $(x,y)$ pair

$$
\boxed{
\,p_i(s_i) =
\bigl(\mathrm{col}(s_i),\ \mathrm{row}(s_i)\bigr) +
[s_i.\text{current\_action} = \mathrm{FW}] \cdot
\frac{s_i.\text{counter}.\text{count}}{d_i}
\cdot \theta(s_i.\text{orientation}).\,
}
$$

The Iverson bracket is critical: only `FW` in progress with
`counter > 0` produces a translational offset. Rotations and
`NA`/`W` keep $p_i$ at the integer cell corner. (Equivalent to
saying: a robot mid-rotation occupies its discrete cell, full stop.)

### 1.2 The bubble as an axis-aligned square

The C++ code anchors the bubble at the real position (the **upper-left
corner**, not the center). Per
`start-kit/src/ActionModel.cpp` lines 571–575:

```
Rect r;
r.min_x = real[i].x;
r.min_y = real[i].y;
r.max_x = real[i].x + _agent_size;
r.max_y = real[i].y + _agent_size;
```

So the axis-aligned bubble of agent $i$ at real position $p_i = (x_i,
y_i)$ with side $a := \mathrm{agentSize}$ is

$$
\boxed{\,B_i \;=\; [x_i,\ x_i + a]\,\times\,[y_i,\ y_i + a].\,}
$$

For the default $a = 1$, an at-rest robot's bubble exactly tiles its
cell. For $a \neq 1$ the corner-anchor convention is **load-bearing**:
the bubble is *not* centered on the cell. Our predicate must use the
same convention, byte-for-byte.

### 1.3 Discrete-tick (post-step) overlap

Two agents $i \neq j$ at the same discrete tick boundary collide iff
their static bubbles overlap. Per
`start-kit/src/ActionModel.cpp` lines 656–658
(`sanity_check_states`):

$$
\boxed{
\,\mathrm{StaticOverlap}_\varepsilon(i, j) \;\Leftrightarrow\;
\bigl(x_i^{\min} < x_j^{\max} - \varepsilon\bigr) \wedge
\bigl(x_i^{\max} > x_j^{\min} + \varepsilon\bigr) \wedge
\bigl(y_i^{\min} < y_j^{\max} - \varepsilon\bigr) \wedge
\bigl(y_i^{\max} > y_j^{\min} + \varepsilon\bigr),\,
}
$$

with $\varepsilon = 10^{-4}$ (`_overlap_eps`,
`start-kit/inc/ActionModel.h` line 49). The $\varepsilon$ tolerance
treats agents whose boxes "merely touch" as non-conflicting (per the
inline comment on line 654–655). Two stationary agents at adjacent
cells with $a = 1$ thus do **not** collide — the shared edge is in the
$\le \varepsilon$ tolerance band. This matters in §2.

### 1.4 During-tick (swept) overlap

Within a single execution tick $t \to t+1$, each agent's real position
moves linearly from $p_i(s_i^t)$ to $p_i(s_i^{t+1})$. Per
`start-kit/src/ActionModel.cpp` lines 188–208
(`moving_boxes_collide`), define the parametric centre paths

$$
\,P_i(\tau) = (1-\tau)\,p_i(s_i^t) + \tau\,p_i(s_i^{t+1}),
\quad \tau \in [0, 1],\,
$$

and the swept bubble $B_i(\tau) = P_i(\tau) + [0,a]^2$. Two agents
collide *during* the tick iff there exists $\tau \in [0,1]$ such that
$B_i(\tau) \cap B_j(\tau) \neq \emptyset$.

Closed form. Let

$$
\,\Delta_0^x = x_i^t - x_j^t, \quad
\Delta v^x = (x_i^{t+1} - x_i^t) - (x_j^{t+1} - x_j^t),\,
$$

and likewise $\Delta_0^y, \Delta v^y$. Bubble–bubble overlap on the $x$
axis at parameter $\tau$ is equivalent to

$$
\,-a \;<\; \Delta_0^x + \tau\,\Delta v^x \;<\; +a,\,
$$

i.e. the relative-position $x$ component lies strictly inside the
length-$2a$ interval $(-a, a)$. Define the (open, $\varepsilon$-tightened)
linear-interval intersection

$$
\,I^x = \bigl\{\tau \in [0,1] :
-a + \varepsilon^* < \Delta_0^x + \tau\,\Delta v^x < a - \varepsilon^*\bigr\},\,
$$

with $\varepsilon^* = \varepsilon / |\Delta v^x|$ (per
`intersect_open_linear_interval` lines 160–186). Define $I^y$
symmetrically. Then the **swept-bubble overlap predicate** is

$$
\boxed{
\,\mathrm{SweptOverlap}_\varepsilon(i, j; t) \;\Leftrightarrow\;
I^x \cap I^y \neq \emptyset.\,
}
$$

Equivalently, in interval-endpoint form (the C++ uses
$\max(t_{x,0}, t_{y,0}) \le \min(t_{x,1}, t_{y,1})$): collision iff
the two open relative-position intervals overlap on the $\tau$ axis.

This is the canonical predicate. It subsumes §1.3: when both endpoints
are stationary ($p_i^t = p_i^{t+1}$ and $p_j^t = p_j^{t+1}$),
$\Delta v^{x,y} = 0$ and the predicate degenerates to
$\mathrm{StaticOverlap}_\varepsilon(i,j)$.

### 1.5 Bubble–obstacle overlap

Static obstacles are unit cells (grid value `1`). Per
`start-kit/src/ActionModel.cpp` lines 210–235
(`motion_hits_hard_obstacle`), each obstacle is a stationary
$\mathrm{BoxMotion}$ with $\mathrm{size} = 1.0$ at integer corner
$(c, r)$. The obstacle overlap predicate is the same
$\mathrm{SweptOverlap}_\varepsilon$ with the obstacle pinned at
$\Delta v = 0$ relative to itself. Substrate constraints inherit this
form for free; we treat obstacles as a special case of "agent with
$y_{j,*,*,*} = 0$".

---

## 2. Counter-example: strictly stronger than v/edge + edge-swap

Take a $4 \times 4$ grid, $a = 1.0$, $d = 10$, two agents.

**Initial state at tick $t = 0$:**

```
   col→ 0   1   2   3
 row 0  .   .   .   .
 row 1  .  i→   .   .         agent i at (row=1, col=1), facing E (ori=0)
 row 2  .   ↑   .   .         agent j at (row=2, col=1), facing N (ori=3)
 row 3  .   j   .   .                  ↑  = facing North
```

Both agents issue `FW`. Over the 10-tick action window, agent $i$
slides east from cell $(1,1)$ to cell $(1,2)$; agent $j$ slides north
from cell $(2,1)$ to cell $(1,1)$.

**Discrete-cell trajectory at the tick boundaries:**

| LP-tick | $i$ cell | $j$ cell |
|---|---|---|
| 0 | $(1,1)$ | $(2,1)$ |
| 10 (post-action) | $(1,2)$ | $(1,1)$ |

At no integer tick boundary do the two agents share a cell, and they
never traverse the same directed edge in opposite directions (they
traverse $\bigl((1,1)\!\to\!(1,2)\bigr)$ and $\bigl((2,1)\!\to\!(1,1)\bigr)$
respectively — disjoint edges, not a swap). So:

- **Vertex MAPF:** $\sum_r x_{r,v,t} \le 1$ — passes.
- **Edge-swap MAPF:** $\sum_r y_{r,u,v,t} + \sum_r y_{r,v,u,t} \le 1$ —
  passes (no head-on swap).

**Geometric model at counter $c = 5$ (mid-tick), $a = 1$:**

- Agent $i$: $p_i = (\mathrm{col}=1 + 5/10,\ \mathrm{row}=1) = (1.5,\ 1.0)$.
  Bubble $B_i = [1.5,\ 2.5] \times [1.0,\ 2.0]$.
- Agent $j$: $p_j = (\mathrm{col}=1,\ \mathrm{row}=2 + 5/10\cdot(-1)) =
  (1.0,\ 1.5)$ (north is $-y$).
  Bubble $B_j = [1.0,\ 2.0] \times [1.5,\ 2.5]$.

Intersection: $[1.5,\ 2.0] \times [1.5,\ 2.0]$ — a $0.5 \times 0.5$
square. $\mathrm{StaticOverlap}_\varepsilon(i, j)$ holds (overlap is
$0.5 \gg \varepsilon = 10^{-4}$). The two bubbles overlap on the shared
corner cell $(1.5, 1.5)$ for an entire half of the tick window
($\tau \in [\,…\,] \subseteq (0, 1)$ from the swept predicate).

```
ASCII at counter c = 5, agentSize = 1.0
(coordinates in continuous (col, row) units; +x east, +y south)

   x→  0      1      2      3
 y=0   +------+------+------+------+
       |      |      |      |      |
 y=1   +------+##BBBB+======+------+
       |      |##BBBB|======|      |   B = agent i bubble (1.5..2.5, 1..2)
 y=2   +------+##XXXX+======+------+   J = agent j bubble (1..2,   1.5..2.5)
       |      |##JJJJ|      |      |   X = OVERLAP region (1.5..2, 1.5..2)
 y=3   +------+##JJJJ+------+------+   # = j's anchor column (col=1)
       |      |      |      |      |
 y=4   +------+------+------+------+
```

So `SweptOverlap` returns true; the C++ simulator rejects the joint
action (line 661–664 throws "Sanity check failed after dependency
resolution: agent $i$ overlaps agent $j$"). The v/edge encoding
considers the action legal. **The geometric model is strictly
stronger.**

The corollary is that any planner whose substrate enforces only v/edge
+ edge-swap will produce schedules the 2026 simulator rejects with
`schedule_errors++`, retaining the previous schedule (per
`01_problem_formulation.md` §6.2). This is a hard correctness gap, not
a tuning issue.

---

## 3. Cross-reference to the C++ collision check

The canonical predicate lives in
`start-kit/src/ActionModel.cpp`. The whole resolution loop is gated by
`moving_boxes_collide` (continuous-tick, lines 188–208) and the
post-tick `sanity_check_states` (lines 555–668). Both reduce to the
same axis-aligned-overlap inequality.

### 3.1 The static check (lines 656–658)

```cpp
const bool overlap =
    ri.min_x < rj.max_x - _overlap_eps && ri.max_x > rj.min_x + _overlap_eps &&
    ri.min_y < rj.max_y - _overlap_eps && ri.max_y > rj.min_y + _overlap_eps;
```

Variable map:

| C++ | math symbol (§1) |
|---|---|
| `ri.min_x` | $x_i^{\min} = x_i$ (the real $x$ of agent $i$) |
| `ri.max_x` | $x_i^{\max} = x_i + a$ |
| `ri.min_y` | $y_i^{\min} = y_i$ |
| `ri.max_y` | $y_i^{\max} = y_i + a$ |
| `rj.{min,max}_{x,y}` | analogous for $j$ |
| `_overlap_eps` | $\varepsilon = 10^{-4}$ |

Identical to §1.3 above.

### 3.2 The swept check (lines 188–208)

```cpp
bool moving_boxes_collide(const BoxMotion& a, const BoxMotion& b)
{
    const Rect ra = make_swept_rect(a);
    const Rect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb))
        return false;

    const float d0x = a.x0 - b.x0;
    const float d0y = a.y0 - b.y0;
    const float dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    const float dvy = (a.y1 - a.y0) - (b.y1 - b.y0);

    float tx0 = 0.0f, tx1 = 1.0f;
    float ty0 = 0.0f, ty1 = 1.0f;
    if (!intersect_open_linear_interval(d0x, dvx, -a.size, b.size, tx0, tx1))
        return false;
    if (!intersect_open_linear_interval(d0y, dvy, -a.size, b.size, ty0, ty1))
        return false;

    return std::max(tx0, ty0) <= std::min(tx1, ty1);
}
```

Variable map:

| C++ | math symbol (§1.4) |
|---|---|
| `a.x0, a.y0` | $p_i(s_i^t) = (x_i^t, y_i^t)$ |
| `a.x1, a.y1` | $p_i(s_i^{t+1}) = (x_i^{t+1}, y_i^{t+1})$ |
| `b.x0, b.y0` | $p_j(s_j^t)$ |
| `b.x1, b.y1` | $p_j(s_j^{t+1})$ |
| `a.size` (= `b.size`) | $a = \mathrm{agentSize}$ |
| `d0x, d0y` | $\Delta_0^x, \Delta_0^y$ |
| `dvx, dvy` | $\Delta v^x, \Delta v^y$ |
| `[tx0, tx1]` | $I^x$ (the open $\tau$-interval where the relative $x$ position is in $(-a, a)$) |
| `[ty0, ty1]` | $I^y$ |
| return value | $\mathrm{SweptOverlap}_\varepsilon(i, j; t)$ |

The swept-rectangle prefilter (lines 137–145, 147–149) is an exact
necessary condition (sweep-AABB overlap), used to short-circuit the
linear-interval test. Our substrate may use the same prefilter to
prune candidate $(i, j, t)$ pairs but must apply the
linear-interval test for any pair that survives.

### 3.3 Anchoring convention (load-bearing!)

Note that the C++ uses **upper-left-corner** anchoring (the bubble is
$[\mathrm{real}.x,\ \mathrm{real}.x + a] \times [\mathrm{real}.y,\
\mathrm{real}.y + a]$), and the real position is the integer cell
$(\mathrm{col},\mathrm{row})$ + a $\mathrm{counter}/d$ offset *along
the orientation axis*. For $a = 1$ (the default and presumably the
contest setting) the bubble exactly fills its anchor cell when at
rest. For $a \neq 1$ the corner-anchor convention means an
"oversized" bubble extends further south-east, not symmetrically. We
match this verbatim. **Mismatch w.r.t. /problem text:** the public
problem-page wording suggests a "robot safety bubble *of side*
agentSize" without specifying the anchor; only the C++ source reveals
the corner-anchor convention. If the contest later ships a
test with $a \neq 1$ where contestants rely on a centered bubble,
they will diverge from the canonical simulator. We adopt the
**C++ source as the canonical reference** and note this for the
revision targets in §6 — `01_problem_formulation.md` §5.4 should call
out the anchor explicitly.

---

## 4. Mapping the predicate to substrate constraints

Per `02_engg_anchor.md` §12, the substrate variables are

$$
x_{r,v,t},\quad y_{r,u,v,t},\quad z_{r,k,t},\quad q^{\mathrm{phase}}_{r,k,t}.
$$

The geometric collision predicate is naturally a constraint family
over **pairs of $y$-variables** (each $y_{r,u,v,t}$ encodes a
single tick's transition for one robot — it determines $p_r(s_r^t)$
and $p_r(s_r^{t+1})$ up to the orientation/counter sub-state, which
in the cell-level master is collapsed into the `(u,v,t)` triple via
the pricing reconstruction).

### 4.1 What pair-of-$y$ cliques become forbidden

For a given LP-tick window $[t, t+1]$ and any two distinct robots
$i \neq j$, define the set of **conflict pairs**

$$
\,\mathcal{C}(t) = \bigl\{\bigl((i,u_i,v_i),\ (j,u_j,v_j)\bigr) :
\text{transitions } (u_i \!\to\! v_i) \text{ and } (u_j \!\to\! v_j)
\text{ at tick } t \text{ trigger SweptOverlap}_\varepsilon\bigr\}.\,
$$

For each such pair the substrate posts the forbidden-pair (clique-of-2)
constraint:

$$
\boxed{
\,y_{i, u_i, v_i, t} + y_{j, u_j, v_j, t} \;\le\; 1
\quad
\forall \bigl((i,u_i,v_i),\ (j,u_j,v_j)\bigr) \in \mathcal{C}(t).\,
}
$$

This subsumes:

- **Vertex collision** ($v_i = v_j$ at the destination):
  swept-overlap holds at $\tau = 1$. Already a special case.
- **Edge swap** ($u_i = v_j \wedge v_i = u_j$): the two centre-paths
  pass through each other; swept-overlap holds at $\tau = 0.5$.
  Already a special case.
- **Corner-cut conflicts** like §2: two orthogonal moves whose swept
  bubbles intersect on a shared corner cell. **New** under the 2026
  model; **not** captured by the existing v/edge encoding.

### 4.2 Larger cliques

For three or more robots whose pairwise SweptOverlap predicates all
trigger at the same $\tau$ region, the constraint is implied by the
pairwise constraints (because $y \in \{0, 1\}$ and any two-of-three
sum $\le 1$ implies the three-way sum $\le 1$). So we do **not**
need to lift the cliques to higher arity for correctness; we only
need them for LP-relaxation strength. Lifting is a Phase-5 tuning
question, not a substrate-correctness question.

### 4.3 Bubble–obstacle as a unary constraint

Per §1.5, obstacles are stationary unit boxes. For each transition
$(r, u, v, t)$ whose swept centre path causes the agent's bubble to
overlap any wall cell along the way, post

$$
\boxed{\,y_{r, u, v, t} = 0.\,}
$$

This is just an extension of the `Legal` predicate
(`02_engg_anchor.md` §1) — **substrate-build-time** elimination of
the variable. Equivalent to "illegal transition zeroing"
(`02_mapf_notes_anchor_faithful.md` note 1 §1.2).

### 4.4 Substrate-build-time, not adapter-runtime

Both families are constructed when the substrate is materialized
(`ClosureCompiler`, `02_engg_anchor.md` §10.2) — they are functions
of $\Sigma_\Pi$, not adapter post-processing. Per `CLAUDE.md` §4 #1
(internality), no part of the geometric collision check may live in
the adapter as a runtime filter. The substrate either rejects the
forbidden pair, or there is no collision; there is no third option.

### 4.5 Master / pricing split

Per `01_problem_formulation.md` §6.3 and `CLAUDE.md` §5.1
(carry-state laundering pitfall), the master variables are
**cell-level** and orientation lives in pricing. The geometric
collision predicate, however, depends on `(orientation, counter,
current_action)` — the very sub-state that lives in pricing. The
clean factorization:

- **Pricing**: when generating a per-agent column over the oriented
  state graph $(\mathrm{cell}, \theta, t, \mathrm{counter},
  \mathrm{mode})$, the pricing DP knows the agent's continuous
  centre path on every tick; it emits the column's
  contribution to each **cell-level** $y_{r,u,v,t}$ master variable.
- **Master**: the master then posts pairwise forbidden-clique
  constraints over the cell-level $y$ variables, where
  $\mathcal{C}(t)$ is constructed by **enumerating the
  representative oriented paths** that each $(u, v, t)$ transition
  could embody. For $a = 1$ and the four-orientation cardinal
  action set, this enumeration is a fixed, small lookup table per
  cell pair (a $4 \times 4$ table at most: each robot's four
  possible orientations entering the transition).

The substrate-build-time enumeration of $\mathcal{C}(t)$ is what
makes the constraint family ILP-friendly. It is sized
$O(|V| \cdot |\mathrm{neigh}|^2 \cdot |\theta|^2 \cdot H)$ in the
worst case, but for a sparse warehouse map with a 4-neighbourhood
the practical cardinality is small. The detailed sizing is a
follow-up task; the **shape** of the constraint is fixed by §4.1.

---

## 5. ILP-friendly discretisation

The continuous-time predicate is a quadratic-in-$\tau$ membership
test over an open interval. The C++ closes that test in
$O(1)$ time per pair, but the resulting truth value is a yes/no flag
that the substrate either accepts or rejects. To embed the predicate
in an ILP, we discretise.

### 5.1 The sufficient-sample principle

For each pair $((i,u_i,v_i,t), (j,u_j,v_j,t))$, sample the
relative bubble configuration at every integer pricing-tick
$c \in \{0, 1, …, d\}$ (so $\tau_c = c / d$). At each sample, check
$\mathrm{StaticOverlap}_\varepsilon$ on the snapshot bubbles
$B_i(\tau_c)$ and $B_j(\tau_c)$. If **any** sample triggers
overlap, post the forbidden pair into $\mathcal{C}(t)$.

Number of overlap checks per pair per tick: $d + 1$ (default $11$
for $\mathrm{agentCounter} = 10$). Per agent pair per LP-window
of $H$ ticks: $O(H \cdot (d+1))$. Per substrate build: multiply by
$|R|^2$ in the worst case, but the swept-AABB prefilter
(§3.2) drops this to $O(|R|)$ per tick in a typical sparse
warehouse.

### 5.2 Why $d+1$ samples are sufficient

The bubble centre $P_i(\tau)$ is **affine** in $\tau$ (linear
interpolation, Lipschitz constant $\|p_i^{t+1} - p_i^t\| \le 1$
in the $\ell_\infty$ norm — at most one cell of motion per tick).
Two affine-moving axis-aligned squares of side $a$ have an overlap
window in $\tau$ that is itself an interval (possibly empty). The
overlap interval has length

$$
\,L \;\le\; \min\!\left(\frac{2a}{|\Delta v^x|},\ \frac{2a}{|\Delta v^y|}\right),\,
$$

i.e. it shrinks no faster than $2a / 1 = 2a$ in the worst case. For
$a = 1$ and $d = 10$, sample spacing in $\tau$ is $1/d = 0.1$, and
the overlap interval, **if non-empty**, has length $\ge 2 \cdot
\varepsilon \approx 2 \cdot 10^{-4}$ ... but this is *not* a useful
lower bound: a glancing trajectory can have an arbitrarily short
overlap window. So sampling alone does not detect every overlap.

**Correct argument:** the canonical pricing DP already operates on
the integer-counter state $(\mathrm{cell}, \theta, c, \mathrm{mode})$
with $c \in \{0, …, d\}$. The natural pricing-tick is precisely
$c$. Two pricing columns at the same $c$ that have overlapping
bubbles are detected by the static check at $c$. Two columns whose
bubbles overlap **strictly between** integer $c$ values must
either:

(a) overlap at an integer $c$ as well (because the bubbles are
    width-$a$, far larger than the per-pricing-tick motion
    of $1/d$), or

(b) be a glancing intersection of length $< 1/d$ — which the C++
    `_overlap_eps = 10^{-4}$ tolerance treats as non-conflicting.

For the default $a = 1, d = 10$: per-pricing-tick motion is $0.1$;
the bubble is $1.0$ wide. A glancing intersection that misses
every integer sample requires its $\tau$-window to fit strictly
between two adjacent samples, i.e. have length $< 1/d$. Since the
two bubbles overlap iff their relative position is in $(-a, a) =
(-1, 1)$, and the relative position moves at $\le 2/d$ per
pricing-tick (worst-case head-on), the entry-and-exit window
has length $\ge a/(1/d) = a d = 10$ samples for parallel motion
and $\ge a/(2/d) = a d / 2 = 5$ samples for head-on motion. **In
all warehouse-relevant configurations the sample density catches
the overlap.**

(For paranoid safety, the substrate builder may additionally call
the exact swept predicate on every pair that passes the sweep-AABB
prefilter — that is a constant-factor cost, and gives byte-exact
agreement with the C++. We recommend this.)

### 5.3 Recommended substrate-build sequence

For each LP-tick $t \in \{0, …, H-1\}$:

1. Enumerate every legal transition $(r, u, v, t)$ — this gives the
   cell-level $y$ candidates per `01_problem_formulation.md` §6.3.
2. For each transition, lift it to the per-orientation,
   per-counter-bin representative continuous path
   $\{P_r(\tau_c)\}_{c=0}^{d}$ via §1.1.
3. Bucket transitions into cells via the swept-AABB prefilter
   (§3.2 — neighbour radius $1 + a$ per `ActionModel.cpp` line 752).
4. For each candidate pair, run the exact swept predicate
   (`moving_boxes_collide`-equivalent code in Rust). If true, add
   the pair to $\mathcal{C}(t)$.
5. Emit the forbidden-pair constraints (§4.1) into the master.

Step 4 is what guarantees byte-exact agreement with the C++
simulator under `ReplayPASS`; sampling alone (steps 2–3) is the
ILP-friendly relaxation.

---

## 6. Documents that need revision

This commit deliberately does **not** modify
`01_problem_formulation.md` or `02_mapf_notes_anchor_faithful.md` — the
revisions land in follow-up commits. Citations:

### `docs/lorr/01_problem_formulation.md`

- **§5.4** ("What $\Sigma_\Pi$ absorbs") — replace the bullets
  *vertex collision* and *edge-swap collision* with a single bullet
  *geometric square-bubble overlap* citing this document's §1 and
  §4. The "queueing and congestion" bullet stays as is — it emerges
  from the new constraint family the same way.
- **§6.2** ("Cross-agent lock constraint") — unaffected by B1 (lock
  semantics are orthogonal to collisions); leave alone.
- **§6.3** ("Cell-level master, oriented pricing") — add a paragraph
  noting that the geometric collision predicate is constructed at
  substrate-build time as forbidden-pair constraints over cell-level
  $y$-variables, with the per-orientation/per-counter expansion
  living in pricing's enumeration of representative paths (this
  document's §4.5).
- **§5.4** is also the natural place to call out the **upper-left
  corner anchoring** convention (this document's §3.3) so future
  readers know it is load-bearing.

### `docs/lorr/02_mapf_notes_anchor_faithful.md`

- **note 1 §3** ("Local forcing operator") — examples enumerate
  vertex/edge collision predicates as if they exhaust the conflict
  space. Add a note that under the 2026 geometric model the
  conflict family is the swept-bubble predicate (this document's
  §1.4) and the v/edge predicates are special cases.
- **note 1 §4(a)** ("Resource-gadget design") — the note currently
  treats vertex-occupancy + edge-swap as the **whole** collision
  story. Revise to say: cell-level resource gadgets are still
  correct *under the master/pricing split* (per `CLAUDE.md` §5.1),
  but the collision constraint family at the master is the
  forbidden-pair constraint (this document's §4.1), not a single
  vertex-occupancy gadget.
- **note 3 §5** ("What the constraints absorb") — bullets *vertex
  collision* and *edge-swap collision* should be merged into
  *geometric square-bubble overlap*, citing this document.

No change to `02_mapf_notes_anchor_faithful.md` notes 2, 3 §1–§4, or
notes 1 §1–§2 / §5–§10.

---

## 7. Internality check

Per `CLAUDE.md` §4 #1 + `02_engg_anchor.md` §15 #4: every derived
quantity must be a function of $\Sigma_\Pi$. The geometric
collision predicate is:

- A function of the packet's primitive predicates (cell positions,
  orientations, counters, action labels — all in
  `Σ_Π`'s primitive base per `01_problem_formulation.md` §5).
- A function of the substrate variables ($x, y, z, q^\mathrm{phase}$)
  via the `(u,v,t)` indexing of the $y$ family.
- Constructed by `ClosureCompiler` at substrate-build time
  (no adapter post-hoc filtering).

Therefore the predicate satisfies the internality test. It is a
**hard constraint**, never a penalty term. There is no
"collision-pressure" sidecar.

---

## 8. Receipt impact

`ReplayPASS` (per `02_engg_anchor.md` §15.5) re-runs `engine::tick`
on the witness. Once the Rust port of `engine::tick` calls the same
`moving_boxes_collide` predicate, any schedule produced by the new
substrate either replays cleanly (no `schedule_errors++`) or the
substrate is buggy. There is no third option.

`DualPASS` (per `02_engg_anchor.md` §15.6) is unaffected at the
schema level — the dual cut still proves no schedule reaches a higher
$\sum z$ — but the **value** of the cut tightens: the geometric
predicate forbids more schedules than v/edge, so the optimum can
only stay the same or decrease, and the dual bound matches.

---

## 9. Audit-register update

B1 closed by commit `bc8baae`; downstream items A2.1 (simulator port
verification) and A2.2 (substrate solve) are unblocked w.r.t. the
collision model.
