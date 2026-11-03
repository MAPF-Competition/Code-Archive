#include "block_oracle.h"
#include "lever_config.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>

namespace BlockOracle {

namespace {

int B = 8;                           // block edge length (runtime: 4 on sub-2M maps for sharper corridor gradients)
constexpr uint16_t UNREACH = 0xFFFF;
constexpr size_t MAX_CACHED_FIELDS = 4096;
constexpr int MAX_NEW_FIELDS_PER_CALL = 256;  // protect the planning budget

int g_rows = 0, g_cols = 0;
int g_block_cols = 0;
bool g_built = false;

std::vector<int32_t> g_node_of_cell;  // -1 for obstacles
int g_num_nodes = 0;
// CSR adjacency. Forward = a->b edges (APSP dist s->t, route_nodes). Reverse =
// b->a, used by the per-goal field so field[node]=dist(node->goal) holds even
// when the graph is directed. Identical when there is no one-way field.
std::vector<int32_t> g_adj_head;
std::vector<int32_t> g_adj_list;
std::vector<int32_t> g_radj_head;
std::vector<int32_t> g_radj_list;

// --- one-way field (LORR_ONEWAY_FILE) ---------------------------------------
// Forbidden directed cell-moves, indexed [cell*4 + dir] (dir 0=E 1=W 2=S 3=N).
// Empty/inactive => no constraint => component graph stays undirected.
std::vector<uint8_t> g_ow_blocked;
bool g_ow_active = false;

inline int move_dir(int from, int to)   // -1 if not orthogonally adjacent
{
    const int d = to - from;
    if (d == 1) return 0;          // east
    if (d == -1) return 1;         // west
    if (d == g_cols) return 2;     // south
    if (d == -g_cols) return 3;    // north
    return -1;
}

inline bool ow_block(int from, int to)
{
    if (!g_ow_active) return false;
    const int dir = move_dir(from, to);
    if (dir < 0) return false;
    const size_t idx = static_cast<size_t>(from) * 4 + dir;
    return idx < g_ow_blocked.size() && g_ow_blocked[idx] != 0;
}

// Load the per-map one-way spec (no-op if env unset / file missing). Called from
// build() after g_rows/g_cols are known.
void load_oneway()
{
    g_ow_active = false;
    g_ow_blocked.clear();
    // The one-way field path comes from config (config/maps/<map>.json): iron's
    // scene_mp_2p_01.json sets LORR_ONEWAY_FILE to its .oneway sidecar; other maps
    // leave it empty (off). build() runs after lever_config::load(), so this is safe.
    // env LORR_ONEWAY_FILE=<p> overrides; ="" disables.
    std::string owp = lever_config::get_str("LORR_ONEWAY_FILE");
    if (owp.empty())
        return;
    const char* path = owp.c_str();
    std::FILE* fp = std::fopen(path, "r");
    if (!fp)
        return;
    const int ncell = g_rows * g_cols;
    g_ow_blocked.assign(static_cast<size_t>(ncell) * 4, 0);
    int from, to, n = 0;
    while (std::fscanf(fp, "%d %d", &from, &to) == 2)
    {
        if (from < 0 || from >= ncell)
            continue;
        const int dir = move_dir(from, to);
        if (dir < 0)
            continue;
        g_ow_blocked[static_cast<size_t>(from) * 4 + dir] = 1;
        n++;
    }
    std::fclose(fp);
    g_ow_active = (n > 0);
    std::fprintf(stderr, "[OneWayField] loaded %d forbidden directed moves from %s (active=%d)\n",
                 n, path, g_ow_active ? 1 : 0);
}

// goal node -> slot in g_fields
std::unordered_map<int, int> g_field_of_goal_node;
std::vector<std::vector<uint16_t>> g_fields;
std::deque<int> g_field_order;  // FIFO eviction of goal nodes
int g_new_fields_this_call = 0;

// all-pairs hop table (g_apsp[s*N + t]); empty until build_apsp()
std::vector<uint16_t> g_apsp;
bool g_apsp_ready = false;
constexpr double APSP_MEM_CAP_BYTES = 24e9;  // leave headroom on 64 GiB eval

// per-node minimal passage width (cells); 99 = unset/wide. Built by mark_widths.
std::vector<uint8_t> g_node_width;

// per directed CSR edge (a->b): centroid of the FROM-cells on the a/b block
// border = the "exit" an agent in block a heads to when routing toward a goal
// reached via b. Indexed parallel to g_adj_list. Used by h_smooth(): distance to
// this exit telescopes to ~0 at the boundary, so the smooth heuristic stays
// globally monotone (each block crossing nets -B). Built in build().
std::vector<int32_t> g_adj_bcr;
std::vector<int32_t> g_adj_bcc;

}  // namespace

void build(const std::vector<int>& map, int rows, int cols, int block_size)
{
    if (g_built)
        return;
    if (block_size > 0)
        B = block_size;
    g_rows = rows;
    g_cols = cols;
    g_block_cols = (cols + B - 1) / B;
    load_oneway();   // populate the directed one-way mask before edge collection

    g_node_of_cell.assign(static_cast<size_t>(rows) * cols, -1);

    // label connected components of free cells within each block (BFS,
    // 4-connectivity restricted to the block)
    std::vector<int> stack;
    int next_node = 0;
    for (int br = 0; br * B < rows; br++)
    {
        for (int bc = 0; bc * B < cols; bc++)
        {
            const int r0 = br * B, c0 = bc * B;
            const int r1 = std::min(rows, r0 + B), c1 = std::min(cols, c0 + B);
            for (int r = r0; r < r1; r++)
            {
                for (int c = c0; c < c1; c++)
                {
                    const int cell = r * cols + c;
                    if (map[cell] == 1 || g_node_of_cell[cell] != -1)
                        continue;
                    const int node = next_node++;
                    stack.clear();
                    stack.push_back(cell);
                    g_node_of_cell[cell] = node;
                    while (!stack.empty())
                    {
                        const int cur = stack.back();
                        stack.pop_back();
                        const int cr = cur / cols, ccol = cur % cols;
                        const int drs[4] = {0, 0, 1, -1};
                        const int dcs[4] = {1, -1, 0, 0};
                        for (int k = 0; k < 4; k++)
                        {
                            const int nr = cr + drs[k], nc = ccol + dcs[k];
                            if (nr < r0 || nr >= r1 || nc < c0 || nc >= c1)
                                continue;
                            const int ncell = nr * cols + nc;
                            if (map[ncell] == 1 || g_node_of_cell[ncell] != -1)
                                continue;
                            // One-way aware node formation: merge two adjacent
                            // free cells into the SAME node only if BOTH directions
                            // are allowed. Cells separated by a one-way land in
                            // DIFFERENT nodes, so the directed edge survives into
                            // the guide (APSP/h_direct), not just the PIBT gate.
                            // Without a field ow_block()==false -> byte-identical.
                            if (ow_block(cur, ncell) || ow_block(ncell, cur))
                                continue;
                            g_node_of_cell[ncell] = node;
                            stack.push_back(ncell);
                        }
                    }
                }
            }
        }
    }
    g_num_nodes = next_node;

    // collect DIRECTED edges between touching components of adjacent cells in
    // different nodes (covers cross-block borders; intra-block pairs share a
    // node already). With a one-way field, the against-flow direction is
    // dropped so the component graph becomes directional; with no field both
    // directions are kept and the graph is undirected exactly as before.
    std::vector<std::pair<int32_t, int32_t>> edges;   // directed a -> b
    edges.reserve(static_cast<size_t>(g_num_nodes) * 4);
    for (int r = 0; r < rows; r++)
    {
        for (int c = 0; c < cols; c++)
        {
            const int cell = r * cols + c;
            const int a = g_node_of_cell[cell];
            if (a < 0)
                continue;
            if (c + 1 < cols)
            {
                const int nb = cell + 1;
                const int b = g_node_of_cell[nb];
                if (b >= 0 && b != a)
                {
                    if (!ow_block(cell, nb)) edges.push_back({a, b});
                    if (!ow_block(nb, cell)) edges.push_back({b, a});
                }
            }
            if (r + 1 < rows)
            {
                const int nb = cell + cols;
                const int b = g_node_of_cell[nb];
                if (b >= 0 && b != a)
                {
                    if (!ow_block(cell, nb)) edges.push_back({a, b});
                    if (!ow_block(nb, cell)) edges.push_back({b, a});
                }
            }
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());

    // forward CSR (directed a->b): APSP row s = dist(s -> t); route_nodes
    {
        std::vector<int> deg(g_num_nodes, 0);
        for (const auto& e : edges)
            deg[e.first]++;
        g_adj_head.assign(g_num_nodes + 1, 0);
        for (int i = 0; i < g_num_nodes; i++)
            g_adj_head[i + 1] = g_adj_head[i] + deg[i];
        g_adj_list.assign(g_adj_head[g_num_nodes], 0);
        std::vector<int> fill(g_num_nodes, 0);
        for (const auto& e : edges)
            g_adj_list[g_adj_head[e.first] + fill[e.first]++] = e.second;
    }
    // reverse CSR (b->a): the per-goal field expands the goal over reverse
    // edges so field[node] = dist(node -> goal) is correct on a directed graph.
    {
        std::vector<int> deg(g_num_nodes, 0);
        for (const auto& e : edges)
            deg[e.second]++;
        g_radj_head.assign(g_num_nodes + 1, 0);
        for (int i = 0; i < g_num_nodes; i++)
            g_radj_head[i + 1] = g_radj_head[i] + deg[i];
        g_radj_list.assign(g_radj_head[g_num_nodes], 0);
        std::vector<int> fill(g_num_nodes, 0);
        for (const auto& e : edges)
            g_radj_list[g_radj_head[e.second] + fill[e.second]++] = e.first;
    }

    // per directed CSR edge (a->b): centroid of the FROM-cells on the a/b border.
    // For a->b the exit cells live in block a (cell), for b->a they live in b (nb).
    {
        const size_t E = g_adj_list.size();
        std::vector<int64_t> sr(E, 0), sc(E, 0);
        std::vector<int32_t> cnt(E, 0);
        auto edge_index = [&](int a, int b) -> int {
            for (int k = g_adj_head[a]; k < g_adj_head[a + 1]; k++)
                if (g_adj_list[k] == b) return k;
            return -1;
        };
        auto add = [&](int a, int b, int from_cell) {
            const int k = edge_index(a, b);
            if (k < 0) return;
            sr[k] += from_cell / cols; sc[k] += from_cell % cols; cnt[k]++;
        };
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < cols; c++) {
                const int cell = r * cols + c;
                const int a = g_node_of_cell[cell];
                if (a < 0) continue;
                if (c + 1 < cols) {
                    const int nb = cell + 1, b = g_node_of_cell[nb];
                    if (b >= 0 && b != a) {
                        if (!ow_block(cell, nb)) add(a, b, cell);
                        if (!ow_block(nb, cell)) add(b, a, nb);
                    }
                }
                if (r + 1 < rows) {
                    const int nb = cell + cols, b = g_node_of_cell[nb];
                    if (b >= 0 && b != a) {
                        if (!ow_block(cell, nb)) add(a, b, cell);
                        if (!ow_block(nb, cell)) add(b, a, nb);
                    }
                }
            }
        g_adj_bcr.assign(E, 0); g_adj_bcc.assign(E, 0);
        for (size_t k = 0; k < E; k++)
            if (cnt[k] > 0) {
                g_adj_bcr[k] = static_cast<int32_t>(sr[k] / cnt[k]);
                g_adj_bcc[k] = static_cast<int32_t>(sc[k] / cnt[k]);
            }
    }

    g_built = true;
}

bool built() { return g_built; }

int ensure_goal(int goal_cell)
{
    if (!g_built || goal_cell < 0 ||
        goal_cell >= static_cast<int>(g_node_of_cell.size()))
        return -1;
    const int gnode = g_node_of_cell[goal_cell];
    if (gnode < 0)
        return -1;

    auto it = g_field_of_goal_node.find(gnode);
    if (it != g_field_of_goal_node.end())
        return it->second;

    if (g_new_fields_this_call >= MAX_NEW_FIELDS_PER_CALL)
        return -1;  // budget guard; caller falls back to manhattan this round
    g_new_fields_this_call++;

    // BFS over the node graph
    std::vector<uint16_t> field(g_num_nodes, UNREACH);
    std::deque<int> q;
    field[gnode] = 0;
    q.push_back(gnode);
    while (!q.empty())
    {
        const int cur = q.front();
        q.pop_front();
        const uint16_t d = field[cur];
        // expand over REVERSE edges: a node x with an edge x->cur can reach the
        // goal in d+1 hops, so field[x] = dist(x -> goal).
        for (int k = g_radj_head[cur]; k < g_radj_head[cur + 1]; k++)
        {
            const int nxt = g_radj_list[k];
            if (field[nxt] != UNREACH)
                continue;
            field[nxt] = static_cast<uint16_t>(d + 1);
            q.push_back(nxt);
        }
    }

    int slot;
    if (g_fields.size() < MAX_CACHED_FIELDS)
    {
        slot = static_cast<int>(g_fields.size());
        g_fields.push_back(std::move(field));
    }
    else
    {
        // evict oldest
        const int old_goal_node = g_field_order.front();
        g_field_order.pop_front();
        slot = g_field_of_goal_node[old_goal_node];
        g_field_of_goal_node.erase(old_goal_node);
        g_fields[slot] = std::move(field);
    }
    g_field_of_goal_node[gnode] = slot;
    g_field_order.push_back(gnode);
    return slot;
}

void build_apsp()
{
    if (!g_built || g_apsp_ready || g_num_nodes <= 0) {
        std::fprintf(stderr, "[BlockOracle] build_apsp early-return built=%d ready=%d N=%d\n",
                     g_built ? 1 : 0, g_apsp_ready ? 1 : 0, g_num_nodes);
        return;
    }
    const double bytes = static_cast<double>(g_num_nodes) * g_num_nodes * 2;
    if (bytes > APSP_MEM_CAP_BYTES) {
        std::fprintf(stderr, "[BlockOracle] APSP SKIPPED mem-cap N=%d (%.1f GB)\n",
                     g_num_nodes, bytes / 1e9);
        return;  // lazy per-goal fields remain the fallback
    }

    const int N = g_num_nodes;
    g_apsp.assign(static_cast<size_t>(N) * N, UNREACH);
    #pragma omp parallel
    {
        std::vector<int> q(N);
        #pragma omp for schedule(dynamic, 64)
        for (int s = 0; s < N; s++)
        {
            uint16_t* row = &g_apsp[static_cast<size_t>(s) * N];
            int qh = 0, qt = 0;
            row[s] = 0;
            q[qt++] = s;
            while (qh < qt)
            {
                const int cur = q[qh++];
                const uint16_t d = row[cur];
                for (int k = g_adj_head[cur]; k < g_adj_head[cur + 1]; k++)
                {
                    const int nxt = g_adj_list[k];
                    if (row[nxt] != UNREACH)
                        continue;
                    row[nxt] = static_cast<uint16_t>(d + 1);
                    q[qt++] = nxt;
                }
            }
        }
    }
    g_apsp_ready = true;
    std::fprintf(stderr, "[BlockOracle] APSP built N=%d ready=1 oneway_active=%d\n",
                 g_num_nodes, g_ow_active ? 1 : 0);
}

bool apsp_ready() { return g_apsp_ready; }

int h_direct(int cell, int goal_cell, bool& reachable)
{
    reachable = true;
    const int gr = goal_cell / g_cols, gc = goal_cell % g_cols;
    const int r = cell / g_cols, c = cell % g_cols;
    const int manhattan = std::abs(r - gr) + std::abs(c - gc);
    if (!g_apsp_ready)
        return manhattan;
    if (cell < 0 || goal_cell < 0 ||
        cell >= static_cast<int>(g_node_of_cell.size()) ||
        goal_cell >= static_cast<int>(g_node_of_cell.size()))
        return manhattan;
    const int a = g_node_of_cell[cell];
    const int b = g_node_of_cell[goal_cell];
    if (a < 0 || b < 0)
        return manhattan;
    const uint16_t hops = g_apsp[static_cast<size_t>(a) * g_num_nodes + b];
    if (hops == UNREACH)
    {
        reachable = false;
        return INT_MAX / 4;
    }
    const int oracle = hops > 0 ? (static_cast<int>(hops) - 1) * B : 0;
    return std::max(manhattan, oracle);
}

// Route-aware smooth distance estimate. SURGICAL refinement of h_direct(), which
// returns max(manhattan, (hops-1)*B). The crucial property of h_direct: in OPEN
// terrain the block route is ~straight, so manhattan >= (hops-1)*B and h_direct
// returns smooth per-cell MANHATTAN -- a fine, correct gradient. The flat plateau
// (no within-block gradient -> the "grille") only appears where the ORACLE term
// dominates (manhattan < (hops-1)*B): detour regions like the cul-de-sac pocket,
// where the route is far longer than the straight line.
//
// h_smooth() therefore changes NOTHING in the manhattan-dominated regime (returns
// manhattan, byte-identical to h_direct -> open mainland keeps its working
// gradient, cannot diffuse). ONLY in the oracle-dominated plateau does it add a
// within-block gradient toward the BORDER the agent must exit through (the next
// node on the shortest APSP path, which detours around obstacles):
//   plateau:  value = (hops-1)*B + min(B-1, manhattan(cell -> exit_border))
// The offset is capped at B-1 so a real hop step (=B) always dominates -> the
// cross-block ordering stays that of h_direct; the offset only breaks the
// within-block plateau, dissolving the grille and steering pocket agents toward
// the open mainland (where manhattan takes over).
int h_smooth(int cell, int goal_cell, bool& reachable)
{
    reachable = true;
    if (!g_apsp_ready || cell < 0 || goal_cell < 0 ||
        cell >= static_cast<int>(g_node_of_cell.size()) ||
        goal_cell >= static_cast<int>(g_node_of_cell.size()))
        return h_direct(cell, goal_cell, reachable);
    const int a = g_node_of_cell[cell];
    const int b = g_node_of_cell[goal_cell];
    if (a < 0 || b < 0)
        return h_direct(cell, goal_cell, reachable);
    const uint16_t hops = g_apsp[static_cast<size_t>(a) * g_num_nodes + b];
    if (hops == UNREACH) { reachable = false; return INT_MAX / 4; }
    const int r = cell / g_cols, c = cell % g_cols;
    const int gr = goal_cell / g_cols, gc = goal_cell % g_cols;
    const int manhattan = std::abs(r - gr) + std::abs(c - gc);
    const int oracle = hops > 0 ? (static_cast<int>(hops) - 1) * B : 0;
    // Regime test: when is the smooth per-cell MANHATTAN gradient correct (open
    // terrain) vs misleading (a detour is needed -> grille plateau or wall-hug)?
    //   mode 1 (grille only): detour iff oracle floor already exceeds manhattan
    //     (manhattan < (hops-1)*B). Leaves wall-hug (manhattan-into-wall) alone.
    //   mode 2 (grille + wall-hug): detour iff the block ROUTE is materially
    //     longer than the straight line (hops*B - manhattan > 2*B). This also
    //     catches cells whose straight line points THROUGH an obstacle (wall-hug),
    //     while the 2*B margin keeps open mainland (where the route ~ straight,
    //     hops*B - manhattan <= ~B from block granularity) on smooth manhattan.
    // Read via lever_config (env LORR_GEO_SMOOTHH overrides config overrides 0);
    // static-once at first plan call, after lever_config::load().
    static const int smooth_mode = lever_config::get_int("LORR_GEO_SMOOTHH");
    const bool detour = (smooth_mode >= 2)
        ? (static_cast<int>(hops) * B - manhattan > 2 * B)
        : (manhattan < oracle);
    if (!detour)                    // open / manhattan-dominated regime: UNCHANGED
        return manhattan;           // (== h_direct's max) -> smooth mainland gradient kept
    // detour regime (grille plateau / behind a wall): add a within-block exit gradient
    int k_exit = -1;
    for (int k = g_adj_head[a]; k < g_adj_head[a + 1]; k++) {
        if (g_apsp[static_cast<size_t>(g_adj_list[k]) * g_num_nodes + b] == hops - 1) {
            k_exit = k; break;
        }
    }
    if (k_exit < 0)
        return oracle;              // fall back to the flat plateau (== h_direct)
    int off = std::abs(r - g_adj_bcr[k_exit]) + std::abs(c - g_adj_bcc[k_exit]);
    if (off > B - 1) off = B - 1;   // cap: a hop step (=B) always dominates
    return oracle + off;
}

int num_nodes() { return g_num_nodes; }

bool oneway_blocked(int from, int to) { return ow_block(from, to); }
bool oneway_active() { return g_ow_active; }

int node_of_cell(int cell)
{
    if (cell < 0 || cell >= static_cast<int>(g_node_of_cell.size()))
        return -1;
    return g_node_of_cell[cell];
}

int node_width(int node)
{
    if (node < 0 || node >= static_cast<int>(g_node_width.size()))
        return 99;
    return g_node_width[node];
}

void mark_widths(const std::vector<int>& map)
{
    if (!g_built || g_num_nodes <= 0)
        return;
    const int R = g_rows, C = g_cols;
    // per-cell free-run lengths along each axis; passage width = min of the two
    std::vector<int> hlen(static_cast<size_t>(R) * C, 0);
    std::vector<int> vlen(static_cast<size_t>(R) * C, 0);
    for (int r = 0; r < R; r++) {
        int c = 0;
        while (c < C) {
            if (map[r * C + c] != 0) { c++; continue; }
            int s = c;
            while (c < C && map[r * C + c] == 0) c++;
            for (int cc = s; cc < c; cc++) hlen[r * C + cc] = c - s;
        }
    }
    for (int c = 0; c < C; c++) {
        int r = 0;
        while (r < R) {
            if (map[r * C + c] != 0) { r++; continue; }
            int s = r;
            while (r < R && map[r * C + c] == 0) r++;
            for (int rr = s; rr < r; rr++) vlen[rr * C + c] = r - s;
        }
    }
    g_node_width.assign(g_num_nodes, 99);
    for (int cell = 0; cell < R * C; cell++) {
        const int node = g_node_of_cell[cell];
        if (node < 0) continue;
        int w = std::min(hlen[cell], vlen[cell]);
        if (w < 1) w = 1;
        if (w < g_node_width[node]) g_node_width[node] = static_cast<uint8_t>(std::min(w, 99));
    }
}

int route_nodes(int from_cell, int to_cell, std::vector<int>& out)
{
    out.clear();
    if (!g_apsp_ready) return -1;
    const int a = node_of_cell(from_cell);
    const int b = node_of_cell(to_cell);
    if (a < 0 || b < 0) return -1;
    const int N = g_num_nodes;
    uint16_t hops = g_apsp[static_cast<size_t>(a) * N + b];
    if (hops == UNREACH) return -1;
    int cur = a;
    out.push_back(cur);
    int guard = 0;
    while (cur != b && guard++ < 4 * N) {
        const uint16_t d = g_apsp[static_cast<size_t>(cur) * N + b];
        int nxt = -1;
        for (int k = g_adj_head[cur]; k < g_adj_head[cur + 1]; k++) {
            const int nb = g_adj_list[k];
            if (g_apsp[static_cast<size_t>(nb) * N + b] == d - 1) { nxt = nb; break; }
        }
        if (nxt < 0) return -1;  // should not happen if reachable
        cur = nxt;
        out.push_back(cur);
    }
    return static_cast<int>(out.size()) - 1;
}

int h(int cell, int goal_cell, int field_id, bool& reachable)
{
    reachable = true;
    const int gr = goal_cell / g_cols, gc = goal_cell % g_cols;
    const int r = cell / g_cols, c = cell % g_cols;
    const int manhattan = std::abs(r - gr) + std::abs(c - gc);
    if (field_id < 0 || !g_built)
        return manhattan;
    const int node = g_node_of_cell[cell];
    if (node < 0)
        return manhattan;
    const uint16_t hops = g_fields[field_id][node];
    if (hops == UNREACH)
    {
        reachable = false;
        return INT_MAX / 4;
    }
    // hops*B over-estimates locally; (hops-1)*B is a safer floor. Take the
    // max with manhattan for guidance quality.
    const int oracle = hops > 0 ? (static_cast<int>(hops) - 1) * B : 0;
    return std::max(manhattan, oracle);
}

}  // namespace BlockOracle

// reset the per-call budget counter — called once per planning round
namespace BlockOracle {
void new_round() { g_new_fields_this_call = 0; }
}
