#include "guidance.h"
#include "SharedEnv.h"

#include <fstream>
#include <sstream>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <unistd.h>   // readlink
#include <limits.h>   // PATH_MAX

namespace DefaultPlanner{

// ---------------------------------------------------------------------------
// Config path resolution (CWD-independent).
//
// On the eval server the binary is run from an unknown working directory, so a
// bare "configs/foo.txt" relative to CWD may not exist. We try, in order, the
// first candidate that exists and fall back to "" (=> caller treats as
// not-configured => guidance inert => safe default). NO unmodifiable file is
// touched; this is entirely self-contained in my_planner/guidance.cpp.
// ---------------------------------------------------------------------------
static bool file_exists(const std::string& p){
    if (p.empty()) return false;
    std::ifstream f(p);
    return f.good();
}

// Directory of the running executable (via /proc/self/exe). Empty on failure.
static std::string exe_dir(){
    char buf[PATH_MAX];
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return std::string();
    buf[n] = '\0';
    std::string full(buf);
    auto slash = full.find_last_of('/');
    if (slash == std::string::npos) return std::string();
    return full.substr(0, slash);
}

// Resolve a config path. Candidate order:
//   1. $env_var (if set and the file exists) -- for our experiments
//   2. `rel_path` relative to CWD (e.g. "configs/warehouse_theta.txt")
//   3. relative to the executable directory:
//        exedir/../<rel_path>   (binary in build/, configs/ at repo root)
//        exedir/<rel_path>      (configs/ alongside the binary)
// Returns the first existing candidate, or "" if none found.
static std::string resolve_config_path(const std::string& rel_path,
                                       const char* env_var){
    // (1) environment override
    if (env_var != nullptr){
        const char* ev = std::getenv(env_var);
        if (ev != nullptr && file_exists(ev))
            return std::string(ev);
    }
    // (2) CWD-relative
    if (file_exists(rel_path))
        return rel_path;
    // (3) executable-relative
    if (!rel_path.empty()){
        std::string dir = exe_dir();
        if (!dir.empty()){
            std::string c1 = dir + "/../" + rel_path;
            if (file_exists(c1)) return c1;
            std::string c2 = dir + "/" + rel_path;
            if (file_exists(c2)) return c2;
        }
    }
    return std::string();  // nothing found => caller falls back to inert/default
}

// Direction index convention (matches utils.cpp get_d()):
//   0:E (+1)   1:S (+cols)   2:W (-1)   3:N (-cols)
// The opposite of d is (d+2)%4.

// ---------------------------------------------------------------------------
// Process-global StaticGuidance singleton. Empty (W.empty()) until
// install_guidance() is called => guidance_weight() returns 0 => default.
// ---------------------------------------------------------------------------
static StaticGuidance& static_guidance(){
    static StaticGuidance g;   // function-local static: thread-safe init, no SIOF
    return g;
}

void install_guidance(const Theta& theta, const SharedEnvironment* env,
                      const Neighbors& neighbors,
                      const std::vector<int>* rho_hat)
{
    static_guidance().generate(theta, env, neighbors, rho_hat);
    std::cout << "[guidance] installed for map '"
              << (env ? env->map_name : std::string("?"))
              << "' (W "
              << (static_guidance().loaded() ? "active" : "EMPTY => default")
              << ", cells=" << static_guidance().W.size() << ")" << std::endl;
}

int guidance_weight(int loc, int d){
    return static_guidance().weight(loc, d);
}

// ---------------------------------------------------------------------------
// G(theta; map): closed-form materialization of the full per-cell W field.
// O(cells x 4). Reads only static map topology (free orthogonal neighbors) and,
// optionally, a static load estimate rho_hat.
// ---------------------------------------------------------------------------
void StaticGuidance::generate(const Theta& theta, const SharedEnvironment* env,
                              const Neighbors& neighbors,
                              const std::vector<int>* rho_hat)
{
    // theta==0 (and no load field) => W==0 everywhere. Leave W EMPTY so the
    // weight() early-out fires and the planner is byte-for-byte the default.
    if (theta.is_zero() && rho_hat == nullptr){
        W.clear();
        return;
    }

    const size_t n = env->map.size();
    W.assign(n, Int4({0,0,0,0}));

    const int cols = env->cols;

    for (int loc = 0; loc < (int)n; loc++){
        if (env->map[loc] == 1)  // obstacle: leave 0 (never expanded anyway)
            continue;

        // (1) Global directional bias: a flat per-direction additive cost.
        for (int d = 0; d < 4; d++)
            W[loc].d[d] += theta.b_dir[d];

        // (2) Corridor-direction prior. A "corridor" cell has exactly 2 free
        //     orthogonal neighbors. If those two neighbors are COLLINEAR with
        //     loc (both horizontal, or both vertical) the cell sits on a
        //     straight corridor and we bias movement along that axis.
        const std::vector<int>& nb = neighbors[loc];
        if (nb.size() == 2){
            bool has_e = false, has_w = false, has_s = false, has_n = false;
            for (int v : nb){
                int diff = v - loc;
                if      (diff ==  1)    has_e = true;
                else if (diff == -1)    has_w = true;
                else if (diff ==  cols) has_s = true;
                else if (diff == -cols) has_n = true;
            }
            const bool horizontal = has_e && has_w;          // E + W collinear
            const bool vertical   = has_s && has_n;           // S + N collinear
            if (horizontal){
                W[loc].d[0] += theta.c_corr_h_along;  // E
                W[loc].d[2] += theta.c_corr_h_along;  // W
            } else if (vertical){
                W[loc].d[1] += theta.c_corr_v_along;  // S
                W[loc].d[3] += theta.c_corr_v_along;  // N
            } else {
                // L-bend / turn cell: discourage forcing across the bend.
                for (int d = 0; d < 4; d++)
                    W[loc].d[d] += theta.c_corr_across;
            }
        }

        // (3) Congestion penalty (Pigouvian / chemical-potential). STATIC, so
        //     it needs an offline-predicted steady-state load rho_hat per edge.
        if (theta.cong_alpha != 0 && rho_hat != nullptr){
            const int nstar = std::max(1, theta.cong_nstar);
            for (int d = 0; d < 4; d++){
                long rho = (*rho_hat)[(size_t)loc*4 + d];
                double cprime;
                if (theta.cong_kT != 0){
                    cprime = (double)theta.cong_kT * std::log(1.0 + (double)rho / nstar);
                } else {
                    cprime = (double)rho / nstar;
                }
                W[loc].d[d] += (int)std::lround((double)theta.cong_alpha * rho * cprime);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// theta config loader. Format: one `key value` per line; '#' starts a comment.
// Resolution: explicit `path` arg, else $GUIDANCE_THETA, else theta==0.
// ---------------------------------------------------------------------------
Theta StaticGuidance::load_theta(const std::string& path)
{
    Theta th;  // default == 0 == default planner

    // CWD-independent resolution: $GUIDANCE_THETA, then path rel to CWD, then
    // rel to the executable dir. Empty => nothing found => theta == 0 (default).
    std::string resolved = resolve_config_path(path, "GUIDANCE_THETA");
    if (resolved.empty())
        return th;  // nothing configured => theta == 0

    std::ifstream in(resolved);
    if (!in.is_open()){
        std::cout << "[guidance] theta config not readable: " << resolved
                  << " -- using theta=0 (default planner)" << std::endl;
        return th;
    }

    std::string line;
    while (std::getline(in, line)){
        auto h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        std::istringstream ls(line);
        std::string key; int val;
        if (!(ls >> key >> val)) continue;
        if      (key == "b_dir_e")        th.b_dir[0] = val;
        else if (key == "b_dir_s")        th.b_dir[1] = val;
        else if (key == "b_dir_w")        th.b_dir[2] = val;
        else if (key == "b_dir_n")        th.b_dir[3] = val;
        else if (key == "c_corr_h_along") th.c_corr_h_along = val;
        else if (key == "c_corr_v_along") th.c_corr_v_along = val;
        else if (key == "c_corr_across")  th.c_corr_across = val;
        else if (key == "cong_alpha")     th.cong_alpha = val;
        else if (key == "cong_nstar")     th.cong_nstar = val;
        else if (key == "cong_kT")        th.cong_kT = val;
    }

    std::cout << "[guidance] theta loaded from " << resolved
              << " b_dir=[" << th.b_dir[0] << "," << th.b_dir[1] << ","
              << th.b_dir[2] << "," << th.b_dir[3] << "]"
              << " c_corr_h=" << th.c_corr_h_along
              << " c_corr_v=" << th.c_corr_v_along
              << " c_corr_across=" << th.c_corr_across
              << " cong_alpha=" << th.cong_alpha
              << (th.is_zero() ? "  (ZERO => default)" : "") << std::endl;
    return th;
}

// ---------------------------------------------------------------------------
// rho_hat loader. Flat int file, one value per line, length n_cells*4, layout
// rho[loc*4 + d]. Returns empty vector (=> inert congestion term) on any
// failure so the no-regression guarantee is preserved.
// ---------------------------------------------------------------------------
std::vector<int> StaticGuidance::load_rho_hat(size_t n_cells, const std::string& path)
{
    // CWD-independent resolution: $GUIDANCE_RHO, then path rel to CWD, then rel
    // to the executable dir. Empty => nothing found => congestion term inert.
    std::string resolved = resolve_config_path(path, "GUIDANCE_RHO");
    if (resolved.empty())
        return {};  // not configured => congestion term inert

    std::ifstream in(resolved);
    if (!in.is_open()){
        std::cout << "[guidance] rho_hat not readable: " << resolved
                  << " -- congestion term inert" << std::endl;
        return {};
    }

    std::vector<int> rho;
    rho.reserve(n_cells * 4);
    std::string line;
    while (std::getline(in, line)){
        auto h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        std::istringstream ls(line);
        long v;
        if (ls >> v) rho.push_back((int)v);
    }

    if (rho.size() != n_cells * 4){
        std::cout << "[guidance] rho_hat size mismatch (" << rho.size()
                  << " != " << (n_cells * 4) << ") from " << resolved
                  << " -- congestion term inert" << std::endl;
        return {};
    }

    long tot = 0, mx = 0;
    for (int v : rho){ tot += v; if (v > mx) mx = v; }
    std::cout << "[guidance] rho_hat loaded from " << resolved
              << " entries=" << rho.size() << " max=" << mx
              << " total=" << tot << std::endl;
    return rho;
}

}
