#ifndef my_planner_guidance_hpp
#define my_planner_guidance_hpp

// Offline-optimized STATIC, per-cell x direction guidance weight field.
//
// This is a sibling of TrajLNS::flow (see TrajLNS.h / Types.h Int4): the same
// vector<Int4> shape and the same direction indexing via get_d() (utils.cpp).
// The weight W[loc].d[dir] is an ADDITIVE bias on the A* edge cost, injected at
// the seam in my_planner/search.cpp (the temp_op / op_flow term that the
// guide-path A* minimizes). It is generated OFFLINE from a small parameter
// vector theta and is constant for the whole episode.
//
// SUBMISSION NOTE (LoRR 2026): the eval server OVERWRITES all unmodifiable
// files (including default_planner/search.cpp & planner.cpp) with the start-kit
// originals. So this guidance lives entirely in NEW files under my_planner/.
// It is wired as a GLOBAL SINGLETON (install_guidance / guidance_weight below)
// rather than a TrajLNS member, because TrajLNS.h is unmodifiable. The global
// is installed from src/MAPFPlanner.cpp (modifiable) after DefaultPlanner is
// initialized, only for maps that have a matching config.
//
// DEFAULT BEHAVIOUR: when no field is installed, guidance_weight() returns 0,
// so the planner is byte-for-byte the default. Zero weights == default => can
// never regress below baseline. Materializing G(theta) when theta==0 yields W
// with all entries 0 -- weight() still returns each W[loc].d[dir]==0, so the
// cost expression is exactly the original.

#include "Types.h"
#include <string>
#include <vector>

class SharedEnvironment;  // fwd

namespace DefaultPlanner{

typedef std::vector<std::vector<int>> Neighbors;  // matches Types.h alias

// -------------------------------------------------------------------------
// theta: the low-dimensional parameter vector that the closed-form generator
// G(theta; map) expands into the full per-cell W field.
// theta == 0 (the default-constructed value below) => W == 0 => default.
// -------------------------------------------------------------------------
struct Theta{
    // (1) Global directional bias b_dir[4], indexed by direction d
    //     (0:E, 1:S, 2:W, 3:N, matching utils.cpp get_d()).
    int b_dir[4] = {0,0,0,0};

    // (2) Corridor-direction prior: corridor cells (exactly 2 free orthogonal
    //     neighbors) get a bias ALONG the corridor axis, split by orientation.
    int c_corr_h_along = 0;  // horizontal corridor, E/W moves
    int c_corr_v_along = 0;  // vertical   corridor, N/S moves
    int c_corr_across  = 0;  // discourage moving across a corridor axis

    // (3) Congestion-penalty coefficients (Pigouvian / chemical-potential).
    int   cong_alpha  = 0;   // strength scale (0 => term off)
    int   cong_nstar  = 1;   // capacity scale n*  (>=1)
    int   cong_kT     = 0;   // entropy-form temperature (0 => affine form)

    bool is_zero() const {
        return b_dir[0]==0 && b_dir[1]==0 && b_dir[2]==0 && b_dir[3]==0
            && c_corr_h_along==0 && c_corr_v_along==0 && c_corr_across==0
            && cong_alpha==0;
    }
};

struct StaticGuidance{
    // Parallel to TrajLNS::flow: one Int4 (4 directions) per cell. Empty == inert.
    std::vector<Int4> W;

    bool loaded() const { return !W.empty(); }

    // Additive static cost bias for the outgoing edge (loc -> neighbor) whose
    // direction index is d (0:E,1:S,2:W,3:N). Returns 0 when not loaded.
    inline int weight(int loc, int d) const {
        if (W.empty()) return 0;                 // DEFAULT: inert
        return W[loc].d[d];
    }

    // Materialize the full W field from the closed-form generator G(theta; map).
    void generate(const Theta& theta, const SharedEnvironment* env,
                  const Neighbors& neighbors,
                  const std::vector<int>* rho_hat = nullptr);

    // Read theta from a config file (key value lines). Empty path => $GUIDANCE_THETA
    // => theta==0.
    static Theta load_theta(const std::string& path = "");

    // Load a static per-cell x direction realized-load estimate rho_hat. Flat
    // int file, length == n_cells*4, layout rho[loc*4 + d]. Empty vector on any
    // failure => congestion term inert.
    static std::vector<int> load_rho_hat(size_t n_cells, const std::string& path = "");
};

// =========================================================================
// GLOBAL SINGLETON ACCESSORS (the submission-compliant wiring).
// =========================================================================
//
// install_guidance(): build the W field from theta + map topology (+ optional
// rho_hat) and store it in the process-global StaticGuidance singleton. Called
// once from src/MAPFPlanner.cpp::initialize() AFTER DefaultPlanner::initialize
// (so global_neighbors is populated), only for maps with a matching config.
void install_guidance(const Theta& theta, const SharedEnvironment* env,
                      const Neighbors& neighbors,
                      const std::vector<int>* rho_hat = nullptr);

// guidance_weight(): the accessor my_planner/search.cpp calls inside astar().
// Returns 0 when no field has been installed => byte-for-byte default planner.
int guidance_weight(int loc, int d);

}
#endif
