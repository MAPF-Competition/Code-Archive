#pragma once
#include "SharedEnv.h"
#include "ActionModel.h"
#include <cstdint>
#include <vector>

namespace iron {

bool handles(SharedEnvironment* env);

void plan_initialize(int time_limit_ms, SharedEnvironment* env);
void plan(int time_limit_ms, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps);

namespace oracle {

extern const int INF;

void build_once(int time_limit_ms, SharedEnvironment* env);

bool ready();
int  num_landmarks();
int  num_states();
int  free_cells();

int  component(int cell);
int  free_index(int cell);
int  state_of(int cell, int ori);

const uint16_t* landmark_row(int state);
const uint16_t* landmark_row_t(int state);
bool bialt();

int dist_oriented(int u_state, int v_state);

int dist_to_cell(int u_state, int v_cell);

long long chain_eta(int agent_cell, int agent_ori, int task_id, SharedEnvironment* env);

inline int alt_lb_row(const uint16_t* srow, const uint16_t* grow, int K) {
    int best = 0;
    for (int k = 0; k < K; ++k) {
        int du = srow[k], dv = grow[k];
        if (du == 65535 || dv == 65535) continue;
        int lb = dv - du;
        if (lb > best) best = lb;
    }
    return best;
}

inline int alt_lb2(const uint16_t* sf, const uint16_t* gf,
                   const uint16_t* st, const uint16_t* gt, int K) {
    int best = 0;
    for (int k = 0; k < K; ++k) {
        if (sf[k] != 65535 && gf[k] != 65535) { int lb = (int)gf[k] - (int)sf[k]; if (lb > best) best = lb; }
        if (st[k] != 65535 && gt[k] != 65535) { int lb = (int)st[k] - (int)gt[k]; if (lb > best) best = lb; }
    }
    return best;
}

}

}
