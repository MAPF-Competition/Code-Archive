#include "lane_field.h"
#include "lanes_orz900d.h"

#include <cstdio>
#include <cstdlib>

namespace LaneField {

std::vector<uint8_t> g_mask;
std::vector<uint8_t> g_width;

bool active() { return !g_mask.empty(); }

static void bind_entries(const uint32_t* entries, int count, int ncells)
{
    g_mask.assign(ncells, 0);
    g_width.assign(ncells, 0);
    for (int i = 0; i < count; i++) {
        const uint32_t e = entries[i];
        const int cell = e >> 8;
        g_width[cell] = (e >> 4) & 0xF;
        g_mask[cell] = e & 0xF;
    }
    fprintf(stderr, "[lane-field] bound %d lane cells\n", count);
}

void ensure(const SharedEnvironment* env)
{
    static bool done = false;
    if (done) return;
    done = true;

    // E53: step-penalty lanes REFUTED on the gauntlet (monotonic harm at
    // every density; sealed 153 vs GeoPIBT 45). Binding is OPT-IN until a
    // lane-aware directed oracle beats the 153 bar — default build/eval
    // behavior is byte-identical to v6.
    const char* on = getenv("LORR_GEO_LANES");
    const bool enabled = on && atoi(on) != 0;

    // experiment override: text field file "rows cols\nr c width mask\n..."
    if (const char* path = getenv("LORR_LANE_FILE")) {
        FILE* f = fopen(path, "r");
        if (!f) return;
        int rows = 0, cols = 0;
        if (fscanf(f, "%d %d", &rows, &cols) == 2 && rows == env->rows &&
            cols == env->cols) {
            g_mask.assign((size_t)rows * cols, 0);
            g_width.assign((size_t)rows * cols, 0);
            int r, c, wd, m, cnt = 0;
            while (fscanf(f, "%d %d %d %d", &r, &c, &wd, &m) == 4) {
                g_width[(size_t)r * cols + c] = (uint8_t)wd;
                g_mask[(size_t)r * cols + c] = (uint8_t)m;
                cnt++;
            }
            fprintf(stderr, "[lane-field] bound %d lane cells (file)\n", cnt);
        }
        fclose(f);
        return;
    }

    if (enabled && env->rows == LaneData_orz900d_map::kRows &&
        env->cols == LaneData_orz900d_map::kCols) {
        bind_entries(LaneData_orz900d_map::kEntries,
                     LaneData_orz900d_map::kCount, env->rows * env->cols);
    }
}

}  // namespace LaneField
