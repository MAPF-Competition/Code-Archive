#include <Objects/Environment/graph_guidance.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Basic/position.hpp>
//#include <Objects/Environment/graph.hpp>
//#include <Objects/Environment/heuristic_matrix.hpp>

constexpr uint32_t PENALTY_WEIGHT = 200;
constexpr uint32_t OK_WEIGHT = 20;

void GraphGuidance::set(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value) {
    for (int32_t x = x0; x <= x1; x++) {
        for (int32_t y = y0; y <= y1; y++) {
            int32_t pos = x * cols + y + 1;
            ASSERT(0 < pos && pos < graph.size(), "invalid pos");
            ASSERT(dir < 4, "invalid dir");
            ASSERT(action < 4, "invalid action");
            graph[pos][dir][action] = value;
        }
    }
}

void GraphGuidance::add(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value) {
    for (int32_t x = x0; x <= x1; x++) {
        for (int32_t y = y0; y <= y1; y++) {
            int32_t pos = x * cols + y + 1;
            ASSERT(0 < pos && pos < graph.size(), "invalid pos");
            ASSERT(dir < 4, "invalid dir");
            ASSERT(action < 4, "invalid action");
            graph[pos][dir][action] += value;
        }
    }
}

void GraphGuidance::set_default() {
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            uint32_t pos = x * cols + y + 1;
            for (uint32_t dir = 0; dir < 4; dir++) {
                for (uint32_t action = 0; action < 4; action++) {
                    graph[pos][dir][action] = 1;
                }
            }
        }
    }
}

void GraphGuidance::set_grid() {
    for (uint32_t x = 0; x < rows; x++) {
        if (x & 1) {
            set(x, 0, x, cols - 1, 0, 0, PENALTY_WEIGHT);
            set(x, 0, x, cols - 1, 2, 0, OK_WEIGHT);
        } else {
            set(x, 0, x, cols - 1, 2, 0, PENALTY_WEIGHT);
            set(x, 0, x, cols - 1, 0, 0, OK_WEIGHT);
        }
    }
    for (uint32_t y = 0; y < cols; y++) {
        if (y & 1) {
            set(0, y, rows - 1, y, 1, 0, PENALTY_WEIGHT);
            set(0, y, rows - 1, y, 3, 0, OK_WEIGHT);
        } else {
            set(0, y, rows - 1, y, 3, 0, PENALTY_WEIGHT);
            set(0, y, rows - 1, y, 1, 0, OK_WEIGHT);
        }
    }
}

void GraphGuidance::set_warehouse() {
    set_grid();

    uint32_t msk = 0b10100101;
    int bit = 0;
    for (uint32_t y = 0; y < cols; y++) {
        if ((msk >> bit) & 1) {
            set(0, y, rows - 1, y, 1, 0, PENALTY_WEIGHT);
            set(0, y, rows - 1, y, 3, 0, OK_WEIGHT);
        } else {
            set(0, y, rows - 1, y, 3, 0, PENALTY_WEIGHT);
            set(0, y, rows - 1, y, 1, 0, OK_WEIGHT);
        }
        bit = (bit + 1) % 8;
    }

    // [KEK]: повышает вес верхней и нижней плашки, что уменьшает загруженность агентов там
    // реально улучшает
    // 36754 -> 37548
    {
        add(3, 0, 10, cols - 1, 0, 0, 1);
        add(3, 0, 10, cols - 1, 1, 0, 1);
        add(3, 0, 10, cols - 1, 2, 0, 1);
        add(3, 0, 10, cols - 1, 3, 0, 1);

        add(125, 0, 137, cols - 1, 0, 0, 1);
        add(125, 0, 137, cols - 1, 1, 0, 1);
        add(125, 0, 137, cols - 1, 2, 0, 1);
        add(125, 0, 137, cols - 1, 3, 0, 1);
    }
}

// EPIBT_GUIDE=2 for RANDOM/ROOM: soft parity lanes, mirroring the scheme of
// NMS scripts/gen_weight_random.py (per cell: preferred direction weight
// 2-c, opposite 2+c with c=1, everything else 2). Even rows prefer east,
// odd rows west; even columns prefer south, odd columns north. Unlike
// set_grid() (20/200) this keeps the penalty mild (1 vs 3 around base 2).
void GraphGuidance::set_soft_parity_lanes() {
    constexpr uint32_t BASE = 2;
    constexpr uint32_t GOOD = 1;
    constexpr uint32_t BAD = 3;

    for (uint32_t pos = 1; pos < graph.size(); pos++) {
        for (uint32_t dir = 0; dir < 4; dir++) {
            for (uint32_t action = 0; action < 4; action++) {
                graph[pos][dir][action] = BASE;
            }
        }
    }
    for (uint32_t x = 0; x < rows; x++) {
        // dir 0 = east, dir 2 = west
        set(x, 0, x, cols - 1, 0, 0, (x & 1) ? BAD : GOOD);
        set(x, 0, x, cols - 1, 2, 0, (x & 1) ? GOOD : BAD);
    }
    for (uint32_t y = 0; y < cols; y++) {
        // dir 1 = south, dir 3 = north
        set(0, y, rows - 1, y, 1, 0, (y & 1) ? BAD : GOOD);
        set(0, y, rows - 1, y, 3, 0, (y & 1) ? GOOD : BAD);
    }
}

void GraphGuidance::set_sortation() {
    {
        uint32_t msk = 0b1001;
        int bit = 0;
        for (uint32_t x = 0; x < rows; x++) {
            if ((msk >> bit) & 1) {
                set(x, 0, x, cols - 1, 0, 0, PENALTY_WEIGHT);
                set(x, 0, x, cols - 1, 2, 0, OK_WEIGHT);
            } else {
                set(x, 0, x, cols - 1, 2, 0, PENALTY_WEIGHT);
                set(x, 0, x, cols - 1, 0, 0, OK_WEIGHT);
            }
            bit = (bit + 1) % 4;
        }
    }

    {
        uint32_t msk = 0b1100;
        int bit = 0;
        for (uint32_t y = 0; y < cols; y++) {
            if ((msk >> bit) & 1) {
                set(0, y, rows - 1, y, 1, 0, PENALTY_WEIGHT);
                set(0, y, rows - 1, y, 3, 0, OK_WEIGHT);
            } else {
                set(0, y, rows - 1, y, 3, 0, PENALTY_WEIGHT);
                set(0, y, rows - 1, y, 1, 0, OK_WEIGHT);
            }
            bit = (bit + 1) % 4;
        }
    }

    // [KEK]: повышает вес верхней и нижней плашки, что уменьшает загруженность агентов там
    // реально улучшает
    // 35816 -> 38860
    {
        add(0, 0, 8, cols - 1, 0, 0, 1);
        add(0, 0, 8, cols - 1, 1, 0, 1);
        add(0, 0, 8, cols - 1, 2, 0, 1);
        add(0, 0, 8, cols - 1, 3, 0, 1);

        add(130, 0, 139, cols - 1, 0, 0, 1);
        add(130, 0, 139, cols - 1, 1, 0, 1);
        add(130, 0, 139, cols - 1, 2, 0, 1);
        add(130, 0, 139, cols - 1, 3, 0, 1);
    }
}

void GraphGuidance::set_game() {
    set_grid();

    // [KEK]
    // увеличивает вес в узких проходах
    // только чуток ухудшил
    /*for (uint32_t dir = 0; dir < 4; dir++) {
        add(80, 395, 100, 455, dir, 0, PENALTY_WEIGHT);
        add(250, 450, 265, 500, dir, 0, PENALTY_WEIGHT);
        add(226, 385, 240, 427, dir, 0, PENALTY_WEIGHT);
        add(226, 300, 240, 330, dir, 0, PENALTY_WEIGHT);
        add(80, 290, 100, 327, dir, 0, PENALTY_WEIGHT);
        add(130, 195, 150, 243, dir, 0, PENALTY_WEIGHT);
    }*/
}

void GraphGuidance::set_city() {
    set_grid();
}

void GraphGuidance::set_walls() {
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            uint32_t pos = x * cols + y + 1;
            for (uint32_t dir = 0; dir < 4; dir++) {
                for (uint32_t action = 0; action < 4; action++) {
                    if (!Position(x, y, dir).is_valid()) {
                        graph[pos][dir][action] = 0;
                    }
                }
            }
        }
    }
}

void GraphGuidance::read(const std::string &filename) {
    PRINT(Printer() << "GraphGuidance::read(\"" << filename << "\")\n";);
    /*// the problem is we need to decide which direction?
      if (ped-pst==1) {
        // east
        return (*map_weights)[pst*5+0];
      } else if (ped-pst==ins->G.width) {
        // south
        return (*map_weights)[pst*5+1];
      } else if (ped-pst==-1) {
        // west
        return (*map_weights)[pst*5+2];
      } else if (ped-pst==-ins->G.width) {
        // north
        return (*map_weights)[pst*5+3];
      } else if (ped-pst==0) {
        // stay
        return (*map_weights)[pst*5+4]; // means no move is needed.
      }
      else {
        std::cout<<"invalid move: "<<pst<<" "<<ped<<endl;
        exit(-1);
      }*/

    constexpr double MULT = 50;
    nlohmann::json data = nlohmann::json::parse(std::ifstream(filename));
    for (uint32_t x = 0; x < get_map().get_rows(); x++) {
        for (uint32_t y = 0; y < get_map().get_cols(); y++) {
            uint32_t pos = x * get_map().get_cols() + y;

            double mn = 1000;
            graph[pos + 1][0][0] = std::min(mn, static_cast<double>(data[pos * 5 + 0]) * MULT);
            graph[pos + 1][1][0] = std::min(mn, static_cast<double>(data[pos * 5 + 1]) * MULT);
            graph[pos + 1][2][0] = std::min(mn, static_cast<double>(data[pos * 5 + 2]) * MULT);
            graph[pos + 1][3][0] = std::min(mn, static_cast<double>(data[pos * 5 + 3]) * MULT);

            for (uint32_t dir = 0; dir < 4; dir++) {
                graph[pos + 1][dir][1] = std::min(mn, static_cast<double>(data[pos * 5 + 4]) * MULT);
                graph[pos + 1][dir][2] = std::min(mn, static_cast<double>(data[pos * 5 + 4]) * MULT);
                graph[pos + 1][dir][3] = std::min(mn, static_cast<double>(data[pos * 5 + 4]) * MULT);
            }
        }
    }
}

GraphGuidance::GraphGuidance(uint32_t rows, uint32_t cols) : rows(rows), cols(cols), graph(rows * cols + 1) {
}

GraphGuidance::GraphGuidance(SharedEnvironment &env) : rows(env.rows), cols(env.cols), graph(env.rows * env.cols + 1) {
    set_default();

#ifdef ENABLE_GG
    if (get_map_type() == MapType::WAREHOUSE) {
        // 2026 port: the 2024 hand-tuned warehouse masks are keyed to the 2024
        // warehouse_large layout and measurably hurt on the 2026
        // warehouse_long_corridor_large (fulfill s1500: 2024 masks 1433 tasks,
        // uniform 1529, generic grid 1634). Use the generic alternating grid
        // until dedicated masks are derived for the new layout.
        set_grid();
    } else if (get_map_type() == MapType::SORTATION) {
        if (rows == 140 && cols == 500) {
            set_sortation();
        } else {
            set_grid();
        }
    } else if (get_map_type() == MapType::GAME) {
        set_game();
    } else if (get_map_type() == MapType::CITY) {
        set_city();
    } else if ((get_map_type() == MapType::RANDOM || get_map_type() == MapType::ROOM) &&
               get_epibt_guide_mode() == 2) {
        // EPIBT_GUIDE=2 bench arm; the default (mode 1) for these families is
        // the arrow overlay chosen in init_environment, which never reaches
        // this constructor when an overlay is available.
        set_soft_parity_lanes();
    } else {
        // RANDOM / MAZE / ROOM / NONE (2026): uniform weights.
    }
#endif

    set_walls();

    /*{
        std::ofstream output("graph_guidance");
        output << *this;
    }
    _exit(0);*/
}

GraphGuidance::GraphGuidance(const GuidanceMap &gmap)
    : rows(gmap.get_rows()), cols(gmap.get_cols()), graph(gmap.get_rows() * gmap.get_cols() + 1) {

    set_default();

#ifdef ENABLE_GG
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            if (gmap.get(x, y) == '@') {
                continue;
            }
            uint32_t pos = x * cols + y + 1;

            constexpr uint32_t w1 = 2;
            constexpr uint32_t w2 = 4;
            constexpr uint32_t w3 = 6;

            uint32_t dir = 0;
            if (gmap.get(x, y) == '>') {
                dir = 0;
            } else if (gmap.get(x, y) == 'v') {
                dir = 1;
            } else if (gmap.get(x, y) == '<') {
                dir = 2;
            } else if (gmap.get(x, y) == '^') {
                dir = 3;
            } else {
                //FAILED_ASSERT("undefined desired");

                graph[pos][dir][0] = w1;
                graph[pos][dir][1] = w1;
                graph[pos][dir][2] = w1;
                graph[pos][dir][3] = w1;

                dir = (dir + 1) % 4;

                graph[pos][dir][0] = w1;
                graph[pos][dir][1] = w1;
                graph[pos][dir][2] = w1;
                graph[pos][dir][3] = w1;

                dir = (dir + 1) % 4;

                graph[pos][dir][0] = w1;
                graph[pos][dir][1] = w1;
                graph[pos][dir][2] = w1;
                graph[pos][dir][3] = w1;

                dir = (dir + 1) % 4;

                graph[pos][dir][0] = w1;
                graph[pos][dir][1] = w1;
                graph[pos][dir][2] = w1;
                graph[pos][dir][3] = w1;
                continue;
            }

            // 0:east  >
            // 1:south v
            // 2:west  <
            // 3:north ^

            //FW:  0
            //CR:  1
            //CCR: 2
            //W:   3

            // смотрит в нужное направление
            // >
            graph[pos][dir][0] = w1;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // v
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // <
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // ^
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W
        }
    }
#endif

    set_walls();

    /*{
        std::ofstream output("graph_guidance");
        output << *this;
    }
    _exit(0);*/
}

uint32_t GraphGuidance::get(uint32_t pos, uint32_t dir, uint32_t action) const {
    ASSERT(pos < graph.size(), "invalid pos");
    ASSERT(dir < 4, "invalid dir");
    ASSERT(action < 4, "invalid action");
    return graph[pos][dir][action];
}

void GraphGuidance::set(uint32_t pos, uint32_t dir, uint32_t action, uint32_t weight) {
    ASSERT(pos < graph.size(), "invalid pos");
    ASSERT(dir < 4, "invalid dir");
    ASSERT(action < 4, "invalid action");
    graph[pos][dir][action] = weight;
}

std::istream &operator>>(std::istream &input, GraphGuidance &gg) {
    uint32_t rows, cols;
    input >> rows >> cols;
    gg = GraphGuidance(rows, cols);
    for (uint32_t dir = 0; dir < 4; dir++) {
        for (uint32_t action = 0; action < 4; action++) {
            for (uint32_t pos = 1; pos < gg.graph.size(); pos++) {
                input >> gg.graph[pos][dir][action];
            }
        }
    }
    return input;
}

uint32_t GraphGuidance::get_size() const {
    return graph.size();
}

uint32_t GraphGuidance::get_rows() const {
    return rows;
}

uint32_t GraphGuidance::get_cols() const {
    return cols;
}

std::ostream &operator<<(std::ostream &output, const GraphGuidance &gg) {
    output << gg.rows << ' ' << gg.cols << '\n';
    for (uint32_t dir = 0; dir < 4; dir++) {
        for (uint32_t action = 0; action < 4; action++) {
            for (uint32_t pos = 1; pos < gg.graph.size(); pos++) {
                if (pos != 1) {
                    output << ' ';
                }
                output << gg.graph[pos][dir][action];
            }
            output << '\n';
        }
    }
    return output;
}

GraphGuidance &get_gg() {
    static GraphGuidance gg;
    return gg;
}
