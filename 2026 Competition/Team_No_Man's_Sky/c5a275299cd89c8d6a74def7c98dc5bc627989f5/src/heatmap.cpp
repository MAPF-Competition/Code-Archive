#include "heatmap.hpp"

#include "Grid.h"
#include "nlohmann/json.hpp"

#include <planner/traffic_flow/guide_path_log.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace straple {

namespace {

using ojson = nlohmann::ordered_json;

// orientation: 0=east, 1=south, 2=west, 3=north (как scripts/analyze_run.py).
constexpr int DIR_DROW[4] = {0, 1, 0, -1};
constexpr int DIR_DCOL[4] = {1, 0, -1, 0};

// Один chunk строки actualPaths: стартовый тик + последовательность (action,dur).
// Формат строки (Simulator::actual_path_to_json):
//   "[(step,row,col,ori,cnt):(A d,A d,...)][(step,...):(A d,...)]..."
// Позиции из заголовка НЕ используются (позиция реконструируется из start[] +
// действий), берём только step — ровно как parse_agent_path в analyze_run.
struct Chunk {
    int start_tick = 0;
    std::vector<std::pair<char, int>> segments;
};

// Парсит "[(...):(...)][(...):(...)]" в вектор chunk'ов. Эквивалент
// CHUNK_RE=\[\(([^)]+)\):\(([^)]*)\)\] + ACTION_RE=([FRCWT])\s+(\d+).
[[nodiscard]] std::vector<Chunk> parse_chunks(const std::string &s) {
    std::vector<Chunk> chunks;
    size_t i = 0;
    while (i < s.size()) {
        const size_t open = s.find("[(", i);
        if (open == std::string::npos) {
            break;
        }
        const size_t mid = s.find("):(", open);
        if (mid == std::string::npos) {
            break;
        }
        const size_t close = s.find(")]", mid);
        if (close == std::string::npos) {
            break;
        }
        Chunk chunk;
        // Заголовок: первое число до первой запятой = start_tick.
        const size_t header_start = open + 2;        // после "[("
        size_t p = header_start;
        int start_tick = 0;
        bool has_digit = false;
        bool neg = false;
        if (p < mid && s[p] == '-') {
            neg = true;
            p++;
        }
        while (p < mid && s[p] >= '0' && s[p] <= '9') {
            start_tick = start_tick * 10 + (s[p] - '0');
            p++;
            has_digit = true;
        }
        chunk.start_tick = (has_digit && !neg) ? start_tick : 0;

        // Сегменты: "A d, A d, ..." между "):(" и ")]".
        size_t q = mid + 3;                          // после "):("
        while (q < close) {
            while (q < close && (s[q] == ' ' || s[q] == ',')) {
                q++;
            }
            if (q >= close) {
                break;
            }
            const char action = s[q];
            q++;
            while (q < close && s[q] == ' ') {
                q++;
            }
            int duration = 0;
            bool dur_digit = false;
            while (q < close && s[q] >= '0' && s[q] <= '9') {
                duration = duration * 10 + (s[q] - '0');
                q++;
                dur_digit = true;
            }
            if (!dur_digit) {
                duration = 1;
            }
            chunk.segments.emplace_back(action, duration);
            while (q < close && s[q] != ',') {
                q++;
            }
        }
        chunks.push_back(std::move(chunk));
        i = close + 2;
    }
    return chunks;
}

[[nodiscard]] int parse_start_orient(const ojson &entry) {
    if (!entry.is_array() || entry.size() < 3) {
        return 0;
    }
    const auto &o = entry[2];
    if (o.is_string()) {
        const std::string str = o.get<std::string>();
        if (!str.empty()) {
            switch (str[0]) {
                case 'E': case 'e': return 0;
                case 'S': case 's': return 1;
                case 'W': case 'w': return 2;
                case 'N': case 'n': return 3;
                default: return 0;
            }
        }
        return 0;
    }
    if (o.is_number_integer()) {
        int v = o.get<int>() % 4;
        if (v < 0) {
            v += 4;
        }
        return v;
    }
    return 0;
}

// 2D-сетка счётчиков в строковой (row-major) форме для удобства nlohmann.
using Grid2D = std::vector<std::vector<long long>>;

[[nodiscard]] Grid2D make_grid(int rows, int cols) {
    return Grid2D(static_cast<size_t>(rows),
                  std::vector<long long>(static_cast<size_t>(cols), 0));
}

// Реконструкция одного агента — точный порт accumulate_traffic_heatmaps:
// один проход по chunks, persistent counter/current через границы chunk'ов.
void accumulate_agent(const std::vector<Chunk> &chunks,
                      int start_row, int start_col, int start_orient,
                      int max_counter, int makespan,
                      Grid2D &visit, Grid2D &wait,
                      Grid2D &forward, Grid2D &rotate) {
    const int rows = static_cast<int>(visit.size());
    const int cols = rows > 0 ? static_cast<int>(visit[0].size()) : 0;

    auto inc = [&](Grid2D &g, int r, int c) {
        if (r >= 0 && r < rows && c >= 0 && c < cols) {
            g[static_cast<size_t>(r)][static_cast<size_t>(c)]++;
        }
    };

    int row = start_row;
    int col = start_col;
    int orient = start_orient;
    int counter = 0;
    char current = 'N';                              // 'N' == NA (нет in-progress)

    for (const Chunk &chunk: chunks) {
        int t = chunk.start_tick;
        bool stop = false;
        for (const auto &seg: chunk.segments) {
            const char action = seg.first;
            const int dur = seg.second;
            for (int k = 0; k < dur; k++) {
                if (t >= makespan) {
                    stop = true;
                    break;
                }
                // visit: каждый тик — визит текущей клетки.
                inc(visit, row, col);

                char executed = action;
                if (counter > 0 && current != 'N') {
                    if (action == 'W') {
                        inc(wait, row, col);
                        t++;
                        continue;
                    }
                    executed = current;
                }

                if (executed == 'F') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        inc(forward, row, col);       // отметка в исходной клетке
                        row += DIR_DROW[orient];
                        col += DIR_DCOL[orient];
                        current = 'N';
                    } else {
                        current = 'F';
                    }
                } else if (executed == 'R') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        inc(rotate, row, col);
                        orient = (orient + 1) % 4;
                        current = 'N';
                    } else {
                        current = 'R';
                    }
                } else if (executed == 'C') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        inc(rotate, row, col);
                        orient = (orient + 3) % 4;     // counter-clockwise
                        current = 'N';
                    } else {
                        current = 'C';
                    }
                } else {                              // W (counter==0), T, прочее
                    inc(wait, row, col);
                    current = 'N';
                }
                t++;
            }
            if (stop) {
                break;
            }
        }
        if (stop) {
            break;
        }
    }
}

[[nodiscard]] ojson grid_to_json(const Grid2D &g) {
    ojson arr = ojson::array();
    for (const auto &row: g) {
        arr.push_back(row);
    }
    return arr;
}

} // namespace

void append_heatmap(const std::string &out_json_path, const Grid &grid) {
    try {
        const auto t_start = std::chrono::steady_clock::now();
        const int rows = grid.rows;
        const int cols = grid.cols;
        if (rows <= 0 || cols <= 0) {
            return;
        }

        ojson js;
        {
            std::ifstream in(out_json_path);
            if (!in.is_open()) {
                return;
            }
            in >> js;
        }
        if (!js.contains("actualPaths") || !js["actualPaths"].is_array()) {
            return;                                   // outputScreen>2 — путей нет.
        }
        int makespan = 0;
        if (js.contains("makespan")) {
            makespan = js["makespan"].get<int>();
        }
        if (makespan <= 0) {
            return;
        }
        int max_counter = 10;
        if (js.contains("agentMaxCounter") && js["agentMaxCounter"].is_number_integer()) {
            const int mc = js["agentMaxCounter"].get<int>();
            if (mc > 0) {
                max_counter = mc;
            }
        }

        const auto &apaths = js["actualPaths"];
        const int n = static_cast<int>(apaths.size());
        const bool has_start = js.contains("start") && js["start"].is_array()
                && static_cast<int>(js["start"].size()) == n;

        Grid2D visit = make_grid(rows, cols);
        Grid2D wait = make_grid(rows, cols);
        Grid2D forward = make_grid(rows, cols);
        Grid2D rotate = make_grid(rows, cols);

        for (int a = 0; a < n; a++) {
            if (!apaths[a].is_string()) {
                continue;
            }
            int start_row = 0, start_col = 0, start_orient = 0;
            if (has_start && js["start"][a].is_array() && js["start"][a].size() >= 3) {
                const auto &st = js["start"][a];
                start_row = st[0].get<int>();
                start_col = st[1].get<int>();
                start_orient = parse_start_orient(st);
            }
            const std::vector<Chunk> chunks = parse_chunks(apaths[a].get<std::string>());
            accumulate_agent(chunks, start_row, start_col, start_orient,
                             max_counter, makespan, visit, wait, forward, rotate);
        }

        // Стены из Grid: map[row*cols+col] == 1 → стена.
        Grid2D walls = make_grid(rows, cols);
        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < cols; c++) {
                const int id = r * cols + c;
                if (id >= 0 && id < static_cast<int>(grid.map.size()) && grid.map[id] == 1) {
                    walls[static_cast<size_t>(r)][static_cast<size_t>(c)] = 1;
                }
            }
        }

        ojson hm;
        hm["rows"] = rows;
        hm["cols"] = cols;
        hm["agents"] = n;
        hm["makespan"] = makespan;
        hm["max_counter"] = max_counter;
        hm["names"] = ojson::array({"visit", "wait", "forward", "rotate"});
        hm["walls"] = grid_to_json(walls);
        hm["visit"] = grid_to_json(visit);
        hm["wait"] = grid_to_json(wait);
        hm["forward"] = grid_to_json(forward);
        hm["rotate"] = grid_to_json(rotate);
        js["heatmap"] = std::move(hm);

        {
            std::ofstream out(out_json_path);
            if (out.is_open()) {
                out << js.dump();
            }
        }

        const auto t_end = std::chrono::steady_clock::now();
        const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                t_end - t_start).count();
        std::fprintf(stderr,
                "[heatmap] n=%d makespan=%d grid=%dx%d written in %ld ms\n",
                n, makespan, rows, cols, ms);
    } catch (...) {
        // Диагностика не должна валить прогон.
    }
}

// Потиковый сбор wait-событий одного агента (зеркалит accumulate_agent, но
// вместо статической сетки пишет cell=row*cols+col в wait_events[tick] на каждом
// тике, где агент ждёт: W при counter==0, W во время in-progress примитива, T).
static void collect_agent_wait_ticks(const std::vector<Chunk> &chunks,
                                     int start_row, int start_col, int start_orient,
                                     int max_counter, int makespan, int rows, int cols,
                                     std::vector<std::vector<int>> &wait_events) {
    int row = start_row;
    int col = start_col;
    int orient = start_orient;
    int counter = 0;
    char current = 'N';

    auto mark_wait = [&](int t) {
        if (t >= 0 && t < makespan && row >= 0 && row < rows && col >= 0 && col < cols) {
            wait_events[static_cast<size_t>(t)].push_back(row * cols + col);
        }
    };

    for (const Chunk &chunk: chunks) {
        int t = chunk.start_tick;
        bool stop = false;
        for (const auto &seg: chunk.segments) {
            const char action = seg.first;
            const int dur = seg.second;
            for (int k = 0; k < dur; k++) {
                if (t >= makespan) {
                    stop = true;
                    break;
                }
                char executed = action;
                if (counter > 0 && current != 'N') {
                    if (action == 'W') {
                        mark_wait(t);
                        t++;
                        continue;
                    }
                    executed = current;
                }
                if (executed == 'F') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        row += DIR_DROW[orient];
                        col += DIR_DCOL[orient];
                        current = 'N';
                    } else {
                        current = 'F';
                    }
                } else if (executed == 'R') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        orient = (orient + 1) % 4;
                        current = 'N';
                    } else {
                        current = 'R';
                    }
                } else if (executed == 'C') {
                    counter++;
                    if (counter >= max_counter) {
                        counter = 0;
                        orient = (orient + 3) % 4;
                        current = 'N';
                    } else {
                        current = 'C';
                    }
                } else {
                    mark_wait(t);
                    current = 'N';
                }
                t++;
            }
            if (stop) {
                break;
            }
        }
        if (stop) {
            break;
        }
    }
}

void append_movement_heatmap(const std::string &out_json_path, const Grid &grid) {
    try {
        const auto t_start = std::chrono::steady_clock::now();
        const int rows = grid.rows;
        const int cols = grid.cols;
        if (rows <= 0 || cols <= 0) {
            return;
        }

        ojson js;
        {
            std::ifstream in(out_json_path);
            if (!in.is_open()) {
                return;
            }
            in >> js;
        }
        if (!js.contains("actualPaths") || !js["actualPaths"].is_array()) {
            return;
        }
        int makespan = 0;
        if (js.contains("makespan")) {
            makespan = js["makespan"].get<int>();
        }
        if (makespan <= 0) {
            return;
        }
        int max_counter = 10;
        if (js.contains("agentMaxCounter") && js["agentMaxCounter"].is_number_integer()) {
            const int mc = js["agentMaxCounter"].get<int>();
            if (mc > 0) {
                max_counter = mc;
            }
        }

        int every = 1;
        if (const char *e = std::getenv("LORR_EPIBTX_STUCK_DUMP_EVERY")) {
            const int v = std::atoi(e);
            if (v > 0) {
                every = v;
            }
        }
        float decay = 0.9f;
        if (const char *d = std::getenv("LORR_EPIBTX_STUCK_DUMP_DECAY")) {
            const double v = std::atof(d);
            if (v > 0.0) {
                decay = static_cast<float>(v);
            }
        }

        const auto &apaths = js["actualPaths"];
        const int n = static_cast<int>(apaths.size());
        const bool has_start = js.contains("start") && js["start"].is_array()
                && static_cast<int>(js["start"].size()) == n;

        std::vector<std::vector<int>> wait_events(static_cast<size_t>(makespan));
        for (int a = 0; a < n; a++) {
            if (!apaths[a].is_string()) {
                continue;
            }
            int start_row = 0, start_col = 0, start_orient = 0;
            if (has_start && js["start"][a].is_array() && js["start"][a].size() >= 3) {
                const auto &st = js["start"][a];
                start_row = st[0].get<int>();
                start_col = st[1].get<int>();
                start_orient = parse_start_orient(st);
            }
            const std::vector<Chunk> chunks = parse_chunks(apaths[a].get<std::string>());
            collect_agent_wait_ticks(chunks, start_row, start_col, start_orient,
                                     max_counter, makespan, rows, cols, wait_events);
        }

        std::vector<float> field(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0.0f);
        ojson frames = ojson::array();
        float max_value = 0.0f;
        for (int t = 0; t < makespan; t++) {
            if (decay < 1.0f) {
                for (float &v: field) {
                    v *= decay;
                }
            }
            for (const int cell: wait_events[static_cast<size_t>(t)]) {
                if (cell >= 0 && cell < static_cast<int>(field.size())) {
                    field[static_cast<size_t>(cell)] += 1.0f;
                    if (field[static_cast<size_t>(cell)] > max_value) {
                        max_value = field[static_cast<size_t>(cell)];
                    }
                }
            }
            if (t % every != 0) {
                continue;
            }
            ojson cells = ojson::array();
            for (int c = 0; c < static_cast<int>(field.size()); c++) {
                if (field[static_cast<size_t>(c)] > 0.01f) {
                    cells.push_back(ojson::array({c, field[static_cast<size_t>(c)]}));
                }
            }
            if (!cells.empty()) {
                ojson frame;
                frame["tick"] = t;
                frame["cells"] = std::move(cells);
                frames.push_back(std::move(frame));
            }
        }

        const size_t frame_count = frames.size();
        if (frame_count == 0) {
            return;
        }
        ojson movement;
        movement["rows"] = rows;
        movement["cols"] = cols;
        movement["max"] = max_value;
        movement["frames"] = std::move(frames);
        js["movementHeatmap"] = std::move(movement);

        {
            std::ofstream out(out_json_path);
            if (out.is_open()) {
                out << js.dump();
            }
        }

        const auto t_end = std::chrono::steady_clock::now();
        const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                t_end - t_start).count();
        std::fprintf(stderr,
                "[movement_heatmap] wrote %zu frames (rows=%d cols=%d max=%.1f) in %ld ms\n",
                frame_count, rows, cols, max_value, ms);
    } catch (...) {
        // Диагностика не должна валить прогон.
    }
}

#ifdef LORR_STATS
void append_guide_paths(const std::string &out_json_path, const Grid &grid) {
    try {
        const int rows = grid.rows;
        const int cols = grid.cols;
        if (rows <= 0 || cols <= 0) {
            return;
        }
        const GuidePathLog &log = get_guide_path_log();
        if (log.empty()) {
            return;
        }

        ojson js;
        {
            std::ifstream in(out_json_path);
            if (!in.is_open()) {
                return;
            }
            in >> js;
        }

        int agents = 0;
        double field_max = 0.0;
        ojson frames = ojson::array();
        ojson field_frames = ojson::array();
        bool any_field = false;
        for (const GuidePathLog::Frame &frame : log.frames()) {
            if (static_cast<int>(frame.paths.size()) > agents) {
                agents = static_cast<int>(frame.paths.size());
            }
            ojson paths = ojson::array();
            for (const std::vector<uint32_t> &path : frame.paths) {
                ojson cells = ojson::array();
                for (const uint32_t cell : path) {
                    if (cell == 0u) {
                        continue;  // sentinel off-grid
                    }
                    // 1-based pos → 0-based row-major cell0 (= row*cols+col),
                    // как movementHeatmap → viewer: row=cell0/cols, col=cell0%cols.
                    cells.push_back(static_cast<int>(cell) - 1);
                }
                paths.push_back(std::move(cells));
            }
            ojson tgts = ojson::array();
            for (const uint32_t t : frame.targets) {
                tgts.push_back(t == 0u ? -1 : static_cast<int>(t) - 1);  // 0-based cell0 / -1
            }
            ojson frame_obj;
            frame_obj["tick"] = frame.tick;
            frame_obj["paths"] = std::move(paths);
            frame_obj["targets"] = std::move(tgts);
            frames.push_back(std::move(frame_obj));

            // Весь traffic flow (поле присутствия) на этом тике — формат
            // movementHeatmap: cells:[[cell0, value], ...], cell0 0-based row-major.
            if (!frame.field.empty()) {
                any_field = true;
                ojson field_cells = ojson::array();
                for (const std::pair<uint32_t, float> &cv : frame.field) {
                    if (cv.first == 0u) {
                        continue;
                    }
                    if (cv.second > field_max) {
                        field_max = cv.second;
                    }
                    ojson pair = ojson::array();
                    pair.push_back(static_cast<int>(cv.first) - 1);
                    pair.push_back(cv.second);
                    field_cells.push_back(std::move(pair));
                }
                ojson field_obj;
                field_obj["tick"] = frame.tick;
                field_obj["cells"] = std::move(field_cells);
                field_frames.push_back(std::move(field_obj));
            }
        }

        ojson guide;
        guide["rows"] = rows;
        guide["cols"] = cols;
        guide["agents"] = agents;
        guide["frames"] = std::move(frames);
        js["guidePaths"] = std::move(guide);

        if (any_field) {
            ojson field;
            field["rows"] = rows;
            field["cols"] = cols;
            field["max"] = field_max > 0.0 ? field_max : 1.0;
            field["frames"] = std::move(field_frames);
            js["trafficFlow"] = std::move(field);
        }

        {
            std::ofstream out(out_json_path);
            if (out.is_open()) {
                out << js.dump();
            }
        }
        std::fprintf(stderr,
                "[guide_paths] wrote %zu frames (rows=%d cols=%d agents=%d field=%s)\n",
                log.frames().size(), rows, cols, agents, any_field ? "yes" : "no");
    } catch (...) {
        // Диагностика не должна валить прогон.
    }
}
#endif // LORR_STATS

} // namespace straple
