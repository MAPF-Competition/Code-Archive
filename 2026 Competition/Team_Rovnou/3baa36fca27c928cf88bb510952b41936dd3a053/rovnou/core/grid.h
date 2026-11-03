#pragma once
// Grid model + movingai-format parser. Pure stdlib.
#include <string>
#include <vector>

#include "types.h"

namespace rovnou {

struct Grid {
    int rows = 0, cols = 0;
    std::vector<char> walk;  // 1 = walkable

    int cells() const { return rows * cols; }
    bool walkable(Cell c) const {
        return c >= 0 && c < cells() && walk[static_cast<size_t>(c)] != 0;
    }
    Cell at(int r, int c) const { return static_cast<Cell>(r * cols + c); }

    // 4-neighbourhood; returns count, fills out[0..3]. Deterministic order
    // E, S, W, N (matches the competition's direction convention).
    int neighbors(Cell c, Cell out[4]) const {
        const int r = c / cols, col = c % cols;
        int n = 0;
        if (col + 1 < cols && walkable(c + 1)) out[n++] = c + 1;
        if (r + 1 < rows && walkable(c + cols)) out[n++] = c + cols;
        if (col > 0 && walkable(c - 1)) out[n++] = c - 1;
        if (r > 0 && walkable(c - cols)) out[n++] = c - cols;
        return n;
    }

    int walkable_count() const {
        int n = 0;
        for (char w : walk) n += (w != 0);
        return n;
    }

    // Parses a movingai .map body: "type ...\nheight H\nwidth W\nmap\n<rows>".
    // '.'/'G'/'S' walkable; '@'/'T'/anything else = wall. Returns false on
    // malformed header.
    static bool parse(const std::string& text, Grid& out) {
        int h = -1, w = -1;
        size_t pos = 0, line_start = 0;
        int header_lines = 0;
        std::vector<std::string> lines;
        while (line_start <= text.size()) {
            pos = text.find('\n', line_start);
            if (pos == std::string::npos) pos = text.size();
            lines.push_back(text.substr(line_start, pos - line_start));
            line_start = pos + 1;
            if (pos >= text.size()) break;
        }
        size_t map_at = 0;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (lines[i].rfind("height", 0) == 0)
                h = std::atoi(lines[i].c_str() + 6);
            else if (lines[i].rfind("width", 0) == 0)
                w = std::atoi(lines[i].c_str() + 5);
            else if (lines[i] == "map") { map_at = i + 1; break; }
            if (++header_lines > 8) break;
        }
        if (h <= 0 || w <= 0 || map_at == 0 ||
            map_at + static_cast<size_t>(h) > lines.size())
            return false;
        out.rows = h; out.cols = w;
        out.walk.assign(static_cast<size_t>(h) * w, 0);
        for (int r = 0; r < h; ++r) {
            const std::string& row = lines[map_at + static_cast<size_t>(r)];
            for (int c = 0; c < w && c < static_cast<int>(row.size()); ++c) {
                const char ch = row[static_cast<size_t>(c)];
                if (ch == '.' || ch == 'G' || ch == 'S')
                    out.walk[static_cast<size_t>(r) * w + c] = 1;
            }
        }
        return true;
    }
};

}  // namespace rovnou
