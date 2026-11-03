#include <Objects/Environment/guidance_map.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Environment/guidance_map_overlays_2026.hpp>
#include <Objects/Environment/guidance_map_random_data.hpp>

#include <sstream>

void GuidanceMap::load_embedded(const char *data, const Map &map) {
    // 2026 port: no relative-path file reads at evaluation time; overlays are
    // embedded as string literals. An overlay is only meaningful for the map
    // it was generated from; when the '@' layout disagrees with the running
    // map (e.g. an unseen evaluation instance with the same dimensions), drop
    // back to a uniform (arrow-free) map.
    GuidanceMap loaded;
    std::istringstream input(data);
    input >> loaded;
    if (loaded.get_rows() != map.get_rows() || loaded.get_cols() != map.get_cols()) {
        return;
    }
    for (uint32_t x = 0; x < map.get_rows(); x++) {
        for (uint32_t y = 0; y < map.get_cols(); y++) {
            bool overlay_blocked = loaded.desired[x][y] == '@';
            bool map_blocked = !map.is_free(x * map.get_cols() + y + 1);
            if (overlay_blocked != map_blocked) {
                return;
            }
        }
    }
    desired = std::move(loaded.desired);
}

void GuidanceMap::set_random(const Map &map) {
    if (map.get_rows() == 32 && map.get_cols() == 32) {
        // hand-drawn 2024 overlay for random-32-32-20 (NMS winning entry)
        load_embedded(GUIDANCE_MAP_RANDOM_32_32_20, map);
    } else if (map.get_rows() == 64 && map.get_cols() == 64) {
        // regenerated for the 2026 random-64-64-10 (scripts/gen_epibt_guidance.py)
        load_embedded(GUIDANCE_MAP_RANDOM_64_64_10, map);
    }
}

void GuidanceMap::set_room(const Map &map) {
    if (map.get_rows() == 64 && map.get_cols() == 64) {
        // regenerated for the 2026 room-64-64-16 (scripts/gen_epibt_guidance.py)
        load_embedded(GUIDANCE_MAP_ROOM_64_64_16, map);
    }
}

void GuidanceMap::set_city(const Map &map) {
}

void GuidanceMap::set_game(const Map &map) {
}

void GuidanceMap::set_warehouse(const Map &map) {
    //std::ifstream input("Solution/Data/guidance_map_warehouse.txt");
    //input >> *this;
    //return;

    // корзинки
    {
        for (uint32_t y = 4; y < 493; y += 7) {
            overlay({
                            ">vv<",
                            "^vv^",
                            "^vv^",
                    },
                    0, y);
        }

        for (uint32_t x = 9; x < 135; x += 7) {
            overlay(
                    {
                            ">>>",
                            "^<<",
                            "v<<",
                            ">>>",
                    },
                    x, 0);
        }
        overlay(
                {
                        ">>>",
                        "^<<",
                        "v<<",
                        ">>>",
                },
                132, 0);

        overlay(
                {
                        "<<<",
                        ">>^",
                        ">>v",
                        "<<<",
                },
                4, 497);
        for (uint32_t x = 8; x < 130; x += 7) {
            overlay(
                    {
                            "<<<",
                            ">>^",
                            ">>v",
                            "<<<",
                    },
                    x, 497);
        }

        for (uint32_t y = 9; y < 493; y += 7) {
            overlay(
                    {
                            "v^^v",
                            "v^^v",
                            ">^^<",
                    },
                    137, y);
        }
    }

    for (uint32_t x = 7; x <= 130; x += 6) {
        overlay(std::vector(1, std::string(483, '>')), x, 8);
    }
    for (uint32_t x = 10; x <= 130; x += 6) {
        overlay(std::vector(1, std::string(483, '<')), x, 8);
    }

    for (uint32_t y = 11; y <= 487; y += 8) {
        for (uint32_t x = 8; x <= 128; x += 3) {
            overlay({"v", "v"}, x, y);
        }
    }
    for (uint32_t y = 15; y <= 487; y += 8) {
        for (uint32_t x = 8; x <= 128; x += 3) {
            overlay({"^", "^"}, x, y);
        }
    }

    for (uint32_t x = 3; x < 7; x += 2) {
        overlay(std::vector(1, std::string(483, '>')), x, 8);
    }
    for (uint32_t x = 4; x < 7; x += 2) {
        overlay(std::vector(1, std::string(483, '<')), x, 8);
    }

    for (uint32_t x = 131; x < 137; x += 2) {
        overlay(std::vector(1, std::string(483, '>')), x, 8);
    }
    for (uint32_t x = 132; x < 137; x += 2) {
        overlay(std::vector(1, std::string(483, '<')), x, 8);
    }

    for (uint32_t y = 3; y <= 7; y += 2) {
        overlay(std::vector(132, std::string("v")), 4, y);
    }
    for (uint32_t y = 4; y <= 7; y += 2) {
        overlay(std::vector(132, std::string("^")), 4, y);
    }

    for (uint32_t y = 491; y <= 496; y += 2) {
        overlay(std::vector(132, std::string("v")), 4, y);
    }
    for (uint32_t y = 492; y <= 496; y += 2) {
        overlay(std::vector(132, std::string("^")), 4, y);
    }

    overlay(std::vector(1, std::string(483, '<')), 5, 8);
    overlay(std::vector(1, std::string(483, '>')), 4, 8);
    overlay(std::vector(1, std::string(483, '<')), 3, 8);

    overlay(std::vector(1, std::string(483, '>')), 132, 8);
    overlay(std::vector(1, std::string(483, '<')), 133, 8);
    overlay(std::vector(1, std::string(483, '>')), 134, 8);
    overlay(std::vector(1, std::string(483, '<')), 135, 8);
    overlay(std::vector(1, std::string(483, '>')), 136, 8);

    for (uint32_t y = 11; y < 490; y += 8) {
        overlay(std::vector(4, std::string("v")), 4, y);
    }

    for (uint32_t y = 15; y < 490; y += 8) {
        overlay(std::vector(4, std::string("^")), 4, y);
    }

    for (uint32_t y = 11; y < 490; y += 8) {
        overlay(std::vector(7, std::string("v")), 129, y);
    }

    for (uint32_t y = 15; y < 490; y += 8) {
        overlay(std::vector(7, std::string("^")), 129, y);
    }

    // маленькие края
    {
        overlay(std::vector(1, std::string("^v>^")), 3, 4);
        overlay({">>>",
                 "^<<"},
                4, 0);


        overlay({">v",
                 "^v",
                 "^v"},
                0, 494);

        overlay({">>>^v"}, 3, 491);

        overlay({">>v", "<<<"}, 134, 497);

        overlay({"<<<^v"}, 136, 491);

        overlay({"^v", "^v", "^<"}, 137, 4);
        overlay({"^v<<"}, 136, 4);
    }
}

void GuidanceMap::set_sortation(const Map &map) {
}

void GuidanceMap::overlay(const std::vector<std::string> &image, uint32_t x, uint32_t y) {
    for (uint32_t dx = 0; dx < image.size(); dx++) {
        for (uint32_t dy = 0; dy < image[dx].size(); dy++) {
            ASSERT(x + dx < desired.size(), "invalid x");
            ASSERT(y + dy < desired[x + dx].size(), "invalid y");
            //ASSERT(desired[x + dx][y + dy] == '.', "already set");
            desired[x + dx][y + dy] = image[dx][dy];
        }
    }
}


GuidanceMap::GuidanceMap(MapType type, const Map &map)
        : desired(map.get_rows(), std::string(map.get_cols(), '.')) {

    if (type == MapType::RANDOM) {
        set_random(map);
    } else if (type == MapType::ROOM) {
        set_room(map);
    } else if (type == MapType::CITY) {
        set_city(map);
    } else if (type == MapType::GAME) {
        set_game(map);
    } else if (type == MapType::WAREHOUSE) {
        // 2026 port: the hardcoded warehouse overlay is keyed to the 2024
        // warehouse_large layout; the warehouse guidance actually used comes
        // from GraphGuidance::set_warehouse. Leave the ASCII map uniform.
    } else if (type == MapType::SORTATION) {
        set_sortation(map);
    } else {
        // 2026 port (MAZE/NONE): uniform, no guidance overlay.
    }

    for (uint32_t x = 0; x < map.get_rows(); x++) {
        for (uint32_t y = 0; y < map.get_cols(); y++) {
            if (!map.is_free(x * map.get_cols() + y + 1)) {
                ASSERT(desired[x][y] == '.' || desired[x][y] == '@', "failed to set @");
                desired[x][y] = '@';
            }
        }
    }

    /*{
        std::ofstream output("Solution/Data/guidance_map_warehouse.txt");
        output << *this;
    }*/
    //std::exit(0);
}

uint32_t GuidanceMap::get_rows() const {
    return desired.size();
}

uint32_t GuidanceMap::get_cols() const {
    ASSERT(!desired.empty(), "empty");
    return desired.back().size();
}

char GuidanceMap::get(uint32_t x, uint32_t y) const {
    ASSERT(x < desired.size(), "invalid x");
    ASSERT(y < desired[x].size(), "invalid y");
    return desired[x][y];
}

bool GuidanceMap::has_arrows() const {
    for (const auto &row: desired) {
        if (row.find_first_of("><^v") != std::string::npos) {
            return true;
        }
    }
    return false;
}

std::ostream &operator<<(std::ostream &output, const GuidanceMap &map) {
    output << map.desired.size() << ' ' << map.desired.back().size() << '\n';
    for (const auto &row: map.desired) {
        output << row << '\n';
    }
    return output;
}

std::istream &operator>>(std::istream &input, GuidanceMap &map) {
    uint32_t rows, cols;
    input >> rows >> cols;
    map.desired.resize(rows);
    for (auto &row: map.desired) {
        input >> row;
        ASSERT(row.size() == cols, "invalid sizes");
    }
    return input;
}

GuidanceMap &get_guidance_map() {
    static GuidanceMap map;
    return map;
}
