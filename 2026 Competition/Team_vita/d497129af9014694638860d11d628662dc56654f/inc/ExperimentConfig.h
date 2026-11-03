#pragma once

#include <algorithm>
#include <cctype>
#include <string>
#include <vector>

namespace ExperimentConfig
{
    // Map filters for guess_errands. Detection is based on map shape, not file name.
    // city, game, orz, iron, iron_harvest, maze, random, room, warehouse
    //
    // RUN_MAPS is a whitelist: empty means run all maps.
    // SKIP_MAPS is a blacklist: empty means skip no maps.
    //
    // Examples:
    //   inline const std::vector<std::string> RUN_MAPS = {"orz"};
    //   inline const std::vector<std::string> RUN_MAPS = {"room", "random"};
    //   inline const std::vector<std::string> SKIP_MAPS = {"room", "random"};
    inline const std::vector<std::string> RUN_MAPS = {};
    inline const std::vector<std::string> SKIP_MAPS = {};

    inline std::string lower_copy(std::string text)
    {
        std::transform(text.begin(), text.end(), text.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        return text;
    }

    inline bool is_room_map_shape(int rows, int cols, const std::vector<int>& map)
    {
        if (rows != 64 || cols != 64 || static_cast<int>(map.size()) < rows * cols)
        {
            return false;
        }

        int wall_like_rows = 0;
        int wall_like_cols = 0;
        const int wall_threshold = 56;
        for (int row = 0; row < rows; row++)
        {
            int obstacle_count = 0;
            for (int col = 0; col < cols; col++)
            {
                if (map[row * cols + col] != 0)
                {
                    obstacle_count++;
                }
            }
            if (obstacle_count >= wall_threshold)
            {
                wall_like_rows++;
            }
        }
        for (int col = 0; col < cols; col++)
        {
            int obstacle_count = 0;
            for (int row = 0; row < rows; row++)
            {
                if (map[row * cols + col] != 0)
                {
                    obstacle_count++;
                }
            }
            if (obstacle_count >= wall_threshold)
            {
                wall_like_cols++;
            }
        }

        return wall_like_rows >= 3 && wall_like_cols >= 3;
    }

    inline std::string classify_map_by_shape(int rows, int cols, const std::vector<int>& map)
    {
        if (rows == 256 && cols == 256)
        {
            return "city";
        }
        if (rows == 656 && cols == 1491)
        {
            return "game";
        }
        if (rows == 1912 && cols == 1800)
        {
            return "iron_harvest";
        }
        if (rows == 32 && cols == 32)
        {
            return "maze";
        }
        if (rows == 64 && cols == 64)
        {
            return is_room_map_shape(rows, cols, map) ? "room" : "random";
        }
        if (rows == 140 && cols == 500)
        {
            return "warehouse";
        }
        return "";
    }

    inline bool map_matches_token(const std::string& category, const std::string& token)
    {
        if (token == "all" || token == "*")
        {
            return true;
        }
        if (token == category)
        {
            return true;
        }
        if (token == "orz" && category == "game")
        {
            return true;
        }
        if (token == "iron" && category == "iron_harvest")
        {
            return true;
        }
        return false;
    }

    inline bool contains_map(const std::vector<std::string>& tokens, const std::string& category)
    {
        for (const std::string& token : tokens)
        {
            if (map_matches_token(category, lower_copy(token)))
            {
                return true;
            }
        }
        return false;
    }

    inline bool should_skip_map(int rows, int cols, const std::vector<int>& map)
    {
        const std::string category = classify_map_by_shape(rows, cols, map);
        if (!RUN_MAPS.empty() && !contains_map(RUN_MAPS, category))
        {
            return true;
        }
        return contains_map(SKIP_MAPS, category);
    }
}
