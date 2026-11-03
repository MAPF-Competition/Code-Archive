#pragma once

#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>
#include "nlohmann/json.hpp"

struct GuidanceAsset {
    int version = 0;
    std::string map_name;
    std::string map_fingerprint;
    int grid_rows = 6;
    int grid_cols = 6;

    std::vector<float> pickup_region_bias;
    std::vector<float> delivery_region_bias;

    float lambda_region_bias = 1.0f;
    float lambda_live_goal_density = 1.0f;
    int congestion_radius = 5;
    int congestion_penalty = 3;
    int bottleneck_penalty = 2;
    float degree1_bottleneck_weight = 3.0f;
    float degree2_bottleneck_weight = 1.0f;

    bool loaded = false;

    // Compute map fingerprint from dimensions and obstacle count.
    static std::string compute_fingerprint(int rows, int cols,
                                            const std::vector<int>& map) {
        int obs = 0;
        for (int v : map) { if (v == 1) obs++; }
        std::ostringstream oss;
        oss << "fp:" << rows << "x" << cols << ":" << obs;
        return oss.str();
    }

    // Compute region ID from location using logical grid.
    int region_id(int loc, int map_rows, int map_cols) const {
        int r = loc / map_cols;
        int c = loc % map_cols;
        int gr = r * grid_rows / map_rows;
        int gc = c * grid_cols / map_cols;
        if (gr >= grid_rows) gr = grid_rows - 1;
        if (gc >= grid_cols) gc = grid_cols - 1;
        return gr * grid_cols + gc;
    }

    // Try to load asset from a JSON file. Returns true if loaded successfully.
    bool load_from_file(const std::string& path, const std::string& expected_fp) {
        std::ifstream f(path);
        if (!f.is_open()) return false;

        try {
            nlohmann::json j;
            f >> j;

            // Fingerprint validation.
            if (j.contains("map_fingerprint")) {
                std::string fp = j["map_fingerprint"].get<std::string>();
                if (fp != expected_fp) {
                    std::cerr << "[GuidanceAsset] fingerprint mismatch: "
                              << fp << " != " << expected_fp
                              << ", ignoring asset" << std::endl;
                    return false;
                }
            }

            version = j.value("version", 0);
            map_name = j.value("map_name", "");
            map_fingerprint = j.value("map_fingerprint", "");
            grid_rows = j.value("grid_rows", 6);
            grid_cols = j.value("grid_cols", 6);

            int n_regions = grid_rows * grid_cols;

            pickup_region_bias.assign(n_regions, 0.0f);
            delivery_region_bias.assign(n_regions, 0.0f);

            if (j.contains("pickup_region_bias")) {
                auto& arr = j["pickup_region_bias"];
                for (int i = 0; i < std::min(n_regions, static_cast<int>(arr.size())); i++)
                    pickup_region_bias[i] = arr[i].get<float>();
            }
            if (j.contains("delivery_region_bias")) {
                auto& arr = j["delivery_region_bias"];
                for (int i = 0; i < std::min(n_regions, static_cast<int>(arr.size())); i++)
                    delivery_region_bias[i] = arr[i].get<float>();
            }

            lambda_region_bias = j.value("lambda_region_bias", 1.0f);
            lambda_live_goal_density = j.value("lambda_live_goal_density", 1.0f);
            congestion_radius = j.value("congestion_radius", 5);
            congestion_penalty = j.value("congestion_penalty", 3);
            bottleneck_penalty = j.value("bottleneck_penalty", 2);
            degree1_bottleneck_weight = j.value("degree1_bottleneck_weight", 3.0f);
            degree2_bottleneck_weight = j.value("degree2_bottleneck_weight", 1.0f);

            loaded = true;
            std::cerr << "[GuidanceAsset] loaded: " << path
                      << " (grid=" << grid_rows << "x" << grid_cols
                      << ", regions=" << n_regions << ")" << std::endl;
            return true;
        } catch (const std::exception& e) {
            std::cerr << "[GuidanceAsset] parse error: " << e.what() << std::endl;
            return false;
        }
    }

    // Try loading from multiple search paths (§16 of plan).
    bool try_load(const std::string& file_storage_path,
                  const std::string& map_name_hint,
                  const std::string& expected_fp) {
        // Path 1: file_storage_path/guidance_assets/<map_name>.json
        if (!file_storage_path.empty()) {
            std::string p = file_storage_path + "/guidance_assets/" + map_name_hint + ".json";
            if (load_from_file(p, expected_fp)) return true;
        }
        // Path 2: file_storage_path/guidance_assets/<fingerprint>.json
        if (!file_storage_path.empty()) {
            std::string p = file_storage_path + "/guidance_assets/" + expected_fp + ".json";
            if (load_from_file(p, expected_fp)) return true;
        }
        // Path 3: ./guidance_assets/<map_name>.json
        {
            std::string p = "./guidance_assets/" + map_name_hint + ".json";
            if (load_from_file(p, expected_fp)) return true;
        }
        return false;
    }
};
