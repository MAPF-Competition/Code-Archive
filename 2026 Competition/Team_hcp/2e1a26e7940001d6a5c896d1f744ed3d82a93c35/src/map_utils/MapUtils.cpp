#include "map_utils/MapUtils.h"
#include <random>
#include <boost/asio.hpp>
#include <boost/thread.hpp>

#include <iostream>
#include <fstream>
#include <utility>
#include <cstdint>

void MapUtils::printMap() const
{
    std::string blackBox = "■" ;
    std::string whiteBox = "□" ;

    for(int x = 0; x < env->rows; x++)
    {
        std::string temp = "";
        for(int y = MAP_PRINT_OFFSET; y < min(env->cols, MAP_PRINT_WIDTH+MAP_PRINT_OFFSET); y++)
        {
            int loc = x * env->cols + y;
            if(areaMap[loc] == EMPTY)
            {
                temp += env->map[loc] == 1 ? blackBox : " ";
            }
            else 
            {
                temp += std::to_string(areaMap[loc]%10);
            }
        }
        std::cout << temp << '\n';
    }
    std::cout << "\n\n";
}

void MapUtils::loadMapCandidates()
{
    int rows;
    int cols;
    int buff;
    std::string filename; 

    // original 
    if (env->map_name == "Boston_0_256.map") {filename = env->file_storage_path + "/Boston_0_256_candidates.txt";} 
    if (env->map_name == "maze-32-32-2.map") {filename = env->file_storage_path + "/maze-32-32-2_candidates.txt";} 
    if (env->map_name == "orz900d.map") {filename = env->file_storage_path + "/orz900d_candidates.txt";} 
    if (env->map_name == "random-64-64-10.map") {filename = env->file_storage_path + "/random-64-64-10_candidates.txt";} 
    if (env->map_name == "room-64-64-16.map") {filename = env->file_storage_path + "/room-64-64-16_candidates.txt";} 
    if (env->map_name == "scene_mp_2p_01.map") {filename = env->file_storage_path + "/scene_mp_2p_01_candidates.txt";} 
    if (env->map_name == "warehouse_long_corridor_large.map") {filename = env->file_storage_path + "/warehouse_long_corridor_large_candidates.txt";} 
    if (env->map_name == "warehouse_small.map") {filename = env->file_storage_path + "/wh_small_map_corridor_oneway_candidates.txt";} 

    std::ifstream mapCandidateFile(filename);
    if (!mapCandidateFile) {
        cout << env->file_storage_path << "\n";
        cout << "Failed to open the map candidate file.\n";
        exit(0);
    }
    mapCandidateFile >> rows;
    mapCandidateFile >> cols;
    mapCandidates.reserve(rows*cols*4);
    for (int r=0; r < rows; r++)
        for (int c=0; c < cols; c++) 
            for (int dir=0; dir < 4; dir++) {
                mapCandidateFile >> buff;
                mapCandidates.push_back(buff);
            };

    mapCandidateFile.close();
}

void MapUtils::eraseDeadEnds() {
    deadEndMap = env->map;
    std::vector<int> tmpDeadEndMap = env->map;
    bool changed {true};
    int cnt {0};

    while (changed) {
        changed = false;
        // we clear the tmpDeadEndMap, because it will keep only the newly discovered deadends
        for (int i {0}; i < tmpDeadEndMap.size(); ++i) {
            tmpDeadEndMap[i] = 0;
        } 
        for (int i {0}; i < deadEndMap.size(); ++i) {
            if (deadEndMap[i] > 0) { continue; }

            if (isDeadLoc(i)) {
                // deadEndMap[i] = DEADLOC;
                // we change only the tmpDeadEndMap
                tmpDeadEndMap[i] = DEADLOC;
                changed = true;
                ++cnt;
                // std::cout << i << " (" << i / env->cols << ';' << i % env->cols << ")\n"; 
            }
        }
        // if there were changes, then there is another depth, so we increase the previous deadends in the real deadEndMap, and add the new ones
        if (changed) {
            for (int i {0}; i < deadEndMap.size(); ++i) {
                if (deadEndMap[i] >= DEADLOC) { ++deadEndMap[i]; }  // previous deadend
                if (tmpDeadEndMap[i] == DEADLOC) {deadEndMap[i] = DEADLOC; }  // new deadend
            } 
        } 
    }

    // std::cout << "erase cnt: " << cnt << '\n';
}

bool MapUtils::isDeadLoc(int location) const {
    int cnt1 {0};
    int cnt2 {0};

    int x {location / env->cols};
    int y {location % env->cols};

    // right
    if (y + 1 < env->cols) {
        if (deadEndMap[location + 1] == 1) { ++cnt1; }
        else if (deadEndMap[location + 1] >= DEADLOC) { ++cnt2; }   // we use >= instead of == because we track the depth of the deadlock. The depth is at least DEADLOCK (= 2) 
    }
    else { ++cnt1; }

    // left
    if (y - 1 >= 0) {
        if (deadEndMap[location - 1] == 1) { ++cnt1; }
        else if (deadEndMap[location - 1] >= DEADLOC) { ++cnt2; }   // we use >= instead of == because we track the depth of the deadlock. The depth is at least DEADLOCK (= 2)
    } 
    else { ++cnt1; }

    // top
    if (x - 1 >= 0) {
        if (deadEndMap[location - env->cols] == 1) { ++cnt1; }
        else if (deadEndMap[location - env->cols] >= DEADLOC) { ++cnt2; }   // we use >= instead of == because we track the depth of the deadlock. The depth is at least DEADLOCK (= 2)
    } 
    else { ++cnt1; }

    // bottom
    if (x + 1 < env->rows) {
        if (deadEndMap[location + env->cols] == 1) { ++cnt1; }
        else if (deadEndMap[location + env->cols] >= DEADLOC) { ++cnt2; }   // we use >= instead of == because we track the depth of the deadlock. The depth is at least DEADLOCK (= 2)
    } 
    else { ++cnt1; }

    // return cnt1 == 3 || (cnt1 == 2 && cnt2 == 1);  // not enough if there is a branch in the deadend 
    return cnt1 + cnt2 == 3;     // this is needed if there can be a branch in the deadend
}

void MapUtils::divideIntoAreas(int distance, bool random) {
    markBasePoints(distance, random);
    createAreasAroundBasePoints();
}

void MapUtils::markBasePoints(int distance, bool random) {
    areaMap.resize(env->map.size(), EMPTY);
    int id {0};
    // correction begin
    int rows_distance, cols_distance;
    
    rows_distance = distance; 
    cols_distance = distance; 
    if (env->rows < distance) {rows_distance = env->rows + 1;}; 
    if (env->cols < distance) {cols_distance = env->cols + 1;}; 
    // correction end  plus the change in distance names below

    for (int i {rows_distance / 2}; i < env->rows; i += distance) {
        for (int j {cols_distance / 2}; j < env->cols; j += distance) {
            if (random) {
                if (markRandomPoint(i, j, distance / 3, id)) { ++id; }
            }
            else {
                if (markPoint(i, j, distance / 3, id)) { ++id; }
            }
        }
    }

    // std::cout << "Base point 0: " << basePoints[0] << '\n';
    std::cout << "Base point cnt: " << id << '\n';
}

bool MapUtils::markRandomPoint(int row, int col, int distance, int id) {
    std::vector<int> candidates, out;

    for (int i {max(row - distance, 0)}; i < min(row + distance, env->rows); ++i) {
        for (int j {max(col - distance, 0)}; j < min(col + distance, env->cols); ++j) {
            int loc {i * env->cols + j};
            if (env->map[loc] == 0) {
                candidates.push_back(loc);
            }
        }
    }

    if (!candidates.empty()) {
        std::sample(candidates.begin(), candidates.end(), std::back_inserter(out), 1, std::mt19937{std::random_device{}()});
        basePoints.push_back(out[0]);
        return true;
    }

    return false;
}

bool MapUtils::markPoint(int row, int col, int distance, int id) {
    for (int i = 0; i <= distance; ++i) {        
        for (int r = row - i; r <= row + i; ++r) {
            for (int c = col - i; c <= col + i; ++c) {
                if (r >= 0 && r < env->rows && c >= 0 && c < env->cols) {
                    if (r == row - i || r == row + i || c == col - i || c == col + i) {
                        int loc {r * env->cols + c};
                        if (env->map[loc] == 0) {
                            basePoints.push_back(loc);
                            return true;
                        }
                    }
                }
            }
        }
    }

    return false;
}

void MapUtils::createAreasAroundBasePoints() {
    std::vector<std::priority_queue<DijkstraNode*, std::vector<DijkstraNode*>, DijkstraNode::cmp>> open(basePoints.size());
    std::vector<std::unordered_map<int, DijkstraNode*>> closed(basePoints.size());
    std::vector<std::unordered_map<int, DijkstraNode*>> allNodes(basePoints.size());

    for (int i {0}; i < basePoints.size(); ++i) {
        for (int j {0}; j < 4; ++j) {
            DijkstraNode* s = new DijkstraNode(basePoints[i], j, 0);
            open[i].push(s);
            allNodes[i][s->location*4 + j] = s;
        }
    }

    int distance {0};
    bool running {true};
    while (running) {
        running = false;
        for (int i {0}; i < basePoints.size(); ++i) {
            if (open[i].empty()) { continue; }

            running = true;
            DijkstraNode* curr {open[i].top()};
            while (!open[i].empty() && curr->g <= distance) {
                open[i].pop();
                closed[i][curr->location*4 + curr->direction] = curr;
                if (areaMap[curr->location] != EMPTY && areaMap[curr->location] != i) {
                    if (!open[i].empty()) {
                        curr = open[i].top();
                    }
                    continue; 
                }

                for (const auto& neighbor: getNeighbors(curr->location, curr->direction)) {
                    if (closed[i].find(neighbor.first*4 + neighbor.second) != closed[i].end()) { continue; }

                    if (allNodes[i].find(neighbor.first*4 + neighbor.second) != allNodes[i].end()) {
                        DijkstraNode* old = allNodes[i][neighbor.first*4 + neighbor.second];
                        if (curr->g + 1 < old->g) {
                            old->g = curr->g + 1;
                        }
                    } 
                    else {
                        DijkstraNode* nextNode = new DijkstraNode(neighbor.first, neighbor.second, curr->g + 1);
                        open[i].push(nextNode);
                        allNodes[i][nextNode->location*4 + nextNode->direction] = nextNode;
                    }
                }

                if (areaMap[curr->location] == EMPTY) {
                    areaMap[curr->location] = i; // i == basePoint id
                    areaLocations[i].emplace(curr->location);
                }

                if (!open[i].empty()) {
                    curr = open[i].top();
                }
            }
        }

        ++distance;
    }
    
    for (auto& i : allNodes) {
        for (auto& n : i) {
            delete n.second;
        }
    }
            
    for (int i {0}; i < basePoints.size(); ++i) {
        createAreaBorders(i);
    }
}

void MapUtils::createAreaBorders(int areaId) {
    for (const auto& areaLocation : areaLocations[areaId]) {
        for (const std::pair<int,int>& neighbor : getGoalNeighbors(areaLocation)) {
            if (areaMap[neighbor.first] != areaId) { 
                areaBorders[areaId].emplace(neighbor.first, neighbor.second);
            }
        }
    }
}

std::list<std::pair<int,int>> MapUtils::getGoalNeighbors(int loc) const {
    std::list<std::pair<int,int>> neighbours;
    int candidates[4] {loc + 1, loc + env->cols, loc - 1, loc - env->cols};

    for (int i {0}; i < 4; ++i) {
        if (validateMove(candidates[i], loc)) {
            neighbours.emplace_back(std::make_pair(candidates[i], (i + 2) % 4));
        }
    }

    return neighbours;
}

std::list<std::pair<int,int>> MapUtils::getNeighbors(int loc, int dir) const {
    std::list<std::pair<int,int>> neighbors;
    int candidates[4] {loc + 1, loc + env->cols, loc - 1, loc - env->cols};

    //forward
    int forward {candidates[dir]};
    int new_direction {dir};
    if (forward >= 0 && forward < env->map.size() && validateMove(loc, forward)) {
        neighbors.emplace_back(std::make_pair(forward, new_direction));
    }

    //turn left
    new_direction = dir - 1;
    if (new_direction == -1) {
        new_direction = 3;
    }
    neighbors.emplace_back(std::make_pair(loc, new_direction));

    //turn right
    new_direction = dir + 1;
    if (new_direction == 4) {
        new_direction = 0;
    }
    neighbors.emplace_back(std::make_pair(loc, new_direction));

    return neighbors;
}

bool MapUtils::validateMove(int loc1, int loc2) const { // from loc1 to loc2
    int loc1_x {loc1 / env->cols};
    int loc1_y {loc1 % env->cols};
    if (env->map[loc1] == 1 || loc1_x >= env->rows || loc1_y >= env->cols || loc1_x < 0 || loc1_y < 0) {
        return false;
    }

    int loc2_x {loc2 / env->cols};
    int loc2_y {loc2 % env->cols};
    if (env->map[loc2] == 1 || loc2_x >= env->rows || loc2_y >= env->cols || loc2_x < 0 || loc2_y < 0) {
        return false;
    }
    if (abs(loc1_x - loc2_x) + abs(loc1_y - loc2_y) > 1) {
        return false;
    }

    // return true;

    int dir;
    int diff {loc2 - loc1};
    
    if (diff == 0) {
        return true;
    }
    else if (diff == 1) {
        dir = 0;
    }
    else if (diff == env->cols) {
        dir = 1;
    }
    else if (diff == -1) {
        dir = 2;
    }
    else if (diff == -env->cols) {
        dir = 3;
    }
    else {
        assert(false);
    }

    if (mapCandidates[4*loc1 + dir] == loc2) return true;

    return false;
}

void MapUtils::calculateDistanceBetweenAreas(bool read, bool write, std::string filename) {
    basePointDistances.resize(basePoints.size(), std::vector<std::pair<int,std::list<int>>>(basePoints.size(), {EMPTY, {}}));

    if (!read) { 
        // standard creation
        boost::asio::thread_pool pool(boost::thread::hardware_concurrency());
        for (int i {0}; i < basePoints.size(); ++i) {
            int start {basePoints[i]};
            boost::asio::post(pool, [this, start, i]() {
                dijkstra(start, i);
            });
        }
        pool.join();
    } 

    if (read) { 
        // read
        std::ifstream inFile(filename, std::ios::binary);
        if (!inFile.is_open()) {
            std::cerr << "Error: Could not open file for reading: " << filename << "\n";
            exit(0); 
        }
        // basePointDistances.clear();
        // 1. Read outer vector size
        uint64_t numRows = 0;
        inFile.read(reinterpret_cast<char*>(&numRows), sizeof(numRows));
        // basePointDistances.resize(numRows);
        // 2. Read each row
        for (uint64_t i = 0; i < numRows; ++i) {
            uint64_t numCols = 0;
            inFile.read(reinterpret_cast<char*>(&numCols), sizeof(numCols));
            basePointDistances[i].resize(numCols);
            // 3. Read each pair
            for (uint64_t j = 0; j < numCols; ++j) {
                // Read the pair's first element (int)
                int firstVal = 0;
                inFile.read(reinterpret_cast<char*>(&firstVal), sizeof(firstVal));
                basePointDistances[i][j].first = firstVal;
                // Read the nested list size
                uint64_t listSize = 0;
                inFile.read(reinterpret_cast<char*>(&listSize), sizeof(listSize));
                // 4. Reconstruct the list element by element
                for (uint64_t k = 0; k < listSize; ++k) {
                    int listVal = 0;
                    inFile.read(reinterpret_cast<char*>(&listVal), sizeof(listVal));
                    basePointDistances[i][j].second.push_back(listVal);
                }
            }
        }
        inFile.close();
        cout << "basePointDistances read" << endl;
    } 

    if (write) { 
        // write
        try {    
            std::ofstream outFile(filename, std::ios::binary | std::ios::trunc);
            if (!outFile.is_open()) {
                std::cerr << "Error: Could not open file for writing: " << filename << "\n";
            }
            // 1. Write outer vector size (Number of rows)
            uint64_t numRows = basePointDistances.size();
            outFile.write(reinterpret_cast<const char*>(&numRows), sizeof(numRows));
            // 2. Loop through each row (inner vector)
            for (const auto& row : basePointDistances) {
                uint64_t numCols = row.size();
                outFile.write(reinterpret_cast<const char*>(&numCols), sizeof(numCols));

                // 3. Loop through each pair in the row
                for (const auto& pairItem : row) {
                    // Write the pair's first element (int)
                    int firstVal = pairItem.first;
                    outFile.write(reinterpret_cast<const char*>(&firstVal), sizeof(firstVal));

                    // Write the list size inside the pair's second element
                    uint64_t listSize = pairItem.second.size();
                    outFile.write(reinterpret_cast<const char*>(&listSize), sizeof(listSize));

                    // 4. Iterate through the linked list and write each element individually
                    for (int listVal : pairItem.second) {
                        outFile.write(reinterpret_cast<const char*>(&listVal), sizeof(listVal));
                    }
                }
            }
            // Explicit check block
            std::cout << "Bytes written before close... Checking file scale...\n";
            outFile.flush(); // Forces OS to register physical progress 
            // Check disk allocation size mid-execution
            std::ifstream checkSize(filename, std::ios::binary | std::ios::ate);
            std::cout << "Confirmed current filesystem size: " << checkSize.tellg() << " bytes.\n";
            checkSize.close();
            outFile.close();
        }
        catch (const std::ios_base::failure& e) {
            // This will print the EXACT underlying operating system/stream error
            std::cerr << "CRITICAL FILE WRITE ERROR: " << e.what() << "\n";
            exit(0); 
        }
    } 

}

void MapUtils::dijkstra(int startLoc, int id) {
    std::priority_queue<DijkstraNode*, std::vector<DijkstraNode*>, DijkstraNode::cmp> open;
    std::unordered_map<int, DijkstraNode*> closed;
    std::unordered_map<int, DijkstraNode*> allNodes;

    for (int i {0}; i < 4; ++i) {
        DijkstraNode* s = new DijkstraNode(startLoc, i, 0, nullptr);
        open.push(s);
        allNodes[s->location*4 + i] = s;
    }

    while (!open.empty()) {
        DijkstraNode* curr = open.top();
        open.pop();
        closed[curr->location*4 + curr->direction] = curr;

        for (const auto& neighbor: getNeighbors(curr->location, curr->direction)) {
            if (closed.find(neighbor.first*4 + neighbor.second) != closed.end()) {
                continue;
            }

            if (allNodes.find(neighbor.first*4 + neighbor.second) != allNodes.end()) {
                DijkstraNode* old = allNodes[neighbor.first*4 + neighbor.second];
                if (curr->g + 1 < old->g) {
                    old->g = curr->g + 1;
                    old->parent = curr;
                }
            } 
            else {
                DijkstraNode* nextNode = new DijkstraNode(neighbor.first, neighbor.second, curr->g + 1, curr);
                open.push(nextNode);
                allNodes[nextNode->location*4 + nextNode->direction] = nextNode;
            }
        }
    }

    for (int i {0}; i < basePoints.size(); ++i) {
        auto minIt {closed.find(basePoints[i]*4)};
        for (int j {1}; j < 4; ++j) {
            auto it {closed.find(basePoints[i]*4 + j)};
            if (it != closed.end() && minIt == closed.end()) {
                minIt = it;
            }
            else if (it != closed.end() && minIt != closed.end()) {
                if (it->second->g < minIt-> second->g) {
                    minIt = it;
                }
            }
        }
        if (minIt != closed.end()) {
            basePointDistances[id][i].first = minIt->second->g;
            backTrack(id, i, minIt->second);
        }
    }

    for (auto& n : allNodes) {
        delete n.second;
    }
}

void MapUtils::backTrack(int from, int to, DijkstraNode* current) {
    std::unordered_set<int> seen;
    std::list<int>& route {basePointDistances[from][to].second};
    route.push_front(to);
    //seen.insert(to);
    int areaId {to};

    // keep >>first<< or last occurence ??

    while (areaId != from) {
        current = current->parent;
        areaId = areaMap[current->location];

        if (/*seen.find(areaId) == seen.end() &&*/ route.front() != areaId) {
           route.push_front(areaId);
            // seen.insert(areaId);
        }
    }

    auto it {route.begin()};
    while (it != route.end()) {
        if (seen.find(*it) != seen.end()) {
            it = route.erase(it);
        } else {
            seen.insert(*it);
            ++it;
        }
    }
}

int MapUtils::getDir(int from, int to) {
    int dir {-1};
    int diff {to - from};
    
    if (diff == 0) {
        dir = -1;    // we have to stay
    }
    if (diff == 1) {
        dir = 0;
    }
    else if (diff == env->cols) {
        dir = 1;
    }
    else if (diff == -1) {
        dir = 2;
    }
    else if (diff == -env->cols) {
        dir = 3;
    }
    else {
        assert(false);
    }
    return dir; 
} 

int MapUtils::getRightHandSide(int from, int to) {
    int loc {-1};
    int diff {to - from};
    
    if (diff == 0) {
        loc = -1;    // does not have a meaning
    }
    if (diff == 1) {
        loc = to + env->cols;
    }
    else if (diff == env->cols) {
        loc = to - 1;
    }
    else if (diff == -1) {
        loc = to - env->cols;
    }
    else if (diff == -env->cols) {
        loc  = to + 1;
    }
    else {
        assert(false);
    }
    if (loc >= 0 && loc < env->map.size()) { return loc; }
    else { return -1; } 
} 

int MapUtils::getManhattanDistance(int loc1, int loc2)
{
    int loc1_x = loc1/env->cols;
    int loc1_y = loc1%env->cols;
    int loc2_x = loc2/env->cols;
    int loc2_y = loc2%env->cols;
    return abs(loc1_x - loc2_x) + abs(loc1_y - loc2_y);
}

