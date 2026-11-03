#pragma once
#include <utility>
#include <tuple>
#include <list>
#include <vector>
#include <iostream>
#include <cfloat>
#include <ctime>
#include <fstream>
#include <random>
#include <unordered_set>
#include <unordered_map>
#include <sstream>
#include <queue>
#include <cassert>

using std::unordered_set;
using std::unordered_map;

//got the error error: no member named 'set' in namespace 'std' in my machine
//so I have a quick check to see we do not use this in our program, and I just delete this for easy debug
//using std::set;
using std::vector;
using std::tuple;
using std::deque;
using std::make_tuple;
using std::pair;
using std::make_pair;
using std::list;
using std::cout;
using std::endl;
using std::ostream;
using std::string;
using std::max;
using std::min;
using std::priority_queue;

//#include <boost/graph/adjacency_list.hpp>
//typedef boost::adjacency_list_traits<int, int, boost::undirectedS > confilctGraph_t;
//typedef confilctGraph_t::vertex_descriptor vertex_t;
//typedef confilctGraph_t::edge_descriptor edge_t;

enum heuristics_type { NONE, CG, DG, WDG, STRATEGY_COUNT };

enum Action : int {FW, CR, CCR, W, NA};

enum ExecutionCommand {GO, STOP};

typedef tuple<int, int, int, int, bool> Constraint;
typedef tuple<int, int, int, int, int> Conflict;
// typedef vector<unordered_set<std::pair<int,int> > > ConstraintTable;
typedef tuple<int, int, bool> Interval; // [t_min, t_max), have conflicts or not
#define INTERVAL_MAX 10000

ostream& operator<<(ostream& os, const Constraint& constraint);

ostream& operator<<(ostream& os, const Conflict& conflict);

ostream& operator<<(ostream& os, const Interval& interval);

////////////////////////////////////////////////////
inline std::vector<std::string> split_fields(const std::string& line, char sep)
{
    std::vector<std::string> fields;
    std::string item;
    std::stringstream ss(line);
    while (std::getline(ss, item, sep))
    {
        if (!item.empty() && item.back() == '\r') item.pop_back();
        fields.push_back(item);
    }
    return fields;
}

inline bool read_next_data_line(std::ifstream& file, std::string& line)
{
    while (std::getline(file, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        return true;
    }
    return false;
}

inline std::vector<int> read_int_vec(string fname, int team_size)
{
    std::vector<int> res;
    string line;
    std::ifstream myfile(fname.c_str());
    if (!myfile.is_open()) return {};
    if (!read_next_data_line(myfile, line)) return res;
    auto header = split_fields(line, ',');
    if (header.empty()) return res;
    int max_team_size = atoi(header[0].c_str());
    if (max_team_size < team_size)
    {
        std::cerr << "Input file wrong, no enough agents in agent file";
        exit(-1);
    }
    for (int i = 0; i < team_size; i++)
    {
        if (!read_next_data_line(myfile, line)) break;
        auto fields = split_fields(line, ',');
        if (!fields.empty()) res.push_back(atoi(fields[0].c_str()));
    }
    return res;
}

inline std::vector<list<int>> read_int_vec(string fname)
{
    std::vector<list<int>> res;
    string line;
    std::ifstream myfile(fname.c_str());
    if (!myfile.is_open()) return {};
    if (!read_next_data_line(myfile, line)) return res;
    auto header = split_fields(line, ',');
    if (header.empty()) return res;
    int team_size = atoi(header[0].c_str());
    for (int i = 0; i < team_size; i++)
    {
        if (!read_next_data_line(myfile, line)) break;
        auto fields = split_fields(line, ',');
        list<int> locs;
        for (const auto& f : fields) if (!f.empty()) locs.push_back(atoi(f.c_str()));
        res.push_back(locs);
    }
    return res;
}
