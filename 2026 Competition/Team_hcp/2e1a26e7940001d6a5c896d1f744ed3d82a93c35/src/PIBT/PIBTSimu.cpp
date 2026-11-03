#include <random>
#include <set>
#include <algorithm>
#include <chrono>
#include "PIBT/PIBTSimu.h"

//default planner includes
#include "planner.h"
#include "const.h"

void PIBTSimu::initialize(int preprocess_time_limit) {

    if (env->map_name == "Boston_0_256.map") {city = true;} 
    if (env->map_name == "maze-32-32-2.map") {maze = true;} 
    if (env->map_name == "orz900d.map") {game = true;} 
    if (env->map_name == "random-64-64-10.map") {random = true;} 
    if (env->map_name == "room-64-64-16.map") {room = true;} 
    if (env->map_name == "scene_mp_2p_01.map") {iron = true;} 
    if (env->map_name == "warehouse_long_corridor_large.map") {whLarge = true;} 
    if (env->map_name == "warehouse_small.map") {whSmall = true;} 

    // if (!room) { cout<<"default init"<<endl; DefaultPlanner::initialize(preprocess_time_limit, env); cout<<"default init done"<<endl; return; } 

    agentsPerThread = env->num_of_agents / threadCnt;
    remainingAgents = env->num_of_agents % threadCnt;

    // if (env->map.size() > MapUtils::MAXMAPSIZE) {
    //     cout << "env->rows > MapUtils::MAXMAPSIZE \n";
    //     exit(0);
    // }

    noLoop = true;
    maxRetry = 2;

    int areaDist = (env->map.size() < 2048) ? env->cols + 1 : 530;
    // if (whSmall) { areaDist = 16; } 
    // int areaDist = 4;

    std::string filename = env->file_storage_path; 
    bool read = false;
    bool write = false;

    if (city) {
        // areaDist = 256; 
        areaDist = 32; 
        toggle = -1; 
        persistentNextLoc = false; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    } 
    if (maze) {
        areaDist = 32; 
        toggle = 0; 
        persistentNextLoc = false; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    } 
    if (game) {
        // areaDist = 1491; 
        areaDist = 16; 
        toggle = 0; 
        persistentNextLoc = false; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
        // plannerMaputils = schedulerMaputils;
    } 
    if (random) {
        areaDist = 64; 
        toggle = 0; 
        persistentNextLoc = false; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    } 
    if (room) {
        areaDist = 64; 
        toggle = 0; 
        persistentNextLoc = true; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    } 
    if (iron) {
        areaDist = 1912; 
        // areaDist = 100;
        // filename = filename + "/complex_matrix_26.bin";
        read = false;
        write = false;
        toggle = 0; 
        persistentNextLoc = false; 

        // plannerMaputils->eraseDeadEnds();
        // plannerMaputils->loadMapCandidates();
        // plannerMaputils->divideIntoAreas(areaDist, false);
        // plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
        plannerMaputils = schedulerMaputils;
    } 
    if (whLarge) {
        if (env->num_of_agents < 6000) { 
            areaDist = 500; 
            // areaDist = 50; 
            toggle = 0; 
            persistentNextLoc = false; 

            plannerMaputils->eraseDeadEnds();
            plannerMaputils->loadMapCandidates();
            plannerMaputils->divideIntoAreas(areaDist, false);
            plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
        } else {
            areaDist = 500; 
            // areaDist = 50; 
            toggle = 0; 
            persistentNextLoc = false; 

            plannerMaputils->eraseDeadEnds();
            plannerMaputils->loadMapCandidates();
            plannerMaputils->divideIntoAreas(areaDist, false);
            plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
        }  
    } 
    if (whSmall) {
        areaDist = 57;
        // areaDist = 50; 
        toggle = 0; 
        persistentNextLoc = false; 

        plannerMaputils->eraseDeadEnds();
        plannerMaputils->loadMapCandidates();
        plannerMaputils->divideIntoAreas(areaDist, false);
        plannerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    } 

    if (maze){
        plannerMaputils->deadEndMap[996] = MapUtils::DEADLOC;
        // plannerMaputils->deadEndMap[997] = MapUtils::DEADLOC +1;
        // plannerMaputils->deadEndMap[351] = MapUtils::DEADLOC +1;
        plannerMaputils->deadEndMap[383] = MapUtils::DEADLOC;
        plannerMaputils->deadEndMap[1015] = MapUtils::DEADLOC;
        // plannerMaputils->deadEndMap[1010] = MapUtils::DEADLOC;
        // plannerMaputils->deadEndMap[895] = MapUtils::DEADLOC;
        // plannerMaputils->deadEndMap[927] = MapUtils::DEADLOC;
    } 

    if (room){
        // plannerMaputils->deadEndMap[1025] = MapUtils::DEADLOC;
        plannerMaputils->deadEndMap[1312] = MapUtils::DEADLOC;
    } 

    minPlanSteps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;

    // cout << "before vector init, minPlanSteps = " <<  minPlanSteps << endl ;
    // reservations = std::vector<std::vector<int>>(minPlanSteps+1,std::vector<int>(env->map.size(), -1));
    // cout << "before reservations init, minPlanSteps = " <<  minPlanSteps << endl ;
    reservations.reserve(minPlanSteps+1);
    for (int i = 0; i < minPlanSteps+1; i++) {
        std::vector<int> nextVector {}; 
        nextVector.reserve(env->map.size());
        for (int j = 0; j < env->map.size(); j++) {
            nextVector.push_back(-1);
        } 
        reservations.push_back(nextVector);
    }
    // cout << "before agentNextLocs init, minPlanSteps = " <<  minPlanSteps << endl ;
    // agentNextLocs = std::vector<std::vector<int>>(minPlanSteps+1,std::vector<int>(env->num_of_agents, -1));
    agentNextLocs.reserve(minPlanSteps+1);
    for (int i = 0; i < minPlanSteps+1; i++) {
        std::vector<int> nextVector {}; 
        nextVector.reserve(env->num_of_agents);
        for (int j = 0; j < env->num_of_agents; j++) {
            nextVector.push_back(-1);
        } 
        agentNextLocs.push_back(nextVector);
    }
    // cout << "before agentLocs init, minPlanSteps = " <<  minPlanSteps << endl ;
    // agentLocs = std::vector<std::vector<int>>(minPlanSteps+1,std::vector<int>(env->num_of_agents, -1));
    agentLocs.reserve(minPlanSteps+1);
    for (int i = 0; i < minPlanSteps+1; i++) {
        std::vector<int> nextVector {}; 
        nextVector.reserve(env->num_of_agents);
        for (int j = 0; j < env->num_of_agents; j++) {
            nextVector.push_back(-1);
        } 
        agentLocs.push_back(nextVector);
    }
    // cout << "before agentOrientations init, minPlanSteps = " <<  minPlanSteps << endl ;
    // agentOrientations = std::vector<std::vector<int>>(minPlanSteps+1,std::vector<int>(env->num_of_agents, -1));
    agentOrientations.reserve(minPlanSteps+1);
    for (int i = 0; i < minPlanSteps+1; i++) {
        std::vector<int> nextVector {}; 
        nextVector.reserve(env->num_of_agents);
        for (int j = 0; j < env->num_of_agents; j++) {
            nextVector.push_back(-1);
        } 
        agentOrientations.push_back(nextVector);
    }
    // retry = std::vector<std::vector<int>>(2,std::vector<int>(env->num_of_agents, 0));
    // cout << "after vector init " << endl ;

    agents.reserve(env->num_of_agents);  
    agentsById.reserve(env->num_of_agents);    
    
    std::mt19937 gen(42);
    std::uniform_real_distribution<> dis(0.0, 1.0);
    std::set<double> uniqueValues;
  
    // heuristicPool = new RRAstarPool(env,plannerMaputils);
    // cout << "heuristicPool created " << endl;
    // heuristicPool->initialize();
    // cout << "heuristicPool initialized " << endl;

    for (int i {0}; i < env->num_of_agents; ++i) {
        double p {dis(gen)};
        while (uniqueValues.find(p) != uniqueValues.end()) {
            p = dis(gen);
        }
        uniqueValues.insert(p);
        Agent* agent = new Agent(i, p, env, plannerMaputils);
        agent->resetPriority(); // agents without goal should have the lowest priority = goalDist plus the random value
        agents.push_back(agent);
        agentsById.push_back(agent);
        // cout << " i " << i <<" agentsById[i]->id "<< agentsById[i]->id << " agent created " << endl;
    }

//    exit(0); 
}

void PIBTSimu::nextStep(int timeLimit, std::vector<std::vector<Action>>& planActions) {

    // if (!room) { cout<<"default plan"<<endl; DefaultPlanner::plan(timeLimit, planActions, env, minPlanSteps); cout<<"default plan done"<<endl; return; } 
    if (room) { 
        int roomCount = 0;
        bool roomInEmpty = true;
        bool roomOutEmpty = true;
        for (int i=0; i<env->num_of_agents; i++) { 
            if (roomFirstThird(env->curr_states.at(i).location)) { roomCount++; }
            if ((env->curr_states.at(i).location == 898 || env->curr_states.at(i).location == 899 || env->curr_states.at(i).location == 961 || 
                 env->curr_states.at(i).location == 962 || env->curr_states.at(i).location == 963 || env->curr_states.at(i).location == 964 ||
                 env->curr_states.at(i).location == 1025 || env->curr_states.at(i).location == 1089) &&  
                 !env->goal_locations.at(i).empty() && roomFirstThird(env->goal_locations.at(i).front().first)) 
                { roomInEmpty = false; }
            if ((env->curr_states.at(i).location == 1025 || env->curr_states.at(i).location == 1089 || env->curr_states.at(i).location == 1152 || 
                 env->curr_states.at(i).location == 1153 || env->curr_states.at(i).location == 1217 || env->curr_states.at(i).location == 1281) &&  
                 !env->goal_locations.at(i).empty() && !roomFirstThird(env->goal_locations.at(i).front().first)) 
                { roomOutEmpty = false; }
        } 
        if (roomCount > env->num_of_agents/4 + 3) { roomIn = false; }
        if (roomCount < env->num_of_agents/4 - 3) { roomIn = true; }
        if (roomInEmpty && !roomOutEmpty) { roomIn = false; }
        if (roomOutEmpty && !roomInEmpty) { roomIn = true; }
    } 

    const TimePoint startTime  {std::chrono::steady_clock::now()};
    const TimePoint endTime {startTime + std::chrono::milliseconds(timeLimit - 20)};   // it was -20 originally by Gabor

    int moves[4] = {1, env->cols, -1, -env->cols};

    // planActions = std::vector<std::vector<Action>>(env->num_of_agents, std::vector<Action>(minPlanSteps, Action::NA));
    planActions.clear();
    planActions.resize(env->num_of_agents);

    for (int round = 0; round < minPlanSteps; round++) {
        if (round == 0) {
            // first round
            // setting the initial state
            for (int i = 0; i < env->num_of_agents; i++) {
                reservations[0][agentsById[i]->getLoc()] = i;
                agentLocs[0][i] = agentsById[i]->getLoc();
                agentOrientations[0][i] = agentsById[i]->getDir();
            } 
        } else {
            for (int i = 0; i < env->num_of_agents; i++) {
                int new_location = agentLocs[round-1][i];
                int new_orientation = agentOrientations[round-1][i];
                auto action = planActions[i][round-1];
                if (action == Action::FW) {
                    new_location = new_location + moves[new_orientation];
                }
                else if (action == Action::CR) {
                    new_orientation = (new_orientation + 1) % 4;
                }
                else if (action == Action::CCR) {
                    new_orientation = (new_orientation - 1) % 4;
                    if (new_orientation == -1) new_orientation = 3;
                }
                reservations[round][new_location] = i;
                agentLocs[round][i] = new_location;
                agentOrientations[round][i] = new_orientation;
            } 
        } 
            
        for (auto& agent : agents) {
            reservations[round][agentLocs[round][agent->id]] = agent->id;  // already done above
            // if (plannerMaputils->deadEndMap[agent->getLoc()] == MapUtils::DEADLOC) { agent->boostPriority(); }
            if (plannerMaputils->deadEndMap[agentLocs[round][agent->id]] >= MapUtils::DEADLOC) { agent->boostPriority(); } // we use >= instead of == because we track the depth of the deadlock. The depth is at least DEADLOCK (= 2) 
            --agent->p;

            // reservations[round+1][agentLocs[round][agent->id]] = agent->id;     // !!!!!!!!!!!!!!!!!!!!!!! --------------- 2026 version to avoid deadlock !!!!!!!!!!!!!!

            // // presitent nextLoc is useful in warehouse, but not in random  begin
            if (persistentNextLoc && round > 0) { if (agentNextLocs[round-1][agent->id] != -1) { reservations[round][agentNextLocs[round][agent->id]] = agent->id ; } } 
            // // presitent nextLoc is useful in warehouse, but not in random  end
        }

        if (round == 0) {    // we calculate goal distances only in the first round, because later new goals may appear, butwe do not know those goals
            calculateGoalDistances(); // this sets goal if needed and resets priority
        }

        std::sort(agents.begin(), agents.end(), [this](const Agent* a, const Agent* b) {
            // // nem volt hasznos, de valószínűleg azért, mert végig kifelé mentek
            // if (room) {
            //     if (*roomIn) { if (orderMaputils->areaMap[a->getLoc()] == 0  && orderMaputils->areaMap[b->getLoc()] == 4) { return true; } }
            //     else { if (orderMaputils->areaMap[a->getLoc()] == 4  && orderMaputils->areaMap[b->getLoc()] == 0) { return true; } }
            // } 
            // // nem volt hasznos, de valószínűleg azért, mert végig kifelé mentek
            if (a->p == b->p) {
                return a->id < b->id;
            }
            return a->p < b->p;
        });
        
        for (auto& agent : agents) {
            if (std::chrono::steady_clock::now() > endTime) {
                std::cout << "---------------------------------------- Out of time during nextLoc (t: " << env->curr_timestep << ") at agent: " << agent->id << '\n';
                break;
            }
            if (agentNextLocs[round][agent->id] == -1) {
                bool deadLockLoop = false;
                getNextLoc(agent, nullptr, round, -1, deadLockLoop);
            } 
        }

        std::vector<Action> actions = std::vector<Action>(env->num_of_agents, Action::NA);
        std::vector<bool> visited(env->num_of_agents, false);
        for (auto& a : agents) {
            if (actions[a->id] == Action::NA) {
                actions[a->id] = getNextAction(actions, visited, a, round);
            }
            // presitent nextLoc is useful in warehouse, but not in random  begin 
            if (persistentNextLoc) { 
                if (agentNextLocs[round][a->id] == agentLocs[round][a->id]) { agentNextLocs[round][a->id] = -1; } 
                if (agentNextLocs[round][a->id] != agentLocs[round][a->id] && actions[a->id] == Action::FW) { agentNextLocs[round][a->id] = -1; } 
            } 
            // presitent nextLoc is useful in warehouse, but not in random  end
            // // non persistent nextLoc begin
            // a->nextLoc = -1;
            // // non persistent nextLoc end
        }

        for (auto& a : agents) { 
            // planActions[a->id][round] = actions[a->id]; 
            planActions[a->id].push_back(actions[a->id]); 
        } 
    }

    for (int i = 0; i < minPlanSteps+1; i++) {
        std::fill(reservations[i].begin(), reservations[i].end(), -1);
        std::fill(agentNextLocs[i].begin(), agentNextLocs[i].end(), -1);
        std::fill(agentLocs[i].begin(), agentLocs[i].end(), -1);
        std::fill(agentOrientations[i].begin(), agentOrientations[i].end(), -1);
    } 
}

bool PIBTSimu::getNextLoc(Agent* const a, Agent* const b, int step, int root, bool & deadLockLoop) {

    if (room) { 
        // cout<<"pibt roomIn = " << roomIn  << endl; 
        if (roomIn) { 
            if (reservations[step][1153] == a->id && !roomFirstThird(a->getGoal())) { 
                agentNextLocs[step][a->id] = agentLocs[step][a->id];
                reservations[step+1][agentNextLocs[step][a->id]] = a->id;
                return false;
            } 
        }
        else { 
            if (reservations[step][962] == a->id && roomFirstThird(a->getGoal())) { 
                agentNextLocs[step][a->id] = agentLocs[step][a->id];
                reservations[step+1][agentNextLocs[step][a->id]] = a->id;
                return false;
            } 
        } 
    }

    if (maze) { 
        if (reservations[step][977] == a->id && bagA(a->getGoal()) && bagAOut(step,reservations) && root == -1 ||   // we are not pushed
            reservations[step][1015] == a->id && bagAIn(step,reservations) && root == -1) { 
            agentNextLocs[step][a->id] = agentLocs[step][a->id];
            reservations[step+1][agentNextLocs[step][a->id]] = a->id;
            return false;
        } 
    }

    auto neighbors = a->getNeighborsWithDist(agentLocs[step][a->id], agentOrientations[step][a->id]);

    std::sort(neighbors.begin(), neighbors.end(), [this, &a, &b, step](const std::pair<int, int>& n1, const std::pair<int, int>& n2) {
        // if (plannerMaputils->deadEndMap[n1.first] == MapUtils::DEADLOC && a->getGoal() != n1.first) { return false; }   // this is removed, because we want to allow agents to enter deadlocks deeper

        if (n1.second == n2.second) {
            return reservations[step][n1.first] == -1;
        }
        return n1.second < n2.second;
    });

    for (const auto& neighbor : neighbors) {

        if (deadLockLoop && neighbor.first == agentLocs[step][a->id]) { continue; }  // do not stay if deadLockLoop

        if (reservations[step+1][neighbor.first] != -1) { continue; }  // e helyett van a retry
        // if (reservations[step+1][neighbor.first] != -1) { 
        //     if (retry[step][a->id] < maxRetry && a->p > agentsById[reservations[step+1][neighbor.first]]->p) {  // lower priority waits
        //         retry[step][a->id]++;
        //         break;
        //     } 
        //     else {
        //         retry[step][a->id] = 0;
        //         continue;
        //     }
        // }
        // else { retry[step][a->id] = 0; } 

        if (b != nullptr && reservations[step][neighbor.first] == b->id) { continue; }

        agentNextLocs[step][a->id] = neighbor.first;
        reservations[step+1][neighbor.first] = a->id;

        int otherAgent {reservations[step][neighbor.first]};

        if (noLoop) {   // avoid pushing in a loop version
            if (otherAgent != -1 && root == otherAgent) { // there is a loop, avoid it
                deadLockLoop = true;
                agentNextLocs[step][a->id] = -1;
                reservations[step+1][neighbor.first] = -1;
                // cout << "!!!!!!!!!!!!!!!!!!!!!!!!!               loop with root "<< root << " otherAgent " <<  otherAgent << endl;
                continue; 
            }
        }

        if (otherAgent != -1 && agentNextLocs[step][otherAgent] == -1) {
            if (noLoop) {   // avoid pushing in a loop
                if (root == -1) {  // we are the root
                    if (getNextLoc(agentsById[otherAgent], a, step, a->id, deadLockLoop) == false) { 
                        continue; 
                    }
                } else {   // we are pushed by the root
                    if (getNextLoc(agentsById[otherAgent], a, step, root, deadLockLoop) == false) { 
                        continue; 
                    }
                }
            } else {  // the standard pibt
                if (getNextLoc(agentsById[otherAgent], a, step, -1, deadLockLoop) == false) { 
                    // nextReservations[neighbor.first] = -1;   // azt hittem, hogy ezt vissza kellene venni, de nem, mert az otherAgent oda betette a várakozását és azt törölnénk ki
                    continue; 
                }
            } 
        }

        return true;
    }

    agentNextLocs[step][a->id] = agentLocs[step][a->id];
    reservations[step+1][agentNextLocs[step][a->id]] = a->id;
    return false;
}

Action PIBTSimu::getNextAction(std::vector<Action>& actions, std::vector<bool>& visited, Agent* const a, int step) {
    if (agentNextLocs[step][a->id] == -1) { return Action::W; }
    Action action;
    int dir;
    int diff {agentNextLocs[step][a->id] - agentLocs[step][a->id]};
    
    if (diff == 0) {
        return Action::W;    // we have to stay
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

    if (agentOrientations[step][a->id] == dir) {  // we have to move and we face the right direction, so have to do forward movement if possible
        int otherAgent {reservations[step][agentNextLocs[step][a->id]]};
        assert(otherAgent != a->id);

        if (otherAgent != -1 && actions[otherAgent] == Action::NA && visited[otherAgent] == false) { // another agent is at our target, the other agent has not been visited
            visited[a->id] = true;                                                           // we are now visited
            actions[otherAgent] = getNextAction(actions, visited, agentsById[otherAgent], step);    // ask the other agent to decide (*)
            action = reservations[step+1][agentNextLocs[step][a->id]] == a->id ? Action::FW : Action::W;       // if the other agent does not remain at our target, then we can move, otherwise wait
        }
        else if (otherAgent != -1 && actions[otherAgent] == Action::NA && visited[otherAgent] == true) {  // there is a circle and other agent wants to move to our place and asks us to decide, see (*), so we can all go forward
            action = Action::FW;   // we are in front of the other agent !
        }
        else if (otherAgent != -1 && actions[otherAgent] != Action::FW) {   // the other agent has already decided to stay (either wait or rotate)
            action = Action::W;
        }
        else {
            action = Action::FW;  // our target is free or the other agent has already decided to move forward (in the later case we are behind the other agent !)
        }
    }
    else {   // we have to rotate
        int incr {dir - agentOrientations[step][a->id]};
        if (incr == 1 || incr == -3 || incr == 2 || incr == -2) {
            action = Action::CR;
        }
        else if (incr == -1 || incr == 3) {
            action = Action::CCR;
        }
    }

    if (action != Action::FW) {
        if (reservations[step+1][agentNextLocs[step][a->id]] == a->id) {
            reservations[step+1][agentNextLocs[step][a->id]] = -1;
        }
        reservations[step+1][agentLocs[step][a->id]] = a->id;
    }

    return action;
}

void PIBTSimu::calculateGoalDistances() {
    std::vector<std::thread> threads;
    int remaining {remainingAgents};
    int from {0};
    int to;

    // for (int j {0}; j < env->num_of_agents ; ++j) {
    //     if (agents[j]->isNewGoal()) {
    //         agents[j]->setGoal(); 
    //     }
    //     agents[j]->calculateNeighborDists();
    // }

    for (int i {0}; i < threadCnt; ++i) {
        to = from + agentsPerThread + (remaining-- > 0 ? 1 : 0);

        threads.emplace_back([this, from, to]() {
            for (int j {from}; j < to; ++j) {
                if (agents[j]->isNewGoal()) {
                    agents[j]->setGoal(); 
                }

                agents[j]->calculateNeighborDists();
            }
        });

        from = to;
    }

    for (auto t = threads.begin(); t != threads.end(); ++t) {
        t->join();
    }
}

void PIBTSimu::setMaputils(MapUtils* schMaputils, MapUtils* ordMaputils, MapUtils* planMaputils) {
    schedulerMaputils = schMaputils;
    orderMaputils = ordMaputils;
    plannerMaputils = planMaputils;
} 

bool PIBTSimu::bagA(int loc) {   // bottom right corner
    int row = loc/env->cols;
    int col = loc%env->cols;
    if ((col > 30 && row > 15) ||
        (col > 24 && row > 21) || 
        (col > 17 && row > 27)) { return true; } 
    return false;
} 

bool PIBTSimu::bagAIn(int step, std::vector<std::vector<int>> &reservations) {
    if ((reservations[step][1009] != -1 && bagA(agentsById[reservations[step][1009]]->getGoal())) ||
        (reservations[step][1010] != -1 && bagA(agentsById[reservations[step][1010]]->getGoal())) || 
        (reservations[step][1011] != -1 && bagA(agentsById[reservations[step][1011]]->getGoal())) || 
        (reservations[step][1012] != -1 && bagA(agentsById[reservations[step][1012]]->getGoal())) || 
        (reservations[step][1013] != -1 && bagA(agentsById[reservations[step][1013]]->getGoal())) ) { return true; } 
    return false;
} 

bool PIBTSimu::bagAOut(int step, std::vector<std::vector<int>> &reservations) {
    if ((reservations[step][1014] != -1 && !bagA(agentsById[reservations[step][1014]]->getGoal())) ||
        (reservations[step][1010] != -1 && !bagA(agentsById[reservations[step][1010]]->getGoal())) || 
        (reservations[step][1011] != -1 && !bagA(agentsById[reservations[step][1011]]->getGoal())) || 
        (reservations[step][1012] != -1 && !bagA(agentsById[reservations[step][1012]]->getGoal())) || 
        (reservations[step][1013] != -1 && !bagA(agentsById[reservations[step][1013]]->getGoal())) ) { return true; } 
    return false;
} 

bool PIBTSimu::bagB(int loc) {
    return false;
} 

bool PIBTSimu::bagC(int loc) {
    return false;
} 

bool PIBTSimu::roomFirstThird(int location) {
    if (orderMaputils->areaMap[location] == 4 ||
        orderMaputils->areaMap[location] == 8 || 
        orderMaputils->areaMap[location] == 12 || 
        orderMaputils->areaMap[location] == 13 ) { return true; } 
    else { return false; }
} 

