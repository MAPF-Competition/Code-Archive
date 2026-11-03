#include <random>
#include <set>
#include <algorithm>
#include <chrono>
#include "my_scheduler/my_scheduler.h"

void MyScheduler::initialize(int preprocess_time_limit)
{
    // cout<<"schedule initialise limit" << preprocess_time_limit<<endl;
    // DefaultPlanner::init_heuristics(env);

    agentsPerThread = env->num_of_agents / threadCnt;
    remainingAgents = env->num_of_agents % threadCnt;

    if (env->map_name == "Boston_0_256.map") {city = true;} 
    if (env->map_name == "maze-32-32-2.map") {maze = true;} 
    if (env->map_name == "orz900d.map") {game = true;} 
    if (env->map_name == "random-64-64-10.map") {random = true;} 
    if (env->map_name == "room-64-64-16.map") {room = true;} 
    if (env->map_name == "scene_mp_2p_01.map") {iron = true;} 
    if (env->map_name == "warehouse_long_corridor_large.map") {whLarge = true;} 
    if (env->map_name == "warehouse_small.map") {whSmall = true;} 

    int areaDist = (env->map.size() < 2048) ? env->cols + 1 : 530;
    // int areaDist = 1;
    int orderDist = (env->map.size() < 2048) ? env->cols + 1 : 530;

    std::string filename = env->file_storage_path; 
    bool read = false;
    bool write = false;

    if (city) {
        areaDist = 4;
        orderDist = 128; 
        makespanManhattan = false; 
        agentLimit = 99; 
        maxTaskLimit = 499; 
        freeAgentsLimit = 81;
        taskLimitFactor = 10; 
    } 
    if (maze) {
        areaDist = 1; 
        orderDist = 32;
        makespanManhattan = false; 
        agentLimit = 249; 
        maxTaskLimit = 599; 
        freeAgentsLimit = 180; 
        taskLimitFactor = 10; 
    } 
    if (game) {
        areaDist = 6;
        orderDist = 64;
        makespanManhattan = false; 
        agentLimit =7;
        maxTaskLimit = 499; 
        freeAgentsLimit = 10;
        taskLimitFactor = 20; 
    } 
    if (random) {
        areaDist = 1; 
        orderDist = 64;
        makespanManhattan = false; 
        agentLimit = 249; 
        maxTaskLimit = 499; 
        freeAgentsLimit = 180; 
        taskLimitFactor = 10; 
    } 
    if (room) {
        areaDist = 1; 
        orderDist = 16;
        makespanManhattan = false; 
        agentLimit = 249; 
        maxTaskLimit = 499; 
        freeAgentsLimit = 180; 
        taskLimitFactor = 10; 
    } 
    if (iron) {
        areaDist = 27;
        filename = filename + "/complex_matrix_27.bin";
        read = true;
        write = false;
        // orderDist = 600;
        orderDist = 1912;
        makespanManhattan = false; 
        agentLimit = 14; 
        maxTaskLimit = 500; 
        freeAgentsLimit = 80;
        taskLimitFactor = 20; 
    } 
    if (whLarge) {
        if (env->num_of_agents < 6000) { 
            areaDist = 4; 
            orderDist = 500;
            makespanManhattan = false; 
            agentLimit = 199; 
            maxTaskLimit = 499; 
            freeAgentsLimit = 49;
            taskLimitFactor = 19;
        } else {
            areaDist = 4; 
            orderDist = 500;
            makespanManhattan = false; 
            agentLimit = 199; 
            maxTaskLimit = 499; 
            freeAgentsLimit = 49;
            taskLimitFactor = 19;
        }  
    } 
    if (whSmall) {
        areaDist = 1; 
        //orderDist = 57;
        orderDist = 8;
        makespanManhattan = false; 
        agentLimit = 199; 
        maxTaskLimit = 499; 
        freeAgentsLimit = 0;
        taskLimitFactor = 19;
    } 

    roomIn = false;
    rotate = 0;
    if (game) { rotate = 860; } 

    // freeAgentsLimit = 0;
    // makespanWithLoad = false;  // semelyiknél sem hozott javulást
    minPlanSteps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;

    orderMaputils->loadMapCandidates();
    orderMaputils->divideIntoAreas(orderDist, false);

    if (whSmall) { load.resize(orderMaputils->basePoints.size(),1); }

    schedulerMaputils->eraseDeadEnds();
    schedulerMaputils->loadMapCandidates();
    schedulerMaputils->divideIntoAreas(areaDist, false);
    schedulerMaputils->calculateDistanceBetweenAreas(read, write, filename);
    // schedulerMaputils->basePointLoads.resize(schedulerMaputils->basePoints.size(),0);

    for (int i {0}; i < env->num_of_agents; ++i) {
        SchAgent agent;
        agent.state = FREE;
        agent.bidder = true;
        agentsById.push_back(agent);
    }


    // schedulerMaputils->printMap();
    // exit(0);
    return;
}

void MyScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    time_limit = time_limit - 30; 
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    cout<<"schedule plan limit " << time_limit <<endl;

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    // free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    for (int i=0; i<env->new_freeagents.size(); i++) { 
        free_agents.insert(env->new_freeagents[i]);
        deassignTaskFromAgent(env->new_freeagents[i], proposed_schedule);
    } 
    // free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    for (int i=0; i<env->new_tasks.size(); i++) { 
        free_tasks.insert(env->new_tasks[i]);
        if (room || maze) { getMakespan(env->new_tasks[i]); } 
        unassigned_tasks.insert(env->new_tasks[i]);
        free_task_processed_states[env->new_tasks[i]] = false;
        free_task_makespans[env->new_tasks[i]] = -1;
    }
    // update agent states
    for (int i=0; i<agentsById.size(); i++) {
        // cout << "updating state of agent " << i << endl;
        if (agentsById[i].state == ASSIGNED && 
            schedulerMaputils->getManhattanDistance(env->system_states.at(i).location,agentsById[i].firstErrand) <= minPlanSteps + 1) { // first errand reached
                agentsById[i].state = BUSY; 
                // erase assigned only when they start the job (see task assignement below as well)
                finalizeTaskAssignmentToAgent(agentsById[i].taskId, i);
        }
        // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, alább még három helyen van hozzá tartozó kód
        // if (agentsById[i].state == BUSY && env->goal_locations[i].front().first == agentsById[i].lastErrand) { // last errand is the goal
        //     if (free_agents.size() < freeAgentsLimit ) {
        //         free_agents.insert(i);
        //         agentsById[i].bidder = true; 
        //     } 
        // } 
    } 


    // if (game) {
    //     if (env->num_of_agents - free_agents.size() > 1000) { 
    //         agentLimit = 6;
    //     } 
    //     if (free_agents.size() <= freeAgentsLimit) { 
    //         agentLimit = freeAgentsLimit;
    //     } 
    //     if (free_agents.size() >  env->num_of_agents / 2) {
    //         // if (env->system_timestep > 5090 && env->system_timestep < 6000) { 
    //         //     cout << "free_tasks.size() " << free_tasks.size() << " free_agents.size() " << free_agents.size() << endl;
    //         //     return; 
    //         // } 
    //         // if (env->system_timestep > 6090 && env->system_timestep < 7000) { 
    //         //     cout << "free_tasks.size() " << free_tasks.size() << " free_agents.size() " << free_agents.size() << endl;
    //         //     return; 
    //         // } 
    //         // if (env->system_timestep > 7090 && env->system_timestep < 8000) { 
    //         //     cout << "free_tasks.size() " << free_tasks.size() << " free_agents.size() " << free_agents.size() << endl;
    //         //     return; 
    //         // } 
    //         // if (free_agents.size() < 4001) { return; }
    //         std::vector<int> vectorOfFreeTasks;
    //         for (int t : free_tasks) { 
    //             // int col = env->task_pool[t].locations[0]%env->cols;
    //             // if (env->task_pool[t].locations.size() == 1 || 
    //             //     (env->task_pool[t].locations.size() > 1 && col < env->task_pool[t].locations[1]%env->cols)) { vectorOfFreeTasks.push_back(t); } 
    //             vectorOfFreeTasks.push_back(t);
    //         } 
    //         int taskNumber;
    //         int found = 0; 
    //         // if (env->system_timestep < 1000) { 
    //         //     if (vectorOfFreeTasks.size() > agentLimit * 2) { taskNumber = agentLimit * 2 ; } else { taskNumber = vectorOfFreeTasks.size(); } 
    //         // } else {
    //         //     if (vectorOfFreeTasks.size() > agentLimit) { taskNumber = agentLimit; } else { taskNumber = vectorOfFreeTasks.size(); } 
    //         // }  
    //         if (vectorOfFreeTasks.size() > agentLimit) { taskNumber = agentLimit; } else { taskNumber = vectorOfFreeTasks.size(); } 
    //         if (taskNumber > 0) { 
    //             std::sort(vectorOfFreeTasks.begin(), vectorOfFreeTasks.end(), [this](const int a, const int b) {
    //                 return getMakespan(a) < getMakespan(b);
    //             });
    //             for (int i=0; i < taskNumber; i++) { 
    //                 int t_id = vectorOfFreeTasks[i];
    //                 std::vector<std::pair<int,int>> costsForTask = {};
    //                 std::unordered_set<int>::iterator myit;
    //                 myit = free_agents.begin();
    //                 while (myit != free_agents.end()) {
    //                     int i = *myit;
    //                     int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
    //                     int areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
    //                     int mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
    //                     // if (env->task_pool[t_id].locations.size() == 1 || mydist < getMakespan(t_id)/(env->task_pool[t_id].locations.size() * 2)) 
    //                     //     { costsForTask.push_back(make_pair(i,mydist)); } 
    //                     costsForTask.push_back(make_pair(i,mydist));
    //                     myit++;
    //                 } 
    //                 // sort the agents by increasing makespan ( shorter are before)
    //                 std::sort(costsForTask.begin(), costsForTask.end(), [this](std::pair<int,int> p1, std::pair<int,int> p2) {
    //                     return p1.second < p2.second;
    //                 });
    //                 if (costsForTask.size() > 0) { 
    //                     found++; 
    //                     assignTaskToAgent(t_id,costsForTask[0].first, proposed_schedule );
    //                     finalizeTaskAssignmentToAgent(t_id,costsForTask[0].first);
    //                 }
    //             }
    //         } 
    //         // if (found < agentLimit/2) { 
    //         //     if (roomIn) {
    //         //         rotate = rotate + 5; 
    //         //         if (rotate > 1491) { rotate = 860; roomIn = false; } 
    //         //     } else {
    //         //         rotate = rotate - 5; 
    //         //         if (rotate < 90) { rotate = 860; roomIn = true; } 
    //         //     } 
    //         // } 
    //         cout << "free_tasks.size() " << free_tasks.size() << " free_agents.size() " << free_agents.size()  << " vectorOfFreeTasks.size() " << vectorOfFreeTasks.size() << " found " << found << "   rotate " << rotate << endl;
    //         return;
    //     } 
    // }

    // if (city) {
    //     if (env->num_of_agents - free_agents.size() > 2000) { 
    //         agentLimit = 3;
    //     } 
    //     if (free_agents.size() <= freeAgentsLimit) { 
    //         agentLimit = freeAgentsLimit;
    //     } 
    //     if (free_agents.size() >  env->num_of_agents / 2) {
    //         std::vector<int> vectorOfFreeTasks;
    //         for (int t : free_tasks) { 
    //             vectorOfFreeTasks.push_back(t);
    //         } 
    //         int taskNumber;
    //         int found = 0; 
    //         if (vectorOfFreeTasks.size() > agentLimit) { taskNumber = agentLimit; } else { taskNumber = vectorOfFreeTasks.size(); } 
    //         if (taskNumber > 0) { 
    //             std::sort(vectorOfFreeTasks.begin(), vectorOfFreeTasks.end(), [this](const int a, const int b) {
    //                 return getMakespan(a) < getMakespan(b);
    //             });
    //             for (int i=0; i < taskNumber; i++) { 
    //                 int t_id = vectorOfFreeTasks[i];
    //                 std::vector<std::pair<int,int>> costsForTask = {};
    //                 std::unordered_set<int>::iterator myit;
    //                 myit = free_agents.begin();
    //                 while (myit != free_agents.end()) {
    //                     int i = *myit;
    //                     int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
    //                     int areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
    //                     int mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
    //                     costsForTask.push_back(make_pair(i,mydist));
    //                     myit++;
    //                 } 
    //                 // sort the agents by increasing makespan ( shorter are before)
    //                 std::sort(costsForTask.begin(), costsForTask.end(), [this](std::pair<int,int> p1, std::pair<int,int> p2) {
    //                     return p1.second < p2.second;
    //                 });
    //                 if (costsForTask.size() > 0) { 
    //                     found++; 
    //                     assignTaskToAgent(t_id,costsForTask[0].first, proposed_schedule );
    //                     finalizeTaskAssignmentToAgent(t_id,costsForTask[0].first);
    //                 }
    //             }
    //         } 
    //         cout << "free_tasks.size() " << free_tasks.size() << " free_agents.size() " << free_agents.size()  << " vectorOfFreeTasks.size() " << vectorOfFreeTasks.size() << " found " << found << "   rotate " << rotate << endl;
    //         return;
    //     } 
    // }



    if (false && whLarge && free_agents.size() > 12*freeAgentsLimit/10 + 1) {    //  !!!!!!!!!****   SWITCHED OFF  ****!!!!!!!!!!!!!!!!!!!!!!!!
    // if (free_agents.size() > 200) { 
        sprint_free_tasks = free_tasks;
        sprint_unassigned_tasks = unassigned_tasks;
        int chunkN = (int)sqrt(pow(free_agents.size()/200,3));
        if (chunkN < 1) { chunkN = 1; } 
        int chunkSize = free_agents.size() / chunkN;
        std::vector<int> free_agents_vector = {};
        for (int a : free_agents) { free_agents_vector.push_back(a); }
        std::sort(free_agents_vector.begin(), free_agents_vector.end(), [this](const int a, const int b) {
            return orderMaputils->areaMap[env->curr_states.at(a).location] < orderMaputils->areaMap[env->curr_states.at(b).location];
        });
        std::vector<std::vector<int>> agentChunks;
        int agentI = 0;
        int chunkI = 0 ;
        int chunkCount = -1;
        while (agentI < free_agents.size()) {
            if (chunkI == 0) {
                agentChunks.push_back(std::vector<int>(0));
                chunkCount++; 
            } 
            agentChunks[chunkCount].push_back(free_agents_vector[agentI]);
            agentI++;
            chunkI++;
            if (chunkI == chunkSize) { chunkI = 0; } 
        } 
        std::vector<std::vector<int>> taskChunks;
        int taskChunksLength = 0; 
        for (int i = 0; i < agentChunks.size(); i++) {
            taskChunks.push_back(findOptimalAssignment(agentChunks[i],true));
            taskChunksLength++; 
            if (std::chrono::steady_clock::now() > endtime)
            {
                break;
            }
        }  

        // assign the best free task to the agent i (assuming one exists and the agent is not BUSY)
        for (int ch=0; ch<taskChunksLength; ch++) {
            for (int i=0; i<agentChunks[ch].size(); i++) {
                // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, fentebb még három helyen van hozzá tartozó kód
                // if (agentsById[currFreeAgents[a]].state != BUSY) {
                    assignTaskToAgent(taskChunks[ch][i], agentChunks[ch][i], proposed_schedule);
                    // erase assigned
                    if (free_agents.size() > freeAgentsLimit ) {                                                           //  PARAMÉTER ÁLLÍTÁS  !!!!!!!!!!!!!!!!!!!!
                        finalizeTaskAssignmentToAgent(taskChunks[ch][i], agentChunks[ch][i]);
                    }
                    // erase assigned only when they start the job (see agent updates above as well)
                // } 
            } 
        } 
    } else {

        std::vector<std::vector<int>> costs;
        std::vector<int> currFreeTasks;
        std::vector<int> vectorOfFreeTasks;
        std::vector<int> currFreeAgents;
        std::unordered_set<int>::iterator myit;
        int mycount = 0;
        int roomCount = 0;
        int mydist;
        // work only with the selected agents and the tasks that are closest to them
        // first select the agents
        bool only_unassigned = false;
        // if (random) { selected_free_agents = free_agents; }
        if (false) { selected_free_agents = free_agents; }
        else { 
            std::vector<int> free_agents_vector = {};
            for (int a : free_agents) { free_agents_vector.push_back(a); }

            // if (game) { 
            //     rotate++;
            //     if (rotate >= orderMaputils->areaMap.size()) { rotate = 0; } 
            //     std::sort(free_agents_vector.begin(), free_agents_vector.end(), [this](const int a, const int b) {
            //         int areaA = orderMaputils->areaMap[env->curr_states.at(a).location];
            //         areaA = areaA - rotate;
            //         if (areaA < 0) { areaA = orderMaputils->areaMap.size() + areaA; } 
            //         int areaB = orderMaputils->areaMap[env->curr_states.at(b).location];
            //         areaB = areaB -rotate;
            //         if (areaB < 0) { areaB = orderMaputils->areaMap.size() + areaB; } 
            //         return areaA < areaB;
            //         // return orderMaputils->areaMap[env->curr_states.at(a).location] < orderMaputils->areaMap[env->curr_states.at(b).location];
            //     });
            // }

            // if (game) { 
            //     std::sort(free_agents_vector.begin(), free_agents_vector.end(), [this](const int a, const int b) {
            //         // int distA = abs(857 - env->curr_states.at(a).location%env->cols); 
            //         int distA; 
            //         if (env->curr_states.at(a).location%env->cols < 857) { distA = 857 - env->curr_states.at(a).location%env->cols; }
            //         else { distA = env->curr_states.at(a).location%env->cols; } 
            //         // int distB = abs(857 - env->curr_states.at(b).location%env->cols); 
            //         int distB; 
            //         if (env->curr_states.at(b).location%env->cols < 857) { distB = 857 - env->curr_states.at(b).location%env->cols; }
            //         else { distB = env->curr_states.at(b).location%env->cols; } 
            //         if ( ((2*agentLimit*(env->system_timestep/env->min_planner_communication_time))/env->num_of_agents)%2 < 1) { return distA < distB; }
            //         else { return distA > distB; }
            //         // return distA < distB;
            //     });
            // } 

            // if (room) {
            //     int count = 0; 
            //     for (int i=0; i < env->num_of_agents; i++) { if (roomFirstThird(env->curr_states.at(i).location)) { count++; }  } 
            //     if (roomIn && count > 8*env->num_of_agents/10 ) { roomIn = false; } 
            //     if (!roomIn && count < 1*env->num_of_agents/15 ) { roomIn = true; } 
            // } 
            selected_free_agents.clear();

            // myit = free_agents.begin();
            // while (myit != free_agents.end())
            // {
            //     if (mycount>agentLimit) { only_unassigned = true; break; }  
            //     // if (room) {
            //     //     if (roomIn) {
            //     //         if (roomFirstThird(env->curr_states.at(*myit).location)) { only_unassigned = true; myit++; continue; } 
            //     //     } else {
            //     //         if (!roomFirstThird(env->curr_states.at(*myit).location)) { only_unassigned = true; myit++; continue; } 
            //     //     } 
            //     // } 
            //     if (game) {
            //         // if (!orzCenter(env->curr_states.at(*myit).location)) { only_unassigned = true; myit++; continue; } 
            //         if ((env->num_of_agents - free_agents.size()) > 2000) { only_unassigned = true; myit++; continue; } 
            //     } 
            //     if (room && roomFirstThird(env->curr_states.at(*myit).location)) { roomCount++; }                
            //     mycount++;
            //     selected_free_agents.insert(*myit);
            //     myit++;
            // }

            if (room) {
                for (int i=0; i<env->num_of_agents; i++) { if (roomFirstThird(env->curr_states.at(i).location)) { roomCount++; } } 
            } 
            if (maze) {
                rotate++;
                if (rotate > 2 * env->num_of_agents) { rotate = 0; }  
            } 

            for (int a : free_agents_vector) {
                if (mycount>=agentLimit) { only_unassigned = true; break; }  
                // if (game) {
                //     // if (!orzCenter(env->curr_states.at(a).location)) { only_unassigned = true; continue; } 
                //     if ((env->num_of_agents - free_agents.size()) > 3000) { only_unassigned = true; continue; } 
                // } 
                // if (city) {
                //     if (env->system_timestep < 4000) { 
                //         if (orderMaputils->areaMap[env->curr_states.at(a).location] > (env->system_timestep/1000) ) { only_unassigned = true; continue; } 
                //     } 
                // } 
                mycount++;
                selected_free_agents.insert(a);
            } 

            // if (game && selected_free_agents.size() == 0) { 
            //     selected_free_agents.clear();
            //     myit = free_agents.begin();
            //     mycount = 0;
            //     while (myit != free_agents.end())
            //     {
            //         if (mycount>agentLimit) { only_unassigned = true; break; }  
            //         selected_free_agents.insert(*myit);
            //         mycount++;
            //         myit++;
            //     }
            // }
        } 
        if (selected_free_agents.size() == 0) { return ; }
        // then select tasks for each selected agent
        //if (random) { for (int t_id : free_tasks) { currFreeTasks.push_back(t_id); } } 
        if (false) { for (int t_id : free_tasks) { currFreeTasks.push_back(t_id); } } 
        else { 
            int taskLimit = (taskLimitFactor * selected_free_agents.size()) > maxTaskLimit ? maxTaskLimit : (taskLimitFactor * selected_free_agents.size());   //   PARAMETER TO ADJUST !!!!!!!!!!!!!!!
            selected_free_tasks.clear();
            std::vector<std::vector<std::pair<int,int>>> costsForAllAgents;   
            std::vector<int> tasksToProcess = {};
            if (only_unassigned) { 
                for (int t_id : unassigned_tasks) { 
                    // // ez így hamis, ha a cat besorolás csak később történik, lásd new task feldolgozasnal    !!!!!!!!!!!!!!!!!!!  de jó :-O
                    if (room && !roomIn && catB_tasks.count(t_id) == 1) { continue; } 
                    if (room && roomIn && catA_tasks.count(t_id) == 1) { continue; } 
                    // if (maze && env->system_timestep%1000 < 500  && catA_tasks.count(t_id)) { continue; } 
                    if (maze && catA_tasks.count(t_id) == 1) { continue; } 
                    tasksToProcess.push_back(t_id); 
                } 
            }
            else { 
                for (int t_id : free_tasks) { 
                    if (room && !roomIn && catB_tasks.count(t_id) == 1) { continue; } 
                    if (room && roomIn && catA_tasks.count(t_id) == 1) { continue; } 
                    // if (maze && env->system_timestep%400 < 200  && catA_tasks.count(t_id)) { continue; } 
                    if (maze && catA_tasks.count(t_id) == 1) { continue; } 
                    tasksToProcess.push_back(t_id); 
                } 
            }
            if (maze) {
                if (env->num_of_agents > 450) {
                    if (selected_free_agents.size() > 2 * tasksToProcess.size() / 3 || rotate == 0) {
                        tasksToProcess.clear();
                        if (only_unassigned) { for (int t_id : unassigned_tasks) { tasksToProcess.push_back(t_id); } }
                        else { for (int t_id : free_tasks) { tasksToProcess.push_back(t_id); } }
                    } 
                } else {
                    if (selected_free_agents.size() > 1 * tasksToProcess.size() / 4 || rotate == 0) {
                        tasksToProcess.clear();
                        if (only_unassigned) { for (int t_id : unassigned_tasks) { tasksToProcess.push_back(t_id); } }
                        else { for (int t_id : free_tasks) { tasksToProcess.push_back(t_id); } }
                    }
                }
            }
            if (room) {
                if (selected_free_agents.size() > tasksToProcess.size() ) {                     // elfogytak a taskok, baj lenne a lap számitásnál
                    roomIn = !roomIn;
                    tasksToProcess.clear();
                    if (only_unassigned) { for (int t_id : unassigned_tasks) { tasksToProcess.push_back(t_id); } }
                    else { for (int t_id : free_tasks) { tasksToProcess.push_back(t_id); } }
                } 
                // else if ( (roomIn && (911 - roomCount) / 911 <= 3 * (2735 - (env->num_of_agents - roomCount) ) / 2735) ||      // túl sokan jöttek be,  3646/4 = 911 a first third szabad helyek száma
                //         (!roomIn && (911 - roomCount) / 911 >= 3 * (2735 - (env->num_of_agents - roomCount) ) / 2735) ) {   // túl sokan mentek ki, normálisan 1:3 az arány
                //     roomIn = !roomIn;
                //     if (only_unassigned) { for (int t_id : unassigned_tasks) { tasksToProcess.push_back(t_id); } }
                //     else { for (int t_id : free_tasks) { tasksToProcess.push_back(t_id); } }
                // } 
            } 
            myit = selected_free_agents.begin();
            while (myit != selected_free_agents.end())
            {
                int i = *myit;
                // iterate over all the tasks to find the makespan for agent i
                std::vector<std::pair<int,int>> costsForAgent;
                int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
                for (int t_id : tasksToProcess) { 
                    int areaTo;
                    // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, alább még két helyen van hozzá tartozó kód
                    // if (agentsById[i].state == BUSY) {
                    //     areaTo = schedulerMaputils->areaMap[agentsById[i].lastErrand];
                    //     dist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                    //     areaFrom = areaTo; 
                    //     areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
                    //     dist += schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                    // } else { 
                        areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
                        mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                        if (iron && (!ironBackyard(env->curr_states.at(i).location) && ironBackyard(env->task_pool[t_id].locations[0]))) { 
                            if (env->curr_states.at(i).location/env->cols < 850 && env->curr_states.at(i).location%env->cols > 1330) { mydist += 500; }
                            else { mydist += 1000; }
                        } 
                    // } 
                    mydist += getMakespan(t_id);
                    costsForAgent.push_back(make_pair(t_id,mydist));
                } 
                // sort the tasks by increasing makespan ( shorter are before)
                std::sort(costsForAgent.begin(), costsForAgent.end(), [this](std::pair<int,int> p1, std::pair<int,int> p2) {
                    return p1.second < p2.second;
                });
                costsForAllAgents.push_back(costsForAgent);
                myit++;
            }
            // select the best tasks
            for (int i = 0; i < tasksToProcess.size(); i++) {
                for (int a = 0; a < costsForAllAgents.size(); a++) {
                    if (selected_free_tasks.size() > taskLimit) { break; } 
                    selected_free_tasks.insert(costsForAllAgents[a][i].first);
                } 
                if (selected_free_tasks.size() > taskLimit) { break; } 
            } 
            // prepare the task vector
            for (int t_id : selected_free_tasks) { currFreeTasks.push_back(t_id); }
        } 
        // iterate over the _selected_ free agents to collect their costs
        int maxDist = 0;
        myit = selected_free_agents.begin();
        while (myit != selected_free_agents.end())
        {
            int i = *myit;
            std::vector<int> costsForAgent(currFreeTasks.size(),std::numeric_limits<int>::max());

            // iterate over all the unassigned selected tasks to find the makespan for agent i
            int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
            for (int t_id=0; t_id<currFreeTasks.size(); t_id++)
            {
                int areaTo;
                // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, alább még egy helyen van hozzá tartozó kód
                // if (agentsById[i].state == BUSY) {
                //     areaTo = schedulerMaputils->areaMap[agentsById[i].lastErrand];
                //     mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                //     areaFrom = areaTo; 
                //     areaTo = schedulerMaputils->areaMap[env->task_pool[currFreeTasks[t_id]].locations[0]];
                //     mydist += schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                // } else { 
                    areaTo = schedulerMaputils->areaMap[env->task_pool[currFreeTasks[t_id]].locations[0]];
                    mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
                // } 
                if (iron && (!ironBackyard(env->curr_states.at(i).location) && ironBackyard(env->task_pool[currFreeTasks[t_id]].locations[0]))) { 
                    if (env->curr_states.at(i).location/env->cols < 850 && env->curr_states.at(i).location%env->cols > 1330) { mydist += 500; }
                    else { mydist += 1000; }
                } 
                mydist += getMakespan(currFreeTasks[t_id]);
                if (mydist > maxDist) { maxDist = mydist; } 
                costsForAgent[t_id] = mydist;
            }
            currFreeAgents.push_back(i);
            costs.push_back(costsForAgent);
            myit++;
        }
        int n = currFreeTasks.size();
        int m = currFreeAgents.size();
        cout << "free_tasks.size() " << free_tasks.size() << " free_agent.size() " << free_agents.size()  << "   currFreeTasks.size() " << currFreeTasks.size() << " currFreeAgent.size() " << currFreeAgents.size() << endl;
        assert(m<=n);
        if (m > 0) {
            std::vector<int> optimalTaskAssignment(m,0);

            // // Hungarian algo version
            // //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
            // std::vector<int> costsForPaddingAgent(n,std::numeric_limits<int>::max());
            // for (int i=m; i<n; i++) { costs.push_back(costsForPaddingAgent); }
            // optimalTaskAssignment = scheduleSolver.findMinCost(costs);
            // // Hungarian algo version end

            // auction version
            // // convert cost matrix to profit matrix
            // // by multiplying each element by -1
            //     for(int i = 0; i < m; i++)
            //         for(int j = 0; j < n; j++)
            //             costs[i][j] = maxDist + 1 - costs[i][j]; 
            // optimalTaskAssignment = scheduleSolver.auction(costs,1);
            // auction version end

            // lapjv version
            // !!!!!!!!!!!!!!!!!!
            // TODO: eliminate the conversion done here by using the needed types above
            // !!!!!!!!!!!!!!!!!!
            //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
            std::vector<int> costsForPaddingAgent(n,std::numeric_limits<int>::max());
            for (int i=m; i<n; i++) { costs.push_back(costsForPaddingAgent); }
            //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  END  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
            double* u = new double[n];
            double* v = new double[n];
            int* optimalTaskAssignmentP = new int[n];
            int* optimalAgentAssignmentP = new int[n];
            double ** costMatrix;
            costMatrix = new double*[n];
            for(int i=0;i<n;i++){
                costMatrix[i]  =  new double[n];
            }
            // Assign costs to the costMatrix
            for(int i=0; i<n; ++i){
                for(int j=0; j<n; ++j){
                    costMatrix[i][j]  =  (double)costs[i][j];
                }
            }
            double totalCost = scheduleSolver.lap(n, costMatrix, optimalTaskAssignmentP, optimalAgentAssignmentP, u, v);  // Use lap algorithm to calculate the minimum total cost
            int* pointerForLoop = optimalTaskAssignmentP;
            for (int a=0; a<m; a++) { 
                optimalTaskAssignment[a] = *pointerForLoop;
                pointerForLoop++;
            }
            delete[] u;
            delete[] v;
            delete[] optimalTaskAssignmentP;
            delete[] optimalAgentAssignmentP;
            for(int i=0;i<n;i++){
                delete[] costMatrix[i];
            }
            delete[] costMatrix;
            // lapjv version end

            // assign the best free task to the agent i (assuming one exists and the agent is not BUSY)
            for (int a=0; a<m; a++) {
                // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, fentebb még három helyen van hozzá tartozó kód
                // if (agentsById[currFreeAgents[a]].state != BUSY) {
                    assert(currFreeTasks[optimalTaskAssignment[a]] < std::numeric_limits<int>::max());
                    assignTaskToAgent(currFreeTasks[optimalTaskAssignment[a]], currFreeAgents[a], proposed_schedule);
                    // erase assigned
                    if (free_agents.size() > freeAgentsLimit ) {                                                           //  PARAMÉTER ÁLLÍTÁS  !!!!!!!!!!!!!!!!!!!!
                        finalizeTaskAssignmentToAgent(currFreeTasks[optimalTaskAssignment[a]], currFreeAgents[a]);
                    }
                    // erase assigned only when they start the job (see agent updates above as well)
                // } 
            } 
        }
    } 

    #ifndef NDEBUG
    cout << "Time Usage: " <<  ((float)(clock() - start))/CLOCKS_PER_SEC <<endl;
    cout << "new free agents: " << env->new_freeagents.size() << " new tasks: "<< env->new_tasks.size() <<  endl;
    cout << "free agents: " << free_agents.size() << " free tasks: " << free_tasks.size() << endl;
    #endif
    return;
}

std::vector<int> MyScheduler::findOptimalAssignment(std::vector<int> selectedFreeAgents, bool only_unassigned) {
    std::vector<std::vector<int>> costs;
    std::vector<int> currFreeTasks;
    std::vector<int> vectorOfFreeTasks;
    std::vector<int> currFreeAgents;
    std::unordered_set<int> selectedFreeTasks;
    std::unordered_set<int>::iterator myit;
    int mydist;
    // work only with the selected agents and the tasks that are closest to them

    // then select tasks for each selected agent
    int taskLimit = (taskLimitFactor * selectedFreeAgents.size()) > maxTaskLimit ? maxTaskLimit : (taskLimitFactor * selectedFreeAgents.size());
    selectedFreeTasks.clear();
    std::vector<std::vector<std::pair<int,int>>> costsForAllAgents;   
    std::vector<int> tasksToProcess;
    if (only_unassigned) { for (int t_id : sprint_unassigned_tasks) { tasksToProcess.push_back(t_id); } }
    else { for (int t_id : sprint_free_tasks) { tasksToProcess.push_back(t_id); } }
    for (int i = 0; i < selectedFreeAgents.size(); i++) {
        // iterate over all the tasks to find the makespan for agent i
        std::vector<std::pair<int,int>> costsForAgent;
        int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
        for (int t_id : tasksToProcess) { 
            int areaTo;
            // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, alább még két helyen van hozzá tartozó kód
            // if (agentsById[i].state == BUSY) {
            //     areaTo = schedulerMaputils->areaMap[agentsById[i].lastErrand];
            //     dist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            //     areaFrom = areaTo; 
            //     areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
            //     dist += schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            // } else { 
                areaTo = schedulerMaputils->areaMap[env->task_pool[t_id].locations[0]];
                mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            // } 
            mydist += getMakespan(t_id);
            costsForAgent.push_back(make_pair(t_id,mydist));
        } 
        // sort the tasks by increasing makespan ( shorter are before)
        std::sort(costsForAgent.begin(), costsForAgent.end(), [this](std::pair<int,int> p1, std::pair<int,int> p2) {
            return p1.second < p2.second;
        });
        costsForAllAgents.push_back(costsForAgent);
        myit++;
    }
    // select the best tasks
    for (int i = 0; i < tasksToProcess.size(); i++) {
        for (int a = 0; a < costsForAllAgents.size(); a++) {
            if (selectedFreeTasks.size() > taskLimit) { break; } 
            selectedFreeTasks.insert(costsForAllAgents[a][i].first);
        } 
        if (selectedFreeTasks.size() > taskLimit) { break; } 
    } 
    // prepare the task vector from the task set
    for (int t_id : selectedFreeTasks) { currFreeTasks.push_back(t_id); }
    
    // iterate over the _selected_ free agents to collect their costs
    int maxDist = 0;
    for (int i = 0; i < selectedFreeAgents.size(); i++) {
        std::vector<int> costsForAgent(currFreeTasks.size(),std::numeric_limits<int>::max());

        // iterate over all the unassigned selected tasks to find the makespan for agent i
        int areaFrom = schedulerMaputils->areaMap[env->curr_states.at(i).location];
        for (int t_id=0; t_id<currFreeTasks.size(); t_id++)
        {
            int areaTo;
            // // ez az utolsó feladatnál felszabadítás a random esetén csak rontott, alább még egy helyen van hozzá tartozó kód
            // if (agentsById[i].state == BUSY) {
            //     areaTo = schedulerMaputils->areaMap[agentsById[i].lastErrand];
            //     mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            //     areaFrom = areaTo; 
            //     areaTo = schedulerMaputils->areaMap[env->task_pool[currFreeTasks[t_id]].locations[0]];
            //     mydist += schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            // } else { 
                areaTo = schedulerMaputils->areaMap[env->task_pool[currFreeTasks[t_id]].locations[0]];
                mydist = schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            // } 
            mydist += getMakespan(currFreeTasks[t_id]);
            if (mydist > maxDist) { maxDist = mydist; } 
            costsForAgent[t_id] = mydist;
        }
        currFreeAgents.push_back(i);
        costs.push_back(costsForAgent);
        myit++;
    }
    int n = currFreeTasks.size();
    int m = currFreeAgents.size();
    cout << "free_tasks.size() " << free_tasks.size() << " free_agent.size() " << free_agents.size()  << "   currFreeTasks.size() " << currFreeTasks.size() << " currFreeAgent.size() " << currFreeAgents.size() << endl;
    assert(m<=n);
    std::vector<int> optimalTaskAssignment(m,0);

    // // Hungarian algo version
    // //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    // std::vector<int> costsForPaddingAgent(n,std::numeric_limits<int>::max());
    // for (int i=m; i<n; i++) { costs.push_back(costsForPaddingAgent); }
    // optimalTaskAssignment = scheduleSolver.findMinCost(costs);
    // // Hungarian algo version end

    // auction version
    // // convert cost matrix to profit matrix
    // // by multiplying each element by -1
    //     for(int i = 0; i < m; i++)
    //         for(int j = 0; j < n; j++)
    //             costs[i][j] = maxDist + 1 - costs[i][j]; 
    // optimalTaskAssignment = scheduleSolver.auction(costs,1);
    // auction version end

    // lapjv version
    // !!!!!!!!!!!!!!!!!!
    // TODO: eliminate the conversion done here by using the needed types above
    // !!!!!!!!!!!!!!!!!!
    //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    std::vector<int> costsForPaddingAgent(n,std::numeric_limits<int>::max());
    for (int i=m; i<n; i++) { costs.push_back(costsForPaddingAgent); }
    //  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!  TASK PADDING  END  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    double* u = new double[n];
    double* v = new double[n];
    int* optimalTaskAssignmentP = new int[n];
    int* optimalAgentAssignmentP = new int[n];
    double ** costMatrix;
    costMatrix = new double*[n];
    for(int i=0;i<n;i++){
        costMatrix[i]  =  new double[n];
    }
    // Assign costs to the costMatrix
    for(int i=0; i<n; ++i){
        for(int j=0; j<n; ++j){
            costMatrix[i][j]  =  (double)costs[i][j];
        }
    }
    double totalCost = scheduleSolver.lap(n, costMatrix, optimalTaskAssignmentP, optimalAgentAssignmentP, u, v);  // Use lap algorithm to calculate the minimum total cost
    int* pointerForLoop = optimalTaskAssignmentP;
    for (int a=0; a<m; a++) { 
        optimalTaskAssignment[a] = currFreeTasks[*pointerForLoop];
        sprint_unassigned_tasks.erase(currFreeTasks[*pointerForLoop]);
        sprint_free_tasks.erase(currFreeTasks[*pointerForLoop]);
        pointerForLoop++;
    }
    delete[] u;
    delete[] v;
    delete[] optimalTaskAssignmentP;
    delete[] optimalAgentAssignmentP;
    for(int i=0;i<n;i++){
        delete[] costMatrix[i];
    }
    delete[] costMatrix;
    // lapjv version end

    return optimalTaskAssignment;
}

int MyScheduler::getMakespan(int t_id) {
    int dist = 0;
    int loc, c_loc;
    int loadFactor = 1;

    if (whSmall) {
        int totalLoad = 0;
        for (int i=0; i < env->task_pool[t_id].locations.size(); i++){
            totalLoad += load[orderMaputils->areaMap[env->task_pool[t_id].locations[i]]];
        }
        // loadFactor = totalLoad / env->task_pool[t_id].locations.size();
        return totalLoad;
    } 

    if (free_task_processed_states[t_id]) { return loadFactor * free_task_makespans[t_id]; } 

    if (makespanManhattan) {
        // iterate over the locations (errands) of the task to compute the makespan to finish the task
        // makespan: the time for the agent to complete all the errands of the task t_id in order
        c_loc = env->task_pool[t_id].locations[0];
        for (int i=1; i < env->task_pool[t_id].locations.size(); i++){
            loc = env->task_pool[t_id].locations[i];
            dist += schedulerMaputils->getManhattanDistance(c_loc,loc);
            c_loc = loc;
        }
    } else { 
        // iterate over the locations (errands) of the task to compute the makespan to finish the task
        // makespan: the time for the agent to complete all the errands of the task t_id in order
        c_loc = env->task_pool[t_id].locations[0];
        if (maze) {  
            if (mazeBackyard(c_loc)) { catA_tasks.insert(t_id); } 
        }
        int areaFrom {schedulerMaputils->areaMap[c_loc]};
        int areaTo;
        for (int i=1; i < env->task_pool[t_id].locations.size(); i++){
            loc = env->task_pool[t_id].locations[i];
            areaTo = schedulerMaputils->areaMap[loc];
            dist += schedulerMaputils->basePointDistances[areaFrom][areaTo].first;
            if (room) {  
                if (roomFirstThird(c_loc) && !roomFirstThird(loc)) { catA_tasks.insert(t_id); } 
                if (roomFirstThird(loc) && !roomFirstThird(c_loc)) { catB_tasks.insert(t_id); } 
            }
            if (maze) {  
                if (mazeBackyard(loc)) { catA_tasks.insert(t_id); } 
                int row = loc/env->cols;
                if (env->num_of_agents < 100) { if (row > 18) { dist += 20; } } else  { if (row > 18) { dist += 10; } }
            }
            if (iron && (!ironBackyard(c_loc) && ironBackyard(loc))) { 
                if (c_loc/env->cols < 850 && c_loc%env->cols > 1330) { dist += 500; }
                else { dist += 1000; }
            } 
            // if (city && (!bostonBackyard(c_loc) && bostonBackyard(loc))) { dist += 300; }
            if (whLarge && env->num_of_agents > 5900) { 
                // int c_row = c_loc/env->cols;
                // int c_col = c_loc%env->cols;
                // if (c_row < 4 || c_row > 135) { dist = dist + (250 - abs(c_col - 249))/2; }
                int row = loc/env->cols;
                // int col = loc%env->cols;
                // dist = dist + abs(row - c_row)/2;
                // if (row < 4) { dist += 200; }
                // if (row > 135) { dist += 150; }
                if (row < 26) { dist += 200; }
                if (row > 112) { dist += 150; }
                // dist += 2 *  abs(row - 70); 
            } 
            // dist += DefaultPlanner::get_h(env, c_loc, loc);
            c_loc = loc;
            areaFrom = areaTo;
        }
    } 

    free_task_makespans[t_id] = dist;
    free_task_processed_states[t_id] = true;

    return loadFactor * dist;
} 

void MyScheduler::eraseFreeTask(int t_id) {
    // cout << "   erasing free task " << t_id ; 
    free_tasks.erase(t_id);
    catA_tasks.erase(t_id);
    catB_tasks.erase(t_id);
    unassigned_tasks.erase(t_id);
    free_task_makespans.erase(t_id);
    free_task_processed_states.erase(t_id);
} 

void MyScheduler::assignTaskToAgent(int t_id, int a_id, std::vector<int> & proposed_schedule) {
    // cout << "   task " << t_id << " to agent " << a_id ; 
    assert(a_id >= 0 && a_id < env->num_of_agents);
    if (agentsById[a_id].taskId != -1) { 
        unassigned_tasks.insert(agentsById[a_id].taskId); 
        if (whSmall) { 
            for (int i=0; i < env->task_pool[agentsById[a_id].taskId].locations.size(); i++){
                load[orderMaputils->areaMap[env->task_pool[agentsById[a_id].taskId].locations[i]]]--;
            }
        } 
    } 
    proposed_schedule[a_id] = t_id;
    if (whSmall) { 
        for (int i=0; i < env->task_pool[t_id].locations.size(); i++){
            load[orderMaputils->areaMap[env->task_pool[t_id].locations[i]]]--;
        }
    } 
    unassigned_tasks.erase(t_id);
    agentsById[a_id].state = ASSIGNED;
    agentsById[a_id].taskId = t_id;
    agentsById[a_id].firstErrand = env->task_pool[t_id].locations.at(0);
    agentsById[a_id].lastErrand = env->task_pool[t_id].locations.back();
    agentsById[a_id].errands = env->task_pool[t_id].locations;
} 

void MyScheduler::finalizeTaskAssignmentToAgent(int t_id, int a_id) {
    assert(a_id >= 0 && a_id < env->num_of_agents);
    assert(agentsById[a_id].state = ASSIGNED && agentsById[a_id].taskId = t_id);
    agentsById[a_id].state = BUSY;
    // for (int i=0; i<agentsById[a_id].errands.size(); i++) {
    //     schedulerMaputils->basePointLoads[schedulerMaputils->areaMap[agentsById[a_id].errands[i]]]++;
    // } 
    free_tasks.erase(t_id);
    unassigned_tasks.erase(t_id);
    free_agents.erase(a_id);
} 

void MyScheduler::deassignTaskFromAgent(int a_id, std::vector<int> & proposed_schedule) {
    // cout << "   deassign task " << " from agent " << a_id << endl; 
    assert(a_id >= 0 && a_id < env->num_of_agents);
    // if (agentsById[a_id].state == ASSIGNED || agentsById[a_id].state == BUSY) {
    //     for (int i=0; i<agentsById[a_id].errands.size(); i++) {
    //         schedulerMaputils->basePointLoads[schedulerMaputils->areaMap[agentsById[a_id].errands[i]]]--;
    //     } 
    // } 
    proposed_schedule[a_id] = -1;
    free_tasks.erase(agentsById[a_id].taskId);
    catA_tasks.erase(agentsById[a_id].taskId);
    catB_tasks.erase(agentsById[a_id].taskId);
    unassigned_tasks.erase(agentsById[a_id].taskId);
    if (whSmall) { 
        for (int i=0; i < env->task_pool[agentsById[a_id].taskId].locations.size(); i++){
            load[orderMaputils->areaMap[env->task_pool[agentsById[a_id].taskId].locations[i]]]--;
        }
    } 
    agentsById[a_id].taskId = -1;
    agentsById[a_id].state = FREE;
    agentsById[a_id].bidder = true;
} 

bool MyScheduler::roomFirstThird(int location) {
    if (orderMaputils->areaMap[location] == 4 ||
        orderMaputils->areaMap[location] == 8 || 
        orderMaputils->areaMap[location] == 12 || 
        orderMaputils->areaMap[location] == 13 ) { return true; } 
    else { return false; }
} 

bool MyScheduler::ironBackyard(int location) {
    int row = location/env->cols;
    int col = location%env->cols;
    if ((col > 1664 && row < 892) ||
        (col > 1626 && row >= 892 && row < 1062) || 
        (col > 1615 && row >= 1062 && row < 1098) || 
        (col > 1606 && row >= 1098 && row < 1168) || 
        (col > 1576 && row >= 1168 && row < 1206) || 
        (col > 1567 && row >= 1206 && row < 1338) || 
        (col > 1620 && row >= 1338 && row < 1732) || 
        (col > 1616 && row >= 1732 && row < 1738) || 
        (col > 1610 && row >= 1738 && row < 1744) || 
        (col > 1604 && row >= 1744 && row < 1750) || 
        (col > 1598 && row >= 1750 && row < 1756) || 
        (col > 1592 && row >= 1756 && row < 1762) || 
        (col > 1586 && row >= 1762 && row < 1768) || 
        (col > 1400 && row >= 1768)) { return true; } 
    else { return false; }
} 

bool MyScheduler::mazeBackyard(int location) {
    int row = location/env->cols;
    int col = location%env->cols;
    if (location == 880 || location == 881 || location == 912 || location == 913 || location == 944 || location == 945 || location == 976 || location == 977 ) { return false; }
    // if (row > 2 && col == 31) { return true; }
    if (row > 15 && col == 31) { return true; }
    if (row > 21 && col > 24) { return true; }
    // if (row > 26 && col > 3) { return true; }
    if (row > 26 && col > 6) { return true; }
    // if (location == 804 || location == 805 || location == 836 || location == 837) { return true; }
    // if (location == 348 || location == 349 || location == 350 || location == 380 || location == 381 || location == 382) { return true; }
    return false;
}

bool MyScheduler::bostonBackyard(int location) {
    int row = location/env->cols;
    int col = location%env->cols;
    if (row < 82 && col > 185) { return true; }
    if (row < 73 && col > 160) { return true; }
    if (row < 63 && col > 151) { return true; }
    if (row < 52 && col > 141) { return true; }
    if (row < 42 && col > 132) { return true; }
    if (row < 13 && col > 122) { return true; }
    return false;
}

bool MyScheduler::orzCenter(int location) {
    int col = location%env->cols;
    if (col < 915 && col > 800) { return true; }
    return false;
}

void MyScheduler::setMaputils(MapUtils* schMaputils, MapUtils* ordMaputils, MapUtils* planMaputils) {
    schedulerMaputils = schMaputils;
    orderMaputils = ordMaputils;
    plannerMaputils = planMaputils;
} 

