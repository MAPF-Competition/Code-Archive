#include "Solver.h"
#include <iostream>
#include <deque>
#include <numeric>
#include <algorithm>
#include <climits>
#include <queue>


using namespace std;


void Solver::print_vector(vector<int> &v) {
    for (auto a: v) {
        cout <<a <<", ";
    }
}

void Solver::print_queue(std::deque<int> &q) {
    for (auto a: q) {
        cout <<a <<", ";
    }
}


void Solver::print_matrix(std::vector<std::vector<int>> &m) {
    for (auto row: m) {
        print_vector(row); cout<<endl;
    }
}


template <typename T>
std::vector<size_t> Solver::sort_indices(const std::vector<T> &v) {
    // initialize original index locations
    vector<size_t> idx(v.size());
    iota(idx.begin(), idx.end(), 0);

    // sort indexes based on comparing values in v
    // using std::stable_sort instead of std::sort
    // to avoid unnecessary index re-orderings
    // when v contains elements of equal values 
    stable_sort(idx.begin(), idx.end(),
    [&v](size_t i1, size_t i2) {return v[i1] > v[i2];});

  return idx;
}

// #define DEBUG

//template <class T>
std::vector<int> Solver::nextLoc(std::vector<std::vector<std::pair<int,int>> > rewards, int epsilon, int size, std::vector<int> locations) {
    // reward should be at least 1

    #ifdef DEBUG
        cout <<"Starting Auction algorithm" <<endl;
    #endif

    int n_objects = size;
    int n_agents = rewards.size();

    // Initialize data structures holding the running results
    vector<int> prices(n_objects, 0);
    vector<vector<int>> edge_prices(n_objects,vector<int>(n_objects, 0));  // smaller loc is the first index
    vector<int> object_assignments(n_objects, -1);
    vector<vector<int>> edge_assignments(n_objects,vector<int>(n_objects, -1));  // smaller loc is the first index
    vector<int> agent_assignments(n_agents,-1);
    deque<int> unassigned;
    for (int i = 0; i<n_agents; i++) {
        unassigned.push_back(i);
    }


    // Main loop running until we have no more unassigned agents
    int n_iterations = 0;
    while(unassigned.size() > 0) {
        n_iterations++;

        #ifdef DEBUG
            cout <<"iter:" <<n_iterations <<" Remaining agents: "; print_queue(unassigned); cout <<endl;
            if (n_iterations > 101) { exit(0); } 
        #endif

        // Step 1: Dequeue the first agent and calculate his rewards for the different objects
        int curr_agent = unassigned.front(); unassigned.pop_front(); //TODO: Use a real stack-based container
        vector<std::pair<int,int>> curr_rewards = rewards[curr_agent];   // <loc,reward>
        vector<std::pair<int,int>> benefits(curr_rewards.size(), make_pair(0,0));    // <loc,benefit>
        vector<std::pair<int,int>> edge_benefits(curr_rewards.size(), make_pair(0,0));    // <loc,benefit>

        // std::transform(curr_rewards.begin(), curr_rewards.end(), prices.begin(), benefits.begin(), std::minus<int>());
        for (int i=0; i<curr_rewards.size(); i++) { 
            benefits[i] = make_pair(curr_rewards[i].first , curr_rewards[i].second - prices[curr_rewards[i].first]); 
            if (curr_rewards[i].first == locations[curr_agent]) { edge_benefits[i] = make_pair(curr_rewards[i].first,0); } 
            else { 
                if (curr_rewards[i].first < locations[curr_agent])
                    { edge_benefits[i] = make_pair(curr_rewards[i].first , curr_rewards[i].second - edge_prices[curr_rewards[i].first][locations[curr_agent]]); }
                else
                    { edge_benefits[i] = make_pair(curr_rewards[i].first , curr_rewards[i].second - edge_prices[locations[curr_agent]][curr_rewards[i].first]); }
            } 
        } 

        // Step 2: Find the two objects with the highest benefit
        // vector<size_t> benefit_indices_sorted = sort_indices(benefits);
        // int highest_idx = benefit_indices_sorted[0];
        // int sec_highest_idx = 0;
        // if (benefit_indices_sorted.size() > 1) {
        //     sec_highest_idx = benefit_indices_sorted[1];
        // }
        int highest_idx = 0;
        int sec_highest_idx = -1;
        for (int i=1; i<benefits.size(); i++) { 
            if (benefits[i].second > benefits[highest_idx].second && benefits[i].second > edge_benefits[highest_idx].second) { highest_idx = i; } 
        }
        if (benefits.size() > 1) {
            for (int i=0; i<benefits.size(); i++) { 
                if (i == highest_idx) { continue; } 
                if (sec_highest_idx == -1) { sec_highest_idx = i; } 
                else { 
                    if (benefits[i].second > benefits[sec_highest_idx].second && benefits[i].second > edge_benefits[sec_highest_idx].second) { 
                        sec_highest_idx = i; 
                    } 
                }
            }
        }
        // we cannot skip negative highest benefit, because we have to assign one location to each agent  ??????????????????
        // if (benefits[highest_idx].second <= 0) {
        //     continue;  // no benefit found
        // }

        // Step 3: Find the owner of the object(s). Re-assign the new owner and enqueue the old
        int old_owner = object_assignments[benefits[highest_idx].first];    // benefits[highest_idx].first is the location of the highest
        int old_price = prices[benefits[highest_idx].first];
        int old_edge_owner = -1;
        int old_edge_price = 0;
        if (benefits[highest_idx].first < locations[curr_agent]) {  // edge is used as well
            old_edge_owner = edge_assignments[benefits[highest_idx].first][locations[curr_agent]] ;
            old_edge_price = edge_prices[benefits[highest_idx].first][locations[curr_agent]] ;
        }
        if (benefits[highest_idx].first > locations[curr_agent]) {  // edge is used as well
            old_edge_owner = edge_assignments[locations[curr_agent]][benefits[highest_idx].first];
            old_edge_price = edge_prices[locations[curr_agent]][benefits[highest_idx].first] ;
        }
        int price_delta;
        if (benefits[highest_idx].second <= 0) { // we have to assign one location to each agent
            price_delta = epsilon;
        } else{
            if (benefits.size() > 1 && benefits[sec_highest_idx].second >= 0) {
                price_delta = benefits[highest_idx].second - benefits[sec_highest_idx].second;
                if (price_delta == 0) {
                    price_delta += epsilon;
                }
            } else {
                price_delta = benefits[highest_idx].second;
            }
        }
        prices[benefits[highest_idx].first] = old_price + price_delta;
        object_assignments[benefits[highest_idx].first] = curr_agent;
        if (benefits[highest_idx].first < locations[curr_agent]) {  // edge is used as well
            edge_assignments[benefits[highest_idx].first][locations[curr_agent]] = curr_agent ;
            edge_prices[benefits[highest_idx].first][locations[curr_agent]] = old_edge_price + price_delta ;
        }
        if (benefits[highest_idx].first > locations[curr_agent]) {  // edge is used as well
            edge_assignments[locations[curr_agent]][benefits[highest_idx].first] = curr_agent;
            edge_prices[locations[curr_agent]][benefits[highest_idx].first] = old_edge_price + price_delta;
        }
        agent_assignments[curr_agent] = benefits[highest_idx].first;
        if (old_owner >= 0) {   // Dequeing old agent
            agent_assignments[old_owner] = -1;
            unassigned.push_back(old_owner);
        }
        if (old_edge_owner >= 0 && old_edge_owner != curr_agent) {   // Dequeing old edge agent
            object_assignments[agent_assignments[old_owner]] = -1;
            agent_assignments[old_edge_owner] = -1;
            unassigned.push_back(old_edge_owner);
        }
    }

    // return object_assignments;
    return agent_assignments;

}


std::vector<int> Solver::auction(std::vector<std::vector<int> > rewards, int epsilon) {
    
    #ifdef DEBUG
        cout <<"Starting Auction algorithm" <<endl;
    #endif

    int n_objects = rewards[0].size();
    int n_agents = rewards.size();

    #ifdef DEBUG
        cout <<"n_objects=" <<n_objects <<" n_agents=" <<n_agents <<endl;
    #endif

    // Initialize data structures holding the running results
    vector<int> prices(n_objects, 0);
    vector<int> object_assignments(n_objects, -1);
    vector<int> agent_assignments(n_agents,-1);
    deque<int> unassigned;
    for (int i = 0; i<n_agents; i++) {
        unassigned.push_back(i);
    }


    // Main loop running until we have no more unassigned agents
    int n_iterations = 0;
    while(unassigned.size() > 0) {
        n_iterations++;

        #ifdef DEBUG
            cout <<"iter:" <<n_iterations <<" Remaining agents: "; print_queue(unassigned); cout <<endl;
        #endif
        // Step 1: Dequeue the first agent and calculate his rewards for the different objects
        int curr_agent = unassigned.front(); unassigned.pop_front(); //TODO: Use a real stack-based container
        vector<int> curr_rewards = rewards[curr_agent];
        vector<int> benefits(n_objects, -1);
        #ifdef DEBUG
            cout << "Pick agent=" <<curr_agent <<" Rewards= "; print_vector(curr_rewards); cout<<endl;
        #endif

        std::transform(curr_rewards.begin(), curr_rewards.end(), prices.begin(), benefits.begin(), std::minus<int>());

        #ifdef DEBUG
            cout << "benefits = "; print_vector(benefits); cout <<endl;        
        #endif

        // Step 2: Find the two objects with the highest benefit
        vector<size_t> benefit_indices_sorted = sort_indices(benefits);
        int highest_idx = benefit_indices_sorted[0];
        int sec_highest_idx = 0;
        if (benefit_indices_sorted.size() > 1) {
            sec_highest_idx = benefit_indices_sorted[1];
        }
        if (benefits[highest_idx] <= 0) {
            #ifdef DEBUG
                cout << "No benefit found" <<endl;
            #endif
            continue;
        }

        #ifdef DEBUG
            cout <<"Highest: " <<highest_idx <<" Second highest:" <<sec_highest_idx <<endl;
        #endif

        // Step 3: Find the owner of the object. Re-assign the new owner and enqueue the old
        int old_owner = object_assignments[highest_idx];
        int old_price = prices[highest_idx];
        int price_delta;
        if (benefits[sec_highest_idx] >= 0 && benefit_indices_sorted.size() > 1) {
            price_delta = benefits[highest_idx] - benefits[sec_highest_idx];
            if (price_delta == 0) {
                price_delta += epsilon;
            }
        } else {
            price_delta = benefits[highest_idx];
        }
        prices[highest_idx] = old_price + price_delta;
        object_assignments[highest_idx] = curr_agent;
        agent_assignments[curr_agent] = highest_idx;
        if (old_owner >= 0) {
            #ifdef DEBUG
                cout <<"Dequeing old agent=" <<old_owner <<endl;
            #endif
            agent_assignments[old_owner] = -1;
            unassigned.push_back(old_owner);
        }

        #ifdef DEBUG
            cout <<"new price = " <<old_price+price_delta <<endl;
        #endif
    }

    // return object_assignments;
    return agent_assignments;

}






// optimal assignments
void Solver::labelIt(std::vector<std::vector<int>> &cost, std::vector<int> &lx) {
    int n = cost.size();
    for(int i = 0; i < n; i++)
        for(int j = 0; j < n; j++)
            lx[i] = max(lx[i], cost[i][j]);
}

void Solver::addTree(int x, int prevX, std::vector<bool> &inTreeX, 
    std::vector<int> &prev, std::vector<int> &slack, std::vector<int> &slackX,
    std::vector<int> &lx, std::vector<int> &ly, std::vector<std::vector<int>> &cost) {
    inTreeX[x] = true;
    prev[x] = prevX;
    for(int y = 0; y < slack.size(); y++) {
        if (lx[x] + ly[y] - cost[x][y] < slack[y]) {
            slack[y] = lx[x] + ly[y] - cost[x][y];
            slackX[y] = x;
        }
    }
}

void Solver::updateLabels(std::vector<bool> &inTreeX, std::vector<bool> &inTreeY,
    std::vector<int> &slack, std::vector<int> &lx, std::vector<int> &ly) {
    int n = slack.size();

    int delta = INT_MAX;

    for(int y = 0; y < n; y++)
        if(!inTreeY[y])
            delta = min(delta, slack[y]);

    for(int x = 0; x < n; x++)
        if(inTreeX[x])
            lx[x] -= delta;

    for(int y = 0; y < n; y++)
        if(inTreeY[y])
            ly[y] += delta;

    for(int y = 0; y < n; y++)
        if(!inTreeY[y])
            slack[y] -= delta;

}

void Solver::augment(std::vector<std::vector<int>> &cost, int &match, std::vector<bool> &inTreeX, 
    std::vector<bool> &inTreeY, std::vector<int> &prev, std::vector<int> &xy, std::vector<int> &yx, 
    std::vector<int> &slack, std::vector<int> &slackX, std::vector<int> &lx, std::vector<int> &ly) {

    // augmenting path algorithm
    int n = cost.size();

    // check if we have found a perfect matching
    if(match == n)
        return;

    int x, y, root;

    std::queue<int> q;

    // find root of tree
    for(int i = 0; i < n; i++) {

        if(xy[i] == -1) {
            q.push(root = i);
            prev[i] = -2;
            inTreeX[i] = true;
            break;
        }
    }

    // initialize slack
    for(int i = 0; i < n; i++) {
        slack[i] = lx[root] + ly[i] - cost[root][i];
        slackX[i] = root;
    }

    // BFS to find augmenting path
    while(true) {

        // building tree with BFS cycle
        while(!q.empty()) {

            // current vertex
            x = q.front();
            q.pop();

            //iterate through all edges in equality graph
            for(y = 0; y < n; y++) {
                if(lx[x] + ly[y] - cost[x][y] == 0 && !inTreeY[y]) {

                    // if y is an exposed vertex in Y
                    // found, so augmenting path exists
                    if(yx[y] == -1) {
                        x = slackX[y];
                        break;
                    } 
                    
                    // else just add y to inTreeY
                    else {
                        inTreeY[y] = true;

                        // add vertex yx[y], which is 
                        // matched with y, to the queue
                        q.push(yx[y]);

                        // add edges (x, y) and (y, yx[y]) to the tree
                        addTree(yx[y], x, inTreeX, prev, 
                            slack, slackX, lx, ly, cost);
                    }
                }
            }

            // augmenting path found
            if(y < n)
                break;
        }

        // augmenting path found
        if(y < n)
            break; 

        // else improve labeling
        updateLabels(inTreeX, inTreeY, slack, lx, ly);

        for(y = 0; y < n; y++) {

            if(!inTreeY[y] && slack[y] == 0) {

                // if y is an exposed vertex in Y
                // found, so augmenting path exists
                if(yx[y] == -1) {
                    x = slackX[y];
                    break;
                } 
                
                // else just add y to inTreeY
                else {
                    inTreeY[y] = true;

                    // add vertex yx[y], which is matched with y, to the queue
                    if(!inTreeX[yx[y]]) {
                        q.push(yx[y]);

                        // add edges (x, y) and (y, yx[y]) to the tree
                        addTree(yx[y], slackX[y], inTreeX, prev, 
                            slack, slackX, lx, ly, cost);
                    }
                }
            }
        }

        // augmenting path found
        if(y < n)
            break;
    }

    if(y < n) {

        // augmenting path found
        match++;

        // update xy and yx
        for(int cx = x, cy = y, ty; 
            cx != -2; cx = prev[cx], cy = ty) {
            ty = xy[cx];
            xy[cx] = cy;
            yx[cy] = cx;
        }

        // reset inTreeX and inTreeY
        fill(inTreeX.begin(), inTreeX.end(), false);
        fill(inTreeY.begin(), inTreeY.end(), false);

        // recall function, go to step 1 of the algorithm
        augment(cost, match, inTreeX, inTreeY, 
            prev, xy, yx, slack, slackX, lx, ly);
    }
}

std::vector<int> Solver::findMinCost(std::vector<std::vector<int>> &cost) {
    int n = cost.size();

    // convert cost matrix to profit matrix
    // by multiplying each element by -1
    for(int i = 0; i < n; i++)
        for(int j = 0; j < n; j++)
            cost[i][j] = -1 * cost[i][j]; 

    // to store the results
    int result = 0;

    // number of vertices in current matching
    int match = 0;

    vector<int> xy(n, -1), yx(n, -1), lx(n, 0);
    vector<int> ly(n, 0), slack(n), slackX(n), prev(n);

    vector<bool> inTreeX(n, false), inTreeY(n, false);

    labelIt(cost, lx);

    augment(cost, match, inTreeX, inTreeY, prev, 
        xy, yx, slack, slackX, lx, ly);

    // for(int i = 0; i < n; i++) {
    //     result += cost[i][xy[i]];
    //   	cout << "row " << i << " column " << xy[i] << endl;
    // }
    // return -1 * result;
    return xy;
}


// lap
/************************************************************************
*
*  lap.cpp
   version 1.0 - 4 September 1996
   author: Roy Jonker @ MagicLogic Optimization Inc.
   e-mail: roy_jonker@magiclogic.com

   Code for Linear Assignment Problem, according to

   "A Shortest Augmenting Path Algorithm for Dense and Sparse Linear
    Assignment Problems," Computing 38, 325-340, 1987

   by

   R. Jonker and A. Volgenant, University of Amsterdam.

*
   CHANGED 2016-05-13 by Yong Yang(yongyanglink@gmail.com) in column reduction part according to
   matlab version of LAPJV algorithm(Copyright (c) 2010, Yi Cao All rights reserved)--
   https://www.mathworks.com/matlabcentral/fileexchange/26836-lapjv-jonker-volgenant-algorithm-for-linear-assignment-problem-v3-0:
*
*************************************************************************/

// #include "lap.h"
// #include "gnrl.h"


/*This function is the jv shortest augmenting path algorithm to solve the assignment problem*/
double Solver::lap(int dim, double **assigncost, int *rowsol, int *colsol, double *u, double *v)

// input:
// dim        - problem size
// assigncost - cost matrix

// output:
// rowsol     - column assigned to row in solution
// colsol     - row assigned to column in solution
// u          - dual variables, row reduction numbers
// v          - dual variables, column reduction numbers

{
    boolean unassignedfound;
    int i, imin, numfree = 0, prvnumfree, f, i0, k, freerow, *pred, *freeunassigned;
    int j, j1, j2, endofpath, last, low, up, *collist, *matches;
    double min, h, umin, usubmin, v2, *d;

    freeunassigned = new int[dim];     // list of unassigned rows.
    collist = new int[dim];  // list of columns to be scanned in various ways.
    matches = new int[dim];  // counts how many times a row could be assigned.
    d = new double[dim];       // 'cost-distance' in augmenting path calculation.
    pred = new int[dim];     // row-predecessor of column in augmenting/alternating path.

    // init how many times a row will be assigned in the column reduction.
    for (i = 0; i < dim; i++) matches[i] = 0;

    // COLUMN REDUCTION
    for (j = dim; j--;)  // reverse order gives better results.
    {
        // find minimum cost over rows.
        min = assigncost[0][j];
        imin = 0;
        for (i = 1; i < dim; i++)
            if (assigncost[i][j] < min) {
                min = assigncost[i][j];
                imin = i;
            }
        v[j] = min;
        if (++matches[imin] == 1) {
            // init assignment if minimum row assigned for first time.
            rowsol[imin] = j;
            colsol[j] = imin;
        } else if (v[j] < v[rowsol[imin]]) {
            int j1 = rowsol[imin];
            rowsol[imin] = j;
            colsol[j] = imin;
            colsol[j1] = -1;
        } else
            colsol[j] = -1;  // row already assigned, column not assigned.
    }

    // REDUCTION TRANSFER
    for (i = 0; i < dim; i++)
        if (matches[i] == 0)  // fill list of unassigned 'free' rows.
            freeunassigned[numfree++] = i;
        else if (matches[i] == 1)  // transfer reduction from rows that are assigned once.
        {
            j1 = rowsol[i];
            min = BIG;
            for (j = 0; j < dim; j++)
                if (j != j1)
                    if (assigncost[i][j] - v[j] < min) min = assigncost[i][j] - v[j];
            v[j1] = v[j1] - min;
        }

    //   AUGMENTING ROW REDUCTION
    int loopcnt = 0;  // do-loop to be done twice.
    do {
        loopcnt++;

        //     scan all free rows.
        //     in some cases, a free row may be replaced with another one to be scanned next.
        k = 0;
        prvnumfree = numfree;
        numfree = 0;  // start list of rows still free after augmenting row reduction.
        while (k < prvnumfree) {
            i = freeunassigned[k];
            k++;

            //       find minimum and second minimum reduced cost over columns.
            umin = assigncost[i][0] - v[0];
            j1 = 0;
            usubmin = BIG;
            for (j = 1; j < dim; j++) {
                h = assigncost[i][j] - v[j];
                if (h < usubmin)
                    if (h >= umin) {
                        usubmin = h;
                        j2 = j;
                    } else {
                        usubmin = umin;
                        umin = h;
                        j2 = j1;
                        j1 = j;
                    }
            }

            i0 = colsol[j1];
            if (umin < usubmin)
                //         change the reduction of the minimum column to increase the minimum
                //         reduced cost in the row to the subminimum.
                v[j1] = v[j1] - (usubmin - umin);
            else              // minimum and subminimum equal.
                if (i0 > -1)  // minimum column j1 is assigned.
            {
                //           swap columns j1 and j2, as j2 may be unassigned.
                j1 = j2;
                i0 = colsol[j2];
            }

            //       (re-)assign i to j1, possibly de-assigning an i0.
            rowsol[i] = j1;
            colsol[j1] = i;

            if (i0 > -1)  // minimum column j1 assigned earlier.
                if (umin < usubmin)
                    //           put in current k, and go back to that k.
                    //           continue augmenting path i - j1 with i0.
                    freeunassigned[--k] = i0;
                else
                    //           no further augmenting reduction possible.
                    //           store i0 in list of free rows for next phase.
                    freeunassigned[numfree++] = i0;
        }
    } while (loopcnt < 2);  // repeat once.

    // AUGMENT SOLUTION for each free row.
    for (f = 0; f < numfree; f++) {
        freerow = freeunassigned[f];  // start row of augmenting path.

        // Dijkstra shortest path algorithm.
        // runs until unassigned column added to shortest path tree.
        for (j = dim; j--;) {
            d[j] = assigncost[freerow][j] - v[j];
            pred[j] = freerow;
            collist[j] = j;  // init column list.
        }

        low = 0;  // columns in 0..low-1 are ready, now none.
        up = 0;   // columns in low..up-1 are to be scanned for current minimum, now none.
                  // columns in up..dim-1 are to be considered later to find new minimum,
                  // at this stage the list simply contains all columns
        unassignedfound = FALSE;
        do {
            if (up == low)  // no more columns to be scanned for current minimum.
            {
                last = low - 1;

                // scan columns for up..dim-1 to find all indices for which new minimum occurs.
                // store these indices between low..up-1 (increasing up).
                min = d[collist[up++]];
                for (k = up; k < dim; k++) {
                    j = collist[k];
                    h = d[j];
                    if (h <= min) {
                        if (h < min)  // new minimum.
                        {
                            up = low;  // restart list at index low.
                            min = h;
                        }
                        // new index with same minimum, put on undex up, and extend list.
                        collist[k] = collist[up];
                        collist[up++] = j;
                    }
                }
                // check if any of the minimum columns happens to be unassigned.
                // if so, we have an augmenting path right away.
                for (k = low; k < up; k++)
                    if (colsol[collist[k]] < 0) {
                        endofpath = collist[k];
                        unassignedfound = TRUE;
                        break;
                    }
            }

            if (!unassignedfound) {
                // update 'distances' between freerow and all unscanned columns, via next scanned
                // column.
                j1 = collist[low];
                low++;
                i = colsol[j1];
                h = assigncost[i][j1] - v[j1] - min;

                for (k = up; k < dim; k++) {
                    j = collist[k];
                    v2 = assigncost[i][j] - v[j] - h;
                    if (v2 < d[j]) {
                        pred[j] = i;
                        if (v2 == min)  // new column found at same minimum value
                            if (colsol[j] < 0) {
                                // if unassigned, shortest augmenting path is complete.
                                endofpath = j;
                                unassignedfound = TRUE;
                                break;
                            }
                            // else add to list to be scanned right away.
                            else {
                                collist[k] = collist[up];
                                collist[up++] = j;
                            }
                        d[j] = v2;
                    }
                }
            }
        } while (!unassignedfound);

        // update column prices.
        for (k = last + 1; k--;) {
            j1 = collist[k];
            v[j1] = v[j1] + d[j1] - min;
        }

        // reset row and column assignments along the alternating path.
        do {
            i = pred[endofpath];
            colsol[endofpath] = i;
            j1 = endofpath;
            endofpath = rowsol[i];
            rowsol[i] = j1;
        } while (i != freerow);
    }

    // calculate optimal cost.
    double lapcost = 0;
    //  for (i = 0; i < dim; i++)
    for (i = dim; i--;) {
        j = rowsol[i];
        u[i] = assigncost[i][j] - v[j];
        lapcost = lapcost + assigncost[i][j];
    }

    // free reserved memory.
    delete[] pred;
    delete[] freeunassigned;
    delete[] collist;
    delete[] matches;
    delete[] d;
    return lapcost;
}
