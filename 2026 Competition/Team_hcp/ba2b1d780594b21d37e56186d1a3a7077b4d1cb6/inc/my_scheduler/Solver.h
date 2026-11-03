#ifndef __AUCTION_HPP__
#define __AUCTION_HPP__

#include <vector>
#include <string>
#include <deque>





/************************************************************************
*
*  lap.h
   version 1.0 - 21 june 1996
   author  Roy Jonker, MagicLogic Optimization Inc.

   header file for LAP
*
      pyLAPJV by Harold Cooper (hbc@mit.edu)
      2004-08-13:
          -- fixed Jonker's function declarations to actually use row, col,
             and cost types
          -- row, col, and cost now based on basic types
*
**************************************************************************/

/*************** CONSTANTS  *******************/

#define BIG 1.79769e+308 // max value for double

/*************** TYPES      *******************/

// typedef int row;
// typedef int col;
// typedef double cost;

/*************** FUNCTIONS  *******************/

// extern cost lap(int dim, cost **assigncost, col *rowsol, row *colsol, cost *u, cost *v);
            


/************************************************************************
*
*  gnrl.h
   version 1.0 - 21 june 1996
   author  Roy Jonker, MagicLogic Optimization Inc.

   header file for general stuff
*
**************************************************************************/

/*************** CONSTANTS *******************/

#if !defined TRUE
#    define TRUE 1
#endif
#if !defined FALSE
#    define FALSE 0
#endif

/*************** DATA TYPES *******************/

typedef int boolean;

/************************************************************************
*  end of 
*  lap.h
**************************************************************************/








class Solver
{
public:
Solver() {} ;
~Solver() {} ;

//template <typename T>
std::vector<int> auction(std::vector<std::vector<int> > rewards, int epsilon);
std::vector<int> nextLoc(std::vector<std::vector<std::pair<int,int>> > rewards, int epsilon, int size, std::vector<int> locations);
std::vector<int> findMinCost(std::vector<std::vector<int>> &cost); 

double lap(int dim, double **assigncost, int *rowsol, int *colsol, double *u, double *v);


private:

void print_vector(std::vector<int> &v);
void print_queue(std::deque<int> &q);
void print_matrix(std::vector<std::vector<int>> &m);
template <typename T>
std::vector<size_t> sort_indices(const std::vector<T> &v);
// template <class T>
// void print_matrix(std::vector<std::vector<T>> &m);


void labelIt(std::vector<std::vector<int>> &cost, std::vector<int> &lx); 
void addTree(int x, int prevX, std::vector<bool> &inTreeX, std::vector<int> &prev, std::vector<int> &slack, std::vector<int> &slackX,
            std::vector<int> &lx, std::vector<int> &ly, std::vector<std::vector<int>> &cost); 
void updateLabels(std::vector<bool> &inTreeX, std::vector<bool> &inTreeY, std::vector<int> &slack, std::vector<int> &lx, std::vector<int> &ly);
void augment(std::vector<std::vector<int>> &cost, int &match, std::vector<bool> &inTreeX, 
            std::vector<bool> &inTreeY, std::vector<int> &prev, std::vector<int> &xy, std::vector<int> &yx, 
            std::vector<int> &slack, std::vector<int> &slackX, std::vector<int> &lx, std::vector<int> &ly); 







};
#endif