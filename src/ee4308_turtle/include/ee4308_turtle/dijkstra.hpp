#include "ros/ros.h"
#include "grid.hpp"
#include "common.hpp"
#include <vector>
#include <deque>

#ifndef DIJKSTRA_HPP
#define DIJKSTRA_HPP

class Dijkstra
{       
    public:
        struct Node
        {
            double g;
            bool visited;
            Index idx, parent;
            Node();
        };
        struct Open
        {
            double g;
            Index idx;
            Open();
            Open(double g, Index idx);
        };
        Index start;
        Grid & grid; // REFERENCE <-- you cannot put the Planner class into containers (vectors, arrays etc.) 
        
        Dijkstra(Grid & grid);
        Index get(Index idx_badgoal, double inflation_radius, double cell_size);
        Position get(Position pos_badgoal, double inflation_radius, double cell_size);

    private:
        std::vector<Node> nodes; // keeps a record of the cheapest cost of every cell in the grid, as well as their parents
        std::deque<Open> open_list;
        Index NB_LUT[8] = {{1,0}, {1,1}, {0,1}, {-1,1}, {-1,0}, {-1,-1}, {0,-1}, {1,-1}};

        void add_to_open(Node * node);
        Node * poll_from_open();
};
#endif
