#include "dijkstra.hpp"

Dijkstra::Node::Node()
    : g(0), visited(false), idx(-1, -1), parent(-1, -1)
    {}

Dijkstra::Open::Open()
    : g(0), idx(-1, -1)
    {}
    
Dijkstra::Open::Open(double g, Index idx)
    : g(g), idx(idx)
    {}

Dijkstra::Dijkstra(Grid & grid) // assumes the size of the grid is always the same
    : start(-1, -1), grid(grid), nodes(grid.size.i * grid.size.j), open_list()
    {
        // write the nodes' indices
        int k = 0;
        for (int i = 0; i < grid.size.i; ++i)
        {
            for (int j = 0; j < grid.size.j; ++j)
            {
                nodes[k].idx.i = i;
                nodes[k].idx.j = j;
                ++k;
            }
        }
    }

void Dijkstra::add_to_open(Node * node)
{   // sort node into the open list
    for (int n = 0; n < open_list.size(); ++n)
    {
        Open & open_node = open_list[n];
        if (open_node.g > node->g + 1e-5)
        {   // the current node in open is guaranteed to be more expensive than the node to be inserted => insert at current location            
            open_list.emplace(open_list.begin() + n, node->g, node->idx);

            return;
        }
    }
    // at this point, either open_list is empty or node->g is more expensive than all open nodes in the open list
    open_list.emplace_back(node->g, node->idx);
}

Dijkstra::Node * Dijkstra::poll_from_open()
{   
    Index & idx = open_list.front().idx; // ref is faster than copy
    int k = grid.get_key(idx);
    Node * node = &(nodes[k]);

    open_list.pop_front();

    return node;
}

Position Dijkstra::get(Position pos_badgoal, double inflation_radius, double cell_size)
{
    Index goal_idx = get(grid.pos2idx(pos_badgoal), inflation_radius, cell_size);

    return grid.idx2pos(goal_idx);
}

Index Dijkstra::get(Index idx_badgoal, double inflation_radius, double cell_size)
{
    Position bad_goal = grid.idx2pos(idx_badgoal);

    // initialise data for all nodes
    for (Node & node : nodes)
    {
        node.g = 1e5; // a reasonably large number. You can use infinity in clims as well, but clims is not included
        node.visited = false;
    }

    // set start node g cost as zero
    int k = grid.get_key(idx_badgoal);
    ROS_INFO("DIJKSTRA: starting search for free cell near goal (%f, %f)", bad_goal.x, bad_goal.y);
    Node * node = &(nodes[k]);
    node->g = 0;

    // add start node to openlist
    add_to_open(node);

    // main loop
    while (!open_list.empty())
    {
        // (1) poll node from open
        node = poll_from_open();

        // (2) check if node was visited, and mark it as visited
        if (node->visited)
        {   // if node was already visited => cheapest route already found, no point expanding this anymore
            continue; // go back to start of while loop, after checking if open list is empty
        }
        node->visited = true; // mark as visited, so the cheapest route to this node is found

        // (3) return if node is free
        if (grid.get_cell(node->idx) && node->g > 3 * 1 / cell_size * inflation_radius)
        {   // reached the goal, return the path

            Position new_goal = grid.idx2pos(node->idx);
            ROS_INFO("DIJKSTRA: found free cell (%f, %f) near goal (%f, %f)", new_goal.x, new_goal.y, bad_goal.x, bad_goal.y);

            return node->idx;
        }

        // (4) check neighbors and add them if cheaper
        bool is_cardinal = true;
        for (int dir = 0; dir < 8; ++dir)
        {   // for each neighbor in the 8 directions

            // get their index
            Index & idx_nb_relative = NB_LUT[dir];
            Index idx_nb(
                node->idx.i + idx_nb_relative.i,
                node->idx.j + idx_nb_relative.j
            );

            int factor = 1;
            
            // penalize obstacles
            /* if (!grid.cell_inflated(idx_nb))
            {
                factor = 5;
            } */

            // get the cost if accessing from node as parent
            double g_nb = node->g;
            if (is_cardinal) 
                g_nb += factor*1;
            else
                g_nb += factor*M_SQRT2;
            // the above if else can be condensed using ternary statements: g_nb += is_cardinal ? 1 : M_SQRT2;

            // compare the cost to any previous costs. If cheaper, mark the node as the parent
            int nb_k = grid.get_key(idx_nb);
            Node & nb_node = nodes[nb_k]; // use reference so changing nb_node changes nodes[k]
            if (nb_node.g > g_nb + 1e-5)
            {   // previous cost was more expensive, rewrite with current
                nb_node.g = g_nb;
                nb_node.parent = node->idx;

                // add to open
                add_to_open(&nb_node); // & a reference means getting the pointer (address) to the reference's object
            }

            // toggle is_cardinal
            is_cardinal = !is_cardinal;
        }
    }

    // clear open list
    open_list.clear();
    return Index(); // is empty if open list is empty
}
