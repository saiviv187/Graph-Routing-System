#include "Phase1_api.hpp"
#include "../Phase-1/graph.hpp"

// Phase-1 global graph
extern Graph g_graph_phase1;   // declared in GraphGlobals_phase1.cpp

std::pair<double, std::vector<int>> Phase1API::shortest_path_time_exact(int src, int dst) {
    ShortestPathResult res =
        g_graph_phase1.shortest_path(src, dst, "time", 0.0, {}, {});
    return {res.cost, res.path};
}

void Phase1API::modify_edge(int edge_id, double new_time) {
    g_graph_phase1.modify_edge(edge_id, new_time);
}
