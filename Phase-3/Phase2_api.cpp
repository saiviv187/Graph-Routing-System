#include "Phase2_api.hpp"
#include "../Phase-2/graph.hpp"

extern Graph g_graph_phase2;   // declared in GraphGlobals_phase2.cpp

double Phase2API::approx_shortest_time(int src, int dst) {
    std::vector<std::pair<int,int>> q = { {src, dst} };
    long time_budget_ms = 5;
    double acceptable_error_pct = 0.10;
    auto res = g_graph_phase2.approx_shortest_paths_batch(q, time_budget_ms, acceptable_error_pct);
    if (res.empty()) return 1e15;
    return res[0];
}
