#pragma once
#include <utility>
#include <vector>

struct Phase1API {
    std::pair<double, std::vector<int>> shortest_path_time_exact(int src, int dst);
    void modify_edge(int edge_id, double new_time);
};
