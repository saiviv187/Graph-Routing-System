#include "graph.hpp"



ShortestPathResult Graph::shortest_path(int source, int target,
                                       const std::string &mode,
                                       double departure_time_s,
                                       const std::unordered_set<int> &forbidden_nodes,
                                       const std::unordered_set<std::string> &forbidden_road_types) const
{
    ShortestPathResult out;
    if (!has_node(source) || !has_node(target)) { out.possible = false; return out; }
    if (forbidden_nodes.count(source) || forbidden_nodes.count(target)) { out.possible = false; return out; }
    if (source == target) { out.possible = true; out.cost = 0.0; out.path = {source}; return out; }

    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> dist;
    std::unordered_map<int, int> parent;
    std::unordered_map<int, double> arrival_time;

    dist.reserve(nodes_by_id.size());
    arrival_time.reserve(nodes_by_id.size());
    for (const auto &p : nodes_by_id) dist[p.first] = INF;

    dist[source] = 0.0;
    arrival_time[source] = departure_time_s;

    using PQItem = std::pair<double,int>;
    struct Cmp { bool operator()(const PQItem &a, const PQItem &b) const { return a.first > b.first; } };
    std::priority_queue<PQItem, std::vector<PQItem>, Cmp> pq;
    pq.push({0.0, source});

    while (!pq.empty()) {
        auto [dcur, u] = pq.top(); pq.pop();
        if (dcur > dist[u]) continue;
        if (u == target) break;
        if (forbidden_nodes.count(u)) continue;

        auto it = adj.find(u);
        if (it == adj.end()) continue;
        for (const auto &nei : it->second) {
            int v = nei.first;
            int edge_id = nei.second;
            const auto &edge_it = edges_by_id.find(edge_id);
            if (edge_it == edges_by_id.end()) continue;
            const Edge &e = edge_it->second;
            if (e.removed) continue;
            if (forbidden_nodes.count(v)) continue;
            if (!e.road_type.empty() && forbidden_road_types.count(e.road_type)) continue;

            double cost = edge_weight_cost(e, mode, arrival_time[u]);
            if (!std::isfinite(cost) || cost < 0.0) continue;

            double nd = dcur + cost;
            double narr = arrival_time[u] + cost;
            if (nd < dist[v]) {
                dist[v] = nd;
                parent[v] = u;
                arrival_time[v] = narr;
                pq.push({nd, v});
            }
        }
    }

    if (dist[target] == INF) { out.possible = false; return out; }

    std::vector<int> path;
    for (int cur = target;;) {
        path.push_back(cur);
        if (cur == source) break;
        auto pit = parent.find(cur);
        if (pit == parent.end()) { out.possible = false; return out; }
        cur = pit->second;
    }

    std::reverse(path.begin(), path.end());
    out.possible = true;
    out.cost = dist[target];
    out.path = std::move(path);
    return out;
}
