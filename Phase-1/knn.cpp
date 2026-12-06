#include "graph.hpp"




// --- KNN by Euclidean distance, restricted to seed node's reachable component ---
std::vector<int> Graph::knn_euclidean(double qlat, double qlon, const std::string &poi_type, int k) const {
    if (k <= 0) return {};
    struct Candidate { int id; double dsq; };

    // quick guard
    if (nodes_by_id.empty()) return {};

    // normalize query poi once
    std::string poi_lc = to_lower_copy(poi_type);

    // 1) Find nearest graph node to (qlat, qlon) --> seed node
    int seed_node = -1;
    double best_seed_dsq = std::numeric_limits<double>::infinity();
    for (const auto &p : nodes_by_id) {
        const Node &n = p.second;
        double d = euclidean_sq(n.lat, n.lon, qlat, qlon);
        if (d < best_seed_dsq) { best_seed_dsq = d; seed_node = n.id; }
    }
    if (seed_node == -1) return {};

    // 2) BFS/DFS from seed_node to collect reachable nodes (respecting removed edges)
    std::unordered_set<int> reachable;
    reachable.reserve(nodes_by_id.size());
    std::vector<int> stack;
    stack.reserve(1024);
    reachable.insert(seed_node);
    stack.push_back(seed_node);

    while (!stack.empty()) {
        int u = stack.back();
        stack.pop_back();
        auto it = adj.find(u);
        if (it == adj.end()) continue;
        for (const auto &nei : it->second) {
            int v = nei.first;
            int edge_id = nei.second;
            const auto &edge_it = edges_by_id.find(edge_id);
            if (edge_it == edges_by_id.end()) continue;
            const Edge &e = edge_it->second;
            if (e.removed) continue;               // respect removed edges
            if (reachable.find(v) == reachable.end()) {
                reachable.insert(v);
                stack.push_back(v);
            }
        }
    }

    // 3) Collect only POI candidates that are reachable from seed_node
    std::vector<Candidate> cand;
    cand.reserve(128);
    for (const auto &p : nodes_by_id) {
        const Node &n = p.second;
        if (reachable.find(n.id) == reachable.end()) continue; // restrict to same component

        bool found = false;
        for (const auto &t : n.pois) {
            if (to_lower_copy(t) == poi_lc) { found = true; break; } // case-insensitive match
        }
        if (!found) continue;

        double dsq = euclidean_sq(n.lat, n.lon, qlat, qlon);
        cand.push_back({n.id, dsq});
    }

    if (cand.empty()) return {};

    // comparator with deterministic tie-breaker and epsilon for floats
    const double EPS = 1e-9;
    auto cmp = [EPS](const Candidate &a, const Candidate &b) {
        if (std::fabs(a.dsq - b.dsq) > EPS) return a.dsq < b.dsq;
        return a.id < b.id;
    };

    // Select top-k (nth_element + stable_sort top-k)
    if ((int)cand.size() <= k) {
        std::stable_sort(cand.begin(), cand.end(), cmp);
    } else {
        std::nth_element(cand.begin(), cand.begin() + k, cand.end(), cmp);
        cand.resize(k);
        std::stable_sort(cand.begin(), cand.end(), cmp);
    }

    std::vector<int> out;
    out.reserve(cand.size());
    for (const auto &c : cand) out.push_back(c.id);
    return out;
}

// --- KNN by shortest-path distance (Dijkstra from seed node) ---
std::vector<int> Graph::knn_shortest_path(double qlat, double qlon, const std::string &poi_type, int k) const {
    if (k <= 0) return {};
    struct Candidate { int id; double dist; };

    // quick guard
    if (nodes_by_id.empty()) return {};

    // normalize query poi once
    std::string poi_lc = to_lower_copy(poi_type);

    // 1) find the nearest graph node to (qlat, qlon) -> seed
    int seed = -1;
    double best_dsq = std::numeric_limits<double>::infinity();
    for (const auto &p : nodes_by_id) {
        const Node &n = p.second;
        double d = euclidean_sq(n.lat, n.lon, qlat, qlon);
        if (d < best_dsq) { best_dsq = d; seed = n.id; }
    }
    if (seed == -1) return {};

    // 2) Dijkstra from seed using distance metric (not time)
    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> dist;
    dist.reserve(nodes_by_id.size());
    for (const auto &p : nodes_by_id) dist[p.first] = INF;
    dist[seed] = 0.0;

    using PQItem = std::pair<double,int>; // (dist, node)
    struct CmpPQ { bool operator()(const PQItem &a, const PQItem &b) const { return a.first > b.first; } };
    std::priority_queue<PQItem, std::vector<PQItem>, CmpPQ> pq;
    pq.push({0.0, seed});

    while (!pq.empty()) {
        auto [dcur, u] = pq.top(); pq.pop();
        if (dcur > dist[u]) continue;
        auto it = adj.find(u);
        if (it == adj.end()) continue;
        for (const auto &nei : it->second) {
            int v = nei.first;
            int edge_id = nei.second;
            const auto &edge_it = edges_by_id.find(edge_id);
            if (edge_it == edges_by_id.end()) continue;
            const Edge &e = edge_it->second;
            if (e.removed) continue;

            double w = edge_weight_cost(e, std::string("distance"), 0.0);
            if (!std::isfinite(w) || w < 0.0) continue;

            double nd = dcur + w;
            if (nd < dist[v]) {
                dist[v] = nd;
                pq.push({nd, v});
            }
        }
    }

    // 3) collect reachable nodes that have the POI
    std::vector<Candidate> cand;
    cand.reserve(128);
    for (const auto &p : nodes_by_id) {
        const Node &n = p.second;
        double d = dist[n.id];
        if (d == INF) continue; // unreachable from seed -> ignore

        bool found = false;
        for (const auto &t : n.pois) {
            if (to_lower_copy(t) == poi_lc) { found = true; break; } // case-insensitive match
        }
        if (!found) continue;

        cand.push_back({n.id, d});
    }

    if (cand.empty()) return {};

    // comparator with deterministic tie-breaker and EPS
    const double EPS = 1e-9;
    auto cmp = [EPS](const Candidate &a, const Candidate &b) {
        if (std::fabs(a.dist - b.dist) > EPS) return a.dist < b.dist;
        return a.id < b.id;
    };

    // select top-k (nth_element + stable_sort top-k)
    if ((int)cand.size() <= k) {
        std::stable_sort(cand.begin(), cand.end(), cmp);
    } else {
        std::nth_element(cand.begin(), cand.begin() + k, cand.end(), cmp);
        cand.resize(k);
        std::stable_sort(cand.begin(), cand.end(), cmp);
    }

    std::vector<int> out;
    out.reserve(cand.size());
    for (const auto &c : cand) out.push_back(c.id);
    return out;
}
