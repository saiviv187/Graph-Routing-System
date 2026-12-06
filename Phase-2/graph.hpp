#pragma once

/* graph.hpp - Final Phase-2 header
 *
 * Key changes:
 *  - Added PathResult struct (distance + nodes + edge_ids).
 *  - AdjEdge carries JSON edge id (eid).
 *  - archived_edges map added to support remove/modify behaviors.
 *  - get_edge_length helper.
 *
 * NOTE: include <nlohmann/json.hpp> is not needed in this header
 * unless modify_edge had json typed in prototypes; queries/driver handle JSON.
 */

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <limits>
#include <fstream>
#include <iostream>
#include <queue>
#include <cmath>
#include <limits>
#include <algorithm>
#include <chrono>
#include <functional>
#include <cassert>
#include <nlohmann/json.hpp>

using json = nlohmann::json;
using namespace std::chrono;
static constexpr double INF = std::numeric_limits<double>::infinity();

struct Edge {
    int id;
    int u = -1, v = -1;
    double length = 0.0;        // meters
    double average_time = 0.0;  // seconds
    bool oneway = false;
    std::string road_type = "local";
    bool active = true;
};

struct Node {
    int id = -1;
    double lat = 0.0, lon = 0.0;
    std::vector<std::string> pois;
};

/* --------------------- Utilities --------------------- */
static inline uint64_t splitmix64(uint64_t x) {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}
static uint64_t path_hash(const std::vector<int>& path) {
    uint64_t h = 1469598103934665603ULL;
    for (int v : path) {
        h ^= (uint64_t)(v + 0x9e3779b97f4a7c15ULL);
        h = splitmix64(h);
    }
    return h;
}

// adjacency entry: neighbor v, JSON edge id (eid), weight w (length)
struct AdjEdge { int v; int eid; double w; };

// Path result from shortest-path routines: includes the edge ids used
struct PathResult {
    double distance = std::numeric_limits<double>::infinity();
    std::vector<int> nodes;     // node sequence
    std::vector<int> edge_ids;  // edge ids used between nodes[i] -> nodes[i+1]
};

class Graph {
public:
    Graph() = default;
    bool load_from_json(const std::string &filepath);

    int n_nodes() const;
    int n_edges() const;
    const std::vector<Node>& nodes() const;
    const std::unordered_map<int, Edge>& edges() const;

    // Dijkstra (distance) returning PathResult (distance + nodes + edge_ids)
    PathResult dijkstra_distance(int source, int target,
        const std::unordered_set<int>& forbidden_nodes = {},
        const std::unordered_set<std::string>& forbidden_road_types = {}) const;

    // A* using simple Euclidean heuristic returning PathResult
    PathResult a_star_euclidean(int source, int target,
        const std::unordered_set<int>& forbidden_nodes = {},
        const std::unordered_set<std::string>& forbidden_road_types = {},
        long time_budget_ms = 0) const;

    double euclid_meters(int a, int b) const;

    // Yen's algorithm (k shortest simple paths) - returns vector of (nodes, length)
    std::vector<std::pair<std::vector<int>, double>> yen_k_shortest(int source, int target, int K,
        const std::unordered_set<int>& forbidden_nodes = {},
        const std::unordered_set<std::string>& forbidden_road_types = {}) const;

    // Heuristic k-shortest (penalize previously-used edges)
    std::vector<std::pair<std::vector<int>, double>> heuristic_k_shortest(int source, int target, int K,
        double overlap_penalty_alpha = 12.0,
        double overlap_threshold_pct = 60.0) const;

    // Approximate batch with ALT (landmarks) and per-query time budget
    std::vector<double> approx_shortest_paths_batch(const std::vector<std::pair<int,int>>& queries,
        long time_budget_ms, double acceptable_error_pct) const;

    // Dynamic updates
    bool remove_edge(int edge_id);
    bool modify_edge(int edge_id, const nlohmann::json &patch);

private:
    int node_count = 0;
    std::vector<Node> nodes_v;
    std::unordered_map<int, Edge> edges_m;            // edge_id -> Edge
    std::vector<std::vector<AdjEdge>> adj;            // node -> list of AdjEdge
    std::unordered_map<int,int> edge_index;           // edge_id -> [0..m_edges-1] dense index
    int m_edges = 0;

    // archive for removed edges (to allow restore per spec)
    std::unordered_map<int, Edge> archived_edges;

    void build_adjacency();

    // helper to get length by JSON edge id
    double get_edge_length(int edge_id) const {
        auto it = edges_m.find(edge_id);
        return (it == edges_m.end()) ? 0.0 : it->second.length;
    }
};
