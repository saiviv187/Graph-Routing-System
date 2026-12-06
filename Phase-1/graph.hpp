#ifndef GRAPH_HPP
#define GRAPH_HPP

// Standard
#include <vector>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <optional>
#include <mutex>
#include <queue> 
#include <queue>
#include <limits>
#include <cmath>
#include <algorithm>
#include <stdexcept>

static constexpr double DAY_SECONDS = 24.0 * 3600.0;
static constexpr double SLOT_SECONDS = 15.0 * 60.0; // 15-minute slots => 96 per day
// JSON (single-header nlohmann)
#include "nlohmann/json.hpp"
using json = nlohmann::json;

/**
 * graph.hpp
 *
 * Node / Edge / Graph declarations for Phase-1 routing system.
 *
 * Features:
 *  - Load graph from JSON (nodes, edges, speed_profile)
 *  - Dynamic updates: remove_edge, modify_edge
 *  - Shortest-path queries (distance or time) with constraints
 *  - KNN (euclidean) by POI type
 *  - Slot-aware edge travel time integration across 15-min speed_profile slots
 *  - Optional travel-time memoization cache to speed repeated calculations
 *
 * Assumptions:
 *  - speed_profile entries are in meters/second (m/s)
 *  - speed_profile index mapping: 96 slots of 15 minutes each (default), but code uses profile.size()
 */

 // Forward helpers defined in graph.cpp but used across split .cpp files
json edge_to_json(const struct Edge &e);
struct Edge edge_from_json(const json &j);
void apply_patch_to_edge(struct Edge &e, const json &patch);
std::string to_lower_copy(const std::string &s);



struct Node {
    int id = -1;
    double lat = 0.0;
    double lon = 0.0;
    std::vector<std::string> pois; // e.g., {"Restaurant", "Hospital"}
};

struct Edge {
    int id = -1;
    int u = -1;              // from node 
    int v = -1;              // to node 
    double length_m = 0.0;   // meters
    double average_time_s = 0.0; // avg travel time in seconds
    bool oneway = false;
    std::string road_type;
    std::vector<double> speed_profile; //   in m/s (optional)
    bool removed = false; // 
};

struct ShortestPathResult {
    bool possible = false;
    double cost = 0.0;           // meters if distance-mode; seconds if time-mode
    std::vector<int> path;       // node ids from source -> target
};

class Graph {
public:
    Graph() = default;
    ~Graph() = default;

    // ---------- Loading ----------
    // Build the graph from  graph.json  
    // Throws runtime_error for invalid/missing required fields.
    void load_from_json(const json &graph_json);

    // ---------- Dynamic updates ----------
    // delete an edge by id. Returns true if edge existed and was removed (or the case when already removed).
    bool remove_edge(int edge_id);

    // Modify edge attributes using a JSON patch.
    // "length", "average_time", "oneway", "road_type", "speed_profile"
    // Returns true if edge existed and was patched.
    bool modify_edge(int edge_id, const json &patch);

    // ---------- Shortest path ----------
    // Compute shortest path from source -> target.
    // mode can be either "distance" or "time"
    // departure_time_s: seconds since midnight (used in "time" mode).
    // forbidden_nodes: set of nodes to exclude
    // forbidden_road_types: set of road_type strings to exclude
    ShortestPathResult shortest_path(int source, int target,
                                     const std::string &mode = "distance",
                                     double departure_time_s = 0.0,
                                     const std::unordered_set<int> &forbidden_nodes = {},
                                     const std::unordered_set<std::string> &forbidden_road_types = {}) const;



    // ---------- KNN ----------
     std::vector<int> knn_shortest_path(double qlat, double qlon, const std::string &poi_type, int k) const;

    
    // Return up to k node ids that have the given poi_type, in increasing Euclidean distance to (qlat, qlon).
    std::vector<int> knn_euclidean(double qlat, double qlon, const std::string &poi_type, int k) const;

    // ---------- Accessors ----------
    const Node* get_node(int id) const;
    const Edge* get_edge(int id) const;
    bool has_node(int id) const;
    bool has_edge(int id) const;

    size_t node_count() const;
    size_t edge_count() const;

 
private:
    // ---------- Internal storage ----------
    std::unordered_map<int, Node> nodes_by_id;
    std::unordered_map<int, Edge> edges_by_id;

    // adjacency list
    std::unordered_map<int, std::vector<std::pair<int,int>>> adj;

    //used to restore modified edges
    std::unordered_map<int, json> archived_edges;

    // ---------- Internal helpers ----------
    // Compute travel time (seconds) for an edge starting at arrival_time_s.
    // This function is slot-aware (simulates across 15-min slots) and is cache-aware.
    double edge_travel_time_seconds(const Edge &e, double arrival_time_s) const;

    // For a given edge & mode, returns the cost to use in Dijkstra relaxations.
    double edge_weight_cost(const Edge &e, const std::string &mode, double arrival_time_s) const;

    // Rebuild adjacency list from edges_by_id (called after updates).
    void rebuild_adj();

    // Euclidean squared distance (lat/lon treated Euclidean per spec)
    static double euclidean_sq(double lat1, double lon1, double lat2, double lon2);
 
 
    // ---------- Constants ----------
    static constexpr double DAY_SECONDS = 24.0 * 3600.0;
    static constexpr double SLOT_SECONDS = 15.0 * 60.0; //
};

#endif // GRAPH_HPP
