#include "graph.hpp"


namespace {
    inline int slot_index_from_time(double t_seconds) {
        long long t = static_cast<long long>(
            std::floor(std::fmod(std::fmod(t_seconds, DAY_SECONDS) + DAY_SECONDS, DAY_SECONDS))
        );
        return static_cast<int>(t / static_cast<long long>(SLOT_SECONDS));
    }
}


json edge_to_json(const Edge &e) {
        json j;
        j["id"] = e.id;
        j["u"] = e.u;
        j["v"] = e.v;
        j["length"] = e.length_m;
        j["average_time"] = e.average_time_s;
        j["oneway"] = e.oneway;
        if (!e.road_type.empty()) j["road_type"] = e.road_type;
        if (!e.speed_profile.empty()) j["speed_profile"] = e.speed_profile;
        j["removed"] = e.removed;
        return j;
    }
std::string to_lower_copy(const std::string &s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c){ return std::tolower(c); });
    return out;
}
    // helper: construct Edge from json (partial fields allowed)
Edge edge_from_json(const json &j) {
    Edge e;
    if (j.contains("id")) e.id = j.at("id").get<int>();
    if (j.contains("u")) e.u = j.at("u").get<int>();
    if (j.contains("v")) e.v = j.at("v").get<int>();
    if (j.contains("length")) e.length_m = j.at("length").get<double>();
    if (j.contains("average_time")) e.average_time_s = j.at("average_time").get<double>();
    if (j.contains("oneway")) e.oneway = j.at("oneway").get<bool>();
    if (j.contains("road_type")) e.road_type = j.at("road_type").get<std::string>();
    if (j.contains("speed_profile")) e.speed_profile = j.at("speed_profile").get<std::vector<double>>();
    if (j.contains("removed")) e.removed = j.at("removed").get<bool>();
    return e;
}

    // helper: apply patch JSON onto an existing Edge (only updates provided fields)
void apply_patch_to_edge(Edge &e, const json &patch) {
    if (patch.contains("length")) e.length_m = patch.at("length").get<double>();
    if (patch.contains("average_time")) e.average_time_s = patch.at("average_time").get<double>();
    if (patch.contains("oneway")) e.oneway = patch.at("oneway").get<bool>();
    if (patch.contains("road_type")) e.road_type = patch.at("road_type").get<std::string>();
    if (patch.contains("speed_profile")) e.speed_profile = patch.at("speed_profile").get<std::vector<double>>();
}


void Graph::load_from_json(const json &graph_json) {
    nodes_by_id.clear();
    edges_by_id.clear();
    adj.clear();
    archived_edges.clear();

    if (!graph_json.contains("nodes") || !graph_json.contains("edges")) {
        throw std::runtime_error("graph.json must contain 'nodes' and 'edges'");
    }

    for (const auto &jn : graph_json["nodes"]) {
        Node n;
        n.id = jn.at("id").get<int>();
        if (jn.contains("lat")) n.lat = jn.at("lat").get<double>();
        if (jn.contains("lon")) n.lon = jn.at("lon").get<double>();
        if (jn.contains("pois")) n.pois = jn.at("pois").get<std::vector<std::string>>();
        nodes_by_id.emplace(n.id, std::move(n));
    }

    for (const auto &je : graph_json["edges"]) {
        Edge e;
        e.id = je.at("id").get<int>();
        e.u = je.at("u").get<int>();
        e.v = je.at("v").get<int>();
        e.length_m = je.at("length").get<double>();
        if (je.contains("average_time")) e.average_time_s = je.at("average_time").get<double>();
        else e.average_time_s = (e.length_m > 0.0 ? e.length_m / 1.0 : 0.0);
        if (je.contains("oneway")) e.oneway = je.at("oneway").get<bool>();
        if (je.contains("road_type")) e.road_type = je.at("road_type").get<std::string>();
        if (je.contains("speed_profile")) e.speed_profile = je.at("speed_profile").get<std::vector<double>>();
        e.removed = false;
        edges_by_id.emplace(e.id, std::move(e));
    }

    rebuild_adj();
}

const Node* Graph::get_node(int id) const {
    auto it = nodes_by_id.find(id);
    if (it == nodes_by_id.end()) return nullptr;
    return &it->second;
}

const Edge* Graph::get_edge(int id) const {
    auto it = edges_by_id.find(id);
    if (it == edges_by_id.end()) return nullptr;
    return &it->second;
}

bool Graph::has_node(int id) const {
    return nodes_by_id.find(id) != nodes_by_id.end();
}

bool Graph::has_edge(int id) const {
    return edges_by_id.find(id) != edges_by_id.end();
}

void Graph::rebuild_adj() {
    adj.clear();
    for (const auto &p : edges_by_id) {
        const Edge &e = p.second;
        if (e.removed) continue;
        adj[e.u].push_back({e.v, e.id});
        if (!e.oneway) adj[e.v].push_back({e.u, e.id});
    }
}
double Graph::edge_travel_time_seconds(const Edge &e, double arrival_time_s) const {
    // Quick trivial cases
    if (e.length_m <= 0.0) return 0.0;
    if (e.speed_profile.empty()) {
        return e.average_time_s;
     }

    int slots = static_cast<int>(e.speed_profile.size());
     

    double remaining_dist = e.length_m;
    double current_time = arrival_time_s;
    double total_time = 0.0;

 
    // normalize seconds-since-midnight into [0, DAY_SECONDS)
    auto secs_since_midnight = [](double t) {
        double s = std::fmod(std::fmod(t, DAY_SECONDS) + DAY_SECONDS, DAY_SECONDS);
        return s;
    };

    while (remaining_dist > 1e-6) {
        
        double ssm = secs_since_midnight(current_time);
        int slot_idx_local = static_cast<int>(ssm / SLOT_SECONDS);
        int slot_idx = slot_idx_local % slots;
        double speed = e.speed_profile[slot_idx];

        // invalid or zero speed -> fallback once
        if (speed <=0.0) {
              return e.average_time_s;
         }

        double slot_end = (slot_idx_local + 1) * SLOT_SECONDS;
        double time_till_slot_end = slot_end - ssm;
        if (time_till_slot_end <= 1e-12) time_till_slot_end = SLOT_SECONDS;

        double dist_can_travel = speed * time_till_slot_end;

        if (dist_can_travel >= remaining_dist - 1e-9) {
            // can finish within this slot
            double time_needed = remaining_dist / speed;
            total_time += time_needed;
              break;
        } else {
            // move to slot end, then continue
            total_time += time_till_slot_end;
            remaining_dist -= dist_can_travel;
            current_time += time_till_slot_end;
        }
    }

    return total_time;
}

double Graph::edge_weight_cost(const Edge &e, const std::string &mode, double arrival_time_s) const {
    if (mode == "distance") return e.length_m;
    if (mode == "time") return edge_travel_time_seconds(e, arrival_time_s);
    return e.length_m;
}

double Graph::euclidean_sq(double lat1, double lon1, double lat2, double lon2) {
    double dx = lat1 - lat2;
    double dy = lon1 - lon2;
    return dx * dx + dy * dy;
}
