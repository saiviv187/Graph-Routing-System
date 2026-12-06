#include "queries.hpp"
#include <iostream>
#include <queue>
#include <algorithm>
#include <unordered_set>

// Constructor
QueryProcessor::QueryProcessor(Graph &graph) : G(graph) {}

json QueryProcessor::process_queries(const json &queries_json) {
    json outputs = json::array();

    if (!queries_json.contains("events") || !queries_json["events"].is_array()) {
        throw std::runtime_error("queries.json must contain an 'events' array");
    }

    for (const auto &ev : queries_json["events"]) {
        if (!ev.contains("type")) {
            throw std::runtime_error("Event missing 'type' field");
        }
        std::string etype = ev.at("type").get<std::string>();
        if (etype == "remove_edge") {
            outputs.push_back(handle_remove_edge(ev));
        } else if (etype == "modify_edge") {
            outputs.push_back(handle_modify_edge(ev));
        } else if (etype == "shortest_path") {
            outputs.push_back(handle_shortest_path(ev));
        } else if (etype == "knn") {
            outputs.push_back(handle_knn(ev));
        } else {
            json o;
            o["error"] = std::string("unsupported_event_type: ") + etype;
            outputs.push_back(o);
        }
    }

    return outputs;
}

json QueryProcessor::handle_remove_edge(const json &event) {
    json out;
     //if (event.contains("id")) out["id"] = event.at("id").get<int>();
    out["id"] = event.value("id", -1);


    if (!event.contains("edge_id")) {
        out["done"] = false;
        return out;
    }
    int eid = event.at("edge_id").get<int>();
    bool ok = G.remove_edge(eid);
    out["done"] = ok;
    return out;
}


json QueryProcessor::handle_modify_edge(const json &event) {
    json out;
     //if (event.contains("id")) out["id"] = event.at("id").get<int>();
        out["id"] = event.value("id", -1);

        
    if (!event.contains("edge_id") || !event.contains("patch")) {
        out["done"] = false;
        return out;
    }
    int eid = event.at("edge_id").get<int>();
    const json &patch = event.at("patch");
    bool ok = G.modify_edge(eid, patch);
    out["done"] = ok;
    return out;
}



json QueryProcessor::handle_shortest_path(const json &event) {
    json out;
    if (!event.contains("id") || !event.contains("source") || !event.contains("target") || !event.contains("mode")) {
        out["id"] = event.value("id", -1);
        out["possible"] = false;
        return out;
    }
    int qid = event.at("id").get<int>();
    int src = event.at("source").get<int>();
    int tgt = event.at("target").get<int>();
    std::string mode = event.at("mode").get<std::string>();

    double departure_time_s = 0.0;
    if (event.contains("departure_time_s")) departure_time_s = event.at("departure_time_s").get<double>();

    std::unordered_set<int> forbidden_nodes;
    std::unordered_set<std::string> forbidden_road_types;
    if (event.contains("constraints")) {
        const json &c = event.at("constraints");
        if (c.contains("forbidden_nodes") && c["forbidden_nodes"].is_array()) {
            for (const auto &n : c["forbidden_nodes"]) forbidden_nodes.insert(n.get<int>());
        }
        if (c.contains("forbidden_road_types") && c["forbidden_road_types"].is_array()) {
            for (const auto &r : c["forbidden_road_types"]) forbidden_road_types.insert(r.get<std::string>());
        }
    }

    ShortestPathResult res = G.shortest_path(src, tgt, mode, departure_time_s, forbidden_nodes, forbidden_road_types);

    out["id"] = qid;
    out["possible"] = res.possible;
    if (!res.possible) {
        return out;
    }

    if (mode == "time") {
        out["minimum_time"] = res.cost;
    } else {
        out["minimum_distance"] = res.cost;
    }
    out["path"] = res.path;
    return out;
}




json QueryProcessor::handle_knn(const json &event) {
    json out;
    // Validate minimal fields
    if (!event.contains("id") || !event.contains("type") || !event.contains("query_point") || !event.contains("k") || !event.contains("metric")) {
        out["id"] = event.value("id", -1);
        out["nodes"] = json::array();
        return out;
    }
    int qid = event.at("id").get<int>();

    // read POI type robustly
    std::string poi_type;
    if (event.contains("poi_type")) {
        poi_type = event.at("poi_type").get<std::string>();
    } else if (event.contains("poi")) {
        poi_type = event.at("poi").get<std::string>();
    } else {
        poi_type = "";
    }

    // Normalize POI: lowercase then capitalize first letter (optional; match how your data is stored)
    if (!poi_type.empty()) {
        std::transform(poi_type.begin(), poi_type.end(), poi_type.begin(), ::tolower);
        poi_type[0] = std::toupper(poi_type[0]);
    }

    const json &qp = event.at("query_point");
    double qlat = qp.value("lat", 0.0);
    double qlon = qp.value("lon", 0.0);
    int k = event.at("k").get<int>();
    std::string metric = event.at("metric").get<std::string>();

    // Normalize metric to lowercase for robust comparison
    std::transform(metric.begin(), metric.end(), metric.begin(), ::tolower);

    out["id"] = qid;
    out["nodes"] = json::array();

    if (k <= 0) return out;

    if (metric == "euclidean") {
        std::vector<int> result_nodes = G.knn_euclidean(qlat, qlon, poi_type, k);
        for (int nid : result_nodes) out["nodes"].push_back(nid);
        return out;
    }

    if (metric == "shortest_path" || metric == "shortestpath" || metric == "shortest") {
        // if caller provided an explicit node_id in query_point, we could run Dijkstra from that node.
        // Current Graph::knn_shortest_path finds the nearest graph node to (qlat,qlon) itself as seed,
        // so we prefer that (matches the requirement).
        // If you prefer to use qp["node_id"] when present, you can add an overload that accepts seed node id.
        std::vector<int> result_nodes = G.knn_shortest_path(qlat, qlon, poi_type, k);
        for (int nid : result_nodes) out["nodes"].push_back(nid);
        return out;
    }

    // Unknown metric: fallback to euclidean
    std::vector<int> result_nodes = G.knn_euclidean(qlat, qlon, poi_type, k);
    for (int nid : result_nodes) out["nodes"].push_back(nid);
    return out;
}
