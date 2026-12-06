#include "queries.hpp"
#include <chrono>
#include <iostream>

using namespace std::chrono;

QueryProcessor::QueryProcessor(Graph &graph) : G(graph) {}

std::unordered_set<int> QueryProcessor::parse_forbidden_nodes(const json &constraints) const {
    std::unordered_set<int> forb;
    if (!constraints.is_object()) return forb;
    if (constraints.contains("forbidden_nodes") && constraints["forbidden_nodes"].is_array()) {
        for (const auto &jv : constraints["forbidden_nodes"]) {
            if (jv.is_number_integer()) forb.insert(jv.get<int>());
        }
    }
    return forb;
}

std::unordered_set<std::string> QueryProcessor::parse_forbidden_road_types(const json &constraints) const {
    std::unordered_set<std::string> forb;
    if (!constraints.is_object()) return forb;
    if (constraints.contains("forbidden_road_types") && constraints["forbidden_road_types"].is_array()) {
        for (const auto &jv : constraints["forbidden_road_types"]) {
            if (jv.is_string()) {
                std::string s = jv.get<std::string>();
                forb.insert(s);
            }
        }
    }
    return forb;
}

json QueryProcessor::process_events(const json &events) {
    json results = json::array();
    if (!events.is_array()) return results;

    for (const auto &ev : events) {
        json res;
        if (ev.contains("id")) res["id"] = ev["id"];
        auto tstart = steady_clock::now();

        try {
            std::string type = ev.value("type", "");
            if (type == "k_shortest_paths") {
                int id = ev.value("id", -1);
                int source = ev.at("source").get<int>();
                int target = ev.at("target").get<int>();
                int k = ev.value("k", 1);

                std::unordered_set<int> forb_nodes;
                std::unordered_set<std::string> forb_road_types;
                if (ev.contains("constraints") && ev["constraints"].is_object()) {
                    forb_nodes = parse_forbidden_nodes(ev["constraints"]);
                    forb_road_types = parse_forbidden_road_types(ev["constraints"]);
                }

                auto paths = G.yen_k_shortest(source, target, k, forb_nodes, forb_road_types);
                res["paths"] = json::array();
                for (const auto &pr : paths) {
                    json p;
                    p["path"] = pr.first;
                    p["length"] = pr.second;
                    res["paths"].push_back(p);
                }

            } else if (type == "k_shortest_paths_heuristic") {
                int id = ev.value("id", -1);
                int source = ev.at("source").get<int>();
                int target = ev.at("target").get<int>();
                int k = ev.value("k", 2);
                double overlap_threshold = ev.value("overlap_threshold", 60.0);
                double alpha = ev.value("alpha", 12.0); // optional tuning parameter

                auto hpaths = G.heuristic_k_shortest(source, target, k, alpha, overlap_threshold);
                res["paths"] = json::array();
                for (const auto &pr : hpaths) {
                    json p;
                    p["path"] = pr.first;
                    p["length"] = pr.second;
                    res["paths"].push_back(p);
                }

            } else if (type == "approx_shortest_path") {
                int id = ev.value("id", -1);
                long time_budget_ms = ev.value("time_budget_ms", 10);
                double acceptable_error_pct = ev.value("acceptable_error_pct", 5.0);
                std::vector<std::pair<int,int>> queries;
                if (!ev.contains("queries") || !ev["queries"].is_array()) {
                    throw std::runtime_error("approx_shortest_path requests must contain a 'queries' array");
                }
                for (const auto &q : ev["queries"]) {
                    int s = q.at("source").get<int>();
                    int t = q.at("target").get<int>();
                    queries.push_back({s,t});
                }

                auto dists = G.approx_shortest_paths_batch(queries, time_budget_ms, acceptable_error_pct);
                res["distances"] = json::array();
                for (size_t i = 0; i < queries.size(); ++i) {
                    json it;
                    it["source"] = queries[i].first;
                    it["target"] = queries[i].second;
                    if (dists[i] == std::numeric_limits<double>::infinity()) it["approx_shortest_distance"] = nullptr;
                    else it["approx_shortest_distance"] = dists[i];
                    res["distances"].push_back(it);
                }

            } else if (type == "remove_edge") {
                res = handle_remove_edge(ev);
            } else if (type == "modify_edge") {
                res = handle_modify_edge(ev);
            } else {
                res["error"] = "unsupported_event_type";
            }
        } catch (const std::exception &ex) {
            res["error"] = std::string("exception: ") + ex.what();
        } catch (...) {
            res["error"] = "unknown_exception";
        }

        auto tend = steady_clock::now();
        res["processing_time"] = std::chrono::duration<double, std::milli>(tend - tstart).count();

        results.push_back(res);
    }

    return results;
}

json QueryProcessor::handle_remove_edge(const json &event) {
    json out;
    if (event.contains("id")) out["id"] = event.at("id").get<int>();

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
    if (event.contains("id")) out["id"] = event.at("id").get<int>();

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
