#pragma once
#include <string>
#include "nlohmann/json.hpp"
#include "graph.hpp"   // note: lowercase file name to match provided files

using json = nlohmann::json;

/*
 * QueryProcessor for Phase-2
 * - Accepts reference to Graph
 * - process_events(json events) -> json array results (per-event objects)
 * - All events are wrapped in try/catch and include processing_time in ms
 */

class QueryProcessor {
public:
    explicit QueryProcessor(Graph &graph);

    // Process the "events" array input, return a json array of per-event results
    json process_events(const json &events);

private:
    Graph &G;

    // handlers
    json handle_remove_edge(const json &event);
    json handle_modify_edge(const json &event);

    // helpers
    std::unordered_set<int> parse_forbidden_nodes(const json &constraints) const;
    std::unordered_set<std::string> parse_forbidden_road_types(const json &constraints) const;
};
