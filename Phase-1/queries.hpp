#ifndef QUERIES_HPP
#define QUERIES_HPP

#include "graph.hpp"
#include "nlohmann/json.hpp"
using json = nlohmann::json;

/**
 * QueryProcessor:
 * - Construct with Graph&
 * - process_queries(json queries_json) -> json array of outputs (one output per input event, in order)
 *
 * Supported event types (Phase-1):
 * - "remove_edge"  -> output: { "done": true } or { "done": false }
 * - "modify_edge"  -> output: { "done": true } or { "done": false }
 * - "shortest_path" -> output: per problem: { "id": <id>, "possible": true/false, "minimum_time" or "minimum_distance": value, "path": [...] }
 * - "knn" -> output: { "id": <id>, "nodes": [ ... ] }
 *
 * The processor modifies the Graph for dynamic updates as it goes.
 */

 




class QueryProcessor {
public:
    explicit QueryProcessor(Graph &graph);

    // Process the JSON queries object and returns a JSON array of outputs (in order).
    // The input json must have an "events" array as described in the spec.
    json process_queries(const json &queries_json);

private:
    Graph &G;

    // helpers to process each event type
    json handle_remove_edge(const json &event);
    json handle_modify_edge(const json &event);
    json handle_shortest_path(const json &event);
    json handle_knn(const json &event);
};

#endif // QUERIES_HPP
