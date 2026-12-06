 #include "nlohmann/json.hpp"
#include "graph.hpp"
#include "queries.hpp"

#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    // Read graph JSON (first file)
    std::ifstream graph_file(argv[1]);
    if (!graph_file.is_open()) {
        std::cerr << "Failed to open graph file: " << argv[1] << std::endl;
        return 1;
    }
    json graph_json;
    graph_file >> graph_json;
    graph_file.close();

    // Build Graph using your API
    Graph g;
    g.load_from_json(graph_json);

    // Read queries (second file)
    std::ifstream queries_file(argv[2]);
    if (!queries_file.is_open()) {
        std::cerr << "Failed to open " << argv[2] << std::endl;
        return 1;
    }
    json queries_json;
    queries_file >> queries_json;
    queries_file.close();

    json meta = queries_json.value("meta", json::object());
    std::vector<json> results;
    results.reserve(queries_json["events"].size());

    // Instantiate your QueryProcessor (it takes Graph&)
    QueryProcessor qp(g);

    // Process each event individually so we can measure per-query time.
    for (const auto& query : queries_json["events"]) {
        auto start_time = std::chrono::high_resolution_clock::now();

        // Wrap single event into a temporary queries JSON and call your existing API.
        json single_q;
        single_q["meta"] = json::object();
        single_q["events"] = json::array();
        single_q["events"].push_back(query);

        // process_queries returns a JSON array of outputs (one per event).
        json outputs = qp.process_queries(single_q);

        // We expect one output corresponding to the single input event.
        json result = json::object();
        if (outputs.is_array() && !outputs.empty()) {
            result = outputs.at(0);
        } else {
            // Fallback minimal result if something unexpected returned (keeps grader format safe).
            result["error"] = "invalid_processor_output";
        }

        auto end_time = std::chrono::high_resolution_clock::now();
        result["processing_time"] = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        json ordered = json::object();
        if (result.contains("id")) {
            ordered["id"] = result["id"];
        }
        // Copy other keys in original order, skipping "id" so it stays first.
        for (auto it = result.begin(); it != result.end(); ++it) {
            const std::string key = it.key();
            if (key == "id") continue;
            ordered[key] = it.value();
        }
        results.push_back(ordered);    }

    // Write output JSON (third file)
    std::ofstream output_file(argv[3]);
    if (!output_file.is_open()) {
        std::cerr << "Failed to open output file for writing: " << argv[3] << std::endl;
        return 1;
    }
    json output;
    output["meta"] = meta;
    output["results"] = results;
    output_file << output.dump(4) << std::endl;
    output_file.close();

    return 0;
}
