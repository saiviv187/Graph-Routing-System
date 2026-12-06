// main.cpp
#include "nlohmann/json.hpp"
#include "graph.hpp"
#include "queries.hpp"

#include <iostream>
#include <fstream>
#include <chrono>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>\n";
        return 1;
    }

    const std::string graph_path = argv[1];
    const std::string queries_path = argv[2];
    const std::string output_path = argv[3];

    // Load graph (by filepath)
    Graph g;
    if (!g.load_from_json(graph_path)) {
        std::cerr << "Failed to load graph from: " << graph_path << "\n";
        return 1;
    }

    // Read queries JSON
    std::ifstream qifs(queries_path);
    if (!qifs.is_open()) {
        std::cerr << "Failed to open queries file: " << queries_path << "\n";
        return 1;
    }
    json queries_json;
    try {
        qifs >> queries_json;
    } catch (const std::exception &e) {
        std::cerr << "Failed to parse queries JSON: " << e.what() << "\n";
        return 1;
    }
    qifs.close();

    // Extract meta and events
    json meta = queries_json.value("meta", json::object());
    if (!queries_json.contains("events") || !queries_json["events"].is_array()) {
        std::cerr << "queries.json must contain an array 'events'\n";
        return 1;
    }
    json events = queries_json["events"];

    // Process events all at once (preserves input order)
    QueryProcessor qp(g);
    json results_array = qp.process_events(events); // returns json array of per-event results

    // Validate return type
    if (!results_array.is_array()) {
        std::cerr << "Processor returned non-array results\n";
        return 1;
    }

     
    std::sort(results_array.begin(), results_array.end(), [](const json &a, const json &b){
        if (!a.contains("id") || !b.contains("id")) return false;
        return a["id"].get<long long>() < b["id"].get<long long>();
    });
    

    // Build final output
    json output;
    output["meta"] = meta;
    output["results"] = results_array;

    // Write to file
    std::ofstream ofs(output_path);
    if (!ofs.is_open()) {
        std::cerr << "Failed to open output file for writing: " << output_path << "\n";
        return 1;
    }
    ofs << output.dump(4) << std::endl;
    ofs.close();

    return 0;
}
