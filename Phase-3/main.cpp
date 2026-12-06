 #include "Phase1_api.hpp"
#include "Phase2_api.hpp"
#include "Scheduler.cpp"
#include "nlohmann/json.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include "Features.hpp"
#include "Optims.hpp"
#include "Types.hpp"

 



using json = nlohmann::json;
using namespace std;

int main(int argc, char** argv) {
    if (argc != 4) {
        cerr << "Usage: " << argv[0] << " graph.json queries.json output.json\n";
        return 1;
    }
    string graph_path = argv[1];
    string queries_path = argv[2];
    string output_path = argv[3];

    // Load files (graph used to initialize Phase1API in your implementation)
    json graph_json;
    {
        ifstream fg(graph_path);
        if (!fg) { cerr << "Cannot open graph.json\n"; return 1; }
        fg >> graph_json;
    }

    json queries_json;
    {
        ifstream fq(queries_path);
        if (!fq) { cerr << "Cannot open queries.json\n"; return 1; }
        fq >> queries_json;
    }

    // Instantiate Phase1/Phase2 wrappers (plug your implementations into these classes)
    Phase1API p1;
    Phase2API p2;

    Phase3Scheduler sched(&p1, &p2);
    sched.per_query_budget_ms = 600.0;

    json output;
    output["meta"] = queries_json.value("meta", json::object());
    output["results"] = json::array();

    for (const auto &event : queries_json["events"]) {
        int id = event.value("id", -1);
        string type = event.value("type", "");
        if (type == "phase3") {
            json q = event["query"];
            sched.load_query(q);
            auto start = chrono::steady_clock::now();
            auto routes = sched.solve();
            auto end = chrono::steady_clock::now();
            double ms = chrono::duration_cast<chrono::milliseconds>(end - start).count();

            // Format result for this event
            json res;
            res["id"] = id;
            res["processing_time_ms"] = ms;
            res["routes"] = json::array();
            double total_delivery_time = 0.0;
            for (auto &r : routes) {
                json jr;
                jr["driver_id"] = r.driver_id;
                jr["route_nodes"] = r.nodes;
                jr["order_ids"] = r.order_ids;
                jr["route_obj"] = r.objective_value;
                res["routes"].push_back(jr);
                total_delivery_time += r.objective_value;
            }
            res["metrics"] = { {"total_delivery_time_s", total_delivery_time} };
            output["results"].push_back(res);
        } else if (type == "modify_edge" || type == "remove_edge") {
            int edge_id = event.value("edge_id",-1);
            double new_time = event.value("new_time", 0.0);
            // apply to Phase1 graph
            p1.modify_edge(edge_id, new_time);
            // notify scheduler
            //sched.handle_edge_update(edge_id, new_time);
            json res; res["id"] = id; res["done"] = true;
            output["results"].push_back(res);
        } else {
            json res; res["id"] = id; res["error"] = "unhandled_event_type";
            output["results"].push_back(res);
        }
    }

    ofstream fo(output_path);
    fo << setw(2) << output << endl;
    fo.close();
    cout << "Wrote " << output_path << endl;
    return 0;
}
