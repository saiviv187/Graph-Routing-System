// phase3_scheduler.cpp
// Main Phase-3 scheduler glue that uses features & optimizers.
#include "Types.hpp"
#include "Features.hpp"
#include "Optims.hpp"
#include "Phase1_api.hpp"
#include "Phase2_api.hpp"
#include "nlohmann/json.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <unordered_map>
#include <vector>

using json = nlohmann::json;
using namespace std;
using clk = chrono::steady_clock;

class Phase3Scheduler {
public:
    Phase1API *p1;
    Phase2API *p2;
    ObjectiveWeights weights;
    double per_query_budget_ms = 14000.0;

    Phase3Scheduler(Phase1API* _p1, Phase2API* _p2) : p1(_p1), p2(_p2) {}

    // Load query (convert JSON -> in-memory Orders/Drivers)
    void load_query(const json &q) {
        orders.clear(); drivers.clear(); routes.clear();
        int depot = q["fleet"]["depot_node"].get<int>();
        int ndrv = q["fleet"]["num_delievery_guys"].get<int>();
        for (int i=0;i<ndrv;++i) {
            Driver3 d; d.id = i; d.depot_node = depot; drivers.push_back(d);
            Route3 r; r.driver_id = i; r.nodes = {depot}; routes.push_back(r);
        }
        for (const auto &jo : q["orders"]) {
            Order3 o;
            o.id = jo["order_id"].get<int>();
            o.pickup_node = jo["pickup"].get<int>();
            o.dropoff_node = jo["dropoff"].get<int>();
            if (jo.contains("prep_ready")) o.prep_ready_time = jo["prep_ready"].get<double>();
            if (jo.contains("price")) o.price = jo["price"].get<double>();
            if (jo.contains("priority")) o.priority = jo["priority"].get<bool>();
            orders.push_back(o);
        }
    }

    // main solve entry
    vector<Route3> solve() {
        clk::time_point start = clk::now();
        // 1) simple clustering: round-robin
        for (size_t i=0;i<orders.size();++i) {
            int did = (int)(i % routes.size());
            routes[did].nodes.push_back(orders[i].pickup_node);
            routes[did].nodes.push_back(orders[i].dropoff_node);
            routes[did].order_ids.push_back(orders[i].id);
        }

        // 2) Fast improvement: LNS
        phase3::optims::lns_improve(routes, orders, drivers, p1, p2, 8000.0, 0.12, 6);

        // 3) SA polish
        phase3::optims::sa_optimize(routes, orders, drivers, p1, p2, 3000.0, 1.0);

        // 4) 2-opt polish
        phase3::optims::candidate_2opt_polish(routes, p1, p2, 12, 1000.0);

        // 5) final exact scoring: compute sum of completion times using Phase-1
        for (auto &r : routes) r.objective_value = compute_route_completion_sum_exact(r, orders);

        double ms = chrono::duration_cast<chrono::milliseconds>(clk::now()-start).count();
        (void)ms;
        return routes;
    }

    // compute exact sum of completion times using Phase-1 shortest paths per leg
    double compute_route_completion_sum_exact(const Route3 &r, const vector<Order3> &orders) {
        unordered_map<int,int> drop_to_order;
        for (const auto &o : orders) drop_to_order[o.dropoff_node] = o.id;
        double t = 0.0;
        double sum = 0.0;
        for (size_t i=1;i<r.nodes.size();++i) {
            int u = r.nodes[i-1], v = r.nodes[i];
            auto pr = p1->shortest_path_time_exact(u, v);
            double leg = pr.first;
            if (!isfinite(leg) || leg < 0) return 1e18;
            t += leg;
            auto it = drop_to_order.find(v);
            if (it != drop_to_order.end()) sum += t;
        }
        return sum;
    }

private:
    vector<Order3> orders;
    vector<Driver3> drivers;
    vector<Route3> routes;
};
 