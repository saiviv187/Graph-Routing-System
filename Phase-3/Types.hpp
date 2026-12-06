#pragma once
// Types used inside Phase3. Match names used in your posted code.

#include <vector>

struct Order3 {
    int id = -1;
    int pickup_node = -1;
    int dropoff_node = -1;
    bool priority = false;
    double price = 1.0;
    double prep_ready_time = 0.0;
    double weight = 1.0; // optional weight for objective scaling
};

struct Driver3 {
    int id = -1;
    int depot_node = 0;
    double available_time = 0.0;
};

struct Route3 {
    int driver_id = -1;
    std::vector<int> nodes;      // node ids along route, start at depot
    std::vector<int> order_ids;  // order ids (bookkeeping)
    double objective_value = 0.0;
};

struct ObjectiveWeights {
    double alpha_total_time = 1.0;
    double beta_max_time = 0.0; // not used in current impl
    double gamma_priority_pen = 10.0;
    double delta_price = 0.0;
};
