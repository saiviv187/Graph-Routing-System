#pragma once
// Declarations for optimizer functions (LNS, SA, 2-opt)

#include "Types.hpp"
#include "Features.hpp"
#include <vector>
#include "Phase1_api.hpp"
#include "Phase2_api.hpp"


namespace phase3 {
namespace optims {

void lns_improve(
    std::vector<Route3> &routes,
    const std::vector<Order3> &orders,
    const std::vector<Driver3> &drivers,
     ::Phase1API *p1,
    ::Phase2API *p2,
    double time_budget_ms,
    double destroy_fraction,
    int confirmK);

void sa_optimize(
    std::vector<Route3> &routes,
    const std::vector<Order3> &orders,
    const std::vector<Driver3> &drivers,
    ::Phase1API *p1,
    ::Phase2API *p2,
    double time_budget_ms,
    double initial_temp);

void candidate_2opt_polish(
    std::vector<Route3> &routes,
    ::Phase1API *p1,
    ::Phase2API *p2,
    int candidate_list_size,
    double time_budget_ms);

} // namespace optims
} // namespace phase3
