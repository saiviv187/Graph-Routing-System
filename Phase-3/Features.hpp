#pragma once
// Declarations for the features utilities used by Optims and Scheduler

#include "Types.hpp"
#include <functional>
#include <utility>
#include <vector>
#include <unordered_map>

namespace phase3 {

// prep-time penalty
double prep_time_penalty(double arrival_time, double prep_ready_time, double wait_cost_multiplier);

// surge / priority score
double surge_priority_score(const Order3 &o, const ObjectiveWeights &w);

// deterministic insertion cost and helpers
double deterministic_insertion_cost(
    const Route3 &base_route,
    const Order3 &o,
    int insert_pick_pos,
    int insert_drop_pos,
    std::function<double(int,int,double)> time_lookup,
    std::function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start);

// stochastic expected insertion cost (VIP)
double stochastic_expected_insertion_cost(
    const Route3 &base_route,
    const Order3 &o,
    int insert_pick_pos,
    int insert_drop_pos,
    int S,
    std::function<double(int,int,double)> time_lookup,
    std::function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start);

// cold start insertion best position
std::pair<int,int> cold_start_insert_best_position(
    const Route3 &route,
    const Order3 &o,
    std::function<double(int,int,double)> time_lookup,
    std::function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start,
    int stochastic_samples_for_priority,
    double wait_cost_multiplier);

// dynamic reassignment (greedy)
std::unordered_map<int, std::vector<int>> dynamic_reassign_unstarted_pickups(
    const std::vector<Order3> &unstarted_orders,
    const std::vector<Driver3> &drivers,
    std::function<double(int,int,double)> time_lookup,
    double now_time,
    bool use_hungarian_if_available);

// weighted objective increment
double compute_weighted_objective_increment(
    const Route3 &base_route,
    const Order3 &o,
    int pick_pos, int drop_pos,
    std::function<double(int,int,double)> time_lookup,
    std::function<bool(int)> is_dropoff_node,
    const ObjectiveWeights &weights,
    double depart_time_at_route_start,
    int stochastic_samples_for_priority,
    double wait_cost_multiplier);

} // namespace phase3
