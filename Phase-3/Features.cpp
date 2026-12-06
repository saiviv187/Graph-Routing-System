#include "Features.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <chrono>
#include <limits>
using namespace std;

namespace phase3 {

// prep-time penalty
double prep_time_penalty(double arrival_time, double prep_ready_time, double wait_cost_multiplier) {
    if (arrival_time >= prep_ready_time) return 0.0;
    return (prep_ready_time - arrival_time) * wait_cost_multiplier;
}

double surge_priority_score(const Order3 &o, const ObjectiveWeights &w) {
    double score = 1.0 + w.delta_price * o.price;
    if (o.priority) score *= (1.0 + w.gamma_priority_pen / 100.0);
    score *= o.weight;
    return score;
}

// helper: simulate route and sum completion times using provided time_lookup
static double simulate_completion_sum(
    const Route3 &route,
    function<double(int,int,double)> time_lookup,
    function<bool(int)> is_dropoff_node,
    double depart_time)
{
    double t = depart_time;
    double sum = 0.0;
    for (size_t i=1;i<route.nodes.size();++i) {
        int u = route.nodes[i-1], v = route.nodes[i];
        double leg = time_lookup(u,v,t);
        if (!isfinite(leg) || leg < 0) return 1e15;
        t += leg;
        if (is_dropoff_node(v)) sum += t;
    }
    return sum;
}

double deterministic_insertion_cost(
    const Route3 &base_route,
    const Order3 &o,
    int insert_pick_pos,
    int insert_drop_pos,
    function<double(int,int,double)> time_lookup,
    function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start)
{
    Route3 cp = base_route;
    int n = (int)cp.nodes.size();
    int pick_pos = max(1, min(insert_pick_pos, n));
    int drop_pos = max(pick_pos+1, min(insert_drop_pos, n+1));
    cp.nodes.insert(cp.nodes.begin() + pick_pos, o.pickup_node);
    cp.nodes.insert(cp.nodes.begin() + drop_pos, o.dropoff_node);
    double before = simulate_completion_sum(base_route, time_lookup, is_dropoff_node, depart_time_at_route_start);
    double after = simulate_completion_sum(cp, time_lookup, is_dropoff_node, depart_time_at_route_start);
    return after - before;
}

double stochastic_expected_insertion_cost(
    const Route3 &base_route,
    const Order3 &o,
    int insert_pick_pos,
    int insert_drop_pos,
    int S,
    function<double(int,int,double)> time_lookup,
    function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start)
{
    std::mt19937 rng((uint32_t)chrono::high_resolution_clock::now().time_since_epoch().count());
    std::normal_distribution<double> noise(0.0, 0.06); // 6% noise
    double sum = 0.0;
    for (int s=0;s<S;++s) {
        auto noisy_lookup = [&](int u,int v,double t)->double {
            double base = time_lookup(u,v,t);
            double f = 1.0 + noise(rng);
            if (f < 0.5) f = 0.5;
            return base * f;
        };
        double d = deterministic_insertion_cost(base_route,o,insert_pick_pos,insert_drop_pos,noisy_lookup,is_dropoff_node, depart_time_at_route_start);
        sum += d;
    }
    return sum / (double)S;
}

pair<int,int> cold_start_insert_best_position(
    const Route3 &route,
    const Order3 &o,
    function<double(int,int,double)> time_lookup,
    function<bool(int)> is_dropoff_node,
    double depart_time_at_route_start,
    int stochastic_samples_for_priority,
    double wait_cost_multiplier)
{
    int n = (int)route.nodes.size();
    int limit = min(12, n + 2);
    int best_pick = -1, best_drop = -1;
    double best_score = numeric_limits<double>::infinity();
    for (int pp=1; pp<=limit; ++pp) {
        for (int dp = pp+1; dp<=min(limit+2, n+1); ++dp) {
            double delta = o.priority ?
                stochastic_expected_insertion_cost(route, o, pp, dp, stochastic_samples_for_priority, time_lookup, is_dropoff_node, depart_time_at_route_start)
                : deterministic_insertion_cost(route, o, pp, dp, time_lookup, is_dropoff_node, depart_time_at_route_start);
            // approximate arrival at pickup
            double t = depart_time_at_route_start;
            for (int i=1;i<pp && i < (int)route.nodes.size(); ++i) t += time_lookup(route.nodes[i-1], route.nodes[i], t);
            double wait_pen = prep_time_penalty(t, o.prep_ready_time, wait_cost_multiplier);
            double total = delta + wait_pen;
            if (total < best_score) { best_score = total; best_pick = pp; best_drop = dp; }
        }
    }
    if (best_pick == -1) return {-1,-1};
    return {best_pick, best_drop};
}

// Greedy reassignment (fast). Use Hungarian in future for global optimality when needed.
unordered_map<int, vector<int>> dynamic_reassign_unstarted_pickups(
    const vector<Order3> &unstarted_orders,
    const vector<Driver3> &drivers,
    function<double(int,int,double)> time_lookup,
    double now_time,
    bool use_hungarian_if_available)
{
    unordered_map<int, vector<int>> out;
    if (drivers.empty() || unstarted_orders.empty()) return out;
    int D = (int)drivers.size();
    int M = (int)unstarted_orders.size();
    // compute cost driver->order
    vector<vector<double>> cost(D, vector<double>(M, 1e12));
    for (int i=0;i<D;++i) {
        double depart = max(now_time, drivers[i].available_time);
        int start = drivers[i].depot_node;
        for (int j=0;j<M;++j) {
            const Order3 &o = unstarted_orders[j];
            double t1 = time_lookup(start, o.pickup_node, depart);
            double t2 = time_lookup(o.pickup_node, o.dropoff_node, depart + t1);
            cost[i][j] = t1 + t2;
        }
    }
    // greedy: assign each order to the driver with smallest cost
    for (int j=0;j<M;++j) {
        double best = 1e12; int best_i = -1;
        for (int i=0;i<D;++i) if (cost[i][j] < best) { best = cost[i][j]; best_i = i; }
        if (best_i >= 0) out[drivers[best_i].id].push_back(unstarted_orders[j].id);
    }
    return out;
}

double compute_weighted_objective_increment(
    const Route3 &base_route,
    const Order3 &o,
    int pick_pos, int drop_pos,
    function<double(int,int,double)> time_lookup,
    function<bool(int)> is_dropoff_node,
    const ObjectiveWeights &weights,
    double depart_time_at_route_start,
    int stochastic_samples_for_priority,
    double wait_cost_multiplier)
{
    double inc = o.priority ?
        stochastic_expected_insertion_cost(base_route, o, pick_pos, drop_pos, stochastic_samples_for_priority, time_lookup, is_dropoff_node, depart_time_at_route_start)
        : deterministic_insertion_cost(base_route, o, pick_pos, drop_pos, time_lookup, is_dropoff_node, depart_time_at_route_start);

    // scale by surge/price/priority importance
    double s = surge_priority_score(o, weights);
    double scaled = inc * (1.0 + weights.delta_price * o.price);
    double t = depart_time_at_route_start;
    for (int i=1;i<pick_pos && i < (int)base_route.nodes.size(); ++i) t += time_lookup(base_route.nodes[i-1], base_route.nodes[i], t);
    double wait_pen = prep_time_penalty(t, o.prep_ready_time, wait_cost_multiplier);
    double combined = weights.alpha_total_time * scaled + weights.gamma_priority_pen * (o.priority ? 1.0 : 0.0) + wait_pen;
    return combined;
}

} // namespace phase3
