#include "graph.hpp"
/* --------------------- Heuristic k-shortest --------------------- */
std::vector<std::pair<std::vector<int>, double>> Graph::heuristic_k_shortest(
    int source, int target, int K,
    double overlap_penalty_alpha_unused,
    double overlap_threshold_pct) const
{
    std::vector<std::pair<std::vector<int>, double>> result;
    if (K <= 0) return result;
    if (source < 0 || source >= node_count || target < 0 || target >= node_count) return result;

    // -------------------------
    // Helpers
    // -------------------------
    auto pack_uv64 = [&](int u, int v)->uint64_t {
        return ((uint64_t)(uint32_t)u << 32) | (uint64_t)(uint32_t)v;
    };

    // reconstruct edge ids for a node path (returns empty vector on failure)
    auto reconstruct_edge_ids = [&](const std::vector<int>& nodes)->std::vector<int> {
        std::vector<int> eids;
        if (nodes.size() <= 1) return eids;
        eids.reserve(nodes.size() - 1);
        for (size_t i = 0; i + 1 < nodes.size(); ++i) {
            int u = nodes[i], v = nodes[i+1];
            int found = -1;
            for (const AdjEdge &ae : adj[u]) {
                if (ae.v == v) { found = ae.eid; break; }
            }
            if (found == -1) return {}; // can't reconstruct
            eids.push_back(found);
        }
        return eids;
    };

    // compute path cost. "distance" uses Edge.length. "time" uses Edge.average_time if present else fallback to length.
    auto compute_path_cost = [&](const std::vector<int>& nodes, const std::string &mode)->double {
        if (nodes.size() <= 1) return 0.0;
        double total = 0.0;
        for (size_t i = 0; i + 1 < nodes.size(); ++i) {
            int u = nodes[i], v = nodes[i+1];
            bool found = false;
            double best_w = INF;
            for (const AdjEdge &ae : adj[u]) {
                if (ae.v != v) continue;
                auto it = edges_m.find(ae.eid);
                if (it == edges_m.end()) continue;
                const Edge &E = it->second;
                if (!E.active) continue;
                double w;
                if (mode == "time") {
                    if (E.average_time > 0.0) w = E.average_time;
                    else w = E.length;
                } else {
                    w = E.length;
                }
                if (!found || w < best_w) { best_w = w; found = true; }
            }
            if (!found) return INF;
            total += best_w;
        }
        return total;
    };

    // overlap % between two node-paths (u,v pairs). normalize by min(lenA,lenB)
    auto overlap_percent_nodes = [&](const std::vector<int> &A, const std::vector<int> &B)->double {
        if (A.size() < 2 || B.size() < 2) return 0.0;
        std::unordered_set<uint64_t> Aset;
        Aset.reserve((A.size()>1)?(A.size()-1):1);
        for (size_t i=0;i+1<A.size();++i) Aset.insert(pack_uv64(A[i], A[i+1]));
        int common = 0;
        for (size_t j=0;j+1<B.size();++j) if (Aset.find(pack_uv64(B[j], B[j+1])) != Aset.end()) ++common;
        int ea = (int)A.size()-1, eb = (int)B.size()-1;
        int denom = std::min(ea, eb);
        if (denom <= 0) return 0.0;
        return 100.0 * (double)common / (double)denom;
    };

    // dedupe helpers using path_hash buckets + exact compare
    std::unordered_map<uint64_t, std::vector<std::vector<int>>> seen_map;
    auto mark_seen = [&](const std::vector<int>& nodes) {
        seen_map[path_hash(nodes)].push_back(nodes);
    };
    auto is_seen = [&](const std::vector<int>& nodes)->bool {
        uint64_t h = path_hash(nodes);
        auto it = seen_map.find(h);
        if (it == seen_map.end()) return false;
        for (auto &ex : it->second) if (ex == nodes) return true;
        return false;
    };

    // -------------------------
    // Dijkstra with local multiplier overrides
    // -------------------------
    struct DRes { double orig_len = INF; std::vector<int> nodes; std::vector<int> edge_ids; };
    auto dijkstra_with_local_mults = [&](int s, int t, const std::unordered_map<int,double> &local_mults,
                                         const std::unordered_set<int> &blocked_eids) -> DRes {
        DRes out;
        if (s == t) { out.orig_len = 0.0; out.nodes = {s}; return out; }
        if (s < 0 || s >= node_count || t < 0 || t >= node_count) return out;

        std::vector<double> dist(node_count, INF);
        std::vector<int> parent(node_count, -1);
        std::vector<int> parent_edge(node_count, -1);
        using P = std::pair<double,int>;
        std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
        dist[s] = 0.0; pq.push({0.0, s});

        while (!pq.empty()) {
            auto [d,u] = pq.top(); pq.pop();
            if (d > dist[u]) continue;
            if (u == t) break;
            for (const AdjEdge &ae : adj[u]) {
                int v = ae.v; int eid = ae.eid; double w = ae.w;
                if (blocked_eids.find(eid) != blocked_eids.end()) continue;
                double mult = 1.0;
                auto it = local_mults.find(eid);
                if (it != local_mults.end()) mult = it->second;
                double wmod = w * mult;
                if (dist[v] > dist[u] + wmod) {
                    dist[v] = dist[u] + wmod;
                    parent[v] = u;
                    parent_edge[v] = eid;
                    pq.push({dist[v], v});
                }
            }
        }

        if (dist[t] == INF) return out;
        std::vector<int> nodes_rev; std::vector<int> eids_rev;
        int cur = t;
        while (cur != -1) {
            nodes_rev.push_back(cur);
            if (cur != s) eids_rev.push_back(parent_edge[cur]);
            cur = parent[cur];
        }
        std::reverse(nodes_rev.begin(), nodes_rev.end());
        std::reverse(eids_rev.begin(), eids_rev.end());

        double orig_len = 0.0;
        for (int ei : eids_rev) {
            auto it = edges_m.find(ei);
            if (it == edges_m.end()) { DRes bad; return bad; }
            const Edge &E = it->second;
            if (!E.active) { DRes bad; return bad; }
            orig_len += E.length;
        }
        out.orig_len = orig_len;
        out.nodes = std::move(nodes_rev);
        out.edge_ids = std::move(eids_rev);
        return out;
    };

    // -------------------------
    // 1) True shortest path
    // -------------------------
    DRes first = dijkstra_with_local_mults(source, target, std::unordered_map<int,double>{}, std::unordered_set<int>{});
    if (first.orig_len == INF) return result;
    result.emplace_back(first.nodes, first.orig_len);
    mark_seen(first.nodes);
    double shortest_len = first.orig_len;

    // -------------------------
    // 2) Candidate pool: combine Yen pool + single-edge perturbations
    // -------------------------
    int ask_pool = std::min(1000, std::max(K * 10, 50)); // tuneable cap
    auto yen_pool = yen_k_shortest(source, target, ask_pool, std::unordered_set<int>{}, std::unordered_set<std::string>{});

    // gather unique candidates (node sequence -> orig_len)
    struct Candidate { std::vector<int> nodes; std::vector<int> eids; double orig_len; };
    std::vector<Candidate> pool;

    // helper to insert candidate uniquely
    auto insert_candidate = [&](const std::vector<int>& nodes) {
        if (nodes.empty()) return;
        if (is_seen(nodes)) return;
        // reconstruct eids & original length
        std::vector<int> eids = reconstruct_edge_ids(nodes);
        if (nodes.size() > 1 && eids.empty()) return;
        double orig_len = compute_path_cost(nodes, "distance");
        if (!std::isfinite(orig_len)) return;
        pool.push_back(Candidate{nodes, eids, orig_len});
        // do NOT mark_seen yet — only mark when selected; but we still want pool-level dedupe:
        // avoid duplicate nodes in pool by marking a temporary local set:
    };

    // Add all Yen pool paths first
    for (auto &p : yen_pool) {
        const std::vector<int> &nodes = p.first;
        if (nodes.size() == 0) continue;
        insert_candidate(nodes);
    }

    // Seed additional candidates using single-edge perturbation
    // Apply to edges in 'first' path and to first few yen pool paths (to diversify)
    const double perturb_base = 1.0 + std::max(0.0, overlap_penalty_alpha_unused) / 100.0; // keep parity with your earlier base
    // helper to attempt penalizing an edge id
    auto try_penalize_edge_push = [&](int penalize_eid, double mult_factor) {
        if (penalize_eid < 0) return;
        std::unordered_map<int,double> local_mults;
        local_mults[penalize_eid] = mult_factor;
        DRes dres = dijkstra_with_local_mults(source, target, local_mults, std::unordered_set<int>{});
        if (dres.orig_len == INF) return;
        // push if not duplicate of first or existing pool
        if (!is_seen(dres.nodes)) {
            // Also check local pool duplicates by comparing node sequences
            bool dup = false;
            for (auto &c : pool) if (c.nodes == dres.nodes) { dup = true; break; }
            if (!dup) {
                std::vector<int> eids = dres.edge_ids;
                double orig_len = dres.orig_len;
                pool.push_back(Candidate{dres.nodes, eids, orig_len});
            }
        }
    };

    // penalize each edge of the first path
    for (int eid : first.edge_ids) try_penalize_edge_push(eid, perturb_base);

    // penalize a few edges from first few Yen paths to expand pool
    int expand_from_yen = std::min((int)yen_pool.size(), 5);
    for (int i = 0; i < expand_from_yen; ++i) {
        const auto &nodes = yen_pool[i].first;
        std::vector<int> eids = reconstruct_edge_ids(nodes);
        for (size_t j = 0; j < eids.size() && j < 3; ++j) { // penalize up to 3 edges per candidate
            try_penalize_edge_push(eids[j], perturb_base);
        }
    }

    // If pool is empty, include first
    if (pool.empty()) {
        // include first if not already
        pool.push_back(Candidate{first.nodes, first.edge_ids, first.orig_len});
    }

    // -------------------------
    // 3) Greedy selection from pool using spec penalty
    // -------------------------
    // Ensure pool is unique by node sequence
    std::sort(pool.begin(), pool.end(), [](const Candidate &a, const Candidate &b){
        if (std::fabs(a.orig_len - b.orig_len) > 1e-9) return a.orig_len < b.orig_len;
        return a.nodes < b.nodes;
    });
    pool.erase(std::unique(pool.begin(), pool.end(), [](const Candidate &a, const Candidate &b){ return a.nodes == b.nodes; }), pool.end());

    // if first candidate in pool is not the true shortest, ensure to keep true shortest as first selected (spec)
    // already added 'first' to result; ensure it exists in pool marked as used.
    std::vector<char> used(pool.size(), 0);
    for (size_t i = 0; i < pool.size(); ++i) {
        if (pool[i].nodes == first.nodes) { used[i] = 1; break; }
    }

    // greedy picks: first already selected. For remaining picks, choose candidate minimizing penalty.
    for (int pick = 1; pick < K; ++pick) {
        int best_idx = -1;
        double best_penalty = std::numeric_limits<double>::infinity();
        double best_len = INF;

        for (size_t ci = 0; ci < pool.size(); ++ci) {
            if (used[ci]) continue;
            const Candidate &cand = pool[ci];

            // compute DistancePenalty = (cand_len - shortest_len) / shortest_len + 0.1
            double distance_penalty = 0.1;
            if (shortest_len > 0.0) distance_penalty = ((cand.orig_len - shortest_len) / shortest_len) + 0.1;

            // compute overlap penalty: count of already-selected paths (in result) + candidate itself that have overlap > threshold
            int overlap_count = 1; // include candidate itself
            for (auto &sel : result) {
                double ovp = overlap_percent_nodes(sel.first, cand.nodes);
                if (ovp > overlap_threshold_pct) ++overlap_count;
            }

            double penalty = (double)overlap_count * distance_penalty;

            // choose minimal penalty (tie-breaker: smaller original length, then lexicographic)
            if (best_idx == -1
                || penalty + 1e-12 < best_penalty
                || (std::fabs(penalty - best_penalty) < 1e-12 && cand.orig_len < best_len)) {
                best_idx = (int)ci;
                best_penalty = penalty;
                best_len = cand.orig_len;
            }
        }

        if (best_idx == -1) break; // no more candidates
        used[best_idx] = 1;
        result.emplace_back(pool[best_idx].nodes, pool[best_idx].orig_len);
        mark_seen(pool[best_idx].nodes);
    }

    // -------------------------
    // 4) If still fewer than K, fallback to yen_k_shortest to fill remaining slots (safe)
    // -------------------------
    if ((int)result.size() < K) {
        auto yen_more = yen_k_shortest(source, target, K, std::unordered_set<int>{}, std::unordered_set<std::string>{});
        for (auto &p : yen_more) {
            if ((int)result.size() >= K) break;
            if (is_seen(p.first)) continue;
            // compute orig len safely
            std::vector<int> eids = reconstruct_edge_ids(p.first);
            if (p.first.size() > 1 && eids.empty()) continue;
            double len = compute_path_cost(p.first, "distance");
            if (!std::isfinite(len)) continue;
            result.emplace_back(p.first, len);
            mark_seen(p.first);
        }
    }

    // Final ordering by original length then lexicographic nodes
    std::sort(result.begin(), result.end(), [](const auto &a, const auto &b){
        if (std::fabs(a.second - b.second) > 1e-9) return a.second < b.second;
        return a.first < b.first;
    });
    if ((int)result.size() > K) result.resize(K);
    return result;
}