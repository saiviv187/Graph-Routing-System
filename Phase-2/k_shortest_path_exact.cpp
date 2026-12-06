#include "graph.hpp"
/* --------------------- Yen's k-shortest --------------------- */
/*
 * - Uses PathResult from dijkstra_distance to obtain edge_ids.
 * - Bans by exact JSON edge id (using edge_index to set banned flag).
 * - Computes prefix_length properly and composes total_length = prefix_len + spur_distance.
 * - Uses local banned sets per spur iteration (no mutation of adj).
 * - Stop when no more candidates.
 */
std::vector<std::pair<std::vector<int>, double>> Graph::yen_k_shortest(int source, int target, int K,
    const std::unordered_set<int>& forbidden_nodes,
    const std::unordered_set<std::string>& forbidden_road_types) const {

    std::vector<std::pair<std::vector<int>, double>> result;

    if (K <= 0) return result;
    // initial exact shortest path
    PathResult pr0 = dijkstra_distance(source, target, forbidden_nodes, forbidden_road_types);
    if (pr0.distance == INF) return result;
    // internal FullPath
    struct FullPath { std::vector<int> nodes; std::vector<int> edge_ids; double len; };
    std::vector<FullPath> A;
    FullPath first;
    first.nodes = pr0.nodes;
    first.edge_ids = pr0.edge_ids;
    first.len = pr0.distance;

    // Sanity: if edge_ids length mismatch, try to reconstruct edge_ids from adjacency
    if ((int)first.edge_ids.size() != (int)first.nodes.size() - 1) {
        first.edge_ids.clear();
        bool ok = true;
        for (size_t i = 0; i + 1 < first.nodes.size(); ++i) {
            int u = first.nodes[i], v = first.nodes[i+1];
            int found_eid = -1;
            for (const AdjEdge &ae : adj[u]) {
                if (ae.v == v) { found_eid = ae.eid; break; }
            }
            if (found_eid == -1) { ok = false; break; }
            first.edge_ids.push_back(found_eid);
        }
        if (!ok) {
            // If we cannot recover, abort (shouldn't happen with correct dijkstra)
            return result;
        }
    }

    A.push_back(first);
    result.push_back({first.nodes, first.len});

    // candidate min-heap with deterministic ordering (by length then lexicographic path then edge_ids)
    struct Cand {
        double len;
        std::vector<int> nodes;
        std::vector<int> edge_ids;
    };
    auto cand_cmp = [](const Cand &a, const Cand &b) {
        if (std::fabs(a.len - b.len) > 1e-9) return a.len > b.len;
        if (a.nodes != b.nodes) return a.nodes > b.nodes;
        return a.edge_ids > b.edge_ids; // tie-break on exact edge-id sequence too
    };
    std::priority_queue<Cand, std::vector<Cand>, decltype(cand_cmp)> B(cand_cmp);

    // seen_map: safe dedupe (hash -> list of (nodes, edge_ids) pairs)
    std::unordered_map<uint64_t, std::vector<std::pair<std::vector<int>, std::vector<int>>>> seen_map;
    {
        uint64_t h0 = path_hash(first.nodes);
        seen_map[h0].push_back({ first.nodes, first.edge_ids });
    }

    // helper: safe edge length lookup (returns INF if missing)
    auto safe_edge_length = [&](int eid)->double {
        auto it = edges_m.find(eid);
        return (it == edges_m.end()) ? std::numeric_limits<double>::infinity() : it->second.length;
    };

    for (int k = 1; k < K; ++k) {
        const FullPath &prev = A[k-1];
        int plen = (int)prev.nodes.size();
        if (plen == 0) break;

        // compute prefix lengths for prev path: prefix_len[i] = length up to node i (i index into nodes)
        std::vector<double> prefix_len(plen, 0.0);
        for (int i = 1; i < plen; ++i) {
            int eid = prev.edge_ids[i-1]; // edge from nodes[i-1] -> nodes[i]
            double el = safe_edge_length(eid);
            if (el == std::numeric_limits<double>::infinity() || prefix_len[i-1] == std::numeric_limits<double>::infinity()) {
                prefix_len[i] = std::numeric_limits<double>::infinity();
            } else {
                prefix_len[i] = prefix_len[i-1] + el;
            }
        }

        for (int spurIndex = 0; spurIndex + 1 < plen; ++spurIndex) {
            int spurNode = prev.nodes[spurIndex];

            // Skip spur if prefix invalid
            if (prefix_len[spurIndex] == std::numeric_limits<double>::infinity()) continue;

            // local banned nodes: forbidden_nodes U root nodes excluding spurNode
            std::unordered_set<int> banned_nodes = forbidden_nodes;
            for (int idx = 0; idx < spurIndex; ++idx) banned_nodes.insert(prev.nodes[idx]);

            // banned_edge_flag (dense by edge_index)
            std::vector<char> banned_edge_flag(m_edges, 0);

            // For each path in A that shares the same root, ban the exact next edge used in that path
            for (const FullPath &pA : A) {
                if ((int)pA.nodes.size() > spurIndex) {
                    bool same_root = true;
                    for (int r = 0; r <= spurIndex; ++r) {
                        if (pA.nodes[r] != prev.nodes[r]) { same_root = false; break; }
                    }
                    if (!same_root) continue;
                    if (spurIndex < (int)pA.edge_ids.size()) {
                        int exact_eid = pA.edge_ids[spurIndex];
                        auto it = edge_index.find(exact_eid);
                        if (it != edge_index.end()) banned_edge_flag[it->second] = 1;
                    }
                }
            }

            // Run spur Dijkstra from spurNode to target respecting banned nodes & banned edges & forbidden road types
            const int n = node_count;
            std::vector<double> dist(n, INF);
            std::vector<int> parent(n, -1);
            std::vector<int> parent_edge(n, -1);
            using P = std::pair<double,int>;
            std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
            if (banned_nodes.count(spurNode)) continue;
            dist[spurNode] = 0.0;
            pq.push({0.0, spurNode});

            while (!pq.empty()) {
                auto [d,u] = pq.top(); pq.pop();
                if (d > dist[u]) continue;
                if (u == target) break;
                if (banned_nodes.count(u)) continue;
                for (const AdjEdge &ae : adj[u]) {
                    int v = ae.v; int eid = ae.eid; double w = ae.w;
                    auto it = edge_index.find(eid);
                    if (it != edge_index.end() && banned_edge_flag[it->second]) continue;
                    if (banned_nodes.count(v)) continue;
                    auto edge_it = edges_m.find(eid);
                    if (edge_it == edges_m.end()) continue;
                    const Edge &E = edge_it->second;
                    if (!E.active) continue;
                    if (forbidden_road_types.count(E.road_type)) continue;
                    if (dist[v] > dist[u] + w) {
                        dist[v] = dist[u] + w;
                        parent[v] = u;
                        parent_edge[v] = eid;
                        pq.push({dist[v], v});
                    }
                }
            }

            if (dist[target] == INF) continue;

            // reconstruct spur path (nodes & edge ids)
            std::vector<int> spur_nodes;
            std::vector<int> spur_edges;
            int cur = target;
            while (cur != -1 && cur != spurNode) {
                spur_nodes.push_back(cur);
                spur_edges.push_back(parent_edge[cur]);
                cur = parent[cur];
            }
            if (cur != spurNode) continue;
            spur_nodes.push_back(spurNode);
            std::reverse(spur_nodes.begin(), spur_nodes.end());
            std::reverse(spur_edges.begin(), spur_edges.end());

            // Build total path nodes: root_path[0..spurIndex] + spur_nodes[1..]
            std::vector<int> total_nodes;
            total_nodes.insert(total_nodes.end(), prev.nodes.begin(), prev.nodes.begin() + spurIndex + 1);
            total_nodes.insert(total_nodes.end(), spur_nodes.begin() + 1, spur_nodes.end());

            // Build total edge ids: prefix edges (0..spurIndex-1) + spur_edges
            std::vector<int> total_eids;
            if (spurIndex > 0) total_eids.insert(total_eids.end(), prev.edge_ids.begin(), prev.edge_ids.begin() + spurIndex);
            total_eids.insert(total_eids.end(), spur_edges.begin(), spur_edges.end());

            // Compute total length = prefix_len[spurIndex] + dist[target]
            double total_len = prefix_len[spurIndex] + dist[target];
            if (total_len == std::numeric_limits<double>::infinity()) continue;

            // Safe dedupe using seen_map (compare both nodes and edge_ids)
            uint64_t h = path_hash(total_nodes);
            bool duplicate = false;
            auto &bucket = seen_map[h];
            for (auto &ex : bucket) {
                if (ex.first == total_nodes && ex.second == total_eids) { duplicate = true; break; }
            }
            if (!duplicate) {
                bucket.push_back({ total_nodes, total_eids });
                B.push(Cand{total_len, total_nodes, total_eids});
            }
        } // end spurIndex

        // pick next shortest candidate not already in A
        bool added = false;
        while (!B.empty()) {
            Cand c = B.top(); B.pop();
            bool dup = false;
            for (auto &ap : A) {
                if (ap.nodes == c.nodes && ap.edge_ids == c.edge_ids) { dup = true; break; }
            }
            if (dup) continue;
            FullPath fp;
            fp.nodes = std::move(c.nodes);
            fp.edge_ids = std::move(c.edge_ids);
            fp.len = c.len;
            A.push_back(fp);
            result.push_back({A.back().nodes, A.back().len});
            added = true;
            break;
        }
        if (!added) break; // exhausted candidates
    } // end k loop

    return result;
}