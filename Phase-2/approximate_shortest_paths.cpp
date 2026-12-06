#include "graph.hpp"
/* --------------------- Approx batch (ALT) --------------------- */
std::vector<double> Graph::approx_shortest_paths_batch(const std::vector<std::pair<int,int>>& queries,
        long time_budget_ms, double acceptable_error_pct) const {

    std::vector<double> outputs;
    size_t qcount = queries.size();
    if (qcount==0) return outputs;
    auto start = steady_clock::now();
    long allowed = time_budget_ms;

    std::vector<int> landmarks;
    int n = node_count;
    if (n<=0) return {};
    landmarks.push_back(0);
    if (n>3) { landmarks.push_back(n/3); landmarks.push_back(n/2); landmarks.push_back((2*n)/3); }
    else if (n>1) landmarks.push_back(n/2);

    std::vector<std::vector<double>> dist_from_land(landmarks.size(), std::vector<double>(n, INF));
    for (size_t i=0;i<landmarks.size();++i) {
        int L = landmarks[i];
        using P = std::pair<double,int>;
        std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
        dist_from_land[i][L]=0.0; pq.push({0.0,L});
        while (!pq.empty()) {
            auto [d,u]=pq.top(); pq.pop();
            if (d>dist_from_land[i][u]) continue;
            for (const AdjEdge &ae: adj[u]) {
                int v=ae.v; double w=ae.w;
                if (dist_from_land[i][v] > dist_from_land[i][u] + w) {
                    dist_from_land[i][v] = dist_from_land[i][u] + w;
                    pq.push({dist_from_land[i][v], v});
                }
            }
        }
    }

    auto alt_heur = [&](int u, int t)->double {
        double h = 0.0;
        for (size_t i=0;i<landmarks.size();++i) {
            double dl_t = dist_from_land[i][t];
            double dl_u = dist_from_land[i][u];
            if (dl_t==INF || dl_u==INF) continue;
            double cand = std::abs(dl_t - dl_u);
            if (cand>h) h = cand;
        }
        return h;
    };

    for (size_t qi=0; qi<qcount; ++qi) {
        auto now = steady_clock::now();
        long elapsed_total = duration_cast<milliseconds>(now - start).count();
        long remaining = allowed - elapsed_total;
        if (remaining <= 0) { for (size_t r=qi;r<qcount;++r) outputs.push_back(INF); return outputs; }
        long perq = std::max<long>(1, remaining / (qcount - qi));

        int s = queries[qi].first, t = queries[qi].second;
        if (s==t) { outputs.push_back(0.0); continue; }
        std::vector<double> g(n, INF);
        std::vector<int> parent(n, -1);
        using T = std::tuple<double,double,int>;
        auto cmp = [](const T &a, const T &b){ return std::get<0>(a) > std::get<0>(b); };
        std::priority_queue<T, std::vector<T>, decltype(cmp)> open(cmp);
        g[s] = 0.0; open.push({alt_heur(s,t), 0.0, s});
        auto qstart = steady_clock::now();
        while (!open.empty()) {
            auto qnow = steady_clock::now();
            if (duration_cast<milliseconds>(qnow - qstart).count() > perq) break;
            auto [f, gu, u] = open.top(); open.pop();
            if (gu > g[u]) continue;
            if (u==t) break;
            for (const AdjEdge &ae : adj[u]) {
                int v=ae.v; double w=ae.w;
                if (g[v] > g[u] + w) {
                    g[v] = g[u] + w;
                    parent[v] = u;
                    open.push({g[v] + alt_heur(v, t), g[v], v});
                }
            }
        }
        if (g[t] < INF) outputs.push_back(g[t]);
        else outputs.push_back(INF);
    }
    return outputs;
}