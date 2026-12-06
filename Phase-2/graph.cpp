#include "graph.hpp"




/* ---------------------Building the Graph --------------------- */
bool Graph::load_from_json(const std::string &filepath) {
    std::ifstream ifs(filepath);
    if (!ifs.is_open()) return false;
    json J; ifs >> J;

    nodes_v.clear();
    edges_m.clear();
    edge_index.clear();
    archived_edges.clear();
    m_edges = 0;

    if (!J.contains("nodes") || !J.contains("edges")) return false;
    for (auto &jn : J["nodes"]) {
        Node nd;
        nd.id = jn["id"].get<int>();
        nd.lat = jn["lat"].get<double>();
        nd.lon = jn["lon"].get<double>();
        nd.pois.clear();
        if (jn.contains("pois") && jn["pois"].is_array()) for (auto &p : jn["pois"]) nd.pois.push_back(p.get<std::string>());
        nodes_v.push_back(std::move(nd));
    }
    node_count = (int)nodes_v.size();

    for (auto &je : J["edges"]) {
        Edge e;
        e.id = je["id"].get<int>();
        e.u = je["u"].get<int>();
        e.v = je["v"].get<int>();
        e.length = je.value("length", 0.0);
        e.average_time = je.value("average_time", 0.0);
        e.oneway = je.value("oneway", false);
        e.road_type = je.value("road_type", std::string("local"));
        e.active = true;
        edges_m[e.id] = std::move(e);
    }

    // build dense edge index
    m_edges = 0;
    for (auto &kv : edges_m) edge_index[kv.first] = m_edges++;
    build_adjacency();
    return true;
}

void Graph::build_adjacency() {
    adj.assign(node_count, {});
    for (auto &kv : edges_m) {
        const Edge &e = kv.second;
        if (!e.active) continue;
        if (e.u < 0 || e.u >= node_count || e.v < 0 || e.v >= node_count) continue;
        // store adjacency entries with same JSON eid for both directions when oneway==false
        adj[e.u].push_back({e.v, e.id, e.length});
        if (!e.oneway) adj[e.v].push_back({e.u, e.id, e.length});
    }
}

/* --------------------- Accessors --------------------- */
int Graph::n_nodes() const { return node_count; }
int Graph::n_edges() const { return (int)edges_m.size(); }
const std::vector<Node>& Graph::nodes() const { return nodes_v; }
const std::unordered_map<int, Edge>& Graph::edges() const { return edges_m; }

/* --------------------- Euclid --------------------- */
double Graph::euclid_meters(int a, int b) const {
    double dx = nodes_v[a].lat - nodes_v[b].lat;
    double dy = nodes_v[a].lon - nodes_v[b].lon;
    const double scale = 111000.0;
    return std::hypot(dx * scale, dy * scale);
}

/* --------------------- Dijkstra (distance) --------------------- */
/*Returns PathResult (distance + nodes + edge_ids), also considering the forbidden sets */
PathResult Graph::dijkstra_distance(int source, int target,
    const std::unordered_set<int>& forbidden_nodes,
    const std::unordered_set<std::string>& forbidden_road_types) const {

    PathResult res;
    if (source == target) { res.distance = 0.0; res.nodes = {source}; res.edge_ids = {}; return res; }
    if (source < 0 || source >= node_count || target < 0 || target >= node_count) { res.distance = INF; return res; }

    std::vector<char> banned_node(node_count, 0);
    for (int x : forbidden_nodes) if (x>=0 && x<node_count) banned_node[x] = 1;
    if (banned_node[source] || banned_node[target]) { res.distance = INF; return res; }

    std::vector<double> dist(node_count, INF);
    std::vector<int> parent(node_count, -1);
    std::vector<int> parent_edge(node_count, -1);

    using P = std::pair<double,int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
    dist[source] = 0.0; pq.push({0.0, source});

    while (!pq.empty()) {
        auto [d,u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;
        if (u == target) break;
        if (banned_node[u]) continue;
        for (const AdjEdge &ae : adj[u]) {
            int v = ae.v; int eid = ae.eid; double w = ae.w;
            if (banned_node[v]) continue;
            auto it = edges_m.find(eid);
            if (it == edges_m.end()) continue;
            const Edge &e = it->second;
            if (!e.active) continue;
            if (forbidden_road_types.count(e.road_type)) continue;
            if (dist[v] > dist[u] + w) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                parent_edge[v] = eid; // store JSON edge id used to reach v
                pq.push({dist[v], v});
            }
        }
    }

    if (dist[target] == INF) { res.distance = INF; return res; }
    res.distance = dist[target];

    std::vector<int> rev_nodes;
    std::vector<int> rev_edgeids;
    int cur = target;
    while (cur != -1) {
        rev_nodes.push_back(cur);
        if (cur != source) rev_edgeids.push_back(parent_edge[cur]);
        cur = parent[cur];
    }
    std::reverse(rev_nodes.begin(), rev_nodes.end());
    std::reverse(rev_edgeids.begin(), rev_edgeids.end());
    res.nodes = std::move(rev_nodes);
    res.edge_ids = std::move(rev_edgeids);
    return res;
}

/* --------------------- A* Euclidean --------------------- */
/*Return PathResult considering the forbidden sets and time budget */
PathResult Graph::a_star_euclidean(int source, int target,
    const std::unordered_set<int>& forbidden_nodes,
    const std::unordered_set<std::string>& forbidden_road_types,
    long time_budget_ms) const {

    PathResult res;
    if (source == target) { res.distance = 0.0; res.nodes = {source}; res.edge_ids = {}; return res; }
    if (source < 0 || source >= node_count || target < 0 || target >= node_count) { res.distance = INF; return res; }

    std::vector<char> banned_node(node_count, 0);
    for (int x : forbidden_nodes) if (x>=0 && x<node_count) banned_node[x] = 1;
    if (banned_node[source] || banned_node[target]) { res.distance = INF; return res; }

    std::vector<double> g(node_count, INF);
    std::vector<int> parent(node_count, -1);
    std::vector<int> parent_edge(node_count, -1);

    using T = std::tuple<double,double,int>; // f,g,node
    auto cmp = [](const T &a, const T &b){ return std::get<0>(a) > std::get<0>(b); };
    std::priority_queue<T, std::vector<T>, decltype(cmp)> open(cmp);

    g[source] = 0.0;
    open.push({euclid_meters(source, target), 0.0, source});
    auto tstart = steady_clock::now();

    while (!open.empty()) {
        if (time_budget_ms > 0) {
            auto now = steady_clock::now();
            if (duration_cast<milliseconds>(now - tstart).count() > time_budget_ms) break;
        }
        auto [f, gu, u] = open.top(); open.pop();
        if (gu > g[u]) continue;
        if (u == target) {
            std::vector<int> path;
            std::vector<int> edgeids;
            int cur = target;
            while (cur != -1) {
                path.push_back(cur);
                if (cur != source) edgeids.push_back(parent_edge[cur]);
                cur = parent[cur];
            }
            std::reverse(path.begin(), path.end());
            std::reverse(edgeids.begin(), edgeids.end());
            res.distance = g[target];
            res.nodes = std::move(path);
            res.edge_ids = std::move(edgeids);
            return res;
        }
        if (banned_node[u]) continue;
        for (const AdjEdge &ae : adj[u]) {
            int v = ae.v; int eid = ae.eid; double w = ae.w;
            if (banned_node[v]) continue;
            auto it = edges_m.find(eid);
            if (it == edges_m.end()) continue;
            const Edge &e = it->second;
            if (!e.active) continue;
            if (forbidden_road_types.count(e.road_type)) continue;
            if (g[v] > g[u] + w) {
                g[v] = g[u] + w;
                parent[v] = u;
                parent_edge[v] = eid;
                double h = euclid_meters(v, target);
                open.push({g[v] + h, g[v], v});
            }
        }
    }

    if (g[target] < INF) {
        std::vector<int> path;
        std::vector<int> edgeids;
        int cur = target;
        while (cur != -1) {
            path.push_back(cur);
            if (cur != source) edgeids.push_back(parent_edge[cur]);
            cur = parent[cur];
        }
        std::reverse(path.begin(), path.end());
        std::reverse(edgeids.begin(), edgeids.end());
        res.distance = g[target];
        res.nodes = std::move(path);
        res.edge_ids = std::move(edgeids);
        return res;
    }

    res.distance = INF;
    return res;
}

/* --------------------- remove/modify edge --------------------- */
bool Graph::remove_edge(int edge_id) {
    auto it = edges_m.find(edge_id);
    if (it == edges_m.end()) return false;
    Edge &e = it->second;
    if (!e.active) return false; // already removed -> false (per spec)
    archived_edges[edge_id] = e; // archive current
    e.active = false;
    build_adjacency();
    return true;
}

bool Graph::modify_edge(int edge_id, const json &patch) {
    auto it = edges_m.find(edge_id);
    if (it == edges_m.end()) {
        // non-existing edge
        return false;
    }
    Edge &e = it->second;
    bool patch_obj = patch.is_object();
    bool patch_empty = patch_obj ? patch.empty() : true;

    if (e.active) {
        // Active edge: empty patch => ignore (per spec)
        if (patch_empty) return false;
        // allowed patch fields: length, average_time, road_type, oneway
        if (patch.contains("length")) e.length = patch["length"].get<double>();
        if (patch.contains("average_time")) e.average_time = patch["average_time"].get<double>();
        if (patch.contains("road_type")) e.road_type = patch["road_type"].get<std::string>();
        if (patch.contains("oneway")) e.oneway = patch["oneway"].get<bool>();
        archived_edges[edge_id] = e; // update archive snapshot
        build_adjacency();
        return true;
    } else {
        // edge inactive (removed) -> restore behavior
        if (!patch_empty) {
            // merge archived (if exists) and apply patch (patch wins)
            Edge base;
            auto ait = archived_edges.find(edge_id);
            if (ait != archived_edges.end()) base = ait->second;
            // apply patch fields if present, otherwise leave base values (or original e values)
            Edge restored = base;
            if (patch.contains("length")) restored.length = patch["length"].get<double>();
            if (patch.contains("average_time")) restored.average_time = patch["average_time"].get<double>();
            if (patch.contains("road_type")) restored.road_type = patch["road_type"].get<std::string>();
            if (patch.contains("oneway")) restored.oneway = patch["oneway"].get<bool>();
            restored.active = true;
            restored.id = edge_id;
            edges_m[edge_id] = restored;
            archived_edges[edge_id] = restored;
            build_adjacency();
            return true;
        } else {
            // empty patch -> restore from archived if present
            auto ait = archived_edges.find(edge_id);
            if (ait == archived_edges.end()) return false;
            Edge restored = ait->second;
            restored.active = true;
            edges_m[edge_id] = restored;
            build_adjacency();
            return true;
        }
    }
}
