#include "graph.hpp"


bool Graph::remove_edge(int edge_id) {
    auto it = edges_by_id.find(edge_id);
    if (it == edges_by_id.end()) return false;

    Edge &e = it->second;
    if (e.removed) {
        // already removed -> nothing to do
        return false;
    }
    // store archived JSON for possible later restoration
    archived_edges[edge_id] = edge_to_json(e);

    // mark removed
    e.removed = true;

    rebuild_adj();
    return true;
}


bool Graph::modify_edge(int edge_id, const json &patch) {
    auto it = edges_by_id.find(edge_id);
    if (it == edges_by_id.end()) return false;
    Edge &e = it->second;

    bool patch_is_object = patch.is_object();
    bool patch_empty = patch_is_object ? patch.empty() : true;

    if (!e.removed) {
        // Active edge
        if (patch_empty) {
            // spec: if patch empty when edge present -> ignore
            return false;
        }
        // apply provided fields
        apply_patch_to_edge(e, patch);
        // update archived copy to reflect latest values (so future restores use updated state)
        archived_edges[edge_id] = edge_to_json(e);
        rebuild_adj();
        return true;
    } else {
        // Deleted edge -> restore cases
        if (!patch_empty) {
            // merge archived (if exists) with patch (patch wins)
            json base = json::object();
            auto sit = archived_edges.find(edge_id);
            if (sit != archived_edges.end()) base = sit->second;

            json merged = base;
            for (auto itp = patch.begin(); itp != patch.end(); ++itp) merged[itp.key()] = itp.value();

            Edge restored = edge_from_json(merged);
            // ensure id/u/v remain correct if not provided in merged
            if (!merged.contains("id")) restored.id = e.id;
            if (!merged.contains("u")) restored.u = e.u;
            if (!merged.contains("v")) restored.v = e.v;

            restored.removed = false;
            edges_by_id[edge_id] = restored;
            archived_edges[edge_id] = edge_to_json(restored);
            rebuild_adj();
            return true;
        } else {
            // empty patch -> restore using archived state if present
            auto sit = archived_edges.find(edge_id);
            if (sit == archived_edges.end()) {
                return false;
            }
            Edge restored = edge_from_json(sit->second);
            restored.removed = false;
            edges_by_id[edge_id] = restored;
            rebuild_adj();
            return true;
        }
    }
}
