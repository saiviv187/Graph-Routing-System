# Graph Routing System

A C++17 simulation of a backend routing engine, inspired by apps like Google Maps, Uber and Zomato. It shows how classic graph algorithms can answer shortest-path, nearest-neighbour and delivery-scheduling queries on a road network that changes over time.

The project is planned in three phases. Phases 1 and 2 are complete, and Phase 3 is future work. Each phase reads a graph and a list of query events from JSON, and writes the results to a JSON file.

## Objectives

- Implement time-dependent shortest paths on a road graph.
- Support live graph updates (removing and modifying edges) without restarting.
- Provide exact and heuristic k-shortest-path routing, plus fast approximate distance queries.
- Plan (future work) a scheduler for pickup and delivery orders across several agents.
- Keep the code modular: data layer, algorithms, and a JSON query layer are separate.

## Phases

### Phase 1: Core graph engine

- **Shortest path** by distance or by time, with optional forbidden nodes and forbidden road types.
- **Time-dependent travel time.** The day is split into 96 slots of 15 minutes. Each edge has a speed profile, and the cost of an edge depends on when you enter it. The simulation clock starts at 12:00 AM.
- **K nearest neighbours (KNN)** of a point for a given POI type (for example `Restaurant`), by Euclidean distance or by shortest-path distance.
- **Dynamic updates.** `remove_edge` soft-deletes an edge and archives it. `modify_edge` patches an edge, or restores a removed one.

Algorithms: Dijkstra with a binary heap, DFS reachability for Euclidean KNN, adjacency lists with hash maps.

### Phase 2: Alternative and approximate routing

- **Exact k shortest paths** with Yen's algorithm.
- **Heuristic k shortest paths.** Candidate paths are picked using a penalty that combines how much longer a path is with how much it overlaps the paths already chosen.
- **Approximate batch distances.** An ALT-style search (A* with landmark lower bounds) answers many queries within a per-batch time budget.
- Edge removal and modification, as in Phase 1.

Algorithms: Yen's algorithm, A* with a Euclidean heuristic, landmark-based A*, heuristic path scoring.

### Phase 3: Delivery scheduling (future work)

Phase 3 is **not complete yet** and is planned as future work. The code in `Phase-3/` is an early draft and is not part of the tested system.

The planned problem: `n` delivery agents start at a depot, and there are `m` orders, each with a pickup node and a drop-off node. A pickup must happen before its drop-off. The goal is to minimise the sum of order completion times.

The plan is to reuse the Phase 1 (exact) and Phase 2 (approximate) distance routines, and to combine:

- round-robin initial assignment
- hybrid insertion
- large neighbourhood search
- simulated annealing
- 2-opt polishing

Further ideas include restaurant preparation time, dynamic reassignment and priority orders.

## Directory structure

```
Graph-Routing-System/
├── Phase-1/
│   ├── graph.hpp / graph.cpp      # Node, Edge, Graph, time-slot logic
│   ├── shortest_path.cpp          # Dijkstra with constraints
│   ├── knn.cpp                    # Euclidean and shortest-path KNN
│   ├── handle_queries.cpp         # remove_edge / modify_edge
│   ├── queries.hpp / queries.cpp  # JSON query processor
│   └── main.cpp
├── Phase-2/
│   ├── graph.hpp / graph.cpp      # Graph, Dijkstra, A*, edge updates
│   ├── k_shortest_path_exact.cpp  # Yen's algorithm
│   ├── k_shortest_path_heuristic.cpp
│   ├── approximate_shortest_paths.cpp  # ALT batch queries
│   ├── queries.hpp / queries.cpp
│   └── main.cpp
├── Phase-3/                       # delivery scheduler (work in progress)
├── include/nlohmann/json.hpp      # bundled JSON library
├── Makefile
└── Graph_Routing_System.pdf       # project report
```

## Build and run

Requirements: `g++` with C++17 support and `make`. The JSON library is bundled in `include/`, so nothing else needs installing.

```bash
make phase1      # build Phase 1  -> ./phase1
make phase2      # build Phase 2  -> ./phase2
make all         # build all three phases
make clean       # remove build files and binaries
```

Run a phase directly:

```bash
./phase1 graph.json queries.json output.json
```

or through make:

```bash
make run_phase1 ARGS="graph.json queries.json output.json"
```

`run_phase2` works the same way.

## Input and output

The graph file has `nodes` (id, lat, lon, optional `pois`) and `edges` (id, u, v, length, average_time, oneway, road_type, optional speed_profile). The queries file has an `events` array, processed in order.

Example events:

```json
{
  "events": [
    {"type": "shortest_path", "id": 1, "source": 0, "target": 2, "mode": "time", "departure_time_s": 0},
    {"type": "knn", "id": 2, "query_point": {"lat": 17.0, "lon": 78.0}, "k": 2, "metric": "euclidean", "poi": "Restaurant"},
    {"type": "remove_edge", "id": 3, "edge_id": 11},
    {"type": "k_shortest_paths", "id": 4, "source": 0, "target": 2, "k": 3},
    {"type": "approx_shortest_path", "id": 5, "time_budget_ms": 100, "acceptable_error_pct": 5,
     "queries": [{"source": 0, "target": 2}]}
  ]
}
```

| Phase | Event types |
|-------|-------------|
| 1 | `shortest_path`, `knn`, `remove_edge`, `modify_edge` |
| 2 | `k_shortest_paths`, `k_shortest_paths_heuristic`, `approx_shortest_path`, `remove_edge`, `modify_edge` |

Each result is written to `output.json` with its `id` and the time taken to process it (`processing_time`, in milliseconds).

## Report

The design notes and complexity analysis for Phases 1 and 2, and the planned Phase 3 approach, are in `Graph_Routing_System.pdf`.
