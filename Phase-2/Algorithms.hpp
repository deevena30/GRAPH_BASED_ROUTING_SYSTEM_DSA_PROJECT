#include "Graph.hpp" // Assuming your graph structure is here
#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <chrono>
#include <unordered_map>
#include <limits>
#include <string>
using namespace std::chrono;
using NodeId = std::string;

double run_weighted_a_star(Graph &graph, const NodeId &source, const NodeId &target, long long time_limit_ms = LLONG_MAX);

json handle_approx_shortest_path_batch(
    Graph &graph,
    int query_id,
    const json &queries_json,
    long long time_budget_ms,
    double weighted_factor_epsilon);

json handle_k_shortest_paths_batch(
    Graph &graph,
    int query_id,
    const std::string &source,
    const std::string &target,
    int k,
    const std::string &mode);

// Phase 2: K-Shortest Paths (Heuristic) - ADD THIS
json handle_k_shortest_paths_heuristic_batch(Graph &graph, int query_id, const std::string &source, const std::string &target, int k, double overlap_penalty, double distance_penalty);

// Phase 2: Greedy Selection Helper - ADD THIS
std::vector<int> greedy_path_selection(const std::vector<Graph::Path> &candidates, int k, double overlap_threshold, double distance_penalty);