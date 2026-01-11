#pragma once
#include "../Graph.hpp"
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>

class ShortestPathAlgorithm
{
public:
    struct PathResult
    {
        std::vector<std::string> path;
        double total_cost = 0.0;
        double total_distance = 0.0;
        double total_time = 0.0;
    };

    ShortestPathAlgorithm(const Graph &graph) : graph_(graph) {}

    // Main method that delegates to appropriate algorithm
    PathResult find_shortest_path(
        const std::string &start_node_id,
        const std::string &end_node_id,
        const std::string &objective,
        const std::unordered_map<std::string, bool> &forbidden_nodes,
        const std::unordered_set<std::string> &forbidden_road_types) const;

    // New optimized methods
    PathResult find_shortest_path_time_dependent(
        const std::string &start_node_id,
        const std::string &end_node_id,
        const std::unordered_map<std::string, bool> &forbidden_nodes,
        const std::unordered_set<std::string> &forbidden_road_types) const;

    PathResult find_shortest_path_distance_optimized(
        const std::string &start_node_id,
        const std::string &end_node_id,
        const std::unordered_map<std::string, bool> &forbidden_nodes,
        const std::unordered_set<std::string> &forbidden_road_types) const;

private:
    const Graph &graph_;

    double calculate_edge_traversal_time(const Edge &edge, double current_time_seconds) const;
    double calculate_heuristic(const std::string &id1, const std::string &id2, const std::string &objective) const;
    double get_cost(const Edge &edge, const std::string &objective, double current_time_seconds) const;
};