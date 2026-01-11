#pragma once
#include "knn.hpp"
#include "shortest_path.hpp"
#include "../Graph.hpp"

/**
 * @brief Unified Algorithm class that combines all algorithm modules
 */
class Algorithm
{
public:
    // Export PathResult from ShortestPathAlgorithm for compatibility
    using PathResult = ShortestPathAlgorithm::PathResult;

    Algorithm(const Graph &graph)
        : graph_(graph),
          knn_algo_(graph),
          sp_algo_(graph) {}

    // --- Phase 1: Shortest Path Queries ---

    /**
     * @brief Finds the shortest path using appropriate algorithm.
     * @param start_node_id The starting node ID.
     * @param end_node_id The target node ID.
     * @param objective The cost function to minimize ("distance", "time").
     * @param forbidden_nodes Set of node IDs to avoid.
     * @param forbidden_road_types Set of road types to avoid.
     * @return PathResult object with the path and cost, or empty path if none found.
     */
    PathResult shortest_path(
        const std::string &start_node_id,
        const std::string &end_node_id,
        const std::string &objective,
        const std::unordered_map<std::string, bool> &forbidden_nodes,
        const std::unordered_set<std::string> &forbidden_road_types) const;

    // --- Phase 1: K Nearest Neighbors (KNN) Queries ---

    // Your existing KNN methods remain the same
    std::vector<std::pair<double, std::string>> find_k_nearest_poi_euclidean(
        double query_lat, double query_lon,
        const std::string &poi_type,
        int k) const
    {
        return knn_algo_.find_k_nearest_poi_euclidean(query_lat, query_lon, poi_type, k);
    }

    std::vector<std::pair<double, std::string>> find_k_nearest_poi_dijkstra(
        const std::string &start_node_id,
        const std::string &poi_type,
        int k) const
    {
        return knn_algo_.find_k_nearest_poi_dijkstra(start_node_id, poi_type, k);
    }

private:
    const Graph &graph_;
    KNNAlgorithm knn_algo_;
    ShortestPathAlgorithm sp_algo_;
};