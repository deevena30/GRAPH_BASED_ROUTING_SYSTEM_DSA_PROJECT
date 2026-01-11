#pragma once
#include "../Graph.hpp"
#include <map>
#include <string>
#include <unordered_set>
#include <iostream>
#include<queue>
#include <algorithm>

/**
 * @brief K-Nearest Neighbors algorithm
 */
class KNNAlgorithm
{
public:
    KNNAlgorithm(const Graph &graph) : graph_(graph) {}

    /**
     * @brief Finds the K nearest neighbors based on a cost function.
     * @param start_node_id The reference node ID.
     * @param k The number of nearest neighbors to find.
     * @param objective The cost function to use ("euclidean", "shortest_path").
     * @param multiplier A multiplier to get more candidates (useful for filtering by POI). Default 1.
     * @return A map of node ID to its distance/cost, limited to k*multiplier neighbors.
     */
    std::map<std::string, double> find_k_nearest_neighbors(
        const std::string &start_node_id,
        int k,
        const std::string &objective,
        int multiplier = 1) const;
    std::vector<std::pair<double, std::string>> find_k_nearest_poi_euclidean(
        double query_lat, double query_lon,
        const std::string &poi_type,
        int k) const;
    std::vector<std::pair<double, std::string>>find_k_nearest_poi_precomputed(
    const std::string& start_node, 
    const std::string& poi_category, 
    int k) const ; 
    
    std::vector<std::pair<double, std::string>> find_k_nearest_poi_dijkstra(
        const std::string &start_node_id,
        const std::string &poi_type,
        int k) const;


private:
    const Graph &graph_;
};
