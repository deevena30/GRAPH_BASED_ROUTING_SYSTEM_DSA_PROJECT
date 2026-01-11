#include "knn.hpp"
#include <algorithm>
#include <limits>
#include <queue>
#include <unordered_map>
#include "../Graph.hpp"

std::vector<std::pair<double, std::string>> KNNAlgorithm::find_k_nearest_poi_euclidean(
    double query_lat, double query_lon,
    const std::string &poi_type,
    int k) const
{
    const auto &poi_nodes = graph_.get_nodes_with_poi(poi_type);

    if (poi_nodes.empty())
    {
        std::cerr << "No nodes found with POI: " << poi_type << std::endl;
        return {};
    }

    std::vector<std::pair<double, std::string>> distances;
    distances.reserve(poi_nodes.size());

    for (const auto &node_id : poi_nodes)
    {
        double dist = graph_.euclidean_distance_from_coords(query_lat, query_lon, node_id);
        distances.push_back({dist, node_id});
    }

    int limit = std::min(k, static_cast<int>(distances.size()));
    std::partial_sort(distances.begin(),
                      distances.begin() + limit,
                      distances.end());

    distances.resize(limit);
    return distances;
}

// Add this method to KNNAlgorithm class in knn.cpp:

std::vector<std::pair<double, std::string>> KNNAlgorithm::find_k_nearest_poi_precomputed(
    const std::string &start_node,
    const std::string &poi_category,
    int k) const
{
    std::vector<std::pair<double, std::string>> results;
    const auto &poi_nodes = graph_.get_nodes_with_poi(poi_category);

    for (const auto &node_id : poi_nodes)
    {
        double dist = graph_.get_precomputed_distance(start_node, node_id);
        if (dist < std::numeric_limits<double>::infinity())
        {
            results.emplace_back(dist, node_id);
        }
    }

    // Sort and return top k
    std::sort(results.begin(), results.end());
    if (results.size() > k)
    {
        results.resize(k);
    }

    return results;
}

// MODIFY your existing Dijkstra KNN to use precomputation:
std::vector<std::pair<double, std::string>> KNNAlgorithm::find_k_nearest_poi_dijkstra(
    const std::string &start_node,
    const std::string &poi_type,
    int k) const
{
    // Check if we can use precomputed distances
    if (graph_.is_precomputed())
    {
        return find_k_nearest_poi_precomputed(start_node, poi_type, k);
    }

    // Otherwise use the original Dijkstra implementation
    const auto &poi_nodes = graph_.get_nodes_with_poi(poi_type);

    if (poi_nodes.empty())
    {
        return {};
    }

    std::unordered_set<std::string> poi_set(poi_nodes.begin(), poi_nodes.end());
    std::vector<std::pair<double, std::string>> results;
    results.reserve(k);

    using State = std::pair<double, std::string>;
    std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
    std::unordered_set<std::string> visited;

    pq.push({0.0, start_node});

    while (!pq.empty() && results.size() < k)
    {
        double current_dist = pq.top().first;
        std::string current_node = pq.top().second;
        pq.pop();

        if (visited.count(current_node))
            continue;
        visited.insert(current_node);

        if (poi_set.count(current_node) && current_node != start_node)
        {
            results.push_back({current_dist, current_node});
            if (results.size() >= k)
            {
                break;
            }
        }

        const auto &adj_list = graph_.get_adj_list();
        if (adj_list.count(current_node))
        {
            for (const auto &edge : adj_list.at(current_node))
            {
                if (!visited.count(edge.to_node_id))
                {
                    pq.push({current_dist + edge.distance, edge.to_node_id});
                }
            }
        }
    }

    return results;
}

/**
 * @brief Finds the K nearest neighbors based on a cost function.
 */
// std::map<std::string, double> KNNAlgorithm::find_k_nearest_neighbors(
//     const std::string &start_node_id,
//     int k,
//     const std::string &objective,
//     int multiplier) const
// {
//     std::map<std::string, double> all_distances;
//     if (!graph_.node_exists(start_node_id))
//         return all_distances;

//     if (objective == "euclidean")
//     {
//         // Calculate Euclidean Distance to all nodes INCLUDING start
//         for (const auto &pair : graph_.get_nodes())
//         {
//             const std::string &target_id = pair.first;
//             if (target_id == start_node_id)
//             {
//                 all_distances[target_id] = 0.0; // Distance to self is 0
//             }
//             else
//             {
//                 double dist = graph_.euclidean_distance(start_node_id, target_id);
//                 all_distances[target_id] = dist;
//             }
//         }
//     }
//     else if (objective == "shortest_path")
//     {
//         // Use Dijkstra's algorithm
//         using State = std::pair<double, std::string>;
//         std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
//         std::unordered_map<std::string, double> min_cost;

//         for (const auto &pair : graph_.get_nodes())
//         {
//             min_cost[pair.first] = std::numeric_limits<double>::infinity();
//         }

//         min_cost[start_node_id] = 0.0;
//         pq.push({0.0, start_node_id});

//         while (!pq.empty())
//         {
//             double current_cost = pq.top().first;
//             std::string u_id = pq.top().second;
//             pq.pop();

//             if (current_cost > min_cost[u_id])
//             {
//                 continue;
//             }

//             // Store ALL nodes including start (with distance 0 for start)
//             all_distances[u_id] = current_cost;

//             // Iterate over neighbors
//             if (graph_.get_adj_list().count(u_id))
//             {
//                 for (const auto &edge : graph_.get_adj_list().at(u_id))
//                 {
//                     std::string v_id = edge.to_node_id;
//                     double edge_cost = edge.distance;
//                     double new_cost = current_cost + edge_cost;

//                     if (new_cost < min_cost[v_id])
//                     {
//                         min_cost[v_id] = new_cost;
//                         pq.push({new_cost, v_id});
//                     }
//                 }
//             }
//         }
//     }
//     else
//     {
//         std::cerr << "Error: Unknown KNN objective: " << objective << std::endl;
//         return all_distances;
//     }

//     // Sort and return top k*multiplier
//     std::vector<std::pair<std::string, double>> sorted_distances(
//         all_distances.begin(), all_distances.end());

//     std::sort(sorted_distances.begin(), sorted_distances.end(),
//               [](const auto &a, const auto &b)
//               { return a.second < b.second; });

//     std::map<std::string, double> result;
//     int count = 0;
//     int limit = k * multiplier;
//     for (const auto &pair : sorted_distances)
//     {
//         if (count >= limit)
//             break;
//         result[pair.first] = pair.second;
//         count++;
//     }

//     return result;
// }
