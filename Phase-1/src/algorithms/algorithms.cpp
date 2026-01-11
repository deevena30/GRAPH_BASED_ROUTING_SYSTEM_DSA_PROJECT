#include "algorithms.hpp"

Algorithm::PathResult Algorithm::shortest_path(
    const std::string &start_node_id, 
    const std::string &end_node_id,
    const std::string &objective,
    const std::unordered_map<std::string, bool> &forbidden_nodes,
    const std::unordered_set<std::string> &forbidden_road_types) const
{
    // For time objective, use the corrected time-dependent algorithm
    if (objective == "time") {
        // Use time-dependent Dijkstra for accurate time calculation
        return sp_algo_.find_shortest_path_time_dependent(start_node_id, end_node_id,
                                                         forbidden_nodes, forbidden_road_types);
    }
    else { // distance objective
        // Check if we can use precomputed distances
        if (graph_.is_precomputed()) {
            double dist = graph_.get_precomputed_distance(start_node_id, end_node_id);
            if (dist < std::numeric_limits<double>::infinity()) {
                PathResult result;
                result.total_cost = dist;
                result.total_distance = dist;
                result.path = graph_.get_precomputed_path(start_node_id, end_node_id);
                return result;
            }
        }
        // Use optimized A* with landmark heuristic
        return sp_algo_.find_shortest_path_distance_optimized(start_node_id, end_node_id,
                                                             forbidden_nodes, forbidden_road_types);
    }
}