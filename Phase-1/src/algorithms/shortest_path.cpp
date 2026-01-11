#include "shortest_path.hpp"
#include <set>
#include <algorithm>
#include <utility>
#include <unordered_set>
#include <limits>
#include <queue>

#include "shortest_path.hpp"
#include <set>
#include <algorithm>
#include <utility>
#include <unordered_set>
#include <limits>
#include <queue>
#include <cmath>

/**
 * @brief Calculate edge traversal time considering speed_profile with 15-minute slots.
 * FIXED VERSION: Correctly handles edges that span multiple time slots
 */
double ShortestPathAlgorithm::calculate_edge_traversal_time(
    const Edge &edge,
    double start_time_seconds) const
{
    // If no speed profile available, fallback to average time
    if (edge.speed_profile.empty())
    {
        if (edge.average_time_sec > 0.0)
        {
            return edge.average_time_sec;
        }
        return std::numeric_limits<double>::infinity();
    }

    const double SLOT_DURATION = 900.0; // 15 minutes = 900 seconds
    const int TOTAL_SLOTS = 96;

    double remaining_distance = edge.distance;
    double total_time = 0.0;
    double current_time = start_time_seconds; // This is the GLOBAL time when we start this edge

    while (remaining_distance > 0.0)
    {
        // Determine which 15-minute slot we're in based on GLOBAL time
        int current_slot = static_cast<int>((current_time / SLOT_DURATION)) % TOTAL_SLOTS;

        if (current_slot < 0 || current_slot >= static_cast<int>(edge.speed_profile.size()))
        {
            return std::numeric_limits<double>::infinity();
        }

        double speed_ms = edge.speed_profile[current_slot];
        if (speed_ms <= 0.0)
        {
            return std::numeric_limits<double>::infinity();
        }

        // Calculate how much time is left in current slot from GLOBAL time perspective
        double time_elapsed_in_slot = std::fmod(current_time, SLOT_DURATION);
        double time_remaining_in_slot = SLOT_DURATION - time_elapsed_in_slot;

        // How far can we travel in the remaining time of this slot?
        double max_distance_in_this_slot = speed_ms * time_remaining_in_slot;

        if (remaining_distance <= max_distance_in_this_slot)
        {
            // Can complete within current slot
            double time_needed = remaining_distance / speed_ms;
            total_time += time_needed;
            remaining_distance = 0.0;
        }
        else
        {
            // Use up entire current slot and continue to next slot
            total_time += time_remaining_in_slot;
            remaining_distance -= max_distance_in_this_slot;
            current_time += time_remaining_in_slot; // Advance GLOBAL time to next slot
        }
    }

    return total_time;
}

/**
 * @brief Calculate heuristic value for A* algorithm.
 */
double ShortestPathAlgorithm::calculate_heuristic(
    const std::string &id1,
    const std::string &id2,
    const std::string &objective) const
{   
    double euclidean_dist = graph_.euclidean_distance(id1, id2);

    if (objective == "time")
    {
        // For time objective, use conservative estimate
        const double MAX_SPEED_MS = 30.0; // 30 m/s = 108 km/h
        return euclidean_dist / MAX_SPEED_MS;
    }

    // For distance objective, use euclidean distance directly
    return euclidean_dist;
}

/**
 * @brief Helper to get the cost of an edge based on the objective.
 */
double ShortestPathAlgorithm::get_cost(
    const Edge &edge,
    const std::string &objective,
    double current_time_seconds) const
{
    if (objective == "distance")
    {
        return edge.distance;
    }

    if (objective == "time")
    {
        return calculate_edge_traversal_time(edge, current_time_seconds);
    }

    return edge.distance;
}

/**
 * @brief CORRECTED TIME-DEPENDENT SHORTEST PATH using Dijkstra
 */
ShortestPathAlgorithm::PathResult ShortestPathAlgorithm::find_shortest_path_time_dependent(
    const std::string &start_node_id,
    const std::string &end_node_id,
    const std::unordered_map<std::string, bool> &forbidden_nodes,
    const std::unordered_set<std::string> &forbidden_road_types) const
{
    PathResult result;

    // Safety checks
    if (!graph_.node_exists(start_node_id) || !graph_.node_exists(end_node_id) ||
        forbidden_nodes.count(start_node_id) || forbidden_nodes.count(end_node_id))
    {
        return result;
    }

    // Use Dijkstra for time-dependent (no admissible heuristic)
    using State = std::pair<double, std::string>; // {arrival_time, node_id}
    std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
    std::unordered_map<std::string, double> arrival_time;
    std::unordered_map<std::string, std::string> predecessor;
    std::unordered_map<std::string, double> distance_so_far;

    // Initialize
    for (const auto &node : graph_.get_nodes())
    {
        arrival_time[node.first] = std::numeric_limits<double>::infinity();
        distance_so_far[node.first] = 0.0;
    }

    arrival_time[start_node_id] = 0.0;
    distance_so_far[start_node_id] = 0.0;
    pq.push({0.0, start_node_id});

    while (!pq.empty())
    {
        auto [current_time, u] = pq.top();
        pq.pop();

        // Skip if we found a better path to u already
        if (current_time > arrival_time[u])
            continue;

        // Early termination if we reached destination
        if (u == end_node_id)
            break;

        // Skip forbidden nodes
        if (forbidden_nodes.count(u))
            continue;

        // Explore neighbors
        if (graph_.get_adj_list().count(u))
        {
            for (const auto &edge : graph_.get_adj_list().at(u))
            {
                const std::string &v_id = edge.to_node_id;

                // Skip forbidden road types and nodes
                if (forbidden_road_types.count(edge.road_type) || forbidden_nodes.count(v_id))
                    continue;

                // Calculate traversal time starting at current_time
                double edge_time = calculate_edge_traversal_time(edge, current_time);
                if (edge_time == std::numeric_limits<double>::infinity())
                    continue;

                double new_arrival_time = current_time + edge_time;

                if (new_arrival_time < arrival_time[v_id])
                {
                    arrival_time[v_id] = new_arrival_time;
                    distance_so_far[v_id] = distance_so_far[u] + edge.distance;
                    predecessor[v_id] = u;
                    pq.push({new_arrival_time, v_id});
                }
            }
        }
    }

    // Reconstruct path if found
    if (arrival_time[end_node_id] < std::numeric_limits<double>::infinity())
    {
        result.total_cost = arrival_time[end_node_id];
        result.total_time = arrival_time[end_node_id];
        result.total_distance = distance_so_far[end_node_id];

        std::string current = end_node_id;
        while (current != start_node_id)
        {
            result.path.push_back(current);
            current = predecessor[current];
        }
        result.path.push_back(start_node_id);
        std::reverse(result.path.begin(), result.path.end());
    }

    return result;
}

/**
 * @brief OPTIMIZED DISTANCE SHORTEST PATH using A* with landmark heuristic
 */
ShortestPathAlgorithm::PathResult ShortestPathAlgorithm::find_shortest_path_distance_optimized(
    const std::string &start_node_id,
    const std::string &end_node_id,
    const std::unordered_map<std::string, bool> &forbidden_nodes,
    const std::unordered_set<std::string> &forbidden_road_types) const
{
    PathResult result;

    // Safety checks
    if (!graph_.node_exists(start_node_id) || !graph_.node_exists(end_node_id) ||
        forbidden_nodes.count(start_node_id) || forbidden_nodes.count(end_node_id))
    {
        return result;
    }

    // Use A* with landmark heuristic
    using State = std::pair<double, std::string>; // {f = g + h, node_id}
    std::priority_queue<State, std::vector<State>, std::greater<State>> open_set;
    std::unordered_map<std::string, double> g_cost;
    std::unordered_map<std::string, double> f_cost; 
    std::unordered_map<std::string, std::string> predecessor;

    // Initialize
    for (const auto &node : graph_.get_nodes()) {
        g_cost[node.first] = std::numeric_limits<double>::infinity();
        f_cost[node.first] = std::numeric_limits<double>::infinity();
    }

    g_cost[start_node_id] = 0.0;

    // Calculate heuristic
    double h_start = 0.0;
    try {
        h_start = graph_.get_landmark_heuristic(start_node_id, end_node_id);
    } catch (...) {
        h_start = calculate_heuristic(start_node_id, end_node_id, "distance");
    }

    f_cost[start_node_id] = h_start;
    open_set.push({h_start, start_node_id});

    while (!open_set.empty()) {
        auto [current_f, u] = open_set.top();
        open_set.pop();

        // CORRECTED: Skip if we found a better path to u
        if (current_f > f_cost[u])
            continue;

        if (u == end_node_id)
            break;

        // Skip forbidden nodes
        if (forbidden_nodes.count(u))
            continue;

        // Explore neighbors
        if (graph_.get_adj_list().count(u)) {
            for (const auto &edge : graph_.get_adj_list().at(u)) {
                const std::string &v_id = edge.to_node_id;

                // Skip forbidden road types and nodes
                if (forbidden_road_types.count(edge.road_type) || forbidden_nodes.count(v_id))
                    continue;

                double edge_cost = edge.distance;
                double tentative_g = g_cost[u] + edge_cost;

                if (tentative_g < g_cost[v_id]) {
                    // This is a better path to v
                    g_cost[v_id] = tentative_g;
                    predecessor[v_id] = u;

                    // Calculate heuristic
                    double h_v = 0.0;
                    try {
                        h_v = graph_.get_landmark_heuristic(v_id, end_node_id);
                    } catch (...) {
                        h_v = calculate_heuristic(v_id, end_node_id, "distance");
                    }

                    double f_v = tentative_g + h_v;
                    f_cost[v_id] = f_v; // STORE the f_cost
                    open_set.push({f_v, v_id});
                }
            }
        }
    }

    // Reconstruct path if found
    if (g_cost[end_node_id] < std::numeric_limits<double>::infinity()) {
        result.total_cost = g_cost[end_node_id];
        result.total_distance = g_cost[end_node_id];

        std::string current = end_node_id;
        while (current != start_node_id) {
            result.path.push_back(current);
            current = predecessor[current];
        }
        result.path.push_back(start_node_id);
        std::reverse(result.path.begin(), result.path.end());
    }

    return result;
}

/**
 * @brief ORIGINAL find_shortest_path - kept for compatibility
 * This should delegate to the appropriate optimized method
 */
ShortestPathAlgorithm::PathResult ShortestPathAlgorithm::find_shortest_path(
    const std::string &start_node_id,
    const std::string &end_node_id,
    const std::string &objective,
    const std::unordered_map<std::string, bool> &forbidden_nodes,
    const std::unordered_set<std::string> &forbidden_road_types) const
{
    if (objective == "time")
    {
        return find_shortest_path_time_dependent(start_node_id, end_node_id,
                                                 forbidden_nodes, forbidden_road_types);
    }
    else // distance
    {
        return find_shortest_path_distance_optimized(start_node_id, end_node_id,
                                                     forbidden_nodes, forbidden_road_types);
    }
}

/**
 * @brief Calculate edge traversal time considering speed_profile with 15-minute slots.
 *
 * The speed_profile contains 96 values representing speeds for 15-minute intervals.
 * This function calculates the time to traverse an edge starting at a given time,
 * accounting for varying speeds across multiple slots if the edge spans more than 15 minutes.
 *
 * Assumptions:
 * - We start at t=0 from the query's starting node
 * - Each slot represents 15 minutes (900 seconds)
 * - Total slots = 96 (covers 24 hours = 1440 minutes)
 * - If edge spans multiple slots, we use the appropriate speed for each slot
 * - Slot index wraps around at 96 (modulo 96)
 *
 * @param edge The edge to traverse.
 * @param current_time_seconds Current elapsed time from start (determines starting slot).
 * @return Time in seconds to traverse this edge, or infinity if road is impassable.
 */
// double ShortestPathAlgorithm::calculate_edge_traversal_time(
//     const Edge &edge,
//     double current_time_seconds) const
// {
//     // If no speed profile available, fallback to average time
//     if (edge.speed_profile.empty())
//     {
//         if (edge.average_time_sec > 0.0)
//         {
//             return edge.average_time_sec;
//         }
//         // Last resort: avoid division by zero
//         return std::numeric_limits<double>::infinity();
//     }

//     const double SLOT_DURATION = 900.0;  // 15 minutes = 900 seconds
//     const int TOTAL_SLOTS = 96;          // 96 slots in 24 hours

//     double remaining_distance = edge.distance;  // meters
//     double total_time = 0.0;

//     // Determine starting slot (0-95)
//     // Slot wraps around every 24 hours (96 slots × 900s = 86400s)
//     int current_slot = static_cast<int>((current_time_seconds / SLOT_DURATION)) % TOTAL_SLOTS;

//     // Traverse edge through multiple slots if necessary
//     while (remaining_distance > 0.0)
//     {
//         // Get speed for current slot (m/s)
//         if (current_slot < 0 || current_slot >= static_cast<int>(edge.speed_profile.size()))
//         {
//             return std::numeric_limits<double>::infinity();  // Invalid slot
//         }

//         double speed_ms = edge.speed_profile[current_slot];

//         // Road closed or zero speed
//         if (speed_ms <= 0.0)
//         {
//             return std::numeric_limits<double>::infinity();
//         }

//         // Maximum distance we can travel in this 15-minute slot
//         double max_distance_in_slot = speed_ms * SLOT_DURATION;  // meters

//         if (remaining_distance <= max_distance_in_slot)
//         {
//             // Edge completes within this slot
//             total_time += remaining_distance / speed_ms;  // Time in seconds
//             remaining_distance = 0.0;
//         }
//         else
//         {
//             // Edge spans into next slot
//             total_time += SLOT_DURATION;  // Add full 15-minute slot time
//             remaining_distance -= max_distance_in_slot;

//             // Move to next slot (with wraparound at 96)
//             current_slot = (current_slot + 1) % TOTAL_SLOTS;
//         }
//     }

//     return total_time;
// }

// /**
//  * @brief Calculate heuristic value for A* algorithm.
//  *
//  * For distance objective: euclidean distance in meters
//  * For time objective: euclidean distance divided by max speed to get time estimate in seconds
//  *
//  * @param id1 Source node ID
//  * @param id2 Target node ID
//  * @param objective "distance" or "time"
//  * @return The heuristic value (distance in meters or time in seconds)
//  */
// double ShortestPathAlgorithm::calculate_heuristic(
//     const std::string &id1,
//     const std::string &id2,
//     const std::string &objective) const
// {
//     double euclidean_dist = graph_.euclidean_distance(id1, id2);

//     if (objective == "time")
//     {
//         // Convert distance to time by dividing by a reasonable max speed
//         // Using 20 m/s (72 km/h) as a conservative estimate for max road speed
//         const double MAX_SPEED_MS = 30.0;  // 30 m/s = 108 km/h
//         return euclidean_dist / MAX_SPEED_MS;
//     }

//     // For distance objective, use euclidean distance directly
//     return euclidean_dist;
// }

// /**
//  * @brief Helper to get the cost of an edge based on the objective.
//  *
//  * For distance objective: returns edge.distance in meters
//  * For time objective: returns time considering speed_profile with time-dependent calculation
//  *
//  * @param edge The edge struct.
//  * @param objective "distance" or "time".
//  * @param current_time_seconds Current elapsed time (for time-dependent calculation).
//  * @return The cost value (distance in meters or time in seconds).
//  */
// double ShortestPathAlgorithm::get_cost(
//     const Edge &edge,
//     const std::string &objective,
//     double current_time_seconds) const
// {
//     if (objective == "distance")
//     {
//         return edge.distance;  // Distance is in meters
//     }

//     if (objective == "time")
//     {
//         // Use time-dependent calculation with speed_profile
//         // This accounts for changing speeds throughout the day
//         return calculate_edge_traversal_time(edge, current_time_seconds);
//     }

//     // Default to distance if objective is unknown
//     return edge.distance;
// }

// /**
//  * @brief Finds the shortest path using the A* algorithm.
//  *
//  * For time metric: Uses time-dependent speed profiles (speed_profile array with 96 slots)
//  * For distance metric: Uses static edge distances
//  */
// ShortestPathAlgorithm::PathResult ShortestPathAlgorithm::find_shortest_path(
//     const std::string &start_node_id,
//     const std::string &end_node_id,
//     const std::string &objective,
//     const std::unordered_map<std::string, bool> &forbidden_nodes,
//     const std::unordered_set<std::string> &forbidden_road_types) const
// {
//     PathResult result;

//     // --- Safety checks ---
//     if (!graph_.node_exists(start_node_id) || !graph_.node_exists(end_node_id) ||
//         forbidden_nodes.count(start_node_id) || forbidden_nodes.count(end_node_id))
//     {
//         return result;
//     }

//     // --- A* setup ---
//     using State = std::pair<double, std::string>; // {f = g + h, node_id}
//     std::priority_queue<State, std::vector<State>, std::greater<State>> open_set;
//     std::unordered_map<std::string, double> g_cost; // cost so far
//     std::unordered_map<std::string, double> f_cost; // g + h
//     std::unordered_map<std::string, std::string> predecessor;
//     for (const auto &pair : graph_.get_nodes())
//     {
//         g_cost[pair.first] = std::numeric_limits<double>::infinity();
//         f_cost[pair.first] = std::numeric_limits<double>::infinity();
//     }

//     g_cost[start_node_id] = 0.0;
//     // For time-dependent shortest paths, use Dijkstra's algorithm (h=0)
//     // Euclidean heuristics may not be admissible for time-dependent costs
//     f_cost[start_node_id] = 0.0;  // h=0 for Dijkstra's
//     open_set.push({0.0, start_node_id});

//     // --- Main A* loop ---
//     while (!open_set.empty())
//     {
//         double current_f = open_set.top().first;
//         std::string u_id = open_set.top().second;
//         open_set.pop();

//         if (u_id == end_node_id)
//             break; // Reached destination

//         if (current_f > f_cost[u_id])
//             continue;

//         // Skip forbidden nodes
//         if (forbidden_nodes.count(u_id))
//             continue;

//         // Explore neighbors
//         if (graph_.get_adj_list().count(u_id))
//         {
//             for (const auto &edge : graph_.get_adj_list().at(u_id))
//             {
//                 const std::string &v_id = edge.to_node_id;

//                 // Skip forbidden road types
//                 if (forbidden_road_types.count(edge.road_type))
//                     continue;

//                 // Skip forbidden nodes
//                 if (forbidden_nodes.count(v_id))
//                     continue;

//                 // ===== CRITICAL: Pass g_cost[u_id] for time-dependent calculation =====
//                 // For time metric: g_cost[u_id] is the elapsed time so far
//                 // This determines which speed_profile slot to use for this edge
//                 double edge_cost = get_cost(edge, objective, g_cost[u_id]);
//                 double tentative_g = g_cost[u_id] + edge_cost;

//                 if (tentative_g < g_cost[v_id])
//                 {
//                     g_cost[v_id] = tentative_g;
//                     double h_v = calculate_heuristic(v_id, end_node_id, objective);
//                     f_cost[v_id] = g_cost[v_id] + h_v;
//                     predecessor[v_id] = u_id;
//                     open_set.push({f_cost[v_id], v_id});
//                 }
//             }
//         }
//     }

//     // --- Path reconstruction ---
//     if (g_cost[end_node_id] == std::numeric_limits<double>::infinity())
//         return result; // No path found

//     result.total_cost = g_cost[end_node_id];

//     // Reconstruct path and accumulate distance and time
//     std::string current = end_node_id;
//     double cumulative_time = 0.0;  // Track cumulative time for time-dependent calculation

//     while (current != start_node_id)
//     {
//         result.path.push_back(current);
//         std::string prev = predecessor[current];

//         // Find the edge from prev to current
//         if (graph_.get_adj_list().count(prev))
//         {
//             for (const auto &edge : graph_.get_adj_list().at(prev))
//             {
//                 if (edge.to_node_id == current)
//                 {
//                     result.total_distance += edge.distance;

//                     // ===== For time accumulation: use cumulative_time =====
//                     // This ensures multi-slot edges are calculated correctly during reconstruction
//                     double edge_time = calculate_edge_traversal_time(edge, cumulative_time);
//                     result.total_time += edge_time;
//                     cumulative_time += edge_time;

//                     break;
//                 }
//             }
//         }
//         current = prev;
//     }

//     result.path.push_back(start_node_id);
//     std::reverse(result.path.begin(), result.path.end());

//     return result;
// }
