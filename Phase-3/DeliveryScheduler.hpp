#pragma once
#include "Graph.hpp"
#include <vector>
#include <unordered_map>
#include <chrono>
using json = nlohmann::json;

// Data Structures for Delivery Problem
struct Order {
    int order_id;
    int pickup;
    int dropoff;
    bool picked_up = false;
    bool delivered = false;
    double completion_time = 0.0;
};

struct DriverState {
    int id;
    int current_node;
    double current_time;
    std::vector<int> route_path;
    std::vector<int> carried_orders;
    std::vector<int> delivered_orders_history;
};

struct DeliverySolution {
    std::vector<DriverState> drivers;
    double total_delivery_time = 0.0;
    double max_delivery_time = 0.0;
};

class DeliveryScheduler {
public:
    /**
     * Main solver for delivery scheduling problem
     * @param graph Reference to the graph
     * @param query JSON containing orders and fleet info
     * @param min_max If true: minimize max time, else: minimize total time
     * @return JSON with assignments and metrics
     */
    static json solve_delivery_scheduling(Graph& graph, const json& query, bool min_max = false);

private:
    /**
     * Compute shortest path distances between all pairs of interest points
     * @param graph Reference to the graph
     * @param interest_points Vector of node IDs to compute distances for
     * @return 2D map of distances
     */
    static std::unordered_map<int, std::unordered_map<int, double>> compute_distance_matrix(
        Graph& graph,
        const std::vector<int>& interest_points
    );

    /**
     * Find best move for min-max strategy (minimize maximum delivery time)
     * @param drivers Current driver states
     * @param orders Current order states
     * @param dist_matrix Precomputed distance matrix
     * @return Tuple of (best_driver_idx, best_order_idx, is_pickup_move)
     */
    static std::tuple<int, int, bool> find_min_max_move(
        const std::vector<DriverState>& drivers,
        const std::vector<Order>& orders,
        const std::unordered_map<int, std::unordered_map<int, double>>& dist_matrix
    );

    /**
     * Calculate total route time for a path
     * @param graph Reference to the graph
     * @param path Vector of node IDs in order
     * @return Total time in seconds
     */
    static double calculate_route_time(Graph& graph, const std::vector<int>& path);

    /**
     * Get full path between two nodes using shortest path
     * @param graph Reference to the graph
     * @param source Starting node
     * @param target Ending node
     * @return Vector of node IDs from source to target
     */
    static std::vector<int> get_full_path(Graph& graph, int source, int target);
};
