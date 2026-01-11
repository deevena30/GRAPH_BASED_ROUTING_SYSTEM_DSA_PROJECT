#include "DeliveryScheduler.hpp"
#include <algorithm>
#include <limits>
#include <queue>
#include <unordered_set>
#include <iostream>
std::unordered_map<int, std::unordered_map<int, double>> DeliveryScheduler::compute_distance_matrix(
    Graph &graph,
    const std::vector<int> &interest_points)
{
    std::unordered_map<int, std::unordered_map<int, double>> dist_matrix;

    for (int u : interest_points)
    {
        for (int v : interest_points)
        {
            if (u == v)
            {
                dist_matrix[u][v] = 0.0;
            }
            else
            {
                // Compute shortest path from u to v
                double dist = graph.compute_shortest_path(u, v, "distance");
                dist_matrix[u][v] = (dist >= 0) ? dist : std::numeric_limits<double>::infinity();
            }
        }
    }

    return dist_matrix;
}

std::tuple<int, int, bool> DeliveryScheduler::find_min_max_move(
    const std::vector<DriverState> &drivers,
    const std::vector<Order> &orders,
    const std::unordered_map<int, std::unordered_map<int, double>> &dist_matrix)
{
    int best_driver_idx = -1;
    int best_order_idx = -1;
    bool is_pickup_move = false;
    double min_max_completion = std::numeric_limits<double>::max();

    // Try all possible moves and pick the one that minimizes the maximum completion time
    for (size_t i = 0; i < drivers.size(); ++i)
    {
        const DriverState &driver = drivers[i];
        int current_node = driver.current_node;

        for (size_t j = 0; j < orders.size(); ++j)
        {
            const Order &order = orders[j];

            // Try pickup move
            if (!order.picked_up)
            {
                auto it_u = dist_matrix.find(current_node);
                if (it_u != dist_matrix.end())
                {
                    auto it_v = it_u->second.find(order.pickup);
                    if (it_v != it_u->second.end() && it_v->second < std::numeric_limits<double>::infinity())
                    {
                        double travel_time = it_v->second;
                        double arrival_time = driver.current_time + travel_time;

                        // Heuristic: estimate completion time based on average orders
                        if (arrival_time < min_max_completion)
                        {
                            min_max_completion = arrival_time;
                            best_driver_idx = i;
                            best_order_idx = j;
                            is_pickup_move = true;
                        }
                    }
                }
            }
            // Try delivery move
            else if (order.picked_up && !order.delivered)
            {
                // Check if this driver is carrying this order
                bool carrying = std::find(driver.carried_orders.begin(), driver.carried_orders.end(), order.order_id) != driver.carried_orders.end();

                if (carrying)
                {
                    auto it_u = dist_matrix.find(current_node);
                    if (it_u != dist_matrix.end())
                    {
                        auto it_v = it_u->second.find(order.dropoff);
                        if (it_v != it_u->second.end() && it_v->second < std::numeric_limits<double>::infinity())
                        {
                            double travel_time = it_v->second;
                            double completion_time = driver.current_time + travel_time;

                            if (completion_time < min_max_completion)
                            {
                                min_max_completion = completion_time;
                                best_driver_idx = i;
                                best_order_idx = j;
                                is_pickup_move = false;
                            }
                        }
                    }
                }
            }
        }
    }

    return std::make_tuple(best_driver_idx, best_order_idx, is_pickup_move);
}

double DeliveryScheduler::calculate_route_time(Graph &graph, const std::vector<int> &path)
{
    double total_time = 0.0;

    for (size_t i = 0; i + 1 < path.size(); ++i)
    {
        double segment_time = graph.compute_shortest_path(path[i], path[i + 1], "time");
        if (segment_time >= 0)
        {
            total_time += segment_time;
        }
    }

    return total_time;
}

std::vector<int> DeliveryScheduler::get_full_path(Graph &graph, int source, int target)
{
    return graph.get_shortest_path_nodes(source, target, "distance");
}

json DeliveryScheduler::solve_delivery_scheduling(Graph &graph, const json &query, bool min_max)
{
    // Parse query
    if (!query.contains("fleet") || !query.contains("orders"))
    {
        throw std::runtime_error("Query missing 'fleet' or 'orders' field");
    }

    const json &fleet = query["fleet"];
    int depot = fleet["depot_node"];

    // Handle both spelling variations for the typo in specification
    int num_drivers = 0;
    if (fleet.contains("num_delievery_guys"))
    {
        num_drivers = fleet["num_delievery_guys"];
    }
    else if (fleet.contains("num_delivery_guys"))
    {
        num_drivers = fleet["num_delivery_guys"];
    }
    else
    {
        throw std::runtime_error("Fleet missing 'num_delievery_guys' or 'num_delivery_guys' field");
    }

    std::vector<Order> orders;
    std::vector<int> interest_points;
    interest_points.push_back(depot);

    for (const auto &o : query["orders"])
    {
        Order ord;
        ord.order_id = o["order_id"];
        ord.pickup = o["pickup"];
        ord.dropoff = o["dropoff"];
        orders.push_back(ord);

        interest_points.push_back(ord.pickup);
        interest_points.push_back(ord.dropoff);
    }

    // Remove duplicates from interest_points
    std::sort(interest_points.begin(), interest_points.end());
    interest_points.erase(std::unique(interest_points.begin(), interest_points.end()), interest_points.end());

    std::cerr << "[DEBUG] Depot: " << depot << ", Orders: " << orders.size()
              << ", Interest points: " << interest_points.size() << std::endl;

    // Precompute distance matrix
    auto dist_matrix = compute_distance_matrix(graph, interest_points);
    std::cerr << "[DEBUG] Distance matrix computed with " << dist_matrix.size() << " source nodes" << std::endl;

    // Initialize drivers
    std::vector<DriverState> drivers(num_drivers);
    for (int i = 0; i < num_drivers; ++i)
    {
        drivers[i].id = i;
        drivers[i].current_node = depot;
        drivers[i].current_time = 0.0;
        drivers[i].route_path.push_back(depot);
    }

    int orders_delivered = 0;
    int total_orders = orders.size();
    const int MAX_ITERATIONS = total_orders * num_drivers * 2 + 100;
    int iteration_count = 0;

    std::cerr << "[DEBUG] Starting scheduling loop. Total orders: " << total_orders
              << ", Drivers: " << drivers.size() << std::endl;

    // Main scheduling loop
    while (orders_delivered < total_orders && iteration_count < MAX_ITERATIONS)
    {
        iteration_count++;

        int best_driver_idx = -1;
        int best_order_idx = -1;
        bool is_pickup_move = false;
        double move_travel_cost = std::numeric_limits<double>::max();

        if (min_max)
        {
            // STRATEGY 1: Minimize MAX Time
            std::tie(best_driver_idx, best_order_idx, is_pickup_move) =
                find_min_max_move(drivers, orders, dist_matrix);

            if (best_driver_idx != -1 && best_order_idx != -1)
            {
                int u = drivers[best_driver_idx].current_node;
                int v = is_pickup_move ? orders[best_order_idx].pickup : orders[best_order_idx].dropoff;

                auto it = dist_matrix.find(u);
                if (it != dist_matrix.end())
                {
                    auto it2 = it->second.find(v);
                    if (it2 != it->second.end())
                    {
                        move_travel_cost = it2->second;
                    }
                }
            }
        }
        else
        {
            // STRATEGY 2: Minimize TOTAL Time (Greedy)
            // PRIORITY 1: Select drivers carrying orders (they MUST deliver)
            // PRIORITY 2: If none carrying, select earliest available driver
            int carrying_driver_idx = -1;
            double min_carrying_time = std::numeric_limits<double>::max();

            // Find driver with earliest time who is carrying orders
            for (size_t i = 0; i < drivers.size(); ++i)
            {
                if (!drivers[i].carried_orders.empty() && drivers[i].current_time < min_carrying_time)
                {
                    min_carrying_time = drivers[i].current_time;
                    carrying_driver_idx = i;
                }
            }

            // If someone is carrying, prioritize them
            if (carrying_driver_idx != -1)
            {
                best_driver_idx = carrying_driver_idx;
            }
            else
            {
                // Otherwise pick earliest available driver
                double min_driver_time = std::numeric_limits<double>::max();
                for (size_t i = 0; i < drivers.size(); ++i)
                {
                    if (drivers[i].current_time < min_driver_time)
                    {
                        min_driver_time = drivers[i].current_time;
                        best_driver_idx = i;
                    }
                }
            }

            if (best_driver_idx != -1)
            {
                DriverState &driver = drivers[best_driver_idx];
                int current_node = driver.current_node;

                // PRIORITY 1: Deliver orders the driver is carrying (ensures progress)
                for (size_t i = 0; i < orders.size(); ++i)
                {
                    if (orders[i].picked_up && !orders[i].delivered)
                    {
                        bool carrying = std::find(driver.carried_orders.begin(), driver.carried_orders.end(),
                                                  orders[i].order_id) != driver.carried_orders.end();
                        if (carrying)
                        {
                            auto it = dist_matrix.find(current_node);
                            if (it != dist_matrix.end())
                            {
                                auto it2 = it->second.find(orders[i].dropoff);
                                if (it2 != it->second.end() && it2->second < move_travel_cost)
                                {
                                    move_travel_cost = it2->second;
                                    best_order_idx = i;
                                    is_pickup_move = false;
                                    std::cerr << "[DEBUG-GREEDY] Found delivery opportunity: Order " << orders[i].order_id
                                              << " to node " << orders[i].dropoff << " (cost: " << it2->second << "s)" << std::endl;
                                }
                            }
                        }
                    }
                }

                // PRIORITY 2: Pick up new orders (ONLY if not carrying anything)
                if (best_order_idx == -1 && driver.carried_orders.empty())
                {
                    for (size_t i = 0; i < orders.size(); ++i)
                    {
                        if (!orders[i].picked_up)
                        {
                            auto it = dist_matrix.find(current_node);
                            if (it != dist_matrix.end())
                            {
                                auto it2 = it->second.find(orders[i].pickup);
                                if (it2 != it->second.end() && it2->second < move_travel_cost)
                                {
                                    move_travel_cost = it2->second;
                                    best_order_idx = i;
                                    is_pickup_move = true;
                                    std::cerr << "[DEBUG-GREEDY] Found pickup opportunity: Order " << orders[i].order_id
                                              << " from node " << orders[i].pickup << " (cost: " << it2->second << "s)" << std::endl;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Perform the move
        if (best_driver_idx != -1 && best_order_idx != -1 && move_travel_cost < std::numeric_limits<double>::infinity())
        {
            DriverState &driver = drivers[best_driver_idx];
            Order &order = orders[best_order_idx];
            int target_node = is_pickup_move ? order.pickup : order.dropoff;

            std::cerr << "[DEBUG-MOVE] Iteration " << iteration_count << ": Driver " << best_driver_idx
                      << " -> Order " << best_order_idx << " (" << (is_pickup_move ? "PICKUP" : "DELIVERY")
                      << ") Cost: " << move_travel_cost << "s, Target: " << target_node << std::endl;

            // Get full path
            std::vector<int> path = get_full_path(graph, driver.current_node, target_node);

            if (!path.empty())
            {
                // Add path to route (skip first node as it's current location)
                for (size_t i = 1; i < path.size(); ++i)
                {
                    driver.route_path.push_back(path[i]);
                }
            }
            else
            {
                // Fallback: just add target node if path computation fails
                driver.route_path.push_back(target_node);
            }

            driver.current_time += move_travel_cost;
            driver.current_node = target_node;

            if (is_pickup_move)
            {
                order.picked_up = true;
                driver.carried_orders.push_back(order.order_id);
            }
            else
            {
                order.delivered = true;
                order.completion_time = driver.current_time;
                driver.carried_orders.erase(
                    std::remove(driver.carried_orders.begin(), driver.carried_orders.end(), order.order_id),
                    driver.carried_orders.end());
                driver.delivered_orders_history.push_back(order.order_id);
                orders_delivered++;
            }
        }
        else
        {
            // Deadlock prevention: break if no valid move can be made
            std::cerr << "[DEBUG] NO MOVE FOUND at iteration " << iteration_count
                      << " (driver=" << best_driver_idx << ", order=" << best_order_idx
                      << ", cost=" << move_travel_cost << "). Stopping." << std::endl;
            break;
        }
    }

    // Build output JSON
    json result;
    result["assignments"] = json::array();

    for (const auto &driver : drivers)
    {
        json assignment;
        assignment["driver_id"] = driver.id;
        assignment["route"] = driver.route_path;
        assignment["order_ids"] = driver.delivered_orders_history;
        result["assignments"].push_back(assignment);
    }

    // Calculate metrics
    double total_time = 0.0;
    double max_time = 0.0;

    for (const auto &order : orders)
    {
        total_time += order.completion_time;
        max_time = std::max(max_time, order.completion_time);
    }

    result["metrics"]["total_delivery_time_s"] = total_time;
    result["metrics"]["max_delivery_time_s"] = max_time;
    result["metrics"]["orders_delivered"] = orders_delivered;
    result["metrics"]["total_orders"] = total_orders;

    return result;
}
