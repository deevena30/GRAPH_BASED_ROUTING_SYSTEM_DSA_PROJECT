#pragma once
#include <bits/stdc++.h>
#include <cmath>
#include "json.hpp"
using json=nlohmann::json;
// --- MASTER JSON INCLUDE ---
// This file is the only place we directly include the large JSON library

// using json = nlohmann::json;

/**
 * @brief Represents a node (junction/location) in the graph.
 */
struct Node
{
    std::string id;
    double lat;                    // Latitude
    double lon;                    // Longitude
    std::vector<std::string> pois; // New field for Points of Interest
};

/**
 * @brief Represents an edge (road segment) in the graph.
 */
struct Edge
{
    std::string to_node_id;

    // Core attributes from JSON
    double distance;         // length in meters
    double average_time_sec; // New field: direct cost for Phase 1 time minimization
    bool is_oneway;          // New field: critical for graph building logic
    std::string road_type;
    // Note: The full speed_profile array is generally too complex to store per-edge in C++ structs
    // unless you define a fixed-size array or vector for it, but we can rely on derived speed.

    // Derived/Required attribute for Dijkstra's
    double speed_limit; // Calculated speed_limit (km/h) = distance/time. Used for consistency.
};

struct IntEdge
{
    int to_node_index;
    double distance;
};

/**
 * @brief Represents the main graph structure.
 */
class Graph
{
private:
    std::unordered_map<std::string, std::vector<Edge>> adj_list;
    std::unordered_map<std::string, Node> nodes;
    std::string Graph_Id;
    int No_of_nodes;
    std::string description;

public:
    // ALT Algorithm Data Structures
    std::unordered_map<std::string, int> id_to_index;
    std::vector<std::string> index_to_id;
    std::vector<std::vector<IntEdge>> int_adj_list;

    // Landmark distances
    std::vector<std::vector<double>> landmarks_from_dist;
    std::vector<std::vector<double>> landmarks_to_dist;
    std::vector<int> landmark_indices;
    bool landmarks_initialized = false;

    // Internal Dijkstra function for landmark precomputation
    std::vector<double> dijkstra_from_node(int source_index, bool reverse = false) const;
    int find_farthest_node(const std::vector<double> &distances) const;

    Graph() = default;

    double WEIGHTED_FACTOR = 0.0; // default value

    // Core Functions
    bool load_from_json(const std::string &graph_json_file_path);
    double euclidean_distance(const std::string &id1, const std::string &id2) const;
    void update_edge_speed(const std::string &from_id, const std::string &to_id, double new_speed);

    // ALT Algorithm Functions
    void precompute_landmarks(int k);
    double get_landmark_heuristic_exact(const std::string &u, const std::string &v) const;
    bool is_landmarks_initialized() const { return landmarks_initialized; }

    // Internal graph conversion
    void build_integer_graph();

    // Accessors
    const std::unordered_map<std::string, std::vector<Edge>> &get_adj_list() const { return adj_list; }
    bool node_exists(const std::string &node_id) const { return nodes.count(node_id) > 0; }
    const std::unordered_map<std::string, Node> &get_nodes() const { return nodes; }

    // This code is *inside* your Graph class
    void set_edge_costs(const std::string &mode);

    // Integer ID conversion
    int get_node_index(const std::string &node_id) const;
    std::string get_node_id(int index) const;

    // K-Shortest Paths using Yen's algorithm with ALT heuristic
    nlohmann::json handle_k_shortest_paths_batch(
        Graph &graph,
        int query_id,
        const std::string &source,
        const std::string &target,
        int k,
        const std::string &mode);

    // Helper structures for Yen's algorithm
    struct Path
    {
        double cost;
        std::vector<std::string> nodes;

        bool operator<(const Path &other) const
        {
            if (cost != other.cost)
                return cost < other.cost;
            return nodes < other.nodes;
        }

        bool operator==(const Path &other) const
        {
            return nodes == other.nodes;
        }
    };

    struct PathHash
    {
        std::size_t operator()(const Path &path) const
        {
            std::size_t seed = path.nodes.size();
            for (const auto &node : path.nodes)
            {
                seed ^= std::hash<std::string>{}(node) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            }
            return seed;
        }
    };
};