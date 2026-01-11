#pragma once

#include <string>
#include <unordered_map>
#include <vector>
#include "json.hpp"
#include <cmath>
#include <queue>
#include <limits>
#include <algorithm>

using json = nlohmann::json;

struct Node {
    int id;
    double lat;
    double lon;
    std::vector<std::string> pois;
};

struct Edge {
    int id;
    int u;
    int v;
    double length;  // meters
    double average_time;  // seconds
    bool oneway;
    std::string road_type;
    bool active = true;
};

class Graph {
private:
    std::unordered_map<int, Node> nodes;
    std::unordered_map<int, Edge> edges;
    std::unordered_map<int, std::vector<std::pair<int, int>>> adj_list; // node_id -> [(edge_id, neighbor_id)]

public:
    // Graph loading and basic operations
    bool load_from_json(const std::string& graph_json_file_path);

    // Node and Edge management
    void add_node(int id, double lat, double lon, const std::vector<std::string>& pois = {});
    void add_edge(int id, int u, int v, double length, double avg_time, bool oneway, const std::string& road_type);

    Node* get_node(int id);
    Edge* get_edge(int id);

    // Shortest path computation
    double compute_shortest_path(int source, int target, const std::string& mode = "distance",
                                const std::vector<int>& forbidden_nodes = {},
                                const std::vector<std::string>& forbidden_road_types = {});

    std::vector<int> get_shortest_path_nodes(int source, int target, const std::string& mode = "distance",
                                            const std::vector<int>& forbidden_nodes = {},
                                            const std::vector<std::string>& forbidden_road_types = {});

    // Edge operations
    void remove_edge(int edge_id);
    void modify_edge(int edge_id, const std::unordered_map<std::string, double>& patch);

    // Neighbors
    const std::vector<std::pair<int, int>>& get_neighbors(int node_id) const;

    // POI search
    std::vector<int> get_nodes_by_poi(const std::string& poi_type) const;

    // Euclidean distance
    double euclidean_distance(int id1, int id2) const;

    // Getters
    const std::unordered_map<int, Node>& get_nodes() const { return nodes; }
    const std::unordered_map<int, Edge>& get_edges() const { return edges; }
    size_t node_count() const { return nodes.size(); }
    size_t edge_count() const { return edges.size(); }
};
