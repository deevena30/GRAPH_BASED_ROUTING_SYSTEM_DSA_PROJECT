#include "Graph.hpp"
#include <fstream>
#include <iostream>
#include <unordered_set>

bool Graph::load_from_json(const std::string& graph_json_file_path) {
    std::ifstream file(graph_json_file_path);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open graph JSON file: " << graph_json_file_path << std::endl;
        return false;
    }

    try {
        json data;
        file >> data;

        // Parse nodes
        if (data.contains("nodes") && data["nodes"].is_array()) {
            for (const auto& node_json : data["nodes"]) {
                int id = node_json.at("id");
                double lat = node_json.at("lat");
                double lon = node_json.at("lon");
                std::vector<std::string> pois;

                if (node_json.contains("pois") && node_json["pois"].is_array()) {
                    for (const auto& poi : node_json["pois"]) {
                        pois.push_back(poi.get<std::string>());
                    }
                }

                add_node(id, lat, lon, pois);
            }
        } else {
            std::cerr << "Error: JSON missing 'nodes' array." << std::endl;
            return false;
        }

        // Parse edges
        if (data.contains("edges") && data["edges"].is_array()) {
            for (const auto& edge_json : data["edges"]) {
                int id = edge_json.at("id");
                int u = edge_json.at("u");
                int v = edge_json.at("v");
                double length = edge_json.at("length");
                double avg_time = edge_json.at("average_time");
                bool oneway = edge_json.at("oneway");
                std::string road_type = edge_json.at("road_type");

                add_edge(id, u, v, length, avg_time, oneway, road_type);
            }
        } else {
            std::cerr << "Error: JSON missing 'edges' array." << std::endl;
            return false;
        }

        std::cout << "Graph loaded successfully. Nodes: " << nodes.size() << ", Edges: " << edges.size() << std::endl;
        return true;

    } catch (const nlohmann::json::exception& e) {
        std::cerr << "Error during JSON parsing: " << e.what() << std::endl;
        return false;
    }
}

void Graph::add_node(int id, double lat, double lon, const std::vector<std::string>& pois) {
    Node node;
    node.id = id;
    node.lat = lat;
    node.lon = lon;
    node.pois = pois;
    nodes[id] = node;
    adj_list[id] = std::vector<std::pair<int, int>>();
}

void Graph::add_edge(int id, int u, int v, double length, double avg_time, bool oneway, const std::string& road_type) {
    Edge edge;
    edge.id = id;
    edge.u = u;
    edge.v = v;
    edge.length = length;
    edge.average_time = avg_time;
    edge.oneway = oneway;
    edge.road_type = road_type;
    edges[id] = edge;

    // Add to adjacency list
    adj_list[u].emplace_back(id, v);
    if (!oneway) {
        adj_list[v].emplace_back(id, u);
    }
}

Node* Graph::get_node(int id) {
    auto it = nodes.find(id);
    return (it != nodes.end()) ? &it->second : nullptr;
}

Edge* Graph::get_edge(int id) {
    auto it = edges.find(id);
    return (it != edges.end()) ? &it->second : nullptr;
}

void Graph::remove_edge(int edge_id) {
    auto it = edges.find(edge_id);
    if (it != edges.end()) {
        it->second.active = false;
    }
}

void Graph::modify_edge(int edge_id, const std::unordered_map<std::string, double>& patch) {
    auto it = edges.find(edge_id);
    if (it == edges.end()) {
        return;
    }

    Edge& edge = it->second;

    if (!edge.active) {
        edge.active = true;
    }

    for (const auto& [key, value] : patch) {
        if (key == "length") {
            edge.length = value;
        } else if (key == "average_time") {
            edge.average_time = value;
        }
    }
}

const std::vector<std::pair<int, int>>& Graph::get_neighbors(int node_id) const {
    static std::vector<std::pair<int, int>> empty;
    auto it = adj_list.find(node_id);
    return (it != adj_list.end()) ? it->second : empty;
}

std::vector<int> Graph::get_nodes_by_poi(const std::string& poi_type) const {
    std::vector<int> result;
    for (const auto& [id, node] : nodes) {
        if (std::find(node.pois.begin(), node.pois.end(), poi_type) != node.pois.end()) {
            result.push_back(id);
        }
    }
    return result;
}

double Graph::euclidean_distance(int id1, int id2) const {
    auto it1 = nodes.find(id1);
    auto it2 = nodes.find(id2);
    if (it1 == nodes.end() || it2 == nodes.end()) {
        return std::numeric_limits<double>::infinity();
    }

    double dlat = it1->second.lat - it2->second.lat;
    double dlon = it1->second.lon - it2->second.lon;
    return std::sqrt(dlat * dlat + dlon * dlon) * 111000; // Approximate conversion to meters
}

double Graph::compute_shortest_path(int source, int target, const std::string& mode,
                                   const std::vector<int>& forbidden_nodes,
                                   const std::vector<std::string>& forbidden_road_types) {
    std::vector<int> path = get_shortest_path_nodes(source, target, mode, forbidden_nodes, forbidden_road_types);
    if (path.empty()) {
        return -1.0;
    }

    double total_cost = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        int u = path[i];
        int v = path[i + 1];

        // Find edge between u and v
        auto it = adj_list.find(u);
        if (it != adj_list.end()) {
            for (const auto& [edge_id, neighbor_id] : it->second) {
                if (neighbor_id == v) {
                    Edge* edge = get_edge(edge_id);
                    if (edge) {
                        if (mode == "time") {
                            total_cost += edge->average_time;
                        } else {
                            total_cost += edge->length;
                        }
                    }
                    break;
                }
            }
        }
    }
    return total_cost;
}

std::vector<int> Graph::get_shortest_path_nodes(int source, int target, const std::string& mode,
                                               const std::vector<int>& forbidden_nodes,
                                               const std::vector<std::string>& forbidden_road_types) {
    if (nodes.find(source) == nodes.end() || nodes.find(target) == nodes.end()) {
        return {};
    }

    std::unordered_set<int> forbidden_node_set(forbidden_nodes.begin(), forbidden_nodes.end());
    std::unordered_set<std::string> forbidden_road_type_set(forbidden_road_types.begin(), forbidden_road_types.end());

    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pq;
    std::unordered_map<int, double> distances;
    std::unordered_map<int, int> parents;

    for (const auto& [id, node] : nodes) {
        distances[id] = std::numeric_limits<double>::infinity();
    }

    distances[source] = 0.0;
    pq.push({0.0, source});

    while (!pq.empty()) {
        auto [current_dist, u] = pq.top();
        pq.pop();

        if (u == target) {
            break;
        }

        if (current_dist > distances[u]) {
            continue;
        }

        // Get neighbors
        auto it = adj_list.find(u);
        if (it != adj_list.end()) {
            for (const auto& [edge_id, v] : it->second) {
                Edge* edge = get_edge(edge_id);

                if (!edge || !edge->active || forbidden_node_set.count(v) ||
                    forbidden_road_type_set.count(edge->road_type)) {
                    continue;
                }

                double cost = (mode == "time") ? edge->average_time : edge->length;
                double new_dist = distances[u] + cost;

                if (new_dist < distances[v]) {
                    distances[v] = new_dist;
                    parents[v] = u;
                    pq.push({new_dist, v});
                }
            }
        }
    }

    if (distances[target] == std::numeric_limits<double>::infinity()) {
        return {};
    }

    std::vector<int> path;
    int current = target;
    while (current != source) {
        path.push_back(current);
        current = parents[current];
    }
    path.push_back(source);
    std::reverse(path.begin(), path.end());

    return path;
}
