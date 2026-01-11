#include "Graph.hpp"
#include <cmath>
// Constants for rough conversion of degrees to meters (approximation for small distances)
constexpr double LAT_TO_METER = 111000.0;
/**
 * @brief Helper function to create an Edge object from JSON data.
 */
void create_edge(
    const json &edge_json,
    std::string to_id,
    std::unordered_map<std::string, std::vector<Edge>> &adj_list)
{
    // The core cost for Phase 1 time calculation will rely on average_time.
    double length = edge_json.at("length");
    double avg_time_sec = edge_json.at("average_time");

    Edge edge;
    edge.to_node_id = to_id;
    edge.distance = length;
    edge.average_time_sec = avg_time_sec; // IMPORTANT: Store the time in the edge

    // Phase 1 Logic: Derive speed_limit (km/h) from length and time for compatibility.
    // Time (h) = Length (km) / Speed (km/h)
    // Speed (km/h) = Length (km) / Time (h)
    if (avg_time_sec > 0)
    {
        // Convert length (m) to km, and time (s) to h
        double length_km = length / 1000.0;
        double avg_time_h = avg_time_sec / 3600.0;

        // Handle the possibility that length/time is 0
        if (avg_time_h > 0.0)
        {
            edge.speed_limit = length_km / avg_time_h; // Speed in km/h
        }
        else
        {
            edge.speed_limit = 0.0; // Effectively infinite time cost
        }
    }
    else
    {
        // Fallback for missing time data: use a default high speed (e.g., 100 km/h) or 0.0
        edge.speed_limit = 100.0;
    }

    // Correct way to use the original u/v keys:
    adj_list[std::to_string(edge_json.at("u").get<int>())].push_back(edge);
}

/**
 * @brief Loads the graph structure (nodes and edges) from a JSON file.
 */
bool Graph::load_from_json(const std::string &graph_json_file_path)
{
    std::ifstream file(graph_json_file_path);
    if (!file.is_open())
    {
        std::cerr << "Error: Could not open graph JSON file: " << graph_json_file_path << std::endl;
        return false;
    }

    try
    {
        json data;
        file >> data;
        if (data.contains("meta") && data["meta"].is_array())
        {
            Graph_Id = data["meta"].at("id");
            No_of_nodes = data["meta"].at("nodes");
            description = data["meta"].at("nodes");
        }
        // 1. Parse Nodes
        if (data.contains("nodes") && data["nodes"].is_array())
        {
            for (const auto &node_json : data["nodes"])
            {
                Node node;
                // FIX: Node IDs are integers (0-based), convert to string for the map key.
                node.id = std::to_string(node_json.at("id").get<int>());
                node.lat = node_json.at("lat");
                node.lon = node_json.at("lon");
                nodes[node.id] = node;
            }
        }
        else
        {
            std::cerr << "Error: JSON missing 'nodes' array." << std::endl;
            return false;
        }

        // 2. Parse Edges
        if (data.contains("edges") && data["edges"].is_array())
        {
            for (const auto &edge_json : data["edges"])
            {

                // FIX: Edge IDs are integers, convert to string
                std::string u_id = std::to_string(edge_json.at("u").get<int>());
                std::string v_id = std::to_string(edge_json.at("v").get<int>());
                bool oneway = edge_json.at("oneway");

                if (nodes.count(u_id) && nodes.count(v_id))
                {

                    // --- 2a. Create U -> V Edge ---
                    Edge edge_uv;
                    double length = edge_json.at("length");
                    double avg_time_sec = edge_json.at("average_time");

                    edge_uv.to_node_id = v_id;
                    edge_uv.distance = length;
                    edge_uv.average_time_sec = avg_time_sec; // IMPORTANT: Store the time

                    if (avg_time_sec > 0)
                    {
                        double length_km = length / 1000.0;
                        double avg_time_h = avg_time_sec / 3600.0;
                        edge_uv.speed_limit = (avg_time_h > 0.0) ? (length_km / avg_time_h) : 0.0;
                    }
                    else
                    {
                        edge_uv.speed_limit = 100.0; // Default high speed if time is missing
                    }

                    adj_list[u_id].push_back(edge_uv);

                    // --- 2b. Add Reverse Edge if NOT one-way ---
                    if (!oneway)
                    {
                        Edge edge_vu;
                        edge_vu.to_node_id = u_id;
                        edge_vu.distance = length;
                        edge_vu.average_time_sec = avg_time_sec;   // IMPORTANT: Store the time
                        edge_vu.speed_limit = edge_uv.speed_limit; // Same speed/time properties

                        adj_list[v_id].push_back(edge_vu);
                    }
                }
                else
                {
                    std::cerr << "Warning: Edge references non-existent node: " << u_id << " -> " << v_id << std::endl;
                }
            }
        }
        else
        {
            std::cerr << "Error: JSON missing 'edges' array." << std::endl;
            return false;
        }
    }
    catch (const nlohmann::json::exception &e)
    {
        // Includes exceptions from missing keys (like length, u, v)
        std::cerr << "Error during JSON parsing: " << e.what() << std::endl;
        return false;
    }

    std::cout << "Graph loaded successfully. Nodes: " << nodes.size() << ", Edges: " << adj_list.size() << std::endl;
    return true;
}

/**
 * @brief Calculates the Euclidean distance between two nodes (approximation).
 */
double haversine(double lat1, double lon1, double lat2, double lon2)
{
    // Earth’s radius in kilometers
    const double R = 6371.0;

    // Convert degrees to radians
    auto deg2rad = [](double deg)
    {
        return deg * M_PI / 180.0;
    };

    double dLat = deg2rad(lat2 - lat1);
    double dLon = deg2rad(lon2 - lon1);

    lat1 = deg2rad(lat1);
    lat2 = deg2rad(lat2);

    // Haversine formula
    double a = std::sin(dLat / 2) * std::sin(dLat / 2) +
               std::cos(lat1) * std::cos(lat2) *
                   std::sin(dLon / 2) * std::sin(dLon / 2);
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));

    // Distance in kilometers
    return R * c;
}
double Graph::euclidean_distance(const std::string &id1, const std::string &id2) const
{
    // This function remains the same, relying on existing node data
    if (!nodes.count(id1) || !nodes.count(id2))
    {
        return std::numeric_limits<double>::infinity();
    }

    const auto &n1 = nodes.at(id1);
    const auto &n2 = nodes.at(id2);

    // Simple Euclidean distance on (lat, lon) scaled
    return haversine(n1.lat, n1.lon, n2.lat, n2.lon);
}

/**
 * @brief Placeholder for dynamic graph updates (traffic changes).
 */
void Graph::update_edge_speed(const std::string &from_id, const std::string &to_id, double new_speed)
{
    // This function remains the same, using the speed_limit attribute
    if (adj_list.count(from_id))
    {
        for (auto &edge : adj_list.at(from_id))
        {
            if (edge.to_node_id == to_id)
            {
                edge.speed_limit = new_speed;
                return;
            }
        }
    }
}

/**
 * @brief Build internal integer-based graph for faster computation
 */
void Graph::build_integer_graph()
{
    if (!int_adj_list.empty())
        return;

    // Create mapping from string IDs to integer indices
    int index = 0;
    for (const auto &node_pair : nodes)
    {
        id_to_index[node_pair.first] = index;
        index_to_id.push_back(node_pair.first);
        index++;
    }

    // Build integer adjacency list
    int_adj_list.resize(nodes.size());
    for (const auto &adj_pair : adj_list)
    {
        int u_index = id_to_index[adj_pair.first];
        for (const auto &edge : adj_pair.second)
        {
            if (id_to_index.count(edge.to_node_id))
            {
                int v_index = id_to_index[edge.to_node_id];
                int_adj_list[u_index].push_back({v_index, edge.distance});
            }
        }
    }
}

/**
 * @brief Get integer index for a node ID
 */
int Graph::get_node_index(const std::string &node_id) const
{
    auto it = id_to_index.find(node_id);
    return (it != id_to_index.end()) ? it->second : -1;
}

/**
 * @brief Get node ID from integer index
 */
std::string Graph::get_node_id(int index) const
{
    return (index >= 0 && index < index_to_id.size()) ? index_to_id[index] : "";
}

/**
 * @brief Dijkstra algorithm for landmark precomputation
 */
/**
 * @brief Dijkstra algorithm for landmark precomputation
 */
std::vector<double> Graph::dijkstra_from_node(int source_index, bool reverse) const
{
    std::vector<double> dist(nodes.size(), std::numeric_limits<double>::infinity());
    dist[source_index] = 0.0;

    using QueueElement = std::pair<double, int>;
    std::priority_queue<QueueElement, std::vector<QueueElement>, std::greater<QueueElement>> pq;
    pq.push({0.0, source_index});

    // Pre-build reverse graph if needed
    std::vector<std::vector<IntEdge>> reverse_adj;
    if (reverse)
    {
        reverse_adj.resize(int_adj_list.size());
        for (int i = 0; i < int_adj_list.size(); ++i)
        {
            for (const auto &edge : int_adj_list[i])
            {
                reverse_adj[edge.to_node_index].push_back({i, edge.distance});
            }
        }
    }

    const auto &neighbors = reverse ? reverse_adj : int_adj_list;

    while (!pq.empty())
    {
        double current_dist = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (current_dist > dist[u])
            continue;

        for (const auto &edge : neighbors[u])
        {
            int v = edge.to_node_index;
            double new_dist = dist[u] + edge.distance;
            if (new_dist < dist[v])
            {
                dist[v] = new_dist;
                pq.push({new_dist, v});
            }
        }
    }

    return dist;
}
/**
 * @brief Find farthest node from given distances
 */
int Graph::find_farthest_node(const std::vector<double> &distances) const
{
    int farthest_index = 0;
    double max_dist = 0.0;
    for (int i = 0; i < distances.size(); ++i)
    {
        if (distances[i] < std::numeric_limits<double>::infinity() && distances[i] > max_dist)
        {
            max_dist = distances[i];
            farthest_index = i;
        }
    }
    return farthest_index;
}

/**
 * @brief Precompute landmarks using Farthest Point Sampling
 */
void Graph::precompute_landmarks(int k)
{
    if (nodes.empty())
        return;

    auto start_time = std::chrono::high_resolution_clock::now();

    // Build integer graph first
    build_integer_graph();

    // Initialize landmark storage
    landmarks_from_dist.clear();
    landmarks_to_dist.clear();
    landmark_indices.clear();

    // Step 1: Pick random starting node and find farthest node as first landmark
    int first_node = 0; // Start with node 0
    auto dist_from_first = dijkstra_from_node(first_node, false);
    int landmark1 = find_farthest_node(dist_from_first);
    landmark_indices.push_back(landmark1);

    // Step 2: Iteratively select landmarks that maximize minimum distance to existing landmarks
    std::vector<double> min_dist_to_landmarks(nodes.size(), std::numeric_limits<double>::infinity());

    for (int landmark_count = 1; landmark_count < k; ++landmark_count)
    {
        // Update minimum distances to current set of landmarks
        auto dist_to_new_landmark = dijkstra_from_node(landmark_indices.back(), false);
        for (int i = 0; i < nodes.size(); ++i)
        {
            min_dist_to_landmarks[i] = std::min(min_dist_to_landmarks[i], dist_to_new_landmark[i]);
        }

        // Find next landmark as node with maximum minimum distance
        int next_landmark = 0;
        double max_min_dist = 0.0;
        for (int i = 0; i < nodes.size(); ++i)
        {
            if (min_dist_to_landmarks[i] > max_min_dist && min_dist_to_landmarks[i] < std::numeric_limits<double>::infinity())
            {
                max_min_dist = min_dist_to_landmarks[i];
                next_landmark = i;
            }
        }

        landmark_indices.push_back(next_landmark);
    }

    // Step 3: Precompute distances from and to each landmark
    for (int landmark_index : landmark_indices)
    {
        landmarks_from_dist.push_back(dijkstra_from_node(landmark_index, false)); // From landmark to all nodes
        landmarks_to_dist.push_back(dijkstra_from_node(landmark_index, true));    // From all nodes to landmark (reverse search)
    }

    landmarks_initialized = true;

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    std::cout << "Landmark precomputation completed in " << duration.count() << "ms. Selected " << landmark_indices.size() << " landmarks." << std::endl;
}

/**
 * @brief Get exact admissible heuristic using ALT algorithm
 */
double Graph::get_landmark_heuristic_exact(const std::string &u, const std::string &v) const
{
    if (!landmarks_initialized)
    {
        return euclidean_distance(u, v);
    }

    int u_index = get_node_index(u);
    int v_index = get_node_index(v);

    if (u_index == -1 || v_index == -1)
    {
        return euclidean_distance(u, v);
    }

    double max_lower_bound = 0.0;

    // Use triangle inequality with all landmarks
    for (int i = 0; i < landmark_indices.size(); ++i)
    {
        // Lower bound 1: |dist(u, L) - dist(v, L)|
        double bound1 = std::abs(landmarks_to_dist[i][u_index] - landmarks_to_dist[i][v_index]);

        // Lower bound 2: |dist(L, v) - dist(L, u)|
        double bound2 = std::abs(landmarks_from_dist[i][v_index] - landmarks_from_dist[i][u_index]);

        max_lower_bound = std::max(max_lower_bound, std::max(bound1, bound2));
    }

    return max_lower_bound;
}