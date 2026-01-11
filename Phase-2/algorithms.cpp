#include "Algorithms.hpp"
#include "Graph.hpp"
using json = nlohmann::json;
using namespace std::chrono;
using NodeId = std::string;

//-------------------------------------------------------------------------------------------------------------
// HELPER FUNCTIONS AND STRUCTURES
//-------------------------------------------------------------------------------------------------------------


//-------------------------------------------------------------------------------------------------------------
// CYCLE DETECTION FUNCTION
//-------------------------------------------------------------------------------------------------------------

/**
 * @brief Check if a path contains any cycles (repeated nodes)
 */
bool has_cycle(const std::vector<std::string>& path) {
    std::unordered_set<std::string> visited;
    for (const auto& node : path) {
        if (visited.count(node)) {
            return true; // Cycle detected - node visited twice
        }
        visited.insert(node);
    }
    return false;
}

// Tuple for Priority Queue: (f_score, node_id)
using PQueueElement = std::pair<double, NodeId>;
struct Cand
{
    double cost;
    std::vector<int> path;
};

struct CandCmp
{
    bool operator()(const Cand &a, const Cand &b) const
    {
        if (a.cost != b.cost)
            return a.cost > b.cost; // lower cost first
        return a.path > b.path;     // tie-break by path
    }
};

static inline std::string serialize_path(const std::vector<int> &p)
{
    std::string s;
    s.reserve(p.size() * 4);
    for (size_t i = 0; i < p.size(); ++i)
    {
        if (i)
            s.push_back(',');
        s += std::to_string(p[i]);
    }
    return s;
}

static double path_cost_min_parallel(const Graph &g,
                                     const std::vector<int> &nodes,
                                     const std::string &mode)
{
    double total = 0.0;
    for (size_t i = 0; i + 1 < nodes.size(); ++i)
    {
        std::string u = std::to_string(nodes[i]);
        std::string v = std::to_string(nodes[i + 1]);

        auto it = g.get_adj_list().find(u);
        if (it == g.get_adj_list().end())
            return std::numeric_limits<double>::infinity();

        double best = std::numeric_limits<double>::infinity();
        for (const auto &e : it->second)
        {
            if (e.to_node_id == v)
            {
                double w = (mode == "time") ? e.average_time_sec : e.distance;
                if (std::isfinite(w))
                    best = std::min(best, w);
            }
        }
        if (!std::isfinite(best))
            return best;
        total += best;
    }
    return total;
}

//-------------------------------------------------------------------------------------------------------------
// YEN'S ALGORITHM STRUCTURES
//-------------------------------------------------------------------------------------------------------------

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

// Helper function for priority queue to get min-heap behavior
struct PathCompare
{
    bool operator()(const Path &a, const Path &b) const
    {
        return a.cost > b.cost; // For min-heap (lower cost first)
    }
};

// For storing banned edges
struct EdgeKey
{
    std::string from;
    std::string to;

    bool operator==(const EdgeKey &other) const
    {
        return from == other.from && to == other.to;
    }
};

struct EdgeKeyHash
{
    std::size_t operator()(const EdgeKey &key) const
    {
        return std::hash<std::string>{}(key.from) ^ (std::hash<std::string>{}(key.to) << 1);
    }
};

//-------------------------------------------------------------------------------------------------------------
// APPROXIMATE SHORTEST PATH WITH VARIABLE WEIGHT BASED ON ERROR %
//-------------------------------------------------------------------------------------------------------------

/**
 * @brief Weighted A* with ALT heuristic using variable ε based on acceptable error
 * ε = 1.0 + (acceptable_error_pct / 100.0)
 */
double run_approx_shortest_path_alt(
    Graph &graph, 
    const NodeId &source, 
    const NodeId &target,
    double epsilon,           // Calculated from error percentage
    long long time_limit_ms) 
{
    if (source == target) return 0.0;
    
    auto start_time = high_resolution_clock::now();
    
    // Priority queue for A*
    using QueueElement = std::pair<double, NodeId>;
    std::priority_queue<QueueElement, std::vector<QueueElement>, std::greater<QueueElement>> open_set;
    
    std::unordered_map<NodeId, double> g_score;
    std::unordered_set<NodeId> closed_set;
    
    // Initialize
    g_score[source] = 0.0;
    
    // Use your existing ALT heuristic with weighted ε
    double h_source = graph.get_landmark_heuristic_exact(source, target);
    double f_source = g_score[source] + (h_source * epsilon);
    
    open_set.push({f_source, source});
    
    int nodes_expanded = 0;
    
    while (!open_set.empty()) {
        // Check time limit
        auto current_time = high_resolution_clock::now();
        auto elapsed_ms = duration_cast<milliseconds>(current_time - start_time).count();
        if (elapsed_ms > time_limit_ms) {
            return std::numeric_limits<double>::infinity(); // Timeout
        }
        
        nodes_expanded++;
        
        auto [current_f, current] = open_set.top();
        open_set.pop();
        
        if (closed_set.count(current)) continue;
        closed_set.insert(current);
        
        // Found complete path to target
        if (current == target) {
            std::cout << "ALT Approx (ε=" << epsilon << "): Found path after " << nodes_expanded << " nodes" << std::endl;
            return g_score[current];
        }
        
        // Explore neighbors
        if (!graph.get_adj_list().count(current)) continue;
        
        for (const auto &edge : graph.get_adj_list().at(current)) {
            NodeId neighbor = edge.to_node_id;
            
            if (closed_set.count(neighbor)) continue;
            
            double tentative_g = g_score[current] + edge.distance;
            
            if (!g_score.count(neighbor) || tentative_g < g_score[neighbor]) {
                g_score[neighbor] = tentative_g;
                
                double h_neighbor = graph.get_landmark_heuristic_exact(neighbor, target);
                double f_neighbor = tentative_g + (h_neighbor * epsilon);
                
                open_set.push({f_neighbor, neighbor});
            }
        }
    }
    
    return std::numeric_limits<double>::infinity();
}

//-------------------------------------------------------------------------------------------------------------
// CORRECTED BATCH PROCESSOR WITH VARIABLE ε
//-------------------------------------------------------------------------------------------------------------

/**
 * @brief Processes batch queries with variable ε based on acceptable_error_pct
 */
json handle_approx_shortest_path_batch(
    Graph &graph,
    int query_id,
    const json &queries_json,
    long long time_budget_ms,
    double acceptable_error_pct)
{
    std::cout << "DEBUG: Starting handle_approx_shortest_path_batch" << std::endl;
    
    const json &queries = queries_json.at("queries");
    std::vector<json> results;
    
    double epsilon = 1.0 + (acceptable_error_pct / 100.0);
    
    auto batch_start = high_resolution_clock::now();
    long long total_queries = queries.size();
    
    std::cout << "ALT Approx Batch: " << total_queries << " queries, ε=" << epsilon 
              << " (" << acceptable_error_pct << "% error), budget: " << time_budget_ms << "ms" << std::endl;
    
    if (!graph.landmarks_initialized) {
        graph.precompute_landmarks(6);
    }
    
    for (long long i = 0; i < total_queries; ++i) {
        std::cout << "DEBUG: Processing query " << i << std::endl;
        
        const auto &query = queries[i];
        std::cout << "DEBUG: Query type: " << query.type_name() << std::endl;
        
        // Check time budget
        auto current_time = high_resolution_clock::now();
        auto elapsed_ms = duration_cast<milliseconds>(current_time - batch_start).count();
        if (elapsed_ms >= time_budget_ms) {
            std::cerr << "Time budget exceeded after " << i << "/" << total_queries << " queries" << std::endl;
            break;
        }
        
        try {
            std::cout << "DEBUG: Before source access" << std::endl;
            
            // DIRECT ACCESS without intermediate variables
            NodeId source, target;
            
            // Check if source exists and get its type
            if (!query.contains("source")) {
                throw std::runtime_error("Missing 'source' field");
            }
            std::cout << "DEBUG: Source type: " << query["source"].type_name() << std::endl;
            
            if (query["source"].is_number()) {
                source = std::to_string(query["source"].get<int>());
            } else if (query["source"].is_string()) {
                source = query["source"].get<std::string>();
            } else {
                throw std::runtime_error("Source has unexpected type: " + std::string(query["source"].type_name()));
            }
            
            std::cout << "DEBUG: Before target access" << std::endl;
            
            // Check if target exists and get its type
            if (!query.contains("target")) {
                throw std::runtime_error("Missing 'target' field");
            }
            std::cout << "DEBUG: Target type: " << query["target"].type_name() << std::endl;
            
            if (query["target"].is_number()) {
                target = std::to_string(query["target"].get<int>());
            } else if (query["target"].is_string()) {
                target = query["target"].get<std::string>();
            } else {
                throw std::runtime_error("Target has unexpected type: " + std::string(query["target"].type_name()));
            }
            
            std::cout << "DEBUG: Source: " << source << ", Target: " << target << std::endl;
            
            // Calculate time
            long long remaining_ms = time_budget_ms - elapsed_ms;
            long long remaining_queries = total_queries - i;
            long long time_per_query = std::max(1LL, remaining_ms / remaining_queries);
            
            double approx_distance = run_approx_shortest_path_alt(
                graph, source, target, epsilon, time_per_query);
            
            std::cout << "DEBUG: Before result construction" << std::endl;
            
            // SIMPLEST POSSIBLE RESULT CONSTRUCTION
            json result;
            result["source"] = query["source"];  // Direct assignment
            result["target"] = query["target"];  // Direct assignment  
            result["approx_shortest_distance"] = std::isinf(approx_distance) ? 99999.0 : std::round(approx_distance * 100.0) / 100.0;
            
            std::cout << "DEBUG: Result constructed successfully" << std::endl;
            
            results.push_back(result);
            
        } catch (const std::exception &e) {
            std::cerr << "ERROR in query " << i << ": " << e.what() << std::endl;
            std::cerr << "Query content: " << query.dump() << std::endl;
            
            // Absolute simplest fallback
            json result;
            result["source"] = "error";
            result["target"] = "error";
            result["approx_shortest_distance"] = 99999.0;
            results.push_back(result);
        }
        
        std::cout << "DEBUG: Finished query " << i << std::endl;
    }
    
    std::cout << "DEBUG: Returning final result" << std::endl;
    
    return {
        {"id", query_id},
        {"distances", results}
    };
}
//-------------------------------------------------------------------------------------------------------------
// K SHORTEST PATH USING YEN'S ALGORITHM WITH ALT HEURISTIC
//-------------------------------------------------------------------------------------------------------------

/**
 * @brief Run A* search with ALT heuristic for Yen's algorithm
 */
Path run_astar_alt(Graph &graph, const std::string &source, const std::string &target,
                   const std::unordered_set<EdgeKey, EdgeKeyHash> &banned_edges = {})
{
    if (source == target)
    {
        return {0.0, {source}};
    }

    using PQueueElement = std::pair<double, std::string>;
    std::priority_queue<PQueueElement, std::vector<PQueueElement>, std::greater<PQueueElement>> pq;

    std::unordered_map<std::string, double> g_score;
    std::unordered_map<std::string, std::string> came_from;
    std::unordered_set<std::string> closed_set;

    g_score[source] = 0.0;

    double h_source;
    if (graph.is_landmarks_initialized())
    {
        h_source = graph.get_landmark_heuristic_exact(source, target);
    }
    else
    {
        h_source = graph.euclidean_distance(source, target);
    }

    pq.push({h_source, source});

    while (!pq.empty())
    {
        auto [f_score, current] = pq.top();
        pq.pop();

        if (closed_set.count(current))
            continue;
        closed_set.insert(current);

        if (current == target)
        {
            // Reconstruct path
            std::vector<std::string> path;
            std::string node = target;
            while (node != source)
            {
                path.push_back(node);
                node = came_from[node];
            }
            path.push_back(source);
            std::reverse(path.begin(), path.end());
            return {g_score[target], path};
        }

        if (!graph.get_adj_list().count(current))
            continue;

        for (const auto &edge : graph.get_adj_list().at(current))
        {
            EdgeKey edge_key{current, edge.to_node_id};
            if (banned_edges.count(edge_key))
                continue;

            std::string neighbor = edge.to_node_id;
            double tentative_g_score = g_score[current] + edge.distance;

            if (!g_score.count(neighbor) || tentative_g_score < g_score[neighbor])
            {
                came_from[neighbor] = current;
                g_score[neighbor] = tentative_g_score;

                double h_neighbor;
                if (graph.is_landmarks_initialized())
                {
                    h_neighbor = graph.get_landmark_heuristic_exact(neighbor, target);
                }
                else
                {
                    h_neighbor = graph.euclidean_distance(neighbor, target);
                }

                double f_score_neighbor = tentative_g_score + h_neighbor;
                pq.push({f_score_neighbor, neighbor});
            }
        }
    }

    return {std::numeric_limits<double>::infinity(), {}};
}

/**
 * @brief Run A* search with ALT heuristic and banned nodes
 */
Path run_astar_alt_with_banned_nodes(Graph &graph, const std::string &source, const std::string &target,
                   const std::unordered_set<EdgeKey, EdgeKeyHash> &banned_edges = {},
                   const std::unordered_set<std::string> &banned_nodes = {})
{
    if (source == target)
    {
        return {0.0, {source}};
    }

    using PQueueElement = std::pair<double, std::string>;
    std::priority_queue<PQueueElement, std::vector<PQueueElement>, std::greater<PQueueElement>> pq;

    std::unordered_map<std::string, double> g_score;
    std::unordered_map<std::string, std::string> came_from;
    std::unordered_set<std::string> closed_set;

    g_score[source] = 0.0;

    double h_source;
    if (graph.is_landmarks_initialized())
    {
        h_source = graph.get_landmark_heuristic_exact(source, target);
    }
    else
    {
        h_source = graph.euclidean_distance(source, target);
    }

    pq.push({h_source, source});

    while (!pq.empty())
    {
        auto [f_score, current] = pq.top();
        pq.pop();

        if (closed_set.count(current))
            continue;
        closed_set.insert(current);

        if (current == target)
        {
            // Reconstruct path
            std::vector<std::string> path;
            std::string node = target;
            while (node != source)
            {
                path.push_back(node);
                node = came_from[node];
            }
            path.push_back(source);
            std::reverse(path.begin(), path.end());
            return {g_score[target], path};
        }

        if (!graph.get_adj_list().count(current))
            continue;

        for (const auto &edge : graph.get_adj_list().at(current))
        {
            EdgeKey edge_key{current, edge.to_node_id};
            if (banned_edges.count(edge_key))
                continue;

            std::string neighbor = edge.to_node_id;
            
            // CRITICAL: Skip banned nodes (except target)
            if (banned_nodes.count(neighbor) && neighbor != target)
                continue;

            double tentative_g_score = g_score[current] + edge.distance;

            if (!g_score.count(neighbor) || tentative_g_score < g_score[neighbor])
            {
                came_from[neighbor] = current;
                g_score[neighbor] = tentative_g_score;

                double h_neighbor;
                if (graph.is_landmarks_initialized())
                {
                    h_neighbor = graph.get_landmark_heuristic_exact(neighbor, target);
                }
                else
                {
                    h_neighbor = graph.euclidean_distance(neighbor, target);
                }

                double f_score_neighbor = tentative_g_score + h_neighbor;
                pq.push({f_score_neighbor, neighbor});
            }
        }
    }

    return {std::numeric_limits<double>::infinity(), {}};
}


/**
 * @brief Yen's algorithm for k-shortest paths
 */
json handle_k_shortest_paths_batch(
    Graph &graph,
    int query_id,
    const std::string &source,
    const std::string &target,
    int k,
    const std::string &mode)
{

    std::vector<Path> A;                                         // k-shortest paths
    std::priority_queue<Path, std::vector<Path>, PathCompare> B; // candidate paths (min-heap for easy access to best)

    // 1. Find the shortest path
    Path first_path = run_astar_alt(graph, source, target);
    if (first_path.cost == std::numeric_limits<double>::infinity())
    {
        // No path exists
        json output = {
            {"id", query_id},
            {"paths", json::array()}};
        return output;
    }

    A.push_back(first_path);

    for (int ki = 1; ki < k; ki++)
    {
        if (A.empty())
            break;

        Path prev_path = A.back();

        // Spur node ranges from first node to next-to-last node in previous path
        for (size_t i = 0; i < prev_path.nodes.size() - 1; i++)
{
    std::string spur_node = prev_path.nodes[i];
    std::vector<std::string> root_path(prev_path.nodes.begin(), prev_path.nodes.begin() + i + 1);

    // Remove edges from root path that are part of previous shortest paths
    std::unordered_set<EdgeKey, EdgeKeyHash> banned_edges;
    std::unordered_set<std::string> banned_nodes; // NEW: Ban nodes from root path
    
    // NEW: Ban all nodes in root path except the spur node
    for (size_t j = 0; j < root_path.size() - 1; j++) {
        banned_nodes.insert(root_path[j]);
    }

    for (const auto &path : A)
    {
        if (path.nodes.size() > i && std::equal(root_path.begin(), root_path.end(), path.nodes.begin()))
        {
            banned_edges.insert({path.nodes[i], path.nodes[i + 1]});
        }
    }

    // NEW: Use the improved A* with node banning
    Path spur_path = run_astar_alt_with_banned_nodes(graph, spur_node, target, banned_edges, banned_nodes);

            if (spur_path.cost != std::numeric_limits<double>::infinity())
            {
                // Combine root path and spur path
                std::vector<std::string> total_path = root_path;
                total_path.insert(total_path.end(), spur_path.nodes.begin() + 1, spur_path.nodes.end());

                // Calculate total cost
                double total_cost = 0.0;
                for (size_t j = 0; j < total_path.size() - 1; j++)
                {
                    const auto &edges = graph.get_adj_list().at(total_path[j]);
                    for (const auto &edge : edges)
                    {
                        if (edge.to_node_id == total_path[j + 1])
                        {
                            total_cost += edge.distance;
                            break;
                        }
                    }
                }

                Path candidate{total_cost, total_path};

                // NEW: Validate no cycles in the combined path
                if (has_cycle(total_path)) {
                    continue; // Skip this candidate - it has a cycle
                }


                // Check if candidate is new
                bool is_new = true;
                for (const auto &existing : A)
                {
                    if (existing == candidate)
                    {
                        is_new = false;
                        break;
                    }
                }
                if (is_new)
                {
                    // Convert priority_queue to vector to check contents
                    std::vector<Path> temp;
                    while (!B.empty())
                    {
                        temp.push_back(B.top());
                        B.pop();
                    }
                    for (const auto &existing_candidate : temp)
                    {
                        if (existing_candidate == candidate)
                        {
                            is_new = false;
                        }
                    }
                    // Restore the priority queue
                    for (const auto &item : temp)
                    {
                        B.push(item);
                    }
                }

                if (is_new)
                {
                    B.push(candidate);
                }
            }
        }

        if (B.empty())
        {
            break; // No more candidates
        }

        // Add the best candidate to A
        A.push_back(B.top());
        B.pop();

        // Keep B size manageable - remove worst candidates if too many
        if (B.size() > k * 2)
        {
            std::vector<Path> temp;
            for (int i = 0; i < k && !B.empty(); i++)
            {
                temp.push_back(B.top());
                B.pop();
            }
            // Clear and restore only the best k candidates
            while (!B.empty())
                B.pop();
            for (const auto &item : temp)
            {
                B.push(item);
            }
        }
    }

    // Prepare output
    json paths_array = json::array();
    for (const auto &path : A)
    {
        if (path.cost == std::numeric_limits<double>::infinity())
            continue;

        json path_obj;
        path_obj["cost"] = std::round(path.cost * 100.0) / 100.0; // Round to 2 decimal places

        json nodes_array = json::array();
        for (const auto &node : path.nodes)
        {
            // Convert back to integer IDs if they were stored as integers
            try
            {
                nodes_array.push_back(std::stoi(node));
            }
            catch (...)
            {
                nodes_array.push_back(node);
            }
        }
        path_obj["path"] = nodes_array;

        paths_array.push_back(path_obj);
    }

    json output = {
        {"id", query_id},
        {"paths", paths_array}};

    return output;
}

//-------------------------------------------------------------------------------------------------------------
// K SHORTEST PATH WITH HEURISTIC (GREEDY SELECTION)
//-------------------------------------------------------------------------------------------------------------

/**
 * @brief Greedy selection of diverse paths minimizing total system penalty
 */
std::vector<int> greedy_path_selection(const std::vector<Graph::Path> &candidates, int k, double overlap_threshold, double distance_penalty) {
    if (candidates.empty() || k <= 0) return {};
    
    std::vector<int> selected;
    std::vector<bool> used(candidates.size(), false);
    
    // Helper function to calculate overlap between two paths
    auto calculate_overlap = [](const Graph::Path &p1, const Graph::Path &p2) {
        std::unordered_set<std::string> edges1, edges2;
        
        // Convert paths to edge sets
        for (size_t i = 0; i < p1.nodes.size() - 1; i++) {
            edges1.insert(p1.nodes[i] + "-" + p1.nodes[i+1]);
        }
        for (size_t i = 0; i < p2.nodes.size() - 1; i++) {
            edges2.insert(p2.nodes[i] + "-" + p2.nodes[i+1]);
        }
        
        // Calculate overlap percentage
        int common_edges = 0;
        for (const auto &edge : edges1) {
            if (edges2.count(edge)) common_edges++;
        }
        
        return (double)common_edges / std::max(edges1.size(), edges2.size());
    };
    
    // Helper function to calculate total penalty for a selection
    auto calculate_total_penalty = [&](const std::vector<int> &selection) {
        double total_penalty = 0.0;
        
        for (int idx : selection) {
            const auto &path = candidates[idx];
            
            // Distance penalty = percentage difference from shortest + 0.1
            double shortest_cost = candidates[0].cost; // First path is shortest
            double distance_penalty_value = ((path.cost - shortest_cost) / shortest_cost) + 0.1;
            distance_penalty_value *= (distance_penalty / 100.0);  // Apply scaling from query parameter
            
            // Overlap penalty = count of paths with overlap > threshold
            double overlap_penalty = 0.0;
            for (int other_idx : selection) {
                if (other_idx != idx) {
                    double overlap = calculate_overlap(path, candidates[other_idx]);
                    if (overlap > overlap_threshold / 100.0) {
                        overlap_penalty += 1.0;
                    }
                }
            }
            
            total_penalty += overlap_penalty * distance_penalty_value;
        }
        
        return total_penalty;
    };
    
    // Step 1: Start with shortest path
    selected.push_back(0);
    used[0] = true;
    
    // Step 2: Greedily add paths that minimize penalty increase
    while (selected.size() < k && selected.size() < candidates.size()) {
        double min_penalty_increase = std::numeric_limits<double>::max();
        int best_candidate = -1;
        double current_penalty = calculate_total_penalty(selected);
        
        for (int i = 0; i < candidates.size(); i++) {
            if (used[i]) continue;
            
            std::vector<int> new_selection = selected;
            new_selection.push_back(i);
            double new_penalty = calculate_total_penalty(new_selection);
            double penalty_increase = new_penalty - current_penalty;
            
            if (penalty_increase < min_penalty_increase) {
                min_penalty_increase = penalty_increase;
                best_candidate = i;
            }
        }
        
        if (best_candidate != -1) {
            selected.push_back(best_candidate);
            used[best_candidate] = true;
        } else {
            break;
        }
    }
    
    return selected;
}

/**
 * @brief K Shortest Paths with Heuristic (Diverse Path Selection)
 */
json handle_k_shortest_paths_heuristic_batch(
    Graph &graph,
    int query_id,
    const std::string &source,
    const std::string &target,
    int k,
    double overlap_penalty,
    double distance_penalty) 
{
    // Step 1: Generate candidate paths using Yen's algorithm (more than k)
    int num_candidates = std::min(30, k * 6); // Generate more candidates for diversity
    auto exact_result = handle_k_shortest_paths_batch(graph, query_id, source, target, num_candidates, "distance");
    
    if (!exact_result.contains("paths") || exact_result["paths"].empty()) {
        return {{"id", query_id}, {"paths", json::array()}};
    }
    
    // Step 2: Convert JSON paths to Graph::Path objects
    std::vector<Graph::Path> candidates;
    for (const auto &path_json : exact_result["paths"]) {
        Graph::Path path;
        path.cost = path_json["cost"];
        for (const auto &node : path_json["path"]) {
            path.nodes.push_back(std::to_string(node.get<int>()));
        }
        candidates.push_back(path);
    }
    
    // Step 3: Use greedy selection to choose diverse paths
    auto selected_indices = greedy_path_selection(candidates, k, overlap_penalty, distance_penalty);    
    // Step 4: Prepare output
    json paths_array = json::array();
    for (int idx : selected_indices) {
        const auto &path = candidates[idx];
        
        json path_obj;
        path_obj["cost"] = std::round(path.cost * 100.0) / 100.0;
        
        json nodes_array = json::array();
        for (const auto &node : path.nodes) {
            try {
                nodes_array.push_back(std::stoi(node));
            } catch (...) {
                nodes_array.push_back(node);
            }
        }
        path_obj["path"] = nodes_array;
        paths_array.push_back(path_obj);
    }
    
    return {
        {"id", query_id},
        {"paths", paths_array}
    };
}