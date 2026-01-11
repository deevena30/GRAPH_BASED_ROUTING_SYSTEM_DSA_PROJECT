// #include "json.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>
#include <set>
#include <unordered_set>
#include <algorithm>
#include <map>
#include <cmath>
#include "Graph.hpp"
#include "algorithms/algorithms.hpp"

using json = nlohmann::json;

// ------------------------------------------------------------
// Helper functions
// ------------------------------------------------------------

// Function to read JSON file
json read_json_file(const std::string &filepath)
{
    std::ifstream file(filepath);
    if (!file.is_open())
    {
        std::cerr << "Error: Could not open JSON file: " << filepath << std::endl;
        exit(1);
    }
    json data;
    try
    {
        file >> data;
    }
    catch (const json::exception &e)
    {
        std::cerr << "Error parsing JSON file " << filepath << ": " << e.what() << std::endl;
        exit(1);
    }
    return data;
}

// Function to process a single Shortest Path query
json process_shortest_path(Graph &graph, const json &query)
{
    Algorithm algo(graph);

    std::string start = std::to_string(query.at("source").get<int>());
    std::string end = std::to_string(query.at("target").get<int>());
    std::string objective = query.at("mode").get<std::string>();

    std::unordered_map<std::string, bool> forbidden_nodes;
    if (query.contains("constraints") && query.at("constraints").contains("forbidden_nodes"))
    {
        for (const auto &node_id_json : query.at("constraints").at("forbidden_nodes"))
        {
            forbidden_nodes[std::to_string(node_id_json.get<int>())] = true;
        }
    }

    std::unordered_set<std::string> forbidden_road_types;
    if (query.contains("constraints") && query.at("constraints").contains("forbidden_road_types"))
    {
        for (const auto &road_type_json : query.at("constraints").at("forbidden_road_types"))
        {
            if (!road_type_json.is_string())
            {
                std::cerr << "Warning: forbidden_road_type is not a string: " << road_type_json.type_name() << std::endl;
                continue;
            }
            forbidden_road_types.insert(road_type_json.get<std::string>());
        }
    }

    Algorithm::PathResult result = algo.shortest_path(
        start, end, objective, forbidden_nodes, forbidden_road_types);

    json response;
    response["id"] = query.at("id");

    if (result.path.empty())
    {
        response["possible"] = false;
    }
    else
    {
        response["possible"] = true;
        std::string cost_key = (objective == "time") ? "minimum_time" : "minimum_distance";
        response[cost_key] = round(result.total_cost * 100.0) / 100.0;

        json path_array = json::array();
        for (const auto &node_id_str : result.path)
        {
            try
            {
                path_array.push_back(std::stoi(node_id_str));
            }
            catch (...)
            {
                path_array.push_back(node_id_str);
            }
        }
        response["path"] = path_array;
    }

    return response;
}

json process_knn(Graph &graph, const json &query)
{
    json response;
    response["id"] = query.at("id");
    int k = query.at("k").get<int>();

    double lat = query.at("query_point").at("lat").get<double>();
    double lon = query.at("query_point").at("lon").get<double>();
    std::string start_node_id = graph.find_nearest_node_id(lat, lon);

    std::string poi_category = query.at("poi").get<std::string>();
    std::string metric = query.at("metric").get<std::string>();
    KNNAlgorithm knn_algo(graph);
    std::vector<std::pair<double, std::string>> results;

    if (metric == "euclidean")
    {
        results = knn_algo.find_k_nearest_poi_euclidean(lat, lon, poi_category, k);
    }
    else if (metric == "shortest_path")
    {
        std::string start_node = graph.find_nearest_node_id(lat, lon);
        results = knn_algo.find_k_nearest_poi_dijkstra(start_node, poi_category, k);
    }

    json nodes_array = json::array();
    for (const auto &[dist, node_id] : results)
    {
        try
        {
            nodes_array.push_back(std::stoi(node_id));
        }
        catch (...)
        {
            nodes_array.push_back(node_id);
        }
    }

    response["nodes"] = nodes_array;
    return response;
}

// ------------------------------------------------------------
// Unified Query Handlerx
// ------------------------------------------------------------
json process_query(Graph &graph, const json &query)
{
    std::string type = query.at("type").get<std::string>();
    json response;

    if (type == "shortest_path")
    {
        response = process_shortest_path(graph, query);
    }
    else if (type == "knn")
    {
        response = process_knn(graph, query);
    }
    else if (type == "remove_edge")
    {
        int edge_id = query.at("edge_id").get<int>();
        bool success = graph.remove_edge(edge_id);
        response["id"] = query.at("id");
        response["done"] = success;
    }
    else if (type == "modify_edge")
    {
        int edge_id = query.at("edge_id").get<int>();
        const json &patch = query.at("patch");
        bool success = graph.modify_edge(edge_id, patch);
        response["id"] = query.at("id");
        response["done"] = success;
    }
    else
    {
        std::cerr << "Warning: Unknown query type: " << type << std::endl;
        response = {{"error", "Unknown query type"}};
    }

    return response;
}

// ------------------------------------------------------------
// Main Function (matching lecturer structure)
// ------------------------------------------------------------
int main(int argc, char *argv[])
{
    
    if (argc != 4)
    {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    try
    {
        // --- Read graph ---
        std::cerr << "Loading graph from: " << argv[1] << std::endl;
        Graph graph;
        if (!graph.load_from_json(argv[1]))
        {
            std::cerr << "Failed to load graph: " << argv[1] << std::endl;
            return 1;
        }
        std::cerr << "Graph loaded successfully" << std::endl;

        std::cerr << "Starting preprocessing..." << std::endl;
        graph.preprocess();
        if (graph.get_nodes().size() < 1000)
        {
            std::cerr << "Graph is small, precomputing all-pairs shortest paths..." << std::endl;
            graph.precompute_all_pairs_shortest_paths();
        }
        else
        {
            std::cerr << "Graph is large, using landmark-based optimization..." << std::endl;
            graph.select_landmarks(16);
            graph.precompute_landmark_distances();
        }

        // --- Read queries ---
        std::cerr << "Loading queries from: " << argv[2] << std::endl;
        std::ifstream queries_file(argv[2]);
        if (!queries_file.is_open())
        {
            std::cerr << "Failed to open " << argv[2] << std::endl;
            return 1;
        }

        json queries_json;
        queries_file >> queries_json;
        queries_file.close();
        std::cerr << "Queries loaded successfully" << std::endl;

        std::cerr << "Extracting meta field..." << std::endl;
        json meta = queries_json["meta"];
        std::vector<json> results;
        auto start = std::chrono::high_resolution_clock::now();
        // --- Process each query ---
        int query_count = 0;
        for (const auto &query : queries_json["events"])
        {
            query_count++;
            std::cerr << "Processing query " << query_count << std::endl;
            auto start_time = std::chrono::high_resolution_clock::now();
            try
            {
                json result = process_query(graph, query);

                auto end_time = std::chrono::high_resolution_clock::now();
                double processing_time = std::chrono::duration<double, std::milli>(end_time - start_time).count();

                // Build ordered result: processing_time first, then id, then other fields
                // to match the expected output format from generator.py
                json ordered_result = json::object();
                ordered_result["processing_time"] = processing_time;

                // Add id field if present
                if (result.contains("id"))
                {
                    ordered_result["id"] = result["id"];
                }

                // Add all other fields (except id and processing_time)
                for (auto it = result.begin(); it != result.end(); ++it)
                {
                    if (it.key() != "id" && it.key() != "processing_time")
                    {
                        ordered_result[it.key()] = it.value();
                    }
                }

                results.push_back(ordered_result);
            }
            catch (const json::exception &e)
            {
                std::cerr << "JSON error in query " << query_count << ": " << e.what() << std::endl;
                std::cerr << "Query content: " << query.dump() << std::endl;
                throw;
            }
        }
        auto end = std::chrono::high_resolution_clock::now();
        std::cout << "Process Run Time:" << "" << std::chrono::duration<double, std::milli>(end - start).count() << std::endl;

        // --- Write output ---
        std::cerr << "Writing output to: " << argv[3] << std::endl;
        std::ofstream output_file(argv[3]);
        if (!output_file.is_open())
        {
            std::cerr << "Failed to open output file: " << argv[3] << std::endl;
            return 1;
        }

        json output;
        output["meta"] = meta;
        output["results"] = results;
        output_file << output.dump(4) << std::endl;

        output_file.close();
        std::cerr << "Output written successfully" << std::endl;
        return 0;
    }
    catch (const json::exception &e)
    {
        std::cerr << "JSON exception: " << e.what() << std::endl;
        return 1;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Exception: " << e.what() << std::endl;
        return 1;
    }
}
