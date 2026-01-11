#include "Graph.hpp"
#include "DeliveryScheduler.hpp"
#include <iostream>
#include <fstream>
#include <chrono>

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    try {
        // Load graph
        Graph graph;
        if (!graph.load_from_json(argv[1])) {
            std::cerr << "Failed to load graph." << std::endl;
            return 1;
        }

        // Load queries
        std::ifstream queries_file(argv[2]);
        if (!queries_file.is_open()) {
            std::cerr << "Cannot open queries file: " << argv[2] << std::endl;
            return 1;
        }

        json queries;
        queries_file >> queries;
        queries_file.close();

        // Validate queries format
        if (!queries.contains("events")) {
            std::cerr << "Error: queries.json missing 'events' field" << std::endl;
            return 1;
        }

        // Process queries
        json output;
        if (queries.contains("meta")) {
            output["meta"] = queries["meta"];
        } else {
            output["meta"] = json::object();
        }
        output["results"] = json::array();

        for (const auto& event : queries["events"]) {
            auto start_time = std::chrono::high_resolution_clock::now();

            try {
                // Determine if we should minimize max time or total time
                // For now, we'll use total time minimization as default
                bool min_max = false;
                if (event.contains("minimize_mode")) {
                    std::string mode = event["minimize_mode"];
                    min_max = (mode == "max_time");
                }

                json result = DeliveryScheduler::solve_delivery_scheduling(graph, event, min_max);

                auto end_time = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

                result["processing_time"] = duration.count();
                output["results"].push_back(result);

            } catch (const std::exception& e) {
                std::cerr << "Error processing query: " << e.what() << std::endl;
                json error_result;
                error_result["error"] = e.what();
                error_result["processing_time"] = 0;
                output["results"].push_back(error_result);
            }
        }

        // Write output
        std::ofstream output_file(argv[3]);
        if (!output_file.is_open()) {
            std::cerr << "Cannot open output file: " << argv[3] << std::endl;
            return 1;
        }

        output_file << output.dump(2);
        output_file.close();

        std::cout << "Processing completed. Output written to " << argv[3] << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Fatal error: " << e.what() << std::endl;
        return 1;
    }
}
