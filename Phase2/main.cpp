#include <nlohmann/json.hpp>
#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>
#include "Graph.hpp"
#include "Algorithms/KShortestPaths.hpp"
#include "routingkit/contraction_hierarchy.h"

using json = nlohmann::json;

json handle_ksp(json q, Graph& g){
    assert(q["source"].get<int>() < g.num_nodes);
    assert(q["target"].get<int>() < g.num_nodes);

    KShortestPaths ksp = KShortestPaths::Normal(g, q["source"].get<int>(), q["target"].get<int>(), q["k"].get<int>());
    // std::cout << q["source"] << " " << q["target"] << std::endl;
    // KShortestPaths ksph = KShortestPaths::Heuristic(g, q["source"].get<int>(), q["target"].get<int>(), q["k"].get<int>(), 100.0);
    return ksp.to_json(q["id"].get<int>());
}

json handle_ksph(json q, Graph& g){
    assert(q["source"].get<int>() < g.num_nodes);
    assert(q["target"].get<int>() < g.num_nodes);

    // KShortestPaths ksph = KShortestPaths::Heuristic(g, q["source"].get<int>(), q["target"].get<int>(), q["k"].get<int>(), q["overlap_threshold"].get<double>());
    KShortestPaths ksph = KShortestPaths::simpleHeuristic(g, q["source"].get<int>(), q["target"].get<int>(), q["k"].get<int>(), q["overlap_threshold"].get<double>());
    return ksph.to_json(q["id"].get<int>());
}

json handle_apx(json in, RoutingKit::ContractionHierarchyQuery& oracle, int num_nodes){
    
    json out;
    out["id"] = in["id"];
    out["distances"] = json::array();
    
    for (auto &q : in["queries"]) {
        assert(q["target"].get<int>() < num_nodes);
        assert(q["source"].get<int>() < num_nodes);
        int s = q["source"];
        int t = q["target"];

        oracle.reset();
        oracle.add_source(s);
        oracle.add_target(t);
        oracle.run();
        double d = oracle.get_distance();

        out["distances"].push_back({
            {"source", s},
            {"target", t},
            {"approx_shortest_distance", d}
        });
    }

    return out;
}

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    // Read graph from first file
    std::ifstream graph_file(argv[1]);
    if (!graph_file.is_open()) {
        std::cerr << "Failed to open " << argv[1] << std::endl;
        return 1;
    }
    json graph_json;
    graph_file >> graph_json;

    Graph g(graph_json);
    // Graph g(argv[1]);
    std::cerr << "Read Graph" << std::endl;
    // g.print();

    RoutingKit::ContractionHierarchy ch = RoutingKit::ContractionHierarchy::build(g.num_nodes, g.tail, g.head, g.weigth, 10);
    std::cerr << "Built CH" << std::endl;;
    RoutingKit::ContractionHierarchyQuery oracle(ch);
    
    /*
    Add your graph reading and processing code here
    Initialize any classes and data structures needed for query processing
    */
   
    //    Read queries from second file
   std::ifstream queries_file(argv[2]);
   if (!queries_file.is_open()) {
       std::cerr << "Failed to open " << argv[2] << std::endl;
       return 1;
    }
    json queries_json;
    queries_file >> queries_json;
    
    std::vector<json> results;
    int c = 0;
    for (const auto& query : queries_json["events"]) {
        c++;
        auto start_time = std::chrono::high_resolution_clock::now();
        
        /*
        Add your query processing code here
        Each query should return a json object which should be printed to sample.json
        */
       
       // Answer each query replacing the function process_query using 
       // whatever function or class methods that you have implemented
       json result;
       try{
           if(query["type"] == "k_shortest_paths"){
               result = handle_ksp(query, g);
            }else if(query["type"] == "k_shortest_paths_heuristic"){
                result = handle_ksph(query, g);
            }else if(query["type"] == "approx_shortest_path"){
                result = handle_apx(query, oracle, g.num_nodes);
            }else{
                result["done"] = false;
                result["error"] = "Invalid Query type:" + query["type"].get<std::string>();
            }
            
        } catch (const nlohmann::json::exception& e) {
            // JSON parsing or type errors
            result["done"]  = false;
            result["error"] = std::string("JSON error: ") + e.what();
        }
        catch (const std::exception& e) {
            // Standard library errors
            result["done"]  = false;
            result["error"] = std::string("Exception: ") + e.what();
        }
        catch (...) {
            // Any unknown error
            result["done"]  = false;
            result["error"] = "Unknown error occurred";
        }
    
        auto end_time = std::chrono::high_resolution_clock::now();
        result["processing_time"] = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        results.push_back(result);
    }

    std::ofstream output_file(argv[3]);
    if (!output_file.is_open()) {
        std::cerr << "Failed to open" << argv[3] << "for writing" << std::endl;
        return 1;
    }
    // std::cout<<"test"<<std::endl;
    json output;
    output["meta"] = queries_json["meta"];
    output["results"] = results;
    output_file << output.dump(4) << std::endl;

    output_file.close();
    return 0;
}
