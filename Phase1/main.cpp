#include <nlohmann/json.hpp>
#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>
#include "Graph.hpp"
#include "Algorithms/ShortestPath.hpp"
#include "Algorithms/KNN.hpp"
using json = nlohmann::json;

Nodetype str_to_nodetype(const std::string& s){
    if(s == "restaurant") return Nodetype::RESTAURANT;
    if(s == "hotel") return Nodetype::HOTEL;
    if(s == "hospital") return Nodetype::HOSPITAL;
    if(s == "petrol station") return Nodetype::PETROL_STATION;
    if(s == "pharmacy") return Nodetype::PHARMACY;
    if(s == "atm") return Nodetype::ATM;

    assert(false && "unknown node type");
}

json handle_sp(json q, const Graph& g){
    ShortestPath sp;
    std::string mode = q["mode"].get<std::string>();
    assert(q["source"].get<int>() < g.num_nodes);
    assert(q["target"].get<int>() < g.num_nodes);

    if(mode == "time"){
        sp = ShortestPath::timeDependentDijkstra(g, q["source"].get<int>(), q["target"].get<int>(), Constraints(q),  0.0);
    }else if(mode == "distance"){
        // sp = ShortestPath::dijkstra(g, q["source"].get<int>(), q["target"].get<int>(), Constraints(q));
        sp = ShortestPath::Bi_Astar(g, q["source"].get<int>(), q["target"].get<int>(), Constraints(q));
    }else{
        json j; j["id"] = q["id"];
        j["error"] = "Invalid Mode for Shortest Path";
        return j;
    }
    return sp.to_json(q["id"].get<int>(), mode);
}

json handle_knn(json q, const Graph& g){
    KNN nearest;
    std::string metric = q["metric"].get<std::string>();
    std::string p = q["poi"].get<std::string>();

    if(metric == "shortest_path"){
        int src = g.nearestNode(q["query_point"]["lat"], q["query_point"]["lon"]);
        nearest = KNN::PathKNN(g, src, str_to_nodetype(p), q["k"].get<int>());
    }else if(metric == "euclidean"){
        std::pair<double, double> src = { q["query_point"]["lat"], q["query_point"]["lon"] };
        nearest = KNN::EuclidianKNN(g, src, str_to_nodetype(p), q["k"].get<int>());
    }else{
        json j; j["id"] = q["id"];
        j["error"] = "Invalid Metric for KNN";
        return j;
    }

    return nearest.to_json(q["id"].get<int>());
}

json handle_remove(json q, Graph& g){
    json j; j["id"] = q["id"];
    auto e = g.getEdge(q["edge_id"].get<int>());
    if(e){
        if(e->open){
            e->open = false;
            j["done"] = true;
        }else{
            j["done"] = false;
        }
    }else{
        j["done"] = false;
    }

    return j;
}

json handle_modify(json q, Graph& g){
    json j; j["id"] = q["id"];
    Edge* e = g.getEdge(q["edge_id"].get<int>());
    
    if(!e || !q.contains("patch") || q["patch"].empty()){
        j["done"] = false;
        return j;
    }
    e->open = true;

    if(q["patch"].contains("length")){
        e->length = q["patch"]["length"].get<double>();
    }

    if(q["patch"].contains("speed_profile")){
        e->speed_profile = q["patch"]["speed_profile"].get<std::vector<double>>();
    }

    if(q["patch"].contains("average_time")){
        e->average_time = q["patch"]["average_time"].get<double>();
    }

    if(q["patch"].contains("road_type")){
        auto s = q["patch"]["road_type"];
        if(s == "primary")      e->road_type = Edgetype::PRIMARY;
        if(s == "secondary")    e->road_type = Edgetype::SECONDARY;
        if(s == "tertiary")     e->road_type = Edgetype::TERTIARY;
        if(s == "local")        e->road_type = Edgetype::LOCAL;
        if(s == "expressway")   e->road_type = Edgetype::EXPRESSWAY;
    }

    j["done"] = true;
    return j;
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
    /*
    Add your graph reading and processing code here
    Initialize any classes and data structures needed for query processing
    */
   
   // Read queries from second file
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

           if(query["type"] == "knn"){
               result = handle_knn(query, g);
            }else if(query["type"] == "shortest_path"){
                result = handle_sp(query, g);
            }else if(query["type"] == "remove_edge"){
                result = handle_remove(query, g);
            }else if(query["type"] == "modify_edge"){
                result = handle_modify(query, g);
            }else{
                result["done"] = false;
                result["error"] = "Invalid Query type:" + query["type"].get<std::string>();
            }
        } catch (const nlohmann::json::exception& e) {
            // JSON parsing or type errors
            result["done"]  = false;
            result["error"] = std::string("JSON error: ") + e.what();
        } catch (const std::exception& e) {
            // Standard library errors
            result["done"]  = false;
            result["error"] = std::string("Exception: ") + e.what();
        } catch (...) {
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
    // g.print();
    
    json output;
    output["meta"] = queries_json["meta"];
    output["results"] = results;
    output_file << output.dump(4) << std::endl;

    output_file.close();
    return 0;
}
