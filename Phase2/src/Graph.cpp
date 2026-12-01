#include "Graph.hpp"
#include <queue>
#include <iostream>
#include <cmath>

// Constructor using nlohmann::json
Graph::Graph(nlohmann::json& data) {
    std::cerr << "[Graph] Constructed from JSON\n";
    
    id = data["meta"]["id"].is_string() ? std::hash<std::string>{}(data["meta"]["id"]) : 0;
    num_nodes = data["meta"]["nodes"].get<int>();
    nodes.resize(num_nodes);
    adj.resize(num_nodes);
    radj.resize(num_nodes);
    
    for(auto cur_node : data["nodes"]){
        int node_id = cur_node["id"].get<int>();
        nodes[node_id] = new Node();
        
        nodes[node_id]->id = node_id;
        nodes[node_id]->lat = cur_node["lat"].get<double>();
        nodes[node_id]->lon = cur_node["lon"].get<double>();
        // auto pois = cur_node["pois"];
    }
    
    for(auto cur_edge : data["edges"]){
        int edge_id = cur_edge["id"].get<int>();

        double length = cur_edge["length"].get<double>();
        bool oneway = cur_edge["oneway"].get<bool>();

        int u = cur_edge["u"].get<int>();
        int v = cur_edge["v"].get<int>();

        tail.push_back(u);
        head.push_back(v);
        weigth.push_back(length);

        adj[u].push_back({length, v, 1});
        radj[v].push_back({length, u, 1});
        if (!oneway){
            tail.push_back(v);
            head.push_back(u);
            weigth.push_back(length);
        
            adj[v].push_back({length, u, 1});
            radj[u].push_back({length, v, 1});
        }
    }
}

void Graph::print(){
    std::cout << num_nodes << tail.size();
    for(int i = 0; i < tail.size(); i++){
        std::cout << tail[i] << " " << head[i] << " " << weigth[i] << "\n";
    }
}

