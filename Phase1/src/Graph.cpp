#include "Graph.hpp"
#include <queue>
#include <iostream>
#include <cmath>

KDNode* BuildKD(std::vector<Node*>& nodes, int depth = 0) {
    if (nodes.empty()) return nullptr;

    int axis = depth % 2;
    auto comparator = [axis](Node* a, Node* b) {
        return (axis == 0) ? (a->lat < b->lat) : (a->lon < b->lon);
    };

    size_t median = nodes.size() / 2;
    std::nth_element(nodes.begin(), nodes.begin() + median, nodes.end(), comparator);

    KDNode* root = new KDNode(nodes[median]);

    std::vector<Node*> leftNodes(nodes.begin(), nodes.begin() + median);
    std::vector<Node*> rightNodes(nodes.begin() + median + 1, nodes.end());

    root->left = BuildKD(leftNodes, depth + 1);
    root->right = BuildKD(rightNodes, depth + 1);

    return root;
}


// Constructor using nlohmann::json
Graph::Graph(nlohmann::json& data) {
    std::cout << "[Graph] Constructed from JSON\n";

    id = data["meta"]["id"].is_string() ? std::hash<std::string>{}(data["meta"]["id"]) : 0;
    num_nodes = data["meta"]["nodes"].get<int>();
    nodes.resize(num_nodes);
    adj.resize(num_nodes);
    radj.resize(num_nodes);

    double max_latitude = 0.0;

    for(auto cur_node : data["nodes"]){
        int node_id = cur_node["id"].get<int>();
        nodes[node_id] = new Node();

        nodes[node_id]->id = node_id;
        
        nodes[node_id]->lat = cur_node["lat"].get<double>();
        if(nodes[node_id]->lat > max_latitude) max_latitude = nodes[node_id]->lat;
        nodes[node_id]->lon = cur_node["lon"].get<double>();

        auto pois = cur_node["pois"];

        nodes[node_id]->pois = {false};
        for(auto x : pois){
            std::string poi_type = x.get<std::string>();
            if(poi_type == "restaurant"){
                nodes[node_id]->pois[RESTAURANT] = true;
            }else if(poi_type == "hotel"){
                nodes[node_id]->pois[HOTEL] = true;
            }else if(poi_type == "petrol station"){
                nodes[node_id]->pois[PETROL_STATION] = true;
            }else if(poi_type == "atm"){
                nodes[node_id]->pois[ATM] = true;
            }else if(poi_type == "pharmacy"){
                nodes[node_id]->pois[PHARMACY] = true;
            }else if(poi_type == "hospital"){
                nodes[node_id]->pois[HOSPITAL] = true;
            }else{
                continue;
            }
        }
    }

    cos_max_latitude = cos(max_latitude * M_PI / 180.0);

    for(auto cur_edge : data["edges"]){
        int edge_id = cur_edge["id"].get<int>();
        auto e = new Edge();
        Edges[edge_id] = e;

        e->id = edge_id;
        e->open = true;
        e->average_time = cur_edge["average_time"].get<double>();
        e->length = cur_edge["length"].get<double>();
        e->oneway = cur_edge["oneway"].get<bool>();
        if (cur_edge.contains("speed_profile")) {
            for (auto &sp : cur_edge["speed_profile"])
                e->speed_profile.push_back(sp.get<double>());
        }

        auto typ = cur_edge["road_type"].get<std::string>();
        if(typ == "primary") e->road_type = PRIMARY;
        else if (typ == "secondary") e->road_type = SECONDARY;
        else if (typ == "tertiary") e->road_type = TERTIARY;
        else if (typ == "expressway") e->road_type = EXPRESSWAY;
        else if (typ == "local") e->road_type = LOCAL;
        else {
            std::cerr << "Invalid Road Type at Edge Id : " << e->id << "Defaulted to Local";
            e->road_type = LOCAL;
        }

        int u = cur_edge["u"];
        int v = cur_edge["v"];

        adj[u].push_back({e, nodes[v]});
        radj[v].push_back({e, nodes[u]});
        if (!e->oneway){
            adj[v].push_back({e, nodes[u]});
            radj[u].push_back({e, nodes[v]});
        }
    }

    std::vector<Node*> Nds(nodes);
    kdroot = BuildKD(Nds, 0);
}

// Retrieve edge by ID
Edge* Graph::getEdge(int edgeId) {
    // std::cout << "[Graph] getEdge() called with ID: " << edgeId << std::endl;
    if(Edges.find(edgeId) != Edges.end()){
        return Edges[edgeId];
    }

    return nullptr;
}

void Nearest(KDNode* root, std::pair<double, double> src, int k, int depth, std::priority_queue<std::pair<double, int>>& pq){
    if(root == nullptr) return;

    double dist = squaredDistance(root->node, src);
    if(pq.size() < k){
        pq.push({dist, root->node->id});
    }
    else if(dist < pq.top().first){
        pq.pop();
        pq.push({dist, root->node->id});
    }

    int axis = depth%2;
    double diff = (axis == 0)? (src.first - root->node->lat):(src.second - root->node->lon);

    if(diff < 0){
        Nearest(root->left, src, k, depth+1, pq);
        if(pq.size() < k || diff*diff < pq.top().first){
            Nearest(root->right, src, k, depth+1, pq);
        }
    }
    else{
        Nearest(root->right, src, k, depth+1, pq);
        if(pq.size()<k || diff*diff < pq.top().first){
            Nearest(root->left, src, k, depth+1, pq);
        }
    }

    return;
}

// Find nearest node
int Graph::nearestNode(double lat, double lon) const {
    std::priority_queue<std::pair<double, int>> pq;
    Nearest(kdroot, {lat, lon}, 1, 0, pq);
    return pq.top().second;
}

// PRINT for VERIFICATION
void Graph::print(){
    std::cout << "\n==================== GRAPH SUMMARY ====================\n";
    std::cout << "Graph ID: " << id
              << "\nNodes: " << nodes.size()
              << "\nEdges: " << Edges.size() << "\n";

    std::cout << "-------------------------------------------------------\n";
    std::cout << "Nodes:\n";
    for (const auto* n : nodes) {
        if (!n) continue;
        std::cout << "  Node " << n->id
                  << " (" << std::fixed << std::setprecision(4)
                  << n->lat << ", " << n->lon << ")";
        for(auto x : n->pois) std::cout << x;
        std::cout << "\n";
    }

    std::cout << "-------------------------------------------------------\n";
    std::cout << "Edges:\n";
    for (auto &kv : Edges) {
        Edge *e = kv.second;
        std::cout << "  Edge " << e->id
                  << " | is_open=" << e->open
                  << " | len=" << e->length
                  << " | avg_time=" << e->average_time
                  << " | oneway=" << (e->oneway ? "true" : "false")
                  << " | road_type=";

        switch (e->road_type) {
            case PRIMARY: std::cout << "primary"; break;
            case SECONDARY: std::cout << "secondary"; break;
            case TERTIARY: std::cout << "tertiary"; break;
            case LOCAL: std::cout << "local"; break;
            case EXPRESSWAY: std::cout << "expressway"; break;
        }

        std::cout << "\n";
    }

    std::cout << "-------------------------------------------------------\n";
    std::cout << "Adjacency List:\n";
    for (size_t u = 0; u < adj.size(); ++u) {
        if (adj[u].empty()) continue;
        std::cout << "  Node " << u << " -> ";
        for (auto [e, a] : adj[u]) {
            std::cout << "(Edge " << e->id << ", a=" << a->id << ", len=" << e->length << ") ";
        }
        std::cout << "\n";
    }

    std::cout << "=======================================================\n";
}
