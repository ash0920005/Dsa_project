#include <cmath>
#include "Algorithms/ShortestPath.hpp"
#include <nlohmann/json.hpp>
#include <queue>
#include <iostream>

using json = nlohmann::json;


// JSOM PARSING AND GENERATION
Constraints::Constraints(json q){
    auto j = q["constraints"];
    if (j.contains("forbidden_nodes")) {
        for (auto &n : j["forbidden_nodes"]) {
            forbidden_nodes.insert(n.get<int>());
        }
    }

    forbidden_road_types[PRIMARY] = false;
    forbidden_road_types[SECONDARY] = false;
    forbidden_road_types[TERTIARY] = false;
    forbidden_road_types[EXPRESSWAY] = false;
    forbidden_road_types[LOCAL] = false;
    
    if (j.contains("forbidden_road_types")) {
        for (auto &r : j["forbidden_road_types"]) {
            auto s = r;
            if (s == "primary") forbidden_road_types[PRIMARY] = true;
            else if (s == "secondary") forbidden_road_types[SECONDARY] = true;
            else if (s == "tertiary") forbidden_road_types[TERTIARY] = true;
            else if (s == "local") forbidden_road_types[LOCAL] = true;
            else if (s == "expressway") forbidden_road_types[EXPRESSWAY] = true;
        }
    }
}

json ShortestPath::to_json(int queryId, const std::string& mode) const {
    json j;
    j["id"] = queryId;
    j["possible"] = isValid;
    if (mode == "distance") j["minimum_time/minimum_distance"] = totalDistance;
    else j["minimum_time/minimum_distance"] = totalTime;
    j["path"] = nodeIds;
    return j;
}


double calculate_time(Edge* e, double m){
    if(e->speed_profile.empty()){
        return m + e->average_time;
    }

    auto distance_left = e->length;
    auto idx = static_cast<int>(m / 900) % 96;
    auto time_left = 900.0 - (m - 900*idx);

    while(distance_left > time_left * e->speed_profile[idx]){
        distance_left -= time_left * e->speed_profile[idx];
        m += time_left;

        idx = (idx + 1)%96;
        time_left = 900.0;
    }

    m += (distance_left/(e->speed_profile[idx]));

    return m;
}


ShortestPath ShortestPath::dijkstra(const Graph& g, int src, int dest, Constraints c) {
    int n = g.num_nodes;
    
    std::vector<double> dist(n, INF);
    std::vector<int> parent(n, -1);
    std::vector<int> edgeTaken(n, -1);
    
    // Min-heap priority queue
    std::priority_queue<
    std::pair<double, int>,
    std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>> pq;

    dist[src] = 0.0;
    pq.push({0.0, src});
    
    int pros = 0;

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        
        if(u == dest) break;
        if (d > dist[u]) continue; // Skip outdated entry
        pros++;

        // Loop over outgoing edges
        for (auto [edge, a] : g.adj[u]) {
            int v = a->id;
            if(!edge->open || c.forbidden_road_types[edge->road_type] || c.forbidden_nodes.find(v) != c.forbidden_nodes.end()) continue;
            double weight = edge->length; // use distance metric
            
            if (dist[u] + weight < dist[v]) {
                dist[v] = dist[u] + weight;
                parent[v] = u;
                edgeTaken[v] = edge->id;
                pq.push({dist[v], v});
            }
        }
    }
    
    // If destination not reachable
    if (dist[dest] == INF) {
        ShortestPath result;
        result.isValid = false;
        return result;
    }
    std::vector<int> pathNodes;
    std::vector<int> pathEdges;
    for (int v = dest; v != -1; v = parent[v]) {
        pathNodes.push_back(v);
        if (edgeTaken[v] != -1)
        pathEdges.push_back(edgeTaken[v]);
    }
    
    std::reverse(pathNodes.begin(), pathNodes.end());
    std::reverse(pathEdges.begin(), pathEdges.end());
    
    return ShortestPath(pathNodes, pathEdges, dist[dest], 0.0, true);
}


double toRad(double degree) {
    return degree * M_PI / 180.0;
}

double Heuristic(int u, int v, const Graph& g) {
    return 0.0;
    // double lat1 = g.nodes[u]->lat;
    // double lon1 = g.nodes[u]->lon;
    // double lat2 = g.nodes[v]->lat;
    // double lon2 = g.nodes[v]->lon;

    // double R = 6371000.0; 
    // double dLat = toRad(lat2 - lat1);
    // double dLon = toRad(lon2 - lon1);
    
    // double a = sin(dLat / 2) * sin(dLat / 2) +
    //            cos(toRad(lat1)) * cos(toRad(lat2)) * 
    //            sin(dLon / 2) * sin(dLon / 2);
    // double c = 2 * atan2(sqrt(a), sqrt(1 - a));
    
    // double straight_line_dist = R * c;

    // return straight_line_dist * 0.999; 
}


ShortestPath ShortestPath::Bi_Astar(const Graph& g, int src, int dest, Constraints c) {
    int n = g.num_nodes;
    
    std::vector<double> dist_forw(n, INF);
    std::vector<int> parent_forw(n, -1);
    // std::vector<int> edgeTaken_forw(n, -1);
    
    // Min-heap priority queue
    std::priority_queue<std::pair<double, int>,std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>> pq_forw;

    std::priority_queue<std::pair<double, int>,std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>> pq_back;

    std::vector<double> dist_back(n, INF);
    std::vector<int> parent_back(n, -1);
    // std::vector<int> edgeTaken_back(n, -1);

    dist_forw[src] = 0.0;
    pq_forw.push({0.0 + Heuristic(src, dest, g), src});

    dist_back[dest] = 0.0;
    pq_back.push({0.0 + Heuristic(dest, src, g), dest});

    const double INF_DIST = 1e18;

    double _Dist= INF_DIST;
    int meet_node= -1;

    while (!pq_forw.empty() && !pq_back.empty()) {
        
        if(pq_forw.top().first + pq_back.top().first >= _Dist){ break;}


        if(!pq_forw.empty()){
            auto [val, u] = pq_forw.top();
            pq_forw.pop();

            if(dist_forw[u] + Heuristic(u,dest,g) < _Dist){
                for (auto [edge, a] : g.adj[u]) {
                    int v = a->id;
                    if(!edge->open || c.forbidden_road_types[edge->road_type] || c.forbidden_nodes.find(v) != c.forbidden_nodes.end()) continue;
                    double weight = edge->length; // use distance metric
                    if (dist_forw[u] + weight < dist_forw[v]) {
                        dist_forw[v] = dist_forw[u] + weight;
                        parent_forw[v] = u;
                        // edgeTaken_forw[v] = edge->id;
                        pq_forw.push({ dist_forw[v]+Heuristic(v,dest,g) ,v});
                        if(dist_back[v] != INF_DIST){
                            double length= dist_forw[u] + weight+ dist_back[v];
                            if(length < _Dist){
                                _Dist = length;
                                meet_node = v;
                            }
                        }

                    }
                }
        
            }
        }


        if(!pq_back.empty()){
            auto [val, u] = pq_back.top();
            pq_back.pop();

            if(dist_back[u] + Heuristic(u,src,g) < _Dist){
                for (auto [edge, a] : g.radj[u]) {
                    int v = a->id;
                    if(!edge->open || c.forbidden_road_types[edge->road_type] || c.forbidden_nodes.find(v) != c.forbidden_nodes.end()) continue;
                    double weight = edge->length; // use distance metric
                    if (dist_back[u] + weight < dist_back[v]) {
                        dist_back[v] = dist_back[u] + weight;
                        parent_back[v] = u;
                        // edgeTaken_back[v] = edge->id;
                        pq_back.push({ dist_back[v]+Heuristic(v,src,g) , v});
                    if(dist_forw[v]!=INF_DIST){
                        double length= dist_back[u] + weight+ dist_forw[v];
                        if(length< _Dist){
                            _Dist=length;
                            meet_node=v;
                        }
                    }

                }
            }
        
            }
        }
    }
    // If destination not reachable
    if (meet_node == -1  || _Dist == INF_DIST) {
        ShortestPath result;
        result.isValid = false;
        return result;
    }
    
    // Reconstruct path
    std::vector<int> pathNodes;
    std::vector<int> pathEdges;
    int curr= meet_node;
    while (curr!=src) {
        pathNodes.push_back(curr);
        // pathEdges.push_back(edgeTaken_forw[curr]);
        curr = parent_forw[curr];
    }
    pathNodes.push_back(src);
    std::reverse(pathNodes.begin(), pathNodes.end());
    
    curr= meet_node;
    while (curr != dest){
        int next= parent_back[curr];
        pathNodes.push_back(next);
        curr=next;        
    }

    // Return as ShortestPath
    return ShortestPath(pathNodes, pathEdges, _Dist, 0.0, true);
    // return ShortestPath({1, 2, 3}, {}, 12.5, 5.5);
}



ShortestPath ShortestPath::timeDependentDijkstra(const Graph& g, int src, int dest, Constraints c, double time = 0.0) {
    int n = g.num_nodes;
    
    std::vector<double> reachTime(n, INF);
    std::vector<int> parent(n, -1);
    std::vector<int> edgeTaken(n, -1);
    
    // Min-heap priority queue
    std::priority_queue<
    std::pair<double, int>,
    std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>> pq;

    reachTime[src] = time;
    pq.push({time, src});
    
    int pros = 0;

    while (!pq.empty()) {
        auto [t, u] = pq.top();
        pq.pop();
        
        if(u == dest) break;
        if (t > reachTime[u]) continue; // Skip outdated entry
        pros++;

        // Loop over outgoing edges
        for (auto [edge, a] : g.adj[u]) {
            int v = a->id;
            if(!edge->open || c.forbidden_road_types[edge->road_type] || c.forbidden_nodes.find(v) != c.forbidden_nodes.end()) continue;

            auto &sp = edge->speed_profile;
            double weigth = edge->length;

            auto new_time = calculate_time(edge, reachTime[u]);
            
            if (new_time < reachTime[v]) {
                reachTime[v] = new_time;
                parent[v] = u;
                edgeTaken[v] = edge->id;
                pq.push({reachTime[v], v});
            }
        }
    }
    
    // If destination not reachable
    if (reachTime[dest] == INF) {
        ShortestPath result;
        result.isValid = false;
        return result;
    }
    
    // Reconstruct path
    std::vector<int> pathNodes;
    std::vector<int> pathEdges;
    for (int v = dest; v != -1; v = parent[v]) {
        pathNodes.push_back(v);
        if (edgeTaken[v] != -1)
        pathEdges.push_back(edgeTaken[v]);
    }
    
    std::reverse(pathNodes.begin(), pathNodes.end());
    std::reverse(pathEdges.begin(), pathEdges.end());
    
    // Return as ShortestPath
    return ShortestPath(pathNodes, pathEdges, 0.0, reachTime[dest], true);
}




struct State {
    double f;   // g + h
    double g;   // cost so far
    int node;

    bool operator>(const State& other) const {
        return f > other.f;
    }
};

// ShortestPath ShortestPath::A_star(const Graph& g, int src, int dest, Constraints c) {
//     int n = g.num_nodes;
    
//     std::vector<double> dist(n, INF);
//     std::vector<int> parent(n, -1);
//     std::vector<int> edgeTaken(n, -1);
    
//     // Min-heap priority queue
//     std::priority_queue<State, std::vector<State>, std::greater<State>> pq;


//     dist[src] = 0.0;
//     pq.push({heuristic(g, src, dest), 0.0, src});
    
//     int pros = 0;

//     while (!pq.empty()) {
//         auto [x, d, u] = pq.top();
//         pq.pop();
        
//         if(u == dest) break;
//         if (d > dist[u]) continue; // Skip outdated entry
//         pros++;

//         // Loop over outgoing edges
//         for (auto [edge, a] : g.adj[u]) {
//             int v = a->id;
//             if(!edge->open || c.forbidden_road_types[edge->road_type] || c.forbidden_nodes.find(v) != c.forbidden_nodes.end()) continue;
//             double weight = edge->length; // use distance metric
            
//             if (dist[u] + weight < dist[v]) {
//                 dist[v] = dist[u] + weight;
//                 parent[v] = u;
//                 edgeTaken[v] = edge->id;
//                 pq.push({heuristic(g, v, dest) + dist[v], dist[v], v});
//             }
//         }
//     }
    
//     // If destination not reachable
//     if (dist[dest] == INF) {
//         ShortestPath result;
//         result.isValid = false;
//         return result;
//     }
    
//     // Reconstruct path
//     std::vector<int> pathNodes;
//     std::vector<int> pathEdges;
//     for (int v = dest; v != -1; v = parent[v]) {
//         pathNodes.push_back(v);
//         if (edgeTaken[v] != -1)
//         pathEdges.push_back(edgeTaken[v]);
//     }
    
//     std::reverse(pathNodes.begin(), pathNodes.end());
//     std::reverse(pathEdges.begin(), pathEdges.end());
    
//     // Return as ShortestPath
//     return ShortestPath(pathNodes, pathEdges, dist[dest], 0.0, true);
//     // return ShortestPath({1, 2, 3}, {}, 12.5, 5.5);
// }
