#include <set>
#include "Algorithms/KShortestPaths.hpp"
#include <queue>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <memory>
#include <cmath>
#include <limits>
#include <iostream>

using namespace std;
const double SPR_INF = 1e18;

struct SprPath {
    vector<int> nodes;
    double cost;
    
    SprPath() : cost(SPR_INF) {}
    SprPath(vector<int> n, double c) : nodes(std::move(n)), cost(c) {}
    
    // Greater operator for Min-Heap
    bool operator>(const SprPath& other) const {
        return cost > other.cost;
    }
    
    bool isValid() const {
        return !nodes.empty() && cost < SPR_INF;
    }
};

using EdgeKey = long long;
inline EdgeKey makeKey(int u, int v) {
    return ((long long)u << 32) | (unsigned int)v;
}

// Tree Node for Spur Paths
struct TreeNode {
    int removed_node;
    SprPath candidate_path;
    vector<shared_ptr<TreeNode>> children;
    weak_ptr<TreeNode> parent;
    
    TreeNode(int node, SprPath path) 
        : removed_node(node), candidate_path(std::move(path)) {}
};

// Mask System for fast node blocking
struct MaskSystem {
    vector<int> node_mask;
    int current_token;

    MaskSystem(int n) : node_mask(n, 0), current_token(1) {}

    void reset() {
        current_token++; 
        if (current_token == 0) { 
            fill(node_mask.begin(), node_mask.end(), 0);
            current_token = 1;
        }
    }

    void block(int node) {
        if(node >= 0 && node < node_mask.size())
            node_mask[node] = current_token;
    }
    
    bool isBlocked(int node) const {
        if(node < 0 || node >= node_mask.size()) return false;
        return node_mask[node] == current_token;
    }
};

//  Optimized A* Search Class
class OptimizedAStar {
    const Graph& g;
    const vector<double>& h_vals; // Reference to precomputed heuristics
    vector<double> g_score;
    vector<int> parent;
    vector<int> visited_token;
    int search_counter;
    
public:
    OptimizedAStar(const Graph& graph, const vector<double>& heuristics) 
        : g(graph), h_vals(heuristics), search_counter(0) {
        int n = g.num_nodes;
        g_score.resize(n);
        parent.resize(n);
        visited_token.resize(n, 0);
    }
    
    SprPath search(int source, int dest, 
                const MaskSystem& mask_sys, 
                const vector<int>& blocked_neighbors_from_source) {
        
        search_counter++;
        priority_queue<pair<double, int>, vector<pair<double, int>>, greater<>> pq;
        
        g_score[source] = 0.0;
        parent[source] = -1;
        visited_token[source] = search_counter;
        
        double f = 0.0 + h_vals[source];
        pq.push({f, source});
        
        while(!pq.empty()) {
            auto [cur_f, u] = pq.top();
            pq.pop();
            
            if (cur_f > g_score[u] + h_vals[u] + 1e-9) continue;
            if (u == dest) return constructPath(source, dest);
            
            for (const auto& edge_pair : g.adj[u]) {
                double w = edge_pair.length;
                int v = edge_pair.to; 
                if (mask_sys.isBlocked(v)) continue;
                
                // Block specific edges from source
                if (u == source) {
                    bool blocked = false;
                    for(int bn : blocked_neighbors_from_source) {
                        if(bn == v) { blocked = true; break; }
                    }
                    if(blocked) continue;
                }
                
                if (visited_token[v] != search_counter) {
                    g_score[v] = SPR_INF;
                    visited_token[v] = search_counter;
                }
                
                double new_g = g_score[u] + w;
                if (new_g < g_score[v]) {
                    g_score[v] = new_g;
                    parent[v] = u;
                    double new_f = new_g + h_vals[v];
                    pq.push({new_f, v});
                }
            }
        }
        
        return SprPath();
    }
    
private:
    SprPath constructPath(int src, int dest) {
        vector<int> p;
        int curr = dest;
        while(curr != -1) {
            p.push_back(curr);
            if(curr == src) break;
            curr = parent[curr];
        }
        reverse(p.begin(), p.end());
        return SprPath(p, g_score[dest]);
    }
};

//  KSP-SPR Logic
class KSP_SPR_Solver {
    const Graph& graph;
    int source, dest, K;
    vector<double> h_vals;
    vector<int> h_parent;
    
public:
    KSP_SPR_Solver(const Graph& g, int s, int d, int k) 
        : graph(g), source(s), dest(d), K(k) {}
    
    //Backward Dijkstra locally to build heuristics
    void buildHeuristics() {
        int n = graph.num_nodes;
        h_vals.assign(n, SPR_INF);
        h_parent.assign(n, -1);
        
        priority_queue<pair<double, int>, vector<pair<double, int>>, greater<>> pq;
        h_vals[dest] = 0.0;
        pq.push({0.0, dest});
        
        while(!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            
            if(d > h_vals[u]) continue;
            
            for(const auto& edge_pair : graph.radj[u]) {
                double w = edge_pair.length;
                int v = edge_pair.to; // Predecessor in forward graph
                
                double new_dist = d + w;
                if(new_dist < h_vals[v]) {
                    h_vals[v] = new_dist;
                    h_parent[v] = u;
                    pq.push({new_dist, v});
                }
            }
        }
    }
    
    vector<SprPath> run() {
        vector<SprPath> k_paths;
        
        // Heuristic
        buildHeuristics();
        if(h_vals[source] >= SPR_INF) return k_paths;
        
        // Initial Shortest Path
        vector<int> p1_nodes;
        int curr = source;
        while(curr != -1) {
            p1_nodes.push_back(curr);
            if(curr == dest) break;
            curr = h_parent[curr];
        }
        
        if(p1_nodes.empty() || p1_nodes.back() != dest) return k_paths;
        k_paths.push_back(SprPath(p1_nodes, h_vals[source]));
        
        // Setup SPR structures
        MaskSystem mask_sys(graph.num_nodes);
        OptimizedAStar astar(graph, h_vals);
        unordered_map<EdgeKey, shared_ptr<TreeNode>> tree_roots;
        priority_queue<SprPath, vector<SprPath>, greater<SprPath>> candidates;
        
        for (int k = 0; k < K; ++k) {
            if (k >= k_paths.size()) break;
            if (k_paths.size() == K) break;
            
            const SprPath& p_prev = k_paths[k];
            
            for (int i = 0; i < p_prev.nodes.size() - 1; ++i) {
                int spur_node = p_prev.nodes[i];
                
                mask_sys.reset();
                for(int j=0; j < i; ++j) {
                    mask_sys.block(p_prev.nodes[j]);
                }
                
                //Block edges leaving spur from existing paths matching prefix
                vector<int> blocked_edges_at_spur;
                for(const auto& existing_path : k_paths) {
                    if (existing_path.nodes.size() <= i) continue;
                    
                    bool prefix_same = true;
                    for(int r=0; r<=i; ++r) {
                        if(existing_path.nodes[r] != p_prev.nodes[r]) {
                            prefix_same = false; break;
                        }
                    }
                    if(prefix_same) {
                        blocked_edges_at_spur.push_back(existing_path.nodes[i+1]);
                    }
                }
                
                //Generate Spur Path
                int next_node_in_prev = p_prev.nodes[i+1];
                EdgeKey key = makeKey(spur_node, next_node_in_prev);
                
                SprPath spur_path;
                
                if (tree_roots.find(key) == tree_roots.end()) {
                    spur_path = astar.search(spur_node, dest, mask_sys, blocked_edges_at_spur);
                    if (spur_path.isValid()) {
                        tree_roots[key] = make_shared<TreeNode>(-1, spur_path);
                    }
                } else {
                    spur_path = retrieveOrCompute(tree_roots[key], spur_node, dest, mask_sys, blocked_edges_at_spur, astar);
                }
                
                if (spur_path.isValid()) {
                    // Combine Root + Spur
                    vector<int> total_nodes;
                    total_nodes.reserve(i + spur_path.nodes.size());
                    
                    for(int j=0; j<=i; ++j) total_nodes.push_back(p_prev.nodes[j]);
                    for(size_t j=1; j<spur_path.nodes.size(); ++j) total_nodes.push_back(spur_path.nodes[j]);
                    
                    //Prefix Cost
                    double prefix_cost = 0;
                    for(int j=0; j<i; ++j) {
                         // Linear scan of adjacency for weight
                         for(const auto& e : graph.adj[p_prev.nodes[j]]) {
                             if(e.to == p_prev.nodes[j+1]) { 
                                 prefix_cost += e.length; 
                                 break; 
                             }
                         }
                    }
                    
                    SprPath candidate(total_nodes, prefix_cost + spur_path.cost);
                    candidates.push(std::move(candidate));
                }
            }
            
            if (candidates.empty()) break;
            
            //Extract Best Unique Candidate
            bool found_new = false;
            while(!candidates.empty()) {
                SprPath best = candidates.top();
                candidates.pop();
                
                bool duplicate = false;
                for(const auto& ex : k_paths) {
                    if (ex.nodes == best.nodes) {
                        duplicate = true; break;
                    }
                }
                
                if(!duplicate) {
                    k_paths.push_back(std::move(best));
                    found_new = true;
                    break; 
                }
            }
            if(!found_new) break;
        }
        
        return k_paths;
    }
    
private:
    SprPath retrieveOrCompute(shared_ptr<TreeNode> node, int spur_node, int target,
                          const MaskSystem& mask_sys, 
                          const vector<int>& blocked_edges,
                          OptimizedAStar& astar) {
        
        // checking current candidate in tree node is valid
        bool valid = true;
        
        // Checking edge constraint
        if (node->candidate_path.nodes.size() > 1) {
            int next = node->candidate_path.nodes[1];
            for(int be : blocked_edges) {
                if(be == next) { valid = false; break; }
            }
        }
        
        // Checking node constraint
        if (valid) {
            for(int n : node->candidate_path.nodes) {
                if (mask_sys.isBlocked(n)) {
                    valid = false; break; 
                }
            }
        }
        
        if (valid) return node->candidate_path;
        
        //conflict node
        int conflict_node = -1;
        for(int n : node->candidate_path.nodes) {
            if (n == spur_node) continue;
            if (mask_sys.isBlocked(n)) {
                conflict_node = n;
                break;
            }
        }
        
        // Recursive check children
        if (conflict_node != -1) {
            for(auto& child : node->children) {
                if (child->removed_node == conflict_node) {
                    return retrieveOrCompute(child, spur_node, target, mask_sys, blocked_edges, astar);
                }
            }
        }
        
        //If no valid child, compute new
        SprPath new_p = astar.search(spur_node, target, mask_sys, blocked_edges);
        
        if (new_p.isValid()) {
            int cause = (conflict_node != -1) ? conflict_node : -1; 
            auto new_child = make_shared<TreeNode>(cause, new_p);
            node->children.push_back(new_child);
            return new_p;
        }
        
        return SprPath();
    }
};

//  KShortestPaths Implementation

KShortestPaths KShortestPaths::Normal(const Graph& g, int src, int dest, int k) {

    KSP_SPR_Solver solver(g, src, dest, k);
    
    vector<SprPath> found_paths = solver.run();
    
    // Convert format to KShortestPaths
    vector<vector<int>> output_paths;
    vector<double> output_dists;
    
    output_paths.reserve(found_paths.size());
    output_dists.reserve(found_paths.size());
    
    for(const auto& fp : found_paths) {
        output_paths.push_back(fp.nodes);
        output_dists.push_back(fp.cost);
    }
    
    return KShortestPaths(output_paths, output_dists);
}



struct PathNode {
    double cost;
    std::vector<int> path;

    bool operator>(const PathNode& o) const {
        return cost > o.cost;
    }
    bool operator<(const PathNode& o) const {
        return cost < o.cost;
    }
};


//  Safe Dajikstra Supporting Sparse Node Ids
static std::pair<std::vector<int>, double>
dijkstraSparse(const Graph& g, int src, int dest,
               const std::set<std::pair<int,int>>& bannedEdges,
               const std::vector<double>& revDist)
{
    //distance map
    std::vector<double> dist;
    std::vector<int> parent;

    using P = std::pair<double,int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    dist[src] = 0.0;
    pq.push({0.0 + revDist[src], src});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (u == dest) break;

        for (auto& e : g.adj[u]) {
            double w = e.length;
            int v = e.to;

            // temporarily banned edges 
            if (bannedEdges.count({u,v})) 
                continue;

            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                pq.push({dist[v] + revDist[v], v});
            }
        }
    }

    if (dist[dest] == INF)
        return {{}, INF};

    //path reconstruction
    std::vector<int> path;
    int cur = dest;
    while (cur != -1) {
        path.push_back(cur);
        cur = parent[cur];
    }
    std::reverse(path.begin(), path.end());

    return {path, dist[dest]};
}

//  Compute edge-overlap percentage
static double overlapPercentage(const std::vector<int>& A,
                                const std::vector<int>& B)
{
    std::set<std::pair<int,int>> E1, E2;

    for (int i=0;i+1<(int)A.size();i++)
        E1.insert({A[i],A[i+1]});
    for (int i=0;i+1<(int)B.size();i++)
        E2.insert({B[i],B[i+1]});

    if (E1.empty()) return 0.0;

    int common = 0;
    for (auto& e : E1)
        if (E2.count(e)) common++;

    return 100.0 * common / E1.size();
}

static std::vector<double>
reverseDijkstra(const Graph& g, int dest)
{
    std::vector<double> dist(g.num_nodes, INF);

    using P = std::pair<double,int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    dist[dest] = 0.0;
    pq.push({0.0, dest});

    while (!pq.empty()) {
        auto [d,u] = pq.top(); pq.pop();
        if (d != dist[u]) continue;

        for (auto& e : g.radj[u]) {
            double w = e.length;
            int v = e.to;

            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                pq.push({dist[v], v});
            }
        }
    }
    return dist;
}

//  Heuristic Path Scoring
static double heuristicScore(const std::vector<std::vector<int>>& chosen,
                             const std::vector<double>& chosenDists,
                             const std::vector<int>& candPath,
                             double candDist,
                             double shortestDist,
                             double overlapThreshold)
{
    // OVERLAP PENALTY
    int overlapPenalty = 0;
    for (size_t i=0;i<chosen.size();i++) {
        double ov = overlapPercentage(candPath, chosen[i]);
        if (ov > overlapThreshold)
            overlapPenalty++;
    }

    // DISTANCE PENALTY
    double distancePenalty =
        std::abs(candDist - shortestDist)/shortestDist + 0.1;

    return overlapPenalty * distancePenalty;
}

//  Find prefix-cost of a path (needed for Yen-style merges)
static double prefixCost(const Graph& g, const std::vector<int>& p)
{
    double cost = 0.0;
    for (int i=0;i+1<(int)p.size();i++) {
        int u = p[i];
        int v = p[i+1];
        for (auto& e : g.adj[u]) {
            if (e.to == v) {
                cost += e.length;
                break;
            }
        }
    }
    return cost;
}

//  MAIN HEURISTIC K-SHORTEST PATHS
KShortestPaths
KShortestPaths::Heuristic(const Graph& g,
                          int src,
                          int dest,
                          int K,
                          double overlapThreshold)
{
    //true shortest path
    auto revDist = reverseDijkstra(g, dest);
    auto [shortestPath, shortestDist] = dijkstraSparse(g, src, dest, {}, revDist);
    if (shortestDist == INF) {
        return KShortestPaths({}, {});
    }

    std::vector<std::vector<int>> chosenPaths;
    std::vector<double> chosenDists;

    chosenPaths.push_back(shortestPath);
    chosenDists.push_back(shortestDist);

    // Priority queue of candidate
    using PQ = std::priority_queue<PathNode, std::vector<PathNode>, std::greater<PathNode>>;
    PQ candidatePQ;

    //  Generating deviations for each chosen path
    for (int k = 1; k < K; k++)
    {
        // For every previously chosen best path (NOT just the last)
        for (const auto& basePath : chosenPaths)
        {
            int L = basePath.size();

            // deviation at each prefix point
            for (int i=0;i<L-1;i++)
            {
                int spurNode = basePath[i];

                // prefix root path
                std::vector<int> root(basePath.begin(), basePath.begin()+i);

                // Banning all edges in previously chosen paths that begin with root
                std::set<std::pair<int,int>> bannedEdges;

                for (const auto& p : chosenPaths) {
                    if (p.size() > i &&
                        std::equal(root.begin(), root.end(), p.begin()))
                    {
                        bannedEdges.insert({p[i], p[i+1]});
                    }
                }

                // Dajikstra from spur node to dest with banned edges
                auto [spurPath, spurCost] = dijkstraSparse(g, spurNode, dest, bannedEdges, revDist);
                if (spurCost == INF) continue;

                // Combine prefix + spur
                std::vector<int> newPath = root;
                newPath.insert(newPath.end(), spurPath.begin(), spurPath.end());

                // duplicates
                bool duplicate = false;
                for (auto& cp : chosenPaths)
                    if (cp == newPath) duplicate = true;
                if (duplicate) continue;

                //total path cost
                double totalCost = prefixCost(g, root) + spurCost;

                candidatePQ.push({ totalCost, newPath });
            }
        }

        if (candidatePQ.empty()) break;

        //  Select the next path with the BEST heuristic score
        double bestScore = INF;
        PathNode bestNode;
        std::vector<PathNode> popped;

        while (!candidatePQ.empty()) {
            PathNode cand = candidatePQ.top();
            candidatePQ.pop();
            popped.push_back(cand);

            double score = heuristicScore(chosenPaths,
                                          chosenDists,
                                          cand.path,
                                          cand.cost,
                                          shortestDist,
                                          overlapThreshold);

            if (score < bestScore) {
                bestScore = score;
                bestNode = cand;
            }
        }

        // Reinsert unused candidates
        for (auto& c : popped)
            if (!(c.path == bestNode.path))
                candidatePQ.push(c);

        //accepting best path
        chosenPaths.push_back(bestNode.path);
        chosenDists.push_back(bestNode.cost);
    }

    double score = 0.0;
    for(int i = 0; i < chosenPaths.size(); i++){
        score += heuristicScore(chosenPaths,
                             chosenDists,
                             chosenPaths[i],
                             chosenDists[i],
                             chosenDists[0],
                             overlapThreshold);
        }

    std::cout << score << std::endl;
    return KShortestPaths(chosenPaths, chosenDists);
}

pair<vector<int>, double> Dikstra_with_penality(Graph& g, int src, int dest, vector<double>& revDist, double threshold){
    std::vector<double> dist(g.num_nodes, INF);
    std::vector<int> parent(g.num_nodes, -1);
    std::vector<Edge*> edgeused(g.num_nodes, nullptr);

    using P = std::pair<double,int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    dist[src] = 0.0;
    pq.push({0.0 + revDist[src], src});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (u == dest) break;

        for (Edge& e : g.adj[u]) {
            double w = e.length * e.num_used;
            int v = e.to;

            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                edgeused[v] = &e;
                pq.push({dist[v] + revDist[v], v});
            }
        }
    }

    if (dist[dest] == INF)
        return {{}, INF};

    // Reconstruct path
    std::vector<int> path;
    double real_distance = 0.0;
    int cur = dest;
    while (cur != src) {
        real_distance += edgeused[cur]->length;
        path.push_back(cur);
        cur = parent[cur];
    }
    path.push_back(src);

    cur = dest;
    while (cur != src){
        edgeused[cur]->num_used = std::max(1.1, (1 + (real_distance/revDist[src] - 0.9)/(1 - threshold))) * 1.5;
        cur = parent[cur];
    }
    std::reverse(path.begin(), path.end());

    return {path, real_distance};
}

bool contains(vector<vector<int>> paths, vector<int> path){
    for(int i = 0; i < paths.size(); i++) if(path == paths[i]) return true;

    return false;
}

KShortestPaths KShortestPaths::simpleHeuristic(Graph& g, int src, int dest, int k, double thresholdpct){
    auto revDist = reverseDijkstra(g, dest);
    if(revDist[src] == 0) return KShortestPaths({{src}}, {{0}});
    vector<vector<int>> paths;
    vector<double> dists;
    for(int i = 0, j = 0; i < k && j < 100; j++){
        auto [path, dist] = Dikstra_with_penality(g, src, dest, revDist, thresholdpct/100);
        // if(contains(paths, path)) continue;;
        if(dist == INF) break;
        paths.push_back(path);
        dists.push_back(dist);
        i++;
    }

    for(int i = 0; i < g.num_nodes; i++){
        for(Edge& e : g.adj[i]){
            e.num_used = 1;
        }
    }
    return KShortestPaths(paths, dists);
}

nlohmann::json KShortestPaths::to_json(int queryId) const {
    nlohmann::json result;
    result["id"] = queryId;

    nlohmann::json arr = nlohmann::json::array();

    for (size_t i = 0; i < paths.size(); i++) {
        arr.push_back(
            // distance[i]
        {
            {"path", paths[i]},
            {"length", distance[i]}
        }
        );
    }

    result["paths"] = arr;
    return result;
}

