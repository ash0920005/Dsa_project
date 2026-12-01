#include "Algorithms/KNN.hpp"
#include <nlohmann/json.hpp>
#include <queue>
using json = nlohmann::json;

//helper function for eucledian pathknn
void KNearest(KDNode* root, std::pair<double, double> src, int k, Nodetype pois, int depth, std::priority_queue<std::pair<double, int>>& pq){
    if(root == nullptr) return;

    double dist = squaredDistance(root->node, src);
    if(root->node->pois[pois]){
        if(pq.size() < k){
            pq.push({dist, root->node->id});
        }
        else if(dist < pq.top().first){
            pq.pop();
            pq.push({dist, root->node->id});
        }
    }

    int axis = depth%2;
    double diff = (axis == 0)? (src.first - root->node->lat):(src.second - root->node->lon);

    if(diff < 0){
        KNearest(root->left, src, k, pois, depth+1, pq);
        if(pq.size() < k || diff*diff < pq.top().first){
            KNearest(root->right, src, k, pois, depth+1, pq);
        }
    }
    else{
        KNearest(root->right, src, k, pois, depth+1, pq);
        if(pq.size()<k || diff*diff < pq.top().first){
            KNearest(root->left, src, k, pois, depth+1, pq);
        }
    }

    return;
}

KNN KNN::PathKNN(const Graph& g, int src, Nodetype landmark, int k) {
    
    std::priority_queue<
    std::pair<double, int>,
    std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>> pq;

    std::vector<double> dist(g.num_nodes, INF);
    std::vector<bool> visited(g.num_nodes, false);
    std::vector<int> result;

    pq.push({0.0, src});
    dist[src] = 0.0;

    while(!pq.empty() && result.size()<k){
        auto [d, u] = pq.top();
        pq.pop();

        if(d > dist[u]) continue;

        if(g.nodes[u]->pois[landmark]){
            result.push_back(u);
            if(result.size() == k) break;
        }

        for(auto [e, n] : g.adj[u]){
            int v = n->id;
            double nd = d + e->length;
            if(nd < dist[v]){
                dist[v] = nd;
                pq.push({nd, v});
            }
        }
    }

    return KNN(result);    
}

KNN KNN::EuclidianKNN(const Graph& g, std::pair<double, double> src, Nodetype pois, int k) {
    
    std::priority_queue<std::pair<double, int>> pq;
    
    KNearest(g.kdroot, src, k, pois, 0, pq);
    
    std::vector<int> result;
    
    while(!pq.empty()){
        result.push_back(pq.top().second);
        pq.pop();
    }
    
    reverse(result.begin(),result.end());
    return KNN(result);
}

json KNN::to_json(int queryId) const {
    json j;
    j["id"] = queryId;
    j["nodes"] = nodeIds;
    return j;
}
