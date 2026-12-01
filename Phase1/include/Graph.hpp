#pragma once
#include "nlohmann/json.hpp"
#include <vector>
#include <unordered_map>
#include "Node.hpp"
const double INF = std::numeric_limits<double>::infinity();

#define EDGE_TYPE_COUNT 5
enum Edgetype{
    PRIMARY,
    SECONDARY,
    TERTIARY,
    LOCAL,
    EXPRESSWAY,
};

struct Edge{
    int id;
    int from, to;
    double length, average_time;
    std::vector<double> speed_profile;
    bool oneway, open;
    Edgetype road_type;
};


class Graph{
    int id;
    public:
    std::unordered_map<int, Edge*> Edges;
    double cos_max_latitude;
    int num_nodes;
    KDNode* kdroot;
    std::vector<Node*> nodes;
    std::vector<std::vector<std::pair<Edge*, Node*>>> adj;
    std::vector<std::vector<std::pair<Edge*, Node*>>> radj;

    Graph(nlohmann::json&);
    Edge* getEdge(int);

    int nearestNode(double, double) const;
    void print();
};
