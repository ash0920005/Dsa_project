#pragma once
#include "nlohmann/json.hpp"
#include <vector>
#include <unordered_map>
#include "Node.hpp"
const double INF = std::numeric_limits<double>::infinity();

struct Edge{
    double length;
    int to;
    double num_used;
};

class Graph{
    int id;
public:
    unsigned num_nodes;
    std::vector<Node*> nodes;
    std::vector<unsigned> tail;
    std::vector<unsigned> head;
    std::vector<double> weigth;
    std::vector<std::vector<Edge>> adj;
    std::vector<std::vector<Edge>> radj;

    Graph(nlohmann::json&);
    void print();
};
