#pragma once

#include "Graph.hpp"
#include <unordered_set>

class KNN {
public:
    // Data members for a computed path
    std::vector<int> nodeIds;

    // Default constructor
    KNN() = default;

    // Optional constructor to create from nodes/edges
    KNN(const std::vector<int>& nodes)
        : nodeIds(nodes) {}

    // Functions to generate output json
    nlohmann::json to_json(int queryId) const;

    // Static algorithms that return a KNN object
    static KNN PathKNN(const Graph& g, int src, Nodetype poi, int k);
    static KNN EuclidianKNN(const Graph& g, std::pair<double, double> src, Nodetype poi, int k);
};
