#pragma once

#include "Graph.hpp"
#include <vector>
#include <nlohmann/json.hpp>

class KShortestPaths {
public:
    // Data members for a computed path
    std::vector<std::vector<int>> paths;
    std::vector<double> distance;

    // Default constructor
    KShortestPaths() = default;

    // Optional constructor to create from nodes/edges
    KShortestPaths(const std::vector<std::vector<int>>& _p,
                 const std::vector<double>& _d)
        : paths(_p), distance(_d) {}

    // Functions to generate output json
    nlohmann::json to_json(int queryId) const;

    // Static algorithms that return a ShortestPath object
    static KShortestPaths Normal(const Graph& g, int src, int dest, int k);
    static KShortestPaths Heuristic(const Graph& g, int src, int dest, int k, double threshold);
    static KShortestPaths simpleHeuristic(Graph& g, int src, int dest, int k, double threshold);
};
