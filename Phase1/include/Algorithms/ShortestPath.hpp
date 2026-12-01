#pragma once

#include "Graph.hpp"
#include <unordered_set>

class Constraints {
	public:
	std::array<bool, EDGE_TYPE_COUNT> forbidden_road_types;
	std::unordered_set<int> forbidden_nodes;
	Constraints(nlohmann::json j);
};

void check_heuristic(const Graph& g);

class ShortestPath {
public:
    // Data members for a computed path
    std::vector<int> nodeIds;
    std::vector<int> edgeIds;
    double totalDistance = 0.0;
    double totalTime = 0.0;
    bool isValid = true;

    // Default constructor
    ShortestPath() = default;

    // Optional constructor to create from nodes/edges
    ShortestPath(const std::vector<int>& nodes,
                 const std::vector<int>& edges,
                 double distance,
                 double time,
                 bool validity)
        : nodeIds(nodes), edgeIds(edges),
          totalDistance(distance), totalTime(time), isValid(validity) {}

    // Functions to generate output json
    nlohmann::json to_json(int queryId, const std::string& mode) const;

    // Static algorithms that return a ShortestPath object
    static ShortestPath dijkstra(const Graph& g, int src, int dest, Constraints);
    static ShortestPath Bi_Astar(const Graph& g, int src, int dest, Constraints c);
    static ShortestPath A_star(const Graph& g, int src, int dest, Constraints c);
    static ShortestPath timeDependentDijkstra(const Graph& g, int src, int dest, Constraints, double currentTime);
};
