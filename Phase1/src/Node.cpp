#include "Node.hpp"

double squaredDistance(const Node* a, const std::pair<double, double>& b){
    double dlat = a->lat - b.first;
    double dlon = a->lon - b.second;
    return dlat * dlat + dlon * dlon;
}