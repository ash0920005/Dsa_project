#pragma once

#include <array>
#define NUM_NODE_TYPES 6

enum Nodetype{
    RESTAURANT,
    HOSPITAL,
    PETROL_STATION,
    PHARMACY,
    HOTEL,
    ATM
};

struct Node{
    int id;
    double lat, lon;
    std::array<bool, NUM_NODE_TYPES> pois;

    Node(){};
};

struct KDNode {
    Node* node;
    KDNode* left;
    KDNode* right;
    KDNode(Node* n) : node(n), left(nullptr), right(nullptr) {}
};

double squaredDistance(const Node* a, const std::pair<double, double>& b);