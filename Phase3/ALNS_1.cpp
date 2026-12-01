#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <random>
#include <chrono>
#include <limits>
#include <numeric>
#include <iomanip>
#include <queue>
#include <fstream>
#include <string>
#include <sstream>
#include <map>
#include <set>
#include <functional>
#include "nlohmann/json.hpp"

using json = nlohmann::json;

// CONFIGURATION
const double TIME_LIMIT_PER_QUERY = 14.5;
const double INF = std::numeric_limits<double>::max();

enum ObjectiveType { MIN_TOTAL_DELIVERY_TIME, MIN_MAX_DELIVERY_TIME };
const ObjectiveType CURRENT_OBJECTIVE = MIN_TOTAL_DELIVERY_TIME;

// DATA STRUCTURES
struct Edge { int to; double weight; };

struct InsertionInfo {
    int driver_idx;
    int p_idx; 
    int d_idx; 
    double cost_increase;
};

struct Solution {
    // routes[i] stores TASK IDs
    // Task ID = 2*OrderIdx (Pickup) or 2*OrderIdx+1 (Delivery)
    // OrderIdx is 0-based (0 to M-1)
    std::vector<std::vector<int>> routes;
    std::vector<int> unassigned_orders; 
    std::vector<int> order_to_driver; 
    double cost;
};

// GLOBAL STATE
int NUM_NODES = 5000; 
std::vector<std::vector<Edge>> adj_list;
std::vector<double> dist_matrix;

int NUM_VEHICLES;
int NUM_ORDERS;
int DEPOT_NODE_ID;

std::vector<std::pair<int,int>> order_node_lookup; 
std::vector<int> index_to_real_order_id;

std::mt19937 rng(42);


inline int GET_NODE(int task_id) {
    int order_idx = task_id >> 1; // Divide by 2
    if (task_id & 1) return order_node_lookup[order_idx].second; // Odd = Delivery
    return order_node_lookup[order_idx].first; // Even = Pickup
}

inline bool IS_DELIVERY(int task_id) {
    return (task_id & 1); 
}

inline double get_dist(int u, int v) {
    if (u >= NUM_NODES || v >= NUM_NODES) return INF;
    return dist_matrix[u * NUM_NODES + v];
}

// GRAPH PREPROCESSING
void run_dijkstra_for_row(int start_node) {
    int row_offset = start_node * NUM_NODES;
    std::fill(dist_matrix.begin() + row_offset, dist_matrix.begin() + row_offset + NUM_NODES, INF);
    dist_matrix[row_offset + start_node] = 0.0;
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<std::pair<double, int>>> pq;
    pq.push({0.0, start_node});

    while (!pq.empty()) {
        double d_u = pq.top().first;
        int u = pq.top().second;
        pq.pop();
        if (d_u > dist_matrix[row_offset + u]) continue;
        for (const auto& edge : adj_list[u]) {
            if (dist_matrix[row_offset + u] + edge.weight < dist_matrix[row_offset + edge.to]) {
                dist_matrix[row_offset + edge.to] = dist_matrix[row_offset + u] + edge.weight;
                pq.push({dist_matrix[row_offset + edge.to], edge.to});
            }
        }
    }
}

void precompute_full_matrix() {
    dist_matrix.resize(NUM_NODES * NUM_NODES);
    for (int i = 0; i < NUM_NODES; ++i) run_dijkstra_for_row(i);
}

// COST FUNCTION
double calculate_cost(const Solution& sol) {
    double total_obj_value = 0.0;
    double max_route_time = 0.0;

    for (const auto& route : sol.routes) {
        if (route.empty()) continue;
        double current_time = 0.0;
        int prev_node = DEPOT_NODE_ID;

        for (int task : route) {
            int curr_node = GET_NODE(task);
            current_time += get_dist(prev_node, curr_node);
            
            if (CURRENT_OBJECTIVE == MIN_TOTAL_DELIVERY_TIME) {
                if (IS_DELIVERY(task)) total_obj_value += current_time;
            }
            prev_node = curr_node;
        }
        if (current_time > max_route_time) max_route_time = current_time;
    }

    double penalty = sol.unassigned_orders.size() * 1e9;
    return (CURRENT_OBJECTIVE == MIN_MAX_DELIVERY_TIME ? max_route_time : total_obj_value) + penalty;
}

// INSERTION LOGIC
InsertionInfo find_best_insertion(const std::vector<int>& route, int order_idx, int driver_id) {
    InsertionInfo best = {driver_id, -1, -1, INF};
    
    int p_node = order_node_lookup[order_idx].first;
    int d_node = order_node_lookup[order_idx].second;
    int n = route.size();

    static std::vector<double> arr;
    static std::vector<int> suff;
    if(arr.size() <= n+1) { arr.resize(n+2); suff.resize(n+2); }

    double t = 0; int prev = DEPOT_NODE_ID;
    for(int k=0; k<n; ++k) {
        int node = GET_NODE(route[k]);
        t += get_dist(prev, node);
        arr[k] = t;
        prev = node;
    }
    
    int d_count = 0;
    for(int k=n-1; k>=0; --k) {
        if(IS_DELIVERY(route[k])) d_count++;
        suff[k] = d_count;
    }
    suff[n] = 0;

    int prev_p_node = DEPOT_NODE_ID;
    for(int i=0; i<=n; ++i) {
        int next_p_node = (i<n) ? GET_NODE(route[i]) : DEPOT_NODE_ID;
        double diff_p = get_dist(prev_p_node, p_node) + get_dist(p_node, next_p_node) - get_dist(prev_p_node, next_p_node);

        for(int j=i; j<=n; ++j) {
            double added_cost = 0.0;
            
            if(j == i) { 
                int next_d_node = next_p_node;
                double cost_chain = get_dist(prev_p_node, p_node) + get_dist(p_node, d_node) + get_dist(d_node, next_d_node);
                double total_inc = cost_chain - get_dist(prev_p_node, next_d_node);

                if(CURRENT_OBJECTIVE == MIN_MAX_DELIVERY_TIME) {
                    added_cost = total_inc;
                } else {
                    double arr_prev = (i==0) ? 0.0 : arr[i-1];
                    added_cost = (arr_prev + get_dist(prev_p_node, p_node) + get_dist(p_node, d_node)) + (total_inc * suff[i]);
                }
            } else {
                int prev_d_node = GET_NODE(route[j-1]);
                int next_d_node = (j<n) ? GET_NODE(route[j]) : DEPOT_NODE_ID;
                double diff_d = get_dist(prev_d_node, d_node) + get_dist(d_node, next_d_node) - get_dist(prev_d_node, next_d_node);
                
                if(CURRENT_OBJECTIVE == MIN_MAX_DELIVERY_TIME) {
                    added_cost = diff_p + diff_d;
                } else {
                    double arr_d = (arr[j-1] + diff_p) + get_dist(prev_d_node, d_node);
                    added_cost = (diff_p * (suff[i] - suff[j])) + ((diff_p + diff_d) * suff[j]) + arr_d;
                }
            }
            if(added_cost < best.cost_increase) best = {driver_id, i, j+1, added_cost};
        }
        if(i<n) prev_p_node = GET_NODE(route[i]);
    }
    return best;
}

void random_removal(Solution& sol, int q) {
    std::vector<int> assigned;
    // order_to_driver is indexed 0 to NUM_ORDERS-1
    for(int i=0; i<NUM_ORDERS; ++i) {
        if(sol.order_to_driver[i] != -1) assigned.push_back(i);
    }
    if(assigned.empty()) return;
    
    std::shuffle(assigned.begin(), assigned.end(), rng);
    int count = std::min((int)assigned.size(), q);
    
    for(int i=0; i<count; ++i) {
        int oid = assigned[i];
        int v = sol.order_to_driver[oid];
        auto& r = sol.routes[v];
        
        int p_task = 2 * oid;
        int d_task = 2 * oid + 1;
        
        r.erase(std::remove(r.begin(), r.end(), p_task), r.end());
        r.erase(std::remove(r.begin(), r.end(), d_task), r.end());
        
        sol.order_to_driver[oid] = -1;
        sol.unassigned_orders.push_back(oid);
    }
}

void greedy_insertion(Solution& sol) {
    while(!sol.unassigned_orders.empty()) {
        int best_idx = -1;
        InsertionInfo best_move = {-1, -1, -1, INF};
        for(int i=0; i<sol.unassigned_orders.size(); ++i) {
            int oid = sol.unassigned_orders[i];
            for(int v=0; v<NUM_VEHICLES; ++v) {
                auto info = find_best_insertion(sol.routes[v], oid, v);
                if(info.cost_increase < best_move.cost_increase) { best_move = info; best_idx = i; }
            }
        }
        if(best_idx == -1) break;
        int oid = sol.unassigned_orders[best_idx];
        auto& r = sol.routes[best_move.driver_idx];
        
        r.insert(r.begin() + best_move.p_idx, 2 * oid);
        r.insert(r.begin() + best_move.d_idx, 2 * oid + 1);
        
        sol.order_to_driver[oid] = best_move.driver_idx;
        sol.unassigned_orders[best_idx] = sol.unassigned_orders.back();
        sol.unassigned_orders.pop_back();
    }
}

void regret_insertion_2(Solution& sol) {
    while(!sol.unassigned_orders.empty()) {
        int best_idx = -1; double max_regret = -1; InsertionInfo best_move = {-1,-1,-1, INF};
        for(int i=0; i<sol.unassigned_orders.size(); ++i) {
            int oid = sol.unassigned_orders[i];
            double best=INF, second=INF; InsertionInfo curr_best;
            for(int v=0; v<NUM_VEHICLES; ++v) {
                auto info = find_best_insertion(sol.routes[v], oid, v);
                if(info.cost_increase < best) { second = best; best = info.cost_increase; curr_best = info; } 
                else if(info.cost_increase < second) { second = info.cost_increase; }
            }
            double regret = (second==INF && best!=INF) ? best*100 : second - best;
            if(NUM_VEHICLES==1) regret = best;
            if(regret > max_regret) { max_regret = regret; best_idx = i; best_move = curr_best; }
        }
        if(best_idx == -1) break;
        int oid = sol.unassigned_orders[best_idx];
        auto& r = sol.routes[best_move.driver_idx];
        r.insert(r.begin() + best_move.p_idx, 2 * oid);
        r.insert(r.begin() + best_move.d_idx, 2 * oid + 1);
        sol.order_to_driver[oid] = best_move.driver_idx;
        sol.unassigned_orders[best_idx] = sol.unassigned_orders.back();
        sol.unassigned_orders.pop_back();
    }
}

Solution solve_alns(Solution initial_sol) {
    Solution current = initial_sol;
    Solution best = initial_sol;
    double temp = std::max(10.0, current.cost * 0.05);
    auto start = std::chrono::high_resolution_clock::now();
    int iter = 0;
    while(true) {
        iter++;
        if(iter % 50 == 0) {
            auto now = std::chrono::high_resolution_clock::now();
            if(std::chrono::duration<double>(now - start).count() > TIME_LIMIT_PER_QUERY) break;
        }
        Solution candidate = current;
        int q = 2 + (rng() % std::max(1, (int)(NUM_ORDERS * 0.3)));
        random_removal(candidate, q); 
        if(iter % 10 < 7) regret_insertion_2(candidate); else greedy_insertion(candidate);
        
        double cur_c = calculate_cost(current);
        double cand_c = calculate_cost(candidate);
        if(cand_c < best.cost) { best = candidate; current = candidate; best.cost = cand_c; }
        else if(cand_c < cur_c) { current = candidate; current.cost = cand_c; }
        else if(((double)rng()/rng.max()) < std::exp(-(cand_c - cur_c)/temp)) { current = candidate; current.cost = cand_c; }
        temp *= 0.9995;
    }
    return best;
}

// BRUTE FORCE SOLVER
Solution solve_brute_force() {
    Solution best_sol;
    // Initialize to INF so if check fails we see INF, not e-387
    best_sol.cost = INF; 
    
    double best_cost = INF;
    int total_tasks = 2 * NUM_ORDERS;

    // State for recursion
    std::vector<std::vector<int>> current_routes(NUM_VEHICLES);
    std::vector<bool> p_done(NUM_ORDERS, false); // 0-based index
    std::vector<bool> d_done(NUM_ORDERS, false); // 0-based index
    std::vector<int> p_vehicle(NUM_ORDERS, -1);  // Stores which vehicle took the pickup

    // Recursive Backtracking Lambda
    std::function<void(int)> backtrack = [&](int count) {
        // --- BASE CASE ---
        if (count == total_tasks) {
            Solution sol;
            sol.routes = current_routes;
            // Brute force doesn't need unassigned/order_to_driver logic 
            // for calculate_cost to work, but we clear unassigned just in case.
            sol.unassigned_orders.clear(); 
            
            double cost = calculate_cost(sol);
            
            // [FIX] Store the cost in the object!
            sol.cost = cost; 

            if (cost < best_cost) {
                best_cost = cost;
                best_sol = sol;
            }
            return;
        }

        // --- RECURSIVE STEP ---
        // Iterate through all orders (0 to M-1) to find the next valid task
        for (int i = 0; i < NUM_ORDERS; ++i) {
            
            // 1. Try assigning PICKUP for order i
            if (!p_done[i]) {
                p_done[i] = true;
                int task_id = 2 * i; // Pickup Task ID
                
                for (int v = 0; v < NUM_VEHICLES; ++v) {
                    // Optimization: Symmetry breaking. 
                    // If vehicle v is empty, and v > 0, and vehicle v-1 is also empty,
                    // skipping v avoids checking identical fleet permutations.
                    if (v > 0 && current_routes[v].empty() && current_routes[v-1].empty()) continue;

                    current_routes[v].push_back(task_id);
                    p_vehicle[i] = v;
                    
                    backtrack(count + 1);
                    
                    // Backtrack
                    current_routes[v].pop_back();
                }
                p_done[i] = false;
            } 
            // 2. Try assigning DELIVERY for order i
            // (Only valid if Pickup is done, but Delivery is not)
            else if (!d_done[i]) {
                d_done[i] = true;
                int task_id = 2 * i + 1; // Delivery Task ID
                int v = p_vehicle[i];    // Must use SAME vehicle as pickup
                
                current_routes[v].push_back(task_id);
                
                backtrack(count + 1);
                
                // Backtrack
                current_routes[v].pop_back();
                d_done[i] = false;
            }
        }
    };

    // Start recursion
    backtrack(0);
    return best_sol;
}

// PARSING & I/O
void parse_graph(nlohmann::json data){
    std::cerr << "[Graph] Constructed from JSON\n";

    NUM_NODES = data["meta"]["nodes"].get<int>();
    adj_list.resize(NUM_NODES);
    
    for(auto cur_edge : data["edges"]){
        double avg_time = cur_edge["average_time"].get<double>();
        bool oneway = cur_edge["oneway"].get<bool>();
        int u = cur_edge["u"].get<int>();
        int v = cur_edge["v"].get<int>();

        adj_list[u].push_back({v, avg_time});
        if (!oneway){
            adj_list[v].push_back({u, avg_time});
        }
    }
}

void parse_query(nlohmann::json q){
    NUM_VEHICLES = q["fleet"]["num_delievery_guys"].get<int>();
    DEPOT_NODE_ID = q["fleet"]["depot_node"].get<int>();
    // std::cout<<"test1"<<std::endl;
    // Clear lookups
    order_node_lookup.clear();
    index_to_real_order_id.clear();

    for(auto& order : q["orders"]){
        auto id = order["order_id"].get<int>();
        auto pick_up = order["pickup"].get<int>();
        auto dropof = order["dropoff"].get<int>();
        // std::cout<<"test2"<<std::endl;
        // Order index will be current size (0-based)
        order_node_lookup.push_back({pick_up, dropof});
        index_to_real_order_id.push_back(id);
    }
    NUM_ORDERS = order_node_lookup.size();
}

json to_json(const Solution& sol){
    nlohmann::json j;
    j["assignments"] = nlohmann::json::array();

    for (int driver = 0; driver < sol.routes.size(); driver++) {
        nlohmann::json entry;
        entry["driver_id"] = driver;

        std::vector<int> route_nodes;
        route_nodes.push_back(DEPOT_NODE_ID); // Start at depot

        std::set<int> unique_order_ids; // To store real order IDs

        for (int task_id : sol.routes[driver]) {
            int orderIdx = task_id >> 1;
            int node_id = (task_id & 1) ? order_node_lookup[orderIdx].second : order_node_lookup[orderIdx].first;
            route_nodes.push_back(node_id);
            
            // Map internal index -> Real Order ID
            unique_order_ids.insert(index_to_real_order_id[orderIdx]);
        }

        entry["route"] = route_nodes;
        entry["order_ids"] = std::vector<int>(unique_order_ids.begin(), unique_order_ids.end());
        j["assignments"].push_back(entry);
    }

    j["metrics"] = { {"total_delivery_time_s", sol.cost} };
    return j;
}


int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    // 1. Read Graph
    std::ifstream graph_file(argv[1]);
    if (!graph_file.is_open()) return 1;
    json graph_json;
    graph_file >> graph_json;

    parse_graph(graph_json);
    precompute_full_matrix();
   
    // 2. Read Queries
    std::ifstream queries_file(argv[2]);
    if (!queries_file.is_open()) return 1;
    json queries_json;
    queries_file >> queries_json;
    
    std::vector<json> results;
    int c = 0;
    for (const auto& query : queries_json["events"]) {
        c++;
        std::cerr << "Processing Query #" << c << "... ";
        auto start_time = std::chrono::high_resolution_clock::now();
        json result;
        parse_query(query);

        try {

            // --- RUN ALNS ---
            Solution sol;
            sol.routes.resize(NUM_VEHICLES);
            sol.order_to_driver.assign(NUM_ORDERS, -1); // 0-based
            sol.unassigned_orders.clear();
            for(int i=0; i<NUM_ORDERS; ++i) sol.unassigned_orders.push_back(i); // 0-based

            greedy_insertion(sol);
            sol.cost = calculate_cost(sol);
            Solution final_sol = solve_alns(sol);
            
            // --- RUN BRUTE FORCE (VALIDATION) ---
            // Only run if small enough to finish instantly
            // if (NUM_ORDERS <= 6) {
            //     std::cerr << "[Running Brute Force Check]... ";
            //     Solution bf_sol = solve_brute_force();
                
            //     double alns_cost = final_sol.cost;
            //     double bf_cost = bf_sol.cost;

            //     bf_cost = calculate_cost(bf_sol);
                
            //     std::cerr << "ALNS Cost: " << alns_cost << " | BF Cost: " << bf_cost;
                
            //     if (std::abs(alns_cost - bf_cost) < 1e-5) {
            //         std::cerr << " [MATCH]\n";
            //     } else if (alns_cost < bf_cost) {
            //          // This implies ALNS found something better (BF bug?) or float precision issues
            //         std::cerr << " [ALNS BETTER?!]\n";
            //     } else {
            //         std::cerr << " [ALNS Suboptimal]\n";
            //     }
            //     for(int i=0;i<bf_sol.routes[0].size();i++){
            //         std::cout<<bf_sol.routes[0][i]<<" ";
            //     }
            //     std::cout<<std::endl;
            //     for(int i=0;i<bf_sol.routes[1].size();i++){
            //         std::cout<<bf_sol.routes[1][i]<<" ";
            //     }
            //     std::cout<<std::endl;
            //     for(int i=0;i< final_sol.routes[0].size();i++){
            //         std::cout<< final_sol.routes[0][i]<<" ";
            //     }
            //     std::cout<<std::endl;
            //     for(int i=0;i< final_sol.routes[1].size();i++){
            //         std::cout<< final_sol.routes[1][i]<<" ";
            //     }

            //     std::cout<<std::endl;
            // } else {
            //     std::cerr << " (Skipping BF, too large)\n";
            // }
            result = to_json(final_sol);
        } catch (const nlohmann::json::exception& e) {
            // JSON parsing or type errors
            result["done"]  = false;
            result["error"] = std::string("JSON error: ") + e.what();
        }
        catch (const std::exception& e) {
            // Standard library errors
            result["done"]  = false;
            result["error"] = std::string("Exception: ") + e.what();
        }
        catch (...) {
            // Any unknown error
            result["done"]  = false;
            result["error"] = "Unknown error occurred";
        }
        
        auto end_time = std::chrono::high_resolution_clock::now();
        result["processing_time"] = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        results.push_back(result);
    }
    
    // 3. Output
    std::ofstream output_file(argv[3]);
    json output;
    output["meta"] = queries_json["meta"];
    output["results"] = results;
    output_file << output.dump(4) << std::endl;
    output_file.close();

    return 0;
}