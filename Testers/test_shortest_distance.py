import json
import networkx as nx
import random
import sys
import os

# ==========================================
# CONFIGURATION
# ==========================================
INPUT_GRAPH_FILE = "graph_phase1.json"
OUTPUT_QUERY_FILE = "query_distance_input2.json"
OUTPUT_SOLUTION_FILE = "query_distance_output.json"

NUM_QUERIES = 1000  # Generates 1000 queries
STRICT_ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]

def load_graph_from_json(filepath):
    """
    Loads the JSON graph and converts it to a NetworkX DiGraph.
    """
    if not os.path.exists(filepath):
        print(f"Error: {filepath} not found. Please run the graph generation script first.")
        sys.exit(1)

    with open(filepath, 'r') as f:
        data = json.load(f)

    G = nx.DiGraph()
    
    # Add nodes
    valid_nodes = set()
    for node in data['nodes']:
        G.add_node(node['id'], lat=node['lat'], lon=node['lon'])
        valid_nodes.add(node['id'])

    # Add edges
    # CRITICAL CHANGE: For distance mode, the primary weight is 'length'
    for edge in data['edges']:
        G.add_edge(
            edge['u'], 
            edge['v'], 
            id=edge['id'],
            weight=edge['length'],  # <--- Using Length here
            road_type=edge['road_type']
        )

    return G, list(valid_nodes)

def generate_queries(node_ids, count=10):
    """
    Generates random shortest_path queries with mode='distance'.
    """
    queries = []
    for i in range(1, count + 1):
        src = random.choice(node_ids)
        tgt = random.choice(node_ids)
        
        while src == tgt:
            tgt = random.choice(node_ids)

        constraints = {}
        
        # Randomly add Forbidden Nodes (30% chance)
        if random.random() < 0.3:
            forbidden = random.sample(node_ids, k=random.randint(1, 3))
            if src not in forbidden and tgt not in forbidden:
                constraints["forbidden_nodes"] = forbidden

        # Randomly add Forbidden Road Types (30% chance)
        if random.random() < 0.3:
            constraints["forbidden_road_types"] = random.sample(STRICT_ROAD_TYPES, k=1)

        query = {
            "type": "shortest_path",
            "id": i,
            "source": src,
            "target": tgt,
            "mode": "distance", # <--- Mode is Distance
            "constraints": constraints
        }
        queries.append(query)
    
    return queries

def solve_query(G, query):
    """
    Solves a single query using NetworkX Dijkstra.
    """
    source = query['source']
    target = query['target']
    constraints = query.get('constraints', {})
    
    forbidden_nodes = set(constraints.get('forbidden_nodes', []))
    forbidden_types = set(constraints.get('forbidden_road_types', []))

    if source in forbidden_nodes or target in forbidden_nodes:
        return {
            "id": query['id'],
            "possible": False,
            "minimum_time/minimum_distance": -1,
            "path": []
        }

    # Custom Weight Function
    def weight_func(u, v, d):
        # 1. Check Node Constraints
        if v in forbidden_nodes:
            return None
        
        # 2. Check Edge Constraints
        if d.get('road_type') in forbidden_types:
            return None
        
        # 3. Return Length
        return d.get('weight', float('inf'))

    try:
        # Calculate Path
        path = nx.dijkstra_path(G, source, target, weight=weight_func)
        
        # Calculate Total Distance
        total_dist = nx.dijkstra_path_length(G, source, target, weight=weight_func)
        
        return {
            "id": query['id'],
            "possible": True,
            "minimum_time/minimum_distance": round(total_dist, 4),
            "path": path
        }
        
    except nx.NetworkXNoPath:
        return {
            "id": query['id'],
            "possible": False,
            "minimum_time/minimum_distance": -1,
            "path": []
        }
    except Exception as e:
        print(f"Error processing query {query['id']}: {e}")
        return None

def main():
    print(f"[-] Loading graph from {INPUT_GRAPH_FILE}...")
    try:
        G, node_ids = load_graph_from_json(INPUT_GRAPH_FILE)
        print(f"[-] Graph loaded: {G.number_of_nodes()} nodes.")
    except Exception as e:
        print(f"Error loading graph: {e}")
        return

    # 1. Generate Queries
    print(f"[-] Generating {NUM_QUERIES} Distance queries...")
    queries_list = generate_queries(node_ids, count=NUM_QUERIES)
    
    input_json = {
        "meta": { "id": "qset_distance_only" },
        "events": queries_list
    }

    print(f"[-] Writing Inputs to {OUTPUT_QUERY_FILE}...")
    with open(OUTPUT_QUERY_FILE, 'w') as f:
        json.dump(input_json, f, indent=4)

    # 2. Solve Queries
    print(f"[-] Solving queries to generate ground truth...")
    results_list = []
    
    for q in queries_list:
        result = solve_query(G, q)
        if result:
            results_list.append(result)
            
    output_json = {
        "meta": { "id": "qset_distance_only" },
        "results": results_list
    }

    print(f"[-] Writing Outputs to {OUTPUT_SOLUTION_FILE}...")
    with open(OUTPUT_SOLUTION_FILE, 'w') as f:
        json.dump(output_json, f, indent=4)

    print("[-] Done.")

if __name__ == "__main__":
    main()