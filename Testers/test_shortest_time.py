import json
import networkx as nx
import random
import sys
import os

# ==========================================
# CONFIGURATION
# ==========================================
INPUT_GRAPH_FILE = "graph_phase1.json"
OUTPUT_QUERY_FILE = "query_time_input2.json"
OUTPUT_SOLUTION_FILE = "query_time_output.json"

NUM_QUERIES = 100  # Number of test cases to generate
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
    
    # Add nodes (though strictly only edges are needed for routing, 
    # we need node IDs to verify existence)
    valid_nodes = set()
    for node in data['nodes']:
        G.add_node(node['id'], lat=node['lat'], lon=node['lon'])
        valid_nodes.add(node['id'])

    # Add edges
    for edge in data['edges']:
        # Ensure we use the 'average_time' as the weight for time-based routing
        G.add_edge(
            edge['u'], 
            edge['v'], 
            id=edge['id'],
            weight=edge['average_time'],  # PRIMARY WEIGHT
            road_type=edge['road_type']
        )
        # If the graph in JSON is not strictly one-way, check 'oneway' flag.
        # The previous script generates Directed edges, so we assume strict direction 
        # unless we want to add the reverse edge manually. 
        # Assuming the JSON contains all directed edges explicitly.

    return G, list(valid_nodes)

def generate_queries(node_ids, count=10):
    """
    Generates random shortest_path queries with constraints.
    """
    queries = []
    for i in range(1, count + 1):
        src = random.choice(node_ids)
        tgt = random.choice(node_ids)
        
        # Ensure source != target
        while src == tgt:
            tgt = random.choice(node_ids)

        constraints = {}
        
        # Add Forbidden Nodes (Randomly)
        if random.random() < 0.3:
            # Pick 1-3 random nodes to forbid
            forbidden = random.sample(node_ids, k=random.randint(1, 3))
            # Ensure source and target are not in forbidden (trivial impossibility)
            if src not in forbidden and tgt not in forbidden:
                constraints["forbidden_nodes"] = forbidden

        # Add Forbidden Road Types (Randomly)
        if random.random() < 0.3:
            constraints["forbidden_road_types"] = random.sample(STRICT_ROAD_TYPES, k=1)

        query = {
            "type": "shortest_path",
            "id": i,
            "source": src,
            "target": tgt,
            "mode": "time",
            "constraints": constraints
        }
        queries.append(query)
    
    return queries

def solve_query(G, query):
    """
    Solves a single query using NetworkX Dijkstra with a custom weight function
    to handle constraints.
    """
    source = query['source']
    target = query['target']
    constraints = query.get('constraints', {})
    
    forbidden_nodes = set(constraints.get('forbidden_nodes', []))
    forbidden_types = set(constraints.get('forbidden_road_types', []))

    # If source or target is forbidden, it's impossible immediately
    if source in forbidden_nodes or target in forbidden_nodes:
        return {
            "id": query['id'],
            "possible": False,
            "minimum_time/minimum_distance": -1,
            "path": []
        }

    # Custom Weight Function for NetworkX
    # Returns the weight if allowed, or None if forbidden
    def weight_func(u, v, d):
        # Check Node Constraints (Intermediate nodes)
        # Note: Dijkstra in NX usually checks neighbors. 
        # If 'v' is forbidden, we can't traverse this edge.
        if v in forbidden_nodes:
            return None
        
        # Check Edge Constraints (Road Type)
        if d.get('road_type') in forbidden_types:
            return None
        
        return d.get('weight', float('inf'))

    try:
        # Calculate Path
        path = nx.dijkstra_path(G, source, target, weight=weight_func)
        
        # Calculate Total Time (Cost)
        # We calculate explicitly to be safe, or use dijkstra_path_length
        total_time = nx.dijkstra_path_length(G, source, target, weight=weight_func)
        
        return {
            "id": query['id'],
            "possible": True,
            "minimum_time/minimum_distance": round(total_time, 4),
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
        print(f"[-] Graph loaded: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges.")
    except Exception as e:
        print(f"Error loading graph: {e}")
        return

    # 1. Generate Queries
    print(f"[-] Generating {NUM_QUERIES} queries...")
    queries_list = generate_queries(node_ids, count=NUM_QUERIES)
    
    input_json = {
        "meta": { "id": "qset_time_only" },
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
        "meta": { "id": "qset_time_only" },
        "results": results_list
    }

    print(f"[-] Writing Outputs to {OUTPUT_SOLUTION_FILE}...")
    with open(OUTPUT_SOLUTION_FILE, 'w') as f:
        json.dump(output_json, f, indent=4)

    print("[-] Done.")

if __name__ == "__main__":
    main()