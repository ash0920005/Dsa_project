import json
import random
import os
import sys

# ==========================================
# CONFIGURATION
# ==========================================
INPUT_GRAPH_FILE = "graph_phase1.json"
OUTPUT_QUERY_FILE = "query_knn_euclidean2.json"

# Number of queries to generate
NUM_QUERIES = 1000 

# POI Types (Must match what was used in graph generation)
POI_TYPES = ["Restaurant", "Hospital", "Petrol Station", "Pharmacy", "Hotel", "ATM"]

def get_graph_bounds(filepath):
    """
    Reads the graph JSON to find the min/max latitude and longitude.
    This ensures the random query points are actually near the graph.
    """
    if not os.path.exists(filepath):
        print(f"Error: {filepath} not found.")
        sys.exit(1)

    with open(filepath, 'r') as f:
        data = json.load(f)

    lats = []
    lons = []
    
    for node in data['nodes']:
        lats.append(node['lat'])
        lons.append(node['lon'])

    if not lats:
        print("Error: Graph has no nodes.")
        sys.exit(1)

    return min(lats), max(lats), min(lons), max(lons)

def main():
    print(f"[-] Reading bounds from {INPUT_GRAPH_FILE}...")
    min_lat, max_lat, min_lon, max_lon = get_graph_bounds(INPUT_GRAPH_FILE)
    
    print(f"    Lat Range: {min_lat} to {max_lat}")
    print(f"    Lon Range: {min_lon} to {max_lon}")

    print(f"[-] Generating {NUM_QUERIES} KNN queries...")
    
    queries = []
    
    for i in range(1, NUM_QUERIES + 1):
        # Generate random coordinate within graph bounds
        q_lat = random.uniform(min_lat, max_lat)
        q_lon = random.uniform(min_lon, max_lon)
        
        # Pick a random POI and lowercase it (standard requirement)
        poi_target = random.choice(POI_TYPES).lower()
        
        # Pick a random metric
        metric_type = random.choice(["euclidean"])#shortest_path
        
        # Construct Query Object
        query = {
            "type": "knn",
            "id": i,
            "poi": poi_target,
            "query_point": {
                "lat": round(q_lat, 6),
                "lon": round(q_lon, 6)
            },
            "k": random.randint(1, 10),
            "metric": metric_type
        }
        queries.append(query)

    # Wrap in final structure
    output_json = {
        "meta": { "id": "qset_knn_only" },
        "events": queries
    }

    print(f"[-] Writing to {OUTPUT_QUERY_FILE}...")
    with open(OUTPUT_QUERY_FILE, 'w') as f:
        json.dump(output_json, f, indent=4)
        
    print("[-] Done.")

if __name__ == "__main__":
    main()