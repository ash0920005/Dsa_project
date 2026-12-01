import osmnx as ox
import networkx as nx
import json
import random
import math

# ==========================================
# CONFIGURATION
# ==========================================

# Target Location: New Delhi (Dense urban area)
CENTER_LAT = 28.6139
CENTER_LON = 77.2090
# Radius: 15km usually yields 40k-60k nodes in New Delhi.
# If you need strictly >50k and get less, increase this to 16000 or 18000.
RADIUS = 10000

OUTPUT_GRAPH_FILE = "graph_phase1.json"
OUTPUT_QUERY_FILE = "query_phase1.json"

# QUERY COUNTS (Total = 1000)
NUM_REMOVE_QUERIES = 50
NUM_MODIFY_QUERIES = 50
NUM_SHORTEST_PATH_QUERIES = 700
NUM_KNN_QUERIES = 200

# Strict Types
STRICT_ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]
POI_TYPES = ["Restaurant", "Hospital", "Petrol Station", "Pharmacy", "Hotel", "ATM"]

# ==========================================
# HELPER: Map OSM Tags to Strict List
# ==========================================
def get_strict_road_type(osm_tag):
    """
    Maps raw OSM highway tags to the 5 specific types.
    """
    if isinstance(osm_tag, list):
        osm_tag = osm_tag[0]
    
    tag = str(osm_tag).lower()

    if 'motorway' in tag or 'trunk' in tag:
        return 'expressway'
    elif 'primary' in tag:
        return 'primary'
    elif 'secondary' in tag:
        return 'secondary'
    elif 'tertiary' in tag:
        return 'tertiary'
    else:
        # residential, service, unclassified, living_street -> local
        return 'local'

# ==========================================
# HELPER: Generate Speed Profile
# ==========================================
def generate_speed_profile(base_speed_kph):
    try:
        if isinstance(base_speed_kph, list): base = float(base_speed_kph[0])
        else: base = float(base_speed_kph)
    except: base = 30.0

    profile = []
    for i in range(96): # 96 slots (15 mins * 96 = 24 hours)
        hour = (i * 15) / 60.0
        
        # Traffic Logic: Rush hour slow, night fast
        if 8 <= hour <= 11 or 17 <= hour <= 20: 
            factor = random.uniform(0.4, 0.6)
        elif 0 <= hour <= 5: 
            factor = random.uniform(1.1, 1.25)
        else: 
            factor = random.uniform(0.8, 0.95)
        
        val = base * factor
        # Clamp speed between 5 and 120 km/h
        profile.append(round(max(5.0, min(val, 120.0)), 2))
    return profile

def main():
    print(f"[-] Downloading Graph centered at ({CENTER_LAT}, {CENTER_LON})...")
    print(f"    Radius: {RADIUS} meters. This may take a few minutes...")
    
    # 1. Download Graph
    G = ox.graph_from_point((CENTER_LAT, CENTER_LON), dist=RADIUS, network_type='drive')
    print(f"[-] Graph Downloaded. Raw Stats: {len(G.nodes)} nodes, {len(G.edges)} edges")

    # 2. Mappings
    osm_to_id = {osm_id: i for i, osm_id in enumerate(G.nodes())}
    
    json_nodes = []
    json_edges = []
    
    # 3. Process Nodes
    print("[-] Processing Nodes...")
    for osm_id, data in G.nodes(data=True):
        node_pois = []
        # 20% chance a node has POIs
        if random.random() < 0.2: 
            k = random.randint(1, 3)
            node_pois = random.sample(POI_TYPES, k)
            
        json_nodes.append({
            "id": osm_to_id[osm_id],
            "lat": data.get('y'),
            "lon": data.get('x'),
            "pois": node_pois
        })

    # 4. Process Edges
    print("[-] Processing Edges...")
    edge_id_counter = 10001
    
    for u, v, data in G.edges(data=True):
        if u not in osm_to_id or v not in osm_to_id: continue
        
        # Road Type Mapping
        raw_highway = data.get('highway', 'residential')
        road_type = get_strict_road_type(raw_highway)
        
        # Metrics
        length = float(data.get('length', 100.0))
        max_speed = data.get('maxspeed', 40)
        speed_profile = generate_speed_profile(max_speed)
        
        # Average Time
        avg_speed_kph = sum(speed_profile) / 96.0
        avg_speed_mps = avg_speed_kph * (5.0/18.0)
        if avg_speed_mps < 0.1: avg_speed_mps = 5.0
        avg_time = length / avg_speed_mps
        
        json_edges.append({
            "id": edge_id_counter,
            "u": osm_to_id[u],
            "v": osm_to_id[v],
            "length": round(length, 2),
            "average_time": round(avg_time, 2),
            "speed_profile": speed_profile,
            "oneway": data.get('oneway', False),
            "road_type": road_type
        })
        edge_id_counter += 1

    # 5. Write Graph JSON
    print(f"[-] Saving {OUTPUT_GRAPH_FILE}...")
    graph_json = {
        "meta": {
            "id": "graph_phase1_large",
            "nodes": len(json_nodes),
            "description": "Graph with strict road types and ~50k nodes"
        },
        "nodes": json_nodes,
        "edges": json_edges
    }
    
    with open(OUTPUT_GRAPH_FILE, 'w') as f:
        json.dump(graph_json, f, indent=4)

    # ==========================================
    # 6. Generate Queries (Target: 1000+)
    # ==========================================
    print(f"[-] Generating 1000 Queries...")
    queries = []
    q_id = 1
    
    all_node_ids = [n['id'] for n in json_nodes]
    all_edge_ids = [e['id'] for e in json_edges]
    
    # Bounds for Random KNN points
    lats = [n['lat'] for n in json_nodes]
    lons = [n['lon'] for n in json_nodes]
    min_lat, max_lat = min(lats), max(lats)
    min_lon, max_lon = min(lons), max(lons)

    # --- Type A: Remove Edge (Dynamic Update) ---
    print(f"    Generating {NUM_REMOVE_QUERIES} Remove Edge queries...")
    for _ in range(NUM_REMOVE_QUERIES):
        queries.append({
            "id": q_id, 
            "type": "remove_edge", 
            "edge_id": random.choice(all_edge_ids)
        })
        q_id += 1

    # --- Type B: Modify Edge (Dynamic Update) ---
    print(f"    Generating {NUM_MODIFY_QUERIES} Modify Edge queries...")
    for _ in range(NUM_MODIFY_QUERIES):
        queries.append({
            "id": q_id, 
            "type": "modify_edge",
            "edge_id": random.choice(all_edge_ids),
            "patch": { "length": round(random.uniform(50, 500), 2) }
        })
        q_id += 1

    # --- Type C: Shortest Path ---
    print(f"    Generating {NUM_SHORTEST_PATH_QUERIES} Shortest Path queries...")
    for _ in range(NUM_SHORTEST_PATH_QUERIES):
        src = random.choice(all_node_ids)
        tgt = random.choice(all_node_ids)
        while src == tgt: 
            tgt = random.choice(all_node_ids)
        
        constraints = {}
        
        # Randomly add Forbidden Nodes Constraint (30% chance)
        if random.random() < 0.3:
            constraints["forbidden_nodes"] = random.sample(all_node_ids, k=random.randint(1, 5))
            
        # Randomly add Forbidden Road Types Constraint (30% chance)
        if random.random() < 0.3:
            # Pick 1 or 2 types from the STRICT list
            count = random.randint(1, 2)
            constraints["forbidden_road_types"] = random.sample(STRICT_ROAD_TYPES, count)
            
        queries.append({
            "type": "shortest_path",
            "id": q_id,
            "source": src,
            "target": tgt,
            "mode": random.choice(["time", "distance"]),
            "constraints": constraints
        })
        q_id += 1

    # --- Type D: KNN Query ---
    print(f"    Generating {NUM_KNN_QUERIES} KNN queries...")
    for _ in range(NUM_KNN_QUERIES):
        rand_lat = random.uniform(min_lat, max_lat)
        rand_lon = random.uniform(min_lon, max_lon)
        
        queries.append({
            "type": "knn",
            "id": q_id,
            "poi": random.choice(POI_TYPES).lower(), # Ensure lowercase for matching
            "query_point": {
                "lat": rand_lat,
                "lon": rand_lon
            },
            "k": random.randint(1, 10),
            "metric": random.choice(["shortest_path", "euclidean"])
        })
        q_id += 1

    # Save Query File
    query_output = { 
        "meta": { "id": "qset_phase1_1k" }, 
        "events": queries 
    }

    print(f"[-] Saving {OUTPUT_QUERY_FILE} with {len(queries)} queries...")
    with open(OUTPUT_QUERY_FILE, 'w') as f:
        json.dump(query_output, f, indent=4)
        
    print("[-] Done! Files generated successfully.")

if __name__ == "__main__":
    main()