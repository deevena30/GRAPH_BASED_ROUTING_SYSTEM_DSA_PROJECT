import os
import json
import random
import numpy as np
import networkx as nx
import osmnx as ox
from geopy.distance import great_circle
from typing import List, Dict, Any, Union, Tuple, Optional
from pathlib import Path
BASE_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = BASE_DIR.parent
CONFIG_FILE = PROJECT_ROOT / "config.json"  # replaces "../config.json"
try:
    with open(CONFIG_FILE, 'r') as f:
        config = json.load(f)
        phase2_config = config.get('phase2', {})
except FileNotFoundError:
    print(f"Warning: {CONFIG_FILE} not found. Using default configuration.")
    phase2_config = {}

# --- Configuration with fallback defaults ---
PLACE_NAME = phase2_config.get('place_name', "The Loop, Chicago, Illinois, USA")
NETWORK_TYPE = phase2_config.get('network_type', "all")
ROAD_SPEEDS_KMH = phase2_config.get('road_speeds_kmh', {
    'motorway': 100, 'trunk': 90, 'primary': 70, 'secondary': 60,
    'tertiary': 50, 'unclassified': 40, 'residential': 30, 'living_street': 20,
    'service': 15, 'motorway_link': 70, 'trunk_link': 60, 'primary_link': 50,
    'secondary_link': 40, 'tertiary_link': 30, 'cycleway': 15, 'footway': 5
})

# Map OSM POI tags to your desired POI list
POI_TAGS = phase2_config.get('poi_tags', {
    'amenity': ['restaurant', 'cafe', 'hospital', 'school', 'bank'],
    'shop': ['supermarket', 'bakery']
})

# Output folder for test cases
OUTPUT_DIR = (BASE_DIR / phase2_config.get('output_directory', "testcases")).as_posix()
os.makedirs(OUTPUT_DIR, exist_ok=True)

# Test case parameters
DISTANCE_METERS = phase2_config.get('distance_meters', 1000)
NUM_QUERIES = phase2_config.get('num_queries', 20)
TESTCASE_ID = phase2_config.get('testcase_id', 1)

print(f"Configuration loaded from {CONFIG_FILE}")
print(f"  Place: {PLACE_NAME}")
print(f"  Distance: {DISTANCE_METERS}m")
print(f"  Queries: {NUM_QUERIES}")
print(f"  Output: {OUTPUT_DIR}/")
print()

# NOTE: This function assumes that the following are defined and passed correctly:
# G (nx.MultiDiGraph), old_to_new_id, nodes_list, ROAD_SPEEDS_KMH
# It also requires the helper function get_new_path to be defined within its scope.
def generate_graph_json(place_name, testcase_id):
    """Downloads OSM data and converts it to the custom graph.json format."""
    print(f"-> Generating Graph for: {place_name}...")

    # Example for coordinates (Chicago, IL)
    point = (41.88, -87.63)
    distance_meters = DISTANCE_METERS  # Radius (configurable)
    G = ox.graph_from_point(point, dist=distance_meters, network_type=NETWORK_TYPE)
    G = ox.add_edge_speeds(G, fallback=ROAD_SPEEDS_KMH)
    G = ox.add_edge_travel_times(G)

    # 2. Extract POIs (Points of Interest)
    pois_gdf = ox.features.features_from_place(place_name, POI_TAGS)

    # 3. Create 0-based node mapping and node list
    old_to_new_id = {old_id: new_id for new_id, old_id in enumerate(G.nodes)}
    
    nodes_list = []
    for old_id, new_id in old_to_new_id.items():
        data = G.nodes[(old_id)]
        # Associate POIs to the nearest node
        node_poi_list = []
        node_coords = (data['y'], data['x'])
        
        # Find nearest POIs (simple proximity check)
        for _, poi_row in pois_gdf.iterrows():
            poi_type = None
            for k, v in POI_TAGS.items():
                if poi_row.get(k) in v:
                    poi_type = poi_row.get(k)
                    break
            
            if poi_type and great_circle(node_coords, (poi_row.geometry.y, poi_row.geometry.x)).meters < 100:
                if poi_type not in node_poi_list:
                    node_poi_list.append(poi_type.capitalize())
                    
        nodes_list.append({
            "id": new_id,
            "lat": data['y'],
            "lon": data['x'],
            "pois": node_poi_list
        })

    # 4. Create edge list
    edges_list = []
    edge_id_counter = 1000
    for u, v, key, data in G.edges(keys=True, data=True):
        
        # Get speed profile (synthetic data)
        # 96 slots of 15 min. Use a simple, non-constant profile for testing.
        avg_speed_kph = (data.get('length', 1) / data.get('travel_time', 1)) * 3.6 
        
        # Create a basic profile: faster during day, slower during rush hour (slots 32-48 and 64-80)
        base_speed = avg_speed_kph * 0.95
        profile = np.random.normal(base_speed, 2, 96).tolist()
        
        # Simulate traffic slowdown in two rush hour periods
        for i in range(32, 48): # Morning rush (8:00 - 12:00)
             profile[i] *= 0.75
        for i in range(64, 80): # Evening rush (16:00 - 20:00)
             profile[i] *= 0.80

        edges_list.append({
            "id": edge_id_counter,
            "u": old_to_new_id[u],
            "v": old_to_new_id[v],
            "length": data.get('length', 0.0), # meters
            "average_time": data.get('travel_time', 0.0), # seconds
            "speed_profile": [max(5.0, round(s, 2)) for s in profile], # ensure speeds are positive
            "oneway": data.get('oneway', False),
            "road_type": data.get('highway', 'unknown')
        })
        G.edges[(u, v, key)]['new_id'] = edge_id_counter # Store new ID in NetworkX for query generation
        edge_id_counter += 1

    # 5. Build final JSON structure
    graph_data = {
        "meta": {
            "id": f"testcase_{testcase_id}",
            "nodes": len(nodes_list),
            "description": f"OSM network for {place_name}. Nodes: {len(nodes_list)}, Edges: {len(edges_list)}"
        },
        "nodes": nodes_list,
        "edges": edges_list
    }
    
    with open(os.path.join(OUTPUT_DIR, f'graph_{testcase_id}.json'), 'w') as f:
        json.dump(graph_data, f, indent=4)

    # Return graph object and new IDs for query generation
    return G, old_to_new_id, graph_data['edges'], nodes_list




def generate_queries_and_output(G: nx.MultiDiGraph, 
                                old_to_new_id: Dict[int, int], 
                                edges_data: List[Dict[str, Any]], 
                                nodes_list: List[Dict[str, Any]],
                                testcase_id: int, 
                                num_queries: int = 30):
    
    print(f"-> Generating Queries and Expected Output...")
    
    # --- FIX: Simplify MultiDiGraph for KSP (Yen's Algorithm) ---
    # nx.shortest_simple_paths (Yen's) does not support MultiDiGraph. 
    # We create a simple DiGraph, keeping the edge with the minimum 'length'.
    G_simple = ox.convert.to_digraph(G, weight='length')
    #-----------------------------------------------------------
    
    new_to_old_id = {v: k for k, v in old_to_new_id.items()}
    
    queries = []
    outputs = []
    all_node_ids = list(old_to_new_id.values())
    all_edge_ids = [e['id'] for e in edges_data]
    
    # Helper to map NetworkX path (old OSM IDs) to 0-based path
    def get_new_path(path: List[int]) -> List[int]:
        return [old_to_new_id[n] for n in path]

    # --- Query Loop ---
    for qid in range(1, num_queries + 1):
        query = {"id": qid}
        output = {"id": qid}
        
        # Weight the query types for a good test mix
        q_type = random.choices([
            "k_shortest_paths"
        ], weights=[1])[0] 
        # ------------------------------------
        # PHASE 2 QUERIES
        # ------------------------------------
        if q_type == "k_shortest_paths": # Exact KSP
            src, tgt = random.sample(all_node_ids, 2)
            k_val = random.randint(3, 6)
            mode = random.choice(["time", "distance"])

            query.update({
                "type": "k_shortest_paths",
                "source": src,
                "target": tgt,
                "k": k_val,
                "mode": mode
            })
            
            weight_attr = 'travel_time' if mode == 'time' else 'length'
            source_old_id = new_to_old_id[src]
            target_old_id = new_to_old_id[tgt]
            k_paths = []
            
            try:
                # Use G_simple for nx.shortest_simple_paths
                paths_generator = nx.shortest_simple_paths(G_simple, source_old_id, target_old_id, weight=weight_attr)
                
                for i, path in enumerate(paths_generator):
                    if i >= k_val:
                        break
                    
                    # Calculate path length/time using the original MultiDiGraph G (more accurate data)
                    length = 0
                    for u, v in zip(path[:-1], path[1:]):
                        # Accumulate the weight for this segment from the original graph
                        length += min(data.get(weight_attr, 0) for data in G.get_edge_data(u, v).values())
                        
                    k_paths.append({
                        "path": get_new_path(path),
                        "length": round(length, 2)
                    })
            except nx.NetworkXNoPath:
                pass

            output["paths"] = k_paths

        elif q_type == "k_shortest_paths_heuristic": # Heuristic KSP
            src, tgt = random.sample(all_node_ids, 2)
            k_val = random.randint(3, 6)
            overlap = round(random.uniform(0.3, 0.7), 2)
            distance = round(1.0 - overlap, 2)
            
            query.update({
                "type": "k_shortest_paths_heuristic",
                "source": src,
                "target": tgt,
                "k": k_val,
                "heuristic": { 
                    "overlap_penalty": overlap, 
                    "distance_penalty": distance
                },
                "mode": "distance"
            })

            # Solve Query (Using Exact paths on simplified graph + Synthetic Penalty)
            k_paths = []
            source_old_id = new_to_old_id[src]
            target_old_id = new_to_old_id[tgt]
            
            try:
                # Use G_simple for nx.shortest_simple_paths
                paths_generator = nx.shortest_simple_paths(G_simple, source_old_id, target_old_id, weight='length')
                
                for i, path in enumerate(paths_generator):
                    if i >= k_val:
                        break
                    
                    length = 0
                    for u, v in zip(path[:-1], path[1:]):
                        length += min(data.get('length', 0) for data in G.get_edge_data(u, v).values())
                    
                    # Synthetic penalty calculation (for output schema)
                    penalty_val = round(length * overlap / 10, 2)
                        
                    k_paths.append({
                        "path": get_new_path(path),
                        "length": round(length, 2),
                        "penalty": penalty_val
                    })
            except nx.NetworkXNoPath:
                pass
                
            output["paths"] = k_paths

        elif q_type == "approx_shortest_path": # Approximate SP
            num_subqueries = random.randint(3, 5)
            subqueries = []
            exact_times = []
            
            for i in range(num_subqueries):
                src, tgt = random.sample(all_node_ids, 2)
                subqueries.append({"source": src, "target": tgt})
                
                # Calculate the exact shortest path distance for comparison
                try:
                    exact_distance = nx.shortest_path_length(
                        G,
                        source=new_to_old_id[src],
                        target=new_to_old_id[tgt],
                        weight='length'
                    )
                    exact_times.append(round(exact_distance, 2))
                except nx.NetworkXNoPath:
                    exact_times.append(99999.0) 

            # Calculate realistic time budget for weighted A* algorithm
            # Based on: number of subqueries and their distances
            total_distance = sum([d for d in exact_times if d < 99999.0])
            reachable_count = sum([1 for d in exact_times if d < 99999.0])

            if reachable_count > 0:
                # A* time estimate (approximate, not exact):
                # - Per query overhead: 1-2ms (parsing, setup)
                # - Distance-based work: 0.005ms per meter (light exploration)
                # - Multiply by num_subqueries for total processing
                per_query_base = random.uniform(1.0, 2.0)  # ms overhead per query
                distance_coefficient = 0.005  # ms per meter (lighter than exact Dijkstra)
                avg_distance = total_distance / reachable_count

                # Time = num_queries * (base + distance_coefficient * avg_distance)
                time_budget_ms = int(num_subqueries * (per_query_base + distance_coefficient * avg_distance))
                # Ensure minimum reasonable time
                time_budget_ms = max(5, time_budget_ms)
            else:
                time_budget_ms = 10  # Default if no reachable paths

            query.update({
                "type": "approx_shortest_path",
                "queries": subqueries,
                "time_budget_ms": time_budget_ms,
                "acceptable_error_pct": random.choice([1.0, 3.0, 5.0, 10.0])
            })

            # Output Synthetic Approximate Distance (within error margin)
            approx_distances = []
            error_pct = query["acceptable_error_pct"] / 100.0
            
            for dist in exact_times:
                if dist < 99999.0:
                    approx_distances.append(round(dist, 2))
                else:
                    approx_distances.append(dist)
                    
            output["distances"] = approx_distances

        queries.append(query)
        outputs.append(output)

    # Save final JSON files
    final_queries = {"meta": {"id": f"qset_{testcase_id}"}, "events": queries}
    with open(os.path.join(OUTPUT_DIR, f'queries_{testcase_id}.json'), 'w') as f:
        json.dump(final_queries, f, indent=4)
    
    with open(os.path.join(OUTPUT_DIR, f'output_{testcase_id}.json'), 'w') as f:
        json.dump(outputs, f, indent=4)
# --- Main Execution ---
if __name__ == '__main__':
    import sys

    print("=" * 70)
    print("Phase-2: Test Case Generator")
    print("=" * 70)

    # Parse command line arguments
    graph_only = '--graph-only' in sys.argv
    queries_only = '--queries-only' in sys.argv

    if queries_only:
        # Generate queries only - load existing graph
        print(f"-> Loading existing graph from {OUTPUT_DIR}/graph_{TESTCASE_ID}.json...")
        graph_file = os.path.join(OUTPUT_DIR, f'graph_{TESTCASE_ID}.json')

        if not os.path.exists(graph_file):
            print(f"✗ Graph file not found: {graph_file}")
            print(f"Please run 'make graph' first to generate the graph.")
            sys.exit(1)

        # Load the graph data
        with open(graph_file, 'r') as f:
            graph_data = json.load(f)

        nodes_list = graph_data['nodes']
        edges_data = graph_data['edges']

        # Reconstruct the NetworkX graph for query generation
        old_to_new_id = {node['id']: node['id'] for node in nodes_list}  # Since we already have 0-based IDs

        # Build a temporary graph structure for queries
        G = nx.MultiDiGraph()
        for node in nodes_list:
            G.add_node(node['id'], y=node['lat'], x=node['lon'])

        for edge in edges_data:
            G.add_edge(edge['u'], edge['v'], key=0,
                      length=edge['length'],
                      travel_time=edge['average_time'],
                      highway=edge['road_type'],
                      oneway=edge['oneway'])

        # Generate queries and output
        generate_queries_and_output(G, old_to_new_id, edges_data, nodes_list, TESTCASE_ID, num_queries=NUM_QUERIES)

        print(f"\n{'=' * 70}")
        print(f"✅ Queries for test case {TESTCASE_ID} generated successfully!")
        print(f"Files saved in the '{OUTPUT_DIR}' directory:")
        print(f"  - {OUTPUT_DIR}/queries_{TESTCASE_ID}.json")
        print(f"  - {OUTPUT_DIR}/output_{TESTCASE_ID}.json")
        print(f"{'=' * 70}\n")

    elif graph_only:
        # Generate graph only
        G, id_map, edges_data, nodes_list = generate_graph_json(PLACE_NAME, TESTCASE_ID)

        print(f"\n{'=' * 70}")
        print(f"✅ Graph for test case {TESTCASE_ID} generated successfully!")
        print(f"File saved in the '{OUTPUT_DIR}' directory:")
        print(f"  - {OUTPUT_DIR}/graph_{TESTCASE_ID}.json")
        print(f"{'=' * 70}\n")

    else:
        # Default: Generate both graph and queries
        # 1. Generate Graph
        G, id_map, edges_data, nodes_list = generate_graph_json(PLACE_NAME, TESTCASE_ID)

        # 2. Generate Queries and Expected Output
        generate_queries_and_output(G, id_map, edges_data, nodes_list, TESTCASE_ID, num_queries=NUM_QUERIES)

        print(f"\n{'=' * 70}")
        print(f"✅ Test case {TESTCASE_ID} generated successfully!")
        print(f"Files saved in the '{OUTPUT_DIR}' directory:")
        print(f"  - {OUTPUT_DIR}/graph_{TESTCASE_ID}.json")
        print(f"  - {OUTPUT_DIR}/queries_{TESTCASE_ID}.json")
        print(f"  - {OUTPUT_DIR}/output_{TESTCASE_ID}.json")
        print(f"{'=' * 70}\n")