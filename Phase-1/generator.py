import os
import json
import random
import math
import numpy as np
import networkx as nx
import osmnx as ox
from geopy.distance import great_circle

# --- Load Configuration from config.json ---
CONFIG_FILE = "../config.json"
try:
    with open(CONFIG_FILE, 'r') as f:
        config = json.load(f)
        phase1_config = config.get('phase1', {})
except FileNotFoundError:
    print(f"Warning: {CONFIG_FILE} not found. Using default configuration.")
    phase1_config = {}

# --- Configuration with fallback defaults ---
PLACE_NAME = phase1_config.get('place_name', "The Loop, Chicago, Illinois, USA")
NETWORK_TYPE = phase1_config.get('network_type', "all")
ROAD_SPEEDS_KMH = {
    'motorway': 100, 'trunk': 90, 'primary': 70, 'secondary': 60,
    'tertiary': 50, 'unclassified': 40, 'residential': 30, 'living_street': 20,
    'service': 15, 'motorway_link': 70, 'trunk_link': 60, 'primary_link': 50,
    'secondary_link': 40, 'tertiary_link': 30, 'cycleway': 15, 'footway': 5
}


# Map OSM POI tags to your desired POI list
POI_TAGS = phase1_config.get('poi_tags', {
    'amenity': ['restaurant', 'petrol station', 'hospital', 'pharmacy', 'hotel', 'atm'],
    'shop': []
})

# Output folder for test cases
OUTPUT_DIR = os.path.join("testcases")
GRAPHS_DIR = os.path.join(OUTPUT_DIR, "graphs")
QUERIES_DIR = os.path.join(OUTPUT_DIR, "queries")
EXPECTED_OUTPUT_DIR = os.path.join(OUTPUT_DIR, "expected_output")

os.makedirs(OUTPUT_DIR, exist_ok=True)
os.makedirs(GRAPHS_DIR, exist_ok=True)
os.makedirs(QUERIES_DIR, exist_ok=True)
os.makedirs(EXPECTED_OUTPUT_DIR, exist_ok=True)

# Test case parameters
DISTANCE_METERS = phase1_config.get('distance_meters', 1000)
NUM_QUERIES = phase1_config.get('num_queries', 20)
TESTCASE_ID = phase1_config.get('testcase_id', 1)
NUM_TESTCASES = phase1_config.get('num_testcases', 1)  # Number of testcases to generate

print(f"Configuration loaded from {CONFIG_FILE}")
print(f"  Place: {PLACE_NAME}")
print(f"  Distance: {DISTANCE_METERS}m")
print(f"  Queries: {NUM_QUERIES}")
print(f"  Output: {OUTPUT_DIR}/")
print()




# Helper: remove an exported edge id from the working graph G
def remove_edge_apply(edge_id, G, edge_meta, edge_id_to_keys, removed_edges):
    if edge_id not in edge_meta:
        return False, "edge_id_not_found"
    if edge_id in removed_edges:
        return False, "already_removed"

    keys = edge_id_to_keys.get(edge_id, [])
    if not keys:
        # Nothing to remove (maybe it was not present in G), still mark removed
        removed_edges.add(edge_id)
        return True, "removed_not_in_graph"

    # remove each matching edge in G
    for (u, v, k) in keys:
        if G.has_edge(u, v) and k in G[u][v]:
            try:
                G.remove_edge(u, v, key=k)
            except Exception:
                pass
    removed_edges.add(edge_id)
    return True, None

# Helper: modify an exported edge id (re-add if removed)
def modify_edge_apply(edge_id, patch, G, edge_meta, edge_id_to_keys, removed_edges):
    """
    Modify exported edge_id with given patch.
    - If the edge is removed (edge_id in removed_edges), re-add it using meta + patch.
    - Otherwise update attributes on all matching (u,v,key) entries found in edge_id_to_keys.
    Returns (ok: bool, reason: str_or_None).
    """

    if edge_id not in edge_meta:
        return False, "edge_id_not_found"

    meta = edge_meta[edge_id]
    # Merge patch over meta defaults
    new_length = patch.get("length", meta["length"])
    # If meta average_time may be None; keep a final value None if both missing
    new_avg_time = patch.get("average_time", meta.get("average_time"))
    new_road_type = patch.get("road_type", meta.get("road_type"))
    new_oneway = patch.get("oneway", meta.get("oneway", False))

    # Ensure new_avg_time is a number or None: if None, we won't set travel_time attr
    keys = edge_id_to_keys.get(edge_id, [])

    # Re-add case: edge_id was removed previously
    if edge_id in removed_edges:
        u, v = meta["u"], meta["v"]
        # Add the edge back to the graph using merged attributes
        # Use kwargs only when not None
        attrs = {}
        attrs['length'] = new_length
        if new_avg_time is not None:
            attrs['travel_time'] = new_avg_time
        if new_road_type is not None:
            attrs['highway'] = new_road_type
        attrs['oneway'] = new_oneway

        G.add_edge(u, v, **attrs)

        # Record newly created keys for this (u,v) pair.
        # NetworkX stores edges in G[u][v] as dict keyed by edge-key -> attr-dict
        for k, attr in G[u][v].items():
            # Heuristic: match on length and travel_time if available
            if attr.get('length') == new_length and (new_avg_time is None or attr.get('travel_time') == new_avg_time):
                edge_id_to_keys.setdefault(edge_id, []).append((u, v, k))

        # Mark as present
        removed_edges.discard(edge_id)
        # Update meta for future re-adds
        meta.update({
            "length": new_length,
            "average_time": new_avg_time,
            "road_type": new_road_type,
            "oneway": new_oneway
        })
        return True, "readded"

    # Update case: edge currently present (or keys may be empty -> try to find them)
    if not keys:
        u, v = meta['u'], meta['v']
        if G.has_edge(u, v):
            keys = [(u, v, k) for k in G[u][v].keys()]
            if keys:
                edge_id_to_keys[edge_id] = keys

    updated = False
    for (u, v, k) in keys:
        if G.has_edge(u, v) and k in G[u][v]:
            attr = G[u][v][k]
            attr['length'] = new_length
            if new_avg_time is not None:
                attr['travel_time'] = new_avg_time
            if new_road_type is not None:
                attr['highway'] = new_road_type
            attr['oneway'] = new_oneway
            updated = True

    # update meta defaults for future re-adds
    meta.update({
        "length": new_length,
        "average_time": new_avg_time,
        "road_type": new_road_type,
        "oneway": new_oneway
    })
    return (True, "modified") if updated else (False, "edge_not_present_in_graph")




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
    pois_gdf = ox.features.features_from_point(point, dist=distance_meters, tags=POI_TAGS)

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

            # Handle different geometry types (Point vs Polygon)
            if hasattr(poi_row.geometry, 'y'):
                # Point geometry
                poi_coords = (poi_row.geometry.y, poi_row.geometry.x)
            else:
                # Polygon or other geometry - use centroid
                poi_coords = (poi_row.geometry.centroid.y, poi_row.geometry.centroid.x)

            if poi_type and great_circle(node_coords, poi_coords).meters < 100:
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
        length_m = float(data.get('length', 1.0))  
        travel_time_s = float(data.get('travel_time', 1.0))
        if travel_time_s <= 0:
                  travel_time_s = 1.0 
        avg_speed_ms = length_m / travel_time_s
        if math.isinf(avg_speed_ms) or math.isnan(avg_speed_ms):
                  avg_speed_ms = 0.0        
        # Create a basic profile: faster during day, slower during rush hour (slots 32-48 and 64-80)
        base_speed = max(0.1, avg_speed_ms * 0.95) 
        profile = np.random.normal(loc=base_speed, scale=max(0.2, base_speed * 0.1), size=96).tolist()
        
        # Simulate traffic slowdown in two rush hour periods
        for i in range(32, 48): # Morning rush (8:00 - 12:00)
             profile[i] *= 0.75
        for i in range(64, 80): # Evening rush (16:00 - 20:00)
             profile[i] *= 0.80
        MIN_SPEED_MS = 0.5
        speed_profile_ms = [round(max(MIN_SPEED_MS, float(s)), 2) for s in profile]
        edges_list.append({
        "id": edge_id_counter,
        "u": old_to_new_id[u],
        "v": old_to_new_id[v],
        "length": length_m,                      # meters
        "average_time": travel_time_s,           # seconds
        "speed_profile": speed_profile_ms,      # m/s (96 values)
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

    # Always save as graph.json (single graph file)
    with open(os.path.join(GRAPHS_DIR, 'graph.json'), 'w') as f:
        json.dump(graph_data, f, indent=4)

    # Return graph object and new IDs for query generation
    return G, old_to_new_id, graph_data['edges'], nodes_list

def generate_queries_and_output(G, old_to_new_id, edges_list, nodes_list, testcase_id, num_queries=20):
    """Generates queries.json and solves them to create output.json (sampledriver.cpp format)."""
    print(f"-> Generating Queries and Expected Output...")
    
    new_to_old_id = {v: k for k, v in old_to_new_id.items()}
    queries = []
    results = []  # instead of plain list -> wrapped later inside "results"
    all_node_ids = list(old_to_new_id.values())
    all_edge_ids = [e['id'] for e in edges_list]
    edge_meta = {}
    for edge in edges_list:
        edge_meta[edge['id']] = {
            "u": edge['u'],
            "v": edge['v'],
            "length": edge['length'],
            "average_time": edge.get('average_time'),
            "road_type": edge.get('road_type'),
            "oneway": edge.get('oneway', False)
        }
    # Build mapping from exported edge id -> list of (u,v,key) in G
    edge_id_to_keys = {}
    for u, v, key, data in G.edges(keys=True, data=True):
        new_id = data.get('new_id')  # we stored this during export generation
        if new_id is not None:
            edge_id_to_keys.setdefault(new_id, []).append((u, v, key))

    # Keep a set of currently removed edge ids (in-memory)
    removed_edges = set()

    def get_new_path(path):
        return [old_to_new_id[n] for n in path]

    # Build edge profile mapping for time-dependent calculation
    edge_profiles = {}
    for edge in edges_list:
        u, v = edge['u'], edge['v']
        profile = edge.get('speed_profile', [])
        distance = edge['length']
        edge_profiles[(u, v)] = {
            'distance': distance,
            'profile': profile
        }

    def calculate_time_dependent_edge_cost(src_new, tgt_new, current_time_sec):
        """
        Calculate time to traverse edge considering speed_profile.
        Same logic as C++ shortest_path.cpp calculate_edge_traversal_time()

        Speed profile: 96 slots of 15 minutes (900 seconds each)
        Slot index: (time_seconds / 900) % 96
        """
        SLOT_DURATION = 900.0
        TOTAL_SLOTS = 96

        key = (src_new, tgt_new)
        if key not in edge_profiles:
            return float('inf')

        edge_data = edge_profiles[key]
        distance = edge_data['distance']
        profile = edge_data['profile']

        if not profile or len(profile) == 0:
            return float('inf')

        remaining_dist = distance
        total_time = 0.0
        current_slot = int((current_time_sec / SLOT_DURATION)) % TOTAL_SLOTS

        while remaining_dist > 0.0:
            if current_slot < 0 or current_slot >= len(profile):
                return float('inf')

            speed_ms = profile[current_slot]
            if speed_ms <= 0.0:
                return float('inf')

            max_dist_in_slot = speed_ms * SLOT_DURATION

            if remaining_dist <= max_dist_in_slot:
                total_time += remaining_dist / speed_ms
                remaining_dist = 0.0
            else:
                total_time += SLOT_DURATION
                remaining_dist -= max_dist_in_slot
                current_slot = (current_slot + 1) % TOTAL_SLOTS

        return total_time

    def dijkstra_time_dependent(G, source_old_id, target_old_id, old_to_new_id):
        """
        Dijkstra's algorithm with time-dependent edge weights.
        Used for calculating shortest path by time considering speed_profile.
        """
        import heapq

        dist = {node: float('inf') for node in G.nodes()}
        dist[source_old_id] = 0.0
        parent = {source_old_id: None}
        pq = [(0.0, source_old_id)]

        while pq:
            current_dist, u = heapq.heappop(pq)

            if current_dist > dist[u]:
                continue

            if u == target_old_id:
                break

            if u not in G:
                continue

            for v in G[u]:
                u_new = old_to_new_id[u]
                v_new = old_to_new_id[v]

                # Calculate time-dependent edge cost
                edge_time = calculate_time_dependent_edge_cost(u_new, v_new, dist[u])

                new_dist = dist[u] + edge_time

                if new_dist < dist[v]:
                    dist[v] = new_dist
                    parent[v] = u
                    heapq.heappush(pq, (new_dist, v))

        # Reconstruct path
        if dist[target_old_id] == float('inf'):
            return None, float('inf')

        path = []
        current = target_old_id
        while current is not None:
            path.append(current)
            current = parent.get(current)
        path.reverse()

        return path, dist[target_old_id]

    for qid in range(1, num_queries + 1):
        query = {"id": qid}
        q_type = random.choice([
            "shortest_path"
        ])

        # --- Initialize result record
        result = {"processing_time": round(random.uniform(0.1, 6.0), 6)}

        if q_type == "shortest_path":
            src, tgt = random.sample(all_node_ids, 2)
            mode = random.choice(["time"])
            constraints = {}

            if random.random() < 0.3:
                constraints["forbidden_nodes"] = random.sample(all_node_ids, 2)
            if random.random() < 0.3:
                constraints["forbidden_road_types"] = random.sample(list(ROAD_SPEEDS_KMH.keys()), 1)

            query.update({
                "type": "shortest_path",
                "source": src,
                "target": tgt,
                "mode": mode,
                "constraints": constraints
            })

            try:
                if mode == 'time':
                    # Use time-dependent shortest path (considering speed_profile)
                    path, total_weight = dijkstra_time_dependent(G, new_to_old_id[src], new_to_old_id[tgt], old_to_new_id)
                    if path is None:
                        raise nx.NetworkXNoPath(f"No path from {src} to {tgt}")
                else:
                    # Use distance-based shortest path (standard Dijkstra)
                    weight_attr = 'length'
                    path = nx.shortest_path(G, source=new_to_old_id[src],
                                            target=new_to_old_id[tgt],
                                            weight=weight_attr)
                    total_weight = nx.shortest_path_length(G, source=new_to_old_id[src],
                                                           target=new_to_old_id[tgt],
                                                           weight=weight_attr)

                result.update({
                    "id": qid,
                    f"minimum_{mode}": round(total_weight, 2),
                    "path": get_new_path(path),
                    "possible": True
                })
            except (nx.NetworkXNoPath, nx.NodeNotFound):
                result.update({
                    "id": qid,
                    "possible": False
                })

        elif q_type == "knn":
            poi_type = random.choice(['restaurant', 'petrol station', 'hospital', 'pharmacy', 'hotel', 'atm'])
            poi_type_capitalized = poi_type.capitalize() 
            query_node_id = random.choice(all_node_ids)
            k_val = random.randint(3, 7)

            query_point_data = next(
                (n for n in nodes_list if n['id'] == query_node_id),
                {'lat': 0.0, 'lon': 0.0}
            )
            metric=np.random.choice(['shortest_path','euclidean'])
            query.update({
                "type": "knn",
                "poi": poi_type,
                "query_point": {
                    "lat": query_point_data['lat'],
                    "lon": query_point_data['lon']
                },
                "k": k_val,
                "metric": metric
            })

            poi_nodes = [n['id'] for n in nodes_list if poi_type_capitalized in n['pois']]
            distances = {}
            euclidean_distances = {}
            source_old_id = new_to_old_id[query_node_id]
            query_lat = query_point_data['lat']
            query_lon = query_point_data['lon']

            for poi_new_id in poi_nodes:
                poi_old_id = new_to_old_id[poi_new_id]
                try:
                    dist = nx.shortest_path_length(G, source_old_id, poi_old_id, weight='length')
                    distances[poi_new_id] = dist
                except nx.NetworkXNoPath:
                    pass

                # Calculate Euclidean distance
                poi_data = next((n for n in nodes_list if n['id'] == poi_new_id), None)
                if poi_data:
                    euclidean_dist = math.sqrt(
                        (poi_data['lat'] - query_lat) ** 2 +
                        (poi_data['lon'] - query_lon) ** 2
                    ) * 111000  # Convert degrees to meters (1 degree ~ 111 km)
                    euclidean_distances[poi_new_id] = round(euclidean_dist, 2)

            sorted_nodes = sorted(distances.keys(), key=lambda n: distances[n])

            # Build result based on metric
            if metric == 'euclidean':
                # Sort by Euclidean distance instead
                sorted_nodes = sorted(euclidean_distances.keys(), key=lambda n: euclidean_distances[n])
                result.update({
                    "id": qid,
                    "nodes": sorted_nodes[:k_val]
                })
            else:
                result.update({
                    "id": qid,
                    "nodes": sorted_nodes[:k_val]
                })

        elif q_type in ["remove_edge", "modify_edge"]:
              edge_id_to_change = random.choice(all_edge_ids)
              if q_type == "remove_edge":
                  query.update({"type": "remove_edge", "edge_id": edge_id_to_change})
                  ok, reason = remove_edge_apply(edge_id_to_change, G, edge_meta, edge_id_to_keys, removed_edges)
                  result["done"] = ok
                  if not ok:
                      result["error"] = reason
              else:
                  # create a patch (may be empty or partial)
                  patch = {}
                  if random.random() < 0.8:
                      patch["length"] = round(random.uniform(50.0, 500.0), 2)
                  if random.random() < 0.3:
                      patch["average_time"] = round(random.uniform(5.0, 600.0), 2)
          
                  query.update({"type": "modify_edge", "edge_id": edge_id_to_change, "patch": patch})
                  ok, reason = modify_edge_apply(edge_id_to_change, patch, G, edge_meta, edge_id_to_keys, removed_edges)
                  result["done"] = ok
                  if not ok:
                      result["error"] = reason


        queries.append(query)
        results.append(result)

    # --- Save queries.json and output.json
    final_queries = {"meta": {"id": f"qset_{testcase_id}"}, "events": queries}
    with open(os.path.join(QUERIES_DIR, f'queries_{testcase_id}.json'), 'w') as f:
        json.dump(final_queries, f, indent=4)

    final_output = {"meta": {"id": f"qset_{testcase_id}"}, "results": results}
    with open(os.path.join(EXPECTED_OUTPUT_DIR, f'output_{testcase_id}.json'), 'w') as f:
        json.dump(final_output, f, indent=4)


# --- Main Execution ---
if __name__ == '__main__':
    import sys

    print("=" * 70)
    print("Phase-1: Test Case Generator")
    print("=" * 70)

    # Parse command line arguments
    graph_only = '--graph-only' in sys.argv
    queries_only = '--queries-only' in sys.argv

    if queries_only:
        # Generate queries only - load existing graph (single graph.json)
        print(f"-> Loading existing graph from {GRAPHS_DIR}/graph.json...")
        graph_file = os.path.join(GRAPHS_DIR, 'graph.json')

        if not os.path.exists(graph_file):
            print(f"✗ Graph file not found: {graph_file}")
            print(f"Please run 'make graph1' first to generate the graph.")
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
                      oneway=edge['oneway'],
                       new_id=edge['id'])

        # Generate NUM_TESTCASES query sets from the same graph
        print(f"-> Generating {NUM_TESTCASES} query sets from graph.json...")
        for query_set_id in range(1, NUM_TESTCASES + 1):
            generate_queries_and_output(G, old_to_new_id, edges_data, nodes_list, query_set_id, num_queries=NUM_QUERIES)

        print(f"\n{'=' * 70}")
        print(f"✅ {NUM_TESTCASES} query sets generated successfully!")
        print(f"Files saved in:")
        for i in range(1, NUM_TESTCASES + 1):
            print(f"  - {QUERIES_DIR}/queries_{i}.json")
            print(f"  - {EXPECTED_OUTPUT_DIR}/output_{i}.json")
        print(f"{'=' * 70}\n")

    elif graph_only:
        # Generate graph only (always as graph.json)
        G, id_map, edges_data, nodes_list = generate_graph_json(PLACE_NAME, 1)

        print(f"\n{'=' * 70}")
        print(f"✅ Graph generated successfully!")
        print(f"File saved in:")
        print(f"  - {GRAPHS_DIR}/graph.json")
        print(f"\nNext step: python3 generator.py --queries-only")
        print(f"{'=' * 70}\n")
    else:
        # Generate graph and all query sets
        G, id_map, edges_data, nodes_list = generate_graph_json(PLACE_NAME, 1)

        print(f"\n-> Generating {NUM_TESTCASES} query sets from graph.json...")
        for query_set_id in range(1, NUM_TESTCASES + 1):
            generate_queries_and_output(G, id_map, edges_data, nodes_list, query_set_id, num_queries=NUM_QUERIES)

        print(f"\n{'=' * 70}")
        print(f"✅ Graph and {NUM_TESTCASES} query sets generated successfully!")
        print(f"Files saved in:")
        print(f"  - {GRAPHS_DIR}/graph.json")
        for i in range(1, NUM_TESTCASES + 1):
            print(f"  - {QUERIES_DIR}/queries_{i}.json")
            print(f"  - {EXPECTED_OUTPUT_DIR}/output_{i}.json")
        print(f"{'=' * 70}\n")