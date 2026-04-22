import osmnx as ox
import math
import networkx as nx

class V2VCommunication:
    def __init__(self):
        self.car_id = None  
    def get_nearby_intersections(self, latitude, longitude, radius=100):
        G = ox.graph_from_point((latitude, longitude), dist=radius, network_type='drive')
        nodes, edges = ox.graph_to_gdfs(G)
        intersections = [node for node, degree in G.degree() if degree >= 3]    
        return intersections , nodes, edges , G
    def get_bearing(self, lat1, lon1, lat2, lon2):
        return math.atan2(lon2 - lon1, lat2 - lat1)
    def calculate_stuff(self, latitude, longitude , flat , flon):
        intersection , nodes , edges , G = self.get_nearby_intersections(latitude, longitude)
        u, v, k = ox.distance.nearest_edges(G, longitude, latitude)
        node_u = G.nodes[u]
        node_v = G.nodes[v]
        road_direction = self.get_bearing(node_u['y'], node_u['x'], node_v['y'], node_v['x'])
        car_direction = self.get_bearing(latitude, longitude, flat, flon)
        if abs(car_direction - road_direction) < math.pi/2:
            forward_node = v
            backward_node = u
        else:
            forward_node = u
            backward_node = v
        lengths = nx.single_source_dijkstra_path_length(G, forward_node, weight='length')
        # Exclude the current/forward node so the nearest intersection is truly ahead.
        valid_intersections = [i for i in intersection if i in lengths and i != forward_node]

        if not valid_intersections:
            raise ValueError('No reachable intersection found ahead of the current node.')

        target_intersection_node = min(valid_intersections, key=lambda i: lengths[i])
        distance_to_intersection = lengths[target_intersection_node]

        # Keep backward compatibility with your earlier variable name.
        target_intersection = target_intersection_node
        return target_intersection, distance_to_intersection , backward_node
    
cars = [{"destination_node" : "node_1id" ,
        "froma_node" : "node_2id" ,
        "time_to_destination" : "distance"}]
def collision_warning(st_car , car_list : list) :
    for cars in car_list :
        if cars['destination_node'] == st_car['destination_node'] and cars['from_node'] != st_car['from_node'] :
            if abs(cars['time_to_destination'] - st_car['time_to_destination']) < 2 :
                return True
    return False


if __name__ == "__main__":
    v2v = V2VCommunication()
    latitude = 37.7749
    longitude = -122.4194
    flat = 37.7750
    flon = -122.4195
    target_intersection, distance_to_intersection = v2v.calculate_stuff(latitude, longitude , flat , flon)  
    print("Nearest Intersection Node:", target_intersection)
    print("Distance to Intersection (m):", distance_to_intersection)    
