import matplotlib.pyplot as plt
from shapely.geometry import Point, Polygon, LineString
import numpy as np
from scipy.interpolate import splprep, splev
import os
import sys
import json
import random

class HSS:
    def __init__(self, json_file, start, latitudes, longitudes):
        self.json_file = json_file
        self.start = start
        self.latitudes = latitudes 
        self.longitudes = longitudes
        self.waypoints = list(zip(longitudes, latitudes))
        self.route_polygon = Polygon(self.waypoints)
        self.buffer_size = 0.0007
        self.edge_buffer_size = 0.0007
        self.original_obstacles = self.load_hss_coordinates()
        self.obstacles = [Point(ob["center"]).buffer(ob["radius"] + self.buffer_size) 
                         for ob in self.original_obstacles]
        self.waypoint_buffers = self.create_waypoint_buffers()
        self.obstacles.extend(self.waypoint_buffers)
        self.smooth_flight_outbound_route = None
        self.smooth_flight_return_route = None
        self.route_points = []
        self.prm = None
        self.goal_route = None
        self.return_route_start = None

    def load_hss_coordinates(self):
        if os.stat(self.json_file).st_size == 0:
            raise ValueError("JSON file is empty")
        
        with open(self.json_file, 'r') as f:
            data = json.load(f)
            hss_points = data['hss_koordinat_bilgileri']
            
            original_obstacles = []
            for point in hss_points:
                obstacle = {
                    "center": (point['hssBoylam'], point['hssEnlem']),
                    "radius": point['hssYaricap'] / 111325,
                }
                original_obstacles.append(obstacle)
                
        return original_obstacles

    def create_waypoint_buffers(self):
        waypoint_lines = []
        for i in range(len(self.waypoints)):
            pt1 = self.waypoints[i]
            pt2 = self.waypoints[(i + 1) % len(self.waypoints)]
            line = LineString([pt1, pt2])
            buffered_line = line.buffer(self.edge_buffer_size)
            waypoint_lines.append(buffered_line)
        return waypoint_lines

    def is_in_forbiden_zone(self, point):
        for obstacle in self.obstacles:
            if obstacle.contains(Point(point)):
                return True
        return False

    def generate_random_points(self, sample_count):
        points = []
        while len(points) < sample_count:
            min_lon, min_lat, max_lon, max_lat = self.route_polygon.bounds
            x = np.random.uniform(min_lon, max_lon)
            y = np.random.uniform(min_lat, max_lat)
            point = (x, y)
            if self.route_polygon.contains(Point(point)) and not self.is_in_forbiden_zone(point):
                points.append(point)
        return points

    @staticmethod
    def distance_between_points(p1, p2):
        return np.linalg.norm(np.array(p1) - np.array(p2))

    def create_prm(self, points, k=5):
        edge = {}
        for point in points:
            distance = [(self.distance_between_points(point, point2), point2) 
                       for point2 in points if point2 != point]
            distance.sort(key=lambda x: x[0])
            neighbor = [neighbor for _, neighbor in distance[:k]]
            edge[point] = neighbor
        return edge

    def a_star_rpm(self, start, end, prm):
        open_set = set()
        come_from = {}
        g_score = {node: float('inf') for node in prm}
        g_score[start] = 0 
        f_score = {node: float('inf') for node in prm} 
        f_score[start] = self.distance_between_points(start, end)
        open_set.add(start)
        
        while open_set:
            current = min(open_set, key=lambda x: f_score[x])
            if current == end:
                path = []
                while current in come_from:
                    path.append(current)
                    current = come_from[current]
                path.append(start)
                return path[::-1]
            
            open_set.remove(current)
            for neighbor in prm.get(current, []):
                tentative_g_score = g_score[current] + self.distance_between_points(current, neighbor)
                if tentative_g_score < g_score[neighbor]:
                    come_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = g_score[neighbor] + self.distance_between_points(neighbor, end)
                    if neighbor not in open_set:
                        open_set.add(neighbor)
        return None

    @staticmethod
    def smooth_flight_path(path, smoothing_factor=50):
        path = np.array(path).T
        tck, _ = splprep(path, s=smoothing_factor)
        smooth_u = np.linspace(0, 1, 500)
        smooth_flight_path = splev(smooth_u, tck)
        return np.array(smooth_flight_path).T

    def smooth_flight_path_with_obstacles(self, route):
        line = LineString(route)
        for obstacle in self.original_obstacles:
            obstacles_geometry = Point(obstacle["center"]).buffer(obstacle["radius"])
            if obstacles_geometry.intersects(line):
                print("Rota hss alanından geçiyor...")
                os.execv(sys.executable, ['python'] + sys.argv)
        return False

    def generate_random_goal(self, start, obstacles, route_polygon, prm):
        # Calculate minimum required distance (half of map dimensions)
        min_lon, min_lat, max_lon, max_lat = route_polygon.bounds
        map_width = max_lon - min_lon
        map_height = max_lat - min_lat
        min_distance = max(map_width, map_height) / 2
        
        for point in prm:
            if (route_polygon.contains(Point(point)) and 
                not self.is_in_forbiden_zone(point) and
                self.distance_between_points(start, point) >= min_distance):
                return point
        
        raise ValueError("Could not find valid goal point within PRM")

    def save_route_to_json(self, route, filename):
        directory = os.path.dirname(filename)
        if not os.path.exists(directory):
            os.makedirs(directory)
        with open(filename, 'w') as f:
            json.dump(route, f, indent=2)

    def plan_route(self):
        points = self.generate_random_points(300)
        points.append(self.start)
        self.prm = self.create_prm(points)

        self.goal = self.generate_random_goal(self.start, self.obstacles, self.route_polygon, self.prm)
        self.goal_route = self.a_star_rpm(self.start, self.goal, self.prm)    

        if self.goal_route:
            self.smooth_flight_outbound_route = self.smooth_flight_path(self.goal_route)
            self.smooth_flight_path_with_obstacles(self.smooth_flight_outbound_route)
            
            return_rota = LineString(self.goal_route)
            self.obstacles.append(return_rota.buffer(self.buffer_size))
            
            points = self.generate_random_points(300)
            points.append(self.start)
            points.append(self.goal)
            self.prm = self.create_prm(points)
            
            self.return_route_start = self.a_star_rpm(self.start, self.goal, self.prm)
            
            if self.return_route_start:
                self.smooth_flight_return_route = self.smooth_flight_path(self.return_route_start)
                self.smooth_flight_path_with_obstacles(self.smooth_flight_return_route)
            else:
                print("Dönüş rotası bulunamadı. Yeniden rota oluşturuluyor...")
                os.execv(sys.executable, ['python'] + sys.argv)
        else:
            print("Gidiş rotası bulunamadı. Yeniden rota oluşturuluyor...")
            os.execv(sys.executable, ['python'] + sys.argv)

        # Save routes to JSON
        route_points = []
        if self.smooth_flight_outbound_route is not None:
            for idx, point in enumerate(self.smooth_flight_outbound_route, start=1):
                route_points.append({"Id": idx, "Latitude": point[1], "Longitude": point[0]})
        if self.smooth_flight_return_route is not None:
            for idx, point in enumerate(reversed(self.smooth_flight_return_route), start=len(route_points) + 1):
                route_points.append({"Id": idx, "Latitude": point[1], "Longitude": point[0]})
        self.save_route_to_json(route_points, '/home/ugo/Documents/Python/HSS-Deneme_1/smooth_route.json')

    def visualize_route(self):
        fig, ax = plt.subplots(figsize=(10, 10))

        for ob in self.original_obstacles:
            center = ob["center"]
            radius = ob["radius"]
            circle = plt.Circle(center, radius, color='red', alpha=0.5)
            ax.add_artist(circle)
            
        for obstacle in self.obstacles:
            if isinstance(obstacle, Point):
                x, y = obstacle.exterior.xy
                ax.fill(x, y, color='orange', alpha=0.3)
            else:
                x, y = obstacle.exterior.xy
                ax.fill(x, y, color='orange', alpha=0.3)
                
        for point, neighbors in self.prm.items():
            for neighbor in neighbors:
                ax.plot([point[0], neighbor[0]], [point[1], neighbor[1]], color='lightgray', linestyle='--', linewidth=0.5)

        ax.scatter(*self.start, color='blue', label="Start", s=100)
        ax.scatter(*self.goal, color='green', label="Goal", s=100)

        if self.goal_route:
            route_x, route_y = zip(*self.goal_route)
            ax.plot(route_x, route_y, color='black', linewidth=1)

        if self.smooth_flight_outbound_route is not None:
            smooth_x, smooth_y = self.smooth_flight_outbound_route.T
            ax.plot(smooth_x, smooth_y, color='purple', linewidth=2)

        if self.return_route_start:
            route_x, route_y = zip(*self.return_route_start)
            ax.plot(route_x, route_y, color='blue', linewidth=1)

        if self.smooth_flight_return_route is not None:
            smooth_x, smooth_y = self.smooth_flight_return_route.T
            ax.plot(smooth_x, smooth_y, color='cyan', linewidth=2)
        
        plt.plot(self.longitudes, self.latitudes, marker='o', linestyle='-', color='b')
        plt.scatter(self.longitudes, self.latitudes, color='red')
        plt.plot([self.longitudes[3], self.longitudes[0]], [self.latitudes[3], self.latitudes[0]], linestyle='-', color='b')

        ax.set_xlim(min(self.longitudes), max(self.longitudes))
        ax.set_ylim(min(self.latitudes), max(self.latitudes))
        ax.set_aspect('equal', adjustable='box')
        ax.set_title("Fixed Wing UAV - PRM and Smoothed Route")
        ax.legend()
        plt.show()

# Usage example:
if __name__ == "__main__":
    json_file = r'C:\Users\ugurh\Documents\Python\HSS-Deneme_1\deneme.json'
    start = (29.00199, 40.23815)
    latitudes = [40.2390468, 40.2442063, 40.2320359, 40.2286612]
    longitudes = [29.0140343, 29.0021896, 28.9952374, 29.0128756]

    hss = HSS(json_file, start, latitudes, longitudes)
    hss.plan_route()
    hss.visualize_route()
