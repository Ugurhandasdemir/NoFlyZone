import matplotlib.pyplot as plt
from shapely.geometry import Point, Polygon, LineString
import numpy as np
from scipy.interpolate import splprep, splev
import os
import sys
import json
import random
import time
import asyncio
from mavsdkb import Dronemavsdkb 
from mavsdk import System

class HSS:
    def __init__(self, json_file):
        self.json_file = json_file
        
        print(" Simülasyondan başlangıç konumu alınıyor...")
        # MAVSDK işlemleri için Dronemavsdkb kullan
        self.mavsdk_handler = Dronemavsdkb()
        self.start = self.mavsdk_handler.force_get_simulation_position() #yüksel
        print(f" Simülasyondan alınan UAV konumu: {self.start}")
        
        # JSON dosyasından latitudes ve longitudes'ı çek
        self.latitudes, self.longitudes = self.load_coordinates() #yüksel 
        self.waypoints = list(zip(self.longitudes, self.latitudes))
        self.route_polygon = Polygon(self.waypoints)
        self.buffer_size = 0.0010
        self.edge_buffer_size = 0.0010                                 
        self.original_obstacles = self.load_hss_coordinates() #yüksel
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
        self.goal = None

    def load_coordinates(self): #yüksel değişken olarak atayacak sonrası sil
        """JSON dosyasından latitudes ve longitudes verilerini yükler"""
        if os.stat(self.json_file).st_size == 0:
            raise ValueError("JSON file is empty")
        
        with open(self.json_file, 'r') as f:
            data = json.load(f)
            
            # JSON'dan latitudes ve longitudes'ı al
            latitudes = data.get('latitudes', [])
            longitudes = data.get('longitudes', [])
            
            if not latitudes or not longitudes:
                raise ValueError("latitudes veya longitudes verisi JSON dosyasında bulunamadı!")
            
            if len(latitudes) != len(longitudes):
                raise ValueError("latitudes ve longitudes listelerinin uzunlukları eşit olmalı!")        
            return latitudes, longitudes

    def load_hss_coordinates(self): #yüksel değişken olarak atayacak sonrası sil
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
        
        # Koordinat dönüşümü ekle
        converted_route = []
        for point in route:
            converted_point = {
                "Id": point["Id"],
                "Type": point["Type"],
                # Koordinatları tam olarak dönüştür
                "Latitude": float(point["Latitude"]),
                "Longitude": float(point["Longitude"])
            }
            converted_route.append(converted_point)
        
        with open(filename, 'w') as f:
            json.dump(converted_route, f, indent=2)
        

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
            
            self.return_route_start = self.a_star_rpm(self.goal, self.start, self.prm)
            
            if self.return_route_start:
                self.smooth_flight_return_route = self.smooth_flight_path(self.return_route_start)
                self.smooth_flight_path_with_obstacles(self.smooth_flight_return_route)
            else:
                print("Dönüş rotası bulunamadı. Yeniden rota oluşturuluyor...")
                os.execv(sys.executable, ['python'] + sys.argv)
        else:
            print("Gidiş rotası bulunamadı. Yeniden rota oluşturuluyor...")
            os.execv(sys.executable, ['python'] + sys.argv)

        # Save routes to JSON - 100 waypoint sistemi
        route_points = []
        
        # Outbound route - 50 waypoint
        if self.smooth_flight_outbound_route is not None:
            total_points = len(self.smooth_flight_outbound_route)
            step_size = max(1, total_points // 50)  # 50 outbound waypoint
            
            waypoint_count = 0
            for i in range(0, total_points, step_size):
                if waypoint_count >= 50:
                    break
                if i < total_points:
                    point = self.smooth_flight_outbound_route[i]
                    route_points.append({
                        "Id": len(route_points) + 1, 
                        "Type": "Outbound",
                        "Latitude": point[1], 
                        "Longitude": point[0]
                    })
                    waypoint_count += 1
        
        # Return route - 50 waypoint
        if self.smooth_flight_return_route is not None:
            total_points = len(self.smooth_flight_return_route)
            step_size = max(1, total_points // 50)  # 50 return waypoint
            
            waypoint_count = 0
            for i in range(0, total_points, step_size):
                if waypoint_count >= 50:
                    break
                if i < total_points:
                    point = self.smooth_flight_return_route[i]
                    route_points.append({
                        "Id": len(route_points) + 1, 
                        "Type": "Return",
                        "Latitude": point[1], 
                        "Longitude": point[0]
                    })
                    waypoint_count += 1
        
        # Landing waypoint ekle
        route_points.append({
            "Id": len(route_points) + 1, 
            "Type": "Landing",
            "Latitude": self.start[1], 
            "Longitude": self.start[0]
        })
        
        # Kaydet
        self.save_route_to_json(route_points, '/home/ugo/Documents/Python/HSS-Deneme_1/smooth_route.json')
        
        print(f" Route Planning Tamamlandı:")
        print(f"   • Outbound Waypoints: 50")
        print(f"   • Return Waypoints: 50") 
        print(f"   • Landing: 1")
        print(f"   • JSON'a kaydedilen toplam: {len(route_points)} waypoint")
        print(f"   • Mission'da toplam: 102 waypoint (Takeoff + 50 + 50 + Landing)")

    async def execute_mission_async(self, altitude=100):
        """Mission'ı Dronemavsdkb'ye delege eder - Kod tekrarı yok"""
        try:
            print(" Mission Dronemavsdkb'ye delege ediliyor...")
            
            # HSS verilerini mavsdkb'ye aktar
            self.mavsdk_handler.start = self.start
            self.mavsdk_handler.original_obstacles = self.original_obstacles
            self.mavsdk_handler.buffer_size = self.buffer_size
            self.mavsdk_handler.longitudes = self.longitudes
            self.mavsdk_handler.latitudes = self.latitudes
            self.mavsdk_handler.smooth_flight_outbound_route = self.smooth_flight_outbound_route
            self.mavsdk_handler.smooth_flight_return_route = self.smooth_flight_return_route
            
            # Mission'ı çalıştır
            success = await self.mavsdk_handler.execute_mission_async(altitude=altitude)
            return success
            
        except Exception as e:
            print(f" Mission execution hatası: {str(e)}")
            return False

    def visualize_route(self):
        """Route görselleştirme - 100 waypoint sistemi"""
        print(" Route görselleştirme başlatılıyor...")
        
        try:
            fig, ax = plt.subplots(figsize=(16, 12))

            # ORİJİNAL HSS alanlarını çiz (kırmızı daireler)
            for idx, ob in enumerate(self.original_obstacles):
                center = ob["center"]
                radius = ob["radius"]
                original_circle = plt.Circle(center, radius, color='red', alpha=0.8, 
                                           label='Orijinal HSS Alanları (QGC)' if idx == 0 else "")
                ax.add_artist(original_circle)
                
                # Buffer eklenmiş halini de göster (turuncu)
                buffered_radius = radius + self.buffer_size
                buffered_circle = plt.Circle(center, buffered_radius, color='orange', alpha=0.5, 
                                           label='Buffer Eklenmiş HSS (Planning)' if idx == 0 else "")
                ax.add_artist(buffered_circle)
                
                # Merkez noktasını işaretle
                ax.scatter(*center, color='darkred', s=20, marker='x')
                
                # Radius bilgilerini göster
                ax.text(center[0], center[1] + radius + 0.0002, 
                       f'HSS-{idx+1}\nR:{radius*111325:.0f}m\nB:{buffered_radius*111325:.0f}m', 
                       ha='center', va='bottom', fontsize=8, 
                       bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.8))
                
            # Başlangıç ve hedef noktaları
            ax.scatter(*self.start, color='blue', label="Başlangıç (UAV)", s=200, marker='o', 
                      edgecolors='darkblue', linewidth=3)
            if hasattr(self, 'goal') and self.goal:
                ax.scatter(*self.goal, color='green', label="Hedef Nokta", s=200, marker='s', 
                          edgecolors='darkgreen', linewidth=3)

            # Smooth rotaları çiz
            if self.smooth_flight_outbound_route is not None:
                smooth_x, smooth_y = self.smooth_flight_outbound_route.T
                ax.plot(smooth_x, smooth_y, color='purple', linewidth=4, label='Smooth Gidiş Rotası', alpha=0.9)
                
                # 50 waypoint'leri göster
                total_points = len(self.smooth_flight_outbound_route)
                step_size = max(1, total_points // 50)
                waypoint_x = []
                waypoint_y = []
                for i in range(0, total_points, step_size):
                    if i < total_points and len(waypoint_x) < 50:
                        waypoint_x.append(self.smooth_flight_outbound_route[i][0])
                        waypoint_y.append(self.smooth_flight_outbound_route[i][1])
                ax.scatter(waypoint_x, waypoint_y, color='purple', s=40, marker='o', alpha=0.9, 
                          label=f'Gidiş Waypoints ({len(waypoint_x)})')

            if self.smooth_flight_return_route is not None:
                smooth_x, smooth_y = self.smooth_flight_return_route.T
                ax.plot(smooth_x, smooth_y, color='cyan', linewidth=4, label='Smooth Dönüş Rotası', alpha=0.9)
                
                # 50 waypoint'leri göster
                total_points = len(self.smooth_flight_return_route)
                step_size = max(1, total_points // 50)
                waypoint_x = []
                waypoint_y = []
                for i in range(0, total_points, step_size):
                    if i < total_points and len(waypoint_x) < 50:
                        waypoint_x.append(self.smooth_flight_return_route[i][0])
                        waypoint_y.append(self.smooth_flight_return_route[i][1])
                ax.scatter(waypoint_x, waypoint_y, color='cyan', s=40, marker='s', alpha=0.9, 
                          label=f'Dönüş Waypoints ({len(waypoint_x)})')
            
            # Sınır çizgilerini çiz
            plt.plot(self.longitudes, self.latitudes, marker='o', linestyle='-', color='b', 
                    linewidth=3, markersize=10, label='Sınır Çizgisi')
            plt.scatter(self.longitudes, self.latitudes, color='red', s=120, marker='^', 
                       edgecolors='darkred', linewidth=2, label='Sınır Noktaları')
            plt.plot([self.longitudes[-1], self.longitudes[0]], [self.latitudes[-1], self.latitudes[0]], 
                    linestyle='-', color='b', linewidth=3)

            # Grafik ayarları
            ax.set_xlim(min(self.longitudes) - 0.001, max(self.longitudes) + 0.001)
            ax.set_ylim(min(self.latitudes) - 0.001, max(self.latitudes) + 0.001)
            ax.set_aspect('equal', adjustable='box')
            ax.set_title("Fixed Wing UAV - Route Planning (100 Waypoint System)", fontsize=16, fontweight='bold')
            ax.set_xlabel("Longitude", fontsize=14)
            ax.set_ylabel("Latitude", fontsize=14)
            ax.grid(True, alpha=0.3)
            ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left', fontsize=10)
            plt.tight_layout()
            
            # Bilgi yazdır
            outbound_count = len(self.smooth_flight_outbound_route) if self.smooth_flight_outbound_route is not None else 0
            return_count = len(self.smooth_flight_return_route) if self.smooth_flight_return_route is not None else 0
            
            print(f" Görselleştirme tamamlandı:")
            print(f"   • HSS Alanları: {len(self.original_obstacles)}")
            print(f"   • Buffer: {self.buffer_size*111325:.1f} metre")
            print(f"   • Outbound Route Points: {outbound_count}")
            print(f"   • Return Route Points: {return_count}")
            print(f"   • Mission Waypoints: 102 (Takeoff + 50 + 50 + Landing)")
            
            plt.show()
            
        except Exception as e:
            print(f" Görselleştirme hatası: {str(e)}")
            print(" Görselleştirme olmadan devam ediliyor...")

# Ana program
async def main():
    json_file = '/home/ugo/Documents/Python/NoFlyZone-UAV-Routing-main/updated_deneme.json'
    
    print("🚁 100 Waypoint Fixed Wing UAV Mission Planner")
    print("=" * 60)
    
    # HSS sınıfını başlat
    hss = HSS(json_file)
    
    # Rota planla
    print("🗺️  Route planning başlatılıyor...")
    hss.plan_route()
    
    # Görselleştirme göster
    print("📊 Route görselleştirme...")
    hss.visualize_route()
    
    print("🔄 100 waypoint mission otomatik yükleniyor...")
    print("=" * 60)
    success = await hss.execute_mission_async(altitude=100)
    
    if success:
        print(" 100 Waypoint Mission başarıyla tamamlandı!")
        print("QGroundControl'da ~102 waypoint görmelisiniz")
    else:
        print(" Mission başarısız!")
        print(" QGroundControl'ı kontrol edin ve manuel mission moduna geçin")

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except RuntimeError as e:
        if "cannot be called from a running event loop" in str(e):
            print(" Event loop çakışması tespit edildi, yeni loop oluşturuluyor...")
            new_loop = asyncio.new_event_loop()
            asyncio.set_event_loop(new_loop)
            new_loop.run_until_complete(main())
            new_loop.close()
        else:
            raise e