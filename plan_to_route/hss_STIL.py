import matplotlib.pyplot as plt
from shapely.geometry import Point, Polygon, LineString
import numpy as np
import os
import sys
import json
import random
import time
import asyncio
from mavsdk import System

# NEW: geomdl (NURBS-Python) optional
try:
    from geomdl import BSpline, knotvector
    _GEOMDL_AVAILABLE = True
except Exception:
    _GEOMDL_AVAILABLE = False

class HSS:
    def __init__(self):
        
        print(" Simülasyondan başlangıç konumu alınıyor...")
        # MAVSDK işlemleri için Dronemavsdkb kullan

        # Format: (longitude, latitude) - 30_kasim.plan'dan polygon[0] noktası
        self.start = (41.237865, 39.905759) #yüksel Uçurmadan önce elle gir
        print(f" Simülasyondan alınan UAV konumu: {self.start}")
        
        # JSON dosyasından latitudes ve longitudes'ı çek
        self.latitudes, self.longitudes = self.load_coordinates() #yüksel Uçurmadan önce elle gir
        self.waypoints = list(zip(self.longitudes, self.latitudes))
        self.route_polygon = Polygon(self.waypoints)
        self.buffer_size = 0.0001  # 0.0010'dan 0.0003'e düşürüldü
        self.edge_buffer_size = 0.0002  # 0.0010'dan 0.0003'e düşürüldü                                 
        self.original_obstacles = self.load_hss_coordinates() #yüksel Uçurmadan önce elle gir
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

        # NEW: PRM noktalarını görselleştirmek için sakla
        self.prm_points_outbound = []
        self.prm_points_return = None

        # Waypoint sayısı ayarları
        self.outbound_waypoint_count = 25  # Gidiş için waypoint sayısı (50'den 25'e düşürüldü)
        self.return_waypoint_count = 25   # Dönüş için waypoint sayısı (50'den 25'e düşürüldü)

    def load_coordinates(self): #yüksel değişken olarak atayacak sonrası sil
        # 30_kasim.plan'dan polygon koordinatları - format: [lat, lon]
        latitudes = [
            39.90743446211029,
            39.908519297055314,
            39.903812693627394,
            39.90383770025458
        ]
        longitudes = [
            41.235577680920414,
            41.239517912684846,
            41.239963568353005,
            41.23558501442406
        ]   
        return latitudes, longitudes

    def load_hss_coordinates(self): #yüksel değişken olarak atayacak sonrası sil
        # 30_kasim.plan'dan circle koordinatları - format: center = [lat, lon]
        hss_points = [
            {
                "id": 0,
                "hssEnlem": 39.90670385330196,
                "hssBoylam": 41.23672551662699,
                "hssYaricap": 57.50072897061456
            },
            {
                "id": 1,
                "hssEnlem": 39.90677256804243,
                "hssBoylam": 41.23881568179772,
                "hssYaricap": 59.54144015316878
            },
            {
                "id": 2,
                "hssEnlem": 39.90419953533366,
                "hssBoylam": 41.239542263019075,
                "hssYaricap": 89.27156750711586
            },
            {
                "id": 3,
                "hssEnlem": 39.905221781109724,
                "hssBoylam": 41.236810836709225,
                "hssYaricap": 41.11461859965696
            }
        ]
        original_obstacles = []
        for point in hss_points:
            obstacle = {
                # Format: (longitude, latitude)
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
    def _dedup_consecutive(points):
        pts = [tuple(points[0])]
        for p in points[1:]:
            t = tuple(p)
            if t != pts[-1]:
                pts.append(t)
        return pts

    @staticmethod
    def smooth_flight_path_geomdl(path, samples=500, degree=3):
        """
        geomdl ile clamped uniform B-Spline üretir.
        Not: Bu bir "approximation"dır (kontrol noktalarından geçmek zorunda değil),
        ancak clamped knot vector sayesinde ilk/son noktaya oturur.
        """
        pts = [tuple(p) for p in path]
        if len(pts) == 0:
            return np.zeros((0, 2), dtype=float)
        if len(pts) == 1:
            p = np.array(pts[0], dtype=float)
            return np.vstack([p, p])

        pts = HSS._dedup_consecutive(pts)
        if len(pts) == 1:
            p = np.array(pts[0], dtype=float)
            return np.vstack([p, p])

        deg = int(min(max(1, degree), len(pts) - 1))
        curve = BSpline.Curve()
        curve.degree = deg
        curve.ctrlpts = [[float(x), float(y)] for x, y in pts]
        curve.knotvector = knotvector.generate(deg, len(pts))  # clamped uniform
        curve.sample_size = int(max(2, samples))
        return np.array(curve.evalpts, dtype=float)

    @staticmethod
    def smooth_flight_path_chaikin(path, refinements=4):
        """
        SciPy/geomdl yoksa da "yumuşak" polyline üretmek için Chaikin corner-cutting.
        """
        pts = [tuple(p) for p in path]
        if len(pts) == 0:
            return np.zeros((0, 2), dtype=float)
        if len(pts) == 1:
            p = np.array(pts[0], dtype=float)
            return np.vstack([p, p])

        pts = HSS._dedup_consecutive(pts)
        if len(pts) == 1:
            p = np.array(pts[0], dtype=float)
            return np.vstack([p, p])

        arr = np.array(pts, dtype=float)
        for _ in range(int(max(0, refinements))):
            new_pts = [arr[0]]
            for i in range(len(arr) - 1):
                p0 = arr[i]
                p1 = arr[i + 1]
                q = 0.75 * p0 + 0.25 * p1
                r = 0.25 * p0 + 0.75 * p1
                new_pts.extend([q, r])
            new_pts.append(arr[-1])
            arr = np.array(new_pts, dtype=float)
        return arr

    @staticmethod
    def smooth_flight_path(path, smoothing_factor=50):
        # CHANGED: SciPy tamamen kaldırıldı. geomdl varsa geomdl, yoksa Chaikin.
        if _GEOMDL_AVAILABLE:
            return HSS.smooth_flight_path_geomdl(path, samples=500, degree=3)

        # SciPy yok => NumPy Chaikin fallback
        return HSS.smooth_flight_path_chaikin(path, refinements=4)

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
        self.prm_points_outbound = points[:]  # NEW: outbound PRM node listesi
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
            self.prm_points_return = points[:]  # NEW: return PRM node listesi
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

        # Save routes - waypoint sistemi
        route_points = []
        
        # Outbound route
        if self.smooth_flight_outbound_route is not None:
            total_points = len(self.smooth_flight_outbound_route)
            step_size = max(1, total_points // self.outbound_waypoint_count)
            
            waypoint_count = 0
            for i in range(0, total_points, step_size):
                if waypoint_count >= self.outbound_waypoint_count:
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
        
        # Return route
        if self.smooth_flight_return_route is not None:
            total_points = len(self.smooth_flight_return_route)
            step_size = max(1, total_points // self.return_waypoint_count)
            
            waypoint_count = 0
            for i in range(0, total_points, step_size):
                if waypoint_count >= self.return_waypoint_count:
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
        
        # Jump waypoint ekle (Landing yerine)
        route_points.append({
            "Id": len(route_points) + 1, 
            "Type": "Jump",
            "Latitude": self.start[1], 
            "Longitude": self.start[0]
        })
        
        # JSON formatında kaydet
        json_path = '/home/ugo/Documents/Python/NoFlyZone/NoFlyZone-UAV-Routing-main (3rd copy)/smooth_route.json'
        self.save_route_to_json(route_points, json_path)
        
        # QGC WPL 110 formatında kaydet
        waypoint_path = '/home/ugo/Documents/Python/NoFlyZone/mission.waypoints'
        self.save_route_to_waypoint(route_points, waypoint_path)
        
        print(f" Route Planning Tamamlandı:")
        print(f"   • Outbound Waypoints: {self.outbound_waypoint_count}")
        print(f"   • Return Waypoints: {self.return_waypoint_count}") 
        print(f"   • Landing: 1")
        print(f"   • JSON'a kaydedilen: {len(route_points)} waypoint")
        print(f"   • QGC WPL 110'a kaydedilen: {len(route_points) + 2} waypoint (Home + Takeoff + Route)")
        print(f"   📁 Dosyalar:")
        print(f"      - {json_path}")
        print(f"      - {waypoint_path}")


    #async def execute_mission_async(self, altitude=100):
    #    try:
    #        print(" Mission Dronemavsdkb'ye delege ediliyor...")
            
            # HSS verilerini mavsdkb'ye aktar
    #        self.mavsdk_handler.start = self.start
    #        self.mavsdk_handler.original_obstacles = self.original_obstacles
    #        self.mavsdk_handler.buffer_size = self.buffer_size
    #        self.mavsdk_handler.longitudes = self.longitudes
    #        self.mavsdk_handler.latitudes = self.latitudes
    #        self.mavsdk_handler.smooth_flight_outbound_route = self.smooth_flight_outbound_route
    #        self.mavsdk_handler.smooth_flight_return_route = self.smooth_flight_return_route
            
            # Mission'ı çalıştır
    #        success = await self.mavsdk_handler.execute_mission_async(altitude=altitude)
    #        return success
            
    #    except Exception as e:
    #        print(f" Mission execution hatası: {str(e)}")
    #        return False

    def save_route_to_waypoint(self, route, filename):
        directory = os.path.dirname(filename)
        if not os.path.exists(directory):
            os.makedirs(directory)
        
        with open(filename, 'w') as f:
            # QGC WPL 110 header
            f.write("QGC WPL 110\n")
            
            # Home position (index 0)
            f.write(f"0\t1\t0\t16\t0\t0\t0\t0\t{route[0]['Latitude']:.8f}\t{route[0]['Longitude']:.8f}\t491.000000\t1\n")
            
            # Takeoff waypoint (index 1)
            f.write(f"1\t0\t3\t22\t15.00000000\t0.00000000\t0.00000000\t0.00000000\t{route[0]['Latitude']:.8f}\t{route[0]['Longitude']:.8f}\t100.000000\t1\n")
            
            # Route waypoints
            waypoint_index = 2
            jump_target_index = 2  # Jump back to first route waypoint
            
            for point in route:
                if point["Type"] == "Jump":
                    # Jump waypoint - Command 177 = MAV_CMD_DO_JUMP
                    # param1: target waypoint, param2: repeat count (-1 = infinite)
                    f.write(f"{waypoint_index}\t0\t3\t177\t{jump_target_index}\t-1\t0.00000000\t0.00000000\t{point['Latitude']:.8f}\t{point['Longitude']:.8f}\t100.000000\t1\n")
                else:
                    # Normal waypoint - Command 16 = MAV_CMD_NAV_WAYPOINT
                    f.write(f"{waypoint_index}\t0\t3\t16\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t{point['Latitude']:.8f}\t{point['Longitude']:.8f}\t100.000000\t1\n")
                waypoint_index += 1
        
        print(f" ✅ QGC WPL 110 waypoint dosyası kaydedildi: {filename}")
        print(f"    Toplam waypoint: {waypoint_index} (Home + Takeoff + {len(route)} route points)")
        print(f"    🔄 Son komut: DO_JUMP - Waypoint #{jump_target_index}'e sonsuz döngü")

    def visualize_route(self):
        """Route görselleştirme - waypoint sistemi"""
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
            
            # KENAR SINIRLARI - Orijinal çizgi
            plt.plot(self.longitudes, self.latitudes, marker='o', linestyle='-', color='b', 
                    linewidth=3, markersize=10, label='Sınır Çizgisi (Orijinal)')
            plt.scatter(self.longitudes, self.latitudes, color='red', s=120, marker='^', 
                    edgecolors='darkred', linewidth=2, label='Sınır Noktaları')
            plt.plot([self.longitudes[-1], self.longitudes[0]], [self.latitudes[-1], self.latitudes[0]], 
                    linestyle='-', color='b', linewidth=3)
            
            # KENAR BUFFER ZONE'LARI - Her kenarın etrafı
            for i, buffer_zone in enumerate(self.waypoint_buffers):
                # Buffer zone'u polygon olarak çiz
                x, y = buffer_zone.exterior.xy
                ax.fill(x, y, color='yellow', alpha=0.3, edgecolor='orange', linewidth=2,
                    label='Kenar Buffer Zone' if i == 0 else "")
                
                # Buffer genişliğini göster
                pt1 = self.waypoints[i]
                pt2 = self.waypoints[(i + 1) % len(self.waypoints)]
                mid_x = (pt1[0] + pt2[0]) / 2
                mid_y = (pt1[1] + pt2[1]) / 2
                buffer_meters = self.edge_buffer_size * 111325
                ax.text(mid_x, mid_y, f'Buffer: {buffer_meters:.0f}m', 
                    ha='center', va='center', fontsize=9, color='darkorange',
                    bbox=dict(boxstyle="round,pad=0.3", facecolor="lightyellow", alpha=0.9))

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
                
                # Waypoint'leri göster - dinamik sayı
                total_points = len(self.smooth_flight_outbound_route)
                step_size = max(1, total_points // self.outbound_waypoint_count)
                waypoint_x = []
                waypoint_y = []
                for i in range(0, total_points, step_size):
                    if i < total_points and len(waypoint_x) < self.outbound_waypoint_count:
                        waypoint_x.append(self.smooth_flight_outbound_route[i][0])
                        waypoint_y.append(self.smooth_flight_outbound_route[i][1])
                ax.scatter(waypoint_x, waypoint_y, color='purple', s=40, marker='o', alpha=0.9, 
                        label=f'Gidiş Waypoints ({len(waypoint_x)})')

            if self.smooth_flight_return_route is not None:
                smooth_x, smooth_y = self.smooth_flight_return_route.T
                ax.plot(smooth_x, smooth_y, color='cyan', linewidth=4, label='Smooth Dönüş Rotası', alpha=0.9)
                
                # Waypoint'leri göster - dinamik sayı
                total_points = len(self.smooth_flight_return_route)
                step_size = max(1, total_points // self.return_waypoint_count)
                waypoint_x = []
                waypoint_y = []
                for i in range(0, total_points, step_size):
                    if i < total_points and len(waypoint_x) < self.return_waypoint_count:
                        waypoint_x.append(self.smooth_flight_return_route[i][0])
                        waypoint_y.append(self.smooth_flight_return_route[i][1])
                ax.scatter(waypoint_x, waypoint_y, color='cyan', s=40, marker='s', alpha=0.9, 
                        label=f'Dönüş Waypoints ({len(waypoint_x)})')

            # NEW: PRM noktalarını çiz (gidiş/dönüş)
            if getattr(self, "prm_points_outbound", None):
                prm_x, prm_y = zip(*self.prm_points_outbound)
                ax.scatter(prm_x, prm_y, s=8, color="gray", alpha=0.35, label="PRM Nodes (Outbound)")
            if getattr(self, "prm_points_return", None):
                prm_x2, prm_y2 = zip(*self.prm_points_return)
                ax.scatter(prm_x2, prm_y2, s=8, color="black", alpha=0.20, label="PRM Nodes (Return)")

            # NEW: A* ham path (gidiş) çiz
            # if getattr(self, "goal_route", None):
            #     gr = np.array(self.goal_route)
            #     ax.plot(gr[:, 0], gr[:, 1], color="magenta", linewidth=2.5, alpha=0.9, marker="o",
            #             markersize=4, label=f"A* Path (Outbound) ({len(self.goal_route)} nodes)")

            # NEW: A* ham path (dönüş) çiz
            # if getattr(self, "return_route_start", None):
            #     rr = np.array(self.return_route_start)
            #     ax.plot(rr[:, 0], rr[:, 1], color="deepskyblue", linewidth=2.5, alpha=0.9, marker="s",
            #             markersize=4, label=f"A* Path (Return) ({len(self.return_route_start)} nodes)")

            # Grafik ayarları
            ax.set_xlim(min(self.longitudes) - 0.001, max(self.longitudes) + 0.001)
            ax.set_ylim(min(self.latitudes) - 0.001, max(self.latitudes) + 0.001)
            ax.set_aspect('equal', adjustable='box')
            ax.set_title("Fixed Wing UAV - Route Planning with Buffer Zones", fontsize=16, fontweight='bold')
            ax.set_xlabel("Longitude", fontsize=14)
            ax.set_ylabel("Latitude", fontsize=14)
            ax.grid(True, alpha=0.3)
            ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left', fontsize=10)
            plt.tight_layout()
            
            # Bilgi yazdır - dinamik sayılar
            outbound_count = len(self.smooth_flight_outbound_route) if self.smooth_flight_outbound_route is not None else 0
            return_count = len(self.smooth_flight_return_route) if self.smooth_flight_return_route is not None else 0
            
            print(f" Görselleştirme tamamlandı:")
            print(f"   • HSS Alanları: {len(self.original_obstacles)}")
            print(f"   • HSS Buffer: {self.buffer_size*111325:.1f} metre")
            print(f"   • Kenar Buffer: {self.edge_buffer_size*111325:.1f} metre")
            print(f"   • Outbound Route Points: {outbound_count}")
            print(f"   • Return Route Points: {return_count}")
            print(f"   • Mission Waypoints: {self.outbound_waypoint_count + self.return_waypoint_count + 2} (Takeoff + {self.outbound_waypoint_count} + {self.return_waypoint_count} + Landing)")
            
            plt.show()
            
        except Exception as e:
            print(f" Görselleştirme hatası: {str(e)}")
            print(" Görselleştirme olmadan devam ediliyor...")

# Ana program
async def main():
    #json_file = '/home/ugo/Documents/Python/NoFlyZone-UAV-Routing-main/updated_deneme.json'
    
    print("100 Waypoint Fixed Wing UAV Mission Planner")
    print("=" * 60)
    
    # HSS sınıfını başlat
    hss = HSS()
    
    # Rota planla
    print("Route planning başlatılıyor...")
    hss.plan_route()
    
    # Görselleştirme göster
    print("Route görselleştirme...")
    hss.visualize_route()
    
    print("100 waypoint mission otomatik yükleniyor...")
    print("=" * 60)
    #success = await hss.execute_mission_async(altitude=100)
    
    #if success:
    #    print(" 100 Waypoint Mission başarıyla tamamlandı!")
    #    print("QGroundControl'da ~102 waypoint görmelisiniz")
    #else:
    #    print(" Mission başarısız!")
    #    print(" QGroundControl'ı kontrol edin ve manuel mission moduna geçin")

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