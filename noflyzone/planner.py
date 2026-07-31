"""PRM + A* tabanlı, yasaklı bölgelerden kaçınan İHA rota planlayıcı.

Uçuş alanı ve yasaklı bölgeler ya bir JSON dosyasından (QGroundControl .plan
dosyasından `plan_parser` ile üretilen) ya da sınıf içindeki varsayılan
koordinatlardan okunur. Üretilen rota JSON, QGC WPL 110 (.waypoints) ve
QGroundControl .plan formatlarında dışa aktarılır.
"""

import json
import os
import random

import matplotlib.pyplot as plt
import numpy as np
from shapely.geometry import Point, Polygon, LineString

try:
    from geomdl import BSpline, knotvector
    _GEOMDL_AVAILABLE = True
except Exception:
    _GEOMDL_AVAILABLE = False

# Bir derece enlemin metre karşılığı; yarıçapları dereceye çevirmek için kullanılır.
METERS_PER_DEGREE = 111325

# JSON verilmediğinde kullanılan varsayılan uçuş alanı (Erzurum / atolye.plan)
DEFAULT_START = (41.2471321, 39.8996742)
DEFAULT_LATITUDES = [
    39.90151530131763,
    39.901014805148336,
    39.8995729982263,
    39.89953867762098,
]
DEFAULT_LONGITUDES = [
    41.24611835629963,
    41.24849077129343,
    41.24739658826587,
    41.24678754148346,
]
DEFAULT_NO_FLY_ZONES = [
    {"center": [39.900565600003375, 41.24740335727418], "radius": 20.345154794509376},
]

class HSS:
    """Yasaklı bölgelerden kaçınan gidiş-dönüş rotası üretir.

    Args:
        json_file: `plan_parser` ile üretilmiş alan tanımı. None ise modül
            içindeki varsayılan koordinatlar kullanılır.
        start: (longitude, latitude) kalkış noktası. None ise JSON'daki ilk
            polygon noktası, o da yoksa DEFAULT_START kullanılır.
        output_dir: üretilen rota dosyalarının yazılacağı dizin.
        buffer_size: yasaklı bölge yarıçapına eklenen emniyet payı (derece).
    """

    def __init__(self, json_file=None, start=None, output_dir="output",
                 buffer_size=0.0001, edge_buffer_size=0.0):
        self.json_file = json_file
        self.output_dir = output_dir
        os.makedirs(self.output_dir, exist_ok=True)

        # JSON dosyasından ya da varsayılanlardan uçuş alanını yükle
        self.latitudes, self.longitudes = self.load_coordinates()
        self.waypoints = list(zip(self.longitudes, self.latitudes))
        self.route_polygon = Polygon(self.waypoints)

        # Kalkış noktası: parametre > alanın ilk köşesi > varsayılan
        if start is not None:
            self.start = start
        elif self.waypoints:
            self.start = self.waypoints[0]
        else:
            self.start = DEFAULT_START
        print(f"Kalkış noktası: {self.start}")

        self.buffer_size = buffer_size
        self.edge_buffer_size = edge_buffer_size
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
        self.goal = None

        # NEW: PRM noktalarını görselleştirmek için sakla
        self.prm_points_outbound = []
        self.prm_points_return = None

        # Waypoint sayısı ayarları
        self.outbound_waypoint_count = 25  # Gidiş için waypoint sayısı (50'den 25'e düşürüldü)
        self.return_waypoint_count = 25   # Dönüş için waypoint sayısı (50'den 25'e düşürüldü)

    def _read_json(self):
        """Alan tanımı JSON'unu okur; dosya yoksa veya boşsa hata verir."""
        if not os.path.exists(self.json_file):
            raise FileNotFoundError(f"Alan tanımı bulunamadı: {self.json_file}")
        if os.stat(self.json_file).st_size == 0:
            raise ValueError(f"Alan tanımı boş: {self.json_file}")
        with open(self.json_file, "r", encoding="utf-8") as f:
            return json.load(f)

    def load_coordinates(self):
        """Uçuş alanı polygonunu döndürür: (latitudes, longitudes).

        json_file verilmişse oradan, verilmemişse modül varsayılanlarından.
        """
        if self.json_file is None:
            return list(DEFAULT_LATITUDES), list(DEFAULT_LONGITUDES)

        data = self._read_json()
        latitudes = data.get("latitudes", [])
        longitudes = data.get("longitudes", [])
        if not latitudes or not longitudes:
            raise ValueError("JSON içinde 'latitudes' / 'longitudes' bulunamadı")
        if len(latitudes) != len(longitudes):
            raise ValueError("'latitudes' ve 'longitudes' uzunlukları eşit olmalı")
        return latitudes, longitudes

    def load_hss_coordinates(self):
        """Yasaklı bölgeleri (longitude, latitude) merkez ve derece yarıçapla döndürür."""
        if self.json_file is None:
            hss_points = [
                {"center": (z["center"][1], z["center"][0]), "radius": z["radius"]}
                for z in DEFAULT_NO_FLY_ZONES
            ]
        else:
            data = self._read_json()
            hss_points = [
                {"center": (z["hssBoylam"], z["hssEnlem"]), "radius": z["hssYaricap"]}
                for z in data.get("hss_koordinat_bilgileri", [])
            ]

        # Metre cinsinden yarıçapı dereceye çevir
        return [
            {"center": z["center"], "radius": z["radius"] / METERS_PER_DEGREE}
            for z in hss_points
        ]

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
        if directory and not os.path.exists(directory):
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
        

    def save_route_to_plan(self, route, filename, altitude=100.0):
        """
        QGroundControl .plan formatında rota kaydeder.
        HSS alanları ve harita sınırları dahil edilir.
        """
        directory = os.path.dirname(filename)
        if directory and not os.path.exists(directory):
            os.makedirs(directory)

        # Harita sınırlarını polygon formatına çevir
        polygon_coords = []
        for lat, lon in zip(self.latitudes, self.longitudes):
            polygon_coords.append([lat, lon])

        # HSS alanlarını circle formatına çevir
        circles_data = []
        for ob in self.original_obstacles:
            center_lon, center_lat = ob["center"]
            radius_meters = ob["radius"] * 111325  # derece -> metre
            circles_data.append({
                "circle": {
                    "center": [center_lat, center_lon],
                    "radius": radius_meters
                },
                "inclusion": True,
                "version": 1
            })

        # .plan dosyası için ana yapı
        plan = {
            "fileType": "Plan",
            "geoFence": {
                "circles": circles_data,
                "polygons": [
                    {
                        "inclusion": True,
                        "polygon": polygon_coords,
                        "version": 1
                    }
                ],
                "version": 2
            },
            "groundStation": "QGroundControl",
            "mission": {
                "cruiseSpeed": 15,
                "firmwareType": 12,
                "globalPlanAltitudeMode": 1,
                "hoverSpeed": 5,
                "items": [],
                "plannedHomePosition": [],
                "vehicleType": 1,
                "version": 2
            },
            "rallyPoints": {
                "points": [],
                "version": 2
            },
            "version": 1
        }

        # Home pozisyonu ilk Outbound waypoint'i olarak ayarlanıyor
        for point in route:
            if point["Type"] == "Outbound":
                plan["mission"]["plannedHomePosition"] = [
                    point["Latitude"],
                    point["Longitude"],
                    0
                ]
                break
        if not plan["mission"]["plannedHomePosition"]:
            # Fallback: ilk nokta
            plan["mission"]["plannedHomePosition"] = [
                route[0]["Latitude"],
                route[0]["Longitude"],
                0
            ]

        items = []
        doJumpId = 1

        # TAKEOFF komutu (ilk Outbound noktasında)
        for point in route:
            if point["Type"] == "Outbound":
                items.append({
                    "AMSLAltAboveTerrain": None,
                    "Altitude": altitude,
                    "AltitudeMode": 1,
                    "autoContinue": True,
                    "command": 22,
                    "doJumpId": doJumpId,
                    "frame": 3,
                    "params": [
                        15, 0, 0, 0,
                        point["Latitude"],
                        point["Longitude"],
                        altitude
                    ],
                    "type": "SimpleItem"
                })
                doJumpId += 1
                break

        # Outbound ve Return waypoint'leri
        for point in route:
            if point["Type"] not in ("Outbound", "Return"):
                continue
            items.append({
                "AMSLAltAboveTerrain": None,
                "Altitude": altitude,
                "AltitudeMode": 1,
                "autoContinue": True,
                "command": 16,
                "doJumpId": doJumpId,
                "frame": 3,
                "params": [
                    0, 0, 0, None,
                    point["Latitude"],
                    point["Longitude"],
                    altitude
                ],
                "type": "SimpleItem"
            })
            doJumpId += 1

        # Jump tipli waypoint'i RTL (Return to Launch) olarak ekle
        for point in route:
            if point["Type"] == "Jump":
                items.append({
                    "autoContinue": True,
                    "command": 177,  # MAV_CMD_DO_LAND_START or RTL
                    "doJumpId": doJumpId,
                    "frame": 2,
                    "params": [
                        1, 10, 0, 0, 0, 0, 0
                    ],
                    "type": "SimpleItem"
                })
                doJumpId += 1
                break

        plan["mission"]["items"] = items

        with open(filename, "w") as f:
            json.dump(plan, f, indent=2)

        print(f"✅ QGroundControl .plan dosyası oluşturuldu: {filename}")
        print(f"   • Toplam waypoint: {len(items)} (Takeoff + Route + Jump/RTL)")

    def plan_route(self, max_attempts=20):
        """Rota planlar; başarısız denemeleri yeniden dener ve dosyaya yazar.

        PRM rastgele örneklemeye dayandığı için tek bir deneme başarısız
        olabilir. Böyle durumlarda örnekleme yenilenerek en fazla
        `max_attempts` kez denenir.

        Raises:
            RuntimeError: verilen deneme sayısında rota bulunamazsa.
        """
        # Yasaklı bölgeler denemeler arasında büyümesin diye ilk hâli saklanır
        # (deneme sırasında gidiş rotası da engel olarak eklenir).
        base_obstacles = list(self.obstacles)

        for attempt in range(1, max_attempts + 1):
            self.obstacles = list(base_obstacles)
            if self._plan_route_once():
                break
            print(f"Rota bulunamadı, yeniden deneniyor ({attempt}/{max_attempts})...")
        else:
            raise RuntimeError(
                f"{max_attempts} denemede rota bulunamadı. Yasaklı bölgeler "
                f"alanı tamamen kapatıyor olabilir; buffer_size değerini "
                f"düşürmeyi deneyin.")

        self._export_route()

    def _plan_route_once(self):
        """Tek bir planlama denemesi yapar. Başarılıysa True döner."""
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
                print("Dönüş rotası bulunamadı.")
                return False
        else:
            print("Gidiş rotası bulunamadı.")
            return False

        return True

    def _export_route(self):
        """Planlanan rotayı waypoint'lere indirger ve üç formatta yazar."""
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
        
        # Üç formatta birden dışa aktar
        json_path = os.path.join(self.output_dir, "smooth_route.json")
        waypoint_path = os.path.join(self.output_dir, "mission.waypoints")
        plan_path = os.path.join(self.output_dir, "mission.plan")

        self.save_route_to_json(route_points, json_path)
        self.save_route_to_waypoint(route_points, waypoint_path)  # QGC WPL 110
        self.save_route_to_plan(route_points, plan_path)          # QGroundControl .plan
        
        print(f" Route Planning Tamamlandı:")
        print(f"   • Outbound Waypoints: {self.outbound_waypoint_count}")
        print(f"   • Return Waypoints: {self.return_waypoint_count}") 
        print(f"   • Landing: 1")
        print(f"   • JSON'a kaydedilen: {len(route_points)} waypoint")
        print(f"   • QGC WPL 110'a kaydedilen: {len(route_points) + 2} waypoint (Home + Takeoff + Route)")
        print(f"   • QGC .plan'a kaydedilen: {len(route_points)} waypoint (Takeoff + Route)")
        print(f"   📁 Dosyalar:")
        print(f"      - {json_path}")
        print(f"      - {waypoint_path}")
        print(f"      - {plan_path}")

    def save_route_to_waypoint(self, route, filename, altitude=100.0):
        directory = os.path.dirname(filename)
        if directory and not os.path.exists(directory):
            os.makedirs(directory)

        with open(filename, 'w') as f:
            # QGC header
            f.write("QGC WPL 110\n")

            # =========================
            # 0 - HOME (ilk waypoint)
            # =========================
            home_lat = route[0]["Latitude"]
            home_lon = route[0]["Longitude"]

            f.write(
                f"0\t1\t0\t16\t0\t0\t0\t0\t"
                f"{home_lat:.8f}\t{home_lon:.8f}\t491.000000\t1\n"
            )

            # =========================
            # 1 - TAKEOFF
            # =========================
            f.write(
                f"1\t0\t3\t22\t15.00000000\t0.00000000\t0.00000000\t0.00000000\t"
                f"{home_lat:.8f}\t{home_lon:.8f}\t{altitude:.6f}\t1\n"
            )

            # =========================
            # ROUTE WAYPOINTS
            # =========================
            wp_index = 2
            for point in route:
                # Jump veya başka özel tipleri atla
                if point["Type"] == "Jump":
                    continue

                f.write(
                    f"{wp_index}\t0\t3\t16\t"
                    f"0.00000000\t0.00000000\t0.00000000\t0.00000000\t"
                    f"{point['Latitude']:.8f}\t{point['Longitude']:.8f}\t"
                    f"{altitude:.6f}\t1\n"
                )
                wp_index += 1

        print(f"✅ ArduPlane QGC WPL 110 dosyası oluşturuldu: {filename}")
        print(f"   • Toplam waypoint: {wp_index} (Home + Takeoff + Route)")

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
