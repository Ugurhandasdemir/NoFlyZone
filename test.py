import json

def convert_plan_to_waypoints(plan_file, output_file, home_lat=39.9044773, home_lon=41.2376003, home_alt=1857.88):
    """
    QGroundControl .plan dosyasındaki geofence circles ve polygons'ı 
    ArduPlane .waypoints formatına dönüştürür
    """
    
    # Plan dosyasını oku
    with open(plan_file, 'r') as f:
        plan = json.load(f)
    
    waypoints = []
    index = 0
    
    # Home position (index 0)
    waypoints.append(f"{index}\t1\t0\t16\t0\t0\t0\t0\t{home_lat}\t{home_lon}\t{home_alt:.6f}\t1")
    index += 1
    
    # Geofence polygons ekle
    # 5001 = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
    # Param1 = vertex count (toplam köşe sayısı)
    polygons = plan.get('geoFence', {}).get('polygons', [])
    
    for polygon_data in polygons:
        polygon = polygon_data['polygon']
        vertex_count = len(polygon)
        
        for vertex in polygon:
            lat = vertex[0]
            lon = vertex[1]
            # 5001 komutu - Param1'de toplam vertex sayısı belirtilir
            waypoints.append(f"{index}\t0\t3\t5001\t{vertex_count:.8f}\t0.00000000\t0.00000000\t0.00000000\t{lat:.8f}\t{lon:.8f}\t0.000000\t1")
            index += 1
    
    # Geofence circles ekle
    # 5004 = MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
    # Param1 = radius
    circles = plan.get('geoFence', {}).get('circles', [])
    
    for circle_data in circles:
        circle = circle_data['circle']
        lat = circle['center'][0]
        lon = circle['center'][1]
        radius = circle['radius']
        
        waypoints.append(f"{index}\t0\t3\t5004\t{radius:.8f}\t0.00000000\t0.00000000\t0.00000000\t{lat:.8f}\t{lon:.8f}\t0.000000\t1")
        index += 1
    
    # Waypoints dosyasını yaz
    with open(output_file, 'w') as f:
        f.write("QGC WPL 110\n")
        f.write("\n".join(waypoints))
    
    print(f"Dönüştürüldü:")
    print(f"  - {len(polygons)} polygon ({sum(len(p['polygon']) for p in polygons)} vertex)")
    print(f"  - {len(circles)} circle")
    print(f"  -> {output_file}")

if __name__ == "__main__":
    convert_plan_to_waypoints(
        "30_kasim.plan",
        "30_kasim.waypoints"
    )