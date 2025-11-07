import json
from datetime import datetime

def convert_json(plan_file, output_file):
    with open (plan_file, 'r') as file:
        plan_data = json.load(file)
        
    now=datetime.now()
    
    converted_data = {
        "sunucusaati": {
            "gun": now.day,
            "saat": now.hour,
            "dakika": now.minute,
            "saniye": now.second,
            "milisaniye": int(now.microsecond / 1000)
        },
        "latitudes": [],
        "longitudes": [],
        "hss_koordinat_bilgileri": []
    }
    
    if "geoFence" in plan_data and "polygons" in plan_data["geoFence"]:
        polygons = plan_data["geoFence"]["polygons"]
        
        if polygons and len(polygons) > 0:
            
            polygon_points = polygons[0]["polygon"]
            
            for point in polygon_points:
                lat, lon = point[0], point[1]
                converted_data["latitudes"].append(lat)
                converted_data["longitudes"].append(lon)

        else:
            print("Polygon yok")
            
        if "geoFence" in plan_data and "circles" in plan_data["geoFence"]:
            circles = plan_data["geoFence"]["circles"]

            for i, circle_data in enumerate(circles):
                circle = circle_data["circle"]  
                center = circle["center"]
                radius = circle["radius"]
                
                hss_entry = {
                    "id": i,
                    "hssEnlem": center[0],
                    "hssBoylam": center[1],
                    "hssYaricap": radius
                }
                
                converted_data["hss_koordinat_bilgileri"].append(hss_entry)
        else:
            print("Circle yok")
            
        with open(output_file, 'w', encoding='utf-8') as file:
            json.dump(converted_data, file, ensure_ascii=False, indent=4)
            
        return converted_data
    
if __name__ == "__main__": 
    plan_file = "/home/ugo/Documents/Python/NoFlyZone-UAV-Routing-main/qgorundplan.plan"
    output_file = "/home/ugo/Documents/Python/NoFlyZone-UAV-Routing-main/updated_deneme.json"
    
    try:
        converted_data = convert_json(plan_file, output_file)
    except Exception as e:
        print(f"Hata: {e}")
        