import argparse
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
    
def main():
    parser = argparse.ArgumentParser(
        description="QGroundControl .plan dosyasını planlayıcının okuduğu JSON'a çevirir")
    parser.add_argument("plan_file", help="Girdi .plan dosyası")
    parser.add_argument("output_file", help="Çıktı .json dosyası")
    args = parser.parse_args()

    try:
        convert_json(args.plan_file, args.output_file)
        print(f"Yazıldı: {args.output_file}")
    except Exception as e:
        raise SystemExit(f"Hata: {e}")


if __name__ == "__main__":
    main()
        