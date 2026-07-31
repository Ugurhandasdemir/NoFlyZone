#!/usr/bin/env python3
"""Rotayı planla ve PX4/MAVSDK üzerinden araca görev olarak yükle.

Çalışan bir PX4 SITL örneği (veya gerçek araç) gerektirir.

Örnek:
    python scripts/run_mission.py --field examples/field_px4_sitl.json
"""

import argparse
import asyncio
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from noflyzone.mission import Dronemavsdkb
from noflyzone.planner import HSS


async def run(field, altitude, out, connect_timeout, continuous):
    # 1) Araca bağlan ve mevcut konumu kalkış noktası olarak al
    drone = Dronemavsdkb()
    start = drone.force_get_simulation_position()
    if start is None:
        raise SystemExit("Araçtan konum alınamadı. PX4 SITL çalışıyor mu?")

    # 2) O konumdan başlayan rotayı planla
    hss = HSS(json_file=field, start=start, output_dir=out)
    hss.plan_route()

    # 3) Planlanan rotayı görev yükleyiciye aktar
    drone.start = hss.start
    drone.original_obstacles = hss.original_obstacles
    drone.buffer_size = hss.buffer_size
    drone.latitudes = hss.latitudes
    drone.longitudes = hss.longitudes
    drone.smooth_flight_outbound_route = hss.smooth_flight_outbound_route
    drone.smooth_flight_return_route = hss.smooth_flight_return_route

    # 4) Görevi yükle ve çalıştır
    ok = await drone.execute_mission_async(altitude=altitude,
                                           continuous_loop=continuous)
    if not ok:
        raise SystemExit("Görev yüklenemedi. QGroundControl üzerinden kontrol edin.")
    print("Görev tamamlandı.")


def main():
    parser = argparse.ArgumentParser(description="Planla ve PX4'e görev yükle")
    parser.add_argument("--field", default=None, help="Alan tanımı JSON'u")
    parser.add_argument("--out", default="output", help="Çıktı dizini")
    parser.add_argument("--altitude", type=float, default=100.0,
                        help="Göreli uçuş irtifası (metre)")
    parser.add_argument("--timeout", type=int, default=10,
                        help="Bağlantı zaman aşımı (saniye)")
    parser.add_argument("--once", action="store_true",
                        help="Görevi tekrarlamadan bir kez çalıştır")
    args = parser.parse_args()

    asyncio.run(run(args.field, args.altitude, args.out,
                    args.timeout, not args.once))


if __name__ == "__main__":
    main()
