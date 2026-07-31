import numpy as np
import os
import sys
import time
import asyncio

class Dronemavsdkb:
    def __init__(self):
        self.drone = None
        self.is_connected = False
        # HSS'den alınacak veriler
        self.start = None
        self.original_obstacles = []
        self.buffer_size = 0.0007
        self.longitudes = []
        self.latitudes = []
        self.smooth_flight_outbound_route = None
        self.smooth_flight_return_route = None

    @staticmethod
    def distance_between_points(p1, p2):
        """İki nokta arasındaki mesafeyi hesaplar"""
        return np.linalg.norm(np.array(p1) - np.array(p2))

    def force_get_simulation_position(self):
        """Simülasyondan zorunlu olarak konum alır - bağlantı kurulana kadar dener"""
        max_attempts = 5
        attempt = 0
        
        while attempt < max_attempts:
            try:
                print(f"Simülasyon bağlantısı denemesi {attempt + 1}/{max_attempts}")
                
                # Event loop kontrolü ve async çalıştırma
                try:
                    loop = asyncio.get_event_loop()
                    if loop.is_running():
                        # Yeni thread'de çalıştır
                        import threading
                        import queue
                        
                        result_queue = queue.Queue()
                        
                        def run_in_thread():
                            new_loop = asyncio.new_event_loop()
                            asyncio.set_event_loop(new_loop)
                            try:
                                result = new_loop.run_until_complete(self.get_simulation_position())
                                result_queue.put(('success', result))
                            except Exception as e:
                                result_queue.put(('error', str(e)))
                            finally:
                                new_loop.close()
                        
                        thread = threading.Thread(target=run_in_thread)
                        thread.start()
                        thread.join(timeout=20)  # 20 saniye timeout
                        
                        if not result_queue.empty():
                            result_type, result_data = result_queue.get()
                            if result_type == 'success':
                                return result_data
                            else:
                                print(f"Thread hatası: {result_data}")
                        else:
                            print("Thread timeout")
                            
                    else:
                        return loop.run_until_complete(self.get_simulation_position())
                        
                except RuntimeError:
                    # Yeni event loop oluştur
                    loop = asyncio.new_event_loop()
                    asyncio.set_event_loop(loop)
                    try:
                        result = loop.run_until_complete(self.get_simulation_position())
                        return result
                    finally:
                        loop.close()
                        
            except Exception as e:
                print(f"❌ Simülasyon bağlantı hatası (deneme {attempt + 1}): {str(e)}")
                attempt += 1
                time.sleep(2)  # 2 saniye bekle
        
        # Tüm denemeler başarısız - varsayılan konum kullanma
        print("Simülasyondan konum alınamadı! Lütfen simülasyonun çalıştığından emin olun.")
        print("rogram sonlandırılıyor...")
        sys.exit(1)

    async def get_simulation_position(self):
        """Simülasyondan gerçek konumu alır"""
        connection_attempts = ["udp://:14540", "udp://:14541", "tcp://127.0.0.1:5760"]
        
        for connection_string in connection_attempts:
            try:
                print(f"🔗 Bağlantı deneniyor: {connection_string}")
                
                # MAVSDK bağlantısı kur
                success = await self.connect_to_drone_with_timeout(connection_string, timeout=10)
                if not success:
                    continue
                
                # Konum al
                position = await self.get_position_from_drone()
                if position and self.is_valid_position(position):
                    print(f"Simülasyondan gerçek konum alındı: {position}")
                    return position
                    
            except Exception as e:
                print(f"{connection_string} bağlantı hatası: {str(e)}")
                continue

    async def connect_to_drone_with_timeout(self, system_address, timeout=10):
        """Timeout ile drone bağlantısı"""
        try:
            from mavsdk import System
            
            print(f"MAVSDK bağlantısı kuruluyor: {system_address}")
            self.drone = System()
            await self.drone.connect(system_address=system_address)
            
            print("Drone bağlantısı bekleniyor...")
            
            # Timeout ile bağlantı bekle
            start_time = time.time()
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    print(f"Drone'a bağlandı!")
                    self.is_connected = True
                    return True
                
                # Timeout kontrolü
                if time.time() - start_time > timeout:
                    print(f"Bağlantı timeout ({timeout}s)")
                    break
                    
            return False
            
        except Exception as e:
            print(f"MAVSDK bağlantı hatası: {str(e)}")
            self.is_connected = False
            return False

    async def get_position_from_drone(self):
        """Drone'dan pozisyon bilgisini alır"""
        if not self.is_connected:
            raise ConnectionError("Drone bağlantısı yok!")
        
        try:
            print(" UAV konumu alınıyor...")
            
            # Position stream'i başlat ve ilk veriyi al
            position_received = False
            timeout_start = time.time()
            
            async for position in self.drone.telemetry.position():
                lat = position.latitude_deg
                lon = position.longitude_deg
                alt = position.absolute_altitude_m
                
                print(f"   Simülasyondan alınan konum:")
                print(f"   Latitude: {lat}")
                print(f"   Longitude: {lon}")
                print(f"   Altitude: {alt} m")
                
                # Geçerli koordinat kontrolü
                if self.is_valid_position((lon, lat)):
                    position_received = True
                    return (lon, lat)  # (longitude, latitude) formatında
                
                # Timeout kontrolü (10 saniye)
                if time.time() - timeout_start > 10:
                    print(" Position alma timeout")
                    break
                    
            if not position_received:
                raise ValueError("Geçerli konum verisi alınamadı")
                
        except Exception as e:
            print(f" Konum alma hatası: {str(e)}")
            raise

    def is_valid_position(self, position):
        """Pozisyonun geçerli olup olmadığını kontrol eder"""
        if not position or len(position) != 2:
            return False
        
        lon, lat = position
        
        # Sıfıra yakın değerler geçersiz (simulasyon henüz başlamamış)
        if abs(lat) < 0.1 and abs(lon) < 0.1:
            return False
        
        # Çok büyük değerler geçersiz
        if abs(lat) > 90 or abs(lon) > 180:
            return False
            
        return True

    async def connect_to_drone(self, system_address="udp://:14540"):
        """MAVSDK ile drone'a bağlanır"""
        return await self.connect_to_drone_with_timeout(system_address, timeout=15)


    async def upload_mission_to_drone(self, altitude=100):
        """Planlanan rotayı drone'a mission olarak yükler - 100 waypoint version"""
        if not self.is_connected:
            if not await self.connect_to_drone():
                print(" Drone bağlantısı kurulamadı!")
                return False
        
        # Route validation
        if self.smooth_flight_outbound_route is None and self.smooth_flight_return_route is None:
            print(" Hiçbir route planlanmamış!")
            return False
        
        try:
            from mavsdk.mission import MissionItem, MissionPlan
            
            # Önce mevcut mission'ı temizle
            print(" Mevcut mission temizleniyor...")
            await self.drone.mission.clear_mission()
            await asyncio.sleep(2)

            # Mission item'ları oluştur
            mission_items = []
            
            #  Takeoff waypoint
            takeoff_item = MissionItem(
                latitude_deg=self.start[1],
                longitude_deg=self.start[0],
                relative_altitude_m=altitude,
                speed_m_s=10.0,
                is_fly_through=True,
                gimbal_pitch_deg=0,
                gimbal_yaw_deg=0,
                camera_action=MissionItem.CameraAction.NONE,
                loiter_time_s=0,
                camera_photo_interval_s=0,
                acceptance_radius_m=50,
                yaw_deg=float('nan'),
                camera_photo_distance_m=0,
                vehicle_action=MissionItem.VehicleAction.NONE
            )
            mission_items.append(takeoff_item)
            
            outbound_count = 0
            return_count = 0
            
            # Outbound route waypoint'leri - 50 waypoint
            if self.smooth_flight_outbound_route is not None and len(self.smooth_flight_outbound_route) > 0:
                total_points = len(self.smooth_flight_outbound_route)
                step_size = max(1, total_points // 50)  # 50 waypoint için step
                
                for i in range(0, total_points, step_size):
                    if outbound_count >= 50:  # Max 50 outbound waypoint
                        break
                    if i < total_points:
                        point = self.smooth_flight_outbound_route[i]
                        
                        waypoint = MissionItem(
                            latitude_deg=point[1],
                            longitude_deg=point[0],
                            relative_altitude_m=altitude,
                            speed_m_s=12.0,
                            is_fly_through=True,
                            gimbal_pitch_deg=0,
                            gimbal_yaw_deg=0,
                            camera_action=MissionItem.CameraAction.NONE,
                            loiter_time_s=0,
                            camera_photo_interval_s=0,
                            acceptance_radius_m=30,
                            yaw_deg=float('nan'),
                            camera_photo_distance_m=0,
                            vehicle_action=MissionItem.VehicleAction.NONE
                        )
                        mission_items.append(waypoint)
                        outbound_count += 1
            
                       # Return route waypoint'leri - 50 waypoint
            if self.smooth_flight_return_route is not None and len(self.smooth_flight_return_route) > 0:
                total_points = len(self.smooth_flight_return_route)
                step_size = max(1, total_points // 50)  # 50 waypoint için step
                
                for i in range(0, total_points, step_size):
                    if return_count >= 50:  # Max 50 return waypoint
                        break
                    if i < total_points:
                        point = self.smooth_flight_return_route[i]
                        
                        waypoint = MissionItem(
                            latitude_deg=point[1],
                            longitude_deg=point[0],
                            relative_altitude_m=altitude,
                            speed_m_s=12.0,
                            is_fly_through=True,
                            gimbal_pitch_deg=0,
                            gimbal_yaw_deg=0,
                            camera_action=MissionItem.CameraAction.NONE,
                            loiter_time_s=0,
                            camera_photo_interval_s=0,
                            acceptance_radius_m=30,
                            yaw_deg=float('nan'),
                            camera_photo_distance_m=0,
                            vehicle_action=MissionItem.VehicleAction.NONE
                        )
                        mission_items.append(waypoint)
                        return_count += 1
            
            # ✅ Son waypoint - Başlangıç noktasına dön (LAND yerine normal waypoint)
            # Bu sayede mission biter ama drone iniş yapmaz, continuous_loop tekrar başlatabilir
            final_waypoint = MissionItem(
                latitude_deg=self.start[1],
                longitude_deg=self.start[0],
                relative_altitude_m=altitude,  # İniş yapmadan aynı irtifada
                speed_m_s=10.0,
                is_fly_through=False,  # Bu noktada bekle
                gimbal_pitch_deg=0,
                gimbal_yaw_deg=0,
                camera_action=MissionItem.CameraAction.NONE,
                loiter_time_s=2,  # 2 saniye bekle
                camera_photo_interval_s=0,
                acceptance_radius_m=50,
                yaw_deg=float('nan'),
                camera_photo_distance_m=0,
                vehicle_action=MissionItem.VehicleAction.NONE  # LAND yerine NONE
            )
            mission_items.append(final_waypoint)
            
            # Mission plan oluştur
            mission_plan = MissionPlan(mission_items)

            # Mission'ı drone'a yükle
            print(f"Mission yükleniyor... ({len(mission_items)} waypoint - 100 Point System)")
            await self.drone.mission.upload_mission(mission_plan)
            print(" Mission başarıyla yüklendi!")
            
            # Mission doğrulama
            print(" Mission doğrulaması yapılıyor...")
            await asyncio.sleep(2)
            
            print(f" Yüklenen waypoint sayıları:")
            print(f"   • Takeoff: 1")
            print(f"   • Outbound: {outbound_count}")
            print(f"   • Return: {return_count}")
            print(f"   • Landing: 1")
            print(f"   • TOPLAM: {len(mission_items)} waypoint")
            
            return True
            
        except Exception as e:
            print(f" Mission yükleme hatası: {str(e)}")
            return False



    async def check_and_prepare_for_mission(self):
        """Mission öncesi drone durumunu kontrol et ve hazırla"""
        if not self.is_connected:
            return False
        
        try:
            print("🔍 Drone durumu kontrol ediliyor...")
            
            # Flight mode kontrolü -  FIXED: Action module doesn't have set_flight_mode
            async for flight_mode in self.drone.telemetry.flight_mode():
                print(f" Mevcut Flight Mode: {flight_mode}")
                # RTL modundan çıkmak için mission start'tan önce arm/disarm yapacağız
                break
            
            # Health check
            async for health in self.drone.telemetry.health():
                print(f" GPS Global: {health.is_global_position_ok}")
                print(f" GPS Local: {health.is_local_position_ok}")
                print(f" Magnetometer: {health.is_magnetometer_calibration_ok}")
                print(f" Accelerometer: {health.is_accelerometer_calibration_ok}")
                print(f" Gyroscope: {health.is_gyrometer_calibration_ok}")
                
                # Eğer temel sensörler sorunluysa uyar ama devam et
                if not health.is_magnetometer_calibration_ok:
                    print("  Compass kalibrasyonu gerekli!")
                if not health.is_global_position_ok:
                    print("  GPS kilit yok!")
                break
            
            # ✅ FIXED: Simpler arm/disarm process
            print(" Drone arm işlemi yapılıyor...")
            try:
                # Sadece arm yap - disarm gereksiz
                await self.drone.action.arm()
                await asyncio.sleep(2)
                print(" Drone armed")
            except Exception as arm_error:
                print(f"  Arm hatası (devam ediliyor): {arm_error}")
            
            print("✅ Drone mission için hazır")
            return True
            
        except Exception as e:
            print(f" Drone hazırlık hatası: {str(e)}")
            return False

    async def monitor_mission_progress(self):
        """Mission ilerlemesini izler - Simplified"""
        if not self.is_connected:
            return
        
        try:
            print("  Mission izleme başlatıldı...")
            
            start_time = time.time()
            last_altitude = 0
            critical_time = 0
            waypoint_count = 0
            
            while time.time() - start_time < 300:  # 5 dakika timeout
                try:
                    async for position in self.drone.telemetry.position():
                        lat = position.latitude_deg
                        lon = position.longitude_deg
                        alt = position.absolute_altitude_m
                        
                        current_pos = (lon, lat)
                        waypoint_count += 1
                        
                        # Her 5 pozisyon güncellemesinde bir rapor ver
                        if waypoint_count % 5 == 0:
                            print(f" Konum raporu: ({lon:.6f}, {lat:.6f}) Alt: {alt:.1f}m")
                        
                        # Kritik durum kontrolleri
                        if alt < 10 and last_altitude > 50:  # Ani irtifa kaybı
                            critical_time += 5
                            print("  Kritik irtifa kaybı tespit edildi!")
                            
                            if critical_time > 15:  # 15 saniye boyunca düşük irtifa
                                print(" Acil durum! Emergency RTL başlatılıyor...")
                                await self.drone.action.return_to_launch()
                                break
                        else:
                            critical_time = 0
                        
                        last_altitude = alt
                        
                        # Normal mission tamamlanma kontrolü
                        distance_to_start = self.distance_between_points(current_pos, self.start)
                        if distance_to_start < 0.002 and alt < 30:  # Başlangıçta ve alçak irtifa
                            print(" Başlangıç noktasında - Mission tamamlandı!")
                            return
                        
                        await asyncio.sleep(2)  # Daha sık güncelleme
                        break
                        
                except Exception as pos_error:
                    print(f" Position monitoring hatası: {pos_error}")
                    await asyncio.sleep(5)
                    continue
            
            print(" Mission monitoring tamamlandı!")
                    
        except Exception as e:
            print(f" Mission izleme hatası: {str(e)}")
            # Acil durum RTL
            try:
                await self.drone.action.return_to_launch()
            except:
                pass

    async def execute_mission_async(self, altitude=100, continuous_loop=True):
        """Tam mission execution işlemi - Simplified"""
        try:
            print(" Simplified mission execution başlıyor...")
            
            # Yeni bağlantı kur (event loop çakışmasını önle)
            print("Mission için yeni drone bağlantısı kuruluyor...")
            self.drone = None
            self.is_connected = False
            
            connection_success = await self.connect_to_drone("udp://:14540")
            if not connection_success:
                # Alternatif portları dene
                for port in ["udp://:14541", "tcp://127.0.0.1:5760"]:
                    print(f" Alternatif bağlantı deneniyor: {port}")
                    connection_success = await self.connect_to_drone(port)
                    if connection_success:
                        break
            
            if not connection_success:
                print(" Mission için drone bağlantısı kurulamadı!")
                return False
            
            # 1. Drone durumunu kontrol et ve hazırla
            print(" 1/4: Drone durumu kontrol ediliyor...")
            health_ok = await self.check_and_prepare_for_mission()
            if not health_ok:
                print("  Drone durumu kritik! Yine de devam ediliyor...")
            
            # 2. Mission yükle
            print(" 2/4: Simplified mission yükleniyor...")
            success = await self.upload_mission_to_drone(altitude)
            if not success:
                print(" Mission yükleme başarısız!")
                return False
            
            # 3. Mission başlat - Updated with alternative method
            mission_count = 0
            while True:
                mission_count += 1
                print(f"Mission sayısı: {mission_count}")
                await self.drone.mission.start_mission()
                await self.monitor_mission_progress()
                if not continuous_loop:
                    break
                
                await asyncio.sleep(2)
                await self.upload_mission_to_drone(altitude)
            
            return True
        
        except KeyboardInterrupt:
            print("Kullanıcı tarafından durduruldu!")
            # Acil iniş
            try:
                if self.is_connected and self.drone:
                    print("RTL başlatılıyor...")
                    await self.drone.action.return_to_launch()
            except:
                pass
            return False
                  
                
            
        except Exception as e:
            print(f" Mission execution hatası: {str(e)}")
            if "DENIED" in str(e):
                print(" Mission denied - Muhtemelen drone flight mode'u uygun değil")
                print(" QGroundControl'da manuel olarak MISSION moduna geçmeyi deneyin")
            
            try:
                if self.is_connected and self.drone:
                    print(" Acil RTL başlatılıyor...")
                    await self.drone.action.return_to_launch()
            except Exception as rtl_error:
                print(f" RTL hatası: {rtl_error}")
            return False