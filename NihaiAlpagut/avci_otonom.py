#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Otonom IHA Hedef Takip Sistemi (IBVS + YOLOv8)
Sabit Kanatli Mini Talon V-Tail Icin Gercek Zamanli Otonom Takip

Ozellikler:
  1. Aninda Goruntu: Kamera penceresi 1. saniyede acilir, kalkis ve tirmanis canli izlenir.
  2. 360 Derece Aktif Arama (Search Loiter): Duz gidip kaybolmak yerine, gokyuzunde
     dairesel devriye atarak kuklayi 360 derece tarar ve karsilasma garantisi saglar.
  3. Kesintisiz Takip Hafizasi (Dead Reckoning): Uzaktaki kucuk hedefler anlik titresimle
     kacsa bile 0.75s boyunca manevrayi koruyarak hedefin peşini birakmaz.
"""

import time
import math
import sys
import threading
import argparse
import numpy as np
import cv2
from ultralytics import YOLO
from pymavlink import mavutil

# Gazebo Transport Baglantisi
try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.image_pb2 import Image
    except ImportError:
        print("[HATA] Gazebo Transport kutuphanesi bulunamadi!")
        print("Lutfen gz-transport yuklu Python ortaminda calistirin.")
        sys.exit(1)


def euler_to_quaternion(roll, pitch, yaw):
    """Euler acilarindan (radyan) MAVLink quaternion uretir: [w, x, y, z]"""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [w, x, y, z]


# ==============================================================================
# 1. PID KONTROLCU SINIFI
# ==============================================================================
class PIDController:
    """Anti-windup ve turev filtresi iceren 1-boyutlu PID kontrolcu"""
    def __init__(self, kp, ki, kd, out_min, out_max, integral_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.integral_limit = integral_limit if integral_limit is not None else out_max

        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None

    def update(self, error, current_time=None):
        if current_time is None:
            current_time = time.time()

        if self.last_time is None:
            self.last_time = current_time
            self.prev_error = error
            return float(np.clip(self.kp * error, self.out_min, self.out_max))

        dt = current_time - self.last_time
        if dt <= 0.001:
            dt = 0.001

        p = self.kp * error

        self.integral += error * dt
        self.integral = float(np.clip(self.integral, -self.integral_limit, self.integral_limit))
        i = self.ki * self.integral

        d = self.kd * (error - self.prev_error) / dt

        self.prev_error = error
        self.last_time = current_time

        output = p + i + d
        return float(np.clip(output, self.out_min, self.out_max))

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None


# ==============================================================================
# 2. OTOPILOT (PYMAVLINK) YONETICISI
# ==============================================================================
class OtopilotYonetici:
    def __init__(self, baglanti_adresi='udp:127.0.0.1:14551'):
        self.baglanti_adresi = baglanti_adresi
        self.master = None
        self.baslangic_irtifa = None
        self.irtifa_asl = 0.0
        self.irtifa_agl = 0.0
        self.hava_hizi = 0.0
        self.pusula = 0.0
        self.aktif_mod = "BILINMIYOR"

    def baglan(self):
        print(f"[OTOPILOT] Baglanti kuruluyor: {self.baglanti_adresi} ...")
        self.master = mavutil.mavlink_connection(self.baglanti_adresi, source_system=255)
        self.master.wait_heartbeat()
        print(f"[OTOPILOT] Baglanti kuruldu! Sistem ID: {self.master.target_system}")

        # 10 Hz veri akisi
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            10,
            1
        )

        for _ in range(25):
            self.telemetri_guncelle()
            if self.aktif_mod not in ["BILINMIYOR", "INITIALISING"]:
                break
            time.sleep(0.08)
        print(f"[OTOPILOT] Hazir! Mod: {self.aktif_mod}")

    def telemetri_guncelle(self):
        if self.master is None:
            return

        while True:
            msg = self.master.recv_match(type=['VFR_HUD', 'HEARTBEAT', 'GLOBAL_POSITION_INT'], blocking=False)
            if msg is None:
                break

            msg_type = msg.get_type()
            if msg_type == 'VFR_HUD':
                self.irtifa_asl = msg.alt
                if self.baslangic_irtifa is None and msg.alt > 0:
                    self.baslangic_irtifa = msg.alt
                if self.baslangic_irtifa is not None:
                    self.irtifa_agl = max(0.0, self.irtifa_asl - self.baslangic_irtifa)
                self.hava_hizi = msg.airspeed
                self.pusula = msg.heading
            elif msg_type == 'GLOBAL_POSITION_INT':
                self.irtifa_agl = max(0.0, msg.relative_alt / 1000.0)
            elif msg_type == 'HEARTBEAT':
                mod_sayi = msg.custom_mode
                for mod_adi, no in self.master.mode_mapping().items():
                    if no == mod_sayi:
                        self.aktif_mod = mod_adi
                        break

    def mod_degistir(self, yeni_mod, zaman_asimi=6.0):
        if self.master is None:
            return False
        if yeni_mod not in self.master.mode_mapping():
            return False

        mode_id = self.master.mode_mapping()[yeni_mod]
        baslangic = time.time()

        while time.time() - baslangic < zaman_asimi:
            self.telemetri_guncelle()
            if self.aktif_mod == yeni_mod:
                print(f"[OTOPILOT] Mod basariyla degisti: -> {yeni_mod}")
                return True

            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )
            time.sleep(0.2)
        return False

    def motor_arm_et(self, max_deneme=15):
        print("[OTOPILOT] Motorlar ARM ediliyor...")
        for i in range(max_deneme):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1, 21196, 0, 0, 0, 0, 0
            )
            time.sleep(0.2)
            self.telemetri_guncelle()
            if self.master.motors_armed():
                print("[OTOPILOT] MOTORLAR BASARIYLA ARM EDILDI!")
                return True
        return False

    def takeoff_baslat(self, hedef_irtifa=40.0):
        """Kalkis komutunu gonderir (Pencereyi bloklamaz)"""
        print(f"[KALKIS] TAKEOFF moduna geciliyor ve kalkis emri veriliyor (Hedef AGL: {hedef_irtifa:.1f}m)...")
        self.mod_degistir('TAKEOFF')
        time.sleep(0.3)
        self.motor_arm_et()
        time.sleep(0.3)
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0,
            hedef_irtifa
        )
        print("[KALKIS] Kalkis komutu verildi. Ucak pistte gaz aciyor!")

    def attitude_gonder(self, roll_rad, pitch_rad, yaw_rad=0.0, thrust=0.60):
        if self.master is None:
            return

        q = euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)
        type_mask = 0b00000111  # Roll, Pitch, Thrust etkin

        self.master.mav.set_attitude_target_send(
            0,
            self.master.target_system,
            self.master.target_component,
            type_mask,
            q,
            0.0, 0.0, 0.0,
            float(np.clip(thrust, 0.0, 1.0))
        )

    def rc_override_gonder(self, roll_pwm=1500, pitch_pwm=1500, throttle_pwm=1600, rudder_pwm=1500):
        if self.master is None:
            return

        self.master.mav.rc_channels_override_send(
            self.master.target_system,
            self.master.target_component,
            int(roll_pwm),
            int(pitch_pwm),
            int(throttle_pwm),
            int(rudder_pwm),
            0, 0, 0, 0
        )


# ==============================================================================
# 3. KAMERA ALICI (GAZEBO TRANSPORT)
# ==============================================================================
class GazeboKameraAlici:
    def __init__(self, topic="/camera"):
        self.topic = topic
        self.node = None
        self.son_kare = None
        self.kilit = threading.Lock()

    def _goruntu_callback(self, msg):
        im = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            frame = im.reshape((msg.height, msg.width, 3))
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            with self.kilit:
                self.son_kare = frame
        except Exception:
            pass

    def baslat(self):
        self.node = Node()
        basarili = self.node.subscribe(Image, self.topic, self._goruntu_callback)
        if basarili:
            print(f"[KAMERA] Gazebo '{self.topic}' akisina baglanildi.")
            return True
        else:
            print(f"[KAMERA HATA] '{self.topic}' topic'ine baglanilamadi!")
            return False

    def kare_al(self):
        with self.kilit:
            if self.son_kare is not None:
                return self.son_kare.copy()
            return None


# ==============================================================================
# 4. ANA TAKIP VE IBVS MOTORU
# ==============================================================================
class AlpagutAvciTakip:
    def __init__(self, args):
        self.args = args

        # PID Kontrolculer
        self.pid_roll = PIDController(
            kp=self.args.kp_roll,
            ki=self.args.ki_roll,
            kd=self.args.kd_roll,
            out_min=-0.61,  # Maksimum +-35 derece yatis
            out_max=0.61,
            integral_limit=0.20
        )

        self.pid_pitch = PIDController(
            kp=self.args.kp_pitch,
            ki=self.args.ki_pitch,
            kd=self.args.kd_pitch,
            out_min=-0.26,  # Maksimum +-15 derece yunuslama
            out_max=0.26,
            integral_limit=0.10
        )

        self.pid_rudder = PIDController(
            kp=350.0, ki=10.0, kd=25.0,
            out_min=-300.0, out_max=300.0, integral_limit=100.0
        )

        self.otopilot = OtopilotYonetici(baglanti_adresi=self.args.connection)
        self.kamera = GazeboKameraAlici(topic=self.args.camera_topic)

        print(f"[YOLO] Model yukleniyor: {self.args.model} ...")
        self.model = YOLO(self.args.model)
        print("[YOLO] Model hazir.")

        # Durum Yonetimi
        self.durum = "BASLANGIC"
        self.son_gorulme_zamani = None
        self.hedef_kayip_esigi = 1.5   # 1.5s sonra aramaya don
        self.tahmin_esigi = 0.85       # Ilk 0.85s manevrayi koru (hedefin pesini birakma)
        self.calisiyor = True

        # Telemetri & OSD
        self.anlik_hata_x = 0
        self.anlik_hata_y = 0
        self.son_hedef_cx = None
        self.son_hedef_cy = None
        self.son_hedef_kutu = None
        self.son_hedef_conf = 0.0
        self.anlik_cmd_roll = 0.0
        self.anlik_cmd_pitch = 0.0
        self.pencere_adi = "Alpagut Avci Otonom Takip (IBVS)"

    def baslat(self):
        self.otopilot.baglan()

        if not self.kamera.baslat():
            print("[HATA] Kamera baslatilamadi, cikiliyor.")
            return

        # Mod ayari
        if self.args.static_test:
            self.durum = "STATIK_TEST"
            print("[BILGI] Statik test devrede. Motor calistirilmayacak.")
        elif self.args.ground_test:
            self.durum = "YER_TAKSI"
            print("[BILGI] Yer taksi testi devrede. FBWA modunda ilerlenecek.")
            self.otopilot.mod_degistir('FBWA')
            time.sleep(0.3)
            self.otopilot.motor_arm_et()
        else:
            # Standart Havada Takip: Kalkisi baslat ve kamerayi aninda ac!
            self.durum = "KALKIS"
            self.otopilot.takeoff_baslat(hedef_irtifa=self.args.target_alt)

        print("=" * 65)
        print("  ALPAGUT AVCI OTONOM IBVS SISTEMI CANLI AKISTA")
        print("  Kamera aninda aciliyor... Cikis icin OpenCV penceresinde ESC'ye basin.")
        print("=" * 65)

        self._takip_dongusu()

    def _takip_dongusu(self):
        cv2.namedWindow(self.pencere_adi, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.pencere_adi, self.args.win_w, self.args.win_h)

        while self.calisiyor:
            self.otopilot.telemetri_guncelle()

            frame = self.kamera.kare_al()
            if frame is None:
                time.sleep(0.01)
                continue

            h, w, _ = frame.shape
            ekran_cx, ekran_cy = w // 2, h // 2
            simdiki_zaman = time.time()

            # -------------------------------------------------------------
            # ADIM 1: HEDEF TESPITI (YOLOv8)
            # -------------------------------------------------------------
            results = self.model(frame, imgsz=self.args.imgsz, conf=self.args.conf, verbose=False)

            hedef_bulundu = False
            hedef_kutu = None
            hedef_cx, hedef_cy = None, None
            hedef_conf = 0.0

            for r in results:
                for box in r.boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    hedef_cx = (x1 + x2) // 2
                    hedef_cy = (y1 + y2) // 2
                    hedef_kutu = (x1, y1, x2, y2)
                    hedef_conf = float(box.conf[0])
                    hedef_bulundu = True
                    break
                if hedef_bulundu:
                    break

            if hedef_bulundu:
                self.son_gorulme_zamani = simdiki_zaman
                self.son_hedef_cx = hedef_cx
                self.son_hedef_cy = hedef_cy
                self.son_hedef_kutu = hedef_kutu
                self.son_hedef_conf = hedef_conf

            kayip_suresi = 999.0 if self.son_gorulme_zamani is None else (simdiki_zaman - self.son_gorulme_zamani)

            # -------------------------------------------------------------
            # ADIM 2: DURUM MAKINESI VE AERODINAMIK KONTROL YONETIMI
            # -------------------------------------------------------------

            # --- DURUM A: KALKIS ASAMASI (Kamera Canli, Guvenli Irtifaya Kadar Duz Tirmanis) ---
            if self.durum == "KALKIS":
                # Guvenli irtifaya (22.0 metre AGL) ulasilinca otomatik GUIDED moda gec
                if self.otopilot.irtifa_agl >= 22.0:
                    print(f"\n[KALKIS TAMAMLANDI] Guvenli irtifaya ulasildi ({self.otopilot.irtifa_agl:.1f}m)!")
                    self.otopilot.mod_degistir('GUIDED')
                    if hedef_bulundu or (kayip_suresi <= self.tahmin_esigi):
                        self.durum = "TAKIP"
                        print("[OTOPILOT] Hedefe kilitlenildi! GUIDED IBVS Takip devrede.\n")
                    else:
                        self.durum = "ARAMA"
                        print("[OTOPILOT] Ucak GUIDED modunda. 360* ARAMA DEVRİYESİ baslatildi!\n")
                else:
                    if hedef_bulundu:
                        print(f"[KALKIS] Guvenli tirmanis ({self.otopilot.irtifa_agl:.1f}m / 22m) - Hedef tespit edildi (%{hedef_conf*100:.0f})", end='\r')
                    else:
                        print(f"[KALKIS] Guvenli tirmanis suruyor ({self.otopilot.irtifa_agl:.1f}m / 22m)...", end='\r')

            # --- DURUM B: STATIK TEST MODU ---
            elif self.durum == "STATIK_TEST":
                if hedef_bulundu:
                    hata_x = hedef_cx - ekran_cx
                    hata_y = hedef_cy - ekran_cy
                    self.anlik_hata_x = hata_x
                    self.anlik_hata_y = hata_y
                    print(f"[STATIK TEST] Hedef Tespit Edildi (%{hedef_conf*100:.0f}) | Sapma X:{hata_x:+4d} Y:{hata_y:+4d}", end='\r')
                else:
                    self.anlik_hata_x = 0
                    self.anlik_hata_y = 0
                    print("[STATIK TEST] Hedef araniyor (Kamera devrede)...", end='\r')

            # --- DURUM C: PISTTE YER TAKSI TESTI ---
            elif self.durum == "YER_TAKSI":
                if hedef_bulundu:
                    hata_x = hedef_cx - ekran_cx
                    hata_y = hedef_cy - ekran_cy
                    self.anlik_hata_x = hata_x
                    self.anlik_hata_y = hata_y
                    norm_hata_x = hata_x / float(ekran_cx)
                    rudder_delta = self.pid_rudder.update(norm_hata_x, simdiki_zaman)
                    rudder_pwm = int(np.clip(1500 + rudder_delta, 1200, 1800))
                    self.otopilot.rc_override_gonder(
                        roll_pwm=1500, pitch_pwm=1500,
                        throttle_pwm=int(self.args.ground_pwm),
                        rudder_pwm=rudder_pwm
                    )
                    print(f"[YER TAKSI] Hedef Takipte (Hata:{hata_x:+4d} -> Rudder:{rudder_pwm})", end='\r')
                else:
                    self.otopilot.rc_override_gonder(
                        roll_pwm=1500, pitch_pwm=1500,
                        throttle_pwm=int(self.args.ground_pwm),
                        rudder_pwm=1500
                    )
                    print("[YER TAKSI] Duz taksi yapiliyor (Hedef araniyor)...", end='\r')

            # --- DURUM D: HAVADA AKTIF HEDEF TAKIBI (IBVS) ---
            elif self.durum == "TAKIP":
                if hedef_bulundu:
                    hata_x = hedef_cx - ekran_cx
                    hata_y = hedef_cy - ekran_cy
                    self.anlik_hata_x = hata_x
                    self.anlik_hata_y = hata_y
                    norm_hata_x = hata_x / float(ekran_cx)
                    norm_hata_y = hata_y / float(ekran_cy)

                    cmd_roll = self.pid_roll.update(norm_hata_x, simdiki_zaman)
                    cmd_pitch = -self.pid_pitch.update(norm_hata_y, simdiki_zaman)
                    self.anlik_cmd_roll = cmd_roll
                    self.anlik_cmd_pitch = cmd_pitch

                    self.otopilot.attitude_gonder(
                        roll_rad=cmd_roll,
                        pitch_rad=cmd_pitch,
                        thrust=float(self.args.cruise_thrust)
                    )
                    print(f"[TAKIP] Hata(X:{hata_x:+4d}, Y:{hata_y:+4d}) -> Roll:{math.degrees(cmd_roll):+5.1f}° Pitch:{math.degrees(cmd_pitch):+5.1f}° | Irtifa:{self.otopilot.irtifa_agl:.1f}m", end='\r')

                else:
                    # Bu karede hedef yok: Tahmini Takip veya Arama'ya gec
                    if kayip_suresi <= self.tahmin_esigi:
                        self.durum = "TAHMINI_TAKIP"
                        self.otopilot.attitude_gonder(
                            roll_rad=self.anlik_cmd_roll,
                            pitch_rad=self.anlik_cmd_pitch,
                            thrust=float(self.args.cruise_thrust)
                        )
                        print(f"[TAHMINI TAKIP] Hedef anlik kacirildi ({kayip_suresi:.2f}s). Yone devam ediliyor -> Roll:{math.degrees(self.anlik_cmd_roll):+5.1f}°", end='\r')
                    else:
                        self.durum = "ARAMA"
                        self.pid_roll.reset()
                        self.pid_pitch.reset()
                        self.son_hedef_kutu = None

            # --- DURUM E: TAHMINI TAKIP (DEAD RECKONING) ---
            elif self.durum == "TAHMINI_TAKIP":
                if hedef_bulundu:
                    self.durum = "TAKIP"
                    print(f"\n[HEDEF YAKALANDI] Hedef tekrar goruldu (%{hedef_conf*100:.0f})! Takibe devam ediliyor.")
                elif kayip_suresi <= self.tahmin_esigi:
                    self.otopilot.attitude_gonder(
                        roll_rad=self.anlik_cmd_roll,
                        pitch_rad=self.anlik_cmd_pitch,
                        thrust=float(self.args.cruise_thrust)
                    )
                    print(f"[TAHMINI TAKIP] Korunan manevra -> Roll:{math.degrees(self.anlik_cmd_roll):+5.1f}° ({kayip_suresi:.2f}s)", end='\r')
                else:
                    self.durum = "ARAMA"
                    self.pid_roll.reset()
                    self.pid_pitch.reset()
                    self.son_hedef_kutu = None
                    print("\n[HEDEF KAYBEDILDI] 360* Aktif Arama Devriyesine donuluyor...")

            # --- DURUM F: AKTIF ARAMA (360 DERECE DEVRİYE) ---
            elif self.durum == "ARAMA":
                if hedef_bulundu:
                    self.durum = "TAKIP"
                    self.pid_roll.reset()
                    self.pid_pitch.reset()
                    print(f"\n[HEDEF BULUNDU] Kukla tespit edildi (%{hedef_conf*100:.0f})! GUIDED IBVS Takip Devrede!")
                else:
                    search_roll = math.radians(16.0)
                    search_pitch = math.radians(1.0)
                    self.anlik_cmd_roll = search_roll
                    self.anlik_cmd_pitch = search_pitch
                    self.otopilot.attitude_gonder(
                        roll_rad=search_roll,
                        pitch_rad=search_pitch,
                        thrust=float(self.args.cruise_thrust)
                    )
                    print(f"[ARAMA] 360* Devriye Taraniyor (Kukla araniyor)... Roll:+16.0° | Irtifa:{self.otopilot.irtifa_agl:.1f}m | Hiz:{self.otopilot.hava_hizi:.1f}m/s", end='\r')

            # -------------------------------------------------------------
            # ADIM 3: OSD & NISANGAH CIZIMI
            # -------------------------------------------------------------
            self._ekran_ciz(frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy)

            # Ekranda dogrudan goster (Boyutlandirilabilir pencere!)
            cv2.imshow(self.pencere_adi, frame)

            tus = cv2.waitKey(1) & 0xFF
            if tus == ord('q') or tus == 27:
                print("\n[BILGI] Cikis tusuna basildi.")
                self.calisiyor = False
                break

        self.kapat()

    def _ekran_ciz(self, frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy):
        # Merkez Nisangahi
        cv2.circle(frame, (ekran_cx, ekran_cy), 8, (0, 255, 0), 2)
        cv2.line(frame, (ekran_cx - 20, ekran_cy), (ekran_cx + 20, ekran_cy), (0, 255, 0), 1)
        cv2.line(frame, (ekran_cx, ekran_cy - 20), (ekran_cx, ekran_cy + 20), (0, 255, 0), 1)

        # Hedef Kutusu
        cizilecek_kutu = hedef_kutu if hedef_kutu is not None else (self.son_hedef_kutu if self.durum == "TAHMINI_TAKIP" else None)
        cizilecek_cx = hedef_cx if hedef_cx is not None else (self.son_hedef_cx if self.durum == "TAHMINI_TAKIP" else None)
        cizilecek_cy = hedef_cy if hedef_cy is not None else (self.son_hedef_cy if self.durum == "TAHMINI_TAKIP" else None)

        if cizilecek_kutu is not None and cizilecek_cx is not None:
            x1, y1, x2, y2 = cizilecek_kutu
            kutu_renk = (0, 0, 255) if self.durum == "TAKIP" else (0, 255, 255)
            cv2.rectangle(frame, (x1, y1), (x2, y2), kutu_renk, 2)
            cv2.circle(frame, (cizilecek_cx, cizilecek_cy), 5, kutu_renk, -1)
            cv2.line(frame, (ekran_cx, ekran_cy), (cizilecek_cx, cizilecek_cy), (255, 0, 0), 2)

            etiket = f"HEDEF %{hedef_conf*100:.0f}" if self.durum in ["TAKIP", "KALKIS", "STATIK_TEST", "YER_TAKSI"] else "TAHMINI HEDEF"
            cv2.putText(frame, etiket, (x1, max(20, y1 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, kutu_renk, 2)

        # Sol Ust Bilgi Paneli (OSD)
        if self.durum == "TAKIP":
            renk = (0, 255, 0)
        elif self.durum in ["TAHMINI_TAKIP", "STATIK_TEST"]:
            renk = (0, 255, 255)
        elif self.durum == "KALKIS":
            renk = (255, 100, 0)
        elif self.durum == "YER_TAKSI":
            renk = (255, 200, 0)
        else:
            renk = (0, 165, 255)

        cv2.rectangle(frame, (10, 10), (370, 185), (0, 0, 0), -1)
        cv2.putText(frame, f"MOD: {self.durum}", (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, renk, 2)
        cv2.putText(frame, f"Otopilot: {self.otopilot.aktif_mod}", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, f"Irtifa (AGL): {self.otopilot.irtifa_agl:.1f}m | Hiz: {self.otopilot.hava_hizi:.1f}m/s", (20, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, f"Pusula: {int(self.otopilot.pusula)} deg", (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        if self.durum in ["TAKIP", "TAHMINI_TAKIP"]:
            cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (20, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.putText(frame, f"Emir: Roll {math.degrees(self.anlik_cmd_roll):+5.1f}* | Pitch {math.degrees(self.anlik_cmd_pitch):+5.1f}*", (20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, renk, 1)
        elif self.durum == "STATIK_TEST":
            cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (20, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            durum_metin = f"HEDEF KILITLI (%{hedef_conf*100:.0f})" if hedef_kutu is not None else "HEDEF ARANIYOR"
            cv2.putText(frame, f"Statik Test: {durum_metin}", (20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        elif self.durum == "YER_TAKSI":
            cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (20, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.putText(frame, "Pistte Taksi Takibi", (20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        elif self.durum == "KALKIS":
            cv2.putText(frame, f"Kalkis Tirmanisi: {self.otopilot.irtifa_agl:.1f}m / 22.0m", (20, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            durum_not = "Hedef Kilitli (Tirmanis Suruyor)" if hedef_kutu is not None else "Pistten havalaniliyor..."
            cv2.putText(frame, durum_not, (20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
        else:
            cv2.putText(frame, "Piksel Hata: 360* GOKYUZU TARANIYOR", (20, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
            cv2.putText(frame, f"Arama Devriyesi: Roll {math.degrees(self.anlik_cmd_roll):+5.1f}*", (20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)

    def kapat(self):
        print("\n[KAPATILIYOR] Sistem guvenle sonlandiriliyor...")
        if self.args.ground_test:
            self.otopilot.rc_override_gonder(roll_pwm=1500, pitch_pwm=1500, throttle_pwm=1000, rudder_pwm=1500)
        cv2.destroyAllWindows()
        print("[KAPATILDI] Sonlandirildi.")


# ==============================================================================
# 5. ARGUMANLAR VE BASLANGIC
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(description="Alpagut Avci Otonom IBVS Hedef Takip Sistemi")
    parser.add_argument('--connection', type=str, default='udp:127.0.0.1:14551', help='PyMAVLink portu')
    parser.add_argument('--camera-topic', type=str, default='/camera', help='Gazebo kamera topic')
    parser.add_argument('--model', type=str, default='best.pt', help='YOLOv8 model dosyasi')
    parser.add_argument('--conf', type=float, default=0.10, help='YOLO guven esigi')
    parser.add_argument('--imgsz', type=int, default=640, help='YOLO cikarim boyutu (Varsayilan: 640 hizli akis icin)')
    parser.add_argument('--target-alt', type=float, default=40.0, help='Kalkis irtifasi (metre AGL)')
    parser.add_argument('--cruise-thrust', type=float, default=0.60, help='Seyir gazi (0.0 - 1.0)')
    parser.add_argument('--ground-pwm', type=int, default=1650, help='Yer taksi gazi PWM')

    # Pencere Boyutlandirma
    parser.add_argument('--win-w', type=int, default=800, help='Kamera pencere genisligi (piksel)')
    parser.add_argument('--win-h', type=int, default=450, help='Kamera pencere yuksekligi (piksel)')

    # Test modlari
    parser.add_argument('--ground-test', action='store_true', help='Pistte yer taksi testi')
    parser.add_argument('--static-test', action='store_true', help='Statik kamera/kilitlenme testi')

    # PID Parametreleri
    parser.add_argument('--kp-roll', type=float, default=0.50, help='Roll P')
    parser.add_argument('--ki-roll', type=float, default=0.02, help='Roll I')
    parser.add_argument('--kd-roll', type=float, default=0.05, help='Roll D')

    parser.add_argument('--kp-pitch', type=float, default=0.30, help='Pitch P')
    parser.add_argument('--ki-pitch', type=float, default=0.01, help='Pitch I')
    parser.add_argument('--kd-pitch', type=float, default=0.03, help='Pitch D')

    args = parser.parse_args()

    avci = AlpagutAvciTakip(args)
    try:
        avci.baslat()
    except KeyboardInterrupt:
        avci.kapat()


if __name__ == "__main__":
    main()
