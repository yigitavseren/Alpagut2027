#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Otonom IHA Hedef Takip Sistemi (IBVS + YOLOv8)
Sabit Kanatli Mini Talon V-Tail Icin Gercek Aerodinamik Kapali Dongu Takip

Calisma Modlari:
  1. Havada Otonom Takip (Varsayilan):
     python3 avci_otonom.py
     -> TAKEOFF moduyla kalkis yapar, 30m AGL irtifaya ulasinca GUIDED moda gecer.
     -> SET_ATTITUDE_TARGET (Roll, Pitch, Thrust) ile gercek aerodinamik IBVS takibi yapar.

  2. Pistte Yer Testi Modu:
     python3 avci_otonom.py --ground-test
     -> Ucak FBWA moduna alinir, motor devri verilerek (source_system=255)
        tekerlekler ustunde pistte duz taksi yapar ve kamerayla kuklayi arar/izler.

  3. Statik Kamera / Kilitlenme Testi:
     python3 avci_otonom.py --static-test
     -> Motor calistirilmaz, ucak tamamen sabit durur.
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

        # Proportional
        p = self.kp * error

        # Integral (Anti-windup)
        self.integral += error * dt
        self.integral = float(np.clip(self.integral, -self.integral_limit, self.integral_limit))
        i = self.ki * self.integral

        # Derivative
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
    """ArduPilot SITL ile haberlesmeyi yuruten MAVLink istemcisi"""
    def __init__(self, baglanti_adresi='udp:127.0.0.1:14551'):
        self.baglanti_adresi = baglanti_adresi
        self.master = None
        self.baslangic_irtifa = None
        self.irtifa_asl = 0.0      # Deniz seviyesinden irtifa (AMSL)
        self.irtifa_agl = 0.0      # Yerden goreceli irtifa (AGL)
        self.hava_hizi = 0.0
        self.pusula = 0.0
        self.aktif_mod = "BILINMIYOR"

    def baglan(self):
        print(f"[OTOPILOT] Baglanti kuruluyor: {self.baglanti_adresi} ...")
        # source_system=255 zorunludur: ArduPilot SYSID_MYGCS=255 oldugu icin
        # diger system id'lerden gelen RC_OVERRIDE ve bazi komutlari yok sayar!
        self.master = mavutil.mavlink_connection(self.baglanti_adresi, source_system=255)
        self.master.wait_heartbeat()
        print(f"[OTOPILOT] Baglanti kuruldu! Sistem ID: {self.master.target_system}, Komponent ID: {self.master.target_component}")

        # Veri akisini tetikle (10 Hz)
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            10,
            1
        )

        # Ilk telemetrileri topla ve baslangic durumunu kontrol et
        print("[OTOPILOT] Otopilot sensor ve kalibrasyon durumu bekleniyor...")
        for _ in range(30):
            self.telemetri_guncelle()
            if self.aktif_mod not in ["BILINMIYOR", "INITIALISING"]:
                break
            time.sleep(0.1)
        print(f"[OTOPILOT] Hazir! Baslangic Ucus Modu: {self.aktif_mod}")

    def telemetri_guncelle(self):
        """Gelen MAVLink paketlerini kontrol eder ve anlik telemetriyi kaydeder"""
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

    def mod_degistir(self, yeni_mod, zaman_asimi=10.0):
        """Otopilot modunu degistirir ve basariyla degistigini TEYIT EDENE KADAR bekler"""
        if self.master is None:
            return False
        if yeni_mod not in self.master.mode_mapping():
            print(f"[UYARI] Desteklenmeyen mod: {yeni_mod}")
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
            time.sleep(0.3)

        print(f"[HATA] Mod degistirilemedi! Istenen: {yeni_mod}, Mevcut: {self.aktif_mod}")
        return False

    def motor_arm_et(self, max_deneme=20):
        print("[OTOPILOT] Motorlar ARM ediliyor (Pervane Aktif Hale Getiriliyor)...")
        for i in range(max_deneme):
            # Param2=21196 (SITL prearm bypass ile kesin basarili arm)
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1, 21196, 0, 0, 0, 0, 0
            )
            time.sleep(0.3)
            self.telemetri_guncelle()
            if self.master.motors_armed():
                print("[OTOPILOT] MOTORLAR BASARIYLA ARM EDILDI! (Pervane Aktif)")
                return True
            time.sleep(0.2)
        print("[UYARI] Motorlar arm durumuna henuz gecemedi, komutlara devam ediliyor.")
        return False

    def guvenli_kalkis(self, hedef_irtifa=40.0, guvenli_esik=30.0):
        """TAKEOFF modunda kalkis yapar ve AGL irtifa esige ulasana kadar bekler"""
        print("=" * 60)
        print(f"[KALKIS] Guvenli kalkis proseduru baslatiliyor. Hedef AGL: {hedef_irtifa:.1f}m")
        print("=" * 60)

        # 1. Modu TAKEOFF yap ve dogrula
        if not self.mod_degistir('TAKEOFF'):
            print("[UYARI] TAKEOFF moduna gecilemedi, tekrar deneniyor...")
            time.sleep(1.0)
            self.mod_degistir('TAKEOFF')

        # 2. ARM et
        time.sleep(0.5)
        self.motor_arm_et()
        time.sleep(0.5)

        # 3. Takeoff komutu ver
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0,
            hedef_irtifa
        )
        print(f"[KALKIS] Pistten kalkis emri verildi. Esik irtifa: AGL {guvenli_esik:.1f}m bekleniyor...")

        # 4. Dinamik telemetri bekleme dongusu (AGL kontrolu)
        baslangic = time.time()
        while True:
            self.telemetri_guncelle()
            print(f"[KALKIS] Tirmaniliyor -> Irtifa (AGL): {self.irtifa_agl:.1f}m / {hedef_irtifa:.1f}m | Hava Hizi: {self.hava_hizi:.1f} m/s | Mod: {self.aktif_mod}", end='\r')

            if self.irtifa_agl >= guvenli_esik:
                print(f"\n[KALKIS BASARILI] Guvenli irtifaya ulasildi: AGL {self.irtifa_agl:.1f}m >= {guvenli_esik:.1f}m!")
                break

            if time.time() - baslangic > 80.0:
                print("\n[UYARI] Kalkis zamanasimi! Mevcut irtifa ile devam ediliyor.")
                break

            time.sleep(0.1)

        # 5. GUIDED moda gec
        time.sleep(1.0)
        self.mod_degistir('GUIDED')
        time.sleep(0.5)
        print("[OTOPILOT] Ucak GUIDED modunda. Otonom kamera takibi devrede.\n")

    def attitude_gonder(self, roll_rad, pitch_rad, yaw_rad=0.0, thrust=0.60):
        """
        Sabit Kanat GUIDED Ucus Kontrolu (SET_ATTITUDE_TARGET):
        ArduPlane sabit kanat mimarisinde donusler kanat yatisiyla (Roll),
        irtifa ise yunuslamayla (Pitch) kontrol edilir.
        """
        if self.master is None:
            return

        q = euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)

        # type_mask: bit 0,1,2 ignore rates, do not ignore attitude (bit 7) & thrust (bit 6)
        type_mask = 0b00000111

        self.master.mav.set_attitude_target_send(
            0,
            self.master.target_system,
            self.master.target_component,
            type_mask,
            q,
            0.0, 0.0, 0.0,  # Body rates (yoksayildi)
            float(np.clip(thrust, 0.0, 1.0))
        )

    def rc_override_gonder(self, roll_pwm=1500, pitch_pwm=1500, throttle_pwm=1600, rudder_pwm=1500):
        """
        Pistte Yer Testi Icin Dogrudan Servo/Motor Surusu (RC_CHANNELS_OVERRIDE):
        source_system=255 ile gonderildiginde ArduPlane motor devrini calistirir.
        """
        if self.master is None:
            return

        self.master.mav.rc_channels_override_send(
            self.master.target_system,
            self.master.target_component,
            int(roll_pwm),      # Ch1: Roll (Aileron)
            int(pitch_pwm),     # Ch2: Pitch (Elevator)
            int(throttle_pwm),  # Ch3: Gaz (Throttle)
            int(rudder_pwm),    # Ch4: Yaw/Rudder (Direksiyon)
            0, 0, 0, 0
        )


# ==============================================================================
# 3. KAMERA VE GORUNTU ALICI (GAZEBO TRANSPORT)
# ==============================================================================
class GazeboKameraAlici:
    """Gazebo Harmonic /camera topic'inden 30 FPS goruntu alan thread"""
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
            print(f"[KAMERA] Gazebo '{self.topic}' topic'ine basariyla abone olundu.")
            return True
        else:
            print(f"[KAMERA HATA] '{self.topic}' topic'ine abone olunamadi!")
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

        # 1. Kontrolculer (PID)
        # Yatay Sapma (Hata X) -> Ucak Roll (Yatis) Acisi (Radyan)
        self.pid_roll = PIDController(
            kp=self.args.kp_roll,
            ki=self.args.ki_roll,
            kd=self.args.kd_roll,
            out_min=-0.61,
            out_max=0.61,
            integral_limit=0.20
        )

        # Dikey Sapma (Hata Y) -> Ucak Pitch (Yunuslama) Acisi (Radyan)
        self.pid_pitch = PIDController(
            kp=self.args.kp_pitch,
            ki=self.args.ki_pitch,
            kd=self.args.kd_pitch,
            out_min=-0.26,
            out_max=0.26,
            integral_limit=0.10
        )

        # Yer Testi Direksiyonu (Rudder PWM: 1200 - 1800)
        self.pid_rudder = PIDController(
            kp=350.0,
            ki=10.0,
            kd=25.0,
            out_min=-300.0,
            out_max=300.0,
            integral_limit=100.0
        )

        # 2. Otopilot ve Kamera
        self.otopilot = OtopilotYonetici(baglanti_adresi=self.args.connection)
        self.kamera = GazeboKameraAlici(topic=self.args.camera_topic)

        # 3. YOLO Modeli
        print(f"[YOLO] Model yukleniyor: {self.args.model} ...")
        self.model = YOLO(self.args.model)
        print("[YOLO] Model yuklendi.")

        # 4. Durum Degiskenleri
        self.durum = "ARAMA"  # ARAMA, TAKIP, KAYIP
        self.son_gorulme_zamani = None
        self.hedef_kayip_esigi = 1.5  # Saniye
        self.calisiyor = True

    def baslat(self):
        # 1. Otopilota baglan
        self.otopilot.baglan()

        # 2. Kamera alicisini baslat
        if not self.kamera.baslat():
            print("[HATA] Kamera baslatilamadi, cikiliyor.")
            return

        # 3. Calisma Moduna Gore Otopilotu Hazirla
        if self.args.static_test:
            print("=" * 60)
            print("[BILGI] STATIK KAMERA / KILITLENME TESTI AKTIF")
            print("Motor calistirilmayacak, ucak yerde sabit duracak.")
            print("Kuklayi 'kacis.py' ile hareket ettirerek kilitlenmeyi test edebilirsiniz.")
            print("=" * 60)
        elif self.args.ground_test:
            print("=" * 60)
            print("[BILGI] PISTTE YER TAKSI TESTI MODU AKTIF")
            print("Ucak FBWA moduna aliniyor ve motorlar ARM ediliyor.")
            print(f"Motor gucu PWM: {self.args.ground_pwm} verilerek ucak pistte ilerleyecek.")
            print("=" * 60)
            self.otopilot.mod_degistir('FBWA')
            time.sleep(0.5)
            self.otopilot.motor_arm_et()
            time.sleep(0.5)
        else:
            # Standart tam otonom ucus: Kalkis yap ve 30m+ AGL'ye tirman
            self.otopilot.guvenli_kalkis(hedef_irtifa=self.args.target_alt, guvenli_esik=30.0)

        print("=" * 60)
        print("  AVCI OTONOM IBVS HEDEF TAKIP DONGUSU BASLADI")
        print("  Pencereden cikmak icin OpenCV ekraninda 'q' veya ESC tusuna basin.")
        print("=" * 60)

        self._takip_dongusu()

    def _takip_dongusu(self):
        while self.calisiyor:
            self.otopilot.telemetri_guncelle()

            frame = self.kamera.kare_al()
            if frame is None:
                time.sleep(0.01)
                continue

            h, w, _ = frame.shape
            ekran_cx, ekran_cy = w // 2, h // 2

            # YOLO ile hedef tespiti (conf esigi dusuruldu)
            results = self.model(frame, conf=self.args.conf, verbose=False)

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

            simdiki_zaman = time.time()
            yer_testi = self.args.ground_test

            # -------------------------------------------------------------
            # DURUM 1: HEDEF GORUNTUDE (KILITLENME & IBVS TAKIP)
            # -------------------------------------------------------------
            if hedef_bulundu:
                self.son_gorulme_zamani = simdiki_zaman
                if self.durum != "TAKIP":
                    print(f"\n[HEDEF KILITLENDI] Kukla tespit edildi (%{hedef_conf*100:.1f})! IBVS takip devrede.")
                    if not self.args.static_test and not yer_testi:
                        if self.otopilot.aktif_mod != "GUIDED":
                            self.otopilot.mod_degistir("GUIDED")
                self.durum = "TAKIP"

                # Piksel sapmalari (Hata)
                hata_x = hedef_cx - ekran_cx  # +: Sagda, -: Solda
                hata_y = hedef_cy - ekran_cy  # +: Asagida, -: Yukarida

                # Normalizasyon [-1.0, 1.0]
                norm_hata_x = hata_x / float(ekran_cx)
                norm_hata_y = hata_y / float(ekran_cy)

                if self.args.static_test:
                    pass

                elif yer_testi:
                    # Yerde Taksi: Gaz verip tekerlekleri dondur, ruddervator ile yonlendir
                    rudder_delta = self.pid_rudder.update(norm_hata_x, simdiki_zaman)
                    rudder_pwm = int(np.clip(1500 + rudder_delta, 1200, 1800))
                    self.otopilot.rc_override_gonder(
                        roll_pwm=1500,
                        pitch_pwm=1500,
                        throttle_pwm=int(self.args.ground_pwm),
                        rudder_pwm=rudder_pwm
                    )
                    print(f"[YER TAKSI] Hata X: {hata_x:4d} | Rudder: {rudder_pwm} | PWM: {self.args.ground_pwm} | Hiz: {self.otopilot.hava_hizi:.1f} m/s", end='\r')

                else:
                    # Havada Gercek Sabit Kanat IBVS:
                    cmd_roll = self.pid_roll.update(norm_hata_x, simdiki_zaman)
                    cmd_pitch = -self.pid_pitch.update(norm_hata_y, simdiki_zaman)
                    cmd_thrust = float(self.args.cruise_thrust)

                    self.otopilot.attitude_gonder(
                        roll_rad=cmd_roll,
                        pitch_rad=cmd_pitch,
                        thrust=cmd_thrust
                    )
                    print(f"[TAKIP] Hata(X:{hata_x:4d}, Y:{hata_y:4d}) -> Roll:{math.degrees(cmd_roll):5.1f}° Pitch:{math.degrees(cmd_pitch):5.1f}° | Irtifa: {self.otopilot.irtifa_agl:.1f}m | Hiz: {self.otopilot.hava_hizi:.1f} m/s", end='\r')

            # -------------------------------------------------------------
            # DURUM 2: HEDEF KAYIP (KURTARMA / ARAMA MODU)
            # -------------------------------------------------------------
            else:
                kayip_suresi = 999.0 if self.son_gorulme_zamani is None else (simdiki_zaman - self.son_gorulme_zamani)

                if kayip_suresi > self.hedef_kayip_esigi:
                    if self.durum != "ARAMA":
                        print(f"\n[UYARI] Hedef gorulmuyor! ARAMA modunda duz ilerleniyor...")
                        self.durum = "ARAMA"
                        self.pid_roll.reset()
                        self.pid_pitch.reset()
                        self.pid_rudder.reset()

                    if self.args.static_test:
                        pass
                    elif yer_testi:
                        # Yerde duz taksi (gaz acik!)
                        self.otopilot.rc_override_gonder(
                            roll_pwm=1500,
                            pitch_pwm=1500,
                            throttle_pwm=int(self.args.ground_pwm),
                            rudder_pwm=1500
                        )
                        print(f"[ARAMA] Hedef kayip ({kayip_suresi:.1f}s). Yerde taksi... PWM:{self.args.ground_pwm} | Hiz: {self.otopilot.hava_hizi:.1f} m/s", end='\r')
                    else:
                        # Havada duz seyir
                        self.otopilot.attitude_gonder(
                            roll_rad=0.0,
                            pitch_rad=math.radians(1.5),
                            thrust=float(self.args.cruise_thrust)
                        )
                        print(f"[ARAMA] Hedef kayip ({kayip_suresi:.1f}s). Havada duz seyir... Irtifa:{self.otopilot.irtifa_agl:.1f}m | Hiz: {self.otopilot.hava_hizi:.1f} m/s", end='\r')

            # -------------------------------------------------------------
            # 5. EKRAN CIZIMLERI (HUD & NISANGAH)
            # -------------------------------------------------------------
            self._ekran_ciz(frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy)

            frame_kucuk = cv2.resize(frame, (960, 540))
            cv2.imshow("Alpagut Avci Otonom Takip (IBVS)", frame_kucuk)

            tus = cv2.waitKey(1) & 0xFF
            if tus == ord('q') or tus == 27:
                print("\n[BILGI] Kullanici cikis tusuna basti.")
                self.calisiyor = False
                break

        self.kapat()

    def _ekran_ciz(self, frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy):
        # Ekran Merkezi Nisangahi (Yesil Halka)
        cv2.circle(frame, (ekran_cx, ekran_cy), 8, (0, 255, 0), 2)
        cv2.line(frame, (ekran_cx - 20, ekran_cy), (ekran_cx + 20, ekran_cy), (0, 255, 0), 1)
        cv2.line(frame, (ekran_cx, ekran_cy - 20), (ekran_cx, ekran_cy + 20), (0, 255, 0), 1)

        # Hedef Cizimi
        if hedef_kutu is not None:
            x1, y1, x2, y2 = hedef_kutu
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)
            cv2.circle(frame, (hedef_cx, hedef_cy), 5, (0, 0, 255), -1)

            # Kilitleme Cizgisi
            cv2.line(frame, (ekran_cx, ekran_cy), (hedef_cx, hedef_cy), (255, 0, 0), 2)

            etiket = f"HEDEF %{hedef_conf*100:.0f}"
            cv2.putText(frame, etiket, (x1, max(20, y1 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        # Sol Ust Bilgi Paneli (OSD)
        renk = (0, 255, 0) if self.durum == "TAKIP" else (0, 165, 255)
        cv2.rectangle(frame, (10, 10), (320, 140), (0, 0, 0), -1)
        cv2.putText(frame, f"MOD: {self.durum}", (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, renk, 2)
        cv2.putText(frame, f"Otopilot Modu: {self.otopilot.aktif_mod}", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, f"Irtifa (AGL): {self.otopilot.irtifa_agl:.1f} m", (20, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, f"Hava Hizi: {self.otopilot.hava_hizi:.1f} m/s", (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(frame, f"Pusula: {int(self.otopilot.pusula)} deg", (20, 130), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    def kapat(self):
        print("\n[KAPATILIYOR] Sistem kapatiliyor...")
        if self.args.ground_test:
            # Yerde motoru durdur
            self.otopilot.rc_override_gonder(roll_pwm=1500, pitch_pwm=1500, throttle_pwm=1000, rudder_pwm=1500)
        cv2.destroyAllWindows()
        print("[KAPATILDI] Guvenle sonlandirildi.")


# ==============================================================================
# 5. ARGUMANLAR VE BASLANGIC
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(description="Alpagut Avci Otonom IBVS Hedef Takip Sistemi")
    parser.add_argument('--connection', type=str, default='udp:127.0.0.1:14551', help='PyMAVLink baglanti portu')
    parser.add_argument('--camera-topic', type=str, default='/camera', help='Gazebo kamera topic adi')
    parser.add_argument('--model', type=str, default='best.pt', help='YOLOv8 model dosyasi yolu')
    parser.add_argument('--conf', type=float, default=0.15, help='YOLO guven esigi')
    parser.add_argument('--target-alt', type=float, default=40.0, help='Kalkis irtifasi (metre AGL)')
    parser.add_argument('--cruise-thrust', type=float, default=0.60, help='Seyir gazi (0.0 - 1.0 arasi)')
    parser.add_argument('--ground-pwm', type=int, default=1650, help='Yer taksi gazi PWM (1000-2000)')

    # Test Modu Flag'leri
    parser.add_argument('--ground-test', action='store_true', help='Pistte taksi testi: Ucak havalanmaz, tekerlekler uzerinde ilerler')
    parser.add_argument('--static-test', action='store_true', help='Statik test: Ucak yerde sabit kalir, motor calismaz')

    # PID Parametreleri
    parser.add_argument('--kp-roll', type=float, default=0.50, help='Roll P kazanci')
    parser.add_argument('--ki-roll', type=float, default=0.02, help='Roll I kazanci')
    parser.add_argument('--kd-roll', type=float, default=0.05, help='Roll D kazanci')

    parser.add_argument('--kp-pitch', type=float, default=0.30, help='Pitch P kazanci')
    parser.add_argument('--ki-pitch', type=float, default=0.01, help='Pitch I kazanci')
    parser.add_argument('--kd-pitch', type=float, default=0.03, help='Pitch D kazanci')

    args = parser.parse_args()

    avci = AlpagutAvciTakip(args)
    try:
        avci.baslat()
    except KeyboardInterrupt:
        avci.kapat()


if __name__ == "__main__":
    main()
