#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Otonom IHA Hedef Takip Sistemi (Goruntu Tabanli PID Gudumu + YOLOv8)
Sabit Kanatli Mini Talon V-Tail Icin Gercek Zamanli Otonom Takip ve Ucus Loglama Altyapisi

Ozellikler:
  1. Aninda Goruntu: Kamera penceresi 1. saniyede acilir, kalkis ve tirmanis canli izlenir.
  2. 360 Derece Aktif Arama (Search Loiter): Dairesel devriye ile hedef arar.
  3. Komut Tutma (Command Hold): Anlik tespit kayiplarinda son gecerli komutu korur.
  4. Tam Kapsamli Ucus Loglama (Bolum 2 a-d): Her karede tespit, piksel hatasi, komut,
     otopilot telemetrisi, Gazebo gercek hedef konumu (GT) ve uctan uca gecikmeyi CSV olarak kaydeder.
  5. Goruntu Derotasyonu (--derotate) ve Kahin Baz Yontem (--oracle) destekleri.
"""

import os
import csv
import json
import time
import math
import sys
import platform
import subprocess
import threading
import argparse
from datetime import datetime
import numpy as np
import cv2
import torch
from ultralytics import YOLO
from pymavlink import mavutil
from gudum_kontrol import (
    YerelKoordinatDonusturucu,
    HedefKalmanKestirici,
    OrantiliSeyruseferGudum,
    IkinciUcakMavlinkAlici,
    CokluHedefSecici,
)
from taktik_harita import TaktikHarita2D

# Gazebo Transport Baglantisi
try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_v_pb2 import Pose_V
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.image_pb2 import Image
        from gz.msgs9.pose_v_pb2 import Pose_V
    except ImportError:
        print("[HATA] Gazebo Transport kutuphanesi bulunamadi!")
        print("Lutfen gz-transport yuklu Python ortaminda calistirin.")
        sys.exit(1)

# Mini Talon STL kanat acikligi (sol + sag kanat: -0.64m .. +0.64m) ve SDF kamera HFOV
KUKLA_KANAT_ACIKLIGI_M = 1.28
KAMERA_HFOV_RAD = 1.10
KAMERA_OFSET_BODY = np.array([0.55, 0.0, 0.10], dtype=np.float64)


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


def quat_to_rot_matrix(qw, qx, qy, qz):
    """Quaternion (w, x, y, z) -> 3x3 donus matrisi (Body -> World)"""
    n = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = qw/n, qx/n, qy/n, qz/n
    return np.array([
        [1.0 - 2.0*(y*y + z*z), 2.0*(x*y - w*z),       2.0*(x*z + w*y)],
        [2.0*(x*y + w*z),       1.0 - 2.0*(x*x + z*z), 2.0*(y*z - w*x)],
        [2.0*(x*z - w*y),       2.0*(y*z + w*x),       1.0 - 2.0*(x*x + y*y)]
    ], dtype=np.float64)


def git_commit_al():
    try:
        out = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], stderr=subprocess.DEVNULL)
        return out.decode("utf-8").strip()
    except Exception:
        return "bilinmiyor"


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
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.lat = 0.0
        self.lon = 0.0
        self.vx_east = 0.0
        self.vy_north = 0.0
        self.vz_up = 0.0
        self.son_ayarlanan_hiz = None
        self._rel_alt_var = False
        self._ekf_hazir = False
        self.arspd_type = None
        self.airspeed_min = 12.0
        self.airspeed_max = 20.0
        self.baz_trim_throttle = 60.0
        self.son_ayarlanan_gaz = None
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

        for pname in (b'ARSPD_TYPE', b'AIRSPEED_MIN', b'AIRSPEED_MAX', b'TRIM_THROTTLE'):
            self.master.mav.param_request_read_send(
                self.master.target_system,
                self.master.target_component,
                pname,
                -1
            )

        for _ in range(300):
            self.telemetri_guncelle()
            if (
                self.aktif_mod not in ["BILINMIYOR", "INITIALISING"]
                and self.arspd_type is not None
                and self.lat != 0.0
                and self._ekf_hazir
            ):
                break
            time.sleep(0.1)
        arspd_bilgi = f"ARSPD_TYPE={int(self.arspd_type)}" if self.arspd_type is not None else "ARSPD_TYPE=?"
        print(f"[OTOPILOT] Hazir! Mod: {self.aktif_mod} | EKF:{'OK' if self._ekf_hazir else 'BEKLEDI'} | {arspd_bilgi} | Hiz Araligi: [{self.airspeed_min:.1f}, {self.airspeed_max:.1f}] m/s")

    def telemetri_guncelle(self):
        if self.master is None:
            return

        while True:
            msg = self.master.recv_match(
                type=['VFR_HUD', 'HEARTBEAT', 'GLOBAL_POSITION_INT', 'ATTITUDE', 'PARAM_VALUE', 'EKF_STATUS_REPORT'],
                blocking=False
            )
            if msg is None:
                break

            msg_type = msg.get_type()
            if msg_type == 'VFR_HUD':
                self.irtifa_asl = msg.alt
                if not self._rel_alt_var and self.aktif_mod not in ("BILINMIYOR", "INITIALISING"):
                    if self.baslangic_irtifa is None and msg.alt > 0:
                        self.baslangic_irtifa = msg.alt
                    if self.baslangic_irtifa is not None:
                        self.irtifa_agl = max(0.0, self.irtifa_asl - self.baslangic_irtifa)
                self.hava_hizi = msg.airspeed
                self.pusula = msg.heading
            elif msg_type == 'GLOBAL_POSITION_INT':
                self._rel_alt_var = True
                self.irtifa_agl = max(0.0, msg.relative_alt / 1000.0)
                self.lat = msg.lat / 1e7
                self.lon = msg.lon / 1e7
                self.vy_north = msg.vx / 100.0
                self.vx_east = msg.vy / 100.0
                self.vz_up = -msg.vz / 100.0
            elif msg_type == 'ATTITUDE':
                self.roll_deg = math.degrees(msg.roll)
                self.pitch_deg = math.degrees(msg.pitch)
                self.yaw_deg = math.degrees(msg.yaw)
            elif msg_type == 'HEARTBEAT':
                mod_sayi = msg.custom_mode
                for mod_adi, no in self.master.mode_mapping().items():
                    if no == mod_sayi:
                        self.aktif_mod = mod_adi
                        break
            elif msg_type == 'PARAM_VALUE':
                pid = msg.param_id.decode('utf-8', errors='ignore') if isinstance(msg.param_id, bytes) else str(msg.param_id)
                pid = pid.rstrip('\x00').strip()
                pval = float(msg.param_value)
                if pid == 'ARSPD_TYPE':
                    self.arspd_type = int(round(pval))
                elif pid == 'AIRSPEED_MIN' and pval >= 5.0:
                    self.airspeed_min = pval
                elif pid == 'AIRSPEED_MAX' and pval > self.airspeed_min:
                    self.airspeed_max = pval
                elif pid == 'TRIM_THROTTLE' and 20.0 <= pval <= 95.0 and self.son_ayarlanan_gaz is None:
                    self.baz_trim_throttle = pval
            elif msg_type == 'EKF_STATUS_REPORT':
                # Attitude + Vel + Horiz/Vert Abs Pos (0x3F) hazir ve const-pos (0x80) kapaliysa GPS/Origin tamdir
                fl = int(msg.flags)
                if (fl & 0x3F) == 0x3F and (fl & 0x80) == 0:
                    self._ekf_hazir = True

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
        for _ in range(max_deneme):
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

    def guided_waypoint_gonder(self, lat, lon, alt_agl):
        """ArduPlane GUIDED modda dinamik hedef noktaya (GOTO) yonlendirir"""
        if self.master is None or lat == 0.0 or lon == 0.0 or alt_agl < 5.0:
            return
        self.master.mav.mission_item_int_send(
            self.master.target_system,
            self.master.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, 0, 0, 0, 0, 0,
            int(lat * 1e7), int(lon * 1e7), float(alt_agl)
        )

    def hiz_ayarla(self, hiz_ms):
        """ArduPlane seyir hava hizini uyarlamali olarak ayarlar"""
        if self.master is None:
            return
        komut_hiz = float(np.clip(hiz_ms, self.airspeed_min, self.airspeed_max))
        if self.son_ayarlanan_hiz is None or abs(self.son_ayarlanan_hiz - komut_hiz) >= 0.7:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                0,
                0, komut_hiz, -1, 0, 0, 0, 0
            )
            self.son_ayarlanan_hiz = komut_hiz

        # Pitot/airspeed sensoru kapaliysa (ARSPD_TYPE=0) TECS yalnizca TRIM_THROTTLE ile gaz belirler
        if self.arspd_type == 0:
            # Gercek hava hizi geri beslemeli gaz hesabi (60% -> ~14.2 m/s taban)
            hiz_hatasi = (komut_hiz - self.hava_hizi) if self.hava_hizi > 3.0 else 0.0
            gaz_hedef = float(np.clip(
                60.0 + (komut_hiz - 14.2) * 3.8 + hiz_hatasi * 2.5,
                46.0, 88.0
            ))
            if self.son_ayarlanan_gaz is not None:
                # Yavaslamada ani burun ezmesini onlemek icin gazi yumusak dusur
                gaz_pct = self.son_ayarlanan_gaz + float(np.clip(gaz_hedef - self.son_ayarlanan_gaz, -5.0, 10.0))
            else:
                gaz_pct = gaz_hedef
            if self.son_ayarlanan_gaz is None or abs(self.son_ayarlanan_gaz - gaz_pct) >= 1.5:
                self.master.mav.param_set_send(
                    self.master.target_system, self.master.target_component,
                    b'TRIM_THROTTLE', gaz_pct, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
                )
                self.son_ayarlanan_gaz = gaz_pct

    def guvenli_guided_parametreleri(self):
        """Konum gudumu sirasinda kararli yatis ve L1 donus parametrelerini ayarlar"""
        if self.master is None:
            return
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'LIM_ROLL_CD', 4500, mavutil.mavlink.MAV_PARAM_TYPE_INT32
        )
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'NAVL1_PERIOD', 12.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )
        if self.arspd_type == 0:
            self.master.mav.param_set_send(
                self.master.target_system, self.master.target_component,
                b'THR_MAX', 90.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
            )
            self.master.mav.param_set_send(
                self.master.target_system, self.master.target_component,
                b'AIRSPEED_MAX', 22.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
            )
            self.airspeed_max = max(self.airspeed_max, 22.0)


# ==============================================================================
# 3. KAMERA VE GAZEBO POZISYON ALICILARI (GROUND TRUTH)
# ==============================================================================
class GazeboKameraAlici:
    def __init__(self, topic="/camera"):
        self.topic = topic
        self.node = None
        self.son_kare = None
        self.son_kare_zamani = None
        self.kilit = threading.Lock()

    def _goruntu_callback(self, msg):
        im = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            frame = im.reshape((msg.height, msg.width, 3))
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            simdi = time.perf_counter()
            with self.kilit:
                self.son_kare = frame
                self.son_kare_zamani = simdi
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
                return self.son_kare.copy(), self.son_kare_zamani
            return None, None


class GazeboPoseAlici:
    """Gazebo /world/runway/pose/info topic'inden avci ve tek/coklu hedef gercek (Ground Truth) konumlarini alir"""
    def __init__(self, world_name="runway", avci_model="mini_talon_vtail", hedef_model="kukla", coklu_hedef=False, hedef_prefix="kukla"):
        self.topics = [
            f"/world/{world_name}/pose/info",
            f"/world/{world_name}/dynamic_pose/info"
        ]
        self.avci_model = avci_model
        self.hedef_model = hedef_model
        self.coklu_hedef = coklu_hedef
        self.hedef_prefix = hedef_prefix
        self.node = None
        self.kilit = threading.Lock()
        self.avci_pose = None   # (pos np.array(3), quat (w,x,y,z))
        self.hedef_pose = None  # (pos np.array(3), quat (w,x,y,z))
        self.hedef_pozlar = {}  # model_adi -> {"pos": np3, "quat": q, "vel": np3, "sim_t": float}
        self.sim_zamani = None
        self.son_guncelleme = None

    def aktif_hedef_degistir(self, hedef_adi: str):
        if not hedef_adi:
            return
        with self.kilit:
            self.hedef_model = hedef_adi
            kayit = self.hedef_pozlar.get(hedef_adi)
            if kayit is not None:
                self.hedef_pose = (kayit["pos"], kayit["quat"])

    def aday_hedefleri_al(self):
        """Coklu hedef secici icin {ad: (pos_np3, vel_np3)} sozlugu dondurur"""
        with self.kilit:
            return {
                ad: (kayit["pos"].copy(), kayit["vel"].copy())
                for ad, kayit in self.hedef_pozlar.items()
            }

    def _pose_callback(self, msg):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        avci_p = None
        hedef_p = None
        bulunan_hedefler = {}
        for p in msg.pose:
            if p.name == self.avci_model:
                avci_p = (
                    np.array([p.position.x, p.position.y, p.position.z], dtype=np.float64),
                    (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                )
            elif p.name == self.hedef_model or (self.coklu_hedef and p.name.startswith(self.hedef_prefix)):
                item = (
                    np.array([p.position.x, p.position.y, p.position.z], dtype=np.float64),
                    (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                )
                bulunan_hedefler[p.name] = item
                if p.name == self.hedef_model:
                    hedef_p = item

        if avci_p is not None or bulunan_hedefler:
            with self.kilit:
                if avci_p is not None:
                    self.avci_pose = avci_p
                t_ref = sim_t if sim_t > 0.0 else time.time()
                for ad, (pos, quat) in bulunan_hedefler.items():
                    onceki = self.hedef_pozlar.get(ad)
                    vel = np.zeros(3, dtype=np.float64)
                    if onceki is not None:
                        dt_h = t_ref - onceki["t"]
                        if 0.01 <= dt_h <= 2.5:
                            ham_vel = (pos - onceki["pos"]) / dt_h
                            vel = 0.7 * onceki["vel"] + 0.3 * ham_vel
                        else:
                            vel = onceki["vel"]
                    self.hedef_pozlar[ad] = {"pos": pos, "quat": quat, "vel": vel, "t": t_ref}
                if hedef_p is not None:
                    self.hedef_pose = hedef_p
                elif self.hedef_model in self.hedef_pozlar:
                    kayit = self.hedef_pozlar[self.hedef_model]
                    self.hedef_pose = (kayit["pos"], kayit["quat"])
                if sim_t > 0.0:
                    self.sim_zamani = sim_t
                self.son_guncelleme = time.time()

    def baslat(self):
        self.node = Node()
        basarili = False
        for t in self.topics:
            if self.node.subscribe(Pose_V, t, self._pose_callback):
                print(f"[GAZEBO GT] Gercek konum akisina baglanildi: {t}")
                basarili = True
        if not basarili:
            print("[GAZEBO GT UYARI] Pose topic'lerine baglanilamadi; GT alanlari bos kaydedilecek.")
        return basarili

    def gercek_durum_al(self, img_w=1280, img_h=720, hfov_rad=KAMERA_HFOV_RAD):
        """Gercek mesafe, bakiş acisi, kamera izdüşümü ve FOV icinde olup olmadigini hesaplar"""
        with self.kilit:
            avci = self.avci_pose
            hedef = self.hedef_pose
            sim_t = self.sim_zamani

        bos = {
            "avci_x": np.nan, "avci_y": np.nan, "avci_z": np.nan,
            "kukla_x": np.nan, "kukla_y": np.nan, "kukla_z": np.nan,
            "gt_dist_m": np.nan, "gt_az_deg": np.nan, "gt_el_deg": np.nan,
            "gt_proj_u": np.nan, "gt_proj_v": np.nan, "gt_in_fov": 0,
            "sim_t": sim_t
        }
        if avci is None or hedef is None:
            return bos

        p_avci, q_avci = avci
        p_hedef, _ = hedef
        R_avci = quat_to_rot_matrix(*q_avci)

        # Kamera govdeye gore (0.55, 0, 0.10) noktasinda ve +X yonune bakiyor
        p_cam = p_avci + R_avci @ KAMERA_OFSET_BODY
        delta_world = p_hedef - p_cam
        dist_m = float(np.linalg.norm(delta_world))

        # Body/Kamera ekseninde: x_fwd (+ileri), y_left (+sol), z_up (+yukari)
        rel_body = R_avci.T @ delta_world
        x_fwd, y_left, z_up = float(rel_body[0]), float(rel_body[1]), float(rel_body[2])

        az_deg = math.degrees(math.atan2(-y_left, x_fwd))   # +: Sag
        el_deg = math.degrees(math.atan2(z_up, x_fwd))      # +: Yukari

        fx = img_w / (2.0 * math.tan(hfov_rad / 2.0))
        if x_fwd > 0.2:
            proj_u = (img_w / 2.0) + fx * (-y_left / x_fwd)
            proj_v = (img_h / 2.0) - fx * (z_up / x_fwd)
            in_fov = 1 if (0.0 <= proj_u < img_w and 0.0 <= proj_v < img_h) else 0
        else:
            proj_u = np.nan
            proj_v = np.nan
            in_fov = 0

        return {
            "avci_x": float(p_avci[0]), "avci_y": float(p_avci[1]), "avci_z": float(p_avci[2]),
            "kukla_x": float(p_hedef[0]), "kukla_y": float(p_hedef[1]), "kukla_z": float(p_hedef[2]),
            "gt_dist_m": dist_m,
            "gt_az_deg": az_deg,
            "gt_el_deg": el_deg,
            "gt_proj_u": float(proj_u) if not np.isnan(proj_u) else np.nan,
            "gt_proj_v": float(proj_v) if not np.isnan(proj_v) else np.nan,
            "gt_in_fov": in_fov,
            "sim_t": sim_t
        }


class AsenkronYoloAlgilayici:
    """YOLOv8 cikarimini ayri is parcaciginda calistirarak kamera ve gudum dongusunu 20+ FPS akici tutar."""
    def __init__(self, model, imgsz=640, conf=0.20):
        self.model = model
        self.imgsz = imgsz
        self.conf = conf
        self._kilit = threading.Lock()
        self._event = threading.Event()
        self._calisiyor = False
        self._bekleyen = None
        self._sonuc = (False, None, None, None, 0.0, 0.0, 0.0, [])
        self._thread = None

    @staticmethod
    def tum_kutulari_suz(results, w, h):
        gecerli = []
        for r in results:
            for box in r.boxes:
                c = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                bw_box = max(1, x2 - x1)
                bh_box = max(1, y2 - y1)
                # Fiziksel ucak boyut siniri: pist/yol gibi dev yanlis alarmlari ele
                if bw_box > (w * 0.45) or bh_box > (h * 0.45) or (bw_box * bh_box) > (w * h * 0.20):
                    continue
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                gecerli.append(((x1, y1, x2, y2), cx, cy, c))
        gecerli.sort(key=lambda item: item[3], reverse=True)
        return gecerli

    @staticmethod
    def kutu_suz(results, w, h):
        gecerli = AsenkronYoloAlgilayici.tum_kutulari_suz(results, w, h)
        if not gecerli:
            return False, None, None, None, 0.0
        kutu, cx, cy, conf = gecerli[0]
        return True, kutu, cx, cy, conf

    @staticmethod
    def hedefe_gore_kutu_sec(tum_kutular, hedef_u=None, hedef_v=None, max_px=220.0, sadece_eslesen=False):
        if not tum_kutular:
            return False, None, None, None, 0.0
        if hedef_u is None or hedef_v is None or np.isnan(hedef_u) or np.isnan(hedef_v):
            if sadece_eslesen:
                return False, None, None, None, 0.0
            kutu, cx, cy, conf = tum_kutular[0]
            return True, kutu, cx, cy, conf
        yakinlar = []
        for item in tum_kutular:
            kutu, cx, cy, conf = item
            d = math.hypot(cx - hedef_u, cy - hedef_v)
            if d <= max_px:
                yakinlar.append((d, item))
        if yakinlar:
            yakinlar.sort(key=lambda x: x[0])
            kutu, cx, cy, conf = yakinlar[0][1]
            return True, kutu, cx, cy, conf
        if sadece_eslesen:
            return False, None, None, None, 0.0
        kutu, cx, cy, conf = tum_kutular[0]
        return True, kutu, cx, cy, conf

    def baslat(self):
        if self.model is None or self._calisiyor:
            return
        self._calisiyor = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def durdur(self):
        self._calisiyor = False
        self._event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def kare_gonder(self, frame):
        with self._kilit:
            self._bekleyen = frame.copy()
        self._event.set()

    def sonuc_al(self, maks_yas_s=0.75):
        with self._kilit:
            bulundu, kutu, cx, cy, conf, infer_ms, sonuc_t, _ = self._sonuc
        if sonuc_t <= 0.0 or (time.time() - sonuc_t) > maks_yas_s:
            return False, None, None, None, 0.0, infer_ms
        return bulundu, kutu, cx, cy, conf, infer_ms

    def sonuc_al_coklu(self, maks_yas_s=0.75, hedef_u=None, hedef_v=None, sadece_eslesen=True):
        with self._kilit:
            _, _, _, _, _, infer_ms, sonuc_t, tum = self._sonuc
        if sonuc_t <= 0.0 or (time.time() - sonuc_t) > maks_yas_s:
            return False, None, None, None, 0.0, infer_ms, []
        bulundu, kutu, cx, cy, conf = self.hedefe_gore_kutu_sec(
            tum, hedef_u=hedef_u, hedef_v=hedef_v, sadece_eslesen=sadece_eslesen
        )
        return bulundu, kutu, cx, cy, conf, infer_ms, list(tum)

    def _worker(self):
        while self._calisiyor:
            self._event.wait(timeout=0.05)
            with self._kilit:
                kare = self._bekleyen
                self._bekleyen = None
            self._event.clear()
            if kare is None:
                continue
            h, w, _ = kare.shape
            t0 = time.perf_counter()
            results = self.model(kare, imgsz=self.imgsz, conf=self.conf, verbose=False)
            tum = self.tum_kutulari_suz(results, w, h)
            if tum:
                kutu, cx, cy, conf = tum[0]
                bulundu = True
            else:
                kutu, cx, cy, conf, bulundu = None, None, None, 0.0, False
            infer_ms = (time.perf_counter() - t0) * 1000.0
            with self._kilit:
                self._sonuc = (bulundu, kutu, cx, cy, conf, infer_ms, time.time(), tum)


# ==============================================================================
# 4. UCUS LOGLAMA ALTYAPISI (Bolum 2 a-d)
# ==============================================================================
class UcusLoglayici:
    """Her karede tespit, hata/komut, telemetri, Gazebo GT ve gecikme verilerini CSV'ye kaydeder"""
    ALANLAR = [
        "timestamp", "elapsed_s", "frame_id", "durum", "otopilot_mod",
        # (a) Tespit sonuclari
        "det_var", "det_conf", "bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2",
        "det_cx", "det_cy", "bbox_w", "bbox_h",
        # (b) Piksel hatasi ve uretilen komutlar
        "err_x", "err_y", "norm_err_x", "norm_err_y",
        "cmd_roll_deg", "cmd_pitch_deg", "cmd_thrust",
        # (c) ArduPilot telemetrisi + Avci Gazebo konumu
        "uav_lat", "uav_lon", "uav_alt_agl", "uav_alt_asl", "uav_airspeed",
        "uav_heading_deg", "uav_roll_deg", "uav_pitch_deg", "uav_yaw_deg",
        "gz_avci_x", "gz_avci_y", "gz_avci_z",
        # (d) Gazebo gercek hedef (kukla) konumu ve aci/mesafe/FOV karsilastirmasi
        "gz_kukla_x", "gz_kukla_y", "gz_kukla_z",
        "gt_dist_m", "gt_az_deg", "gt_el_deg", "gt_proj_u", "gt_proj_v", "gt_in_fov",
        "est_dist_m",
        # Gecikme olcumu (Bolum 4.4)
        "frame_age_ms", "infer_ms", "total_loop_ms"
    ]

    def __init__(self, args, log_dir="logs"):
        os.makedirs(log_dir, exist_ok=True)
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        taban = f"ucus_{args.senaryo}_{ts_str}"
        self.csv_yolu = os.path.join(log_dir, f"{taban}.csv")
        self.meta_yolu = os.path.join(log_dir, f"{taban}_meta.json")

        self.dosya = open(self.csv_yolu, "w", newline="", encoding="utf-8")
        self.yazici = csv.DictWriter(self.dosya, fieldnames=self.ALANLAR)
        self.yazici.writeheader()

        meta = {
            "senaryo": args.senaryo,
            "gudum": args.gudum,
            "hedef_kaynak": args.hedef_kaynak,
            "hedef_hz": args.hedef_hz,
            "no_yolo": bool(args.no_yolo),
            "ruzgar_profili": args.ruzgar,
            "commit": git_commit_al(),
            "baslangic_zamani": datetime.now().isoformat(),
            "model": args.model,
            "conf": args.conf,
            "imgsz": args.imgsz,
            "hfov_rad": KAMERA_HFOV_RAD,
            "derotate": bool(args.derotate),
            "oracle_gt": bool(args.oracle),
            "kalman": not bool(args.no_kalman),
            "komut_tutma_s": float(args.komut_tutma),
            "pid_kazanclar": {
                "kp_roll": args.kp_roll, "ki_roll": args.ki_roll, "kd_roll": args.kd_roll,
                "kp_pitch": args.kp_pitch, "ki_pitch": args.ki_pitch, "kd_pitch": args.kd_pitch
            },
            "donanim": platform.processor() or platform.machine(),
            "python": platform.python_version()
        }
        with open(self.meta_yolu, "w", encoding="utf-8") as mf:
            json.dump(meta, mf, indent=2, ensure_ascii=False)

        self.satir_sayisi = 0
        print(f"[LOG] Ucus kaydi baslatildi -> {self.csv_yolu}")

    def kaydet(self, satir):
        self.yazici.writerow(satir)
        self.satir_sayisi += 1
        if self.satir_sayisi % 25 == 0:
            self.dosya.flush()

    def kapat(self):
        if self.dosya and not self.dosya.closed:
            self.dosya.flush()
            self.dosya.close()
            print(f"[LOG] Kayit kapatildi ({self.satir_sayisi} kare kaydedildi): {self.csv_yolu}")


# ==============================================================================
# 5. ANA TAKIP VE GUDUM MOTORU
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
        hedef_model_adi = self.args.hedef_model or (
            "mini_talon_vtail_2" if self.args.hedef_kaynak == "mavlink" else "kukla"
        )
        self.gt_pose = GazeboPoseAlici(
            hedef_model=hedef_model_adi,
            coklu_hedef=self.args.coklu_hedef,
            hedef_prefix=self.args.hedef_prefix,
        )
        self.loglayici = UcusLoglayici(args)
        self.hedef_secici = CokluHedefSecici() if self.args.coklu_hedef else None
        self.son_secim_zamani = 0.0
        self.aktif_kilit_baslangic_t = None
        self.son_gecerli_kilit_t = None
        self.aktif_kilit_s = 0.0
        self.toplam_vurus_sayisi = 0
        self.vurus_kayit_kilidi = False
        self.son_tum_kutular = []
        self.taktik_harita = TaktikHarita2D() if self.args.taktik_harita else None

        # Interaktif yari-saydam HUD & Radar panel durumlari (alt kose baslangic, tıkla ac/kapa, surukle-birak)
        self.osd_acik = True
        self.radar_acik = True
        self.osd_pos = None      # [x, y] ilk karede alt-sola yerlesir
        self.radar_pos = None    # [x, y] ilk karede alt-saga yerlesir
        self.osd_kutu = None
        self.osd_btn = None
        self.radar_kutu = None
        self.radar_btn = None
        self._suruklenen = None
        self._surukle_ofset = (0, 0)
        self._son_ekran_boyut = (1280, 720)

        self.async_yolo = None
        if not self.args.oracle and not self.args.no_yolo:
            if not torch.cuda.is_available():
                torch.set_num_threads(3)
            print(f"[YOLO] Model yukleniyor: {self.args.model} ...")
            self.model = YOLO(self.args.model)
            # Ilk kare JIT gecikmesini (7s sicramayi) onlemek icin on isinma
            self.model(np.zeros((720, 1280, 3), dtype=np.uint8), imgsz=self.args.imgsz, conf=self.args.conf, verbose=False)
            if not self.args.sync_yolo:
                self.async_yolo = AsenkronYoloAlgilayici(self.model, imgsz=self.args.imgsz, conf=self.args.conf)
                print("[YOLO] Model hazir (Asenkron 20+ FPS modu aktif).")
            else:
                print("[YOLO] Model hazir ve isindi (Senkron mod).")
        elif self.args.oracle:
            self.model = None
            print("[ORACLE MODU] Kahin baz yontem aktif (Gazebo GT hedef izdusumu kullaniliyor).")
        else:
            self.model = None
            print("[HIZLI MOD] --no-yolo aktif: Sadece 3B Konum + Kalman/PN gudumu calisacak (20 Hz).")

        # Konum Tabanli Gudum Bilesenleri (Normal Takip & Hibrit)
        self.kalman = HedefKalmanKestirici()
        self.pn_gudum = OrantiliSeyruseferGudum(ideal_mesafe_m=self.args.ideal_mesafe)
        self.donusturucu = None
        self.hedef_mavlink = (
            IkinciUcakMavlinkAlici(self.args.hedef_port)
            if self.args.hedef_kaynak == "mavlink"
            else None
        )
        self.son_wp_zamani = 0.0
        self.son_hedef_olcum_zamani = 0.0
        self.son_kalman_tahmin_zamani = None
        self.son_ham_pos = None
        self.son_gudum_ozet = None

        # Durum Yonetimi
        self.durum = "BASLANGIC"
        self.son_gorulme_zamani = None
        self.hedef_kayip_esigi = 1.5   # 1.5s sonra aramaya don
        self.komut_tutma_esigi = float(self.args.komut_tutma)  # Varsayilan 0.85s (P90 ~0.8-0.9s)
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
        self.pencere_adi = "Alpagut Avci Otonom Takip"

        # Gazebo Otomatik YOLO Veri Toplama (--veri-topla)
        self.veri_oturum_ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.veri_poz_sayisi = 0
        self.veri_neg_sayisi = 0
        self._son_veri_poz_t = None
        self._son_veri_neg_t = None
        self._son_veri_u = None
        self._son_veri_v = None
        self._son_veri_dist = None
        if self.args.veri_topla:
            self._veri_topla_hazirla()

    def _veri_topla_hazirla(self):
        img_dir = os.path.join(self.args.veri_dizini, "images")
        lbl_dir = os.path.join(self.args.veri_dizini, "labels")
        os.makedirs(img_dir, exist_ok=True)
        os.makedirs(lbl_dir, exist_ok=True)
        yaml_yolu = os.path.join(self.args.veri_dizini, "data.yaml")
        if not os.path.exists(yaml_yolu):
            with open(yaml_yolu, "w", encoding="utf-8") as yf:
                yf.write("path: .\ntrain: images\nval: images\nnc: 1\nnames: ['0']\n")
        print(f"[VERI TOPLA] Gazebo otomatik YOLO etiketleme aktif -> {self.args.veri_dizini}")

    def _veri_kaydet(self, frame, gt, fx, w, h, simdiki_zaman, frame_id):
        """OSD cizilmemis ham kameradan Gazebo GT tabanli YOLO pozitif/negatif karesi kaydeder."""
        if not self.args.veri_topla or self.durum == "KALKIS":
            return

        senaryo_temiz = "".join(c if c.isalnum() else "_" for c in str(self.args.senaryo))
        kok = f"gz_{senaryo_temiz}_{self.veri_oturum_ts}_{frame_id:06d}"
        img_dir = os.path.join(self.args.veri_dizini, "images")
        lbl_dir = os.path.join(self.args.veri_dizini, "labels")

        if gt["gt_in_fov"] == 1 and not np.isnan(gt["gt_proj_u"]) and not np.isnan(gt["gt_dist_m"]):
            dist = float(gt["gt_dist_m"])
            u = float(gt["gt_proj_u"])
            v = float(gt["gt_proj_v"])
            if not (8.0 <= dist <= 85.0 and 12.0 <= u <= (w - 12.0) and 12.0 <= v <= (h - 12.0)):
                return

            if self._son_veri_poz_t is not None:
                dt = simdiki_zaman - self._son_veri_poz_t
                if dt < 0.40:
                    return
                duv = math.hypot(u - self._son_veri_u, v - self._son_veri_v)
                ddist = abs(dist - self._son_veri_dist)
                if dt < 1.2 and duv < 22.0 and ddist < 2.0:
                    return

            bw_px = float(np.clip((KUKLA_KANAT_ACIKLIGI_M * fx) / dist * 1.12, 16.0, w * 0.42))
            bh_px = float(np.clip(bw_px * 0.65, 12.0, h * 0.35))
            x_c = float(np.clip(u / w, 0.0, 1.0))
            y_c = float(np.clip(v / h, 0.0, 1.0))
            bw_n = float(np.clip(bw_px / w, 0.005, 0.45))
            bh_n = float(np.clip(bh_px / h, 0.005, 0.40))

            cv2.imwrite(os.path.join(img_dir, f"{kok}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(os.path.join(lbl_dir, f"{kok}.txt"), "w", encoding="utf-8") as lf:
                lf.write(f"0 {x_c:.6f} {y_c:.6f} {bw_n:.6f} {bh_n:.6f}\n")

            self.veri_poz_sayisi += 1
            self._son_veri_poz_t = simdiki_zaman
            self._son_veri_u = u
            self._son_veri_v = v
            self._son_veri_dist = dist

        elif gt["gt_in_fov"] == 0 and not np.isnan(gt["avci_z"]):
            # Hedef kadraj disindayken pist/yol/ufuk icin bos etiketli zor negatif kare kaydet
            if self._son_veri_neg_t is not None and (simdiki_zaman - self._son_veri_neg_t) < 1.2:
                return
            if self.veri_neg_sayisi > max(20, int(self.veri_poz_sayisi * 0.35)):
                return

            cv2.imwrite(os.path.join(img_dir, f"{kok}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(os.path.join(lbl_dir, f"{kok}.txt"), "w", encoding="utf-8") as lf:
                pass
            self.veri_neg_sayisi += 1
            self._son_veri_neg_t = simdiki_zaman

    def _hata_derotasyon(self, hata_x, hata_y):
        """Ucak yatis (roll) yaptikca kamera donmesini telafi eder (dunya ufuk ekseni)"""
        if not self.args.derotate:
            return hata_x, hata_y
        phi = math.radians(self.otopilot.roll_deg)
        ex_w = hata_x * math.cos(phi) - hata_y * math.sin(phi)
        ey_w = hata_x * math.sin(phi) + hata_y * math.cos(phi)
        return ex_w, ey_w

    def _konum_gudumu_calistir(self, simdiki_zaman, gt, ekran_kilit_hazir: bool = False):
        """
        Normal Takip (3B Konum + Dogrusal Kalman Filtresi + Orantili Seyrusefer) calistirir.
        Avci ve hedef konumlarini yerel ENU duzleminde birlestirip ArduPlane GUIDED moda waypoint yollar.
        """
        if self.otopilot.lat == 0.0 or self.otopilot.lon == 0.0:
            return None

        if self.donusturucu is None:
            ref_e = float(gt["avci_x"]) if not np.isnan(gt["avci_x"]) else 0.0
            ref_n = float(gt["avci_y"]) if not np.isnan(gt["avci_y"]) else 0.0
            self.donusturucu = YerelKoordinatDonusturucu(
                ref_lat=self.otopilot.lat,
                ref_lon=self.otopilot.lon,
                ref_east_m=ref_e,
                ref_north_m=ref_n
            )

        # Gazebo RTF < 1 oldugundan sim_t kullanimi gercek hedef hizini korur (mavlink + gazebo ikisinde de)
        sim_t = gt.get("sim_t")
        kf_zaman = float(sim_t) if (sim_t is not None) else simdiki_zaman

        # Avci konum/hiz ve coklu hedef secimi (1 Hz yarisma telemetri hizinda)
        avci_vel = np.array([self.otopilot.vx_east, self.otopilot.vy_north, self.otopilot.vz_up], dtype=np.float64)
        olcum_periyodu = 1.0 / max(0.2, self.args.hedef_hz)

        if self.hedef_secici is not None and not np.isnan(gt["avci_x"]):
            if (kf_zaman - self.son_secim_zamani) >= olcum_periyodu or self.hedef_secici.secili_hedef is None:
                adaylar = self.gt_pose.aday_hedefleri_al()
                if adaylar:
                    avci_pos_sec = np.array([gt["avci_x"], gt["avci_y"], max(0.0, gt["avci_z"])], dtype=np.float64)
                    secili_ad, degisti, rapor = self.hedef_secici.degerlendir_ve_sec(
                        avci_pos_sec,
                        avci_vel,
                        adaylar,
                        kf_zaman,
                        aktif_kilit_s=self.aktif_kilit_s,
                    )
                    self.son_secim_zamani = kf_zaman
                    if degisti and secili_ad:
                        self.gt_pose.aktif_hedef_degistir(secili_ad)
                        gt_yeni = self.gt_pose.gercek_durum_al(img_w=1280, img_h=720, hfov_rad=KAMERA_HFOV_RAD)
                        gt.update(gt_yeni)
                        self.kalman.baslatildi = False
                        self.son_ham_pos = None
                        self.son_hedef_olcum_zamani = 0.0
                        self.aktif_kilit_baslangic_t = None
                        self.son_gecerli_kilit_t = None
                        self.aktif_kilit_s = 0.0
                        self.vurus_kayit_kilidi = False
                        sec_kayit = next((r for r in rapor if r["ad"] == secili_ad), None)
                        if sec_kayit:
                            print(
                                f"\n[HEDEF SECICI] Yeni Hedef: {secili_ad} | "
                                f"Mesafe:{sec_kayit['dist_m']:.1f}m | Burun:{sec_kayit['burun_deg']:.0f}* | "
                                f"Kuyruk:{sec_kayit['kuyruk_deg']:.0f}* | Skor:{sec_kayit['skor']:.1f}"
                            )

        # Kalman tahmin adimi
        if self.son_kalman_tahmin_zamani is not None:
            dt_kf = kf_zaman - self.son_kalman_tahmin_zamani
            if dt_kf >= 0.0:
                self.kalman.predict(dt_kf)
        self.son_kalman_tahmin_zamani = kf_zaman

        # Hedef konum/hiz kaynaklarini oku
        hedef_olcum_pos = None
        hedef_olcum_vel = None

        if self.args.hedef_kaynak == "mavlink" and self.hedef_mavlink is not None:
            self.hedef_mavlink.guncelle()
            if self.hedef_mavlink.lat is not None and self.hedef_mavlink.lat != 0.0:
                ax, ay = self.donusturucu.latlon_to_enu(self.otopilot.lat, self.otopilot.lon)
                avci_pos = np.array([ax, ay, self.otopilot.irtifa_agl], dtype=np.float64)
                tx, ty = self.donusturucu.latlon_to_enu(self.hedef_mavlink.lat, self.hedef_mavlink.lon)
                hedef_olcum_pos = np.array([tx, ty, self.hedef_mavlink.alt_agl], dtype=np.float64)
                hedef_olcum_vel = np.array([
                    self.hedef_mavlink.vx_east,
                    self.hedef_mavlink.vy_north,
                    self.hedef_mavlink.vz_up
                ], dtype=np.float64)
            else:
                return None
        else:
            if np.isnan(gt["avci_x"]) or np.isnan(gt["kukla_x"]):
                return None
            avci_pos = np.array([gt["avci_x"], gt["avci_y"], max(0.0, gt["avci_z"])], dtype=np.float64)
            hedef_olcum_pos = np.array([gt["kukla_x"], gt["kukla_y"], max(0.0, gt["kukla_z"])], dtype=np.float64)

        # Olcum guncelleme hiz siniri (orn: 1.0 Hz gercekci yarisma telemetrisi)
        olcum_periyodu = 1.0 / max(0.2, self.args.hedef_hz)
        if self.args.no_kalman:
            if (kf_zaman - self.son_hedef_olcum_zamani) >= olcum_periyodu or self.son_ham_pos is None:
                self.son_ham_pos = hedef_olcum_pos.copy()
                self.son_hedef_olcum_zamani = kf_zaman
            hedef_kestirim_pos = self.son_ham_pos
            hedef_kestirim_vel = np.zeros(3, dtype=np.float64)
        else:
            if (kf_zaman - self.son_hedef_olcum_zamani) >= olcum_periyodu or not self.kalman.baslatildi:
                self.kalman.update(hedef_olcum_pos, hedef_olcum_vel, t_now=kf_zaman)
                self.son_hedef_olcum_zamani = kf_zaman
            kf_state = self.kalman.state
            hedef_kestirim_pos = kf_state[0:3]
            hedef_kestirim_vel = kf_state[3:6]

        gudum = self.pn_gudum.hesapla(
            avci_pos,
            avci_vel,
            hedef_kestirim_pos,
            hedef_kestirim_vel,
            ekran_kilit_hazir=ekran_kilit_hazir,
        )
        self.son_gudum_ozet = gudum

        # ArduPlane GUIDED moda waypoint + hiz emri (2.5 Hz kararli guncelleme)
        if (simdiki_zaman - self.son_wp_zamani) >= 0.40:
            wp_lat, wp_lon = self.donusturucu.enu_to_latlon(gudum["wp_east"], gudum["wp_north"])
            # Baro kaymasi telafisi: ArduPilot alt_agl ile gercek irtifa farkini kapat
            delta_z = gudum["wp_alt"] - float(avci_pos[2])
            komut_alt = float(np.clip(
                self.otopilot.irtifa_agl + delta_z,
                self.pn_gudum.min_alt,
                self.pn_gudum.max_alt + 25.0,
            ))
            self.otopilot.guided_waypoint_gonder(wp_lat, wp_lon, komut_alt)
            self.otopilot.hiz_ayarla(gudum["onerilen_hiz"])
            self.son_wp_zamani = simdiki_zaman

        return gudum

    def baslat(self):
        self.otopilot.baglan()
        self.gt_pose.baslat()
        if self.hedef_mavlink is not None:
            self.hedef_mavlink.baglan()

        if not self.kamera.baslat():
            print("[HATA] Kamera baslatilamadi, cikiliyor.")
            return
        if self.async_yolo is not None:
            self.async_yolo.baslat()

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
            self.durum = "KALKIS"
            self.otopilot.takeoff_baslat(hedef_irtifa=self.args.target_alt)

        print("=" * 68)
        print("  ALPAGUT AVCI OTONOM TAKIP & LOGLAMA SISTEMI CANLI AKISTA")
        print(f"  Gudum: {self.args.gudum} | Senaryo: {self.args.senaryo} | Kaynak: {self.args.hedef_kaynak} ({self.args.hedef_hz} Hz)")
        print("  Cikis icin OpenCV penceresinde ESC veya Q tusuna basin.")
        print("=" * 68)

        self._takip_dongusu()

    def _fare_olayi(self, event, x, y, flags, param):
        w, h = self._son_ekran_boyut
        if event == cv2.EVENT_LBUTTONDOWN:
            if self.osd_btn is not None:
                bx1, by1, bx2, by2 = self.osd_btn
                if bx1 <= x <= bx2 and by1 <= y <= by2:
                    self.osd_acik = not self.osd_acik
                    return
            if self.radar_btn is not None:
                bx1, by1, bx2, by2 = self.radar_btn
                if bx1 <= x <= bx2 and by1 <= y <= by2:
                    self.radar_acik = not self.radar_acik
                    return
            if self.osd_kutu is not None and self.osd_pos is not None:
                kx1, ky1, kx2, ky2 = self.osd_kutu
                if kx1 <= x <= kx2 and ky1 <= y <= ky2:
                    self._suruklenen = "osd"
                    self._surukle_ofset = (x - self.osd_pos[0], y - self.osd_pos[1])
                    return
            if self.radar_kutu is not None and self.radar_pos is not None:
                kx1, ky1, kx2, ky2 = self.radar_kutu
                if kx1 <= x <= kx2 and ky1 <= y <= ky2:
                    self._suruklenen = "radar"
                    self._surukle_ofset = (x - self.radar_pos[0], y - self.radar_pos[1])
                    return
        elif event == cv2.EVENT_MOUSEMOVE:
            if self._suruklenen == "osd" and self.osd_pos is not None and self.osd_kutu is not None:
                kw = self.osd_kutu[2] - self.osd_kutu[0]
                kh = self.osd_kutu[3] - self.osd_kutu[1]
                nx = int(np.clip(x - self._surukle_ofset[0], 4, max(4, w - kw - 4)))
                ny = int(np.clip(y - self._surukle_ofset[1], 4, max(4, h - kh - 4)))
                self.osd_pos = [nx, ny]
            elif self._suruklenen == "radar" and self.radar_pos is not None and self.radar_kutu is not None:
                kw = self.radar_kutu[2] - self.radar_kutu[0]
                kh = self.radar_kutu[3] - self.radar_kutu[1]
                nx = int(np.clip(x - self._surukle_ofset[0], 4, max(4, w - kw - 4)))
                ny = int(np.clip(y - self._surukle_ofset[1], 4, max(4, h - kh - 4)))
                self.radar_pos = [nx, ny]
        elif event == cv2.EVENT_LBUTTONUP:
            self._suruklenen = None

    @staticmethod
    def _yari_saydam_kutu(frame, x1, y1, x2, y2, dolgu=(12, 16, 22), alpha=0.46, cerceve=None):
        h, w, _ = frame.shape
        cx1, cy1 = max(0, int(x1)), max(0, int(y1))
        cx2, cy2 = min(w, int(x2)), min(h, int(y2))
        if cx2 <= cx1 or cy2 <= cy1:
            return
        roi = frame[cy1:cy2, cx1:cx2]
        katman = np.empty_like(roi)
        katman[:] = dolgu
        cv2.addWeighted(katman, alpha, roi, 1.0 - alpha, 0.0, roi)
        if cerceve is not None:
            cv2.rectangle(frame, (cx1, cy1), (cx2 - 1, cy2 - 1), cerceve, 1)

    def _takip_dongusu(self):
        cv2.namedWindow(self.pencere_adi, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.pencere_adi, self.args.win_w, self.args.win_h)
        cv2.setMouseCallback(self.pencere_adi, self._fare_olayi)

        baslangic_t = time.time()
        frame_id = 0
        son_islenen_kare_zamani = None

        while self.calisiyor:
            self.otopilot.telemetri_guncelle()

            frame, kare_zamani = self.kamera.kare_al()
            if frame is None or kare_zamani == son_islenen_kare_zamani:
                cv2.waitKey(1)
                time.sleep(0.005)
                continue

            son_islenen_kare_zamani = kare_zamani
            loop_t0 = time.perf_counter()
            frame_id += 1
            h, w, _ = frame.shape
            ekran_cx, ekran_cy = w // 2, h // 2
            simdiki_zaman = time.time()
            frame_age_ms = (loop_t0 - kare_zamani) * 1000.0 if kare_zamani is not None else 0.0

            # Gazebo gercek konum (Ground Truth) verisini cek
            gt = self.gt_pose.gercek_durum_al(img_w=w, img_h=h, hfov_rad=KAMERA_HFOV_RAD)
            fx = w / (2.0 * math.tan(KAMERA_HFOV_RAD / 2.0))

            # -------------------------------------------------------------
            # ADIM 1: HEDEF TESPITI (YOLOv8 veya ORACLE GT BAZ YONTEM)
            # -------------------------------------------------------------
            t_inf0 = time.perf_counter()
            hedef_bulundu = False
            hedef_kutu = None
            hedef_cx, hedef_cy = None, None
            hedef_conf = 0.0
            est_dist_m = np.nan
            infer_ms = 0.0

            if self.args.oracle:
                if gt["gt_in_fov"] == 1 and not np.isnan(gt["gt_proj_u"]):
                    hedef_cx = int(round(gt["gt_proj_u"]))
                    hedef_cy = int(round(gt["gt_proj_v"]))
                    kutu_r = max(8, int(round((KUKLA_KANAT_ACIKLIGI_M * fx) / max(5.0, gt["gt_dist_m"]) / 2.0)))
                    hedef_kutu = (hedef_cx - kutu_r, hedef_cy - kutu_r // 2, hedef_cx + kutu_r, hedef_cy + kutu_r // 2)
                    hedef_conf = 1.0
                    hedef_bulundu = True
            elif self.async_yolo is not None:
                self.async_yolo.kare_gonder(frame)
                if self.args.coklu_hedef:
                    hedef_bulundu, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, infer_ms, self.son_tum_kutular = (
                        self.async_yolo.sonuc_al_coklu(hedef_u=gt["gt_proj_u"], hedef_v=gt["gt_proj_v"])
                    )
                else:
                    hedef_bulundu, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, infer_ms = self.async_yolo.sonuc_al()
                    self.son_tum_kutular = []
            elif self.model is not None:
                results = self.model(frame, imgsz=self.args.imgsz, conf=self.args.conf, verbose=False)
                if self.args.coklu_hedef:
                    self.son_tum_kutular = AsenkronYoloAlgilayici.tum_kutulari_suz(results, w, h)
                    hedef_bulundu, hedef_kutu, hedef_cx, hedef_cy, hedef_conf = AsenkronYoloAlgilayici.hedefe_gore_kutu_sec(
                        self.son_tum_kutular, hedef_u=gt["gt_proj_u"], hedef_v=gt["gt_proj_v"], sadece_eslesen=True
                    )
                else:
                    hedef_bulundu, hedef_kutu, hedef_cx, hedef_cy, hedef_conf = AsenkronYoloAlgilayici.kutu_suz(results, w, h)
                    self.son_tum_kutular = []
                infer_ms = (time.perf_counter() - t_inf0) * 1000.0
            else:
                self.son_tum_kutular = []
                infer_ms = 0.0

            if hedef_bulundu and hedef_kutu is not None:
                self.son_gorulme_zamani = simdiki_zaman
                self.son_hedef_cx = hedef_cx
                self.son_hedef_cy = hedef_cy
                self.son_hedef_kutu = hedef_kutu
                self.son_hedef_conf = hedef_conf
                bw = max(1, hedef_kutu[2] - hedef_kutu[0])
                est_dist_m = (KUKLA_KANAT_ACIKLIGI_M * fx) / float(bw)

            kayip_suresi = 999.0 if self.son_gorulme_zamani is None else (simdiki_zaman - self.son_gorulme_zamani)

            # Loglanacak anlik hata ve komut degiskenleri
            log_err_x = 0
            log_err_y = 0
            log_norm_x = 0.0
            log_norm_y = 0.0
            log_cmd_thrust = 0.0

            # -------------------------------------------------------------
            # ADIM 2: DURUM MAKINESI VE AERODINAMIK KONTROL YONETIMI
            # -------------------------------------------------------------
            if self.durum == "KALKIS":
                gz_kalkti = np.isnan(gt["avci_z"]) or (gt["avci_z"] >= 18.0)
                if self.otopilot.irtifa_agl >= 22.0 and self.otopilot.hava_hizi >= 8.0 and gz_kalkti:
                    print(f"\n[KALKIS TAMAMLANDI] Guvenli irtifaya ulasildi ({self.otopilot.irtifa_agl:.1f}m)!")
                    self.otopilot.mod_degistir('GUIDED')
                    if self.args.gudum == "konum_takip":
                        self.otopilot.guvenli_guided_parametreleri()
                        self.durum = "TAKIP_KONUM"
                        print("[OTOPILOT] NORMAL TAKIP (Kalman + Orantili Seyrusefer) devrede!\n")
                    elif self.args.gudum == "hibrit":
                        self.otopilot.guvenli_guided_parametreleri()
                        self.durum = "TAKIP" if hedef_bulundu else "TAKIP_KONUM"
                        print(f"[OTOPILOT] HIBRIT GUDUM baslatildi ({self.durum})!\n")
                    elif hedef_bulundu or (kayip_suresi <= self.komut_tutma_esigi):
                        self.durum = "TAKIP"
                        print("[OTOPILOT] Hedefe kilitlenildi! GUIDED Takip devrede.\n")
                    else:
                        self.durum = "ARAMA"
                        print("[OTOPILOT] Ucak GUIDED modunda. 360* ARAMA DEVRİYESİ baslatildi!\n")
                else:
                    if hedef_bulundu:
                        log_err_x = hedef_cx - ekran_cx
                        log_err_y = hedef_cy - ekran_cy
                        self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y
                        print(f"[KALKIS] Guvenli tirmanis ({self.otopilot.irtifa_agl:.1f}m / 22m) - Hedef tespit edildi (%{hedef_conf*100:.0f})", end='\r')
                    else:
                        print(f"[KALKIS] Guvenli tirmanis suruyor ({self.otopilot.irtifa_agl:.1f}m / 22m)...", end='\r')

            elif self.durum == "TAKIP_KONUM":
                # Hibrit modda hedef <=55m menzilde kamerayla yakalanirsa ince kamera PID takibine gec
                ref_mesafe = float(gt["gt_dist_m"]) if not np.isnan(gt["gt_dist_m"]) else (
                    float(self.son_gudum_ozet["mesafe_3d"]) if self.son_gudum_ozet is not None else np.nan
                )
                yakin_kilit = (np.isnan(ref_mesafe) or ref_mesafe <= 55.0)
                if self.args.gudum == "hibrit" and hedef_bulundu and yakin_kilit:
                    self.durum = "TAKIP"
                    self.pid_roll.reset()
                    self.pid_pitch.reset()
                    print(f"\n[HIBRIT -> KAMERA] Hedef menzilde ve kamerada (%{hedef_conf*100:.0f})! Ince PID takibe gecildi.")
                else:
                    irtifa_uyumlu = (
                        np.isnan(gt["avci_z"])
                        or np.isnan(gt["kukla_z"])
                        or abs(gt["kukla_z"] - gt["avci_z"]) <= 5.0
                    )
                    yolo_kilit_hazir = (
                        irtifa_uyumlu
                        and hedef_bulundu
                        and hedef_kutu is not None
                        and (hedef_kutu[2] - hedef_kutu[0]) >= (w * 0.05)
                        and abs(hedef_cx - ekran_cx) <= w * 0.25
                        and abs(hedef_cy - ekran_cy) <= h * 0.25
                    )
                    tekno_max_dist_m = KUKLA_KANAT_ACIKLIGI_M / (0.05 * 2.0 * math.tan(KAMERA_HFOV_RAD / 2.0))
                    gt_kilit_hazir = (
                        irtifa_uyumlu
                        and self.model is None
                        and not self.args.oracle
                        and gt["gt_in_fov"] == 1
                        and not np.isnan(gt["gt_dist_m"])
                        and gt["gt_dist_m"] <= tekno_max_dist_m
                        and not np.isnan(gt["gt_proj_u"])
                        and abs(gt["gt_proj_u"] - ekran_cx) <= w * 0.25
                        and abs(gt["gt_proj_v"] - ekran_cy) <= h * 0.25
                    )
                    ekran_kilit_hazir = yolo_kilit_hazir or gt_kilit_hazir

                    # Coklu hedef modunda <=0.45s kisa kopma toleransli 4.0s vurus sayaci
                    if self.hedef_secici is not None:
                        gercek_kilit_kosulu = (
                            ekran_kilit_hazir
                            and (np.isnan(gt["gt_dist_m"]) or gt["gt_dist_m"] <= 26.0)
                        )
                        kilit_t = float(gt["sim_t"]) if gt.get("sim_t") is not None else simdiki_zaman
                        if gercek_kilit_kosulu:
                            if self.aktif_kilit_baslangic_t is None:
                                self.aktif_kilit_baslangic_t = kilit_t
                            self.son_gecerli_kilit_t = kilit_t
                            self.aktif_kilit_s = max(0.0, kilit_t - self.aktif_kilit_baslangic_t)
                            if self.aktif_kilit_s >= 4.0 and not self.vurus_kayit_kilidi:
                                self.vurus_kayit_kilidi = True
                                self.toplam_vurus_sayisi += 1
                                print(f"\n[VURUS TAMAMLANDI! #{self.toplam_vurus_sayisi}] Hedef {self.gt_pose.hedef_model} 4.0s kesintisiz kilitlendi!")
                                if self.args.vurus_gecisi:
                                    self.hedef_secici.vurus_kaydet(self.gt_pose.hedef_model, kilit_t)
                        elif self.son_gecerli_kilit_t is not None and (kilit_t - self.son_gecerli_kilit_t) <= 0.45:
                            # Tek kare YOLO dalgalanmasinda sayaci koru (dondur)
                            pass
                        else:
                            self.aktif_kilit_baslangic_t = None
                            self.son_gecerli_kilit_t = None
                            self.aktif_kilit_s = 0.0

                    gudum = self._konum_gudumu_calistir(simdiki_zaman, gt, ekran_kilit_hazir=ekran_kilit_hazir)
                    # Eger kamera da goruyorsa (veya GT FOV icindeyse) piksel hatasini logla
                    if hedef_bulundu:
                        log_err_x = hedef_cx - ekran_cx
                        log_err_y = hedef_cy - ekran_cy
                        self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y
                    elif gt["gt_in_fov"] == 1 and not np.isnan(gt["gt_proj_u"]):
                        log_err_x = int(round(gt["gt_proj_u"] - ekran_cx))
                        log_err_y = int(round(gt["gt_proj_v"] - ekran_cy))
                        self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y
                    if gudum is not None:
                        print(f"[KONUM TAKIP] Mesafe:{gudum['mesafe_3d']:5.1f}m | Faz:{gudum.get('hiz_fazi', '-')} | Emir:{gudum['onerilen_hiz']:.1f}m/s | Hedef:{gudum.get('hedef_hiz_est', 0.0):.1f}m/s | Alt:{self.otopilot.irtifa_agl:.1f}m", end='\r')
                    else:
                        print(f"[KONUM TAKIP] Hedef konum verisi bekleniyor... Alt:{self.otopilot.irtifa_agl:.1f}m", end='\r')

            elif self.durum == "STATIK_TEST":
                if hedef_bulundu:
                    log_err_x = hedef_cx - ekran_cx
                    log_err_y = hedef_cy - ekran_cy
                    self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y
                    print(f"[STATIK TEST] Hedef (%{hedef_conf*100:.0f}) | Hata X:{log_err_x:+4d} Y:{log_err_y:+4d} | GT:{gt['gt_dist_m']:.1f}m", end='\r')
                else:
                    self.anlik_hata_x, self.anlik_hata_y = 0, 0
                    print("[STATIK TEST] Hedef araniyor (Kamera devrede)...", end='\r')

            elif self.durum == "YER_TAKSI":
                if hedef_bulundu:
                    log_err_x = hedef_cx - ekran_cx
                    log_err_y = hedef_cy - ekran_cy
                    self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y
                    log_norm_x = log_err_x / float(ekran_cx)
                    rudder_delta = self.pid_rudder.update(log_norm_x, simdiki_zaman)
                    rudder_pwm = int(np.clip(1500 + rudder_delta, 1200, 1800))
                    self.otopilot.rc_override_gonder(
                        roll_pwm=1500, pitch_pwm=1500,
                        throttle_pwm=int(self.args.ground_pwm),
                        rudder_pwm=rudder_pwm
                    )
                    print(f"[YER TAKSI] Hedef Takipte (Hata:{log_err_x:+4d} -> Rudder:{rudder_pwm})", end='\r')
                else:
                    self.otopilot.rc_override_gonder(
                        roll_pwm=1500, pitch_pwm=1500,
                        throttle_pwm=int(self.args.ground_pwm),
                        rudder_pwm=1500
                    )
                    print("[YER TAKSI] Duz taksi yapiliyor (Hedef araniyor)...", end='\r')

            elif self.durum == "TAKIP":
                if hedef_bulundu:
                    log_err_x = hedef_cx - ekran_cx
                    log_err_y = hedef_cy - ekran_cy
                    self.anlik_hata_x, self.anlik_hata_y = log_err_x, log_err_y

                    eff_ex, eff_ey = self._hata_derotasyon(log_err_x, log_err_y)
                    log_norm_x = eff_ex / float(ekran_cx)
                    log_norm_y = eff_ey / float(ekran_cy)

                    cmd_roll = self.pid_roll.update(log_norm_x, simdiki_zaman)
                    cmd_pitch = -self.pid_pitch.update(log_norm_y, simdiki_zaman)
                    if self.otopilot.irtifa_agl < 22.0:
                        cmd_pitch = max(cmd_pitch, math.radians(4.0))
                    self.anlik_cmd_roll = cmd_roll
                    self.anlik_cmd_pitch = cmd_pitch
                    ref_takip_m = gt["gt_dist_m"] if not np.isnan(gt["gt_dist_m"]) else est_dist_m
                    if np.isnan(ref_takip_m) or ref_takip_m > 28.0:
                        log_cmd_thrust = max(float(self.args.cruise_thrust), 0.72)
                    elif ref_takip_m > 21.0:
                        log_cmd_thrust = max(float(self.args.cruise_thrust), 0.63)
                    else:
                        log_cmd_thrust = min(float(self.args.cruise_thrust), 0.56)

                    self.otopilot.attitude_gonder(
                        roll_rad=cmd_roll,
                        pitch_rad=cmd_pitch,
                        thrust=log_cmd_thrust
                    )
                    print(f"[TAKIP] Hata(X:{log_err_x:+4d}, Y:{log_err_y:+4d}) -> Roll:{math.degrees(cmd_roll):+5.1f}° Pitch:{math.degrees(cmd_pitch):+5.1f}° | GT:{gt['gt_dist_m']:.1f}m", end='\r')
                else:
                    if kayip_suresi <= self.komut_tutma_esigi:
                        self.durum = "KOMUT_TUTMA"
                        log_cmd_thrust = float(self.args.cruise_thrust)
                        self.otopilot.attitude_gonder(
                            roll_rad=self.anlik_cmd_roll,
                            pitch_rad=self.anlik_cmd_pitch,
                            thrust=log_cmd_thrust
                        )
                        print(f"[KOMUT TUTMA] Son komut korunuyor ({kayip_suresi:.2f}s) -> Roll:{math.degrees(self.anlik_cmd_roll):+5.1f}°", end='\r')
                    else:
                        if self.args.gudum == "hibrit":
                            self.durum = "TAKIP_KONUM"
                            self.pid_roll.reset()
                            self.pid_pitch.reset()
                            print("\n[HIBRIT -> KONUM] Hedef kameradan cikti, Kalman + PN yaklasma moduna gecildi.")
                        else:
                            self.durum = "ARAMA"
                            self.pid_roll.reset()
                            self.pid_pitch.reset()
                            self.son_hedef_kutu = None

            elif self.durum == "KOMUT_TUTMA":
                if hedef_bulundu:
                    self.durum = "TAKIP"
                    print(f"\n[HEDEF YAKALANDI] Hedef tekrar goruldu (%{hedef_conf*100:.0f})! Takibe devam ediliyor.")
                elif kayip_suresi <= self.komut_tutma_esigi:
                    log_cmd_thrust = float(self.args.cruise_thrust)
                    self.otopilot.attitude_gonder(
                        roll_rad=self.anlik_cmd_roll,
                        pitch_rad=self.anlik_cmd_pitch,
                        thrust=log_cmd_thrust
                    )
                    print(f"[KOMUT TUTMA] Korunan manevra -> Roll:{math.degrees(self.anlik_cmd_roll):+5.1f}° ({kayip_suresi:.2f}s)", end='\r')
                else:
                    if self.args.gudum == "hibrit":
                        self.durum = "TAKIP_KONUM"
                        self.pid_roll.reset()
                        self.pid_pitch.reset()
                        print("\n[HIBRIT -> KONUM] Komut tutma bitti, Kalman + PN konum takibine donuldu.")
                    else:
                        self.durum = "ARAMA"
                        self.pid_roll.reset()
                        self.pid_pitch.reset()
                        self.son_hedef_kutu = None
                        print("\n[HEDEF KAYBEDILDI] 360* Aktif Arama Devriyesine donuluyor...")

            elif self.durum == "ARAMA":
                if hedef_bulundu:
                    self.durum = "TAKIP"
                    self.pid_roll.reset()
                    self.pid_pitch.reset()
                    print(f"\n[HEDEF BULUNDU] Kukla tespit edildi (%{hedef_conf*100:.0f})! GUIDED Takip Devrede!")
                else:
                    search_roll = math.radians(16.0)
                    search_pitch = math.radians(1.0)
                    self.anlik_cmd_roll = search_roll
                    self.anlik_cmd_pitch = search_pitch
                    log_cmd_thrust = float(self.args.cruise_thrust)
                    self.otopilot.attitude_gonder(
                        roll_rad=search_roll,
                        pitch_rad=search_pitch,
                        thrust=log_cmd_thrust
                    )
                    print(f"[ARAMA] 360* Devriye Taraniyor... Roll:+16.0° | Alt:{self.otopilot.irtifa_agl:.1f}m | GT:{gt['gt_dist_m']:.1f}m", end='\r')

            # -------------------------------------------------------------
            # ADIM 3: LOG KAYDI (Bolum 2 a-d + Uctan Uca Gecikme)
            # -------------------------------------------------------------
            total_loop_ms = (time.perf_counter() - loop_t0) * 1000.0
            bbox_x1, bbox_y1, bbox_x2, bbox_y2 = hedef_kutu if hedef_kutu is not None else (-1, -1, -1, -1)
            bbox_w = (bbox_x2 - bbox_x1) if hedef_kutu is not None else 0
            bbox_h = (bbox_y2 - bbox_y1) if hedef_kutu is not None else 0

            self.loglayici.kaydet({
                "timestamp": f"{simdiki_zaman:.6f}",
                "elapsed_s": f"{simdiki_zaman - baslangic_t:.3f}",
                "frame_id": frame_id,
                "durum": self.durum,
                "otopilot_mod": self.otopilot.aktif_mod,
                "det_var": 1 if hedef_bulundu else 0,
                "det_conf": f"{hedef_conf:.4f}",
                "bbox_x1": bbox_x1, "bbox_y1": bbox_y1, "bbox_x2": bbox_x2, "bbox_y2": bbox_y2,
                "det_cx": hedef_cx if hedef_cx is not None else -1,
                "det_cy": hedef_cy if hedef_cy is not None else -1,
                "bbox_w": bbox_w, "bbox_h": bbox_h,
                "err_x": log_err_x, "err_y": log_err_y,
                "norm_err_x": f"{log_norm_x:.4f}", "norm_err_y": f"{log_norm_y:.4f}",
                "cmd_roll_deg": f"{math.degrees(self.anlik_cmd_roll):.2f}",
                "cmd_pitch_deg": f"{math.degrees(self.anlik_cmd_pitch):.2f}",
                "cmd_thrust": f"{log_cmd_thrust:.2f}",
                "uav_lat": f"{self.otopilot.lat:.7f}", "uav_lon": f"{self.otopilot.lon:.7f}",
                "uav_alt_agl": f"{self.otopilot.irtifa_agl:.2f}",
                "uav_alt_asl": f"{self.otopilot.irtifa_asl:.2f}",
                "uav_airspeed": f"{self.otopilot.hava_hizi:.2f}",
                "uav_heading_deg": f"{self.otopilot.pusula:.1f}",
                "uav_roll_deg": f"{self.otopilot.roll_deg:.2f}",
                "uav_pitch_deg": f"{self.otopilot.pitch_deg:.2f}",
                "uav_yaw_deg": f"{self.otopilot.yaw_deg:.2f}",
                "gz_avci_x": f"{gt['avci_x']:.3f}" if not np.isnan(gt['avci_x']) else "",
                "gz_avci_y": f"{gt['avci_y']:.3f}" if not np.isnan(gt['avci_y']) else "",
                "gz_avci_z": f"{gt['avci_z']:.3f}" if not np.isnan(gt['avci_z']) else "",
                "gz_kukla_x": f"{gt['kukla_x']:.3f}" if not np.isnan(gt['kukla_x']) else "",
                "gz_kukla_y": f"{gt['kukla_y']:.3f}" if not np.isnan(gt['kukla_y']) else "",
                "gz_kukla_z": f"{gt['kukla_z']:.3f}" if not np.isnan(gt['kukla_z']) else "",
                "gt_dist_m": f"{gt['gt_dist_m']:.2f}" if not np.isnan(gt['gt_dist_m']) else "",
                "gt_az_deg": f"{gt['gt_az_deg']:.2f}" if not np.isnan(gt['gt_az_deg']) else "",
                "gt_el_deg": f"{gt['gt_el_deg']:.2f}" if not np.isnan(gt['gt_el_deg']) else "",
                "gt_proj_u": f"{gt['gt_proj_u']:.1f}" if not np.isnan(gt['gt_proj_u']) else "",
                "gt_proj_v": f"{gt['gt_proj_v']:.1f}" if not np.isnan(gt['gt_proj_v']) else "",
                "gt_in_fov": gt["gt_in_fov"],
                "est_dist_m": f"{est_dist_m:.2f}" if not np.isnan(est_dist_m) else "",
                "frame_age_ms": f"{frame_age_ms:.2f}",
                "infer_ms": f"{infer_ms:.2f}",
                "total_loop_ms": f"{total_loop_ms:.2f}"
            })

            # -------------------------------------------------------------
            # ADIM 4: HAM VERI KAYDI VE OSD / NISANGAH CIZIMI
            # -------------------------------------------------------------
            self._veri_kaydet(frame, gt, fx, w, h, simdiki_zaman, frame_id)
            self._ekran_ciz(frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy, gt, infer_ms)
            cv2.imshow(self.pencere_adi, frame)

            if self.taktik_harita is not None:
                avci_p_2d = np.array([gt["avci_x"], gt["avci_y"], gt["avci_z"]], dtype=np.float64)
                avci_yaw_enu = math.radians(90.0 - float(self.otopilot.pusula))
                tuval_2d = self.taktik_harita.kare_olustur(
                    avci_pos=avci_p_2d,
                    avci_yaw_rad=avci_yaw_enu,
                    hedefler=self.gt_pose.aday_hedefleri_al(),
                    aktif_hedef_adi=self.gt_pose.hedef_model,
                    rapor=(self.hedef_secici.son_rapor if self.hedef_secici is not None else None),
                    gudum_ozet=self.son_gudum_ozet,
                    durum=self.durum,
                    aktif_kilit_s=self.aktif_kilit_s,
                    toplam_vurus=self.toplam_vurus_sayisi,
                    hfov_rad=KAMERA_HFOV_RAD,
                )
                self.taktik_harita.goster(tuval_2d)

            tus = cv2.waitKey(1) & 0xFF
            if tus == ord('h') or tus == ord('H'):
                yeni_durum = not (self.osd_acik or self.radar_acik)
                self.osd_acik = yeni_durum
                self.radar_acik = yeni_durum
            elif tus == ord('q') or tus == 27:
                print("\n[BILGI] Cikis tusuna basildi.")
                self.calisiyor = False
                break

        self.kapat()

    def _ekran_ciz(self, frame, hedef_kutu, hedef_cx, hedef_cy, hedef_conf, ekran_cx, ekran_cy, gt_or_dist=np.nan, infer_ms=0.0):
        # Geriye uyumluluk: float mesafe veya gt dict kabul et
        if isinstance(gt_or_dist, dict):
            gt_dist_m = gt_or_dist.get("gt_dist_m", np.nan)
            gt_in_fov = gt_or_dist.get("gt_in_fov", 0)
            gt_u = gt_or_dist.get("gt_proj_u", np.nan)
            gt_v = gt_or_dist.get("gt_proj_v", np.nan)
        else:
            gt_dist_m = gt_or_dist
            gt_in_fov = 0
            gt_u = gt_v = np.nan

        # Merkez Nisangahi ve TEKNOFEST Hedef Vurus Alani (%50x%50)
        h, w, _ = frame.shape
        vx1, vy1 = int(w * 0.25), int(h * 0.25)
        vx2, vy2 = int(w * 0.75), int(h * 0.75)
        cv2.rectangle(frame, (vx1, vy1), (vx2, vy2), (80, 140, 80), 1)
        cv2.circle(frame, (ekran_cx, ekran_cy), 8, (0, 255, 0), 2)
        cv2.line(frame, (ekran_cx - 20, ekran_cy), (ekran_cx + 20, ekran_cy), (0, 255, 0), 1)
        cv2.line(frame, (ekran_cx, ekran_cy - 20), (ekran_cx, ekran_cy + 20), (0, 255, 0), 1)

        # YOLO tespit etmediginde bile Gazebo GT konumunu ince marker olarak goster
        if hedef_kutu is None and gt_in_fov == 1 and not np.isnan(gt_u) and not np.isnan(gt_v):
            gu, gv = int(round(gt_u)), int(round(gt_v))
            cv2.drawMarker(frame, (gu, gv), (0, 220, 0), cv2.MARKER_DIAMOND, 14, 2)
            cv2.putText(frame, "GT", (gu + 10, gv - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1)

        # Coklu hedef modunda diger tespit edilen aday YOLO kutularini ince turuncu goster
        if self.args.coklu_hedef and self.son_tum_kutular:
            for item in self.son_tum_kutular:
                akutu, acx, acy, aconf = item
                if hedef_kutu is not None and akutu == hedef_kutu:
                    continue
                ax1, ay1, ax2, ay2 = akutu
                cv2.rectangle(frame, (ax1, ay1), (ax2, ay2), (0, 180, 255), 1)
                cv2.putText(frame, f"ADAY %{aconf*100:.0f}", (ax1, max(16, ay1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 180, 255), 1)

        # Hedef Kutusu
        cizilecek_kutu = hedef_kutu if hedef_kutu is not None else (self.son_hedef_kutu if self.durum == "KOMUT_TUTMA" else None)
        cizilecek_cx = hedef_cx if hedef_cx is not None else (self.son_hedef_cx if self.durum == "KOMUT_TUTMA" else None)
        cizilecek_cy = hedef_cy if hedef_cy is not None else (self.son_hedef_cy if self.durum == "KOMUT_TUTMA" else None)

        if cizilecek_kutu is not None and cizilecek_cx is not None:
            x1, y1, x2, y2 = cizilecek_kutu
            kutu_renk = (0, 0, 255) if self.durum != "KOMUT_TUTMA" else (0, 255, 255)
            cv2.rectangle(frame, (x1, y1), (x2, y2), kutu_renk, 2)
            cv2.circle(frame, (cizilecek_cx, cizilecek_cy), 5, kutu_renk, -1)
            cv2.line(frame, (ekran_cx, ekran_cy), (cizilecek_cx, cizilecek_cy), (255, 0, 0), 2)

            hedef_etiket_ek = f" [{self.gt_pose.hedef_model}]" if self.args.coklu_hedef else ""
            etiket = f"HEDEF %{hedef_conf*100:.0f}{hedef_etiket_ek}" if self.durum != "KOMUT_TUTMA" else "KOMUT TUTMA"
            cv2.putText(frame, etiket, (x1, max(20, y1 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, kutu_renk, 2)

        self._son_ekran_boyut = (w, h)

        # Coklu hedef aktifse sag-alt (baslangic) Filo Hedef Radari paneli (yari-saydam, suruklenebilir, tikla ac/kapa)
        if self.hedef_secici is not None and self.hedef_secici.son_rapor:
            rapor = self.hedef_secici.son_rapor[:6]
            if self.radar_acik:
                r_w = 340
                r_h = 34 + len(rapor) * 19 + (22 if self.aktif_kilit_s > 0.05 else 6)
                if self.radar_pos is None:
                    self.radar_pos = [w - r_w - 10, h - r_h - 10]
                rx1 = int(np.clip(self.radar_pos[0], 4, max(4, w - r_w - 4)))
                ry1 = int(np.clip(self.radar_pos[1], 4, max(4, h - r_h - 4)))
                self.radar_pos = [rx1, ry1]
                rx2, ry2 = rx1 + r_w, ry1 + r_h
                self.radar_kutu = (rx1, ry1, rx2, ry2)
                self.radar_btn = (rx2 - 32, ry1 + 2, rx2 - 2, ry1 + 24)

                self._yari_saydam_kutu(frame, rx1, ry1, rx2, ry2, dolgu=(10, 15, 22), alpha=0.45, cerceve=(70, 130, 180))
                cv2.putText(
                    frame,
                    f"RADAR ({len(self.hedef_secici.son_rapor)} IHA) | V:{self.toplam_vurus_sayisi}",
                    (rx1 + 10, ry1 + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.47, (0, 220, 255), 1,
                )
                cv2.rectangle(frame, (self.radar_btn[0], self.radar_btn[1]), (self.radar_btn[2], self.radar_btn[3]), (80, 120, 160), 1)
                cv2.putText(frame, "[-]", (self.radar_btn[0] + 4, self.radar_btn[1] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)

                for idx, r in enumerate(rapor):
                    yy = ry1 + 40 + idx * 19
                    aktif_mi = (r["ad"] == self.hedef_secici.secili_hedef)
                    satir_renk = (0, 255, 110) if aktif_mi else ((155, 155, 155) if r["sogutmada"] else (225, 225, 225))
                    durum_ek = "TAKIP" if aktif_mi else (f"VUR:{r['vurus']}" if r["vurus"] > 0 else f"A:{r['burun_deg']:3.0f}*")
                    satir = f"{'*' if aktif_mi else ' '} {r['ad']:7s} {r['dist_m']:5.0f}m S:{r['skor']:4.0f} {durum_ek}"
                    cv2.putText(frame, satir, (rx1 + 10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.41, satir_renk, 1)
                if self.aktif_kilit_s > 0.05:
                    kilit_yuzde = min(100, int((self.aktif_kilit_s / 4.0) * 100))
                    cv2.putText(
                        frame,
                        f"KILIT: {self.aktif_kilit_s:.1f}s / 4.0s (%{kilit_yuzde})",
                        (rx1 + 10, ry2 - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 255), 1,
                    )
            else:
                pill_w, pill_h = 155, 26
                if self.radar_pos is None:
                    self.radar_pos = [w - pill_w - 10, h - pill_h - 10]
                rx1 = int(np.clip(self.radar_pos[0], 4, max(4, w - pill_w - 4)))
                ry1 = int(np.clip(self.radar_pos[1], 4, max(4, h - pill_h - 4)))
                rx2, ry2 = rx1 + pill_w, ry1 + pill_h
                self.radar_kutu = (rx1, ry1, rx2, ry2)
                self.radar_btn = (rx1, ry1, rx2, ry2)
                self._yari_saydam_kutu(frame, rx1, ry1, rx2, ry2, dolgu=(10, 15, 22), alpha=0.50, cerceve=(70, 130, 180))
                cv2.putText(frame, f"[+] RADAR | V:{self.toplam_vurus_sayisi}", (rx1 + 8, ry1 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 220, 255), 1)
        else:
            self.radar_kutu = None
            self.radar_btn = None

        # Bilgi Paneli (OSD) — baslangicta alt-sol (cimen ustu), yari-saydam, tikla ac/kapa + surukle
        if self.durum in ["TAKIP", "TAKIP_KONUM"]:
            renk = (0, 255, 0)
        elif self.durum in ["KOMUT_TUTMA", "STATIK_TEST"]:
            renk = (0, 255, 255)
        elif self.durum == "KALKIS":
            renk = (255, 140, 40)
        elif self.durum == "YER_TAKSI":
            renk = (255, 200, 0)
        else:
            renk = (0, 165, 255)

        if self.osd_acik:
            ow, oh = 385, 178
            if self.osd_pos is None:
                self.osd_pos = [10, h - oh - 10]
            ox1 = int(np.clip(self.osd_pos[0], 4, max(4, w - ow - 4)))
            oy1 = int(np.clip(self.osd_pos[1], 4, max(4, h - oh - 4)))
            self.osd_pos = [ox1, oy1]
            ox2, oy2 = ox1 + ow, oy1 + oh
            self.osd_kutu = (ox1, oy1, ox2, oy2)
            self.osd_btn = (ox2 - 32, oy1 + 2, ox2 - 2, oy1 + 24)

            self._yari_saydam_kutu(frame, ox1, oy1, ox2, oy2, dolgu=(10, 14, 20), alpha=0.45, cerceve=(80, 110, 140))
            cv2.rectangle(frame, (self.osd_btn[0], self.osd_btn[1]), (self.osd_btn[2], self.osd_btn[3]), (90, 120, 150), 1)
            cv2.putText(frame, "[-]", (self.osd_btn[0] + 4, self.osd_btn[1] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)

            cv2.putText(frame, f"MOD: {self.durum}", (ox1 + 10, oy1 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.60, renk, 2)
            cv2.putText(frame, f"Otopilot: {self.otopilot.aktif_mod} | Gecikme: {infer_ms:.1f}ms", (ox1 + 10, oy1 + 48), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1)
            cv2.putText(frame, f"Irtifa: {self.otopilot.irtifa_agl:.1f}m | Hiz: {self.otopilot.hava_hizi:.1f}m/s", (ox1 + 10, oy1 + 71), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1)
            gt_str = f"{gt_dist_m:.1f}m" if not np.isnan(gt_dist_m) else "---"
            cv2.putText(frame, f"Pusula: {int(self.otopilot.pusula)}* | GT Mesafe: {gt_str}", (ox1 + 10, oy1 + 94), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1)

            if self.durum == "TAKIP_KONUM":
                go = self.son_gudum_ozet
                if go is not None:
                    cv2.putText(frame, f"Faz: {go.get('hiz_fazi', '-')} | HedefHiz: {go.get('hedef_hiz_est', 0.0):.1f}m/s", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
                    cv2.putText(frame, f"Emir: {go['onerilen_hiz']:.1f}m/s | Hedef Alt: {go['wp_alt']:.1f}m", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, renk, 1)
                else:
                    cv2.putText(frame, "Kalman Kestirici Hedef Bekliyor...", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (180, 180, 180), 1)
                    cv2.putText(frame, "GUIDED Konum Gudumu", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, renk, 1)
            elif self.durum in ["TAKIP", "KOMUT_TUTMA"]:
                cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
                cv2.putText(frame, f"Roll {math.degrees(self.anlik_cmd_roll):+5.1f}* | Pitch {math.degrees(self.anlik_cmd_pitch):+5.1f}*", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, renk, 1)
            elif self.durum == "STATIK_TEST":
                cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
                durum_metin = f"HEDEF KILITLI (%{hedef_conf*100:.0f})" if hedef_kutu is not None else "HEDEF ARANIYOR"
                cv2.putText(frame, f"Statik Test: {durum_metin}", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1)
            elif self.durum == "YER_TAKSI":
                cv2.putText(frame, f"Piksel Hata: ({self.anlik_hata_x:+4d}, {self.anlik_hata_y:+4d})", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
                cv2.putText(frame, "Pistte Taksi Takibi", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 255, 255), 1)
            elif self.durum == "KALKIS":
                cv2.putText(frame, f"Kalkis: {self.otopilot.irtifa_agl:.1f}m / 22.0m", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1)
                durum_not = "Hedef Kilitli (Tirmanis)" if hedef_kutu is not None else "Pistten havalaniliyor..."
                cv2.putText(frame, durum_not, (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (180, 180, 180), 1)
            else:
                cv2.putText(frame, "360* GOKYUZU TARANIYOR", (ox1 + 10, oy1 + 117), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (180, 180, 180), 1)
                cv2.putText(frame, f"Arama Roll: {math.degrees(self.anlik_cmd_roll):+5.1f}*", (ox1 + 10, oy1 + 140), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 165, 255), 1)

            cv2.putText(frame, f"{self.args.senaryo} ({self.loglayici.satir_sayisi}) | H:Gizle / Surukle", (ox1 + 10, oy1 + 164), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (160, 220, 160), 1)
        else:
            pill_w, pill_h = 200, 26
            if self.osd_pos is None:
                self.osd_pos = [10, h - pill_h - 10]
            ox1 = int(np.clip(self.osd_pos[0], 4, max(4, w - pill_w - 4)))
            oy1 = int(np.clip(self.osd_pos[1], 4, max(4, h - pill_h - 4)))
            ox2, oy2 = ox1 + pill_w, oy1 + pill_h
            self.osd_kutu = (ox1, oy1, ox2, oy2)
            self.osd_btn = (ox1, oy1, ox2, oy2)
            gt_str = f"{gt_dist_m:.0f}m" if not np.isnan(gt_dist_m) else "---"
            self._yari_saydam_kutu(frame, ox1, oy1, ox2, oy2, dolgu=(10, 14, 20), alpha=0.50, cerceve=(80, 110, 140))
            cv2.putText(frame, f"[+] HUD | {self.durum[:7]} {gt_str}", (ox1 + 8, oy1 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.44, renk, 1)

    def kapat(self):
        print("\n[KAPATILIYOR] Sistem guvenle sonlandiriliyor...")
        if self.async_yolo is not None:
            self.async_yolo.durdur()
        if self.otopilot.master is not None and self.otopilot.arspd_type == 0 and self.otopilot.son_ayarlanan_gaz is not None:
            self.otopilot.master.mav.param_set_send(
                self.otopilot.master.target_system,
                self.otopilot.master.target_component,
                b'TRIM_THROTTLE', float(self.otopilot.baz_trim_throttle), mavutil.mavlink.MAV_PARAM_TYPE_REAL32
            )
        if self.args.ground_test:
            self.otopilot.rc_override_gonder(roll_pwm=1500, pitch_pwm=1500, throttle_pwm=1000, rudder_pwm=1500)
        self.loglayici.kapat()
        if self.args.veri_topla:
            print(f"[VERI TOPLA] Toplam {self.veri_poz_sayisi} pozitif + {self.veri_neg_sayisi} negatif kare kaydedildi -> {self.args.veri_dizini}")
        cv2.destroyAllWindows()
        print("[KAPATILDI] Sonlandirildi.")


# ==============================================================================
# 6. ARGUMANLAR VE BASLANGIC
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(description="Alpagut Avci Otonom Hedef Takip ve Loglama Sistemi")
    parser.add_argument('--connection', type=str, default='udp:127.0.0.1:14551', help='PyMAVLink portu')
    parser.add_argument('--camera-topic', type=str, default='/camera', help='Gazebo kamera topic')
    parser.add_argument('--model', type=str, default='best.pt', help='YOLOv8 model dosyasi')
    parser.add_argument('--conf', type=float, default=0.14, help='YOLO guven esigi')
    parser.add_argument('--imgsz', type=int, default=640, help='YOLO cikarim boyutu')
    parser.add_argument('--target-alt', type=float, default=32.0, help='Kalkis irtifasi (metre AGL)')
    parser.add_argument('--cruise-thrust', type=float, default=0.60, help='Seyir gazi (0.0 - 1.0)')
    parser.add_argument('--ground-pwm', type=int, default=1650, help='Yer taksi gazi PWM')

    # Gudum Mimarisi ve Hedef Kaynagi
    parser.add_argument('--gudum', type=str, default='konum_takip',
                        choices=['konum_takip', 'goruntu_pid', 'hibrit'],
                        help="Gudum stratejisi: 'konum_takip' (Varsayilan: Kalman+PN Normal Takip), 'goruntu_pid', 'hibrit'")
    parser.add_argument('--hedef-kaynak', type=str, default='gazebo',
                        choices=['gazebo', 'mavlink'],
                        help="Konum takibinde hedef veri kaynagi: 'gazebo' (kukla) veya 'mavlink' (2. SITL)")
    parser.add_argument('--hedef-port', type=str, default='udp:127.0.0.1:14561',
                        help='2. ucak MAVLink portu (--hedef-kaynak mavlink icin)')
    parser.add_argument('--hedef-model', type=str, default=None,
                        help='Gazebo GT hedef model adi (otomatik: mavlink->mini_talon_vtail_2, gazebo->kukla)')
    parser.add_argument('--coklu-hedef', action='store_true',
                        help='Gazebo icindeki tum rakip IHA adaylarini dinleyip en uygun hedefi otomatik secer')
    parser.add_argument('--hedef-prefix', type=str, default='kukla',
                        help='Coklu hedef seciminde aday model isim oneki (varsayilan: kukla)')
    parser.add_argument('--vurus-gecisi', action='store_true',
                        help='Bir hedefte 4.0s kilit tamamlaninca sogutup siradaki en uygun hedefe gecer')
    parser.add_argument('--taktik-harita', action='store_true',
                        help='2B usten gorunus (Mission Planner benzeri) canli taktik radar penceresi acar')
    parser.add_argument('--hedef-hz', type=float, default=1.0,
                        help='Konum guncelleme frekansi Hz (Varsayilan: 1.0 Hz gercekci yarisma telemetrisi)')
    parser.add_argument('--ideal-mesafe', type=float, default=17.0,
                        help='Konum takibinde hedeflenen kuyruk takip mesafesi (TEKNOFEST <=20.9m vurus alani icin ~17m)')
    parser.add_argument('--no-yolo', action='store_true',
                        help='YOLOv8 cikarimini kapatir (konum_takip modunda 20 Hz tam hizli ucus icin)')
    parser.add_argument('--sync-yolo', action='store_true',
                        help='YOLO cikarimini ana dongude senkron (bloklamali) calistirir')

    # Senaryo ve Loglama Meta Parametreleri
    parser.add_argument('--senaryo', type=str, default='hipodrom', help='Ucus senaryosu adi (hipodrom, kacis, rastgele, statik)')
    parser.add_argument('--ruzgar', type=str, default='yok', help='Ruzgar profili etiketi (or: yok, hafif_5ms)')
    parser.add_argument('--derotate', action='store_true', help='Yatis acisina gore piksel hatasi derotasyonunu aktif eder')
    parser.add_argument('--oracle', action='store_true', help='Kahin baz yontem: YOLO yerine Gazebo GT izdusumunu kullanir')
    parser.add_argument('--no-kalman', action='store_true', help='Ablasyon: Kalman tahmini yerine ham 1 Hz konumu kullanir')
    parser.add_argument('--komut-tutma', type=float, default=0.85, help='Ablasyon: Komut tutma suresi (sn), 0.0=kapali')

    # Pencere Boyutlandirma
    parser.add_argument('--win-w', type=int, default=800, help='Kamera pencere genisligi (piksel)')
    parser.add_argument('--win-h', type=int, default=450, help='Kamera pencere yuksekligi (piksel)')

    # Test modlari
    parser.add_argument('--ground-test', action='store_true', help='Pistte yer taksi testi')
    parser.add_argument('--static-test', action='store_true', help='Statik kamera/kilitlenme testi')
    parser.add_argument('--veri-topla', action='store_true', help='Ham kameradan otomatik YOLO pozitif/negatif veri seti kaydeder')
    parser.add_argument('--veri-dizini', type=str, default='gazebo_veriseti', help='Toplanan YOLO veri seti klasoru')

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
