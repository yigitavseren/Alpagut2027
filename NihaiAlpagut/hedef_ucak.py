#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - 2. Gercek ArduPlane Hedef Ucak (mini_talon_vtail_2) Devriye Kontrolcusu

Kukla yerine tam 6-DOF ArduPlane aerodinamigine sahip 2. Mini Talon SITL (-I1, port 9012)
ucagini otonom kaldirir ve gercekci hipodrom / daire rotasinda ucurur.
"""

import time
import math
import argparse
from pymavlink import mavutil
from gudum_kontrol import YerelKoordinatDonusturucu


def rota_olustur(mode: str, target_alt: float):
    """Pist merkezli yerel ENU (east, north, alt) devriye noktalari uretir."""
    if mode == "daire":
        noktalar = []
        for deg in range(0, 360, 60):
            rad = math.radians(deg)
            noktalar.append((80.0 + 130.0 * math.cos(rad), 240.0 + 130.0 * math.sin(rad), target_alt))
        return noktalar
    # Hipodrom: gercekci uzun bacak + yumusak 180 derece donusler
    return [
        (20.0, 360.0, target_alt),
        (160.0, 360.0, target_alt),
        (160.0, 60.0, target_alt),
        (20.0, 60.0, target_alt),
    ]


class IkinciUcakOtopilot:
    def __init__(self, conn_str: str, target_alt: float = 45.0, mode: str = "hipodrom", trim_throttle: float = 56.0):
        self.conn_str = conn_str
        self.target_alt = target_alt
        self.mode = mode
        self.trim_throttle = float(trim_throttle)
        self.master = None

        self.lat = 0.0
        self.lon = 0.0
        self.alt_agl = 0.0
        self.airspeed = 0.0
        self.aktif_mod = "BILINMIYOR"
        self.ekf_hazir = False
        self.donusturucu = None

    def baglan(self):
        print(f"[HEDEF-2] Baglanti kuruluyor: {self.conn_str} ...")
        self.master = mavutil.mavlink_connection(self.conn_str, source_system=253)
        self.master.wait_heartbeat()
        print(f"[HEDEF-2] Baglandi! Sistem ID: {self.master.target_system}")

        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            10,
            1,
        )

        for _ in range(300):
            self.telemetri_guncelle()
            if (
                self.aktif_mod not in ("BILINMIYOR", "INITIALISING")
                and self.lat != 0.0
                and self.ekf_hazir
            ):
                break
            time.sleep(0.1)

        self.donusturucu = YerelKoordinatDonusturucu(
            ref_lat=self.lat,
            ref_lon=self.lon,
            ref_east_m=20.0,
            ref_north_m=0.0,
        )
        print(f"[HEDEF-2] Hazir! Mod: {self.aktif_mod} | EKF:{'OK' if self.ekf_hazir else 'BEKLEDI'}")

    def telemetri_guncelle(self):
        if self.master is None:
            return
        while True:
            msg = self.master.recv_match(
                type=["VFR_HUD", "HEARTBEAT", "GLOBAL_POSITION_INT", "EKF_STATUS_REPORT"],
                blocking=False,
            )
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "VFR_HUD":
                self.airspeed = float(msg.airspeed)
            elif mtype == "GLOBAL_POSITION_INT":
                self.lat = msg.lat / 1e7
                self.lon = msg.lon / 1e7
                self.alt_agl = max(0.0, msg.relative_alt / 1000.0)
            elif mtype == "HEARTBEAT":
                cm = msg.custom_mode
                for mod_adi, no in self.master.mode_mapping().items():
                    if no == cm:
                        self.aktif_mod = mod_adi
                        break
            elif mtype == "EKF_STATUS_REPORT":
                fl = int(msg.flags)
                if (fl & 0x3F) == 0x3F and (fl & 0x80) == 0:
                    self.ekf_hazir = True

    def mod_degistir(self, yeni_mod: str, timeout: float = 6.0):
        mode_id = self.master.mode_mapping()[yeni_mod]
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.telemetri_guncelle()
            if self.aktif_mod == yeni_mod:
                return True
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id,
            )
            time.sleep(0.2)
        return False

    def guided_param_ayarla(self):
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b"LIM_ROLL_CD", 3800, mavutil.mavlink.MAV_PARAM_TYPE_INT32,
        )
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b"NAVL1_PERIOD", 13.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        # Kukla benzeri gercekci ~15-16 m/s seyir hizi (avcinin 20-22 m/s yetisebilmesi icin)
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b"TRIM_THROTTLE", float(self.trim_throttle), mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )

    def kalkis_yap(self):
        self.telemetri_guncelle()
        if self.alt_agl >= 22.0 and self.airspeed >= 8.0:
            print(f"[HEDEF-2] Zaten havada ({self.alt_agl:.1f}m), dogrudan GUIDED rotaya geciliyor.")
            self.mod_degistir("GUIDED")
            self.guided_param_ayarla()
            return

        print(f"[HEDEF-2] TAKEOFF baslatiliyor (Hedef: {self.target_alt:.1f}m)...")
        self.mod_degistir("TAKEOFF")
        time.sleep(0.3)
        for _ in range(15):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1, 21196, 0, 0, 0, 0, 0,
            )
            time.sleep(0.2)
            self.telemetri_guncelle()
            if self.master.motors_armed():
                break

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0,
            float(self.target_alt),
        )

        while True:
            self.telemetri_guncelle()
            if self.alt_agl >= 24.0 and self.airspeed >= 8.0:
                break
            print(f"[HEDEF-2 KALKIS] Irtifa: {self.alt_agl:4.1f}m | Hiz: {self.airspeed:4.1f}m/s", end="\r")
            time.sleep(0.25)

        print(f"\n[HEDEF-2] Guvenli irtifa ({self.alt_agl:.1f}m), GUIDED {self.mode.upper()} rotasi aktif!")
        self.mod_degistir("GUIDED")
        self.guided_param_ayarla()

    def wp_gonder(self, east_m: float, north_m: float, alt_m: float):
        lat, lon = self.donusturucu.enu_to_latlon(east_m, north_m)
        self.master.mav.mission_item_int_send(
            self.master.target_system,
            self.master.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, 0, 0, 0, 0, 0,
            int(lat * 1e7), int(lon * 1e7), float(alt_m),
        )

    def calistir(self):
        self.baglan()
        self.kalkis_yap()
        rota = rota_olustur(self.mode, self.target_alt)
        idx = 0
        son_wp_t = 0.0
        try:
            while True:
                self.telemetri_guncelle()
                ax, ay = self.donusturucu.latlon_to_enu(self.lat, self.lon)
                tx, ty, tz = rota[idx]
                kalan = math.hypot(tx - ax, ty - ay)
                if kalan <= 45.0:
                    idx = (idx + 1) % len(rota)
                    tx, ty, tz = rota[idx]

                if (time.time() - son_wp_t) >= 0.5:
                    self.wp_gonder(tx, ty, tz)
                    son_wp_t = time.time()

                print(f"[HEDEF-2 {self.mode.upper()}] WP:{idx+1}/{len(rota)} Kalan:{kalan:5.1f}m | Alt:{self.alt_agl:4.1f}m | Hiz:{self.airspeed:4.1f}m/s", end="\r")
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n[HEDEF-2] Durduruldu.")


def main():
    parser = argparse.ArgumentParser(description="2. Gercek ArduPlane (mini_talon_vtail_2) Devriye Kontrolcusu")
    parser.add_argument("--connection", type=str, default="udp:127.0.0.1:14562", help="2. ucak SITL MAVLink portu")
    parser.add_argument("--alt", type=float, default=45.0, help="Devriye irtifasi (metre AGL)")
    parser.add_argument("--mode", type=str, default="hipodrom", choices=["hipodrom", "daire"], help="Devriye rotasi")
    parser.add_argument("--trim-throttle", type=float, default=56.0, help="2. ucak seyir gazi %% (AIRSPEED_CRUISE ~15-16 m/s)")
    args = parser.parse_args()

    ucak = IkinciUcakOtopilot(conn_str=args.connection, target_alt=args.alt, mode=args.mode, trim_throttle=args.trim_throttle)
    ucak.calistir()


if __name__ == "__main__":
    main()
