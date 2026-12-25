#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - Otonom Kukla Hedef Ucus Simulatoru (kukla_otonom.py)

Gazebo /world/runway/pose/info topic'inden kuklanin gercek (RTF bagimsiz) 3B konumunu
ve simulasyon saatini okuyarak hedef irtifaya tam ulasir ve belirlenen senaryoda ucar:
  --mode hipodrom (Varsayilan): Pist ustunde kapali devriye rotasinda ucar.
  --mode kacis: Ani S-manevralari, irtifa degisimleri ve keskin kirilmalarla kacar (saha sinirli).
  --mode rastgele: Tekrarlanabilir seed ile rastgele donusler ve irtifa degisimleri yapar.
  --mode oncu: Avcinin tam onunden ucar, S-manevralari yapar.
  --mode daire: Pist ustunde sabit yaricapli daire cizer.
  --mode yer: Yerde dururken sag-sol salinimi yapar (statik test).
"""

import sys
import time
import math
import random
import threading
import argparse

try:
    from gz.transport13 import Node
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.pose_v_pb2 import Pose_V
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.twist_pb2 import Twist
        from gz.msgs9.pose_v_pb2 import Pose_V
    except ImportError:
        print("[HATA] Gazebo Transport kutuphanesi bulunamadi!")
        sys.exit(1)


class OtonomKukla:
    def __init__(self, mode='hipodrom', cruise_speed=14.0, target_alt=44.0, seed=42, model_name="kukla", patrol_center=(0.0, 180.0)):
        self.mode = mode
        self.cruise_speed = cruise_speed
        self.target_alt = target_alt
        self.model_name = model_name
        self.patrol_center = patrol_center
        self.rng = random.Random(seed)

        self.node = Node()
        self.yayin = self.node.advertise(f"/model/{self.model_name}/cmd_vel", Twist)
        self.node.subscribe(Pose_V, "/world/runway/pose/info", self._pose_callback)
        self.node.subscribe(Pose_V, "/world/runway/dynamic_pose/info", self._pose_callback)
        time.sleep(0.5)

        self.kilit = threading.Lock()
        self.gercek_pose_var = False
        self.sim_zamani = None
        self.mevcut_irtifa = 1.5
        self.est_x = 0.0
        self.est_y = 10.0
        self.est_yaw = math.pi / 2.0  # Baslangic +Y (Kuzey, pist ekseni)

        self.simulasyon_baslangic = time.time()
        self.calisiyor = True

    def _pose_callback(self, msg):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == self.model_name:
                qw, qx, qy, qz = p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z
                siny_cosp = 2.0 * (qw * qz + qx * qy)
                cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                with self.kilit:
                    self.est_x = float(p.position.x)
                    self.est_y = float(p.position.y)
                    self.mevcut_irtifa = float(p.position.z)
                    self.est_yaw = yaw
                    if sim_t > 0.0:
                        self.sim_zamani = sim_t
                    self.gercek_pose_var = True
                break

    def _durum_oku(self):
        with self.kilit:
            return self.gercek_pose_var, self.sim_zamani, self.est_x, self.est_y, self.mevcut_irtifa, self.est_yaw

    def _saha_koruma_yaw(self, cur_x, cur_y, cur_yaw, max_yaricap=220.0):
        """Kuklanin pist merkezinden (0, 180) cok uzaklasmasini onlemek icin merkeze donduren yaw orani"""
        merkez_x, merkez_y = 0.0, 180.0
        dx = merkez_x - cur_x
        dy = merkez_y - cur_y
        mesafe = math.hypot(dx, dy)
        if mesafe <= max_yaricap:
            return None
        hedef_yaw = math.atan2(dy, dx)
        fark = math.atan2(math.sin(hedef_yaw - cur_yaw), math.cos(hedef_yaw - cur_yaw))
        return 0.28 if fark >= 0 else -0.28

    def calistir(self):
        print("=" * 68)
        print("   ALPAGUT OTONOM KUKLA HEDEF MOTORU DEVREDE (GERCEK IRTIFA KONTROLLU)")
        print(f"   Secilen Mod: {self.mode.upper()}")
        print(f"   Seyir Hizi: {self.cruise_speed:.1f} m/s | Hedef Irtifa: {self.target_alt:.1f}m")
        print("   Durdurmak icin: CTRL+C")
        print("=" * 68)

        dt = 0.05
        turn_rate = 0.22
        turn_duration = math.pi / turn_rate   # ~14.28s sim suresi (180 deg)
        straight_duration = 16.0              # 16s duz ucus (~176m bacak)
        loop_period = (straight_duration + turn_duration) * 2

        tirmanis_tamamlandi = False
        devriye_baslangic_sim = None
        devriye_baslangic_wall = None

        rastgele_son_degisim = -10.0
        rastgele_yaw = 0.0
        rastgele_hedef_z = self.target_alt

        try:
            while self.calisiyor:
                pose_ok, sim_t, cur_x, cur_y, cur_z, cur_yaw = self._durum_oku()
                wall_t = time.time() - self.simulasyon_baslangic
                aktif_t = sim_t if (pose_ok and sim_t is not None) else wall_t
                msg = Twist()

                # ORTAK ASAMA: GERCEK Z IRTIFASINA KADAR DUZ TIRMANIS
                if not tirmanis_tamamlandi and self.mode in ['hipodrom', 'kacis', 'rastgele', 'daire', 'oncu']:
                    if cur_z < (self.target_alt - 1.0):
                        climb_rate = 3.0
                        msg.linear.x = self.cruise_speed
                        msg.linear.z = climb_rate
                        msg.angular.z = 0.0
                        if not pose_ok:
                            with self.kilit:
                                self.mevcut_irtifa += climb_rate * dt * 0.35
                        print(f"[KUKLA TIRMANIS] t_sim={aktif_t:5.1f}s | Irtifa: {cur_z:4.1f}m / {self.target_alt:.1f}m", end='\r')
                        self.yayin.publish(msg)
                        time.sleep(dt)
                        continue
                    else:
                        tirmanis_tamamlandi = True
                        devriye_baslangic_sim = aktif_t
                        devriye_baslangic_wall = time.time()
                        print(f"\n[KUKLA BILGI] Hedef irtifaya ({cur_z:.1f}m) ulasildi! {self.mode.upper()} devriyesi basladi.")

                t_flight = (aktif_t - devriye_baslangic_sim) if devriye_baslangic_sim is not None else 0.0

                # Irtifa tutma yardimcisi
                vz_hold = float(max(-2.5, min(2.5, (self.target_alt - cur_z) * 0.8)))

                # MOD 1: HIPODROM (RACETRACK) DEVRİYESİ
                if self.mode == 'hipodrom':
                    t_patrol = t_flight % loop_period
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = vz_hold

                    if t_patrol < straight_duration:
                        msg.angular.z = 0.0
                        durum = f"BACAK 1 (Duz Hat, {straight_duration - t_patrol:.1f}s)"
                    elif t_patrol < straight_duration + turn_duration:
                        msg.angular.z = -turn_rate
                        kalan_donus = (straight_duration + turn_duration) - t_patrol
                        durum = f"180* DONUS (Saga, {kalan_donus:.1f}s)"
                    elif t_patrol < (straight_duration * 2) + turn_duration:
                        msg.angular.z = 0.0
                        kalan_duz = ((straight_duration * 2) + turn_duration) - t_patrol
                        durum = f"BACAK 2 (Duz Hat, {kalan_duz:.1f}s)"
                    else:
                        msg.angular.z = turn_rate
                        kalan_donus = loop_period - t_patrol
                        durum = f"180* DONUS (Sola, {kalan_donus:.1f}s)"

                    print(f"[KUKLA HIPODROM] t_sim={aktif_t:5.1f}s | {durum} | Z: {cur_z:.1f}m", end='\r')

                # MOD 2: KACIS SENARYOSU
                elif self.mode == 'kacis':
                    koruma_yaw = self._saha_koruma_yaw(cur_x, cur_y, cur_yaw, max_yaricap=200.0)
                    msg.linear.x = self.cruise_speed

                    if koruma_yaw is not None:
                        msg.angular.z = koruma_yaw
                        durum = "SAHA MERKEZINE DONUS"
                    else:
                        msg.angular.z = 0.28 * math.sin(t_flight * 0.55) + 0.12 * math.cos(t_flight * 1.15)
                        durum = f"KACIS KIRILMASI (Yaw: {msg.angular.z:+.2f})"

                    hedef_z = self.target_alt + 6.0 * math.sin(t_flight * 0.45)
                    msg.linear.z = float(max(-2.2, min(2.2, (hedef_z - cur_z) * 0.8)))
                    print(f"[KUKLA KACIS] t_sim={aktif_t:5.1f}s | {durum} | Z: {cur_z:.1f}m", end='\r')

                # MOD 3: RASTGELE DONUSLER SENARYOSU
                elif self.mode == 'rastgele':
                    if t_flight - rastgele_son_degisim >= 4.0:
                        rastgele_son_degisim = t_flight
                        rastgele_yaw = self.rng.uniform(-0.28, 0.28)
                        rastgele_hedef_z = self.rng.uniform(max(24.0, self.target_alt - 7.0), self.target_alt + 7.0)

                    koruma_yaw = self._saha_koruma_yaw(cur_x, cur_y, cur_yaw, max_yaricap=210.0)
                    msg.linear.x = self.cruise_speed
                    msg.angular.z = koruma_yaw if koruma_yaw is not None else rastgele_yaw
                    msg.linear.z = float(max(-2.0, min(2.0, (rastgele_hedef_z - cur_z) * 0.7)))
                    print(f"[KUKLA RASTGELE] t_sim={aktif_t:5.1f}s | Yaw:{msg.angular.z:+.2f} | Z: {cur_z:.1f}m", end='\r')

                # MOD 4: ONCU
                elif self.mode == 'oncu':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = vz_hold
                    msg.angular.z = 0.16 * math.sin(t_flight * 0.35)
                    print(f"[KUKLA ONCU] t_sim={aktif_t:5.1f}s | Yaw:{msg.angular.z:+.2f} | Z: {cur_z:.1f}m", end='\r')

                # MOD 5: DAIRE
                elif self.mode == 'daire':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = vz_hold
                    msg.angular.z = 0.12
                    print(f"[KUKLA DAIRE] t_sim={aktif_t:5.1f}s | Z: {cur_z:.1f}m", end='\r')

                # MOD 6: YER SALINIMI (STATIK TEST)
                elif self.mode == 'yer':
                    msg.linear.x = 0.0
                    msg.linear.y = 2.5 * math.sin(wall_t * 0.8)
                    msg.linear.z = 0.0
                    yon = "SAGA" if msg.linear.y < 0 else "SOLA"
                    print(f"[YER SALINIMI] t={wall_t:5.1f}s | Kukla {yon} kayiyor (Vy: {msg.linear.y:+.2f} m/s)", end='\r')

                self.yayin.publish(msg)
                time.sleep(dt)

        except KeyboardInterrupt:
            print("\n[DURDURULDU] Kukla durduruluyor...")
            stop_msg = Twist()
            self.yayin.publish(stop_msg)


class SuruKuklaYonetici:
    """Tek bir Gazebo Node uzerinden birden fazla kukla hedef ucagini (kukla, kukla_2..kukla_N) es zamanli ucurur."""

    SURU_PROFILLERI = [
        {"name": "kukla",   "mode": "hipodrom", "speed": 14.0, "alt": 44.0, "cx": 0.0,   "cy": 180.0, "turn": 0.22,  "phase": 0.0,  "seed": 11},
        {"name": "kukla_2", "mode": "daire",    "speed": 13.4, "alt": 39.0, "cx": -75.0, "cy": 190.0, "turn": 0.14,  "phase": 5.0,  "seed": 22},
        {"name": "kukla_3", "mode": "daire",    "speed": 14.3, "alt": 42.0, "cx": 75.0,  "cy": 200.0, "turn": -0.13, "phase": 12.0, "seed": 33},
        {"name": "kukla_4", "mode": "hipodrom", "speed": 13.8, "alt": 46.0, "cx": 0.0,   "cy": 265.0, "turn": 0.20,  "phase": 18.0, "seed": 44},
        {"name": "kukla_5", "mode": "kacis",    "speed": 14.8, "alt": 40.0, "cx": 40.0,  "cy": 250.0, "turn": 0.24,  "phase": 0.0,  "seed": 55},
        {"name": "kukla_6", "mode": "rastgele", "speed": 14.5, "alt": 48.0, "cx": -40.0, "cy": 290.0, "turn": 0.22,  "phase": 0.0,  "seed": 101},
    ]

    def __init__(self, adet=6):
        self.profiller = self.SURU_PROFILLERI[:max(1, min(adet, len(self.SURU_PROFILLERI)))]
        self.node = Node()
        self.yayinlar = {p["name"]: self.node.advertise(f"/model/{p['name']}/cmd_vel", Twist) for p in self.profiller}
        self.kilit = threading.Lock()
        self.pozlar = {p["name"]: {"ok": False, "x": 0.0, "y": 10.0, "z": p["alt"], "yaw": math.pi / 2.0} for p in self.profiller}
        self.sim_zamani = None
        self.node.subscribe(Pose_V, "/world/runway/pose/info", self._pose_cb)
        self.node.subscribe(Pose_V, "/world/runway/dynamic_pose/info", self._pose_cb)
        time.sleep(0.5)
        self.calisiyor = True
        self.baslangic_wall = time.time()

    def _pose_cb(self, msg):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        guncel = {}
        for p in msg.pose:
            if p.name in self.pozlar:
                qw, qx, qy, qz = p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z
                siny_cosp = 2.0 * (qw * qz + qx * qy)
                cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                guncel[p.name] = (float(p.position.x), float(p.position.y), float(p.position.z), yaw)
        if guncel or sim_t > 0.0:
            with self.kilit:
                for ad, (px, py, pz, yaw) in guncel.items():
                    self.pozlar[ad].update({"ok": True, "x": px, "y": py, "z": pz, "yaw": yaw})
                if sim_t > 0.0:
                    self.sim_zamani = sim_t

    @staticmethod
    def _saha_koruma(cx, cy, cur_x, cur_y, cur_yaw, max_r=190.0):
        dx = cx - cur_x
        dy = cy - cur_y
        if math.hypot(dx, dy) <= max_r:
            return None
        hedef_yaw = math.atan2(dy, dx)
        fark = math.atan2(math.sin(hedef_yaw - cur_yaw), math.cos(hedef_yaw - cur_yaw))
        return 0.28 if fark >= 0 else -0.28

    def calistir(self):
        print("=" * 72)
        print(f"   ALPAGUT SURU KUKLA YONETICISI DEVREDE ({len(self.profiller)} HEDEF UCAK)")
        for pr in self.profiller:
            print(f"   - {pr['name']:8s} | Mod: {pr['mode']:8s} | Hiz: {pr['speed']:.1f} m/s | Alt: {pr['alt']:.0f}m")
        print("   Durdurmak icin: CTRL+C")
        print("=" * 72)

        dt = 0.05
        durumlar = {}
        for pr in self.profiller:
            durumlar[pr["name"]] = {
                "tirmanis": False,
                "baslangic_t": None,
                "rng": random.Random(pr["seed"]),
                "son_rast_t": -10.0,
                "rast_yaw": 0.0,
                "rast_alt": pr["alt"],
            }

        try:
            while self.calisiyor:
                with self.kilit:
                    sim_t = self.sim_zamani
                    snap = {k: dict(v) for k, v in self.pozlar.items()}
                aktif_t = sim_t if sim_t is not None else (time.time() - self.baslangic_wall)

                ozet = []
                for pr in self.profiller:
                    ad = pr["name"]
                    st = snap[ad]
                    d = durumlar[ad]
                    cur_x, cur_y, cur_z, cur_yaw = st["x"], st["y"], st["z"], st["yaw"]
                    msg = Twist()

                    if not d["tirmanis"]:
                        if cur_z < (pr["alt"] - 1.0):
                            msg.linear.x = pr["speed"]
                            msg.linear.z = 3.0
                            msg.angular.z = 0.0
                            self.yayinlar[ad].publish(msg)
                            ozet.append(f"{ad}:{cur_z:.0f}m")
                            continue
                        d["tirmanis"] = True
                        d["baslangic_t"] = aktif_t

                    t_f = max(0.0, aktif_t - (d["baslangic_t"] or aktif_t)) + pr["phase"]
                    koruma = self._saha_koruma(pr["cx"], pr["cy"], cur_x, cur_y, cur_yaw, max_r=185.0)
                    msg.linear.x = pr["speed"]
                    vz = float(max(-2.4, min(2.4, (pr["alt"] - cur_z) * 0.8)))

                    if koruma is not None:
                        msg.angular.z = koruma
                        msg.linear.z = vz
                    elif pr["mode"] == "hipodrom":
                        turn_rate = abs(pr["turn"])
                        turn_dur = math.pi / turn_rate
                        str_dur = 15.0
                        per = (str_dur + turn_dur) * 2.0
                        tp = t_f % per
                        if tp < str_dur:
                            msg.angular.z = 0.0
                        elif tp < str_dur + turn_dur:
                            msg.angular.z = -turn_rate
                        elif tp < str_dur * 2.0 + turn_dur:
                            msg.angular.z = 0.0
                        else:
                            msg.angular.z = turn_rate
                        msg.linear.z = vz
                    elif pr["mode"] == "daire":
                        msg.angular.z = pr["turn"]
                        msg.linear.z = vz
                    elif pr["mode"] == "kacis":
                        msg.angular.z = 0.26 * math.sin(t_f * 0.50) + 0.10 * math.cos(t_f * 1.1)
                        hedef_z = pr["alt"] + 4.5 * math.sin(t_f * 0.40)
                        msg.linear.z = float(max(-2.0, min(2.0, (hedef_z - cur_z) * 0.8)))
                    else:  # rastgele
                        if t_f - d["son_rast_t"] >= 4.0:
                            d["son_rast_t"] = t_f
                            d["rast_yaw"] = d["rng"].uniform(-0.26, 0.26)
                            d["rast_alt"] = d["rng"].uniform(max(30.0, pr["alt"] - 5.0), pr["alt"] + 5.0)
                        msg.angular.z = d["rast_yaw"]
                        msg.linear.z = float(max(-2.0, min(2.0, (d["rast_alt"] - cur_z) * 0.7)))

                    self.yayinlar[ad].publish(msg)
                    ozet.append(f"{ad}:{cur_z:.0f}m")

                print(f"[SURU t={aktif_t:5.1f}s] " + " | ".join(ozet), end='\r')
                time.sleep(dt)
        except KeyboardInterrupt:
            print("\n[DURDURULDU] Suru kuklalar durduruluyor...")
            stop = Twist()
            for pub in self.yayinlar.values():
                pub.publish(stop)


def main():
    parser = argparse.ArgumentParser(description="Alpagut Otonom Kukla Hedef Simulatoru")
    parser.add_argument('--mode', type=str, default='hipodrom',
                        choices=['hipodrom', 'kacis', 'rastgele', 'oncu', 'daire', 'yer'],
                        help="Ucus modu: 'hipodrom' (Varsayilan), 'kacis', 'rastgele', 'oncu', 'daire', 'yer'")
    parser.add_argument('--speed', type=float, default=14.0, help="Seyir ucus hizi (m/s)")
    parser.add_argument('--alt', type=float, default=44.0, help="Hedef irtifa (metre)")
    parser.add_argument('--seed', type=int, default=42, help="Rastgele senaryo tekrarlanabilirlik seed degeri")
    parser.add_argument('--model', type=str, default='kukla', help="Tekil ucus icin Gazebo hedef model adi")
    parser.add_argument('--suru', type=int, default=1, help="Es zamanli ucurulacak kukla sayisi (1=tekil, 2..6=suru)")

    args = parser.parse_args()

    if args.suru > 1:
        yonetici = SuruKuklaYonetici(adet=args.suru)
        yonetici.calistir()
    else:
        kukla = OtonomKukla(mode=args.mode, cruise_speed=args.speed, target_alt=args.alt, seed=args.seed, model_name=args.model)
        kukla.calistir()


if __name__ == "__main__":
    main()
