#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - Otonom Kukla Hedef Ucus Simulatoru (kukla_otonom.py)

Kuklayi pist cevresinde farkli test senaryolarina gore otonom ucurur:
  --mode hipodrom (Varsayilan): Pist ustunde 200m x 80m kapali dongude devriye atar.
  --mode kacis: Ani S-manevralari, irtifa degisimleri ve keskin kirilmalarla kacar (saha sinirli).
  --mode rastgele: Tekrarlanabilir seed ile rastgele donusler ve irtifa degisimleri yapar (saha sinirli).
  --mode oncu: Avcinin tam onunden ucar, 32m'de S-manevralari yapar.
  --mode daire: Pist ustunde sabit yaricapli daire cizer.
  --mode yer: Yerde dururken sag-sol salinimi yapar (statik test).
"""

import sys
import time
import math
import random
import argparse

try:
    from gz.transport13 import Node
    from gz.msgs10.twist_pb2 import Twist
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.twist_pb2 import Twist
    except ImportError:
        print("[HATA] Gazebo Transport kutuphanesi bulunamadi!")
        sys.exit(1)


class OtonomKukla:
    def __init__(self, mode='hipodrom', cruise_speed=10.5, target_alt=32.0, seed=42):
        self.mode = mode
        self.cruise_speed = cruise_speed
        self.target_alt = target_alt
        self.rng = random.Random(seed)

        self.node = Node()
        self.yayin = self.node.advertise("/model/kukla/cmd_vel", Twist)
        time.sleep(0.5)

        self.simulasyon_baslangic = time.time()
        self.mevcut_irtifa = 1.5
        self.calisiyor = True

        # Rastgele / Kacis modlari icin dahili kinematik konum tahmini (saha siniri korumasi icin)
        self.est_x = 0.0
        self.est_y = 10.0
        self.est_yaw = math.pi / 2.0  # Baslangic +Y (Kuzey, pist ekseni)

    def _saha_koruma_yaw(self, max_yaricap=220.0):
        """Kuklanin pist merkezinden (0, 120) cok uzaklasmasini onlemek icin merkeze donduren yaw orani"""
        merkez_x, merkez_y = 0.0, 120.0
        dx = merkez_x - self.est_x
        dy = merkez_y - self.est_y
        mesafe = math.hypot(dx, dy)
        if mesafe <= max_yaricap:
            return None
        hedef_yaw = math.atan2(dy, dx)
        fark = math.atan2(math.sin(hedef_yaw - self.est_yaw), math.cos(hedef_yaw - self.est_yaw))
        return 0.30 if fark >= 0 else -0.30

    def calistir(self):
        print("=" * 68)
        print("   ALPAGUT OTONOM KUKLA HEDEF MOTORU DEVREDE")
        print(f"   Secilen Mod: {self.mode.upper()}")
        print(f"   Seyir Hizi: {self.cruise_speed:.1f} m/s | Hedef Irtifa: {self.target_alt:.1f}m")
        if self.mode == 'hipodrom':
            print("   Rota: Pist Uzerinde Kapali Hipodrom Devriyesi")
        elif self.mode == 'kacis':
            print("   Rota: Otonom Kacis Senaryosu (S-kirilma + Irtifa + Saha Siniri)")
        elif self.mode == 'rastgele':
            print("   Rota: Rastgele Donus Senaryosu (Tekrarlanabilir Seed + Saha Siniri)")
        elif self.mode == 'oncu':
            print("   Rota: Avci Kalkis Koridorunda Oncu Ucus ve S-Manevrasi")
        elif self.mode == 'daire':
            print("   Rota: Saha Uzerinde Sabit Devriye Dairesi")
        else:
            print("   Rota: Yerde Statik Salinim Testi")
        print("   Durdurmak icin: CTRL+C")
        print("=" * 68)

        dt = 0.05
        turn_rate = 0.22
        turn_duration = math.pi / turn_rate
        straight_duration = 16.0
        loop_period = (straight_duration + turn_duration) * 2

        tirmanis_tamamlandi = False
        devriye_baslangic = None

        # Rastgele mod zamanlayicilari
        rastgele_son_degisim = 0.0
        rastgele_yaw = 0.0
        rastgele_vz = 0.0

        try:
            while self.calisiyor:
                t = time.time() - self.simulasyon_baslangic
                msg = Twist()

                # ORTAK ASAMA: ILK TIRMANIS (Pist Ekseninde Duz)
                if not tirmanis_tamamlandi and self.mode in ['hipodrom', 'kacis', 'rastgele', 'daire', 'oncu']:
                    if self.mevcut_irtifa < self.target_alt:
                        climb_rate = 2.2
                        msg.linear.x = self.cruise_speed
                        msg.linear.z = climb_rate
                        msg.angular.z = 0.0
                        self.mevcut_irtifa += climb_rate * dt
                        self.est_x += self.cruise_speed * math.cos(self.est_yaw) * dt
                        self.est_y += self.cruise_speed * math.sin(self.est_yaw) * dt
                        durum = f"TIRMANIS ({self.mevcut_irtifa:.1f}m / {self.target_alt:.1f}m)"
                        print(f"[KUKLA TIRMANIS] t={t:5.1f}s | {durum} | Hiz: {self.cruise_speed:.1f} m/s", end='\r')
                        self.yayin.publish(msg)
                        time.sleep(dt)
                        continue
                    else:
                        tirmanis_tamamlandi = True
                        devriye_baslangic = time.time()
                        print(f"\n[KUKLA BILGI] Hedef irtifaya ({self.target_alt:.1f}m) ulasildi! {self.mode.upper()} senaryosu basladi.")

                # MOD 1: HIPODROM (RACETRACK) DEVRİYESİ
                if self.mode == 'hipodrom':
                    t_patrol = (time.time() - devriye_baslangic) % loop_period
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0

                    if t_patrol < straight_duration:
                        msg.angular.z = 0.0
                        durum = f"BACAK 1 (Kuzey Duz Hat, {straight_duration - t_patrol:.1f}s)"
                    elif t_patrol < straight_duration + turn_duration:
                        msg.angular.z = -turn_rate
                        kalan_donus = (straight_duration + turn_duration) - t_patrol
                        durum = f"180* DONUS (Saga Yatis, {kalan_donus:.1f}s)"
                    elif t_patrol < (straight_duration * 2) + turn_duration:
                        msg.angular.z = 0.0
                        kalan_duz = ((straight_duration * 2) + turn_duration) - t_patrol
                        durum = f"BACAK 2 (Piste Donus Duz Hat, {kalan_duz:.1f}s)"
                    else:
                        msg.angular.z = turn_rate
                        kalan_donus = loop_period - t_patrol
                        durum = f"180* DONUS (Sola Yatis, {kalan_donus:.1f}s)"

                    print(f"[KUKLA HIPODROM] t={t:5.1f}s | {durum} | Irtifa: {self.target_alt:.1f}m", end='\r')

                # MOD 2: KACIS SENARYOSU (Agresif S-Kirilma + Irtifa Salinimi + Saha Koruma)
                elif self.mode == 'kacis':
                    t_flight = time.time() - devriye_baslangic
                    koruma_yaw = self._saha_koruma_yaw(max_yaricap=200.0)
                    msg.linear.x = self.cruise_speed

                    if koruma_yaw is not None:
                        msg.angular.z = koruma_yaw
                        durum = f"SAHA DONUSU (Merkeze Donuluyor)"
                    else:
                        # Yuksek frekansli kacis manevrasi: keskin kirilmalar + irtifa salinimi
                        msg.angular.z = 0.28 * math.sin(t_flight * 0.55) + 0.12 * math.cos(t_flight * 1.15)
                        durum = f"KACIS KIRILMASI (Yaw: {msg.angular.z:+.2f})"

                    # 25m - 42m arasi guvenli dikey kacis salinimi
                    hedef_z = self.target_alt + 6.0 * math.sin(t_flight * 0.45)
                    msg.linear.z = float(max(-2.0, min(2.0, (hedef_z - self.mevcut_irtifa) * 0.8)))

                    self.mevcut_irtifa += msg.linear.z * dt
                    self.est_yaw += msg.angular.z * dt
                    self.est_x += msg.linear.x * math.cos(self.est_yaw) * dt
                    self.est_y += msg.linear.x * math.sin(self.est_yaw) * dt
                    print(f"[KUKLA KACIS] t={t:5.1f}s | {durum} | Alt:{self.mevcut_irtifa:.1f}m", end='\r')

                # MOD 3: RASTGELE DONUSLER SENARYOSU (Seedli Tekrarlanabilir)
                elif self.mode == 'rastgele':
                    t_flight = time.time() - devriye_baslangic
                    if t_flight - rastgele_son_degisim >= 4.0:
                        rastgele_son_degisim = t_flight
                        rastgele_yaw = self.rng.uniform(-0.30, 0.30)
                        hedef_z = self.rng.uniform(max(22.0, self.target_alt - 8.0), self.target_alt + 10.0)
                        rastgele_vz = float(max(-1.8, min(1.8, (hedef_z - self.mevcut_irtifa) * 0.5)))

                    koruma_yaw = self._saha_koruma_yaw(max_yaricap=210.0)
                    msg.linear.x = self.cruise_speed
                    msg.angular.z = koruma_yaw if koruma_yaw is not None else rastgele_yaw
                    msg.linear.z = rastgele_vz if 22.0 <= self.mevcut_irtifa <= 50.0 else (1.0 if self.mevcut_irtifa < 22.0 else -1.0)

                    self.mevcut_irtifa += msg.linear.z * dt
                    self.est_yaw += msg.angular.z * dt
                    self.est_x += msg.linear.x * math.cos(self.est_yaw) * dt
                    self.est_y += msg.linear.x * math.sin(self.est_yaw) * dt
                    print(f"[KUKLA RASTGELE] t={t:5.1f}s | Yaw:{msg.angular.z:+.2f} Vz:{msg.linear.z:+.1f} | Alt:{self.mevcut_irtifa:.1f}m", end='\r')

                # MOD 4: ONCU (AVCININ TAM ONUNDE S-MANEVRASI)
                elif self.mode == 'oncu':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0
                    t_flight = time.time() - devriye_baslangic
                    msg.angular.z = 0.16 * math.sin(t_flight * 0.35)
                    durum = f"ONCU S-MANEVRASI (Yaw: {msg.angular.z:+.2f} rad/s)"
                    print(f"[KUKLA ONCU] t={t:5.1f}s | {durum} | Hiz: {self.cruise_speed:.1f} m/s", end='\r')

                # MOD 5: DAIRE (SABIT DAIRESEL DEVRİYE)
                elif self.mode == 'daire':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0
                    msg.angular.z = 0.12
                    print(f"[KUKLA DAIRE] t={t:5.1f}s | SABIT DAIRESEL DEVRİYE | Irtifa: {self.target_alt:.1f}m", end='\r')

                # MOD 6: YER SALINIMI (STATIK TEST)
                elif self.mode == 'yer':
                    msg.linear.x = 0.0
                    msg.linear.y = 2.5 * math.sin(t * 0.8)
                    msg.linear.z = 0.0
                    yon = "SAGA" if msg.linear.y < 0 else "SOLA"
                    print(f"[YER SALINIMI] t={t:5.1f}s | Kukla {yon} kayiyor (Vy: {msg.linear.y:+.2f} m/s)", end='\r')

                self.yayin.publish(msg)
                time.sleep(dt)

        except KeyboardInterrupt:
            print("\n[DURDURULDU] Kukla durduruluyor...")
            stop_msg = Twist()
            self.yayin.publish(stop_msg)


def main():
    parser = argparse.ArgumentParser(description="Alpagut Otonom Kukla Hedef Simulatoru")
    parser.add_argument('--mode', type=str, default='hipodrom',
                        choices=['hipodrom', 'kacis', 'rastgele', 'oncu', 'daire', 'yer'],
                        help="Ucus modu: 'hipodrom' (Varsayilan), 'kacis', 'rastgele', 'oncu', 'daire', 'yer'")
    parser.add_argument('--speed', type=float, default=10.5, help="Seyir ucus hizi (m/s)")
    parser.add_argument('--alt', type=float, default=32.0, help="Hedef irtifa (metre)")
    parser.add_argument('--seed', type=int, default=42, help="Rastgele senaryo tekrarlanabilirlik seed degeri")

    args = parser.parse_args()

    kukla = OtonomKukla(mode=args.mode, cruise_speed=args.speed, target_alt=args.alt, seed=args.seed)
    kukla.calistir()


if __name__ == "__main__":
    main()
