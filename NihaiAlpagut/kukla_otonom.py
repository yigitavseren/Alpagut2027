#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - Otonom Kukla Hedef Ucus Simulatoru (kukla_otonom.py)

Kuklayi pist cevresinde kapali bir devriye rotasinda (Hipodrom / Racetrack)
veya avcinin hemen onunde otonom ucurur.
Boylece avci ucak havalandigi an kuklayi gorus alaninda bulur ve asla sonsuza ucup kaybolmaz!

Modlar:
  --mode hipodrom (Varsayilan): Pist ustunde 200m x 80m kapali dongude surekli devriye atar.
                                %100 Karsilasma Garantilidir. Kukla asla uzaklasip kaybolmaz.
  --mode oncu: Avcinin onunde duz ucar ve S-kacis manevralari yapar.
  --mode daire: Pist ustunde 80m yaricapli sabit daire cizer.
  --mode yer: Yerde dururken sag-sol salinimi yapar (statik test).
"""

import sys
import time
import math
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
    def __init__(self, mode='hipodrom', cruise_speed=10.5, target_alt=32.0):
        self.mode = mode
        self.cruise_speed = cruise_speed
        self.target_alt = target_alt

        self.node = Node()
        self.yayin = self.node.advertise("/model/kukla/cmd_vel", Twist)
        time.sleep(0.5)

        self.simulasyon_baslangic = time.time()
        self.mevcut_irtifa = 1.5
        self.calisiyor = True

    def calistir(self):
        print("=" * 68)
        print("   ALPAGUT OTONOM KUKLA HEDEF MOTORU DEVREDE")
        print(f"   Secilen Mod: {self.mode.upper()}")
        print(f"   Seyir Hizi: {self.cruise_speed:.1f} m/s | Hedef Irtifa: {self.target_alt:.1f}m")
        if self.mode == 'hipodrom':
            print("   Rota: Pist Uzerinde Kapali Hipodrom Devriyesi (%100 Karsilasma Garantili)")
        elif self.mode == 'oncu':
            print("   Rota: Avci Kalkis Koridorunda Oncu Ucus ve S-Manevrasi")
        elif self.mode == 'daire':
            print("   Rota: Saha Uzerinde Sabit Devriye Dairesi")
        else:
            print("   Rota: Yerde Statik Salinim Testi")
        print("   Durdurmak icin: CTRL+C")
        print("=" * 68)

        dt = 0.05
        turn_rate = 0.22  # rad/s (180 derece donus yaklasik 14.3 saniye surer, R ~= 48m)
        turn_duration = math.pi / turn_rate  # ~14.28 s
        straight_duration = 16.0  # 16 sn duz ucus (~165m bacak)
        loop_period = (straight_duration + turn_duration) * 2  # ~60.5 sn tam devir

        tirmanis_tamamlandi = False
        devriye_baslangic = None

        try:
            while self.calisiyor:
                t = time.time() - self.simulasyon_baslangic
                msg = Twist()

                # -------------------------------------------------------------
                # ORTAK ASAMA: ILK GUVELE TIRMANIS (Pist Ekseninde Duz)
                # -------------------------------------------------------------
                if not tirmanis_tamamlandi and self.mode in ['hipodrom', 'daire', 'oncu']:
                    if self.mevcut_irtifa < self.target_alt:
                        climb_rate = 2.2
                        msg.linear.x = self.cruise_speed
                        msg.linear.z = climb_rate
                        msg.angular.z = 0.0
                        self.mevcut_irtifa += climb_rate * dt
                        durum = f"TIRMANIS ({self.mevcut_irtifa:.1f}m / {self.target_alt:.1f}m)"
                        print(f"[KUKLA TIRMANIS] t={t:5.1f}s | {durum} | Hiz: {self.cruise_speed:.1f} m/s", end='\r')
                        self.yayin.publish(msg)
                        time.sleep(dt)
                        continue
                    else:
                        tirmanis_tamamlandi = True
                        devriye_baslangic = time.time()
                        print(f"\n[KUKLA BILGI] Hedef irtifaya ({self.target_alt:.1f}m) ulasildi! Devriye rotasina gecildi.")

                # -------------------------------------------------------------
                # MOD 1: HIPODROM (RACETRACK) DEVRİYESİ - VARSAYILAN (%100 KARSILASMA)
                # -------------------------------------------------------------
                if self.mode == 'hipodrom':
                    t_patrol = (time.time() - devriye_baslangic) % loop_period
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0

                    # Faz 1: Kuzey Bacağı (Pist Boyunca İleri)
                    if t_patrol < straight_duration:
                        msg.angular.z = 0.0
                        durum = f"BACAK 1 (Kuzey Duz Hat, {straight_duration - t_patrol:.1f}s)"

                    # Faz 2: 180 Derece Sag Donus
                    elif t_patrol < straight_duration + turn_duration:
                        msg.angular.z = -turn_rate
                        kalan_donus = (straight_duration + turn_duration) - t_patrol
                        durum = f"180* DONUS (Saga Yatıs, {kalan_donus:.1f}s)"

                    # Faz 3: Guney Bacağı (Piste Dogru Geri Ucus)
                    elif t_patrol < (straight_duration * 2) + turn_duration:
                        msg.angular.z = 0.0
                        kalan_duz = ((straight_duration * 2) + turn_duration) - t_patrol
                        durum = f"BACAK 2 (Piste Donus Duz Hat, {kalan_duz:.1f}s)"

                    # Faz 4: 180 Derece Sol Donus (Kuzeye Tekrar Yonel)
                    else:
                        msg.angular.z = turn_rate
                        kalan_donus = loop_period - t_patrol
                        durum = f"180* DONUS (Sola Yatıs, {kalan_donus:.1f}s)"

                    print(f"[KUKLA HIPODROM] t={t:5.1f}s | {durum} | Irtifa: {self.target_alt:.1f}m", end='\r')

                # -------------------------------------------------------------
                # MOD 2: ONCU (AVCININ TAM ONUNDE S-KACIS MANEVRASI)
                # -------------------------------------------------------------
                elif self.mode == 'oncu':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0
                    t_flight = time.time() - devriye_baslangic
                    msg.angular.z = 0.16 * math.sin(t_flight * 0.35)
                    durum = f"ONCU S-MANEVRASI (Yaw: {msg.angular.z:+.2f} rad/s)"
                    print(f"[KUKLA ONCU] t={t:5.1f}s | {durum} | Hiz: {self.cruise_speed:.1f} m/s", end='\r')

                # -------------------------------------------------------------
                # MOD 3: DAIRE (SABIT DAIRESEL DEVRİYE)
                # -------------------------------------------------------------
                elif self.mode == 'daire':
                    msg.linear.x = self.cruise_speed
                    msg.linear.z = 0.0
                    msg.angular.z = 0.12  # Sabit daire (R ~= 85m)
                    durum = f"SABIT DAIRESEL DEVRİYE (Yaw: +0.12 rad/s)"
                    print(f"[KUKLA DAIRE] t={t:5.1f}s | {durum} | Irtifa: {self.target_alt:.1f}m", end='\r')

                # -------------------------------------------------------------
                # MOD 4: YER SALINIMI (STATIK TEST)
                # -------------------------------------------------------------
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
    parser.add_argument('--mode', type=str, default='hipodrom', choices=['hipodrom', 'oncu', 'daire', 'yer'],
                        help="Ucus modu: 'hipodrom' (Varsayilan - pist uzerinde kapali devriye rotasi), 'oncu', 'daire', 'yer'")
    parser.add_argument('--speed', type=float, default=10.5, help="Seyir ucus hizi (m/s)")
    parser.add_argument('--alt', type=float, default=32.0, help="Hedef irtifa (metre)")

    args = parser.parse_args()

    kukla = OtonomKukla(mode=args.mode, cruise_speed=args.speed, target_alt=args.alt)
    kukla.calistir()


if __name__ == "__main__":
    main()
