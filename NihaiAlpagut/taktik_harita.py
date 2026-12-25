#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut 2B Taktik Radar / Usten Gorunus Penceresi (taktik_harita.py)

Mission Planner benzeri kusbakisi ekranda tum rakipleri (kukla..kukla_6),
avci ucagi, kamera FOV konisini, secili hedefi, PN waypoint'ini, ucus izlerini
ve kilitlenme / vurus durumunu canli olarak gosterir.
"""

import math
from collections import deque
import numpy as np
import cv2


class TaktikHarita2D:
    """OpenCV tabanli canli 2B kusbakisi taktik harita penceresi"""

    def __init__(self, pencere_adi="Alpagut 2B Taktik Radar (Usten Gorunus)", boyut=680, gorus_yaricapi_m=280.0):
        self.pencere_adi = pencere_adi
        self.boyut = int(boyut)
        self.gorus_yaricapi_m = float(gorus_yaricapi_m)
        self.acik = False
        self.avci_iz = deque(maxlen=180)
        self.hedef_izleri = {}  # ad -> deque(maxlen=90)
        self.son_cizim_t = 0.0
        self.merkez_x = 0.0
        self.merkez_y = 200.0

    def ac(self):
        if not self.acik:
            cv2.namedWindow(self.pencere_adi, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.pencere_adi, self.boyut, self.boyut)
            self.acik = True

    def kapat(self):
        if self.acik:
            try:
                cv2.destroyWindow(self.pencere_adi)
            except Exception:
                pass
            self.acik = False

    def _dunya_to_px(self, x_m: float, y_m: float):
        # +X: Dogu (Sag), +Y: Kuzey (Yukari -> OpenCV'de azalan row)
        olcek = (self.boyut * 0.44) / max(50.0, self.gorus_yaricapi_m)
        px = int(round(self.boyut / 2.0 + (x_m - self.merkez_x) * olcek))
        py = int(round(self.boyut / 2.0 - (y_m - self.merkez_y) * olcek))
        return px, py, olcek

    @staticmethod
    def _ucak_poligonu(cx, cy, yaw_rad, boyut_px=13):
        # yaw_rad: Gazebo ENU yaw (+X=0, +Y=pi/2) -> OpenCV ekraninda (cos, -sin)
        fx, fy = math.cos(yaw_rad), -math.sin(yaw_rad)
        rx, ry = -fy, fx
        p_burun = (int(round(cx + fx * boyut_px * 1.25)), int(round(cy + fy * boyut_px * 1.25)))
        p_sol = (int(round(cx - fx * boyut_px * 0.7 - rx * boyut_px * 0.9)), int(round(cy - fy * boyut_px * 0.7 - ry * boyut_px * 0.9)))
        p_kuyruk = (int(round(cx - fx * boyut_px * 0.35)), int(round(cy - fy * boyut_px * 0.35)))
        p_sag = (int(round(cx - fx * boyut_px * 0.7 + rx * boyut_px * 0.9)), int(round(cy - fy * boyut_px * 0.7 + ry * boyut_px * 0.9)))
        return np.array([p_burun, p_sol, p_kuyruk, p_sag], dtype=np.int32)

    def kare_olustur(
        self,
        avci_pos,
        avci_yaw_rad: float,
        hedefler: dict,
        aktif_hedef_adi: str = None,
        rapor: list = None,
        gudum_ozet: dict = None,
        durum: str = "",
        aktif_kilit_s: float = 0.0,
        toplam_vurus: int = 0,
        hfov_rad: float = 1.10,
    ):
        """
        hedefler: {ad: (pos_np3, vel_np3), ...}
        """
        tuval = np.full((self.boyut, self.boyut, 3), (18, 22, 28), dtype=np.uint8)

        # Harita merkezini ve zoom'u tum ucan unsurlari rahat gorecek sekilde yumusak guncelle
        noktalar = []
        if avci_pos is not None and not np.isnan(avci_pos[0]):
            noktalar.append((float(avci_pos[0]), float(avci_pos[1])))
        for ad, (hpos, _) in (hedefler or {}).items():
            if not np.isnan(hpos[0]):
                noktalar.append((float(hpos[0]), float(hpos[1])))
        if noktalar:
            xs = [p[0] for p in noktalar]
            ys = [p[1] for p in noktalar]
            hedef_mx = 0.5 * (min(xs) + max(xs))
            hedef_my = 0.5 * (min(ys) + max(ys))
            # Yumusak kamera takibi
            self.merkez_x = 0.92 * self.merkez_x + 0.08 * hedef_mx
            self.merkez_y = 0.92 * self.merkez_y + 0.08 * hedef_my
            yayilim = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.62 + 65.0
            hedef_r = float(np.clip(yayilim, 170.0, 420.0))
            self.gorus_yaricapi_m = 0.92 * self.gorus_yaricapi_m + 0.08 * hedef_r

        # 50m Koordinat Izgarasi
        adim = 50.0
        x_bas = math.floor((self.merkez_x - self.gorus_yaricapi_m * 1.15) / adim) * adim
        x_bit = self.merkez_x + self.gorus_yaricapi_m * 1.15
        y_bas = math.floor((self.merkez_y - self.gorus_yaricapi_m * 1.15) / adim) * adim
        y_bit = self.merkez_y + self.gorus_yaricapi_m * 1.15

        x_cur = x_bas
        while x_cur <= x_bit:
            px, _, _ = self._dunya_to_px(x_cur, self.merkez_y)
            if 0 <= px < self.boyut:
                cv2.line(tuval, (px, 0), (px, self.boyut), (34, 40, 48), 1)
            x_cur += adim
        y_cur = y_bas
        while y_cur <= y_bit:
            _, py, _ = self._dunya_to_px(self.merkez_x, y_cur)
            if 0 <= py < self.boyut:
                cv2.line(tuval, (0, py), (self.boyut, py), (34, 40, 48), 1)
            y_cur += adim

        # Referans Pist Cizgisi (0, -30) -> (0, 140)
        p1x, p1y, olcek = self._dunya_to_px(0.0, -30.0)
        p2x, p2y, _ = self._dunya_to_px(0.0, 140.0)
        cv2.line(tuval, (p1x, p1y), (p2x, p2y), (75, 80, 88), 8)
        cv2.line(tuval, (p1x, p1y), (p2x, p2y), (160, 165, 175), 1)

        rapor_map = {r["ad"]: r for r in (rapor or [])}

        # Avci FOV Konisi ve Aktif Takip Cizgisi
        avci_ok = avci_pos is not None and not np.isnan(avci_pos[0])
        if avci_ok:
            ax, ay, az = float(avci_pos[0]), float(avci_pos[1]), float(avci_pos[2])
            if not self.avci_iz or math.hypot(ax - self.avci_iz[-1][0], ay - self.avci_iz[-1][1]) >= 2.0:
                self.avci_iz.append((ax, ay))
            apx, apy, _ = self._dunya_to_px(ax, ay)

            # Kamera FOV konisi (130m menzil izdusumu)
            koni_m = 130.0
            a_sol = avci_yaw_rad + hfov_rad / 2.0
            a_sag = avci_yaw_rad - hfov_rad / 2.0
            k_sol = self._dunya_to_px(ax + koni_m * math.cos(a_sol), ay + koni_m * math.sin(a_sol))[:2]
            k_sag = self._dunya_to_px(ax + koni_m * math.cos(a_sag), ay + koni_m * math.sin(a_sag))[:2]
            overlay = tuval.copy()
            cv2.fillPoly(overlay, [np.array([(apx, apy), k_sol, k_sag], dtype=np.int32)], (45, 75, 45))
            cv2.addWeighted(overlay, 0.35, tuval, 0.65, 0, tuval)
            cv2.line(tuval, (apx, apy), k_sol, (70, 150, 90), 1)
            cv2.line(tuval, (apx, apy), k_sag, (70, 150, 90), 1)

            # Avci ucus izi
            if len(self.avci_iz) >= 2:
                pts = np.array([self._dunya_to_px(px, py)[:2] for px, py in self.avci_iz], dtype=np.int32)
                cv2.polylines(tuval, [pts], False, (255, 160, 60), 1)

        # Hedefler ve Izleri
        for ad, (hpos, hvel) in sorted((hedefler or {}).items()):
            if np.isnan(hpos[0]):
                continue
            hx, hy, hz = float(hpos[0]), float(hpos[1]), float(hpos[2])
            if ad not in self.hedef_izleri:
                self.hedef_izleri[ad] = deque(maxlen=90)
            iz = self.hedef_izleri[ad]
            if not iz or math.hypot(hx - iz[-1][0], hy - iz[-1][1]) >= 2.0:
                iz.append((hx, hy))

            aktif_mi = (ad == aktif_hedef_adi)
            r_bilgi = rapor_map.get(ad)
            sogutmada = bool(r_bilgi and r_bilgi.get("sogutmada", False))
            iz_renk = (0, 210, 100) if aktif_mi else ((90, 90, 90) if sogutmada else (0, 165, 220))

            if len(iz) >= 2:
                pts = np.array([self._dunya_to_px(px, py)[:2] for px, py in iz], dtype=np.int32)
                cv2.polylines(tuval, [pts], False, iz_renk, 1)

            hpx, hpy, _ = self._dunya_to_px(hx, hy)
            hv_norm = math.hypot(float(hvel[0]), float(hvel[1]))
            hyaw = math.atan2(float(hvel[1]), float(hvel[0])) if hv_norm > 0.5 else math.pi / 2.0

            if aktif_mi:
                # Avcidan secili hedefe kesikli takip cizgisi
                if avci_ok:
                    cv2.line(tuval, (apx, apy), (hpx, hpy), (0, 255, 120), 1, cv2.LINE_AA)
                # 20.9m TEKNOFEST vurus alani cemberi
                vurus_r_px = max(10, int(round(20.9 * olcek)))
                cv2.circle(tuval, (hpx, hpy), vurus_r_px, (0, 80, 255) if aktif_kilit_s > 0.1 else (0, 200, 120), 1)
                cv2.circle(tuval, (hpx, hpy), 15, (0, 255, 120), 2)
                ikon_renk = (0, 255, 120)
            elif sogutmada:
                ikon_renk = (125, 125, 125)
            else:
                ikon_renk = (0, 200, 255)

            poly = self._ucak_poligonu(hpx, hpy, hyaw, boyut_px=11 if aktif_mi else 9)
            cv2.fillPoly(tuval, [poly], ikon_renk)

            # Hedefin 1.5s ileri yonelim/hiz vektoru oku
            if hv_norm > 0.5:
                vx_pt, vy_pt, _ = self._dunya_to_px(hx + float(hvel[0]) * 1.5, hy + float(hvel[1]) * 1.5)
                cv2.arrowedLine(tuval, (hpx, hpy), (vx_pt, vy_pt), ikon_renk, 1, tipLength=0.35)

            # Hedef Etiketi
            if r_bilgi:
                etiket = f"{ad} {r_bilgi['dist_m']:.0f}m S:{r_bilgi['skor']:.0f}"
                if r_bilgi["vurus"] > 0:
                    etiket += f" [V{r_bilgi['vurus']}]"
            else:
                etiket = f"{ad} ({hz:.0f}m)"
            cv2.putText(tuval, etiket, (hpx + 12, hpy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.40, ikon_renk, 1)

        # PN Kesisme Waypointi
        if gudum_ozet is not None and not np.isnan(gudum_ozet.get("wp_east", np.nan)):
            wpx, wpy, _ = self._dunya_to_px(gudum_ozet["wp_east"], gudum_ozet["wp_north"])
            cv2.drawMarker(tuval, (wpx, wpy), (255, 100, 255), cv2.MARKER_CROSS, 12, 2)

        # Avci Ikoni (en ustte)
        if avci_ok:
            apoly = self._ucak_poligonu(apx, apy, avci_yaw_rad, boyut_px=13)
            cv2.fillPoly(tuval, [apoly], (255, 220, 60))
            cv2.polylines(tuval, [apoly], True, (255, 255, 255), 1)
            cv2.putText(tuval, f"ALPAGUT ({avci_pos[2]:.0f}m)", (apx + 14, apy + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 230, 100), 1)

        # Ust Bilgi Seridi
        cv2.rectangle(tuval, (0, 0), (self.boyut, 54), (10, 12, 16), -1)
        cv2.putText(
            tuval,
            f"2B TAKTIK RADAR | Mod: {durum} | Hedef: {aktif_hedef_adi or '-'} | Vurus: {toplam_vurus}",
            (12, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            (0, 230, 255),
            1,
        )
        alt_bilgi = "Sari/Mavi: Alpagut | Yesil Halka: Secili Hedef | Turuncu: Aday IHA | Mor +: PN Rota"
        if aktif_kilit_s > 0.05:
            alt_bilgi = f"KILITLENME DEVAM EDIYOR: {aktif_kilit_s:.1f}s / 4.0s"
        cv2.putText(tuval, alt_bilgi, (12, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (180, 200, 210), 1)

        # Olcek Cubugu (Sag Alt)
        bar_px = max(20, int(round(50.0 * olcek)))
        bx2 = self.boyut - 16
        bx1 = bx2 - bar_px
        by = self.boyut - 18
        cv2.line(tuval, (bx1, by), (bx2, by), (200, 200, 200), 2)
        cv2.putText(tuval, "50m", (bx1, by - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (200, 200, 200), 1)

        return tuval

    def goster(self, tuval, min_aralik_s=0.05):
        simdiki = time_now = cv2.getTickCount() / cv2.getTickFrequency()
        if (simdiki - self.son_cizim_t) < min_aralik_s:
            return
        self.son_cizim_t = time_now
        if not self.acik:
            self.ac()
        cv2.imshow(self.pencere_adi, tuval)
