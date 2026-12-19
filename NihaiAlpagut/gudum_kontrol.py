#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - 3B Konum Tabanli Kalman Kestirici ve Orantili Seyrusefer Gudum Modulu
(gudum_kontrol.py)

Bu modul, kamera tabanli PID yaklasimina alternatif/tamamlayici olarak
"Normal Takip (Konum / Kalman / Orantili Seyrusefer + Lead Pursuit)" algoritmasini saglar.

Bilesenler:
  1. YerelKoordinatDonusturucu: WGS84 (lat, lon) <-> Gazebo ENU (Dogu, Kuzey) yerel duzlem donusumu.
  2. HedefKalmanKestirici: 6 durumlu [x, y, z, vx, vy, vz] Dogrusal Kalman Filtresi (Bolum 4.5).
  3. OrantiliSeyruseferGudum: Uyarlamali onleme suresi (t_lead) ve 3B LOS acisal hiz destekli
     (PN) hedef takip ve surekli oransal hiz kontrolu.
  4. IkinciUcakMavlinkAlici: Opsiyonel olarak 2. bir SITL/IHA'dan (MAVLink) hedef telemetrisi alir.
"""

import math
import time
import numpy as np
from pymavlink import mavutil

WGS84_R_M = 6378137.0


class YerelKoordinatDonusturucu:
    """Harici projeksiyon kutuphanesi gerektirmeyen hizli yerel teget duzlem (ENU) donusturucu"""
    def __init__(self, ref_lat: float, ref_lon: float, ref_east_m: float = 0.0, ref_north_m: float = 0.0):
        self.ref_lat = float(ref_lat)
        self.ref_lon = float(ref_lon)
        self.ref_east_m = float(ref_east_m)
        self.ref_north_m = float(ref_north_m)
        self.cos_lat = max(0.1, math.cos(math.radians(self.ref_lat)))

    def latlon_to_enu(self, lat: float, lon: float) -> tuple:
        d_north = math.radians(lat - self.ref_lat) * WGS84_R_M
        d_east = math.radians(lon - self.ref_lon) * WGS84_R_M * self.cos_lat
        return self.ref_east_m + d_east, self.ref_north_m + d_north

    def enu_to_latlon(self, east_m: float, north_m: float) -> tuple:
        d_east = east_m - self.ref_east_m
        d_north = north_m - self.ref_north_m
        lat = self.ref_lat + math.degrees(d_north / WGS84_R_M)
        lon = self.ref_lon + math.degrees(d_east / (WGS84_R_M * self.cos_lat))
        return lat, lon


class HedefKalmanKestirici:
    """
    6 Durumlu Dogrusal Kalman Filtresi: x = [px, py, pz, vx, vy, vz]^T (ENU metre ve m/s)
    1 Hz gibi dusuk frekansli konum olcumlerinden 10-20 Hz puruzsuz konum/hiz tahmini uretir.
    """
    def __init__(self, pos_meas_std=1.2, vel_meas_std=1.8, accel_process_std=2.8):
        self.state = np.zeros(6, dtype=np.float64)
        self.P = np.eye(6, dtype=np.float64) * 25.0
        self.baslatildi = False

        self.r_pos = pos_meas_std ** 2
        self.r_vel = vel_meas_std ** 2
        self.q_acc = accel_process_std ** 2

        self.son_olcum_pos = None
        self.son_olcum_zamani = None

    def sifirla(self, pos: np.ndarray, vel: np.ndarray = None, t_now: float = None):
        self.state[0:3] = pos
        self.state[3:6] = vel if vel is not None else np.zeros(3, dtype=np.float64)
        self.P = np.eye(6, dtype=np.float64) * 10.0
        self.baslatildi = True
        self.son_olcum_pos = pos.copy()
        self.son_olcum_zamani = t_now if t_now is not None else time.time()

    def predict(self, dt: float):
        if not self.baslatildi or dt <= 0.0:
            return self.state.copy()

        dt = min(dt, 1.0)
        F = np.eye(6, dtype=np.float64)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        # Ayrık zamanli beyaz ivme gurultusu (Singer/DWNA)
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        q_pos = 0.25 * dt4 * self.q_acc
        q_cross = 0.5 * dt3 * self.q_acc
        q_vel = dt2 * self.q_acc

        Q = np.zeros((6, 6), dtype=np.float64)
        for i in range(3):
            Q[i, i] = q_pos
            Q[i, i + 3] = q_cross
            Q[i + 3, i] = q_cross
            Q[i + 3, i + 3] = q_vel

        self.state = F @ self.state
        self.P = F @ self.P @ F.T + Q
        return self.state.copy()

    def update(self, pos: np.ndarray, vel: np.ndarray = None, t_now: float = None):
        if t_now is None:
            t_now = time.time()

        if not self.baslatildi:
            if vel is None:
                vel = np.zeros(3, dtype=np.float64)
            self.sifirla(pos, vel, t_now)
            return self.state.copy()

        # Eger olcumde hiz yoksa son iki konumdan sonlu fark ile pseudo-hiz hesapla
        if vel is None and self.son_olcum_pos is not None and self.son_olcum_zamani is not None:
            dt_m = t_now - self.son_olcum_zamani
            if dt_m >= 0.05:
                vel_est = (pos - self.son_olcum_pos) / dt_m
                # Makul ucak hizi siniri (0-45 m/s)
                if np.linalg.norm(vel_est) < 45.0:
                    vel = vel_est
                    r_vel_eff = self.r_vel * 2.5
                else:
                    r_vel_eff = self.r_vel
            else:
                r_vel_eff = self.r_vel
        else:
            r_vel_eff = self.r_vel

        self.son_olcum_pos = pos.copy()
        self.son_olcum_zamani = t_now

        if vel is not None:
            z = np.concatenate([pos, vel])
            H = np.eye(6, dtype=np.float64)
            R = np.diag([self.r_pos, self.r_pos, self.r_pos, r_vel_eff, r_vel_eff, r_vel_eff])
        else:
            z = pos
            H = np.zeros((3, 6), dtype=np.float64)
            H[0:3, 0:3] = np.eye(3)
            R = np.eye(3, dtype=np.float64) * self.r_pos

        y = z - H @ self.state
        # Ani konum sicramasi varsa kovaryansi genislet
        if np.linalg.norm(y[0:3]) > 25.0:
            self.P *= 10.0

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.state = self.state + K @ y
        I_KH = np.eye(6, dtype=np.float64) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph formu (numerik kararli)
        return self.state.copy()


class OrantiliSeyruseferGudum:
    """
    Uyarlamali Onleme (Lead Pursuit) + 3B Orantili Seyrusefer (PN) Gudum Yasasi.
    Sabit 'lookahead' yerine yaklasma mesafesine gore t_lead hesaplar ve GUIDED modun
    loiter dongusune girmemesi icin ufuk projeksiyonlu yonlendirme uretir.
    """
    def __init__(self, pn_kazanc=2.8, ideal_mesafe_m=17.0, min_alt=16.0, max_alt=95.0,
                 min_hiz=12.0, max_hiz=22.0, irtifa_ofset_m=-1.2):
        self.pn_kazanc = pn_kazanc
        self.ideal_mesafe_m = ideal_mesafe_m
        self.min_alt = min_alt
        self.max_alt = max_alt
        self.min_hiz = min_hiz
        self.max_hiz = max_hiz
        self.irtifa_ofset_m = irtifa_ofset_m

    def hesapla(self, avci_pos: np.ndarray, avci_vel: np.ndarray,
                hedef_pos: np.ndarray, hedef_vel: np.ndarray,
                ekran_kilit_hazir: bool = False) -> dict:
        """
        Tum girdiler ENU (East, North, Up) metre ve m/s cinsindendir.
        Donus: yonlendirme hedefi (east, north, alt), onerilen hava hizi ve ara metrikler.
        """
        r = hedef_pos - avci_pos
        mesafe_3d = float(np.linalg.norm(r))
        mesafe_xy = float(math.hypot(r[0], r[1]))

        avci_hiz = float(np.linalg.norm(avci_vel))
        hedef_hiz = float(np.linalg.norm(hedef_vel))

        # Uyarlamali onleme suresi: uzaktayken onde kes, yakin kuyruk takibinde dogrudan hizaya gir
        efektif_hiz = max(avci_hiz, 12.0)
        if mesafe_3d <= 40.0:
            t_lead = float(np.clip((mesafe_3d - 14.0) / 70.0, 0.08, 0.35))
        else:
            t_lead = float(np.clip((mesafe_3d / efektif_hiz) * 0.48, 0.35, 1.7))
        onleme_pos = hedef_pos + hedef_vel * t_lead

        # Yaklasma ve LOS acisal hiz vektoru (2D yatay duzlemde PN duzeltmesi)
        r_xy = np.array([r[0], r[1]], dtype=np.float64)
        v_rel_xy = np.array([hedef_vel[0] - avci_vel[0], hedef_vel[1] - avci_vel[1]], dtype=np.float64)
        r2 = max(1.0, float(np.dot(r_xy, r_xy)))
        # 2B skaler LOS donus hizi (rad/s): (r x v_rel) / r^2
        omega_los = (r_xy[0] * v_rel_xy[1] - r_xy[1] * v_rel_xy[0]) / r2

        # Hedef avcinin onunde mi yoksa avci hedefi gecti mi?
        avci_v_norm = float(math.hypot(avci_vel[0], avci_vel[1]))
        onde_mi = True
        if avci_v_norm > 2.0 and mesafe_xy > 1.0:
            cos_aci = (r_xy[0] * avci_vel[0] + r_xy[1] * avci_vel[1]) / (mesafe_xy * avci_v_norm)
            onde_mi = (cos_aci > 0.0)

        # Avci -> Onleme noktasi birim vektoru
        d_vec = onleme_pos[0:2] - avci_pos[0:2]
        d_norm = float(np.linalg.norm(d_vec))
        if d_norm < 1.0:
            dir_xy = np.array([0.0, 1.0], dtype=np.float64)
        else:
            dir_xy = d_vec / d_norm

        # Dengeli PN: uzaktayken kessin, yakindayken sollamaya yol acmadan hizaya otursun
        pn_olcek = float(np.clip((mesafe_3d - 20.0) / 35.0, 0.22, 1.0))
        pn_sapma_rad = float(np.clip(self.pn_kazanc * pn_olcek * omega_los * 0.55, -0.34, 0.34))
        c_ang, s_ang = math.cos(pn_sapma_rad), math.sin(pn_sapma_rad)
        gudum_dir_xy = np.array([
            dir_xy[0] * c_ang - dir_xy[1] * s_ang,
            dir_xy[0] * s_ang + dir_xy[1] * c_ang
        ], dtype=np.float64)

        # ArduPlane GUIDED moda waypoint'e ulastim sanip loiter'a girmesin diye ufuk projeksiyonu
        ufuk_mesafesi = max(150.0, mesafe_xy + 55.0)
        hedef_enu_e = float(avci_pos[0] + gudum_dir_xy[0] * ufuk_mesafesi)
        hedef_enu_n = float(avci_pos[1] + gudum_dir_xy[1] * ufuk_mesafesi)
        alt_ofset = self.irtifa_ofset_m if hedef_pos[2] >= 25.0 else 0.0
        hedef_alt = float(np.clip(hedef_pos[2] + alt_ofset, self.min_alt, self.max_alt))

        # 3 Asamali Hiz & Kilitlenme Kontrolu:
        #   Faz 1 (IRTIFA_ESITLE): Irtifa farki > 4.5m ise once guvenli tirmanis hiziyla hedef irtifaya cik
        #   Faz 2 (YAKLASMA_TAM): Hedef >=28m iken tam gaz yaklas
        #   Faz 3 (HIZ_ESIT): 28m altinda frenleyip 17m'de kuklanin hiziyla yumusak esitle
        baz_hedef_hiz = hedef_hiz if hedef_hiz > 5.0 else 14.0
        irtifa_farki = float(hedef_alt - avci_pos[2])
        irtifa_tamam = (abs(irtifa_farki) <= 4.5)
        fren_mesafesi = max(self.ideal_mesafe_m + 11.0, 28.0)

        if not onde_mi and mesafe_3d < max(45.0, self.ideal_mesafe_m + 18.0):
            onerilen_hiz = float(self.min_hiz)
            hiz_fazi = "SOLLAMA_FREN"
        elif not irtifa_tamam:
            # Tirmanista bayilmamak ve hizla ayni irtifaya oturmak icin yuksek seyir hizi
            onerilen_hiz = float(min(self.max_hiz, 19.0))
            hiz_fazi = "IRTIFA_ESITLE"
        elif (ekran_kilit_hazir and mesafe_3d <= (fren_mesafesi + 6.0)) or mesafe_3d <= fren_mesafesi:
            mesafe_farki = mesafe_3d - self.ideal_mesafe_m
            kapatma_kazanci = 0.22 if mesafe_farki > 0.0 else 0.15
            onerilen_hiz = float(np.clip(baz_hedef_hiz + kapatma_kazanci * mesafe_farki, self.min_hiz, self.max_hiz))
            hiz_fazi = "HIZ_ESIT"
        else:
            onerilen_hiz = float(self.max_hiz)
            hiz_fazi = "YAKLASMA_TAM"

        return {
            "wp_east": hedef_enu_e,
            "wp_north": hedef_enu_n,
            "wp_alt": hedef_alt,
            "onerilen_hiz": onerilen_hiz,
            "hiz_fazi": hiz_fazi,
            "hedef_hiz_est": baz_hedef_hiz,
            "t_lead": t_lead,
            "omega_los_deg_s": math.degrees(omega_los),
            "pn_sapma_deg": math.degrees(pn_sapma_rad),
            "mesafe_3d": mesafe_3d
        }


class IkinciUcakMavlinkAlici:
    """Opsiyonel olarak 2. bir SITL/IHA baglantisindan (or: udp:127.0.0.1:14561) hedef konum/hiz alir"""
    def __init__(self, baglanti_adresi: str):
        self.baglanti_adresi = baglanti_adresi
        self.master = None
        self.lat = None
        self.lon = None
        self.alt_agl = 0.0
        self.vx_east = 0.0
        self.vy_north = 0.0
        self.vz_up = 0.0
        self.son_guncelleme = None

    def baglan(self) -> bool:
        print(f"[HEDEF MAVLINK] Baglaniliyor: {self.baglanti_adresi} ...")
        try:
            self.master = mavutil.mavlink_connection(self.baglanti_adresi, source_system=254)
            self.master.wait_heartbeat(timeout=8)
            self.master.mav.request_data_stream_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                10,
                1
            )
            print(f"[HEDEF MAVLINK] Baglandi (SysID: {self.master.target_system})")
            return True
        except Exception as e:
            print(f"[HEDEF MAVLINK HATA] Baglanilamadi: {e}")
            return False

    def guncelle(self) -> bool:
        if self.master is None:
            return False
        yeni = False
        while True:
            msg = self.master.recv_match(type=["GLOBAL_POSITION_INT"], blocking=False)
            if msg is None:
                break
            self.lat = msg.lat / 1e7
            self.lon = msg.lon / 1e7
            self.alt_agl = max(0.0, msg.relative_alt / 1000.0)
            # MAVLink GLOBAL_POSITION_INT: vx=North(cm/s), vy=East(cm/s), vz=Down(cm/s)
            self.vy_north = msg.vx / 100.0
            self.vx_east = msg.vy / 100.0
            self.vz_up = -msg.vz / 100.0
            self.son_guncelleme = time.time()
            yeni = True
        return yeni
