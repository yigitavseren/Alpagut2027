#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - Ucus Loglari ve Performans Metrikleri Analiz Araci (metrik_analiz.py)

Danisman geri bildirimi (Bolum 5 & 9 - 8 Aralik 2026 hedefi) icin asagidaki metrikleri hesaplar:
  1. Kilitlenme Yuzdesi ve TEKNOFEST 4s Kesintisiz Kilit Sayisi (Vurus Alani %50x%50)
  2. Piksel RMSE (Tespit edilen kareler & Gazebo GT tabanli tum FOV-ici takip kareleri)
  3. Hedef Yakalama Suresi (Kalkis sonu ARAMA baslangicindan ilk TAKIP anina kadar)
  4. FOV Ici Tespit Basarimi (Recall vs GT mesafe)
  5. Tespit Kayip Bosluklari Dagilimi (P50 / P90 / Max -> Komut Tutma suresi gerekcelendirmesi)
  6. Uctan Uca Gecikme Olcumu (Kare yasi + YOLO cikarim + toplam dongu ms)
  7. Monokuler Mesafe Kestirimi Hatasi (est_dist_m vs gt_dist_m)
"""

import os
import sys
import csv
import glob
import json
import math
import argparse
import numpy as np

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_PLT = True
except ImportError:
    HAS_PLT = False


def safe_float(val, default=np.nan):
    if val is None or val == "":
        return default
    try:
        return float(val)
    except ValueError:
        return default


def safe_int(val, default=0):
    if val is None or val == "":
        return default
    try:
        return int(float(val))
    except ValueError:
        return default


def analiz_et(csv_yolu, img_w=1280, img_h=720, out_dir="analiz_ciktilari"):
    meta_yolu = csv_yolu.replace(".csv", "_meta.json")
    meta = {}
    if os.path.exists(meta_yolu):
        with open(meta_yolu, "r", encoding="utf-8") as mf:
            meta = json.load(mf)

    rows = []
    with open(csv_yolu, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)

    if len(rows) < 2:
        print(f"[UYARI] Yetersiz veri ({len(rows)} satir): {csv_yolu}")
        return None

    # Zaman ve mod dizileri
    ts = np.array([safe_float(r["elapsed_s"]) for r in rows])
    dt_arr = np.diff(ts, prepend=ts[0])
    if len(dt_arr) > 1:
        dt_arr[0] = np.median(dt_arr[1:])
    dt_arr = np.clip(dt_arr, 0.0, 2.0)

    durumlar = [r["durum"] for r in rows]
    det_var = np.array([safe_int(r["det_var"]) for r in rows])
    bbox_w = np.array([safe_float(r.get("bbox_w"), 0.0) for r in rows])
    bbox_h = np.array([safe_float(r.get("bbox_h"), 0.0) for r in rows])
    err_x = np.array([safe_float(r["err_x"], 0.0) for r in rows])
    err_y = np.array([safe_float(r["err_y"], 0.0) for r in rows])

    gt_in_fov = np.array([safe_int(r.get("gt_in_fov", 0)) for r in rows])
    gt_dist = np.array([safe_float(r.get("gt_dist_m")) for r in rows])
    est_dist = np.array([safe_float(r.get("est_dist_m")) for r in rows])
    gt_u = np.array([safe_float(r.get("gt_proj_u")) for r in rows])
    gt_v = np.array([safe_float(r.get("gt_proj_v")) for r in rows])

    frame_age = np.array([safe_float(r.get("frame_age_ms"), 0.0) for r in rows])
    infer_ms = np.array([safe_float(r.get("infer_ms"), 0.0) for r in rows])
    loop_ms = np.array([safe_float(r.get("total_loop_ms"), 0.0) for r in rows])

    # Kalkis sonrasi aktif gorev maskesi (STATIK_TEST veya YER_TAKSI ise tamami aktif)
    statik_mi = all(d in ("STATIK_TEST", "YER_TAKSI") for d in durumlar)
    if statik_mi:
        aktif_mask = np.ones(len(rows), dtype=bool)
    else:
        aktif_mask = np.array([d != "KALKIS" for d in durumlar], dtype=bool)

    aktif_sure = float(np.sum(dt_arr[aktif_mask]))
    if aktif_sure <= 0:
        aktif_mask = np.ones(len(rows), dtype=bool)
        aktif_sure = float(np.sum(dt_arr))

    hfov_rad = safe_float(meta.get("hfov_rad", 0.80), 0.80)
    gt_kilit_max_m = 1.28 / (0.05 * 2.0 * math.tan(hfov_rad / 2.0))

    # 1. HEDEF YAKALAMA SURESI (ARAMA/TAKIP_KONUM -> ilk TAKIP veya ilk GT Vurus Alani girisi)
    arama_baslangic_t = None
    ilk_takip_t = None
    for idx_t, (t_val, d) in enumerate(zip(ts, durumlar)):
        if d in ("ARAMA", "TAKIP", "KOMUT_TUTMA", "TAKIP_KONUM") and arama_baslangic_t is None:
            arama_baslangic_t = t_val
        gt_kilit_an = (
            gt_in_fov[idx_t] == 1
            and not np.isnan(gt_u[idx_t])
            and abs(gt_u[idx_t] - img_w / 2.0) <= img_w * 0.25
            and abs(gt_v[idx_t] - img_h / 2.0) <= img_h * 0.25
            and (not np.isnan(gt_dist[idx_t]) and gt_dist[idx_t] <= gt_kilit_max_m)
        )
        if (d == "TAKIP" or gt_kilit_an) and ilk_takip_t is None and arama_baslangic_t is not None:
            ilk_takip_t = t_val
            break
    yakalama_suresi = (ilk_takip_t - arama_baslangic_t) if (arama_baslangic_t is not None and ilk_takip_t is not None) else np.nan

    # 2. KILITLENME METRIKLERI (TEKNOFEST Savasan IHA Vurus Alani: Merkez %50x%50 ve boyut >= %5)
    lim_x = img_w * 0.25
    lim_y = img_h * 0.25
    boyut_ok = (bbox_w >= img_w * 0.05) | (bbox_h >= img_h * 0.05)
    vurus_ici = aktif_mask & (det_var == 1) & boyut_ok & (np.abs(err_x) <= lim_x) & (np.abs(err_y) <= lim_y)
    dar_ici = aktif_mask & (det_var == 1) & boyut_ok & (np.abs(err_x) <= img_w * 0.125) & (np.abs(err_y) <= img_h * 0.125)

    # Konum takibi / GT tabanli kilitlenme (Gazebo GT vurus alani + HFOV'a gore >=%5 mesafe)
    gt_ex_all = np.where(~np.isnan(gt_u), gt_u - (img_w / 2.0), np.inf)
    gt_ey_all = np.where(~np.isnan(gt_v), gt_v - (img_h / 2.0), np.inf)
    gt_menzil_ok = np.where(~np.isnan(gt_dist), gt_dist <= gt_kilit_max_m, False)
    gt_vurus_ici = aktif_mask & (gt_in_fov == 1) & gt_menzil_ok & (np.abs(gt_ex_all) <= lim_x) & (np.abs(gt_ey_all) <= lim_y)
    gt_kilit_orani = (float(np.sum(dt_arr[gt_vurus_ici])) / aktif_sure) * 100.0 if aktif_sure > 0 else 0.0

    gt_4s_adet = 0
    gt_maks_s = 0.0
    gt_sayac = 0.0
    for icerde, dt_i in zip(gt_vurus_ici, dt_arr):
        if icerde:
            gt_sayac += dt_i
            gt_maks_s = max(gt_maks_s, gt_sayac)
            if gt_sayac >= 4.0:
                gt_4s_adet += 1
                gt_sayac = 0.0
        else:
            gt_sayac = 0.0

    kilit_suresi = float(np.sum(dt_arr[vurus_ici]))
    kilit_orani = (kilit_suresi / aktif_sure) * 100.0 if aktif_sure > 0 else 0.0
    dar_kilit_orani = (float(np.sum(dt_arr[dar_ici])) / aktif_sure) * 100.0 if aktif_sure > 0 else 0.0

    # 4 saniye kesintisiz kilit sayaci (TEKNOFEST tanimi)
    kesintisiz_kilit_sayisi = 0
    maks_kesintisiz_kilit = 0.0
    anlik_sayac = 0.0
    for icerde, dt_i in zip(vurus_ici, dt_arr):
        if icerde:
            anlik_sayac += dt_i
            maks_kesintisiz_kilit = max(maks_kesintisiz_kilit, anlik_sayac)
            if anlik_sayac >= 4.0:
                kesintisiz_kilit_sayisi += 1
                anlik_sayac = 0.0  # Basarili kilit tamamlandi, sayaci sifirla
        else:
            anlik_sayac = 0.0

    # 3. PIKSEL RMSE (Iki ayri tanim)
    tespit_mask = aktif_mask & (det_var == 1)
    if np.any(tespit_mask):
        rmse_x = float(np.sqrt(np.mean(err_x[tespit_mask] ** 2)))
        rmse_y = float(np.sqrt(np.mean(err_y[tespit_mask] ** 2)))
        rmse_tespit = float(np.sqrt(np.mean(err_x[tespit_mask] ** 2 + err_y[tespit_mask] ** 2)))
    else:
        rmse_x = rmse_y = rmse_tespit = np.nan

    # GT FOV-ici takip hatasi
    gt_takip_mask = aktif_mask & (gt_in_fov == 1) & (~np.isnan(gt_u)) & (~np.isnan(gt_v))
    if np.any(gt_takip_mask):
        gt_ex = gt_u[gt_takip_mask] - (img_w / 2.0)
        gt_ey = gt_v[gt_takip_mask] - (img_h / 2.0)
        rmse_gt_fov = float(np.sqrt(np.mean(gt_ex ** 2 + gt_ey ** 2)))
        fov_tespit_orani = float(np.mean(det_var[gt_takip_mask]) * 100.0)
    else:
        rmse_gt_fov = np.nan
        fov_tespit_orani = np.nan

    # 4. TESPIT KAYIP BOSLUKLARI (Komut Tutma suresi gerekcelendirmesi - Bolum 4.3)
    bosluk_sureleri = []
    takip_basladi = False
    bosluk_birikim = 0.0
    for i in range(len(rows)):
        if not aktif_mask[i]:
            continue
        if det_var[i] == 1:
            if takip_basladi and bosluk_birikim > 0.0:
                bosluk_sureleri.append(bosluk_birikim)
            takip_basladi = True
            bosluk_birikim = 0.0
        else:
            if takip_basladi and gt_in_fov[i] == 1:
                bosluk_birikim += dt_arr[i]
            elif takip_basladi and gt_in_fov[i] == 0 and np.isnan(gt_dist[i]):
                # GT yoksa aktif takip penceresi icindekini say
                if durumlar[i] in ("TAKIP", "KOMUT_TUTMA"):
                    bosluk_birikim += dt_arr[i]

    if bosluk_sureleri:
        bosluk_p50 = float(np.percentile(bosluk_sureleri, 50))
        bosluk_p90 = float(np.percentile(bosluk_sureleri, 90))
        bosluk_max = float(np.max(bosluk_sureleri))
    else:
        bosluk_p50 = bosluk_p90 = bosluk_max = 0.0

    # 5. MESAFE KESTIRIMI HATASI (est_dist vs gt_dist)
    dist_mask = (~np.isnan(est_dist)) & (~np.isnan(gt_dist)) & (gt_dist > 1.0)
    if np.any(dist_mask):
        d_err = np.abs(est_dist[dist_mask] - gt_dist[dist_mask])
        dist_mae = float(np.mean(d_err))
        dist_rmse = float(np.sqrt(np.mean(d_err ** 2)))
        dist_mape = float(np.mean(d_err / gt_dist[dist_mask]) * 100.0)
    else:
        dist_mae = dist_rmse = dist_mape = np.nan

    # 6. GECIKME OZETI
    ort_infer = float(np.mean(infer_ms))
    ort_loop = float(np.mean(loop_ms))
    p95_loop = float(np.percentile(loop_ms, 95))
    ort_fps = 1000.0 / ort_loop if ort_loop > 0 else 0.0

    sonuc = {
        "dosya": os.path.basename(csv_yolu),
        "senaryo": meta.get("senaryo", "?"),
        "gudum": meta.get("gudum", "goruntu_pid"),
        "ruzgar": meta.get("ruzgar_profili", "?"),
        "derotate": meta.get("derotate", False),
        "oracle": meta.get("oracle_gt", False),
        "sure_s": aktif_sure,
        "yakalama_s": yakalama_suresi,
        "kilit_orani_pct": kilit_orani,
        "dar_kilit_pct": dar_kilit_orani,
        "kesintisiz_4s_adet": kesintisiz_kilit_sayisi,
        "maks_kesintisiz_s": maks_kesintisiz_kilit,
        "gt_kilit_orani_pct": gt_kilit_orani,
        "gt_kilit_max_m": gt_kilit_max_m,
        "gt_4s_adet": gt_4s_adet,
        "gt_maks_s": gt_maks_s,
        "rmse_tespit_px": rmse_tespit,
        "rmse_x_px": rmse_x,
        "rmse_y_px": rmse_y,
        "rmse_gt_fov_px": rmse_gt_fov,
        "fov_recall_pct": fov_tespit_orani,
        "bosluk_p50_s": bosluk_p50,
        "bosluk_p90_s": bosluk_p90,
        "bosluk_max_s": bosluk_max,
        "dist_mae_m": dist_mae,
        "dist_mape_pct": dist_mape,
        "ort_infer_ms": ort_infer,
        "ort_loop_ms": ort_loop,
        "p95_loop_ms": p95_loop,
        "ort_fps": ort_fps,
    }

    # Grafik uret
    if HAS_PLT and out_dir:
        os.makedirs(out_dir, exist_ok=True)
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), dpi=140, sharex=True)
        axes[0].plot(ts, err_x, label="Hata X (px)", alpha=0.85)
        axes[0].plot(ts, err_y, label="Hata Y (px)", alpha=0.85)
        axes[0].axhline(lim_x, color="g", linestyle="--", linewidth=0.8, label="Vurus Alani X Siniri")
        axes[0].axhline(-lim_x, color="g", linestyle="--", linewidth=0.8)
        axes[0].set_ylabel("Piksel Hatasi (px)")
        axes[0].set_title(f"Ucus Takip Analizi: {sonuc['dosya']} (Senaryo: {sonuc['senaryo']})")
        axes[0].legend(loc="upper right", fontsize=8)
        axes[0].grid(True, alpha=0.3)

        if np.any(~np.isnan(gt_dist)):
            axes[1].plot(ts, gt_dist, label="Gazebo Gercek Mesafe (m)", color="#0D3B66", linewidth=1.8)
        if np.any(~np.isnan(est_dist)):
            axes[1].scatter(ts[~np.isnan(est_dist)], est_dist[~np.isnan(est_dist)], s=8, color="#E63946", alpha=0.5, label="Monokuler Kestirim (m)")
        axes[1].set_ylabel("Mesafe (m)")
        axes[1].legend(loc="upper right", fontsize=8)
        axes[1].grid(True, alpha=0.3)

        axes[2].plot(ts, loop_ms, label="Toplam Dongu Gecikmesi (ms)", color="#F4A261")
        axes[2].plot(ts, infer_ms, label="YOLO Cikarim Suresi (ms)", color="#2A9D8F")
        axes[2].set_ylabel("Gecikme (ms)")
        axes[2].set_xlabel("Gecen Sure (s)")
        axes[2].legend(loc="upper right", fontsize=8)
        axes[2].grid(True, alpha=0.3)

        plt.tight_layout()
        png_adi = os.path.splitext(os.path.basename(csv_yolu))[0] + "_analiz.png"
        png_yolu = os.path.join(out_dir, png_adi)
        plt.savefig(png_yolu)
        plt.close(fig)
        print(f"[GRAFIK] Kaydedildi -> {png_yolu}")

    return sonuc


def yazdir_rapor(sonuclar):
    print("\n" + "=" * 95)
    print("  ALPAGUT UCUS PERFORMANS VE METRIK OZETI")
    print("=" * 95)
    for s in sonuclar:
        print(f"\nDosya: {s['dosya']} | Gudum: {s['gudum']} | Senaryo: {s['senaryo']} | Ruzgar: {s['ruzgar']} | Derotate: {s['derotate']} | Oracle: {s['oracle']}")
        print(f"  Aktif Sure       : {s['sure_s']:.1f} s  | Ilk Yakalama Suresi: {s['yakalama_s']:.2f} s" if not np.isnan(s['yakalama_s']) else f"  Aktif Sure       : {s['sure_s']:.1f} s  | Ilk Yakalama: Tespit Yok")
        print(f"  Kilitlenme (YOLO): %{s['kilit_orani_pct']:.2f} (4s Kilit: {s['kesintisiz_4s_adet']} adet, Maks: {s['maks_kesintisiz_s']:.2f}s) | Hassas: %{s['dar_kilit_pct']:.2f}")
        print(f"  Kilitlenme (GT)  : %{s['gt_kilit_orani_pct']:.2f} (>=%5 / <={s.get('gt_kilit_max_m', 30.3):.1f}m Vurus Alani) | GT 4s Kilit: {s['gt_4s_adet']} adet (Maks: {s['gt_maks_s']:.2f}s)")
        print(f"  Piksel RMSE (Det): {s['rmse_tespit_px']:.1f} px (X: {s['rmse_x_px']:.1f}, Y: {s['rmse_y_px']:.1f}) | GT FOV-ici RMSE: {s['rmse_gt_fov_px']:.1f} px")
        print(f"  FOV-Ici Recall   : %{s['fov_recall_pct']:.2f} | Tespit Kayip Bosluk P50/P90/Max: {s['bosluk_p50_s']:.2f}s / {s['bosluk_p90_s']:.2f}s / {s['bosluk_max_s']:.2f}s")
        print(f"  Mesafe Kestirimi : MAE = {s['dist_mae_m']:.2f} m (%{s['dist_mape_pct']:.1f})")
        print(f"  Uctan Uca Gecikme: YOLO {s['ort_infer_ms']:.1f} ms | Dongu Ort {s['ort_loop_ms']:.1f} ms (P95: {s['p95_loop_ms']:.1f} ms, {s['ort_fps']:.1f} FPS)")
    print("=" * 95)


def main():
    parser = argparse.ArgumentParser(description="Alpagut Ucus Loglari Performans Analiz Araci")
    parser.add_argument("files", nargs="*", help="Analiz edilecek CSV log dosyalari (bos birakilirsa logs/*.csv taranir)")
    parser.add_argument("--out-dir", type=str, default="analiz_ciktilari", help="Grafik ve cikti klasoru")
    args = parser.parse_args()

    hedef_dosyalar = args.files if args.files else sorted(glob.glob("logs/ucus_*.csv"))
    if not hedef_dosyalar:
        print("[BILGI] Analiz edilecek 'logs/ucus_*.csv' dosyasi bulunamadi.")
        print("Once bir ucus testi kosun: python3 avci_otonom.py --senaryo hipodrom")
        sys.exit(0)

    sonuclar = []
    for fpath in hedef_dosyalar:
        res = analiz_et(fpath, out_dir=args.out_dir)
        if res:
            sonuclar.append(res)

    if sonuclar:
        yazdir_rapor(sonuclar)


if __name__ == "__main__":
    main()
