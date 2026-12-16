#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - RTX 4060 / GPU Uzerinde Ezberletmeden YOLOv8 Egitim Scripti

Ozellikler:
  1. siha_dataset (gercek IHA verisi) ile gazebo_veriseti (simulasyon pozitif + zor negatifler)
     icerigini karma_veriseti/ altinda birlestirir.
  2. Gazebo karelerini RASTGELE karistirmaz: farkli ucus senaryolarini veya zaman bloklarini
     ayirarak train/val sizintisini (ezberi) onler.
  3. Kucuk/uzak ucak tespiti icin imgsz=960, yatisi destekleyen augmentation ve
     patience=15 erken durdurma (early stopping) ile egitir.
"""

import os
import glob
import shutil
import argparse
import torch
from ultralytics import YOLO


def senaryo_adi_al(dosya_adi: str) -> str:
    """gz_<senaryo>_YYYYMMDD_HHMMSS_frame.jpg adindan senaryo adini cikarir."""
    taban = os.path.splitext(os.path.basename(dosya_adi))[0]
    parcalar = taban.split("_")
    # Son 3 parca tarih, saat, frame_id ise oncesi senaryodur
    if len(parcalar) >= 5 and parcalar[0] == "gz":
        return "_".join(parcalar[1:-3])
    return "genel"


def kopyala_cift(img_yolu: str, lbl_yolu: str, hedef_img_dir: str, hedef_lbl_dir: str, on_ek: str = ""):
    img_ad = on_ek + os.path.basename(img_yolu)
    lbl_ad = on_ek + os.path.splitext(os.path.basename(img_yolu))[0] + ".txt"
    shutil.copy2(img_yolu, os.path.join(hedef_img_dir, img_ad))
    if os.path.exists(lbl_yolu):
        shutil.copy2(lbl_yolu, os.path.join(hedef_lbl_dir, lbl_ad))
    else:
        with open(os.path.join(hedef_lbl_dir, lbl_ad), "w", encoding="utf-8"):
            pass


def karma_set_olustur(siha_dir: str, gazebo_dir: str, cikti_dir: str, gazebo_tekrar: int = 2):
    if os.path.exists(cikti_dir):
        shutil.rmtree(cikti_dir)

    for split in ("train", "valid"):
        os.makedirs(os.path.join(cikti_dir, split, "images"), exist_ok=True)
        os.makedirs(os.path.join(cikti_dir, split, "labels"), exist_ok=True)

    # 1. Gercek veri setini (siha_dataset) ekle
    siha_sayac = {"train": 0, "valid": 0}
    if os.path.isdir(siha_dir):
        for split in ("train", "valid"):
            imgs = sorted(glob.glob(os.path.join(siha_dir, split, "images", "*")))
            for img_p in imgs:
                kok = os.path.splitext(os.path.basename(img_p))[0]
                lbl_p = os.path.join(siha_dir, split, "labels", kok + ".txt")
                kopyala_cift(
                    img_p, lbl_p,
                    os.path.join(cikti_dir, split, "images"),
                    os.path.join(cikti_dir, split, "labels"),
                )
                siha_sayac[split] += 1

    # 2. Gazebo verisini sizinti (leakage) olmadan train/valid ayir
    gz_imgs = sorted(glob.glob(os.path.join(gazebo_dir, "images", "*.jpg")))
    gz_train, gz_valid = [], []
    if gz_imgs:
        gruplar = {}
        for p in gz_imgs:
            gruplar.setdefault(senaryo_adi_al(p), []).append(p)

        if len(gruplar) >= 2:
            # En az kareye sahip senaryoyu (tercihen kacis/rastgele) valid yap
            secenekler = sorted(gruplar.items(), key=lambda kv: len(kv[1]))
            val_senaryo = secenekler[0][0]
            for s_ad, plist in gruplar.items():
                if s_ad == val_senaryo:
                    gz_valid.extend(plist)
                else:
                    gz_train.extend(plist)
            print(f"[VERI BOLME] Senaryo bazli ayrim -> valid: '{val_senaryo}' ({len(gz_valid)} kare), train: {len(gz_train)} kare")
        else:
            # Tek senaryo varsa kronolojik son %20 kesintisiz blogu valid yap
            kesim = max(1, int(len(gz_imgs) * 0.80))
            gz_train = gz_imgs[:kesim]
            gz_valid = gz_imgs[kesim:]
            print(f"[VERI BOLME] Kronolojik blok ayrim -> train: {len(gz_train)} kare, valid: {len(gz_valid)} kare")

    for tekrar in range(max(1, gazebo_tekrar)):
        on_ek = f"r{tekrar}_" if tekrar > 0 else ""
        for img_p in gz_train:
            kok = os.path.splitext(os.path.basename(img_p))[0]
            lbl_p = os.path.join(gazebo_dir, "labels", kok + ".txt")
            kopyala_cift(
                img_p, lbl_p,
                os.path.join(cikti_dir, "train", "images"),
                os.path.join(cikti_dir, "train", "labels"),
                on_ek=on_ek,
            )

    for img_p in gz_valid:
        kok = os.path.splitext(os.path.basename(img_p))[0]
        lbl_p = os.path.join(gazebo_dir, "labels", kok + ".txt")
        kopyala_cift(
            img_p, lbl_p,
            os.path.join(cikti_dir, "valid", "images"),
            os.path.join(cikti_dir, "valid", "labels"),
        )

    yaml_yolu = os.path.join(cikti_dir, "data.yaml")
    with open(yaml_yolu, "w", encoding="utf-8") as yf:
        yf.write(
            f"path: {os.path.abspath(cikti_dir)}\n"
            f"train: train/images\n"
            f"val: valid/images\n"
            f"nc: 1\n"
            f"names: ['0']\n"
        )

    print(
        f"[KARMA SET] Hazir -> train: {siha_sayac['train']} gercek + {len(gz_train)*max(1,gazebo_tekrar)} gazebo | "
        f"valid: {siha_sayac['valid']} gercek + {len(gz_valid)} gazebo"
    )
    return yaml_yolu


def main():
    parser = argparse.ArgumentParser(description="Alpagut RTX 4060 Anti-Overfit YOLOv8 Egitim Scripti")
    parser.add_argument("--siha-dir", type=str, default="siha_dataset")
    parser.add_argument("--gazebo-dir", type=str, default="gazebo_veriseti")
    parser.add_argument("--karma-dir", type=str, default="karma_veriseti")
    parser.add_argument("--base", type=str, default="best.pt", help="Baslangic agirlik dosyasi (best.pt veya yolov8n.pt)")
    parser.add_argument("--imgsz", type=int, default=960, help="Kucuk hedef icin yuksek cozunurluk (960 veya 1280)")
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--patience", type=int, default=15, help="Ezberi onleyen erken durdurma esigi")
    parser.add_argument("--batch", type=int, default=-1, help="-1 VRAM'e gore otomatik secer")
    parser.add_argument("--gazebo-agirlik", type=int, default=2, help="Gazebo train tekrar katsayisi")
    args = parser.parse_args()

    yaml_yolu = karma_set_olustur(args.siha_dir, args.gazebo_dir, args.karma_dir, gazebo_tekrar=args.gazebo_agirlik)
    device = 0 if torch.cuda.is_available() else "cpu"
    print(f"[EGITIM] Cihaz: {device} | Model: {args.base} | imgsz={args.imgsz} | patience={args.patience}")

    model = YOLO(args.base)
    results = model.train(
        data=yaml_yolu,
        imgsz=args.imgsz,
        epochs=args.epochs,
        patience=args.patience,
        batch=args.batch,
        device=device,
        project="runs/alpagut",
        name="rtx4060_karma",
        exist_ok=True,
        degrees=25.0,
        scale=0.5,
        translate=0.1,
        hsv_h=0.015,
        hsv_s=0.5,
        hsv_v=0.4,
        fliplr=0.5,
        mosaic=1.0,
        close_mosaic=10,
    )

    en_iyi = os.path.join(str(results.save_dir), "weights", "best.pt")
    if os.path.exists(en_iyi):
        shutil.copy2(en_iyi, "yeni_best.pt")
        print(f"\n[TAMAM] Yeni model hazir -> {os.path.abspath('yeni_best.pt')}")
        print("VM'ye donunce mevcut best.pt'nin yerine kopyalayip test edebilirsin.")


if __name__ == "__main__":
    main()
