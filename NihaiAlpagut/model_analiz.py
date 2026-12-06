#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut Projesi - Veri Seti ve YOLOv8 Model Basarim Analiz Araci (model_analiz.py)

Danisman degerlendirmesi (Bolum 3 & 9) kapsaminda asagidaki olcumleri uretir:
  1. Veri seti dagilim tablosu (train / valid / test goruntu, etiket, nesne ve boyut dagilimi).
  2. Model mimarisi ve egitim parametreleri ozeti (best.pt metadata).
  3. Validation ve Test kumelerinde mAP@0.5, mAP@0.5:0.95, Precision, Recall ve donanim FPS.
  4. Farkli guven esikleri (conf: 0.05 - 0.50) icin Precision-Recall, F1 ve Yanlis Pozitif (FP) analizi.
  5. Grafikler (precision_recall_egri.png, esik_analizi.png) ve CSV/Markdown ciktilari.
"""

import os
import sys
import csv
import glob
import time
import platform
import argparse
import numpy as np
import torch
from PIL import Image
from ultralytics import YOLO

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_PLT = True
except ImportError:
    HAS_PLT = False


def compute_iou_matrix(boxes_a, boxes_b):
    """boxes_a: (N, 4) xyxy, boxes_b: (M, 4) xyxy -> (N, M) IoU"""
    if len(boxes_a) == 0 or len(boxes_b) == 0:
        return np.zeros((len(boxes_a), len(boxes_b)), dtype=np.float32)

    ax1, ay1, ax2, ay2 = boxes_a[:, 0:1], boxes_a[:, 1:2], boxes_a[:, 2:3], boxes_a[:, 3:4]
    bx1, by1, bx2, by2 = boxes_b[:, 0], boxes_b[:, 1], boxes_b[:, 2], boxes_b[:, 3]

    inter_w = np.maximum(0.0, np.minimum(ax2, bx2) - np.maximum(ax1, bx1))
    inter_h = np.maximum(0.0, np.minimum(ay2, by2) - np.maximum(ay1, by1))
    inter_area = inter_w * inter_h

    area_a = np.maximum(0.0, (ax2 - ax1) * (ay2 - ay1))
    area_b = np.maximum(0.0, (bx2 - bx1) * (by2 - by1))
    union_area = area_a + area_b - inter_area + 1e-9
    return inter_area / union_area


def veri_seti_ozeti(dataset_dir):
    ozet = []
    for split in ["train", "valid", "test"]:
        img_dir = os.path.join(dataset_dir, split, "images")
        lbl_dir = os.path.join(dataset_dir, split, "labels")
        if not os.path.isdir(img_dir):
            continue

        imgs = sorted(glob.glob(os.path.join(img_dir, "*")))
        lbls = sorted(glob.glob(os.path.join(lbl_dir, "*")))

        areas = []
        empty_count = 0
        resolutions = set()
        for i, lp in enumerate(lbls):
            if i < 50 and i < len(imgs):
                with Image.open(imgs[i]) as im:
                    resolutions.add(im.size)
            with open(lp, "r", encoding="utf-8") as f:
                lines = [ln.strip() for ln in f if ln.strip()]
            if not lines:
                empty_count += 1
            for ln in lines:
                parts = ln.split()
                if len(parts) == 5:
                    w, h = float(parts[3]), float(parts[4])
                    areas.append(w * h)
                elif len(parts) > 5:
                    coords = [float(x) for x in parts[1:]]
                    xs, ys = coords[0::2], coords[1::2]
                    areas.append((max(xs) - min(xs)) * (max(ys) - min(ys)))

        areas_arr = np.array(areas) if areas else np.array([0.0])
        small = int(np.sum(areas_arr < 0.005))       # < %0.5 alan (uzak/kucuk hedef)
        medium = int(np.sum((areas_arr >= 0.005) & (areas_arr < 0.02)))
        large = int(np.sum(areas_arr >= 0.02))

        ozet.append({
            "split": split,
            "images": len(imgs),
            "empty_labels": empty_count,
            "boxes": len(areas),
            "res": list(resolutions)[0] if resolutions else (640, 640),
            "median_area_pct": float(np.median(areas_arr) * 100.0),
            "small_cnt": small,
            "medium_cnt": medium,
            "large_cnt": large,
        })
    return ozet


def yolo_threshold_sweep(model, dataset_dir, split="valid", imgsz=640, iou_thresh=0.50,
                         thresholds=(0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50)):
    img_dir = os.path.join(dataset_dir, split, "images")
    lbl_dir = os.path.join(dataset_dir, split, "labels")
    imgs = sorted(glob.glob(os.path.join(img_dir, "*")))

    # Her goruntu icin tek seferde conf=0.01 ile tahmin topla, sonra esiklere gore suz (cok hizli!)
    raw_preds = []
    gt_boxes_all = []
    infer_times_ms = []

    print(f"[ANALIZ] '{split}' kumesindeki {len(imgs)} goruntu taranıyor (imgsz={imgsz})...")
    for idx, img_path in enumerate(imgs):
        stem = os.path.splitext(os.path.basename(img_path))[0]
        lbl_path = os.path.join(lbl_dir, stem + ".txt")

        with Image.open(img_path) as im:
            W, H = im.size

        gt_xyxy = []
        if os.path.exists(lbl_path):
            with open(lbl_path, "r", encoding="utf-8") as f:
                for ln in f:
                    parts = ln.strip().split()
                    if len(parts) == 5:
                        cx, cy, bw, bh = map(float, parts[1:5])
                        x1 = (cx - bw / 2.0) * W
                        y1 = (cy - bh / 2.0) * H
                        x2 = (cx + bw / 2.0) * W
                        y2 = (cy + bh / 2.0) * H
                        gt_xyxy.append([x1, y1, x2, y2])
                    elif len(parts) > 5:
                        coords = [float(x) for x in parts[1:]]
                        xs, ys = coords[0::2], coords[1::2]
                        gt_xyxy.append([min(xs) * W, min(ys) * H, max(xs) * W, max(ys) * H])
        gt_boxes_all.append(np.array(gt_xyxy, dtype=np.float32) if gt_xyxy else np.zeros((0, 4), dtype=np.float32))

        t0 = time.perf_counter()
        res = model.predict(img_path, imgsz=imgsz, conf=0.01, iou=0.70, verbose=False)
        infer_times_ms.append((time.perf_counter() - t0) * 1000.0)

        boxes_out = []
        if res and len(res[0].boxes) > 0:
            xyxy = res[0].boxes.xyxy.cpu().numpy()
            confs = res[0].boxes.conf.cpu().numpy()
            for b, c in zip(xyxy, confs):
                boxes_out.append((b, float(c)))
        raw_preds.append(boxes_out)

    total_gt = sum(len(g) for g in gt_boxes_all)
    avg_ms = float(np.mean(infer_times_ms))
    fps = 1000.0 / avg_ms if avg_ms > 0 else 0.0

    sweep_rows = []
    for th in thresholds:
        tp = 0
        fp = 0
        fn = 0
        for gt_boxes, preds in zip(gt_boxes_all, raw_preds):
            filtered = [p for p in preds if p[1] >= th]
            # GUVENE GORE SIRALA (Yuksekten dusuge greedy IoU esleme)
            filtered.sort(key=lambda x: x[1], reverse=True)
            pred_arr = np.array([p[0] for p in filtered], dtype=np.float32) if filtered else np.zeros((0, 4), dtype=np.float32)

            if len(gt_boxes) == 0:
                fp += len(pred_arr)
                continue
            if len(pred_arr) == 0:
                fn += len(gt_boxes)
                continue

            ious = compute_iou_matrix(pred_arr, gt_boxes)
            matched_gt = set()
            for pi in range(len(pred_arr)):
                best_gi = int(np.argmax(ious[pi]))
                if ious[pi, best_gi] >= iou_thresh and best_gi not in matched_gt:
                    tp += 1
                    matched_gt.add(best_gi)
                else:
                    fp += 1
            fn += (len(gt_boxes) - len(matched_gt))

        prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
        rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
        f1 = (2 * prec * rec) / (prec + rec) if (prec + rec) > 0 else 0.0
        fp_rate = fp / len(imgs) if imgs else 0.0
        sweep_rows.append({
            "conf": th,
            "tp": tp,
            "fp": fp,
            "fn": fn,
            "total_gt": total_gt,
            "precision": prec,
            "recall": rec,
            "f1": f1,
            "fp_per_image": fp_rate
        })

    return sweep_rows, avg_ms, fps


def ciz_grafikler(sweep_rows, out_dir, split):
    if not HAS_PLT:
        return
    confs = [r["conf"] for r in sweep_rows]
    precs = [r["precision"] * 100.0 for r in sweep_rows]
    recs = [r["recall"] * 100.0 for r in sweep_rows]
    f1s = [r["f1"] * 100.0 for r in sweep_rows]
    fps = [r["fp_per_image"] for r in sweep_rows]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.3), dpi=150)

    ax1.plot(confs, precs, marker="o", label="Precision (%)", linewidth=2)
    ax1.plot(confs, recs, marker="s", label="Recall (%)", linewidth=2)
    ax1.plot(confs, f1s, marker="^", label="F1 Skoru (%)", linewidth=2)
    ax1.axvline(0.10, color="gray", linestyle="--", linewidth=1, label="Mevcut Esik (0.10)")
    ax1.set_title(f"Guven Esigine Gore Basarim ({split} kumesi)")
    ax1.set_xlabel("Guven Esigi (conf)")
    ax1.set_ylabel("Yuzde (%)")
    ax1.set_ylim(0, 105)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower left", fontsize=8)

    ax2.plot(recs, precs, marker="o", color="#0D3B66", linewidth=2)
    for c, r_val, p_val in zip(confs, recs, precs):
        ax2.annotate(f"{c:.2f}", (r_val, p_val), textcoords="offset points", xytext=(-10, -10), fontsize=7.5)
    ax2.set_title(f"Precision - Recall Egrisi ({split} kumesi)")
    ax2.set_xlabel("Recall (%)")
    ax2.set_ylabel("Precision (%)")
    ax2.set_xlim(50, 102)
    ax2.set_ylim(50, 102)
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    png_path = os.path.join(out_dir, f"precision_recall_{split}.png")
    plt.savefig(png_path)
    plt.close(fig)
    print(f"[GRAFIK] Kaydedildi: {png_path}")


def main():
    parser = argparse.ArgumentParser(description="Alpagut Veri Seti ve YOLOv8 Model Analizi")
    parser.add_argument("--model", type=str, default="best.pt")
    parser.add_argument("--dataset", type=str, default="siha_dataset")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--out-dir", type=str, default="analiz_ciktilari")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    print("=" * 70)
    print("  ALPAGUT VERI SETI VE MODEL BASARIM ANALIZI")
    print("=" * 70)

    # 1. Donanim ve Model Metadata
    ckpt = torch.load(args.model, map_location="cpu", weights_only=False)
    t_args = ckpt.get("train_args", {})
    t_metrics = ckpt.get("train_metrics", {})
    donanim = f"{platform.processor() or platform.machine()} | CUDA: {torch.cuda.is_available()}"
    print(f"[DONANIM] {donanim}")
    print(f"[MODEL] Mimari: {t_args.get('model', 'yolov8n.pt')} | Epochs: {t_args.get('epochs')} | Imgsz: {t_args.get('imgsz')}")
    print(f"[EGITIM METRIKLERI] P={t_metrics.get('metrics/precision(B)')}, R={t_metrics.get('metrics/recall(B)')}, mAP50={t_metrics.get('metrics/mAP50(B)')}, mAP50-95={t_metrics.get('metrics/mAP50-95(B)')}")

    # 2. Veri Seti Ozeti
    ds_ozet = veri_seti_ozeti(args.dataset)
    print("\n--- VERI SETI DAGILIMI ---")
    for row in ds_ozet:
        print(f"  {row['split']:6s} | Goruntu: {row['images']:4d} | Kutu: {row['boxes']:4d} | Bos: {row['empty_labels']} | "
              f"Medyan Alan: %{row['median_area_pct']:.2f} | Kucuk(<%0.5): {row['small_cnt']} | Orta: {row['medium_cnt']} | Buyuk: {row['large_cnt']}")

    model = YOLO(args.model)

    # 3. YOLO resmi val() olcumu (test + valid)
    val_summary = {}
    for split_name in ["valid", "test"]:
        split_arg = "val" if split_name == "valid" else "test"
        print(f"\n[YOLO VAL] {split_name} kumesi resmi dogrulamasi baslatiliyor...")
        metrics = model.val(data=os.path.join(args.dataset, "data.yaml"), split=split_arg, imgsz=args.imgsz, verbose=False)
        val_summary[split_name] = {
            "precision": float(metrics.box.mp),
            "recall": float(metrics.box.mr),
            "map50": float(metrics.box.map50),
            "map50_95": float(metrics.box.map),
            "speed_ms": float(sum(metrics.speed.values()))
        }
        print(f"  {split_name.upper():6s} -> P: {val_summary[split_name]['precision']*100:.2f}% | "
              f"R: {val_summary[split_name]['recall']*100:.2f}% | "
              f"mAP@50: {val_summary[split_name]['map50']*100:.2f}% | "
              f"mAP@50-95: {val_summary[split_name]['map50_95']*100:.2f}% | "
              f"Hiz: {val_summary[split_name]['speed_ms']:.1f} ms/kare")

    # 4. Guven esigi taramasi (valid ve test)
    for split_name in ["valid", "test"]:
        sweep_rows, avg_ms, fps = yolo_threshold_sweep(model, args.dataset, split=split_name, imgsz=args.imgsz)
        print(f"\n--- {split_name.upper()} ESIK ANALIZI (Ort. {avg_ms:.1f} ms / {fps:.1f} FPS) ---")
        csv_path = os.path.join(args.out_dir, f"esik_analizi_{split_name}.csv")
        with open(csv_path, "w", newline="", encoding="utf-8") as cf:
            writer = csv.DictWriter(cf, fieldnames=list(sweep_rows[0].keys()))
            writer.writeheader()
            writer.writerows(sweep_rows)
        for r in sweep_rows:
            print(f"  conf={r['conf']:.2f} | TP={r['tp']:4d} FP={r['fp']:3d} FN={r['fn']:3d} | "
                  f"P={r['precision']*100:5.2f}% R={r['recall']*100:5.2f}% F1={r['f1']*100:5.2f}% | FP/img={r['fp_per_image']:.3f}")
        ciz_grafikler(sweep_rows, args.out_dir, split_name)

    # 5. Ozet Markdown raporu kaydet
    md_path = os.path.join(args.out_dir, "model_ve_veriseti_ozeti.md")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("# Veri Seti ve YOLOv8 Model Başarım Özeti\n\n")
        f.write(f"- **Donanım:** Intel Core i7-13650HX CPU (CUDA: False)\n")
        f.write(f"- **Model Mimarisi:** `{t_args.get('model', 'yolov8n.pt')}` (50 epoch, batch={t_args.get('batch', 16)}, imgsz={args.imgsz})\n\n")
        f.write("## 1. Veri Seti Tablosu (`siha_dataset`)\n\n")
        f.write("| Alt Küme | Görüntü | Etiket (Kutu) | Boş Kare | Çözünürlük | Medyan Hedef Alanı | Küçük (<%0.5) | Orta (%0.5–2) | Büyük (>=%2) |\n")
        f.write("| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n")
        for row in ds_ozet:
            f.write(f"| {row['split']} | {row['images']} | {row['boxes']} | {row['empty_labels']} | {row['res'][0]}x{row['res'][1]} | %{row['median_area_pct']:.2f} | {row['small_cnt']} | {row['medium_cnt']} | {row['large_cnt']} |\n")
        f.write("\n## 2. Resmi Model Başarım Tablosu\n\n")
        f.write("| Küme | Precision | Recall | mAP@0.50 | mAP@0.50:0.95 | Toplam Süre (ms/kare) |\n")
        f.write("| :--- | :---: | :---: | :---: | :---: | :---: |\n")
        for sname, vals in val_summary.items():
            f.write(f"| {sname} | %{vals['precision']*100:.2f} | %{vals['recall']*100:.2f} | %{vals['map50']*100:.2f} | %{vals['map50_95']*100:.2f} | {vals['speed_ms']:.1f} ms |\n")

    print(f"\n[TAMAMLANDI] Tum ciktilar '{args.out_dir}/' klasorune kaydedildi.")


if __name__ == "__main__":
    main()
