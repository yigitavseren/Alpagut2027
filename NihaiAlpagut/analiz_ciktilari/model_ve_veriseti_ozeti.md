# Veri Seti ve YOLOv8 Model Başarım Özeti

- **Donanım:** Intel Core i7-13650HX CPU (CUDA: False)
- **Model Mimarisi:** `yolov8n.pt` (50 epoch, batch=16, imgsz=640)

## 1. Veri Seti Tablosu (`siha_dataset`)

| Alt Küme | Görüntü | Etiket (Kutu) | Boş Kare | Çözünürlük | Medyan Hedef Alanı | Küçük (<%0.5) | Orta (%0.5–2) | Büyük (>=%2) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| train | 3622 | 3701 | 0 | 640x640 | %9.41 | 97 | 577 | 3027 |
| valid | 677 | 685 | 0 | 640x640 | %11.02 | 22 | 97 | 566 |
| test | 225 | 233 | 0 | 640x640 | %10.06 | 5 | 30 | 198 |

## 2. Resmi Model Başarım Tablosu

| Küme | Precision | Recall | mAP@0.50 | mAP@0.50:0.95 | Toplam Süre (ms/kare) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| valid | %94.90 | %92.40 | %96.71 | %63.75 | 95.5 ms |
| test | %95.42 | %89.45 | %96.17 | %62.46 | 70.6 ms |
