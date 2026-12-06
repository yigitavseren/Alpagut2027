# Prof. Dr. Erdinç UZUN Değerlendirmesine Göre Yakalama & Teslim Eylem Planı

**Mevcut Tarih:** 6 Aralık 2026  
**Durum Özeti:** 3 Aralık hedefli **uçuş loglama + Gazebo Ground Truth kaydı** ve 8 Aralık hedefli **veri seti + model başarım + precision-recall eşik analizi** ve **metrik/senaryo altyapısı** bugün (6 Aralık) itibarıyla kodlanıp çalıştırılmıştır. Şimdi 8 Aralık ve 15 Aralık teslimleri için kalan adımlar gün gün planlanmıştır.

---

## 1. Bugün (6 Aralık) Tamamlananlar — "3 Aralık Açığı Kapatıldı + 8 Aralık Altyapısı Hazır"

### A. Uçuş Loglama ve Gazebo Ground Truth Altyapısı ([avci_otonom.py](file:///home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut/avci_otonom.py))
Hocanın Bölüm 2 (a–d) ve Bölüm 4 maddelerinin tamamı canlı koda eklendi:
- **Otomatik CSV + Meta JSON Loglama (`logs/ucus_<senaryo>_<tarih>.csv`):**
  - `(a)` Her karede `det_var`, `det_conf`, `bbox_x1..y2`, `det_cx, det_cy`, `bbox_w, bbox_h`
  - `(b)` Piksel hatası `err_x, err_y`, normalize hata, `cmd_roll_deg, cmd_pitch_deg, cmd_thrust` ve durum makinesi modu (`KALKIS`, `ARAMA`, `TAKIP`, `KOMUT_TUTMA`)
  - `(c)` MAVLink telemetrileri (`ATTITUDE` ile `roll/pitch/yaw` + `GLOBAL_POSITION_INT` + `VFR_HUD`)
  - `(d)` **Gazebo Gerçek Hedef Konumu (`GazeboPoseAlici`):** `/world/runway/pose/info` üzerinden `mini_talon_vtail` ve `kukla` 3B konumları alınarak `gt_dist_m`, `gt_az_deg`, `gt_el_deg`, `gt_proj_u, gt_proj_v` ve `gt_in_fov` hesaplanır.
  - **Uçtan Uca Gecikme Ölçümü (Bölüm 4.4):** `frame_age_ms`, `infer_ms`, `total_loop_ms`
  - **Terminoloji ve Opsiyonel İyileştirmeler:** `TAHMINI_TAKIP` $\rightarrow$ `KOMUT_TUTMA`, `IBVS` $\rightarrow$ `Görüntü Tabanlı PID Güdümü`, ayrıca `--derotate` (roll derotasyonu) ve `--oracle` (Gazebo GT baz yöntem / kahin güdüm) bayrakları eklendi.

### B. 3 Test Senaryosu ([kukla_otonom.py](file:///home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut/kukla_otonom.py)) ve Metrik Analizi ([metrik_analiz.py](file:///home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut/metrik_analiz.py))
- Kukla simülatörüne `--mode hipodrom` yanına otonom `--mode kacis` ve seed'li `--mode rastgele` eklendi.
- `metrik_analiz.py` aşağıdaki resmi metrikleri tek komutla hesaplar ve grafik çizer:
  - **Kilitlenme Tanımı (TEKNOFEST Savaşan İHA uyumlu):** Görüntü merkezindeki %50×%50 Hedef Vuruş Alanı (`|err_x| <= 320 px, |err_y| <= 180 px` @ 720p) içinde kalma oranı (%) ve kesintisiz $\ge 4.0\text{s}$ kilitlenme adedi.
  - **Piksel RMSE:** Yalnızca tespit edilen karelerde (`RMSE_tespit_px`) ve Gazebo GT projeksiyonuyla FOV içi tüm takip süresinde (`RMSE_gt_fov_px`).
  - **Hedef Yakalama Süresi:** `ARAMA` başlangıcından ilk `TAKIP` anına kadar geçen süre (s).
  - **Kayıp Boşlukları Dağılımı:** P50 / P90 / Max boşluk süreleri (`KOMUT_TUTMA` = 0.85s parametresini logdan gerekçelendirmek için).

### C. Veri Seti ve YOLOv8 Model Başarım + Eşik Analizi ([model_analiz.py](file:///home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut/model_analiz.py))
`best.pt` (`yolov8n.pt`, 50 epoch, imgsz=640) modeli **Intel Core i7-13650HX CPU (CUDA: False)** üzerinde `siha_dataset` (`valid`: 677 kare, `test`: 225 kare) ile doğrudan test edildi:

#### 1. Veri Seti Dağılım Tablosu (`siha_dataset`, 640×640, Tek Sınıf: `0`)
| Alt Küme | Görüntü | Etiket Kutu | Medyan Hedef Alanı | Küçük (<%0.5) | Orta (%0.5–2) | Büyük (≥%2) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `train` | 3622 (%80.1) | 3701 | %9.41 | 97 (%2.6) | 577 (%15.6) | 3027 (%81.8) |
| `valid` | 677 (%15.0) | 685 | %11.02 | 22 (%3.2) | 97 (%14.2) | 566 (%82.6) |
| `test` | 225 (%5.0) | 233 | %10.06 | 5 (%2.1) | 30 (%12.9) | 198 (%85.0) |

> **Önemli Bulgu:** Veri setindeki etiketlerin yalnızca %2.1–3.2'si küçük nesne (<%0.5 alan) sınıfındadır; uzak hedefte güvenin düşmesinin temel nedeni bu sınıf dengesizliğidir. (Ayrıca Roboflow verisindeki etiketlerin ~%23'ü segmentasyon poligonu içerdiğinden YOLO uyarı üretmektedir.)

#### 2. Model Başarım Tablosu (`imgsz=640`, i7-13650HX CPU)
| Küme | Precision | Recall | mAP@0.50 | mAP@0.50:0.95 | Süre (ms/kare) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `valid` (677 kare) | %94.90 | %92.40 | %96.71 | %63.75 | 95.5 ms (~10.5 FPS) |
| `test` (225 kare) | %95.42 | %89.45 | %96.17 | %62.46 | 70.6 ms (~14.2 FPS) |

#### 3. Güven Eşiği Taraması (`valid`, 677 kare, IoU=0.50, ort. 79.8 ms / 12.5 FPS)
| `conf` Eşiği | TP | FP | FN | Precision | Recall | F1 Skoru | FP / Kare |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0.05** | 672 | 433 | 13 | %60.81 | %98.10 | %75.08 | 0.640 |
| **0.10** *(eski)* | 669 | 275 | 16 | %70.87 | %97.66 | %82.14 | 0.406 |
| **0.15** | 664 | 165 | 21 | %80.10 | %96.93 | %87.71 | 0.244 |
| **0.20** | 655 | 103 | 30 | %86.41 | %95.62 | %90.78 | 0.152 |
| **0.25** | 649 | 70 | 36 | %90.26 | %94.74 | %92.45 | 0.103 |
| **0.30** | 635 | 52 | 50 | %92.43 | %92.70 | %92.57 | 0.077 |
| **0.40** *(en yüksek F1)* | 619 | 30 | 66 | %95.38 | %90.36 | **%92.80** | 0.044 |
| **0.50** | 598 | 19 | 87 | %96.92 | %87.30 | %91.86 | 0.028 |

> **Hocanın Teşhisinin Kanıtı:** Eşiği `0.25`'ten `0.10`'a düşürmek Recall'ı yalnızca **+2.92 puan** artırırken (%94.74 $\rightarrow$ %97.66), kare başına yanlış pozitifi **4 katına** çıkarmaktadır (`0.103` $\rightarrow$ `0.406` FP/kare). En dengeli F1 noktası `0.30–0.40` bandındadır.

---

## 2. Yarın — 8 Aralık (Pazar–Salı) Yetişme Planı

### Adım 1 (Yarın Sabah / Akşam — ~45 dk): İlk Ölçümlü Simülasyon Uçuşları (3 Senaryo + Oracle Baz)
Her senaryoyu 2-3 dakika koşturup CSV loglarını topla:
1. **Hipodrom Senaryosu:**
   - Kukla: `python3 kukla_otonom.py --mode hipodrom`
   - Avcı: `python3 avci_otonom.py --senaryo hipodrom --conf 0.25`
2. **Kaçış Senaryosu:**
   - Kukla: `python3 kukla_otonom.py --mode kacis`
   - Avcı: `python3 avci_otonom.py --senaryo kacis --conf 0.25`
3. **Rastgele Senaryo:**
   - Kukla: `python3 kukla_otonom.py --mode rastgele --seed 42`
   - Avcı: `python3 avci_otonom.py --senaryo rastgele --conf 0.25`
4. **Kahin Baz Yöntem (Oracle Baseline — Hipodrom & Kaçış):**
   - Avcı: `python3 avci_otonom.py --senaryo hipodrom_oracle --oracle`
5. **Tüm Logların Otomatik Metrik Analizi:**
   ```bash
   python3 metrik_analiz.py
   ```

### Adım 2 (8 Aralık Salı Akşamı): Hocaya Ara Bilgilendirme / Kısa Durum Paylaşımı + ÇMF-AI-LAB Erişim Talebi
- Hocaya e-posta/görüşme ile:
  1. Loglama altyapısının, veri seti + PR eşik analizinin ve ilk Hipodrom/Kaçış metrik sonuçlarının çıktığını bildir.
  2. **ÇMF-AI-LAB (`cmf-ai-lab.nku.edu.tr`) erişim talebini** mutlaka bu mesajda iste (15 Aralık eğitimleri için zaman kaybetmemek adına kritik!).

---

## 3. 9–15 Aralık (İlerleme Raporu 2 Teslim Haftası) Planı

| Gün | Görevler | Çıktı |
| :--- | :--- | :--- |
| **9–10 Aralık** | **1) ÇMF-AI-LAB Karşılaştırmalı Eğitim:** `yolov8n / yolov8s / yolov8m` (ve `imgsz=640 vs 960`) eğitimi; uzak hedef örnekleri artırma (simülasyon kayıtlarından ek kare). | mAP / küçük nesne recall / hız tablosu |
| **11 Aralık** | **2) Derotasyon & Komut Tutma Gerekçesi:** Loglardan kayıp boşluğu P90 süresini çıkar; `--derotate` açık/kapalı hipodrom ve kaçış kıyaslaması yap; rüzgar profilleri (`SIM_WIND_SPD = 5`, `10 m/s`) ile testleri tekrarla. | Ablasyon tablosu (Komut Tutma, Derotasyon, Rüzgar) |
| **12–13 Aralık** | **3) Mesafe Kestirimi & Kalman Filtresi:** `gt_dist_m` vs monoküler kestirimin hatasını mesafe bantlarına göre çıkar; görüntü düzlemi sabit hız **Doğrusal Kalman Filtresi** ekle ve açık/kapalı kıyasla. | Mesafe hata grafiği + Kalman ablasyonu |
| **14 Aralık** | **4) İlerleme Raporu 1 Revizesi + İlerleme Raporu 2 + Proje Formu & Literatür:** Gecikme beyanı düzeltmesi, Tunahan–Yiğit iş bölümü, GitHub repo & model release linki, LaTeX temizliği, hakemli akademik makale kaynakçası (Chaumette, Welch & Bishop, Beard & McLain, Roysdon, Park vb.). | `İlerleme Raporu 2 PDF` + Güncel Proje Bilgi Formu |
| **15 Aralık** | **Teslim Günü:** Tüm sayısal tablolar, grafikler, repo sürümü ve revize belgelerle İlerleme Raporu 2 teslimi. | Tam puanlık, veri destekli teslim |
