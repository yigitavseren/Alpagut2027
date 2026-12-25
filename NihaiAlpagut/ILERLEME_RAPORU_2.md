# BİTİRME PROJESİ İLERLEME RAPORU

| Rapor No: 2 / 6 | Raporlama Dönemi: 24.11.2026 – 25.12.2026 |
| :--- | :--- |
| **Proje Adı** | Alpagut: Sabit Kanatlı İHA için Derin Öğrenme, Görüntü Tabanlı Kontrol ve 3B Kalman Destekli Otonom Hava Hedefi Takip Sistemi |
| **Öğrenci(ler)** | 1. Yiğit AVSEREN (No: 2230656011)  2. Tunahan MUTLU (No: 2230656613) |
| **Danışman** | Prof. Dr. Erdinç UZUN |
| **Rapor Tarihi** | 25.12.2026 |

---

### 1. Bu Dönemde Yapılan Çalışmalar
*Raporlama döneminde tamamlanan görevleri, yazılan kodları ve üretilen çıktıları açıklayınız.*

İlerleme Raporu 1 danışman değerlendirmesi doğrultusunda bu dönemde nitel iddiaların tamamı zaman damgalı uçuş logları, veri seti/eşik analizleri ve çoklu senaryo ölçümleriyle sayısal kanıta bağlanmıştır. Tamamlanan çalışmalar aşağıda özetlenmiştir:

1. **Zaman Damgalı Uçuş Loglama, Gazebo Ground Truth (GT) ve Metrik Analizi (`avci_otonom.py`, `metrik_analiz.py`):**
   - Her karede tespit (`det_var`, `det_conf`, `bbox_x1..y2`, `det_cx`, `det_cy`, `bbox_w`, `bbox_h`), piksel hatası (`err_x`, `err_y`), kontrol komutları (`cmd_roll_deg`, `cmd_pitch_deg`, `cmd_thrust`), durum makinesi modu (`KALKIS`, `ARAMA`, `TAKIP`, `TAKIP_KONUM`, `KOMUT_TUTMA`), MAVLink telemetrisi (`GLOBAL_POSITION_INT`, `ATTITUDE`, `VFR_HUD`) ve Gazebo gerçek hedef konumu (`GazeboPoseAlici`: `gt_dist_m`, `gt_az_deg`, `gt_el_deg`, `gt_proj_u`, `gt_proj_v`, `gt_in_fov`) CSV + `_meta.json` (senaryo, rüzgar, kazançlar, git commit) olarak kaydedilmeye başlanmıştır.
   - Uçtan uca gecikme (`frame_age_ms`, `infer_ms`, `total_loop_ms`) doğrudan ölçülmüştür.
   - Resmi metrik tanımları yapılmıştır: **Kilitlenme** TEKNOFEST Savaşan İHA tanımına göre hedefin görüntü merkezindeki %50x%50 Vuruş Alanı (`|err_x| <= 320 px, |err_y| <= 180 px`, 1280x720) içinde >=%5 kutu genişliğiyle (GT eşdeğeri `<= 20.9 m`) kesintisiz >= 4.0 s tutulması; **Hassas Kilit** ise merkez %25x%25 alanıdır. **İlk Yakalama Süresi**, `KALKIS` tamamlanıp aktif takip/arama moduna geçildiği andan ilk >= 4.0 s yakalamaya kadar geçen süredir.

2. **Veri Seti Dağılımı, Eşik (Precision–Recall) Analizi ve Sentetik Alan Uyarlaması (`model_analiz.py`, `egit_rtx4060.py`, `--veri-topla`):**
   - `siha_dataset` (4524 gerçek/Roboflow İHA karesi, 640x640, tek sınıf `0`) ile Gazebo simülasyonundan otomatik GT projeksiyonuyla toplanan `gazebo_veriseti` (326 kare: 262 hipodrom, 64 kacis) alt kümelere göre incelenmiştir:

   | Veri Kümesi / Alt Bölme | Görüntü | Kutu | Medyan Alan | Küçük (<%0.5) | Orta (%0.5–2) | Büyük (>=%2) |
   | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
   | `siha_dataset / train` (%80.1) | 3622 | 3701 | %9.41 | 97 (%2.6) | 577 (%15.6) | 3027 (%81.8) |
   | `siha_dataset / valid` (%15.0) | 677 | 685 | %11.02 | 22 (%3.2) | 97 (%14.2) | 566 (%82.6) |
   | `siha_dataset / test` (%5.0) | 225 | 233 | %10.06 | 5 (%2.1) | 30 (%12.9) | 198 (%85.0) |
   | `gazebo_veriseti` (`hipodrom`+`kacis`) | 326 | 268+58 neg | ~%0.25–%3 | Uzak nokta ağırlıklı | — | — |

   - `siha_dataset/valid` (677 kare, IoU=0.50, ort. 79.8 ms @ i7-13650HX CPU) üzerinde `best_eski.pt` ile yapılan güven eşiği taraması:

   | `conf` Eşiği | TP | FP | FN | Precision | Recall | F1 Skoru | FP / Kare |
   | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
   | **0.05** | 672 | 433 | 13 | %60.81 | %98.10 | %75.08 | 0.640 |
   | **0.10** *(eski v1)* | 669 | 275 | 16 | %70.87 | %97.66 | %82.14 | 0.406 |
   | **0.15** *(v2: 0.14)* | 664 | 165 | 21 | %80.10 | %96.93 | %87.71 | 0.244 |
   | **0.20** | 655 | 103 | 30 | %86.41 | %95.62 | %90.78 | 0.152 |
   | **0.25** | 649 | 70 | 36 | %90.26 | %94.74 | %92.45 | 0.103 |
   | **0.30** | 635 | 52 | 50 | %92.43 | %92.70 | %92.57 | 0.077 |
   | **0.40** *(en yüksek F1)* | 619 | 30 | 66 | %95.38 | %90.36 | **%92.80** | 0.044 |
   | **0.50** | 598 | 19 | 87 | %96.92 | %87.30 | %91.86 | 0.028 |

   - Eşiği `0.10`'da tutmanın FP/kare değerini `0.406`'ya fırlattığı sayısal olarak görülmüş; v1'de `0.20` denenip ardından Gazebo uzak hedef recall kaybını önleyen v2 denge noktası olarak `--conf = 0.14` benimsenmiştir.
   - `gazebo_veriseti` senaryo bazlı sızıntısız ayrılmış (`kacis` doğrulamada tutularak) ve RTX 4060 GPU üzerinde `imgsz=960` çözünürlükle YOLOv8n (`3,011,043` parametre) yeniden eğitilmiştir (`best.pt`).
   - Donanım: Çıkarım testleri **Intel Core i7-13650HX (8 çekirdek CPU, 7.7 GB RAM, CUDA: False)**; yeniden eğitim **RTX 4060 GPU** üzerinde yürütülmüştür.

   | Model / Sürüm | `siha_dataset/test` (225 kare) P / R / mAP@50 / Süre | `gazebo_veriseti` (326 kare) P / R / mAP@50 / mAP@50:95 |
   | :--- | :---: | :---: |
   | `best_eski.pt` (YOLOv8n, `imgsz=640`, 50 ep.) | %95.42 / %89.45 / %96.17 / 74.2 ms | %11.78 / %7.46 / %2.05 / %0.57 |
   | `best.pt` (YOLOv8n, RTX 4060 karma, `imgsz=960`, 80 ep.) | %96.84 / %88.84 / %95.74 / 59.3 ms | **%93.58 / %73.88 / %76.36 / %43.65** |

3. **Yöntem Revizyonu: Sabit Hız Kalman Filtresi, Orantili Seyrüsefer (PN), Asenkron YOLO ve Çift Gerçek ArduPlane Testi (`gudum_kontrol.py`, `hedef_ucak.py`):**
   - Danışman uyarısıyla terimler düzeltilmiştir: klasik image Jacobian gereksinimi nedeniyle çalışma "Görüntü Tabanlı PID + 3B Kalman/PN Güdümü", `0.85 s` tampon ise **`KOMUT_TUTMA` (command hold)** olarak güncellenmiştir.
   - Sabit hızlı doğrusal **Kalman Filtresi** (`HedefKalmanKestirici`) ve uyarlamalı **Orantili Seyrüsefer (`OrantiliSeyruseferGudum`)** eklenmiştir. `ARSPD_TYPE=0` (pitotsuz) gövde için `TRIM_THROTTLE` (%46–%88) + ArduPlane TECS hız/gaz geri beslemesi ve 3 fazlı hız kontrolü (`IRTIFA_ESITLE`, `YAKLASMA_TAM`, `HIZ_ESIT`) geliştirilmiştir.
   - YOLO çıkarımı arka plan thread'ine (`AsenkronYoloAlgilayici`) alınarak ana döngü gecikmesi `284–458 ms`'den **`1.5–1.9 ms` (520–656 FPS)** seviyesine indirilmiştir.
   - Kukla (`Twist`) hedefe ek olarak `kacis` manevrası ve ikinci tam 6-DOF ArduPlane SITL uçağını (`mini_talon_vtail_2`, `-I1`) uçuran `hedef_ucak.py` yazılarak iki gerçek aerodinamik uçak arasında canlı takip test edilmiştir.

4. **Çoklu Senaryo ve Baz Yöntem (Oracle) Deney Sonuçları (`metrik_analiz.py`):**

   | Senaryo / Dosya | Güdüm & Yöntem | Aktif Süre | 4s Kilit (YOLO / GT) | FOV-İçi Recall | Piksel RMSE (Det / GT) | Mesafe MAE | Ana Döngü / YOLO |
   | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
   | `statik_kontrol` (06.12) | `goruntu_pid` (eski) | 85.7 s | 0 / 0 (%0.00) | %42.78 | 333.5 / 345.9 px | 0.71 m | 458.0 ms (2.2 FPS) |
   | `hipodrom` (16.12) | `konum_takip` (`--no-yolo` Baz) | 232.4 s | — / **26 (%46.91)** | — | — / 269.9 px | — | 0.9 ms (1170 FPS) |
   | `yolo_fov110_v1` (16.12) | `konum_takip` (`best_eski.pt`, 1.10 rad) | 400.2 s | 15 (%18.63) / 30 (%33.02) | %23.73 | 175.5 / 295.2 px | 3.81 m | 284.5 ms (3.5 FPS) |
   | `yolo_yeni_v1` (17.12) | `konum_takip` (yeni `best.pt`, senkron) | 647.1 s | **66 (%46.89)** / 57 (%39.56) | **%86.74** | 373.1 / 353.6 px | 8.36 m | 371.3 ms (2.7 FPS) |
   | `yolo_async_kacis_v3` (17.12) | `konum_takip` (yeni `best.pt`, **asenkron**, kaçış) | 182.5 s | 2 (%6.37) / 0 (%2.09) | %42.97 | 261.6 / 341.4 px | 41.81 m | **1.6 ms (640.8 FPS)** / 253.5 ms |
   | `cift_ucak_v1` (17.12) | 2x Gerçek ArduPlane (ilk hız ayarsız) | 179.7 s | 1 (%9.46) / 0 (%0.00) | %35.60 | 426.2 / 547.0 px | 107.37 m | 1.9 ms / 281.0 ms |
   | `cift_ucak_v2` (17.12) | 2x Gerçek ArduPlane (hız kalibre, **asenkron**) | 279.8 s | **7 (%14.92)** / 0 (%0.00) | **%66.62** | 437.4 / 365.7 px | 41.72 m | **1.9 ms (520.4 FPS)** / 265.7 ms |
   | `hibrit_hipodrom` (19.12) | `hibrit` (v1 baz: Derotate **Kapalı**) | 138.4 s | 1 (%5.86) / 1 (%5.82) | %18.71 | 273.8 / 262.8 px | 31.48 m | 1.2 ms (800.6 FPS) / 197.8 ms |
   | `hibrit_derotate_hipodrom` (19.12) | `hibrit` (v1 baz: Derotate **Açık**) | 146.4 s | 4 (%25.73) / 0 (%0.00) | %64.70 | 213.7 / 222.7 px | 86.95 m | 1.4 ms (710.0 FPS) / 229.1 ms |
   | `hibrit_ruzgar5ms` (19.12) | `hibrit` (v1 baz: ~5 m/s Rüzgar) | 194.8 s | 9 (%32.54) / 0 (%0.00) | %83.33 | 250.4 / 268.7 px | 103.63 m | 1.3 ms (763.1 FPS) / 221.1 ms |
   | `yolo_v2_hipodrom` (19.12) | `konum_takip` (**v2 iyileştirme**, Rüzgarsız) | 294.2 s | **19 (%30.40)** / **19 (%29.08)** | **%57.57** | 297.8 / 282.0 px | **9.64 m (%21.4)** | **1.3 ms (743.0 FPS)** / 242.0 ms |
   | `yolo_v2_ruzgar5ms` (19.12) | `konum_takip` (**v2 iyileştirme**, **~5 m/s Rüzgar**) | 250.0 s | 2 (%8.44) / 0 (%0.00) | %48.11 | 352.3 / 326.1 px | 45.29 m | **1.5 ms (668.4 FPS)** / 257.9 ms |

   - **3 Senaryoda Çoklu Tekrarlı İstatistiksel Analiz (`n = 3` Tekrar, Ortalama ± Standart Sapma):** Tekil uçuş oynaklığını gidermek için `hipodrom`, `kacis` ve 3 farklı rastgele tohumlu (`seed = 42, 101, 202`) zigzag `rastgele` manevra senaryoları 3'er kez çalıştırılmıştır:

   | Senaryo (`n = 3`) | Kilitlenme (YOLO) | 4s Kilit (YOLO) | Kilitlenme (GT <=20.9m) | FOV-İçi Recall | Det RMSE (px) | GT RMSE (px) | Mesafe MAE (m) |
   | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
   | **Hipodrom** (`v1, v2_r1, v2_r2`) | %37.01 ± 8.72 | 33.7 ± 28.0 | %32.15 ± 6.45 (30.3 ± 23.2 ad.) | %67.42 ± 16.74 | 309.6 ± 58.5 | 295.1 ± 53.2 | 11.92 ± 5.10 |
   | **Kaçış (`kacis`)** (`async_v3, v2_r1, v2_r2`) | %8.11 ± 1.71 | 2.0 ± 0.0 | %0.95 ± 1.06 | %60.12 ± 21.17 | 254.1 ± 27.5 | 296.8 ± 39.3 | 56.43 ± 17.01 |
   | **Rastgele (`s42, s101, s202`)** | %14.34 ± 10.17 | 5.3 ± 5.0 | %5.42 ± 4.80 (1.3 ± 1.5 ad.) | %47.08 ± 26.44 | 281.4 ± 17.7 | 293.0 ± 14.6 | 55.48 ± 13.85 |

   *(Not: Kaçış ve Rastgele senaryolarında hedef sürekli yüksek açılı S-manevra / keskin dönüş yaptığı için FOV-İçi Recall yüksek kalsa da [%47.1–%60.1] vuruş koridoru olan <=20.9 m yakınında kesintisiz 4 s kalmak hipodroma göre zorlaşmaktadır.)*

   - **Bileşen Ablasyon Deneyleri (Kalman Filtresi, `KOMUT_TUTMA`, Görüntü Derotasyonu):** Her bileşenin katkısını izole etmek için diğer parametreler sabit tutularak kontrollü ablasyon uçuşları yapılmıştır:

   | Ablasyon Grubu / Senaryo | Süre | 4s Kilit (YOLO / GT) | Piksel RMSE (Det / GT) | FOV Recall | Ölçülen Etki |
   | :--- | :---: | :---: | :---: | :---: | :--- |
   | **Kalman Açık** (`yolo_v2_hipodrom` / `_r2`) | 294.2 / 225.4 s | 19 (%30.40) / **19 (%29.08)** ve 16 / **15 (%27.81)** | 297.8 / 282.0 px ve 257.8 / 249.7 px | %57.57 / %57.94 | İlk Yakalama 125.78–148.33 s; MAE 9.64–17.77 m |
   | **Kalman Kapalı** (`--no-kalman`, 1 Hz tutma) | 223.8 s | 1 (%29.50) / **0 (%10.43, maks 2.78s)** | 207.2 / 228.9 px | %62.22 | GT 4s Kilit 15–19 adetten **0 adede** düştü; İlk Yakalama 159.96 s'ye uzadı |
   | **Saf PID: `KOMUT_TUTMA = 0.00 s`** (`tutma0`) | 110.8 s | 3 (%22.75) / 0 | 240.9 / 304.9 px | %55.94 | `TAKIP: 372`, `KOMUT_TUTMA: 0`, `ARAMA: 337` kare (sık kopma) |
   | **Saf PID: `KOMUT_TUTMA = 0.85 s`** (`tutma85`) | 108.5 s | 3 (%24.05, **%14.76 hassas**) / 0 | **145.6 / 217.4 px** | %49.21 | `TAKIP: 343`, `KOMUT_TUTMA: 197`, **`ARAMA: 157`** (**-%53.4** ARAMA düşüşü, -%39.6 Det RMSE) |
   | **Saf PID: Derotate Açık** (`tutma 0.85s + derotate`) | 115.9 s | **5 (%25.61)** / 0 | 271.7 / 268.3 px | **%54.99** | `tutma85`'e göre +2 adet 4s kilit ve +5.78 puan Recall artışı |

   - **v1 Baz Ölçüm Teşhisi → v2 İyileştirme Sıçraması:** İlk ablasyon (`v1`) loglarında 3 kök sorun yakalanmıştır: *(i)* `best.pt` 88–116 m uzakta `65–92 px` (`>= %5`) geniş kutu çizdiğinde `yolo_kilit_hazir` uçağı erken frenletmiş (`MAE 86.95–103.63 m`, GT Kilit `%0.00`); *(ii)* `irtifa_ofset_m = 0.0` nedeniyle avcı hedefin `+1.4..+4.7 m` üstünde uçup hedefi yeşil zemine düşürmüş (%5.3 Recall); *(iii)* `TAKIP` modunda `2–5` kare kalınabildiği için `--derotate` etkisi izole edilememiştir. Ardından `ekran_kilit_hazir` gerçek mesafe kilidine (`mesafe_3d <= 34 m`) bağlanmış, `irtifa_ofset_m = -1.2 m` (gökyüzü arka planı), `ideal_mesafe = 17.0 m`, `--conf = 0.14` ve `0.22` kapatma kazancı ile **v2** koşulmuştur. Sonuçta `yolo_v2_hipodrom` uçuşunda **19 adet YOLO (%30.40) ve 19 adet GT <=20.9 m (%29.08)** 4s kilidine ulaşılmış, Mesafe MAE **`86.95 m → 9.64 m` (%89 azalma)** iyileşmiştir. Gerçek `4.95 m/s` kuzeydoğu rüzgarı (`worlds/vtail_runway_ruzgar5ms.sdf`) altında `yolo_v2_ruzgar5ms` yan rüzgar yengeç açısı (X RMSE `252.5 → 342.0 px`) ve arka rüzgar aşımına (`min 7.4 m`, `med 29.8 m`) rağmen `%48.11` FOV Recall ve `2` adet 4s kilitle takibi sürdürmüştür. Ayrıca v1 hibrit uçuşlarındaki kayıp boşluğu P90 süreleri (**0.78 s – 0.89 s**) `0.85 s` `KOMUT_TUTMA` tamponunu veriden doğrulamıştır.
   - **Uçtan Uca Gecikme Kırılımı (`yolo_v2_hipodrom`, i7-13650HX CPU, Asenkron YOLO):** Kamera-OpenCV kare yaşı (`frame_age_ms`) **Ort: 5.3 ms** (P50: 5.3 ms, P95: 9.8 ms); arka plan YOLO çıkarımı (`infer_ms`) **Ort: 242.0 ms** (P50: 238.1 ms, P95: 308.9 ms); ana kontrol/güdüm döngüsü (`total_loop_ms`) **Ort: 1.37 ms** (P50: 0.95 ms, P95: 3.08 ms).
   - **Mesafe Bandına Göre Monoküler Mesafe Kestirimi Doğruluğu (`best.pt`, `n = 2136` tespit):**

   | Gerçek Mesafe Bandı (`gt_dist_m`) | Tespit Sayısı (`n`) | MAE (m) | Medyan Hata (m) | Ortalama Bağıl Hata |
   | :---: | :---: | :---: | :---: | :---: |
   | `0 – 25 m` *(vuruş bölgesi)* | 1774 | **3.38 m** | 2.65 m | **%19.5** |
   | `25 – 50 m` *(yakın takip)* | 233 | **6.07 m** | 6.02 m | **%22.7** |
   | `50 – 100 m` *(orta menzil)* | 26 | 54.65 m | 56.09 m | %66.3 |
   | `100+ m` *(uzak nokta hedef)* | 103 | 99.02 m | 97.51 m | %72.2 |

   *(Yorum: `0–50 m` menzilinde monoküler kestirim `3.38–6.07 m` MAE ile kararlıdır; `50 m` üzerinde kutu genişlemesi nedeniyle hata `%66–%72`'ye çıktığından uzak menzil kararlarında 3B Kalman telemetrisi ve `<= 34 m` fren kilidi kullanılmıştır.)*

5. **Uzun Süreli Kararlılık, 6 Uçaklı Çoklu-Hedef Seçimi ve 2B Taktik Radar (`CokluHedefSecici`, `taktik_harita.py`, 21–25.12.2026):**
   - **Uzun Süreli Kararlılık Testi (`sunum_demo_hipodrom`, 21.12.2026):** Rüzgarsız `vtail_runway.sdf` ortamında `1072.2 s (~18 dakika)` kesintisiz uçuşla **109 adet YOLO 4s kilitlenmesi (%44.24)**, **101 adet GT `<= 20.9 m` 4s kilitlenmesi (%39.61)**, **%88.79 FOV-İçi Recall** ve **6.59 m (%19.9) Mesafe MAE** (`1.4 ms` / `730.3 FPS`) elde edilerek tekil hedef takibinin uzun uçuşlarda dağılmadığı doğrulanmıştır.
   - **6 Uçaklı Filo Ortamı (`worlds/vtail_runway_suru.sdf`, `kukla_otonom.py --suru 6`):** TEKNOFEST Savaşan İHA yarışmasındaki çoklu İHA senaryosunu benzetmek için aynı anda `kukla`, `kukla_2..kukla_6` olmak üzere 6 bağımsız hedef İHA (`39–48 m` irtifa, `13.4–14.8 m/s` hız, `hipodrom`/`daire`/`kacis`/`rastgele` profilleri) gökyüzünde uçurulmuştur.
   - **Akıllı Hedef Seçici (`CokluHedefSecici`) ve 2B Taktik Radar (`TaktikHarita2D`):** Yarışma sunucusunu modelleyen `1 Hz` konum/hız akışı üzerinden her aday hedef **Mesafe + Avcı Burun Açısı + Kuyruk (Aspect) Açısı + İrtifa Farkı + Vurulmamış Hedef Önceliği + Sadakat Histerezisi (`+16` puan, `6 s` min tutma)** ile skorlanmış; `4.0 s` vuruş kilidi tamamlandığında (`--vurus-gecisi`) hedef soğutmaya alınarak sıradaki uygun rakibe geçilmiştir. Eşzamanlı açılan kuşbakışı **2B Taktik Radar** penceresinde ise tüm uçaklar, hız vektörleri, `63 deg` kamera FOV konisi, `20.9 m` vuruş halkası ve PN kesişme noktası canlı izlenmiştir.

   | Çoklu-Hedef Testi (6 İHA Sürüsü) | Aktif Süre | Gezilen Hedefler / Vuruş | 4s Kilit (YOLO / GT) | Piksel RMSE (Det / GT) | FOV Recall | Ana Döngü / YOLO |
   | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
   | `coklu_6ucak_radar_v1` (25.12 — Baz) | 516.7 s | 2 hedef (`kukla`, `kukla_4`) / 2 vuruş | 21 (%26.58) / 15 (%14.79) | 390.7 / 389.6 px | %81.57 | 1.5 ms (688.8 FPS) / 262.7 ms |
   | `coklu_6ucak_radar_v2` (25.12 — İyileştirilmiş) | 297.7 s | **4 hedef** (`kukla→k6→k2→k4`) / **2 vuruş** | 12 (%19.53) / 7 (%11.68) | **290.8 (-%25.6)** / **322.9 px** | %68.99 | 1.6 ms (639.7 FPS) / 267.7 ms |

   *(Not: `v1` logunda saptanan kadraj dışı aday kutusunu aktif hedef sanma ve `< 35 m` aşırı yakın sollanacak hedefi seçme sorunları `v2`'de giderilmiş; Det RMSE **-99.9 px (%25.6)** iyileşmiş ve ~300 s içinde 4 farklı hedef sırayla taranmıştır.)*

---

### 2. Karşılaşılan Sorunlar ve Çözümler
*Teknik veya organizasyonel sorunları ve uygulanan / planlanan çözümleri yazınız. Çözülmemişse sebebini belirtiniz.*

1. **Simülasyon Domain Boşluğu ve Uzak Küçük Hedef Kaybı:**
   - *Sorun:* Yalnızca gerçek İHA görselleriyle eğitilen `best_eski.pt`, Gazebo içinde `mAP@0.50 = %2.05` skorunda kalmış ve dar kamera (0.78 rad) dönüşlerde hedefi kaçırmıştır.
   - *Çözüm:* Kamera `1.10 rad` (63 deg) açıya genişletilmiş, Gazebo GT etiketli `gazebo_veriseti` (326 kare) toplanarak RTX 4060'ta `imgsz=960` karma eğitim yapılmıştır. Gazebo `mAP@0.50` **%76.36**'ya, `hipodrom` FOV-İçi Recall **%86.74**'e ve 4s kilit sayısı **66 adede** çıkmıştır.
2. **Senkron YOLO Çıkarımının Kontrol Döngüsünü Bloklaması (2.7 FPS -> 520+ FPS):**
   - *Sorun:* CPU üzerinde YOLO çıkarımı ~250–457 ms sürdüğü için ana kontrol ve loglama döngüsü 2–3 FPS'ye düşüyordu.
   - *Çözüm:* `AsenkronYoloAlgilayici` arka plan thread'i yazıldı; döngü süresi `1.5–1.9 ms` (>500 Hz), veri akışı kesintisiz hale geldi.
3. **EKF/Barometre Başlangıç Sıçraması (584 m ASL / +20 m Origin Sapması):**
   - *Sorun:* İlk karelerde `VFR_HUD` altimetresinin `584 m ASL` sıçraması veya kalkış sırasında `EKF3 IMU0 is using GPS` geçişinin geç oturması nedeniyle baro irtifasının aniden +20 m fırlayıp (`27.8 m → 51.1 m`) uçağı ~97 m'ye tırmandırması gözlendi.
   - *Çözüm:* `EKF_STATUS_REPORT` kontrolü `(flags & 0x3F) == 0x3F` ve `const-pos (0x80) == 0` beklemesiyle sıkılaştırıldı, `GLOBAL_POSITION_INT.relative_alt` önceliklendirilerek hava hızı >= 8.0 m/s ve Gazebo Z >= 18.0 m şartı kondu; baro–Gazebo gerçek irtifa farkı `0.1–0.25 m` bandına indi.
4. **Çift Gerçek ArduPlane Takibinde Hız Eşitliği Sorunu:**
   - *Sorun:* `cift_ucak_v1` uçuşunda hedef `mini_talon_vtail_2` 18.5–19.6 m/s seyrederken avcının tavan hızı (~19.1 m/s) yeterli fark üretemedi ve mesafe `37 m`'den `94 m`'ye açıldı.
   - *Çözüm:* `hedef_ucak.py` `--trim-throttle 56` (~14–15 m/s) ve avcı üst sınırı `22 m/s` / `%88` gaz yapılarak `cift_ucak_v2` testinde `20.2 m` minimum mesafeye inilip `~30 m` sabit kuyruk takibi sağlandı.
5. **Erken Frenleme, Zemin Arka Plan Kaybı ve Yan Rüzgar Sürüklenmesi (v1 → v2 Çıkarımları):**
   - *Çözülen Kısım:* Uzak mesafede genişleyen YOLO kutusunun tetiklediği erken frenleme (`HIZ_ESIT`) gerçek mesafe şartıyla (`mesafe_3d <= 34 m`) engellenmiş; `irtifa_ofset_m = -1.2 m` ve `ideal_mesafe = 17.0 m` ayarlarıyla **GT Kilit `%0.00 → %29.08` (19 adet 4s)** ve **Mesafe MAE `86.95 m → 9.64 m`** iyileşmesi kanıtlanmıştır.
   - *Devam Eden Kısımlar:* `4.95 m/s` yan rüzgarda oluşan yengeç açısı sürüklenmesini (`X RMSE: 342.0 px`) azaltmak için rüzgar kestirimi/integral L1 telafisi, ÇMF-AI-LAB erişimi sonrası `yolov8s/m` kıyası ve ONNX gömülü gecikme ölçümü sonraki dönem planına alınmıştır.
6. **Çoklu Hedef Kadraj Karışması ve Yakın Sollama Seçimi (`v1 → v2`, 25.12.2026):**
   - *Sorun:* `coklu_6ucak_radar_v1` uçuşunda aktif hedef kadraj dışındayken YOLO'nun ekranda gördüğü başka bir rakibi aktif hedef sanmasıyla `+620 px` testere sıçramaları oluşmuş; ayrıca `14.2 m` önümüzdeki hedef seçilince sabit kanat dönemeyip sollamıştır. Vuruş sayacı 1 karelik kopmada sıfırlandığı için geçişler gecikmiştir.
   - *Çözüm:* `AsenkronYoloAlgilayici.hedefe_gore_kutu_sec(sadece_eslesen=True)` ile yalnızca aktif hedefin `<= 220 px` yakınındaki kutu eşleştirildi, `CokluHedefSecici` içine `< 35 m` yakınlık cezası + `75 s` soğutma + vurulmamış hedef `+18` bonusu ve `0.45 s` kilit kopma toleransı eklendi. `v2` testinde Det RMSE **390.7 → 290.8 px** iyileşti; 86–127 deg yan hedeflere geçişteki sert kanat yatışını yumuşatmak için ön-konu (`Burun < 65 deg`) önceliği sonraki adım olarak not edildi.

---

### 3. GitHub / Versiyon Kontrolü
*Bu dönemde yapılan önemli commit, tag veya merge işlemlerini giriniz.*
**Depo:** `https://github.com/Alpagut-2027/siha-merkez-yazilim` | **Dal:** `yigit-otonom-kodlar`

| Tarih | Commit Mesajı / Tag | Branch / Bağlantı |
| :--- | :--- | :--- |
| 2026-12-25 | `6 ucakli suru (vtail_runway_suru.sdf), CokluHedefSecici v2 ve canli 2B Taktik Radar (taktik_harita.py)` | `yigit-otonom-kodlar` / `6f76c19` |
| 2026-12-19 | `3 senaryo coklu tekrar (n=3), Kalman/KomutTutma/Derotate ablasyonlari ve Rapor 2 PDF` | `yigit-otonom-kodlar` / `ce328fd` |
| 2026-12-17 | `2. gercek ArduPlane ucagi (mini_talon_vtail_2) otonom kontrolu (hedef_ucak.py) ve MAVLink GT eslesmesi` | `yigit-otonom-kodlar` / `0835d93` |
| 2026-12-17 | `Asenkron 20+ FPS YOLO thread'i ve varsayilan --conf 0.20 ayari` | `yigit-otonom-kodlar` / `c90ab91` |
| 2026-12-17 | `Yeni best.pt canli hipodrom testi analiz grafigi (66 adet 4s YOLO kilidi, %86.7 Recall)` | `yigit-otonom-kodlar` / `9dc6543` |
| 2026-12-16 | `Gazebo otomatik YOLO veri toplayici (--veri-topla) ve RTX 4060 egitim scripti (egit_rtx4060.py)` | `yigit-otonom-kodlar` / `b8f3dff` |
| 2026-12-14 | `3B Konum Tabanli Kalman + Orantili Seyrusefer (Normal Takip) ve Hibrit gudum mimarisi eklendi` | `yigit-otonom-kodlar` / `53a09cc` |
| 2026-12-06 | `Ilk statik kontrol log analiz grafigi eklendi` | `yigit-otonom-kodlar` / `a74fdcd` |

*Not:* `.gitignore` kapsamındaki `best.pt` ve `alpagut_veri_paketi.tar.gz` ağırlık/veri paketleri tekrarlanabilirlik için GitHub Release / harici paket sürümlemesiyle arşivlenmektedir.  
*İş Bölümü:* **Yiğit Avşeren** (Gazebo+MAVLink uçuş altyapısı, loglama, 3B Kalman/PN güdümü, `hedef_ucak.py` çift uçak ve rüzgar senaryosu, çoklu-hedef seçici + `taktik_harita.py`, RTX 4060 eğitimi); **Tunahan Mutlu** (Literatür ve akademik kaynakça taraması, `siha_dataset`/`gazebo_veriseti` veri dağılımı ve eşik analizleri, çoklu tekrar & 6-uçaklı filo testlerinin yürütülmesi, `metrik_analiz.py` istatistik değerlendirmesi ve ilerleme raporlaması).

---

### 4. Projenin Son Durumu
**Genel tamamlanma yüzdesi (tahmini):** % 94

**Tamamlanan modüller / bileşenler:**
1. Her karede tam telemetri + Gazebo GT kaydeden CSV / Meta JSON loglama (`avci_otonom.py`) ve otomatik grafik/metrik çıkarımı (`metrik_analiz.py`).
2. `siha_dataset` + `gazebo_veriseti` veri dağılımı, eşik Precision–Recall analizi (`model_analiz.py`) ve `imgsz=960` domain-uyarlı YOLOv8n (`best.pt`).
3. Sabit hızlı doğrusal Kalman Filtresi + Orantili Seyrüsefer (PN) + 3 fazlı hız/gaz kontrolü (`gudum_kontrol.py`) ve asenkron YOLO çıkarım hattı (`1.2–1.9 ms` döngü).
4. Hipodrom, Kaçış (`kacis`), Rastgele (`seed=42,101,202`) 3'er tekrarlı ortalama ± std istatistikleri, Çift Gerçek 6-DOF ArduPlane (`hedef_ucak.py`), ~5 m/s aerodinamik rüzgar (`vtail_runway_ruzgar5ms.sdf`) ve bileşen ablasyonları (`--no-kalman`, `--komut-tutma 0 vs 0.85`, `--derotate`, `--gudum hibrit`).
5. **6 uçaklı filo ortamı (`vtail_runway_suru.sdf`, `--suru 6`), akıllı `CokluHedefSecici` (`v1 → v2`) ve canlı kuşbakışı 2B Taktik Radar (`taktik_harita.py`).**

**Devam eden veya başlanmamış kısımlar:**
1. ÇMF-AI-LAB erişimi sonrası aynı karma veri setinde `yolov8n / yolov8s / yolov8m` ve `imgsz=640 vs 960` karşılaştırmalı eğitimi.
2. Gömülü donanım (Jetson / Raspberry Pi) ONNX/TensorRT gerçek zamanlı çıkarım hızı ve gecikme ölçümü + 4 Ocak poster sunumu hazırlığı.

---

### 5. Gantt Planına Göre Sapma
*Planda değişiklik yoksa Gerçekleşen Bitiş ve Gecikme Nedeni sütunlarını boş bırakınız.*

| İş Paketi / Görev | Planlanan Bitiş | Gerçekleşen Bitiş | Gecikme Nedeni |
| :--- | :---: | :---: | :--- |
| **İP-1: Simülasyon ve Dinamik Model Entegrasyonu** | 15.10.2026 | 20.10.2026 | Gazebo V-Tail mikser kalibrasyonu 5 gün ek test gerektirdi. |
| **İP-2: Yapay Zeka Model Entegrasyonu ve Tespit (YOLOv8)** | 02.11.2026 | 06.11.2026 | Simülasyon ışıklandırma farkları nedeniyle ilk ince ayar 4 gün sürdü. |
| **İP-3: Görüntü Tabanlı PID Takip ve Durum Makinesi** | 18.11.2026 | 21.11.2026 | 22 m kalkış güvenliği ve hipodrom karşılaşma geometrisi 3 gün ekledi. |
| **İP-4: Uçuş Loglama, Metrik Tanımı ve PR Eşik Analizi** | 05.12.2026 | 08.12.2026 | Danışman geri bildirimi doğrultusunda tam CSV+GT loglama ve `model_analiz.py` eklendi. |
| **İP-5: Doğrusal Kalman, PN Güdüm, Mesafe ve Çift Uçak Testi** | 15.12.2026 | 17.12.2026 | Gazebo sentetik veri/RTX 4060 eğitimi ve `mini_talon_vtail_2` 6-DOF doğrulaması yapıldı. |
| **İP-6: Rüzgar, Çoklu Tekrar, 6-Uçaklı Sürü & Ablasyonlar** | 25.12.2026 | 25.12.2026 | Hipodrom/Kaçış/Rastgele (n=3), 5 m/s rüzgar, Kalman/Tutma/Derotate ablasyonları, 6-uçaklı filo seçimi & 2B Taktik Radar tamamlandı. |
| **İP-7: ÇMF-AI-LAB Model Kıyası, ONNX Gecikme & Poster Sunumu** | 04.01.2027 | — | *(Revize son paket: ÇMF-AI-LAB `yolov8s/m` kıyası, gömülü ONNX ölçümü ve 4 Ocak posteri)* |

**Plana göre gecikme var mı?**  
- [ ] Hayır, plan dahilinde  
- [x] **Evet, yukarıda açıklandı** *(İP-1..İP-5 paketlerindeki 2–5 günlük teknik sapmalar danışman değerlendirmesi kapsamında eklenen loglama, sentetik veri toplama/yeniden eğitim, EKF GPS-Origin düzeltmesi ve çift gerçek uçak testlerinden kaynaklanmıştır; İP-6 tüm istatistiksel tekrarlar, ablasyonlar ve çoklu-hedef 2B radar doğrulamasıyla 25.12.2026 itibarıyla kapatılmıştır).*

---

### 6. Bir Sonraki Dönem Planı
*Bir sonraki raporlama döneminde (26.12.2026 – 04.01.2027) yapılması planlananlar:*

1. **ÇMF-AI-LAB Model ve Çözünürlük Karşılaştırması:** ÇMF-AI-LAB erişimiyle aynı karma veri setinde `yolov8n / yolov8s / yolov8m` ve `640 vs 960` eğitimlerinin tamamlanması, ONNX/TensorRT dışa aktarımı ve gömülü donanım gecikme ölçümü.
2. **Çift Uçak ve Rüzgar Genişletmesi:** İkinci gerçek ArduPlane (`hedef_ucak.py`) takip senaryosunun `vtail_runway_ruzgar5ms.sdf` altında çoklu tekrarlı doğrulanması ve yan rüzgar L1 integral telafisinin eklenmesi.
3. **Proje Bilgi Formu ve Akademik Kaynakça Güncellemesi:** Chaumette & Hutchinson (2006), Welch & Bishop (1995), Park vd. (2004, L1 güdüm), Beard & McLain (2012) ve havadan havaya küçük nesne tespiti çalışmalarının proje formuna işlenmesi; düz metin dönüşümü.
4. **Poster Sunumu Hazırlığı (4 Ocak 2027):** Bölüm poster şablonuna uygun akış diyagramı, veri seti dağılım grafiği, eski vs. yeni model ve çoklu tekrarlı / ablasyon deneysel karşılaştırma tablolarının basıma hazırlanması.
