# BİTİRME PROJESİ İLERLEME RAPORU

| Rapor No: 2 / 6 | Raporlama Dönemi: 24.11.2026 – 19.12.2026 |
| :--- | :--- |
| **Proje Adı** | Alpagut: Sabit Kanatlı İHA için Derin Öğrenme, Görüntü Tabanlı Kontrol ve 3B Kalman Destekli Otonom Hava Hedefi Takip Sistemi |
| **Öğrenci(ler)** | 1. Yiğit AVSEREN (No: [Öğrenci No])  2. Tunahan MUTLU (No: [Öğrenci No]) |
| **Danışman** | Prof. Dr. Erdinç UZUN |
| **Rapor Tarihi** | 19.12.2026 |

---

### 1. Bu Dönemde Yapılan Çalışmalar
*Raporlama döneminde tamamlanan görevleri, yazılan kodları ve üretilen çıktıları açıklayınız.*

İlerleme Raporu 1 danışman değerlendirmesi doğrultusunda bu dönemde nitel iddiaların tamamı zaman damgalı uçuş logları, veri seti/eşik analizleri ve çoklu senaryo ölçümleriyle sayısal kanıta bağlanmıştır. Tamamlanan çalışmalar aşağıda özetlenmiştir:

1. **Zaman Damgalı Uçuş Loglama, Gazebo Ground Truth (GT) ve Metrik Analizi (`avci_otonom.py`, `metrik_analiz.py`):**
   - Her karede tespit (`det_var`, `det_conf`, `bbox_x1..y2`, `det_cx`, `det_cy`, `bbox_w`, `bbox_h`), piksel hatası (`err_x`, `err_y`), kontrol komutları (`cmd_roll_deg`, `cmd_pitch_deg`, `cmd_thrust`), durum makinesi modu (`KALKIS`, `ARAMA`, `TAKIP`, `TAKIP_KONUM`, `KOMUT_TUTMA`), MAVLink telemetrisi (`GLOBAL_POSITION_INT`, `ATTITUDE`, `VFR_HUD`) ve Gazebo gerçek hedef konumu (`GazeboPoseAlici`: `gt_dist_m`, `gt_az_deg`, `gt_el_deg`, `gt_proj_u`, `gt_proj_v`, `gt_in_fov`) CSV + `_meta.json` (senaryo, rüzgar, kazançlar, git commit) olarak kaydedilmeye başlanmıştır.
   - Uçtan uca gecikme (`frame_age_ms`, `infer_ms`, `total_loop_ms`) doğrudan ölçülmüştür.
   - Resmi metrik tanımları yapılmıştır: **Kilitlenme** TEKNOFEST Savaşan İHA tanımına göre hedefin görüntü merkezindeki %50x%50 Vuruş Alanı (`|err_x| <= 320 px, |err_y| <= 180 px`, 1280x720) içinde >=%5 kutu genişliğiyle (GT eşdeğeri `<= 20.9 m`) kesintisiz >= 4.0 s tutulması; **Hassas Kilit** ise merkez %25x%25 alanıdır.

2. **Veri Seti Dağılımı, Eşik (Precision–Recall) Analizi ve Sentetik Alan Uyarlaması (`model_analiz.py`, `egit_rtx4060.py`, `--veri-topla`):**
   - Mevcut `siha_dataset` (4524 kare: 3622 train / 677 valid / 225 test, 640x640, tek sınıf `0`) analiz edilmiş; küçük nesne (`< %0.5` alan) oranının yalnızca %2.1–%3.2 olduğu saptanmıştır.
   - `valid` (677 kare) üzerinde yapılan güven eşiği taramasında eski eşik olan `conf = 0.10` noktasında Recall %97.66 iken Precision %70.87 (F1 %82.14, **0.406 FP/kare**), `conf = 0.20` noktasında Precision %86.41, Recall %95.62, F1 %90.78 (**0.152 FP/kare**), `conf = 0.40` noktasında en yüksek F1 %92.80 (**0.044 FP/kare**) ölçülmüştür. Yanlış pozitifleri ~2.7 kat azaltmak için çalışma eşiği `0.10`'dan `0.20`'ye yükseltilmiştir.
   - Gazebo simülasyonundan otomatik GT etiketli 326 kare (`gazebo_veriseti`: 262 hipodrom, 64 kacis) toplanmış; senaryo bazlı sızıntısız bölme (`kacis` doğrulamada tutularak) ve RTX 4060 GPU üzerinde `imgsz=960` çözünürlükle YOLOv8n (`3,011,043` parametre) yeniden eğitilmiştir (`best.pt`).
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

   - **v1 Baz Ölçüm Teşhisi → v2 İyileştirme Sıçraması:** İlk ablasyon (`v1`) loglarında 3 kök sorun yakalanmıştır: *(i)* `best.pt` 88–116 m uzakta `65–92 px` (`>= %5`) geniş kutu çizdiğinde `yolo_kilit_hazir` uçağı erken frenletmiş (`MAE 86.95–103.63 m`, GT Kilit `%0.00`); *(ii)* `irtifa_ofset_m = 0.0` nedeniyle avcı hedefin `+1.4..+4.7 m` üstünde uçup hedefi yeşil zemine düşürmüş (%5.3 Recall); *(iii)* `TAKIP` modunda `2–5` kare kalınabildiği için `--derotate` etkisi izole edilememiştir. Ardından `ekran_kilit_hazir` gerçek mesafe kilidine (`mesafe_3d <= 34 m`) bağlanmış, `irtifa_ofset_m = -1.2 m` (gökyüzü arka planı), `ideal_mesafe = 17.0 m`, `--conf = 0.14` ve `0.22` kapatma kazancı ile **v2** koşulmuştur. Sonuçta `yolo_v2_hipodrom` uçuşunda **19 adet YOLO (%30.40) ve 19 adet GT <=20.9 m (%29.08)** 4s kilidine ulaşılmış, Mesafe MAE **`86.95 m → 9.64 m` (%89 azalma)** iyileşmiştir. Gerçek `4.95 m/s` kuzeydoğu rüzgarı (`worlds/vtail_runway_ruzgar5ms.sdf`) altında `yolo_v2_ruzgar5ms` yan rüzgar yengeç açısı (X RMSE `252.5 → 342.0 px`) ve arka rüzgar aşımına (`min 7.4 m`, `med 29.8 m`) rağmen `%48.11` FOV Recall ve `2` adet 4s kilitle takibi sürdürmüştür. Ayrıca v1 hibrit uçuşlarındaki kayıp boşluğu P90 süreleri (**0.78 s – 0.89 s**) `0.85 s` `KOMUT_TUTMA` tamponunu veriden doğrulamıştır.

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

---

### 3. GitHub / Versiyon Kontrolü
*Bu dönemde yapılan önemli commit, tag veya merge işlemlerini giriniz.*
**Depo:** `https://github.com/Alpagut-2027/siha-merkez-yazilim` | **Dal:** `yigit-otonom-kodlar`

| Tarih | Commit Mesajı / Tag | Branch / Bağlantı |
| :--- | :--- | :--- |
| 2026-12-17 | `2. gercek ArduPlane ucagi (mini_talon_vtail_2) otonom kontrolu (hedef_ucak.py) ve MAVLink GT eslesmesi` | `yigit-otonom-kodlar` / `0835d93` |
| 2026-12-17 | `Asenkron 20+ FPS YOLO thread'i ve varsayilan --conf 0.20 ayari` | `yigit-otonom-kodlar` / `c90ab91` |
| 2026-12-17 | `Yeni best.pt canli hipodrom testi analiz grafigi (66 adet 4s YOLO kilidi, %86.7 Recall)` | `yigit-otonom-kodlar` / `9dc6543` |
| 2026-12-16 | `Gazebo otomatik YOLO veri toplayici (--veri-topla) ve RTX 4060 egitim scripti (egit_rtx4060.py)` | `yigit-otonom-kodlar` / `b8f3dff` |
| 2026-12-14 | `3B Konum Tabanli Kalman + Orantili Seyrusefer (Normal Takip) ve Hibrit gudum mimarisi eklendi` | `yigit-otonom-kodlar` / `53a09cc` |
| 2026-12-06 | `Ilk statik kontrol log analiz grafigi eklendi` | `yigit-otonom-kodlar` / `a74fdcd` |

*Not:* `.gitignore` kapsamındaki `best.pt` ve `alpagut_veri_paketi.tar.gz` ağırlık/veri paketleri tekrarlanabilirlik için GitHub Release / harici paket sürümlemesiyle arşivlenmektedir.  
*İş Bölümü:* **Yiğit Avşeren** (Gazebo+MAVLink uçuş altyapısı, loglama, 3B Kalman/PN güdümü, `hedef_ucak.py`, RTX 4060 model eğitimi); **Tunahan Mutlu** ([Tunahan'ın yaptığı katkılar eklenecek: örn. literatür taraması, metrik/rapor analizi, test senaryosu doğrulama vb.]).

---

### 4. Projenin Son Durumu
**Genel tamamlanma yüzdesi (tahmini):** % 88

**Tamamlanan modüller / bileşenler:**
1. Her karede tam telemetri + Gazebo GT kaydeden CSV / Meta JSON loglama (`avci_otonom.py`) ve otomatik grafik/metrik çıkarımı (`metrik_analiz.py`).
2. `siha_dataset` + `gazebo_veriseti` veri dağılımı, eşik Precision–Recall analizi (`model_analiz.py`) ve `imgsz=960` domain-uyarlı YOLOv8n (`best.pt`).
3. Sabit hızlı doğrusal Kalman Filtresi + Orantili Seyrüsefer (PN) + 3 fazlı hız/gaz kontrolü (`gudum_kontrol.py`) ve asenkron YOLO çıkarım hattı (`1.2–1.9 ms` döngü).
4. Hipodrom, Kaçış (`kacis`), Çift Gerçek 6-DOF ArduPlane (`hedef_ucak.py`), `--derotate`, `--gudum hibrit` ve ~5 m/s aerodinamik rüzgar (`vtail_runway_ruzgar5ms.sdf`) ablasyon doğrulamaları.

**Devam eden veya başlanmamış kısımlar:**
1. Çoklu tekrarlı (3'er koşu) ortalama ± standart sapma doğrulaması ve ÇMF-AI-LAB erişimi sonrası `yolov8n/s/m` + `imgsz=640 vs 960` karşılaştırması.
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
| **İP-6: Rüzgar, Derotasyon/Hibrit Ablasyonu ve ÇMF-AI-LAB** | 26.12.2026 | — | *(Devam ediyor — hibrit, derotate ve 5 m/s rüzgar testleri tamamlandı; çoklu tekrar & ÇMF-AI-LAB sürüyor)* |
| **İP-7: Gömülü Donanım Gecikme Ölçümü (ONNX) & Poster Sunumu** | 04.01.2027 | — | *(Revize kapsam: gerçek uçuş yerine gömülü gecikme testi ve 4 Ocak posteri)* |

**Plana göre gecikme var mı?**  
- [ ] Hayır, plan dahilinde  
- [x] **Evet, yukarıda açıklandı** *(İP-1..İP-5 paketlerindeki 2–5 günlük teknik sapmalar danışman değerlendirmesi kapsamında eklenen loglama, sentetik veri toplama/yeniden eğitim, EKF GPS-Origin düzeltmesi ve çift gerçek uçak testlerinden kaynaklanmıştır).*

---

### 6. Bir Sonraki Dönem Planı
*Bir sonraki raporlama döneminde (20.12.2026 – 04.01.2027) yapılması planlananlar:*

1. **Çoklu Tekrarlı İstatistiksel Analiz:** Kaçış (`kacis`) ve Çift Uçak senaryolarında `--derotate` + `vtail_runway_ruzgar5ms.sdf` testlerinin 3'er tekrarlı koşulup ortalama ± standart sapma metriklerinin raporlanması.
2. **ÇMF-AI-LAB Model ve Çözünürlük Karşılaştırması:** ÇMF-AI-LAB erişimiyle aynı karma veri setinde `yolov8n / yolov8s / yolov8m` ve `640 vs 960` eğitimlerinin tamamlanması, ONNX/TensorRT dışa aktarımı ve gömülü donanım gecikme ölçümü.
3. **Proje Bilgi Formu ve Akademik Kaynakça Güncellemesi:** Chaumette & Hutchinson (2006), Welch & Bishop (1995), Park vd. (2004, L1 güdüm), Beard & McLain (2012) ve havadan havaya küçük nesne tespiti çalışmalarının proje formuna işlenmesi; düz metin dönüşümü.
4. **Poster Sunumu Hazırlığı (4 Ocak 2027):** Bölüm poster şablonuna uygun akış diyagramı, veri seti dağılım grafiği, eski vs. yeni model ve tekli/çift uçak deneysel karşılaştırma tablolarının basıma hazırlanması.
