# BİTİRME PROJESİ BİLGİ FORMU

| Bilgi Alanı | Değer |
| :--- | :--- |
| **Proje Adı (Tam Başlık)** | **Alpagut: Sabit Kanatlı İHA için Derin Öğrenme, Görüntü Tabanlı Kontrol ve 3B Kalman Destekli Otonom Çoklu Hava Hedefi Takip Sistemi** |
| **Öğrenciler** | 1. Yiğit AVSEREN (2230656011)  ·  2. Tunahan MUTLU (2230656613) |
| **Danışman** | Prof. Dr. Erdinç UZUN |
| **Bölüm / Kurum** | Tekirdağ Namık Kemal Üniversitesi, Çorlu Mühendislik Fakültesi, Bilgisayar Mühendisliği Bölümü |
| **Kod Deposu (GitHub)** | `https://github.com/Alpagut-2027/siha-merkez-yazilim` (Dal: `yigit-otonom-kodlar`) |
| **Güncelleme Tarihi** | 26.12.2026 |

---

### 1. Özet

Alpagut projesi, TEKNOFEST Savaşan İHA görev senaryosunda sabit kanatlı bir avcı İHA'nın (Mini Talon V-Tail) gökyüzündeki tekli ve çoklu rakip sabit kanatlı İHA'ları gerçek zamanlı olarak algılayıp hedef vuruş alanı (%50 x %50 merkez penceresi, kesintisiz >= 4.0 s) içinde otonom biçimde takip ve kilitlenme gerçekleştirmesini amaçlamaktadır. Sabit kanatlı platformlar havada sabit asılı kalamadığından hız farkı, keskin dönüş manevraları, kamera yatış (roll) bağlaşımı ve küçük hedef boyutu gibi nedenlerle klasik yalnızca-görüntü tabanlı PID (görüntü düzlemi piksel hatası e_x, e_y) güdümü uzak hedeflerde yetersiz kalmakta; ayrıca senkron derin öğrenme çıkarımı CPU üzerinde kontrol döngüsünü 2.2–3.5 FPS düzeyine düşürmektedir.

Bu sorunları aşmak üzere Alpagut mimarisinde dört temel katman geliştirilmiştir: (1) Senkron çıkarım bloklamasını ortadan kaldıran Asenkron YOLOv8n algılama hattı (imgsz=960, conf=0.14) ve gerçek İHA görüntülerine (siha_dataset, 4.524 kare) eklenen Gazebo sentetik verileriyle (gazebo_veriseti, 326 kare) domain uyarlaması; (2) Yarışma telemetrisini modelleyen 1 Hz hedef konum/hız akışı üzerinde çalışan 6-durumlu sabit hızlı doğrusal Kalman Filtresi (HedefKalmanKestirici); (3) Hedefin önleme noktasına göre 3 fazlı hız/gaz kontrolü (IRTIFA_ESITLE, YAKLASMA_TAM, HIZ_ESIT), gökyüzü arka planını koruyan -1.2 m irtifa ofseti ve <= 34 m fren kilidine sahip Orantılı Seyrüsefer (PN) güdümü; (4) Gökyüzündeki 6 rakip İHA arasından mesafe, avcı burun açısı, kuyruk (aspect) açısı ve sadakat histerezisi ile en elverişli hedefi seçip 4.0 s vuruş kilidi sonrası sıradakine geçen CokluHedefSecici ile canlı kuşbakışı 2B Taktik Radar (TaktikHarita2D).

Gazebo Harmonic + ArduPlane V4.7 6-DOF SITL ortamında yürütülen kapsamlı deneylerde; yalnızca gerçek verilerle eğitilen model Gazebo içinde mAP@50 = %2.05 skorunda kalırken domain-uyarlı yeni modelle mAP@50 = %76.36 değerine yükselmiştir. Asenkron algılama sayesinde ana kontrol döngüsü 2.7 FPS'den 594–743 FPS (1.3–1.7 ms) seviyesine çıkmıştır. Uzun süreli (1072.2 s) hipodrom doğrulamasında 109 adet YOLO (%44.24) ve 101 adet Gazebo Ground Truth (GT <= 20.9 m, %39.61) 4.0 s kilitlenmesi, %88.79 FOV-İçi Recall ve 6.59 m Mesafe MAE ölçülmüştür. Ayrıca 3 senaryoda 3'er tekrarlı ortalama ± standart sapma analizleri, Kalman / KOMUT_TUTMA (0.85 s) / derotasyon ablasyonları, ~5 m/s rüzgar testi, çift gerçek ArduPlane takibi ve 6-İHA sürü doğrulaması tamamlanmıştır.

---

### 2. Bilimsel Nitelik ve Özgünlük

Hava hedeflerinin tespit ve takibi üzerine literatürde sıklıkla milimetre-dalga radar, LiDAR veya aktif RGB-D derinlik sensörlerine başvurulmaktadır; ancak küçük sabit kanatlı İHA platformlarında yük kapasitesi, aerodinamik sürüklenme, güç tüketimi ve derinlik sensörlerinin kısa çalışma menzili (~10–20 m) bu donanımların havadan havaya kullanımda uygulanabilirliğini sınırlandırmaktadır [6, 7]. Buna karşılık pasif tekil RGB kameralar hafif ve düşük güç tüketimli olmakla birlikte, uzak mesafede hedefin görüntüde birkaç piksele düşmesi [6], hareketli kamera arka planı ve monoküler ölçek belirsizliği gibi zorluklar üretmektedir [7].

Alpagut çalışmasının bilimsel ve mühendislik özgünlükleri şu dört noktada toplanmaktadır:

1. **Görüntü Tabanlı PID ile 3B Kalman / Orantılı Seyrüseferin Hibrit Entegrasyonu:** İlk aşamada kullanılan klasik piksel tabanlı PID güdümü, Chaumette ve Hutchinson (2006) [1] tarafından tanımlanan etkileşim matrisi (image Jacobian) yaklaşımından farklı olarak doğrudan piksel hatalarını (e_x, e_y) roll ve pitch komutlarına eşliyordu ve uzak hedeflerde derinlik/kapanma hızı eksikliği nedeniyle istikrarsız kalıyordu. Revize edilen Alpagut mimarisinde ise seyrek 1 Hz yarışma telemetrisini sabit hızlı doğrusal Kalman filtresiyle (Welch ve Bishop, 1995 [2]) 20+ Hz kestirime dönüştüren, ardından önleme açısını (t_lead) ve görüş hattı dönüş hızını (omega_los) dikkate alan Orantılı Seyrüsefer (PN) [4] güdümünü monoküler YOLO vuruş kilidi (<= 34 m mesafe şartlı frenleme) ile birleştiren hibrit bir kontrol yapısı tasarlanmıştır.
2. **Sentetik Alan Uyarlaması (Sim-to-Sim / Domain Adaptation) ve Nesne Boyutu Analizi:** Gerçek İHA veri setlerinde (siha_dataset) etiketlerin %81.8'i >= %2 alan kaplayan yakın hedeflerden oluştuğu için model uzak/küçük simülasyon hedeflerinde %2.05 mAP@50'de kalmıştır. Gazebo gerçek poz verilerinden otomatik GT projeksiyonuyla toplanan küçük-hedef ağırlıklı 326 karelik veriyle yapılan sızıntısız karma eğitim (imgsz=960) sonrası mAP@50 = %76.36 değerine sıçranmıştır.
3. **Veriden Gerekçelendirilmiş Bileşen Ablasyonları ve Kahin (Oracle) Üst Sınır Kıyaslaması:** Literatürdeki pek çok simülasyon çalışmasının aksine yalnızca tek bir başarılı uçuş videosu yerine; Gazebo GT tabanlı kahin (oracle) üst sınırı ile karşılaştırmalı, Kalman açık/kapalı, KOMUT_TUTMA (0.0 s vs 0.85 s kayıp boşluğu P90 = 0.78–0.89 s gerekçesiyle), görüntü derotasyonu ve gerçek 4.95 m/s aerodinamik rüzgar etkileri 3'er tekrarlı istatistiksel ölçümle (Mean ± Std) kanıtlanmıştır.
4. **Çoklu Sabit Kanatlı Hedef Seçimi ve Yörünge Takibi:** Gökyüzünde aynı anda uçan 6 bağımsız hedef İHA arasından yalnızca en yakın olanı değil; sabit kanatlı dönüş yarıçapını koruyan (>= 40 m), avcı burun açısını ve kuyruktan yakalama (aspect) açısını optimize eden, hedef atlamasını önlemek için sadakat histerezisi (+16 puan, 6.0 s tutma) ve 4.0 s vuruş sonrası soğutma uygulayan CokluHedefSecici geliştirilmiş ve gerçekçi v1 -> v2 hatası -99.9 px RMSE iyileştirmesiyle ölçülmüştür.

---

### 3. Yöntem

Alpagut sistemi modüler bir yazılım mimarisi üzerinde beş aşamalı bir veri ve kontrol akışıyla çalışmaktadır:

1. **Simülasyon Ortamı ve Telemetri Altyapısı:** Fizik ve aerodinamik benzetim, Gazebo Harmonic ortamında Mini Talon V-Tail modeli (vtail_runway.sdf, vtail_runway_ruzgar5ms.sdf ve 6 hedefli vtail_runway_suru.sdf) ile ArduPlane V4.7 6-DOF SITL (pitot tüpsüz ARSPD_TYPE=0 ve TECS hız-irtifa denetimi) üzerinden yürütülmektedir. EKF_STATUS_REPORT ((flags & 0x3F) == 0x3F ve const-pos == 0) ve 22 m AGL kalkış kilidi ile pistte erken mod geçişi ve barometre origin sapmaları engellenmiştir.
2. **Asenkron Derin Öğrenme Algılama ve Eşik Seçimi (avci_otonom.py, model_analiz.py):** 1280 x 720 çözünürlüklü 63 deg HFOV kamera kareleri AsenkronYoloAlgilayici iş parçacığına iletilir. YOLOv8n (3,011,043 parametre, imgsz=960) arka planda CPU üzerinde ~242 ms (i7-13650HX) sürerken ana güdüm döngüsü bloke olmadan 1.3–1.7 ms (594–743 FPS) hızda çalışır. valid kümesinde (677 kare) yapılan conf taramasında 0.10 değerinin FP/kare oranını 0.406'ya çıkardığı gösterilmiş ve uzak hedef recall-hassasiyet dengesi için conf = 0.14 seçilmiştir.
3. **3B Doğrusal Kalman Filtresi ve Orantılı Seyrüsefer Güdümü (gudum_kontrol.py):** 1 Hz sıklıkla gelen rakip konum ölçümleri 6-durumlu [x, y, z, vx, vy, vz] sabit hızlı Kalman filtresiyle (HedefKalmanKestirici) 20+ Hz kestirime çevrilir. OrantiliSeyruseferGudum modülü uyarlamalı önleme süresi (t_lead) ve görüş hattı açısal hızıyla (omega_los) ArduPlane GUIDED moda ufuk projeksiyonlu waypoint ve 3 fazlı hava hızı komutu (IRTIFA_ESITLE, YAKLASMA_TAM 22 m/s, HIZ_ESIT ~14 m/s) üretir. Gökyüzü arka planını korumak için irtifa_ofset_m = -1.2 m, erken frenlemeyi önlemek için mesafe_3d <= 34 m şartı uygulanır.
4. **Çoklu Hedef Seçimi ve 2B Taktik Radar (taktik_harita.py):** CokluHedefSecici sınıfı 1 Hz yarışma paketlerindeki tüm hedefleri 40–160 m ideal mesafe (< 35 m yakın dönüş cezası), burun açısı, kuyruk aspect açısı ve vurulmamış hedef (+18) kriterleriyle puanlar. TaktikHarita2D modülü ise kuşbakışı 2B haritada avcı FOV konisini, hız vektörlerini, PN kesişme noktasını ve 20.9 m Vuruş Alanını canlı görselleştirir.
5. **Çoklu Senaryo ve Çift Uçak Doğrulama Protokolü (kukla_otonom.py, hedef_ucak.py, metrik_analiz.py):** Sistem yalnızca tekli kukla hipodromunda değil; kacis, seed'li rastgele (n=3 tekrar), ikinci tam 6-DOF ArduPlane SITL uçağı (-I1) takibi, ~4.95 m/s kuzeydoğu rüzgarı ve 6 uçaklı sürü ortamında test edilmiş; her kare CSV/JSON loglarına yazılarak TEKNOFEST 4.0 s kilitlenme, Piksel RMSE, Mesafe MAE ve uçtan uca gecikme otomatik hesaplanmıştır.

---

### 4. Yaygın Etki

- **Ulusal Yarışmalara ve Savunma Ekosistemine Doğrudan Katkı:** TEKNOFEST Savaşan İHA şartnamesiyle birebir uyumlu vuruş alanı (%50 x %50, >= 4.0 s kilitlenme) ve gerçekçi 1 Hz sunucu telemetrisi mimarisi sayesinde üniversite İHA takımlarının saha öncesi yazılım doğrulama maliyetini ve kırım riskini düşürmektedir.
- **Düşük Maliyetli Donanım ve Sim-to-Real Altyapı Kazanımı:** Ağır ve pahalı radar/LiDAR yükleri yerine hafif monoküler kamera ve küçük boyutlu YOLOv8n ağı kullanılması, düşük maliyetli mini sabit kanatlı İHA'larda gerçek zamanlı otonom takibi erişilebilir kılmaktadır. Asenkron çıkarım mimarisi Jetson/Raspberry Pi gibi gömülü kartlara geçiş için doğrudan hazır yapı sunmaktadır.
- **Tekrarlanabilir Açık Bilimsel Kıyaslama (Benchmark) Aracı:** Projede geliştirilen otomatik Gazebo GT projeksiyonlu veri toplayıcı (--veri-topla), uçuş loglama + metrik çıkarım aracı (metrik_analiz.py), eşik analiz aracı (model_analiz.py), 5 m/s rüzgar/6-İHA sürü dünyaları ve canlı 2B Taktik Radar; sabit kanatlı otonom takip algoritmalarını test etmek isteyen diğer araştırmacı ve öğrenciler için tekrarlanabilir bir deney platformu oluşturmaktadır.

---

### 5. Kaynaklar

1. F. Chaumette and S. Hutchinson, "Visual servo control. I. Basic approaches," *IEEE Robotics & Automation Magazine*, vol. 13, no. 4, pp. 82–90, Dec. 2006.
2. G. Welch and G. Bishop, "An Introduction to the Kalman Filter," University of North Carolina at Chapel Hill, Department of Computer Science, Technical Report TR 95-041, 1995.
3. S. Park, J. Deyst, and J. P. How, "A New Nonlinear Guidance Logic for Trajectory Tracking," *AIAA Guidance, Navigation, and Control Conference and Exhibit*, Aug. 2004.
4. P. Zarchan, *Tactical and Strategic Missile Guidance*, Progress in Astronautics and Aeronautics, American Institute of Aeronautics and Astronautics (AIAA), 6th/7th Edition.
5. R. W. Beard and T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
6. A. Rozantsev, V. Lepetit, and P. Fua, "Detecting Flying Objects Using a Single Moving Camera," *IEEE Transactions on Pattern Analysis and Machine Intelligence (TPAMI)*, vol. 39, no. 5, pp. 879–892, May 2017.
7. Y. Zheng, Z. Chen, D. Lv, Z. Li, Z. Lan, and S. Zhao, "Air-to-Air Visual Detection of Micro-UAVs: An Experimental Evaluation of Deep Learning," *IEEE Robotics and Automation Letters (RA-L)*, vol. 6, no. 2, pp. 1020–1027, Apr. 2021.
8. G. Jocher, A. Chaurasia, and J. Qiu, "Ultralytics YOLOv8," Software Repository, URL: https://github.com/ultralytics/ultralytics, 2023.
9. ArduPilot Development Team, "ArduPlane Documentation: SITL Simulation, TECS and Guided Control," URL: https://ardupilot.org/plane/, Erişim: 2026.
10. Open Source Robotics Foundation, "Gazebo Harmonic: Simulation & Transport Libraries," URL: https://gazebosim.org/, Erişim: 2026.
