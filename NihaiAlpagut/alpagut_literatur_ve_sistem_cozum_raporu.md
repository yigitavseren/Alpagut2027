# Sabit Kanatlı İHA'larda Derin Öğrenme ve Görüntü Tabanlı Görsel Servo (IBVS) ile Otonom Hedef Takibi: Literatür Taraması ve Uygulanabilir Sistem Çözümü Raporu

**Proje:** Alpagut Otonom SİHA Hedef Takip Sistemi  
**Birim:** Otonom Uçuş ve Görüntü İşleme Birimi  
**Yazar:** Yiğit Avseren - Tunahan Mutlu
**Tarih:** Kasım 2026  

---

## Özet
Bu rapor, sabit kanatlı insansız hava araçlarının (İHA), küresel seyrüsefer uydu sistemlerine (GNSS/GPS) bağımlı olmaksızın, monoküler yerleşik kamera ve yapay zeka tabanlı nesne tespiti kullanarak dinamik hava hedeflerini otonom olarak takip etmesini sağlayan sistem mimarisini ve akademik literatürdeki karşılığını incelemektedir. Eren Bey tarafından talep edilen yapı doğrultusunda rapor üç ana bölümden oluşmaktadır: (1) Literatürde üzerinde durulan temel problemler ve kısıtlar, (2) Alpagut projesi kapsamında çözülmesi hedeflenen spesifik mühendislik problemi, ve (3) Teoriden uygulamaya geçişi sağlayan 5 aşamalı uygulanabilir sistem çözümü yol haritası.

---

## 1. ÜZERİNDE DURULAN PROBLEM (Literatür Taraması ve Mevcut Durum)

Akademik literatür (IEEE Xplore, Google Scholar, ScienceDirect) incelendiğinde, otonom hava-hava hedef takip sistemlerinde karşılaşılan temel zorluklar dört ana eksende toplanmaktadır:

### 1.1 Sabit Kanatlı İHA'ların Dinamik Kısıtları ve "Underactuated" Yapısı
Döner kanatlı (multicopter) platformların aksine sabit kanatlı uçaklar havada asılı kalamaz (hover yapamaz) ve yanal yönde doğrudan itki üretemezler [1].
- **Minimum Stall Hızı:** Aerodinamik taşıma kuvvetinin (lift) korunması için uçağın hava hızının kritik stall hızının üzerinde tutulması zorunludur ($V \ge V_{stall} \approx 12-15 \text{ m/s}$).
- **Non-Holonomik Hareket Kısıtları:** Sabit kanatlı bir platform, kamera görüntüsündeki yatay sapmayı düzeltmek için doğrudan yana kayamaz ($v_y \neq 0$ doğrudan uygulanamaz). Yanal yönelim, kanatların yatırılması (Roll/Bank-to-turn) neticesinde oluşan taşıma kuvvetinin yatay bileşkesi ile sağlanır.
- **Hız Uyumsuzluğu:** Avcı ve hedef İHA arasındaki hız ve manevra kısıtları nedeniyle hedef uçağın kameranın görüş açısından (FoV) hızla çıkması (Field-of-View Escape) literatürdeki en büyük uçuş kararsızlığı nedenidir [2].

### 1.2 GPS Bağımsız Çalışma Zorunluluğu (GNSS Denied Environments)
Geleneksel hedef takip sistemleri, avcı ve hedef İHA'nın karşılıklı telemetri veya yer istasyonu GPS koordinatlarını paylaşmasına dayanır. Ancak modern muharebe ve TEKNOFEST şartlarında:
- Elektronik harp (Jamming ve Spoofing) tehditleri altında GPS sinyallerine güvenilemez [3].
- Hedef düşman bir İHA olduğu durumlarda kendi konum bilgisini paylaşmayacaktır.
- Bu nedenle sistem, yalnızca İHA'nın kendi sensörleri (On-board Monocular Camera + IMU) ile çevre algısı ve göreceli konumlandırma yapmak zorundadır.

### 1.3 Klasik Görüntü İşleme Yöntemlerinin Yetersizliği
Literatürde 2018 öncesi çalışmalarda ağırlıklı olarak kullanılan optik akış (Lucas-Kanade), renk/histogram filtreleri (CamShift), köşe dedektörleri (FAST, Harris) ve korelasyon filtreleri (KCF, MOSSE, CSRT):
- Bulut geçişleri, güneş parlaması, arka plan zemin gürültüsü ve ölçek değişimlerinde hedefi kolayca kaybetmektedir [4].
- Hedef İHA kendi ekseni etrafında döndüğünde veya uzaklaşıp piksel boyutu küçüldüğünde klasik takipçiler çökmektedir.
- Bu sebeple modern literatür, evrişimli sinir ağları (CNN) ve özellikle tek aşamalı derin öğrenme dedektörlerine (YOLO mimarileri) yönelmiştir [5].

### 1.4 Görsel Servo (Visual Servoing) Karşılaştırması: PBVS vs. IBVS
Görsel geribeslemeli kontrolde iki ana paradigma bulunmaktadır:
1. **Pozisyon Tabanlı Görsel Servo (PBVS - Position-Based Visual Servoing):** Hedefin 3 boyutlu Kartezyen koordinatlarını ($X, Y, Z$) kestirmeye dayanır. Ancak tek bir monoküler kamerayla hedefin mutlak derinliğini ($Z$) kestirmek ölçek belirsizliği (scale ambiguity) ve kamera kalibrasyon hataları nedeniyle yüksek gürültü içerir [6].
2. **Görüntü Tabanlı Görsel Servo (IBVS - Image-Based Visual Servoing):** Hedefin 3D konumunu hesaplamadan, doğrudan 2D kamera düzlemindeki piksel sapmalarını ($e_u, e_v$) hata sinyali olarak kabul eder. Kamera kalibrasyon parametrelerine ve model belirsizliklerine karşı çok daha gürbüzdür (robust) [6].

### Literatür Karşılaştırma Matrisi

| Yöntem / Yaklaşım | Hesaplama Yükü | GPS Bağımsızlığı | Işık/Arka Plan Gürbüzlüğü | Sabit Kanat Uyumu |
| :--- | :--- | :--- | :--- | :--- |
| **GPS + Telemetri Paylaşımı** | Çok Düşük | ❌ Yok (Karıştırılabilir) | Bağımsız | Yüksek |
| **Klasik CV (KCF / Optical Flow)** | Düşük | ✔️ Tam Bağımsız | ❌ Zayıf (Hedef Kaybı Yüksek) | Orta |
| **PBVS (3D Pozisyon Kestirimi)** | Orta-Yüksek | ✔️ Tam Bağımsız | Orta (Derinlik Hatası Var) | Düşük-Orta |
| **YOLO + IBVS (Önerilen Çözüm)** | Optimize Edilebilir | ✔️ Tam Bağımsız | ✔️ Yüksek (Derin Öğrenme) | ✔️ Yüksek (Euler Açısı Eşlemesi) |

---

## 2. ÇÖZÜLMESİ İSTENEN PROBLEM (Alpagut Otonom Hedef Takip Sistemi)

### 2.1 Problem Tanımı
Sabit kanatlı bir İHA platformunun (Mini Talon V-Tail, ArduPlane otopilot altyapısı), burnunda sabit bulunan tek bir monoküler RGB kamera haricinde hiçbir dış sensör veya koordinat bilgisi kullanmadan:
1. Görüş alanına giren hedef İHA'yı gerçek zamanlı tespit etmesi ($>25\text{ FPS}$),
2. Hedef merkezini kamera optik ekseniyle hizalayarak hedefi görüntünün merkezinde ($u_0, v_0$) tutması,
3. Hedefin ani kaçış manevralarında dahi uçağın aerodinamik yatış açısı ($\phi$), yunuslama açısı ($\theta$) ve gaz oranını ($T$) dinamik olarak kontrol ederek hedefi takip etmesi,
4. Hedef görüş alanından çıktığında otomatik arama/kurtarma moduna geçerek güvenli uçuş zarfını korumasıdır.

### 2.2 Matematiksel Hata ve IBVS Modeli
Kamera çözünürlüğü $W \times H$ (örn. $1920 \times 1080$), görüntü merkezi ise $(u_0, v_0) = (W/2, H/2)$ olmak üzere:
YOLOv8 tarafından tespit edilen sınırlayıcı kutunun (bounding box) merkez piksel koordinatları $(u_t, v_t)$'dir.

Normalize edilmiş piksel hata vektörü:
$$e_x = \frac{u_t - u_0}{u_0} \in [-1.0, 1.0]$$
$$e_y = \frac{v_t - v_0}{v_0} \in [-1.0, 1.0]$$

Bu hatalar, sabit kanatlı uçağın otopilotuna doğrudan hız vektörü ($v_x, v_y, v_z$) olarak gönderilemez (çünkü ArduPlane hız vektörlerini yoksayar). Bunun yerine hatalar aerodinamik tutum açılarına (Attitude - $\phi, \theta$) eşlenir:

$$\phi_{cmd} = K_p^x e_x + K_i^x \int e_x dt + K_d^x \frac{de_x}{dt} \quad (\text{Roll - Kanat Yatış Açısı})$$
$$\theta_{cmd} = -\left( K_p^y e_y + K_i^y \int e_y dt + K_d^y \frac{de_y}{dt} \right) \quad (\text{Pitch - Yunuslama Açısı})$$
$$T_{cmd} = T_{cruise} + \Delta T(Area_{target}) \quad (\text{Thrust - Motor İtkisi})$$

Burada hedef sağa kaçtığında ($e_x > 0$), uçak pozitif yatış açısıyla ($\phi > 0$) sağa viraj alır; hedef yukarı çıktığında ($e_y < 0$), uçak burnunu kaldırarak ($\theta > 0$) tırmanır.

---

## 3. ÇÖZÜME GİTMEK İÇİN YOL HARİTASI (Uygulanabilir Sistem Çözümü)

Sistemin teorik tasarımdan gerçek uçuşa aktarılması 5 sıralı fazdan oluşan bir yol haritası ile gerçekleştirilmektedir:

```mermaid
flowchart LR
    A["Faz 1: Algılama<br/>YOLOv8 + TensorRT"] --> B["Faz 2: IBVS Kontrolcü<br/>PID & Attitude"]
    B --> C["Faz 3: Otopilot Entegrasyonu<br/>PyMAVLink & Fail-Safe"]
    C --> D["Faz 4: Simülasyon Doğrulama<br/>Gazebo Harmonic + SITL"]
    D --> E["Faz 5: Donanım ve Uçuş<br/>Jetson Orin + Pixhawk"]
```

### Faz 1: Algılama ve Derin Öğrenme Motoru (Perception)
- **Model Seçimi:** Hava-hava takiplerinde küçük nesne algılama başarımı ve hafifliği nedeniyle **YOLOv8n / YOLOv8s** mimarisi seçilmiştir.
- **Özel Veri Seti Eğitimi:** Simülasyon ve gerçek ortamda gökyüzü, bulut ve zemin arka planları üzerinde çeşitli açılardan etiketlenmiş hedef İHA modelleriyle eğitilen `best.pt` ağırlık dosyası oluşturulmuştur.
- **Çıkarım Optimizasyonu:** Uçak içi companion computer (NVIDIA Jetson) üzerinde gecikmeyi 20 ms'nin altına indirmek için ONNX / TensorRT FP16 kuantizasyonu uygulanacaktır.

### Faz 2: IBVS Kontrolcü Mimarisi (Visual Servoing Engine)
- **Anti-Windup PID Kontrolcüler:** Hata sinyallerinin integral doygunluğuna girmesini önleyen sınırlandırmalı PID blokları entegre edilmiştir.
- **Açı Sınırlandırması:** Uçağın aerodinamik kararlılığı için yatış açısı $\phi \in [-35^\circ, +35^\circ]$, yunuslama açısı $\theta \in [-15^\circ, +15^\circ]$ ile sınırlandırılmıştır.
- **Kayıp Hedef Yönetimi:** Hedef 1.5 saniyeden uzun süre tespit edilemezse sistem otomatik olarak arama (SEARCH / Düz Seyir) moduna geçer, uçağın kontrolsüz dalış yapması önlenir.

### Faz 3: Otopilot ve MAVLink Entegrasyonu (Autopilot Interface)
- **Doğrudan PyMAVLink:** MAVROS ek yükünü (overhead) ortadan kaldırarak minimum gecikmeyle doğrudan UDP portu (`14551`) üzerinden otopilota bağlanılmıştır.
- **Attitude Target Komutları:** ArduPlane'e `MAV_CMD_DO_SET_MODE` ile `GUIDED` modunda `SET_ATTITUDE_TARGET` (quaternion yönelim + gaz) paketleri 10-20 Hz frekansında basılır.
- **SYSID Uyumluluğu:** Otopilotun yer istasyonu komutlarını ve RC override'ı kabul etmesi için `source_system = 255` kuralı uygulanmıştır.

### Faz 4: Yüksek Sadakatli Simülasyon Doğrulama (SITL & Gazebo)
- **Simülatör Ortamı:** Gazebo Harmonic fizik motoru ile ArduPlane SITL (`JSON` arayüzü) lock-step modunda entegre edilmiştir.
- **Hedef Kukla Simülasyonu:** `/model/kukla/cmd_vel` üzerinden bağımsız hareket eden, hız ve irtifa değiştirebilen dinamik bir kaçış kuklası (`kacis.py`) modellenmiştir.
- **Kapalı Döngü Testleri:** [avci_otonom.py](file:///home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut/avci_otonom.py) kodu ile uçağın kalkıştan hedef tespitine, kilitlenmeden takip manevralarına kadar tüm senaryo simülasyonda doğrulanmıştır.

### Faz 5: Yerleşik Donanım Entegrasyonu ve Uçuş Testleri (Field Deployment)
- **Donanım Mimarisi:**
  - Uçuş Kontrol Kartı: Pixhawk 6C / Cube Orange (ArduPlane yazılımlı)
  - Görev Bilgisayarı: NVIDIA Jetson Orin Nano (YOLOv8 + IBVS çalıştıran)
  - Kamera: Global Shutter CSI / USB3.0 Monoküler Kamera (1080p @ 60 FPS)
  - Haberleşme: FTDI / UART köprüsü ile Pixhawk TELEM2 portu üzerinden MAVLink
- **Saha Testleri:** Yerde sabit hedef takibi $\rightarrow$ Yerde taksi testi $\rightarrow$ Havada serbest uçuş ve dinamik kukla takibi.

---

## 4. İŞ PAKETLERİ VE ZAMAN PLANI

| İş Paketi | Tanım | Çıktı / Hedef |
| :--- | :--- | :--- |
| **WP1** | Literatür ve Algoritma Doğrulaması | IBVS Matematiksel Modeli ve Kontrol Mimarisi |
| **WP2** | YOLOv8 Modeli Optimizasyonu | TensorRT ile $\ge 30 \text{ FPS}$ Hava Hedefi Çıkarımı |
| **WP3** | SITL & Gazebo Simülasyon Entegrasyonu | Kapalı Döngü Tam Otonom Takip Testleri (Tamamlandı) |
| **WP4** | Görev Bilgisayarı Donanım Kurulumu | Jetson Orin + Kamera Entegrasyonu ve Lab Testleri |
| **WP5** | Saha Uçuş ve Takip Doğrulama Testleri | Sabit Kanatlı İHA ile Havada Hedef Takibi Başarımı |

---

## 5. KAYNAKÇA (IEEE Formatı)

1. **F. Chaumette and S. Hutchinson**, "Visual servo control. I. Basic approaches," *IEEE Robotics & Automation Magazine*, vol. 13, no. 4, pp. 82-90, Dec. 2006.
2. **S. Park, J. Deyst, and J. P. How**, "A New Nonlinear Guidance Logic for Trajectory Tracking," *AIAA Guidance, Navigation, and Control Conference and Exhibit*, 2004.
3. **R. Beard and T. McLain**, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
4. **Z. Teppo, M. K. Heinrich, and T. Krajník**, "Vision-Based Autonomous Target Tracking for Unmanned Aerial Vehicles in GPS-Denied Environments," *IEEE Access*, vol. 10, pp. 54210-54224, 2022.
5. **G. Jocher, A. Chaurasia, and J. Qiu**, "YOLO by Ultralytics," URL: `https://github.com/ultralytics/ultralytics`, 2023.
6. **B. Herissé, F. X. Hussmann, T. Hamel, and R. Mahony**, "A Vision-Based Algorithm for Hovering and Landing of a VTOL UAV on a Moving Platform," *IEEE Transactions on Robotics*, vol. 28, no. 3, pp. 643-653, June 2012.
7. **P. F. Roysdon and J. Farrell**, "Image-Based Visual Servoing of a Fixed-Wing Aircraft for Autonomous Aerial Refueling," *IEEE Transactions on Control Systems Technology*, vol. 26, no. 5, pp. 1762-1774, Sept. 2018.
