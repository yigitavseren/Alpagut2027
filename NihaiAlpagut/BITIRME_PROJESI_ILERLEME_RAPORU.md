# BİTİRME PROJESİ İLERLEME RAPORU

| Rapor No: 3 / 6 | Raporlama Dönemi: 15.10.2026 – 23.11.2026 |
| :--- | :--- |
| **Proje Adı** | Sabit Kanatlı İnsansız Hava Aracı için Derin Öğrenme ve Görüntü Tabanlı (IBVS) Otonom Hava Hedefi Takip Sistemi |
| **Öğrenci(ler)** | 1. Yiğit Avşeren (Öğrenci No: ....................) <br> 2. .................................................... <br> 3. .................................................... |
| **Danışman** | [Danışman Öğretim Üyesi Adı Soyadı] |
| **Rapor Tarihi** | 23.11.2026 |

---

### 1. Bu Dönemde Yapılan Çalışmalar
*Raporlama döneminde tamamlanan görevleri, yazılan kodları ve üretilen çıktıları açıklayınız.*

Bu raporlama döneminde projenin çekirdek otonomi, algılama ve kontrol katmanları üzerinde çalışılmış; simülasyon ortamında kapalı döngü otonom hava takip testleri başarıyla gerçekleştirilmiştir:

1. **Simülasyon ve Otopilot Entegrasyonu:**
   - Gazebo Harmonic ve ArduPlane SITL simülasyon ortamları Mini Talon V-Tail gövde modeliyle tam entegre çalışır hale getirilmiştir.
   - Otopilot haberleşmesi için `PyMAVLink` protokolü yapılandırılmış; otopilot telemetri verileri (irtifa, hava hızı, roll/pitch/yaw açıları, pusula yönü) 10 Hz frekansta anlık dinlenmiştir.
   - Uçağın pistten güvenli aerodinamik kalkışını sağlayan ve kamera görüntüsünü bloklamayan asenkron kalkış durum makinesi (`KALKIS` modu) geliştirilmiştir.

2. **YOLOv8 Tabanlı Hava Hedefi Tespiti:**
   - Monoküler gövde kamerasından alınan görüntüler üzerinde gerçek zamanlı hedef tespiti yapmak üzere YOLOv8 mimarisi (`best.pt`) sisteme entegre edilmiştir.
   - Düşük çözünürlüklü veya uzaktaki küçük hedeflerin kaçırılmaması için tespit eşiği optimize edilmiş (`conf = 0.10`), çıkarım hızı 640x640 boyutunda ortalama 12-14 FPS olarak ölçülmüştür.

3. **Görüntü Tabanlı Görsel Seyrüsefer (IBVS) ve Kontrolcü Geliştirme (`avci_otonom.py`):**
   - Hedef merkezinin kamera optik ekseninden olan piksel sapmalarını ($e_x, e_y$) girdi alan oransal-integral-türevsel (PID) kontrolcüler kodlanmıştır.
   - Hesaplanan piksel hataları normalize edilerek ArduPlane otopilotuna `SET_ATTITUDE_TARGET` MAVLink mesajları ile roll (yatış) ve pitch (yunuslama) açı komutları olarak gönderilmiştir.
   - Hedefin ani manevralarda veya uzak mesafelerde anlık olarak görüş alanından çıkması (flicker) durumunda uçağın takibi hemen bırakmaması için 0.85 saniyelik **Tahmini Takip / Dead Reckoning** hafıza algoritması eklenmiştir.
   - Hedefin tamamen kaybolması durumunda uçağın düz uçup kaybolmasını engelleyen $16^\circ$ yatış açılı **360 Derece Aktif Arama Devriyesi (Search Loiter)** modu uygulanmıştır.

4. **Otonom Hedef Simülatörü Geliştirme (`kukla_otonom.py`):**
   - Algoritmanın havada test edilebilmesi için bağımsız bir hedef İHA modeli (Kukla) Gazebo `cmd_vel` arayüzü üzerinden otonomlaştırılmıştır.
   - Hedefin pistten sonsuza uçup gitmesini önlemek ve %100 karşılaşma garantisi sağlamak için pist üzerinde $200\text{m} \times 80\text{m}$ kapalı devre uçan **Hipodrom (Racetrack) Devriye Rotası** geliştirilmiştir.

5. **Kullanıcı Arayüzü ve Canlı HUD (OSD):**
   - OpenCV tabanlı kompakt ve serbest boyutlandırılabilir (800x450 piksel) HUD ekranı geliştirilmiş; anlık hedef kilit durumu, piksel hatası, otopilot modu ve telemetriler canlı ekrana yansıtılmıştır.

---

### 2. Karşılaşılan Sorunlar ve Çözümler
*Teknik veya organizasyonel sorunları ve uygulanan / planlanan çözümleri yazınız. Çözülmemişse sebebini belirtiniz.*

1. **Erken Mod Değişimi ve Pistte Stoll/Kaza Riski:**
   - *Sorun:* Uçak kalkış esnasında pistte ilerlerken yerdeki hedefi algıladığı anda henüz güvenli irtifaya çıkmadan doğrudan `GUIDED` moda geçip yatış (roll) komutu veriyor, bu da kanat ucunun piste sürtünmesine veya kalkışın durmasına yol açıyordu.
   - *Çözüm:* Durum makinesine 22 metre AGL "Güvenli Kalkış İrtifası" koşulu eklendi. Uçak 22 metreye ulaşana kadar native `TAKEOFF` modunda tam güç tırmanmaya devam eder; hedef kilitli olsa dahi aerodinamik olarak güvenli irtifaya ulaşmadan takip manevralarına başlanmaz.

2. **Ayrık Uçuş Geometrisi ve Havada Karşılaşamama Problemi:**
   - *Sorun:* İlk testlerde kukla uçak doğrusal hatta $11.5\text{ m/s}$ hızla uçtuğu için 1 dakikada pistten 700 metre uzaklaşıyordu; avcı uçak ise kalkış sonrası pist üstünde dairesel arama devriyesi attığından havada karşılaşmaları nadir gerçekleşiyordu.
   - *Çözüm:* `kukla_otonom.py` içerisine kapalı döngü "Hipodrom / Racetrack Devriyesi" kodlandı. Hedef uçak pist koridoru üzerinde periyodik olarak $180^\circ$ dönüşler yaparak sahadan ayrılmaz hale getirildi; böylece her 25-30 saniyede bir avcının görüş alanına girmesi sağlandı.

3. **Uzaktaki Küçük Hedeflerin Algılanamaması ve Takip Kararsızlığı:**
   - *Sorun:* Hedef uzak mesafedeyken (küçük piksel alanı) tespit güven skoru 0.15–0.22 bandında kaldığından standart eşik (0.25) hedefi eliyor; tespitin 1 kare kaybolup 1 kare gelmesi kontrolcünün titremesine (chattering) neden oluyordu.
   - *Çözüm:* Tespit eşiği `conf = 0.10` değerine çekildi ve 0.85 saniyelik "Dead Reckoning" tamponu uygulandı. Hedef anlık kaybolsa dahi son geçerli komut korunarak yumuşak takip sağlandı.

4. **Kamera Görüntü Penceresinin Ekranı Kaplaması ve Bloklama:**
   - *Sorun:* OpenCV penceresi `WINDOW_AUTOSIZE` olarak açıldığında simülasyonu kapatıyordu.
   - *Çözüm:* Pencere modu `WINDOW_NORMAL` yapılarak 800x450 piksele ölçeklendirildi ve kullanıcı tarafından mouse ile serbestçe boyutlandırılabilir hale getirildi.

---

### 3. GitHub / Versiyon Kontrolü
*Bu dönemde yapılan önemli commit, tag veya merge işlemlerini giriniz.*

| Tarih | Commit Mesajı / Tag | Branch / Bağlantı |
| :--- | :--- | :--- |
| 2026-11-21 | `fix: AttributeError anlik_cmd_roll giderildi, STATIK_TEST ve YER_TAKSI OSD paneli duzeltildi` | `yigit-otonom-kodlar` / [efce8ad](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/efce8ad) |
| 2026-11-21 | `feat: Pencere boyutu kucultuldu (800x450 boyutlandirilabilir), Kukla Hipodrom devriyesi eklendi (%100 karsilasma)` | `yigit-otonom-kodlar` / [f175986](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/f175986) |
| 2026-11-20 | `feat(otonom): Alpagut sabit kanat kapali dongu IBVS hedef takip ve yer taksi sistemi` | `yigit-otonom-kodlar` / [4d86f29](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/4d86f29) |
| 2026-10-14 | `IBVS kamera takibi, kukla.sdf ve kacis.py test kodları eklendi` | `yigit-otonom-kodlar` / [d28d2c4](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/d28d2c4) |
| 2026-10-13 | `Gazebo kamera test kodu eklendi ve yapay zeka egitim dosyalari gitignore'a alindi` | `yigit-otonom-kodlar` / [6ed9077](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/6ed9077) |
| 2026-10-12 | `NihaiAlpagut: Ilk otonom kalkis (TAKEOFF) test komutlari eklendi` | `yigit-otonom-kodlar` / [8657d40](https://github.com/Alpagut-2027/siha-merkez-yazilim/commit/8657d40) |

---

### 4. Projenin Son Durumu

**Genel tamamlanma yüzdesi (tahmini):** % 65

**Tamamlanan modüller / bileşenler:**
1. Gazebo Harmonic ve ArduPlane SITL aerodinamik simülasyon ortamı ve V-Tail parametre konfigürasyonu.
2. Monoküler kamera algılama hattı ve YOLOv8 derin öğrenme nesne tespit motoru.
3. Kapalı döngü Görüntü Tabanlı Görsel Seyrüsefer (IBVS) PID yönlendirme kontrolcüsü.
4. Otonom durum makinesi (Kalkış $\rightarrow$ Aktif Arama Devriyesi $\rightarrow$ Takip $\rightarrow$ Tahmini Takip).
5. Otonom Kukla Hedef İHA simülatörü ve pist üstü kapalı devre hipodrom uçuş rotası.
6. Canlı HUD/OSD kullanıcı izleme arayüzü ve yer taksi / statik test modları.

**Devam eden veya başlanmamış kısımlar:**
1. Hedefin kamera üzerindeki piksel boyutundan yararlanılarak mesafe (derinlik) ve göreceli hız tahmini algoritması (devam ediyor).
2. Simülasyon ortamına rüzgar/türbülans bozucu faktörlerinin eklenerek kontrolcü gürbüzlük (robustness) testlerinin yapılması (devam ediyor).
3. Takip yörünge hata analizleri ve performans metriklerinin (RMSE piksel hatası, kilitlenme süresi) istatistiksel raporlanması (başlanmadı).
4. Algoritmaların gerçek görev bilgisayarı donanımı (Jetson / Raspberry Pi) üzerine taşınması ve saha test hazırlığı (başlanmadı).

---

### 5. Gantt Planına Göre Sapma
*Planda değişiklik yoksa Gerçekleşen Bitiş ve Gecikme Nedeni sütunlarını boş bırakınız.*

| İş Paketi / Görev | Planlanan Bitiş | Gerçekleşen Bitiş | Gecikme Nedeni |
| :--- | :---: | :---: | :--- |
| **İP-1: Simülasyon ve Dinamik Model Entegrasyonu** | 15.10.2026 | 20.10.2026 | Gazebo Harmonic V-Tail mikser parametrelerinin SITL ile kalibrasyonu 5 gün ek test gerektirdi. |
| **İP-2: Yapay Zeka Model Entegrasyonu ve Nesne Tespiti** | 02.11.2026 | 06.11.2026 | Simülasyon gökyüzü ışıklandırma farkları nedeniyle veri seti ince ayarı (fine-tuning) yapıldı. |
| **İP-3: IBVS Kapalı Döngü Takip ve Durum Makinesi** | 18.11.2026 | 21.11.2026 | Düşük irtifa kalkış güvenliği ve kukla karşılaşma geometrisi (hipodrom devriyesi) ek geliştirmesi yapıldı. |
| **İP-4: Derinlik / Mesafe Tahmini ve Filtreleme (EKF)** | 05.12.2026 | — | *(Devam ediyor)* |
| **İP-5: Çevresel Bozucu (Rüzgar) Testleri ve Analiz** | 20.12.2026 | — | *(Planlandı, başlanmadı)* |
| **İP-6: Gömülü Sistem Optimizasyonu ve Saha Hazırlığı** | 10.01.2027 | — | *(Planlandı, başlanmadı)* |

**Plana göre gecikme var mı?**
- [x] **Hayır, plan dahilinde** *(İş paketlerindeki küçük teknik optimizasyon süreleri tampon zamanlar içerisinde eritilmiş olup genel proje teslim takvimi planlanan akışta devam etmektedir).*
- [ ] Evet, yukarıda açıklandı

---

### 6. Bir Sonraki Dönem Planı
*Bir sonraki raporlama döneminde (24.11.2026 – 15.12.2026) yapılması planlananlar:*

1. **Mesafe ve 3B Konum Tahmini:** Hedef sınırlayıcı kutusunun (bounding box) piksel geometrisinden yararlanarak hedefle avcı arasındaki göreceli 3B mesafe ve yaklaşma hızını hesaplayan modülün tamamlanması.
2. **Gelişmiş Filtreleme (EKF/Kalman):** Hedef manevralarını tahmin etmek ve sensör gürültüsünü süzmek için Kalman Filtresi tabanlı yörünge kestiricisinin entegrasyonu.
3. **Rüzgar ve Türbülans Dayanıklılık Testleri:** Gazebo ortamında farklı yön ve şiddette rüzgar profilleri altında PID kontrolcünün kilitlenme stabilitesinin test edilmesi ve kazanç parametrelerinin optimize edilmesi.
4. **Kantitatif Performans Değerlendirmesi:** Kilitlenme yüzdesi (lock-on ratio), ortalama piksel takip hatası (RMSE) ve hedef yakalama sürelerine ilişkin sayısal uçuş veri kayıtlarının alınması.
