import cv2
import numpy as np
import sys
from ultralytics import YOLO  # Yapay zeka beynini içe aktarıyoruz

# --- 1. YAPAY ZEKA BEYNİNİ YÜKLE ---
print("Yapay zeka beyni (best.pt) uyanıyor...")
# best.pt dosyasının bu Python koduyla aynı klasörde olduğundan emin ol
model = YOLO("best.pt") 
print("Beyin devrede. Avlanmaya hazır.")

# --- 2. GAZEBO SİNİR SİSTEMİ TARAMASI ---
try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    print("Gazebo Harmonic sinir sistemi tespit edildi.")
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.image_pb2 import Image
        print("Gazebo Garden sinir sistemi tespit edildi.")
    except ImportError:
        print("HATA: Python Gazebo'nun sinir sistemini bulamadı!")
        print("ÇÖZÜM: Sanal ortamdan (venv) çıkıp kodu şöyle çalıştır: /usr/bin/python3 kamera_test.py")
        sys.exit(1)

# --- 3. GÖRME KORTEKSİ VE REFLEKS (IBVS) MERKEZİ ---
def goruntu_alindi(msg):
    im = np.frombuffer(msg.data, dtype=np.uint8)
    
    try:
        frame = im.reshape((msg.height, msg.width, 3))
    except ValueError:
        return

    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    
    # Ekranın tam merkezini hesapla (Nişangahımız)
    h, w, _ = frame.shape
    ekran_merkez_x, ekran_merkez_y = w // 2, h // 2
    
    # Ekranın ortasına sabit yeşil bir nişangah çiz
    cv2.circle(frame, (ekran_merkez_x, ekran_merkez_y), 5, (0, 255, 0), -1)

    # Görüntüyü beynin içine gönder (Sadece %60 üzeri eminse hedef kabul et)
    # verbose=False komutu terminalin her karede yazıyla dolup taşmasını engeller
    results = model(frame, conf=0.6, verbose=False)
    
    hedef_bulundu = False

    for r in results:
        boxes = r.boxes
        for box in boxes:
            hedef_bulundu = True
            
            # Hedefin etrafındaki kutunun koordinatları
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            
            # Hedef uçağın tam orta noktası (Pikseli)
            hedef_x = (x1 + x2) // 2
            hedef_y = (y1 + y2) // 2
            
            # Hedefi kırmızı kutuya al ve merkezini işaretle
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)
            cv2.circle(frame, (hedef_x, hedef_y), 5, (0, 0, 255), -1)
            
            # IBVS HESAPLAŞMA ANI: Piksel Sapması
            hata_x = hedef_x - ekran_merkez_x  
            hata_y = hedef_y - ekran_merkez_y  
            
            # Merkezden hedefe kilitlenme çizgisi çek (görsellik için)
            cv2.line(frame, (ekran_merkez_x, ekran_merkez_y), (hedef_x, hedef_y), (255, 0, 0), 2)
            
            # YAPAY ZEKA REFLEKSİ (P-Kontrolcü) - Şimdilik sadece hesaplıyoruz
            K = 0.02 # Reaksiyon sertliği çarpanı
            vy = hata_x * K  # Sağa/Sola dönüş
            vz = hata_y * K  # Aşağı/Yukarı dalış
            vx = 5.0         # Sabit ileri uçuş hızı
            
            print(f"KİLİTLENDİ! Sapma (X:{hata_x:4d}, Y:{hata_y:4d}) -> Otopilot Emri: vx={vx}, vy={vy:.2f}, vz={vz:.2f}")
            
            break # Ekranda birden fazla uçak varsa sadece ilkine kilitlen
            
    if not hedef_bulundu:
        print("Hedef aranıyor...")

    # Görüntüyü ekrana sığması için küçült ve göster
    frame_kucuk = cv2.resize(frame, (960, 540))
    cv2.imshow("Avci Refleks Merkezi - OpenCV", frame_kucuk)
    cv2.waitKey(1)

# --- 4. OPTİK SİNİRİ BAĞLAMA ---
node = Node()
basarili = node.subscribe(Image, "/camera", goruntu_alindi)

if basarili:
    print("Optik sinir başarıyla bağlandı! Gazebo'dan görüntü bekleniyor...")
    print("Durdurmak için CTRL+C yapın.")
else:
    print("Damara bağlanılamadı! Topic adını kontrol edin.")

try:
    import time
    while True:
        time.sleep(0.1)
except KeyboardInterrupt:
    print("Gözler kapanıyor...")
    cv2.destroyAllWindows()