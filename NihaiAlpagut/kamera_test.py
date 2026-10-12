import cv2
import numpy as np
import sys

# 1. Gazebo'nun Beynine Bağlanma (Sürüm Taraması)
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
        print("HATA: Python Gazebo'nun sinir sistemini (gz-transport) bulamadı!")
        print("ÇÖZÜM: Sanal ortamdan (venv) çıkıp kodu şöyle çalıştır: /usr/bin/python3 kamera_zeka.py")
        sys.exit(1)

# 2. Görme Korteksi (Veriyi İşleme)
def goruntu_alindi(msg):
    # Gazebo'dan gelen ham veri piksellerini (byte) Numpy matrisine çevir
    im = np.frombuffer(msg.data, dtype=np.uint8)
    
    # Kameranın çözünürlüğüne (1920x1080) göre matrisi katla (3 = RGB renk kanalı)
    try:
        frame = im.reshape((msg.height, msg.width, 3))
    except ValueError:
        print(f"Bilinmeyen görüntü formatı! Gelen veri boyutu: {len(im)}")
        return

    # Gazebo renkleri RGB, OpenCV ise BGR kullanır. Tersine çevirmezsek kırmızı uçak mavi görünür.
    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    
    # Görüntüyü boyutu çok büyükse ekrana sığması için küçült
    frame_kucuk = cv2.resize(frame, (960, 540))
    cv2.imshow("Avci Refleks Merkezi - OpenCV", frame_kucuk)
    cv2.waitKey(1)

# 3. Optik Siniri Bağlama
node = Node()
# /camera damarına bağlan ve her kan aktığında 'goruntu_alindi' fonksiyonunu tetikle
basarili = node.subscribe(Image, "/camera", goruntu_alindi)

if basarili:
    print("Optik sinir başarıyla bağlandı! Gazebo'dan görüntü bekleniyor...")
    print("Durdurmak için CTRL+C yapın.")
else:
    print("Damara bağlanılamadı! Topic adını kontrol edin.")

# Python'u açık tut ki görüntü akmaya devam etsin
try:
    import time
    while True:
        time.sleep(0.1)
except KeyboardInterrupt:
    print("Gözler kapanıyor...")
    cv2.destroyAllWindows()