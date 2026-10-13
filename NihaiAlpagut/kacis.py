import cv2
import sys
import numpy as np

try:
    from gz.transport13 import Node
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.vector3d_pb2 import Vector3d
except ImportError:
    from gz.transport12 import Node
    from gz.msgs9.twist_pb2 import Twist
    from gz.msgs9.vector3d_pb2 import Vector3d

# Gazebo ile bağlantı kur ve kuklanın hız damarına gir
node = Node()
yayin = node.advertise("/model/kukla/cmd_vel", Twist)

# Kontrol için minik bir siyah ekran oluştur
kontrol_ekrani = np.zeros((200, 400, 3), dtype=np.uint8)
cv2.putText(kontrol_ekrani, "WASD ile Kac! Cikmak icin ESC", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

print("Kukla kontrol paneli aktif! Siyah ekrana tıkla ve WASD ile uçur.")

hiz = 3.0 # Metre/saniye

while True:
    cv2.imshow("Kacis Konsolu", kontrol_ekrani)
    tus = cv2.waitKey(50) & 0xFF
    
    msg = Twist()
    msg.linear.x = 0.0
    msg.linear.y = 0.0
    msg.linear.z = 0.0

    if tus == 27: # ESC tuşu
        break
    elif tus == ord('w'):
        msg.linear.x = hiz # İleri
    elif tus == ord('s'):
        msg.linear.x = -hiz # Geri
    elif tus == ord('a'):
        msg.linear.y = hiz # Sola
    elif tus == ord('d'):
        msg.linear.y = -hiz # Sağa
    elif tus == ord('q'):
        msg.linear.z = hiz # Yukarı
    elif tus == ord('e'):
        msg.linear.z = -hiz # Aşağı

    # Sadece tuşa basıldığında komut yolla, bırakınca dursun
    if tus != 255: 
        yayin.publish(msg)

cv2.destroyAllWindows()