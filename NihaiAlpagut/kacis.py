import cv2
import sys
import time
import numpy as np

try:
    from gz.transport13 import Node
    from gz.msgs10.twist_pb2 import Twist
except ImportError:
    try:
        from gz.transport12 import Node
        from gz.msgs9.twist_pb2 import Twist
    except ImportError:
        print("[HATA] Gazebo Transport kutuphanesi bulunamadi!")
        sys.exit(1)

# Gazebo ile baglanti kur
node = Node()
yayin = node.advertise("/model/kukla/cmd_vel", Twist)
time.sleep(0.5)

# Hiz ve yon durum degiskenleri (Surekli Seyir / Cruise Mantigi)
# Sabit kanatli kukla dur-kalk yapmaz, surekli ucar.
hiz_ileri = 0.0     # linear.x (Ileri / Geri)
hiz_yanal = 0.0     # linear.y (Sola / Saga)
hiz_dikey = 0.0     # linear.z (Yukari / Asagi)

nominal_hiz = 5.0   # m/s
durum_metni = "BEKLEMEDE (DURUYOR)"

def ekran_ciz(ileri, yanal, dikey, nominal, durum):
    ekran = np.zeros((300, 480, 3), dtype=np.uint8)
    cv2.putText(ekran, "ALPACUT KUKLA UCAK KONSOLU", (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    cv2.putText(ekran, f"Hiz Kademesi: {nominal:.1f} m/s  (+/- ayarla)", (20, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    renk = (0, 255, 0) if abs(ileri) > 0.1 or abs(yanal) > 0.1 or abs(dikey) > 0.1 else (100, 100, 255)
    cv2.putText(ekran, f"Durum: {durum}", (20, 95),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, renk, 2)

    # Hiz gostergeleri
    cv2.putText(ekran, f"Vx (Ileri): {ileri:+.1f} m/s", (20, 125),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
    cv2.putText(ekran, f"Vy (Yanal): {yanal:+.1f} m/s", (180, 125),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
    cv2.putText(ekran, f"Vz (Dikey): {dikey:+.1f} m/s", (340, 125),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)

    cv2.line(ekran, (20, 140), (460, 140), (70, 70, 70), 1)
    cv2.putText(ekran, "W: Ileri Ucusu Baslat / Hizlandir", (20, 165),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 180, 180), 1)
    cv2.putText(ekran, "S: Geri / Yavaslat", (20, 190),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 180, 180), 1)
    cv2.putText(ekran, "A / D: Sola / Saga Donus", (20, 215),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 180, 180), 1)
    cv2.putText(ekran, "Q / E: Tirmanis / Dalis", (20, 240),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 180, 180), 1)
    cv2.putText(ekran, "SPACE: FRENLE (Sifirla) | ESC: Cikis", (20, 275),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
    return ekran

print("=" * 60)
print("  KUKLA KONTROL PANELI DEVREDE (SUREKLI SEYIR MODU)")
print("  W tusuna bir kez basarak ucusu baslatin, ucak surekli ucar.")
print("  A/D ile sola-saga kivrilin, Q/E ile irtifa degistirin.")
print("  Durdurmak icin SPACE (Bosluk) tusuna basin.")
print("=" * 60)

son_yayin_zamani = time.time()

while True:
    ekran = ekran_ciz(hiz_ileri, hiz_yanal, hiz_dikey, nominal_hiz, durum_metni)
    cv2.imshow("Kukla Kacis Konsolu", ekran)
    tus = cv2.waitKey(20) & 0xFF

    if tus == 27:  # ESC
        hiz_ileri, hiz_yanal, hiz_dikey = 0.0, 0.0, 0.0
        msg = Twist()
        yayin.publish(msg)
        break
    elif tus in (ord('+'), ord('=')):
        nominal_hiz = min(nominal_hiz + 1.0, 30.0)
        print(f"[BILGI] Nominal hiz kademesi: {nominal_hiz:.1f} m/s")
    elif tus in (ord('-'), ord('_')):
        nominal_hiz = max(nominal_hiz - 1.0, 1.0)
        print(f"[BILGI] Nominal hiz kademesi: {nominal_hiz:.1f} m/s")
    elif tus == 32:  # SPACE - Acil durdur
        hiz_ileri = 0.0
        hiz_yanal = 0.0
        hiz_dikey = 0.0
        durum_metni = "FRENLENDI (DURUYOR)"
        print("[KUKLA] Fren yapildi, hiz sifirlandi.")
    elif tus == ord('w'):
        hiz_ileri = nominal_hiz
        durum_metni = f"ILERI UCUS ({hiz_ileri:.1f} m/s)"
        print(f"[KUKLA] Ileri ucus: {hiz_ileri:.1f} m/s")
    elif tus == ord('s'):
        hiz_ileri = -nominal_hiz if hiz_ileri <= 0 else 0.0
        durum_metni = f"GERI ({hiz_ileri:.1f} m/s)" if hiz_ileri < 0 else "DURDURULDU"
        print(f"[KUKLA] {durum_metni}")
    elif tus == ord('a'):
        hiz_yanal = nominal_hiz
        durum_metni = f"SOLA MANEVRA ({hiz_yanal:.1f} m/s)"
        print(f"[KUKLA] Sola: {hiz_yanal:.1f} m/s")
    elif tus == ord('d'):
        hiz_yanal = -nominal_hiz
        durum_metni = f"SAGA MANEVRA ({abs(hiz_yanal):.1f} m/s)"
        print(f"[KUKLA] Saga: {hiz_yanal:.1f} m/s")
    elif tus == ord('q'):
        hiz_dikey = nominal_hiz
        durum_metni = f"TIRMANIS (+{hiz_dikey:.1f} m/s)"
        print(f"[KUKLA] Tirmanis: {hiz_dikey:.1f} m/s")
    elif tus == ord('e'):
        hiz_dikey = -nominal_hiz
        durum_metni = f"DALIS ({hiz_dikey:.1f} m/s)"
        print(f"[KUKLA] Dalis: {hiz_dikey:.1f} m/s")
    elif tus == ord('x'):
        # Yanal ve dikeyi sifirla, duz ucus
        hiz_yanal = 0.0
        hiz_dikey = 0.0
        durum_metni = f"DUZ SEYIR ({hiz_ileri:.1f} m/s)"

    # Gazebo'ya her 50ms'de bir (20 Hz) aktif hizi kesintisiz bas
    simdiki = time.time()
    if simdiki - son_yayin_zamani >= 0.05:
        msg = Twist()
        msg.linear.x = float(hiz_ileri)
        msg.linear.y = float(hiz_yanal)
        msg.linear.z = float(hiz_dikey)
        yayin.publish(msg)
        son_yayin_zamani = simdiki

# Cikis temizligi
dur_msg = Twist()
yayin.publish(dur_msg)
cv2.destroyAllWindows()
