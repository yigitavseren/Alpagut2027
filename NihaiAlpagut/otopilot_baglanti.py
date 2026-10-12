import time
# PyMAVLink kütüphanesini içeri alıyoruz, uçağın dili bu.
from pymavlink import mavutil 

print("Uçağa bağlanmaya çalışılıyor...")

# 1. Uçağın portuna bağlan (SITL genelde 14550 portundan yayın yapar)
# Eğer gerçek uçağa USB veya Telemetri ile bağlanacaksan burası 'COM3' veya '/dev/ttyUSB0' olur
master = mavutil.mavlink_connection('udp:127.0.0.1:14551')

# 2. Uçağın bize ilk "Ben buradayım ve hayattayım" mesajını (HEARTBEAT) atmasını bekle
master.wait_heartbeat()

print("Bağlantı Başarılı!")
print(f"Uçak Sistemi ID: {master.target_system}, Komponent ID: {master.target_component}")

# 3. Uçağın anlık durumunu (irtifa, yön) okumak için küçük bir döngü
for i in range(5):
    # Uçaktan gelen 'VFR_HUD' (hız, irtifa, pusula verisi) mesajını yakala
    msg = master.recv_match(type='VFR_HUD', blocking=True)
    
    # Gelen veriyi ekrana yazdır
    print(f"İrtifa: {msg.alt} metre | Hız: {msg.airspeed} m/s | Yön (Pusula): {msg.heading} derece")
    
    time.sleep(1) # 1 saniye bekle, tekrar oku