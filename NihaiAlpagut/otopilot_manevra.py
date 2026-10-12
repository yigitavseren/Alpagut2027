import time
from pymavlink import mavutil

# --- 1. YARDIMCI FONKSİYONLAR ---
def aktif_bekle(master, sure):
    """Mission Planner'ın haritasının donmasını engelleyen özel bekleme fonksiyonu"""
    baslangic = time.time()
    while time.time() - baslangic < sure:
        master.recv_match(blocking=False)
        time.sleep(0.02)

def hiz_vektoru_gonder(master, vx, vy, vz):
    """Uçağa havada yön (direksiyon) komutları basar."""
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 
        0b0000111111000111, # Hız komutlarını dikkate al maskesi
        0, 0, 0, 
        vx, vy, vz, 
        0, 0, 0, 
        0, 0
    )

# --- 2. BAĞLANTI ---
print("Yapay Zeka uçağa bağlanıyor...")
# Mission Planner'ı rahatsız etmemek için 14550 portunu kullanıyoruz
master = mavutil.mavlink_connection('udp:127.0.0.1:14550', source_system=254)
master.wait_heartbeat()
print("Bağlantı Kuruldu!")

# --- 3. KALKIŞ (TAKEOFF) ---
print("Mod TAKEOFF yapılıyor ve motorlar ARM ediliyor...")
master.mav.set_mode_send(
    master.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    master.mode_mapping()['TAKEOFF']
)
aktif_bekle(master, 1)

master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0
)

print("Kalkış (40m) emri verildi. 15 saniye tırmanması bekleniyor...")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 40
)
aktif_bekle(master, 15)

# --- 4. MANEVRA (KAS KONTROLÜ) ---
print("Uçak havada! Direksiyon GUIDED moduna alınıyor...")
master.mav.set_mode_send(
    master.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    master.mode_mapping()['GUIDED']
)
aktif_bekle(master, 2)

print("Görev 1: Kuzeye (İleri) Uçuş")
for _ in range(10):
    hiz_vektoru_gonder(master, vx=15, vy=0, vz=0) 
    aktif_bekle(master, 1)

print("Görev 2: Doğuya (Sağa) Sert Dönüş")
for _ in range(10):
    hiz_vektoru_gonder(master, vx=0, vy=15, vz=0) 
    aktif_bekle(master, 1)

print("Görev 3: Güneye Dönüş ve Dalış")
for _ in range(10):
    hiz_vektoru_gonder(master, vx=-15, vy=0, vz=2) 
    aktif_bekle(master, 1)

print("Görevler tamamlandı, uçak serbest bırakıldı.")