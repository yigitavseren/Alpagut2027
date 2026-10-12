import time
from pymavlink import mavutil

print("Avcı uçağına (I0) bağlanılıyor...")
master = mavutil.mavlink_connection('udp:127.0.0.1:14551')
master.wait_heartbeat()
print("Bağlantı kuruldu!")

# ---------------------------------------------------------
# 1. ADIM: Uçuş Modunu 'GUIDED' Yapmak
# Sabit kanatlı bir İHA'ya yapay zeka ile komut verebilmek için 
# uçağın kesinlikle GUIDED modunda olması gerekir.
# ---------------------------------------------------------
print("Mod TAKEOFF yapılıyor...")
# ArduPlane için GUIDED modunun numarasını alıyoruz (genelde 15'tir)
mode_id = master.mode_mapping()['TAKEOFF']

# Uçağa "Mod değiştir" komutunu yolluyoruz
master.mav.set_mode_send(
    master.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    mode_id
)
time.sleep(2) # Otopilotun modu değiştirmesi için biraz zaman verelim

# ---------------------------------------------------------
# 2. ADIM: Uçağı ARM Etmek (Motorları Çalıştırmak)
# Pervaneyi döndürmeden uçamayız. 
# ---------------------------------------------------------
print("Uçak ARM ediliyor (Pervane tehlikesi!)...")
master.mav.command_long_send(
    master.target_system, 
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 
    0, # Onay
    1, # 1=ARM, 0=DISARM
    0, 0, 0, 0, 0, 0 # Diğer parametreler boş
)
# Arm olma işleminin tamamlanmasını bekleyelim
time.sleep(2)

# ---------------------------------------------------------
# 3. ADIM: KALKIŞ (TAKEOFF)
# Uçağa "Kalk ve 40 metre irtifaya tırman" diyoruz.
# ---------------------------------------------------------
print("Kalkış (Takeoff) emri verildi!")
hedef_irtifa = 40 # Metre cinsinden

master.mav.command_long_send(
    master.target_system, 
    master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 
    0, # Onay
    0, 0, 0, 0, 0, 0, # Kalkış eğimi, yön vb. (0 bırakırsak default kullanır)
    hedef_irtifa # 7. Parametre her zaman hedeflenen irtifadır
)

print("Operasyon tamam. Gazebo'yu ve Mission Planner'ı izleyin!")