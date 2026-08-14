from dronekit import connect, VehicleMode, LocationGlobalRelative, Command
import time
from pymavlink import mavutil

# 1. Simülasyona Bağlan
print("Sanal drone'a bağlanılıyor...")
iha = connect("127.0.0.1:14550", wait_ready=True)

def takeoff(hedef_irtifa):
    # Drone'un sensör ve GPS hazırlığını bekle
    while not iha.is_armable:
        print("Sensörler ve GPS bekleniyor (is_armable=False)...")
        time.sleep(1)
        
    print("İHA kalkışa hazır (is_armable=True).")
    
    # GUIDED moduna al ve motorları ARM et
    iha.mode = VehicleMode("GUIDED")
    iha.armed = True
    
    while not iha.armed:
        print("Motorlar kilit açıyor (ARM ediliyor)...")
        time.sleep(0.5)
        
    print("Motorlar çalıştı (ARMED)! Kalkış başlatılıyor...")
    iha.simple_takeoff(hedef_irtifa)
    
    # İstenen irtifaya ulaşana kadar anlık takip et
    while True:
        anlik_irtifa = iha.location.global_relative_frame.alt
        print(f"İHA yükseliyor -> Anlık İrtifa: {anlik_irtifa:.1f} m / Hedef: {hedef_irtifa} m")
        
        # Hedef irtifanın %95'ine ulaştığında kalkış tamamlandı say
        if anlik_irtifa >= hedef_irtifa * 0.95:
            print("Hedef irtifaya ulaşıldı!")
            break
        time.sleep(1)

def gorev_ekle():
    global komut
    komut = iha.commands
    komut.clear()
    time.sleep(1)
    
    # 0. Komut: Kalkış (10 Metre)
    komut.add(Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 0, 10))
    
    # 1. Komut: 1. Waypoint (20 Metre İrtifa)
    komut.add(Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, 0, 0, -35.36265286, 149.16514170, 20))
    
    # 2. Komut: 2. Waypoint (30 Metre İrtifa)
    komut.add(Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, 0, 0, -35.36318559, 149.16607666, 30))
    
    # 3. Komut: RTL (Kalkış noktasına dön ve in)
    komut.add(Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0, 0))
    
    # 4. Komut: Doğrulama için yedek komut
    komut.add(Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0, 0))
    
    # Komutları Pixhawk/SITL hafızasına yükle
    komut.upload()
    print("Otonom rota başarıyla yüklendi!")

# --- ANA PROGRAM AKIŞI ---
takeoff(10)
gorev_ekle()

# Görevi 0. komuttan başlat
komut.next = 0

# Otonom uçuş moduna geçir
iha.mode = VehicleMode("AUTO")
print("Uçuş modu AUTO yapıldı. Görev icra ediliyor...")

# Görev Takip Döngüsü
while True:
    next_waypoint = komut.next
    print(f"Drone hareket halinde -> İcra edilen komut no: {next_waypoint}")
    time.sleep(1)
    
    # 4. komuta ulaşıldığında (yani RTL tamamlanıp yere indiğinde) döngü biter
    if next_waypoint == 4:
        print("Tüm görev adımları tamamlandı ve iniş yapıldı!")
        break

print("Program başarıyla sonlandırıldı.")
