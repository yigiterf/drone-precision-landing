"""
Hassas iniş otomasyon test betiği.

Drone'u belirlenen irtifaya kaldırır, hedef pedden belirli bir mesafe uzağa taşır,
kamerayı tam aşağı yönlendirir ve LAND modunda hassas iniş başarısını test eder.
"""

from dronekit import connect, VehicleMode
from pymavlink import mavutil
import subprocess
import math
import time
import csv

CONNECTION = "udp:127.0.0.1:14550"
IRTIFA = 10  # 10m yükseklik -> ~6.8m kamera görüş yarıçapı sağlar


def gz_konum(model="iris_demo"):
	try:
		cikti = subprocess.check_output(["gz", "model", "-m", model, "-p"], text=True)
		x, y, z, *_ = map(float, cikti.split())
		return x, y
	except Exception:
		return 0.0, 0.0


def gimbal_asagi_bak(iha):
	"""
	Kamerayı fiziki olarak tam aşağı (-90 derece pitch) kilitler.
	"""
	mesaj = iha.message_factory.command_long_encode(
		0, 0,
		mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
		0,
		-90, 0, 0, 0, 0, 0,  # param1: Pitch = -90 (Dikey aşağı), param2-6 kullanılmıyor
		mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING  # param7: mod
	)
	iha.send_mavlink(mesaj)


def hedefe_git(iha, hedef_gz_kuzey, hedef_gz_dogu):
	simdiki_ned = iha.location.local_frame
	simdiki_gz_x, simdiki_gz_y = gz_konum()
	fark_x = simdiki_gz_x - simdiki_ned.north
	fark_y = simdiki_gz_y - simdiki_ned.east

	hedef_ned_kuzey = hedef_gz_kuzey - fark_x
	hedef_ned_dogu = hedef_gz_dogu - fark_y

	mesaj = iha.message_factory.set_position_target_local_ned_encode(
		0, 0, 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
		hedef_ned_kuzey, hedef_ned_dogu, -IRTIFA, 0, 0, 0, 0, 0, 0, 0, 0)
	iha.send_mavlink(mesaj)


def senaryo_calistir(iha, kuzey_m, dogu_m):
	iha.mode = VehicleMode("GUIDED")
	iha.armed = True
	while not iha.armed:
		time.sleep(0.5)

	print(f"Kalkış yapılıyor ({IRTIFA}m)...")
	iha.simple_takeoff(IRTIFA)
	while iha.location.global_relative_frame.alt < IRTIFA * 0.90:
		time.sleep(1)

	# Kamerayı tam aşağı yönlendir
	gimbal_asagi_bak(iha)
	time.sleep(1)

	print(f"Drone {kuzey_m}m Kuzey, {dogu_m}m Doğu konumuna kaydırılıyor...")
	hedefe_git(iha, kuzey_m, dogu_m)
	bekleme = max(6, math.hypot(kuzey_m, dogu_m) * 2.0)
	time.sleep(bekleme)

	print("LAND moduna geçiliyor - Hassas iniş bekleniyor...")
	iha.mode = VehicleMode("LAND")
	baslangic = time.time()
	while iha.armed and time.time() - baslangic < 60:
		time.sleep(1)

	if iha.armed:
		print("  Zaman aşımı: Drone 60 saniye içinde inmedi!")
		return None

	x, y = gz_konum()
	sapma = math.hypot(x, y)
	return sapma


# FOV geometrisine uygun test senaryoları (10m irtifada görüş yarıçapı ~6.8m'dir)
SENARYOLAR = [
	("Test 1.5m Kayma", 1.5, 0.0),
	("Test 3.0m Kayma", 3.0, 0.0),
	("Test 4.5m Kayma", 4.5, 0.0)
]


def main():
	iha = connect(CONNECTION, wait_ready=True)
	sonuclar = []

	for isim, k, d in SENARYOLAR:
		print(f"\n==========================================")
		print(f"  {isim} (kuzey={k}m, dogu={d}m)")
		print(f"==========================================")
		sapma = senaryo_calistir(iha, k, d)
		if sapma is None:
			print("  SONUÇ: İniş Başarısız / Zaman Aşımı")
		else:
			print(f"  SONUÇ: {sapma:.2f} metre iniş sapması")
		sonuclar.append((isim, k, d, sapma))
		time.sleep(3)

	print("\n================ TEST ÖZETİ ================")
	for isim, k, d, sapma in sonuclar:
		deger = f"{sapma:.2f} m sapma" if sapma is not None else "BAŞARISIZ"
		print(f"{isim:20s} -> {deger}")

	with open("test_sonuclari.csv", "w", newline="") as f:
		w = csv.writer(f)
		w.writerow(["senaryo", "kuzey_m", "dogu_m", "sapma_m"])
		w.writerows(sonuclar)
	print("\ntest_sonuclari.csv güncellendi.")

	iha.close()


if __name__ == "__main__":
	main()
