"""
Hassas iniş için otomatik test koşucusu.

Sorun: her arm'da ArduPilot'ın home'u sıfırlaması yüzünden, art arda birden
fazla senaryoyu "home'a göre N metre" diye komutlarsak ofsetler birikip kayar
(bunu canlı yaşadık). Çözüm: her senaryoda EKF-göreli NED konumu ile Gazebo'nun
gerçek (ground-truth) konumunu AYNI ANDA okuyup aradaki farkı buluyoruz, hedefi
buna göre hesaplıyoruz -- home nerede sıfırlanmış olursa olsun doğru çalışır.

Sonuç, GPS'e hiç güvenmeden `gz model -p` ile ölçülüyor.
"""

from dronekit import connect, VehicleMode
from pymavlink import mavutil
import subprocess
import math
import time
import csv

CONNECTION = "udp:127.0.0.1:14550"
IRTIFA = 8


def gz_konum(model="iris_demo"):
	cikti = subprocess.check_output(["gz", "model", "-m", model, "-p"], text=True)
	x, y, z, *_ = map(float, cikti.split())
	return x, y


def hedefe_git(iha, hedef_gz_kuzey, hedef_gz_dogu):
	# Şu an EKF'nin nerede sandığı (local_frame) ile Gazebo'nun gerçek konumu
	# arasındaki farkı bul, hedefi buna göre EKF-göreli koordinata çevir.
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

	iha.simple_takeoff(IRTIFA)
	while iha.location.global_relative_frame.alt < IRTIFA * 0.95:
		time.sleep(1)

	hedefe_git(iha, kuzey_m, dogu_m)
	bekleme = max(8, math.hypot(kuzey_m, dogu_m) * 2.5)
	time.sleep(bekleme)

	iha.mode = VehicleMode("LAND")
	baslangic = time.time()
	while iha.armed and time.time() - baslangic < 60:
		time.sleep(1)

	if iha.armed:
		return None  # inmedi / takıldı -- ayrı bir sorun, sapma ölçmenin anlamı yok

	x, y = gz_konum()
	return math.hypot(x, y)


SENARYOLAR = [
	("asiri 5.0m", 5.0, 0.0),
	("asiri 8.0m", 8.0, 0.0),
]


def main():
	iha = connect(CONNECTION, wait_ready=True)
	sonuclar = []

	for isim, k, d in SENARYOLAR:
		print(f"\n--- {isim} (kuzey={k}m, dogu={d}m) ---")
		sapma = senaryo_calistir(iha, k, d)
		if sapma is None:
			print("  SONUC: inmedi / 60sn timeout")
		else:
			print(f"  SONUC: {sapma:.2f} m sapma")
		sonuclar.append((isim, k, d, sapma))
		time.sleep(2)

	print("\n=== OZET ===")
	for isim, k, d, sapma in sonuclar:
		deger = f"{sapma:.2f} m" if sapma is not None else "BASARISIZ"
		print(f"{isim:20s} -> {deger}")

	with open("test_sonuclari.csv", "w", newline="") as f:
		w = csv.writer(f)
		w.writerow(["senaryo", "kuzey_m", "dogu_m", "sapma_m"])
		w.writerows(sonuclar)
	print("\ntest_sonuclari.csv yazildi")

	iha.close()


if __name__ == "__main__":
	main()
