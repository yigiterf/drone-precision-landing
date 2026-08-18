"""
TEST #3 -- Hedef Kaybı / Kurtarma Davranışı.

Önceki iki test (test_zorlu_arucosuz.py / test_zorlu_arucolu.py) "kamera markeri
görüyorsa ne olur"u kanıtladı. Bu test farklı bir soruyu cevaplıyor: "kamera
inişin ORTASINDA markeri kaybederse ne olur -- panikleyip yanlış yere mi gider,
yoksa güvenli mi davranır?"

ArduPilot'un AC_PrecLand kaynağına göre (ArduCopter/mode.cpp, AC_PrecLand.cpp):
  - Hedef görünmüyorsa (`target_acquired()==False`) sistem son bilinen ya da
    eski bir GPS noktasına dönmez; anlık yatay hızı sıfırlayıp OLDUĞU KONUMDA
    sabit kalır (loiter gibi).
  - PLND_TIMEOUT (varsayılan 4sn) boyunca böyle bekleyerek alçalmaya devam eder.
  - Bu test kasıtlı olarak kamerayı ~6 saniyeliğine (PLND_TIMEOUT'tan uzun)
    markerden uzağa çevirip şunu doğrudan gözlemliyor:
      1) O pencerede drone gerçekten yatayda sabit mi kalıyor (savrulmuyor mu)?
      2) Kamera geri döndüğünde düzeltmeye kaldığı yerden mi devam ediyor?
  - MAVLink/DroneKit loglarında bu sırada otomatik olarak ArduPilot'un kendi
    "PrecLand: Target Lost" mesajını göreceksin -- bu beklenen ve normaldir.

Rüzgar/gust kasıtlı olarak YOK -- bu test tek bir değişkeni (görüş kaybı) izole
ediyor. Gazebo'yu (gzclient) açık tut, drone'un kayıp penceresinde sabit
durduğunu gözle de izleyebilirsin.
"""

from dronekit import connect, VehicleMode
from pymavlink import mavutil
import subprocess
import math
import time

CONNECTION = "udp:127.0.0.1:14550"
IRTIFA = 10
OFSET_KUZEY_M = 2.0
KAYIP_BASLANGIC_SN = 4     # LAND başladıktan bu kadar sonra kamerayı uzaklaştır
KAYIP_SURESI_SN = 6        # PLND_TIMEOUT'tan (4sn) kasıtlı olarak uzun


def gz_konum(model="iris_demo"):
	cikti = subprocess.check_output(["gz", "model", "-m", model, "-p"], text=True)
	x, y, z, *_ = map(float, cikti.split())
	return x, y


def basa_donder():
	"""Drone yerdeyse marker'in (0,0) konumuna teleport eder."""
	subprocess.run(["gz", "model", "-m", "iris_demo", "-x", "0", "-y", "0", "-z", "0.1",
	                 "-R", "0", "-P", "0", "-Y", "0"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
	time.sleep(2)


def gimbal_asagi_bak(iha):
	"""Kamerayı fiziki olarak tam aşağı (-90 derece pitch) kilitler."""
	mesaj = iha.message_factory.command_long_encode(
		0, 0,
		mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
		0,
		-90, 0, 0, 0, 0, 0,
		mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
	)
	iha.send_mavlink(mesaj)


def gimbal_uzaklastir(iha):
	"""Kamerayı markerden uzağa (yatay, 0 derece pitch) çevirir -- kasıtlı görüş kaybı."""
	mesaj = iha.message_factory.command_long_encode(
		0, 0,
		mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
		0,
		0, 0, 0, 0, 0, 0,
		mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
	)
	iha.send_mavlink(mesaj)


def main():
	basa_donder()
	iha = connect(CONNECTION, wait_ready=True)

	@iha.on_attribute('mode')
	def mod_degisti(self, attr_name, mode):
		print(f"  >>> MOD DEĞİŞTİ: {mode.name}")

	print("=== TEST: HEDEF KAYBI / KURTARMA DAVRANIŞI ===")
	print("(kamera_dinleyici.py'nin ayrı bir terminalde çalıştığından emin ol!)")
	iha.parameters['PLND_ENABLED'] = 1
	iha.parameters['PLND_TYPE'] = 1
	time.sleep(2)

	iha.mode = VehicleMode("GUIDED")

	print("Arm ediliyor (EKF/GPS hazırlığı bekleniyor)...")
	deneme = 0
	while not iha.armed and deneme < 15:
		iha.armed = True
		time.sleep(2)
		deneme += 1

	if not iha.armed:
		print("HATA: Drone arm edilemedi (PreArm kontrolü geçilemedi).")
		print(f"  GPS fix: {iha.gps_0.fix_type}, sat: {iha.gps_0.satellites_visible}, EKF OK: {iha.ekf_ok}")
		iha.close()
		return

	print(f"Kalkış yapılıyor ({IRTIFA}m)...")
	iha.simple_takeoff(IRTIFA)
	while iha.location.global_relative_frame.alt < IRTIFA * 0.95:
		time.sleep(1)

	gimbal_asagi_bak(iha)
	time.sleep(1)

	print(f"{OFSET_KUZEY_M}m kuzeye kaydırılıyor (kasıtlı GPS hatası)...")
	mesaj = iha.message_factory.set_position_target_local_ned_encode(
		0, 0, 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
		OFSET_KUZEY_M, 0, -IRTIFA, 0, 0, 0, 0, 0, 0, 0, 0)
	iha.send_mavlink(mesaj)
	time.sleep(8)

	print("LAND moduna geçiliyor...")
	iha.mode = VehicleMode("LAND")

	baslangic = time.time()
	kayip_basladi = False
	kayip_bitti = False
	kayip_baslangic_t = None
	kayip_baslangic_konum = None
	while iha.armed and time.time() - baslangic < 60:
		t = time.time() - baslangic
		x, y = gz_konum()
		irtifa = iha.location.global_relative_frame.alt

		if not kayip_basladi and t > KAYIP_BASLANGIC_SN:
			print(f"  t={t:.0f}s >>> KAMERA KASITLI OLARAK UZAKLAŞTIRILIYOR (marker görüşten çıkıyor)")
			gimbal_uzaklastir(iha)
			kayip_basladi = True
			kayip_baslangic_t = t
			kayip_baslangic_konum = (x, y)

		if kayip_basladi and not kayip_bitti and t - kayip_baslangic_t > KAYIP_SURESI_SN:
			print(f"  t={t:.0f}s >>> KAMERA GERİ ÇEVRİLİYOR (marker tekrar görüş alanında)")
			gimbal_asagi_bak(iha)
			kayip_bitti = True

		etiket = ""
		if kayip_basladi and not kayip_bitti:
			etiket = "  [GÖRÜŞ KAYBI PENCERESİ]"
		print(f"  t={t:.0f}s irtifa={irtifa:.2f} gz_x={x:.2f} gz_y={y:.2f}{etiket}")
		time.sleep(1)

	if iha.armed:
		print("SONUÇ: 60 saniyede inemedi (zaman aşımı)")
	else:
		x, y = gz_konum()
		sapma = math.hypot(x, y)
		print(f"\nSONUÇ: marker'a nihai sapma = {sapma:.2f} m")
		if kayip_baslangic_konum:
			kx, ky = kayip_baslangic_konum
			kayma = math.hypot(x - kx, y - ky)
			print(f"Görüş kaybı başladığındaki konum: ({kx:.2f}, {ky:.2f})")
			print(f"(Not: bu iki nokta arası fark, hem kayıp penceresindeki hem de kurtarma\n"
			      f" sonrası düzeltmenin toplamını içerir -- salt 'sabit kaldı mı' için\n"
			      f" yukarıdaki [GÖRÜŞ KAYBI PENCERESİ] satırlarındaki gz_x/gz_y'nin ne kadar\n"
			      f" değiştiğine bak.)")

	iha.close()


if __name__ == "__main__":
	main()
