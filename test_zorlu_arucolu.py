"""
KIYASLAMA TESTİ #2 -- ArUco/Hassas İniş AÇIK.

Zorlu koşul tarifi (test_zorlu_arucosuz.py ile birebir aynı):
  - Kasıtlı 2m GPS hatasıyla kalkış
  - İniş ortasında ani rüzgar hamlesi -- Gazebo'ya /iris/wind_force
    topiği üzerinden GERÇEK bir fiziksel kuvvet uygulanır (gazebo_ros_force
    plugin'i, bkz. iris_with_ardupilot/model.sdf). ArduPilot'un kendi
    SIM_WIND_* parametreleri gazebo-iris modunda fiziği hiç etkilemediği
    için (fizik Gazebo'da hesaplanıyor, ArduPilot-Gazebo köprüsü rüzgar
    verisi taşımıyor) kasıtlı olarak kullanılmıyor.

Bu testte PLND_ENABLED=1 -- kamera + ArUco tespiti + LANDING_TARGET
MAVLink mesajları aktif, AC_PrecLand devrede. Bu test için kamera_dinleyici.py
(ROS2 düğümü) AYRICA ÇALIŞIYOR olmalı, yoksa hedef verisi hiç gelmez ve
sonuç test_zorlu_arucosuz.py ile aynı çıkar. Sonuçtaki sapmayı diğer testle
karşılaştırarak ArUco'nun gerçek katkısını gözle ve rakamla görebilirsin.
Gazebo'yu (gzclient) açık tut.
"""

from dronekit import connect, VehicleMode
from pymavlink import mavutil
import subprocess
import math
import time

CONNECTION = "udp:127.0.0.1:14550"
IRTIFA = 10
OFSET_KUZEY_M = 2.0
GUST_ZAMANI_SN = 5
GUST_KUVVET_N = 4.0     # Y ekseninde (kaymadan farklı yönde) gerçek Newton kuvveti
GUST_SURESI_SN = 3


def gz_konum(model="iris_demo"):
	cikti = subprocess.check_output(["gz", "model", "-m", model, "-p"], text=True)
	x, y, z, *_ = map(float, cikti.split())
	return x, y


def basa_donder():
	"""Drone'u marker'in (0,0) konumuna teleport eder (yerdeyken çağrılmalı)."""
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


def ruzgar_kuvveti_uygula(fx=0.0, fy=0.0, fz=0.0):
	"""/iris/wind_force topiğine gerçek bir Wrench kuvveti yayınlar.
	gazebo_ros_force plugin'i bu kuvveti sıfırlanana kadar her fizik
	adımında uygulamaya devam eder."""
	komut = (
		"source /opt/ros/humble/setup.bash && "
		"ros2 topic pub -1 /iris/wind_force geometry_msgs/msg/Wrench "
		f"\"{{force: {{x: {fx}, y: {fy}, z: {fz}}}}}\""
	)
	subprocess.run(["bash", "-c", komut], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
	basa_donder()
	iha = connect(CONNECTION, wait_ready=True)

	@iha.on_attribute('mode')
	def mod_degisti(self, attr_name, mode):
		print(f"  >>> MOD DEĞİŞTİ: {mode.name}")

	print("=== TEST: ZORLU KOŞUL -- ArUco/Hassas İniş AÇIK ===")
	print("(kamera_dinleyici.py'nin ayrı bir terminalde çalıştığından emin ol!)")
	iha.parameters['PLND_ENABLED'] = 1
	iha.parameters['PLND_TYPE'] = 1  # MAVLink
	ruzgar_kuvveti_uygula(0, 0, 0)
	time.sleep(2)

	iha.mode = VehicleMode("GUIDED")

	print("Arm ediliyor (EKF/GPS hazırlığı bekleniyor)...")
	deneme = 0
	while not iha.armed and deneme < 15:
		iha.armed = True
		time.sleep(2)
		deneme += 1

	if not iha.armed:
		print("HATA: Drone arm edilemedi (PreArm kontrolü geçilemedi, örn. 'Need Position Estimate').")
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
	gust_atildi = False
	gust_bitti = False
	gust_baslangic_t = None
	while iha.armed and time.time() - baslangic < 60:
		t = time.time() - baslangic
		if not gust_atildi and t > GUST_ZAMANI_SN:
			print(f"  t={t:.0f}s ANİ RÜZGAR HAMLESİ: {GUST_KUVVET_N} N (gerçek fiziksel kuvvet, Y ekseni)")
			ruzgar_kuvveti_uygula(fy=GUST_KUVVET_N)
			gust_atildi = True
			gust_baslangic_t = t
		if gust_atildi and not gust_bitti and t - gust_baslangic_t > GUST_SURESI_SN:
			print(f"  t={t:.0f}s rüzgar hamlesi sona erdi")
			ruzgar_kuvveti_uygula(0, 0, 0)
			gust_bitti = True
		irtifa = iha.location.global_relative_frame.alt
		print(f"  t={t:.0f}s irtifa={irtifa:.2f}m")
		time.sleep(1)

	ruzgar_kuvveti_uygula(0, 0, 0)  # güvenlik: kuvvet mutlaka sıfırlansın

	if iha.armed:
		print("SONUÇ: 60 saniyede inemedi (zaman aşımı)")
	else:
		x, y = gz_konum()
		sapma = math.hypot(x, y)
		print(f"\nSONUÇ (ArUco AÇIK): marker'a sapma = {sapma:.2f} m")

	iha.close()


if __name__ == "__main__":
	main()
