"""
ROS 2 tarafı: Gazebo'daki kameranın yayınladığı görüntüyü dinler, OpenCV
formatına çevirir, aruco_tespit.py'deki saf mantığa gönderir, sonucu da
landing_target_gonder.py üzerinden ArduPilot'a MAVLink ile bildirir.

Bu dosya "orkestra şefi" -- ROS, görüntü işleme ve MAVLink modüllerini bir
araya getiriyor ama her birinin kendi mantığına karışmıyor.
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from dronekit import connect

from aruco_tespit import ArucoDedektor
from landing_target_gonder import aci_hesapla, landing_target_gonder

YATAY_FOV_RAD = 1.2  # gimbal_small_2d/model.sdf'teki <horizontal_fov> ile AYNI olmalı
TESPIT_GECERLILIK_SN = 1.0  # bu süreden eski bir tespiti artık göndermiyoruz (bayat veri tehlikeli)


class KameraDinleyici(Node):
	def __init__(self):
		super().__init__('kamera_dinleyici')
		self.bridge = CvBridge()
		self.dedektor = ArucoDedektor()
		# 14551: hareket_kontrolu.py / 01_takeoff_goto.py'nin kullandığı 14550'den
		# AYRI bir port -- start_sitl.sh artık iki --out ile iki port açıyor.
		self.iha = connect("udp:127.0.0.1:14551", wait_ready=True)

		# En son tespiti burada saklıyoruz; görüntü her geldiğinde güncelleniyor,
		# ayrı bir zamanlayıcı bunu okuyup MAVLink mesajına çeviriyor. İkisini
		# aynı fonksiyonda yapmıyoruz çünkü kamera 10Hz'de, MAVLink'e daha
		# sık/az sıklıkta göndermek isteyebiliriz -- ayırınca ikisi bağımsız.
		self.son_ofset = None
		self.son_goruntu_genislik = None
		self.son_tespit_zamani = 0.0

		self.create_subscription(Image, '/iris/camera/image_raw', self.goruntu_geldi, 10)
		self.create_timer(0.1, self.landing_target_dongusu)  # 10 Hz

		self._plnd_kontrol_et()

		self.get_logger().info('Kamera dinleyici başladı, /iris/camera/image_raw bekleniyor...')

	def _plnd_kontrol_et(self):
		# Bu modül LANDING_TARGET gönderiyor ama ArduPilot'ın bunu gerçekten
		# KULLANMASI için PLND_ENABLED=1 ve PLND_TYPE=1 (MAVLink) olması lazım
		# (kaynak: AC_PrecLand.cpp -- 0:None, 1:MAVLink, 2:IRLock, 3:SITL_Gazebo, 4:SITL).
		# Bunlar uçuş kontrolcüsü ayarı, normalde navigasyon tarafının işi --
		# biz burada SADECE okuyup uyarıyoruz, sessizce değiştirmiyoruz. Böyle
		# olması gerekirken böyle değilse mesajlarımız sessizce yok sayılır.
		enabled = self.iha.parameters.get('PLND_ENABLED')
		plnd_type = self.iha.parameters.get('PLND_TYPE')
		if enabled != 1 or plnd_type != 1:
			self.get_logger().warn(
				f"PLND_ENABLED={enabled}, PLND_TYPE={plnd_type} -- hassas iniş KAPALI "
				f"ya da yanlış tipte. LANDING_TARGET mesajları gönderilecek ama "
				f"ArduPilot muhtemelen yok sayacak. plnd_ayarla.py ile düzelt.")
		else:
			self.get_logger().info("PLND_ENABLED=1, PLND_TYPE=1 (MAVLink) -- hassas iniş aktif.")

	def goruntu_geldi(self, msg):
		try:
			goruntu = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
			sonuc = self.dedektor.tespit_et(goruntu)

			if sonuc is not None:
				ofset_x, ofset_y = self.dedektor.merkeze_gore_ofset(goruntu, sonuc['merkez_piksel'])
				self.son_ofset = (ofset_x, ofset_y)
				self.son_goruntu_genislik = goruntu.shape[1]
				self.son_tespit_zamani = time.time()

				self.get_logger().info(
					f"Marker id={sonuc['id']} ofset=({ofset_x:.0f}px, {ofset_y:.0f}px)")
				cv2.aruco.drawDetectedMarkers(goruntu, [sonuc['koseler'].reshape(1, 4, 2)])
			else:
				self.get_logger().info('Marker görünmüyor', throttle_duration_sec=1.0)

			cv2.imshow('Drone Kamerasi', goruntu)
			cv2.waitKey(1)
		except Exception as e:
			# Tek bozuk kare/mesaj yüzünden bütün node çökmesin -- hatayı
			# logla, bir sonraki karede devam et. Node'un uçuş sırasında
			# hiç uyarı vermeden sessizce ölmesi çok daha kötü bir senaryo.
			self.get_logger().error(f"goruntu_geldi hata: {e}")

	def landing_target_dongusu(self):
		if self.son_ofset is None:
			return
		if time.time() - self.son_tespit_zamani > TESPIT_GECERLILIK_SN:
			return  # tespit bayatladı (marker artık görünmüyor), gönderme

		try:
			angle_x, angle_y = aci_hesapla(
				self.son_ofset[0], self.son_ofset[1],
				self.son_goruntu_genislik, YATAY_FOV_RAD)
			self.get_logger().info(
				f"LANDING_TARGET gönderiliyor: angle_x={angle_x:.3f} rad, angle_y={angle_y:.3f} rad",
				throttle_duration_sec=1.0)
			landing_target_gonder(self.iha, angle_x, angle_y)
		except Exception as e:
			self.get_logger().error(f"landing_target_dongusu hata: {e}")


def main():
	rclpy.init()
	node = KameraDinleyici()
	rclpy.spin(node)
	node.destroy_node()
	rclpy.shutdown()


if __name__ == '__main__':
	main()
