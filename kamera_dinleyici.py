"""
ROS 2 / Gazebo Kamera Dinleyici ve Hassas İniş Orkestratörü.

1. config.json dosyasından yapılandırmayı okur.
2. Gazebo kamerasını (/iris/camera/image_raw) dinler.
3. aruco_tespit.py ile 2D/3D marker tespiti yapar.
4. landing_target_gonder.py ile MAVLink LANDING_TARGET paketini ArduPilot'a iletir.
5. ROS 2 ortamına /precision_landing/status konusunu yayınlayarak ana projenin
   durum takibi yapmasını sağlar ("SEARCHING", "TRACKING", "LOST").
"""

import json
import os
import time

import cv2
from cv_bridge import CvBridge
from dronekit import connect
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from aruco_tespit import ArucoDedektor
from landing_target_gonder import aci_hesapla, landing_target_gonder


def config_yukle():
	varsayilan = {
		"kamera": {"horizontal_fov_rad": 1.2, "genislik": 640, "yukseklik": 480, "topic": "/iris/camera/image_raw"},
		"aruco": {"sozluk": "DICT_6X6_250", "oncelikli_id_listesi": [1, 0], "marker_boyutlari_m": {"0": 0.50, "1": 0.10}},
		"mavlink": {"baglanti_adresi": "udp:127.0.0.1:14551", "gonderim_hizi_hz": 10, "tespit_gecerlilik_sn": 1.0},
		"kalibrasyon": {"x_isareti": 1, "y_isareti": 1}
	}
	config_yolu = os.path.join(os.path.dirname(__file__), "config.json")
	if os.path.exists(config_yolu):
		try:
			with open(config_yolu, "r", encoding="utf-8") as f:
				veri = json.load(f)
				return veri
		except Exception as e:
			print(f"config.json okuma hatası, varsayılanlar kullanılacak: {e}")
	return varsayilan


class KameraDinleyici(Node):
	def __init__(self):
		super().__init__('kamera_dinleyici')
		self.config = config_yukle()
		self.bridge = CvBridge()

		# ArUco Dedektör İlklendirme
		aruco_cfg = self.config["aruco"]
		self.dedektor = ArucoDedektor(
			sozluk_adi=aruco_cfg.get("sozluk", "DICT_6X6_250"),
			oncelikli_id_listesi=aruco_cfg.get("oncelikli_id_listesi", [1, 0]),
			marker_boyutlari_m=aruco_cfg.get("marker_boyutlari_m", {0: 0.50, 1: 0.10})
		)

		# MAVLink Bağlantısı
		mav_cfg = self.config["mavlink"]
		self.iha = connect(mav_cfg.get("baglanti_adresi", "udp:127.0.0.1:14551"), wait_ready=True)

		# Takip durumu değişkenleri
		self.son_tespit = None
		self.son_goruntu_genislik = self.config["kamera"]["genislik"]
		self.son_tespit_zamani = 0.0

		# ROS 2 Abonelikleri ve Yayıncıları (Publisher & Subscriber)
		kamera_topic = self.config["kamera"].get("topic", "/iris/camera/image_raw")
		self.create_subscription(Image, kamera_topic, self.goruntu_geldi, 10)
		self.durum_yayinlayici = self.create_publisher(String, '/precision_landing/status', 10)

		# MAVLink Gönderim Zamanlayıcısı
		hiz_hz = mav_cfg.get("gonderim_hizi_hz", 10)
		self.create_timer(1.0 / hiz_hz, self.landing_target_dongusu)

		self._plnd_kontrol_et()
		self.get_logger().info(f'Kamera dinleyici aktif. Dinlenen Topic: {kamera_topic}')

	def _plnd_kontrol_et(self):
		enabled = self.iha.parameters.get('PLND_ENABLED')
		plnd_type = self.iha.parameters.get('PLND_TYPE')
		if enabled != 1 or plnd_type != 1:
			self.get_logger().warn(
				f"PLND_ENABLED={enabled}, PLND_TYPE={plnd_type} -- Hassas iniş aktif değil! "
				f"plnd_ayarla.py betiğini çalıştırın.")
		else:
			self.get_logger().info("PLND_ENABLED=1, PLND_TYPE=1 (MAVLink) -- Hassas iniş aktif.")

	def goruntu_geldi(self, msg):
		try:
			goruntu = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
			fov_rad = self.config["kamera"].get("horizontal_fov_rad", 1.2)
			sonuc = self.dedektor.tespit_et(goruntu, fov_rad=fov_rad)

			durum_msg = String()

			if sonuc is not None:
				self.son_tespit = sonuc
				self.son_goruntu_genislik = goruntu.shape[1]
				self.son_tespit_zamani = time.time()

				durum_msg.data = f"TRACKING_ID_{sonuc['id']}"

				# Görsel Bilgi Ekranı (Debug Overlay)
				ofset_x, ofset_y = sonuc['ofset_piksel']
				cv2.aruco.drawDetectedMarkers(goruntu, [sonuc['koseler'].reshape(1, 4, 2)])

				pose = sonuc.get("pose_3d")
				if pose:
					bilgi_metni = f"ID:{sonuc['id']} Dist:{pose['mesafe_m']:.2f}m (Z:{pose['z_m']:.2f}m)"
				else:
					bilgi_metni = f"ID:{sonuc['id']} Offset:({ofset_x:.0f}px, {ofset_y:.0f}px)"

				cv2.putText(goruntu, bilgi_metni, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
				self.get_logger().info(bilgi_metni, throttle_duration_sec=1.0)
			else:
				durum_msg.data = "SEARCHING"
				self.get_logger().info('Marker aranıyor...', throttle_duration_sec=2.0)

			self.durum_yayinlayici.publish(durum_msg)
			cv2.imshow('Drone Kamerasi - Hassas Inis', goruntu)
			cv2.waitKey(1)
		except Exception as e:
			self.get_logger().error(f"goruntu_geldi hata: {e}")

	def landing_target_dongusu(self):
		if self.son_tespit is None:
			return

		gecerlilik_sn = self.config["mavlink"].get("tespit_gecerlilik_sn", 1.0)
		if time.time() - self.son_tespit_zamani > gecerlilik_sn:
			durum_msg = String()
			durum_msg.data = "LOST"
			self.durum_yayinlayici.publish(durum_msg)
			return

		try:
			fov_rad = self.config["kamera"].get("horizontal_fov_rad", 1.2)
			kalib = self.config.get("kalibrasyon", {})
			x_isareti = kalib.get("x_isareti", 1)
			y_isareti = kalib.get("y_isareti", 1)

			ofset_x, ofset_y = self.son_tespit['ofset_piksel']
			angle_x, angle_y = aci_hesapla(
				ofset_x, ofset_y, self.son_goruntu_genislik, fov_rad, x_isareti, y_isareti
			)

			distance_m = 0.0
			if self.son_tespit.get("pose_3d"):
				distance_m = self.son_tespit["pose_3d"]["mesafe_m"]

			target_id = self.son_tespit["id"]
			landing_target_gonder(self.iha, angle_x, angle_y, distance_m=distance_m, target_num=target_id)
		except Exception as e:
			self.get_logger().error(f"landing_target_dongusu hata: {e}")


def main():
	rclpy.init()
	node = KameraDinleyici()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
