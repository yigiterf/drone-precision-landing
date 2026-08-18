"""
ArUco marker tespiti ve 3D Poz Tahmini (Pose Estimation) modülü.

ROS / DroneKit / MAVLink bağımlılığı içermez.
Girdi: BGR Görsel matrisi (numpy array)
Çıktı: Marker ID, piksel koordinatları, 2D ofsetler ve 3D Poz (x, y, z metre, mesafe).

Çift (Nested) Marker Desteği:
Alçak irtifada küçük marker (örn. ID 1), yüksek irtifada büyük marker (örn. ID 0)
öncelikli olarak tespit edilir.
"""

import math
import cv2
import numpy as np


class ArucoDedektor:
	def __init__(self, sozluk_adi="DICT_6X6_250", oncelikli_id_listesi=None, marker_boyutlari_m=None):
		sozluk_enum = getattr(cv2.aruco, sozluk_adi, cv2.aruco.DICT_6X6_250)
		self.sozluk = cv2.aruco.getPredefinedDictionary(sozluk_enum)
		self.parametreler = cv2.aruco.DetectorParameters()
		self.dedektor = cv2.aruco.ArucoDetector(self.sozluk, self.parametreler)

		# Öncelik sırasına göre takip edilecek ID listesi (Örn: [1, 0] -> 1 varsa öncelikli al, yoksa 0'a bak)
		self.oncelikli_id_listesi = oncelikli_id_listesi if oncelikli_id_listesi else [1, 0]

		# Metre cinsinden her marker ID'sinin kenar uzunluğu
		self.marker_boyutlari_m = marker_boyutlari_m if marker_boyutlari_m else {0: 0.50, 1: 0.10}

	def _kamera_matrisi_olustur(self, genislik, yukseklik, fov_rad=1.2):
		"""
		Kamera kalibrasyon matrisi tanımlı değilse FOV ve çözünürlükten
		sanal iğne deliği (pinhole) matrisi türetir.
		"""
		focal_length = (genislik / 2.0) / math.tan(fov_rad / 2.0)
		cx = genislik / 2.0
		cy = yukseklik / 2.0
		k_matrix = np.array([
			[focal_length, 0, cx],
			[0, focal_length, cy],
			[0, 0, 1]
		], dtype=np.float32)
		dist_coeffs = np.zeros((4, 1), dtype=np.float32)
		return k_matrix, dist_coeffs

	def tespit_et(self, goruntu, fov_rad=1.2):
		"""
		Görüntüde ArUco marker arar.
		Öncelikli ID listesindeki ilk bulunan marker'ı seçer.
		Dönüş: Bulunamazsa None; bulunursa tespit detayları ve 3D poz verisi.
		"""
		gri = cv2.cvtColor(goruntu, cv2.COLOR_BGR2GRAY)
		koseler, idler, _ = self.dedektor.detectMarkers(gri)

		if idler is None or len(idler) == 0:
			return None

		idler_listesi = idler.flatten().tolist()

		# Öncelik sırasına göre eşleşen ilk marker'ı seç
		secilen_id = None
		for id_adayi in self.oncelikli_id_listesi:
			if id_adayi in idler_listesi:
				secilen_id = id_adayi
				break

		# Öncelikli listedekilerden hiçbiri yoksa fakat görünürde başka bir marker varsa ilkini al
		if secilen_id is None:
			secilen_id = idler_listesi[0]

		index = idler_listesi.index(secilen_id)
		marker_koseleri = koseler[index][0]  # (4, 2) köşe koordinatları

		# Piksel merkezi ve ofsetler
		goruntu_h, goruntu_w = goruntu.shape[:2]
		merkez_x = float(marker_koseleri[:, 0].mean())
		merkez_y = float(marker_koseleri[:, 1].mean())
		ofset_x = merkez_x - (goruntu_w / 2.0)
		ofset_y = merkez_y - (goruntu_h / 2.0)

		# 3D Pose Estimation (solvePnP)
		marker_boyutu = self.marker_boyutlari_m.get(secilen_id, self.marker_boyutlari_m.get(str(secilen_id), 0.50))
		pose_3d = self.pose_hesapla(marker_koseleri, marker_boyutu, goruntu_w, goruntu_h, fov_rad)

		return {
			"id": secilen_id,
			"merkez_piksel": (merkez_x, merkez_y),
			"ofset_piksel": (ofset_x, ofset_y),
			"koseler": marker_koseleri,
			"pose_3d": pose_3d
		}

	def pose_hesapla(self, koseler, marker_boyutu_m, goruntu_w, goruntu_h, fov_rad=1.2):
		"""
		cv2.solvePnP kullanarak marker'ın kameraya göre 3D konumunu (X, Y, Z metre) verir.
		"""
		k_matrix, dist_coeffs = self._kamera_matrisi_olustur(goruntu_w, goruntu_h, fov_rad)

		# Marker'ın kendi yerel koordinat sistemindeki 4 köşesi (Merkez 0,0,0 kabul edilir)
		s = marker_boyutu_m / 2.0
		obj_points = np.array([
			[-s, s, 0],
			[s, s, 0],
			[s, -s, 0],
			[-s, -s, 0]
		], dtype=np.float32)

		basarili, rvec, tvec = cv2.solvePnP(
			obj_points, koseler.astype(np.float32), k_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE
		)

		if not basarili:
			return None

		tx, ty, tz = tvec.flatten()
		mesafe = math.sqrt(tx**2 + ty**2 + tz**2)

		return {
			"x_m": float(tx),
			"y_m": float(ty),
			"z_m": float(tz),
			"mesafe_m": float(mesafe),
			"rvec": rvec,
			"tvec": tvec
		}

	def merkeze_gore_ofset(self, goruntu, marker_merkezi):
		goruntu_h, goruntu_w = goruntu.shape[:2]
		ofset_x = marker_merkezi[0] - (goruntu_w / 2.0)
		ofset_y = marker_merkezi[1] - (goruntu_h / 2.0)
		return ofset_x, ofset_y
