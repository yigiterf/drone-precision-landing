"""
ArUco marker tespiti -- SAF görüntü işleme modülü.

Bilinçli olarak ROS/DroneKit/MAVLink'ten tamamen habersiz tutuldu: girdi olarak
sadece bir görüntü (numpy array) alır, çıktı olarak sadece piksel koordinatı
döner. Böylece bu dosya, kamera görüntüsünü Gazebo'dan değil gerçek bir
kameradan, ya da ROS yerine başka bir framework'ten alan bir projeye de
değişiklik yapmadan taşınabilir -- "kolayca entegre edilebilir" istediğin şey
tam olarak bu ayrım sayesinde oluyor.
"""

import cv2


class ArucoDedektor:
	def __init__(self, sozluk=cv2.aruco.DICT_6X6_250, beklenen_id=0):
		self.sozluk = cv2.aruco.getPredefinedDictionary(sozluk)
		self.parametreler = cv2.aruco.DetectorParameters()
		self.dedektor = cv2.aruco.ArucoDetector(self.sozluk, self.parametreler)
		# Görülen İLK marker'ı değil, TAM OLARAK aradığımız iniş pedini arıyoruz.
		# Gerçek dünyada tesadüfen ArUco desenine benzeyen başka bir şey (farklı
		# ID'li başka bir marker, hatta bir yanlış-pozitif) görülürse, bu kontrol
		# olmadan kod onu da geçerli iniş hedefi sanabilirdi.
		self.beklenen_id = beklenen_id

	def tespit_et(self, goruntu):
		"""
		goruntu: BGR renkli bir OpenCV/numpy görüntüsü.
		Dönüş: beklenen ID görünmüyorsa None; görünüyorsa {id, merkez_piksel, koseler}.
		"""
		gri = cv2.cvtColor(goruntu, cv2.COLOR_BGR2GRAY)
		koseler, idler, _ = self.dedektor.detectMarkers(gri)

		if idler is None or len(idler) == 0:
			return None

		idler_listesi = idler.flatten().tolist()
		if self.beklenen_id not in idler_listesi:
			return None

		index = idler_listesi.index(self.beklenen_id)
		marker_koseleri = koseler[index][0]  # 4 köşe noktası, (4, 2) şeklinde
		merkez_x = marker_koseleri[:, 0].mean()
		merkez_y = marker_koseleri[:, 1].mean()

		return {
			"id": self.beklenen_id,
			"merkez_piksel": (merkez_x, merkez_y),
			"koseler": marker_koseleri,
		}

	def merkeze_gore_ofset(self, goruntu, marker_merkezi):
		"""
		Marker'ın, görüntünün TAM ORTASINA göre piksel ofsetini döner.
		Pozitif x: marker görüntü merkezinin SAĞINDA.
		Pozitif y: marker görüntü merkezinin ALTINDA.
		Bu ofset sıfıra yaklaştıkça drone marker'ın tam üstünde demektir --
		hassas inişin çözmeye çalıştığı problem tam olarak bu ofseti sıfırlamak.
		"""
		goruntu_h, goruntu_w = goruntu.shape[:2]
		ofset_x = marker_merkezi[0] - (goruntu_w / 2)
		ofset_y = marker_merkezi[1] - (goruntu_h / 2)
		return ofset_x, ofset_y
