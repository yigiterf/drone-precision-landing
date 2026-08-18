import math

import numpy as np
import cv2

from aruco_tespit import ArucoDedektor


def sentetik_goruntu_olustur(marker_id, x, y, marker_piksel=100, genislik=640, yukseklik=480):
	"""Beyaz bir kanvasın (x, y) piksel konumuna, verilen ID'li bir ArUco
	marker yerleştirilmiş sentetik bir test görüntüsü üretir."""
	goruntu = np.full((yukseklik, genislik, 3), 255, dtype=np.uint8)
	sozluk = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
	marker = cv2.aruco.generateImageMarker(sozluk, marker_id, marker_piksel)
	marker_bgr = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)

	ust = y - marker_piksel // 2
	sol = x - marker_piksel // 2
	goruntu[ust:ust + marker_piksel, sol:sol + marker_piksel] = marker_bgr
	return goruntu


def sentetik_uzaklikta_marker(marker_id, marker_boyutu_m, hedef_mesafe_m, x=320, y=240,
                               genislik=640, yukseklik=480, fov_rad=1.2):
	"""Kameradan Z ekseninde ~hedef_mesafe_m uzakta duran bir marker'ın pinhole
	modeline göre oluşturacağı piksel boyutunu hesaplayıp sentetik görüntü üretir.

	Piksel boyutu tam sayıya yuvarlandığı için, döndürülen ikinci değer bu
	yuvarlamadan sonra piksele karşılık gelen GERÇEK mesafedir -- testler bu
	değere göre kıyaslanmalı, hedef_mesafe_m'e değil (yoksa yuvarlama hatası
	solvePnP hatasıyla karışır)."""
	focal_length = (genislik / 2.0) / math.tan(fov_rad / 2.0)
	piksel_boyutu = round(marker_boyutu_m * focal_length / hedef_mesafe_m)
	gercek_mesafe = marker_boyutu_m * focal_length / piksel_boyutu
	goruntu = sentetik_goruntu_olustur(marker_id, x, y, marker_piksel=piksel_boyutu,
	                                    genislik=genislik, yukseklik=yukseklik)
	return goruntu, gercek_mesafe


def test_bos_goruntude_marker_bulunamaz():
	bos_goruntu = np.full((480, 640, 3), 255, dtype=np.uint8)
	dedektor = ArucoDedektor()
	sonuc = dedektor.tespit_et(bos_goruntu)
	assert sonuc is None


def test_merkezdeki_marker_dogru_id_ile_bulunur():
	goruntu = sentetik_goruntu_olustur(marker_id=0, x=320, y=240)
	dedektor = ArucoDedektor()
	sonuc = dedektor.tespit_et(goruntu)
	assert sonuc is not None
	assert sonuc["id"] == 0


def test_merkezdeki_marker_sifira_yakin_ofset_verir():
	goruntu = sentetik_goruntu_olustur(marker_id=0, x=320, y=240)
	dedektor = ArucoDedektor()
	sonuc = dedektor.tespit_et(goruntu)
	ofset_x, ofset_y = sonuc["ofset_piksel"]
	assert abs(ofset_x) < 2
	assert abs(ofset_y) < 2


def test_saga_kaydirilmis_marker_pozitif_ofset_verir():
	goruntu = sentetik_goruntu_olustur(marker_id=0, x=420, y=240)  # merkezden 100px sağda
	dedektor = ArucoDedektor()
	sonuc = dedektor.tespit_et(goruntu)
	ofset_x, _ = sonuc["ofset_piksel"]
	assert ofset_x > 90


def test_yukari_kaydirilmis_marker_negatif_ofset_verir():
	goruntu = sentetik_goruntu_olustur(marker_id=0, x=320, y=140)  # merkezden 100px yukarıda
	dedektor = ArucoDedektor()
	sonuc = dedektor.tespit_et(goruntu)
	_, ofset_y = sonuc["ofset_piksel"]
	assert ofset_y < -90


def test_oncelik_listesinde_olmayan_id_yine_de_secilir():
	goruntu = sentetik_goruntu_olustur(marker_id=5, x=320, y=240)
	dedektor = ArucoDedektor(oncelikli_id_listesi=[0, 1])
	sonuc = dedektor.tespit_et(goruntu)
	assert sonuc is not None
	assert sonuc["id"] == 5


# --- pose_hesapla (solvePnP) testleri ---
# Not: sentetik_goruntu_olustur, marker'ı düz/eksene paralel yapıştırıyor (gerçek
# perspektif çarpıklığı yok). Bu yüzden mesafe/ofset toleransları gevşek tutuldu;
# amaç solvePnP entegrasyonunun DOĞRU yönde ve makul büyüklükte çalıştığını
# doğrulamak, milimetrik hassasiyeti değil.

def test_buyuk_marker_bilinen_mesafede_dogru_olculur():
	goruntu, gercek_mesafe = sentetik_uzaklikta_marker(marker_id=0, marker_boyutu_m=0.50, hedef_mesafe_m=5.0)
	dedektor = ArucoDedektor(marker_boyutlari_m={0: 0.50, 1: 0.10})
	sonuc = dedektor.tespit_et(goruntu)
	pose = sonuc["pose_3d"]
	assert pose is not None
	assert abs(pose["mesafe_m"] - gercek_mesafe) < gercek_mesafe * 0.15


def test_kucuk_marker_bilinen_mesafede_dogru_olculur():
	goruntu, gercek_mesafe = sentetik_uzaklikta_marker(marker_id=1, marker_boyutu_m=0.10, hedef_mesafe_m=1.0)
	dedektor = ArucoDedektor(marker_boyutlari_m={0: 0.50, 1: 0.10})
	sonuc = dedektor.tespit_et(goruntu)
	pose = sonuc["pose_3d"]
	assert pose is not None
	assert abs(pose["mesafe_m"] - gercek_mesafe) < gercek_mesafe * 0.15


def test_merkezdeki_marker_x_y_sifira_yakin():
	goruntu, _ = sentetik_uzaklikta_marker(marker_id=0, marker_boyutu_m=0.50, hedef_mesafe_m=5.0, x=320, y=240)
	dedektor = ArucoDedektor(marker_boyutlari_m={0: 0.50, 1: 0.10})
	sonuc = dedektor.tespit_et(goruntu)
	pose = sonuc["pose_3d"]
	assert abs(pose["x_m"]) < 0.1
	assert abs(pose["y_m"]) < 0.1


def test_saga_kaydirilmis_marker_pozitif_x_m_verir():
	goruntu, _ = sentetik_uzaklikta_marker(marker_id=0, marker_boyutu_m=0.50, hedef_mesafe_m=5.0, x=420, y=240)
	dedektor = ArucoDedektor(marker_boyutlari_m={0: 0.50, 1: 0.10})
	sonuc = dedektor.tespit_et(goruntu)
	pose = sonuc["pose_3d"]
	assert pose["x_m"] > 0.3


def test_asagi_kaydirilmis_marker_pozitif_y_m_verir():
	goruntu, _ = sentetik_uzaklikta_marker(marker_id=0, marker_boyutu_m=0.50, hedef_mesafe_m=5.0, x=320, y=340)
	dedektor = ArucoDedektor(marker_boyutlari_m={0: 0.50, 1: 0.10})
	sonuc = dedektor.tespit_et(goruntu)
	pose = sonuc["pose_3d"]
	assert pose["y_m"] > 0.3
