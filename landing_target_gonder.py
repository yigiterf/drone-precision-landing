"""
Tespit edilen marker'ın açısal ofsetini ArduPilot'a MAVLink LANDING_TARGET
mesajıyla bildirir. ArduPilot'ın AC_PrecLand_MAVLink modülü bu mesajı dinleyip
hassas inişin kendisini yönetiyor -- bizim işimiz sadece açıyı doğru hesaplayıp
göndermek, iniş manevrasını ArduPilot yapıyor.

Bu dosya da aruco_tespit.py gibi tek bir işe odaklı: "açı ver, mesaj gönder".
ROS'tan habersiz -- kamera_dinleyici.py bunu çağırıyor ama bu dosya ROS'un
var olduğunu bile bilmiyor. Yarın DroneKit yerine başka bir MAVLink
kütüphanesi kullanman gerekirse, sadece burası değişir.

NOT (kalibrasyon gerektirir): angle_x/angle_y işaretleri kameranın montaj
açısına bağlı olarak ters olabilir. Test ederken drone YANLIŞ yöne
kayıyorsa, aci_hesapla()'nın döndürdüğü işareti (aşağıdaki İŞARET
sabitleriyle) çevir.
"""

import math

from pymavlink import mavutil

# Kalibrasyon testinde işaret ters çıkarsa, ilgili sabiti -1 yap.
X_ISARETI = 1
Y_ISARETI = 1


def aci_hesapla(ofset_x_piksel, ofset_y_piksel, goruntu_genislik, yatay_fov_rad):
	"""
	Piksel ofsetini radyan cinsinden açıya çevirir (pinhole kamera modeli).
	focal_length_pixels: FOV ve görüntü genişliğinden türetilen "sanal odak
	uzaklığı" -- kare piksel varsayımıyla hem x hem y ekseni için kullanılır.
	"""
	focal_length_pixels = (goruntu_genislik / 2) / math.tan(yatay_fov_rad / 2)
	angle_x = X_ISARETI * math.atan2(ofset_x_piksel, focal_length_pixels)
	angle_y = Y_ISARETI * math.atan2(ofset_y_piksel, focal_length_pixels)
	return angle_x, angle_y


def landing_target_gonder(vehicle, angle_x, angle_y):
	mesaj = vehicle.message_factory.landing_target_encode(
		0,       # time_usec -- 0 verirsek ArduPilot kendi zamanını kullanır
		0,       # target_num -- tek marker kullanıyoruz, 0
		mavutil.mavlink.MAV_FRAME_BODY_FRD,  # AC_PrecLand_MAVLink SADECE bunu kabul ediyor
		angle_x,
		angle_y,
		0,       # distance -- bilmiyoruz; position_valid=0 iken gerekmiyor
		0, 0,    # size_x, size_y -- marker'ın açısal boyutu, opsiyonel, kullanmıyoruz
		0, 0, 0,       # x, y, z -- position_valid=0 iken yok sayılıyor
		(1, 0, 0, 0),  # q (quaternion) -- kullanmıyoruz
		2,       # type: MAV_LANDING_TARGET_TYPE_VISION_FIDUCIAL
		0)       # position_valid: 0 = sadece açıyı kullan, x/y/z/distance'ı yok say
	vehicle.send_mavlink(mesaj)
