"""
Tespit edilen marker'ın açısal ofsetini ve mesafe verisini ArduPilot'a MAVLink
LANDING_TARGET mesajıyla bildirir. ArduPilot'ın AC_PrecLand_MAVLink modülü bu mesajı
dinleyip hassas iniş manevrasını gerçekleştirir.
"""

import math
from pymavlink import mavutil


def aci_hesapla(ofset_x_piksel, ofset_y_piksel, goruntu_genislik, yatay_fov_rad, x_isareti=1, y_isareti=1):
	"""
	Piksel ofsetini radyan cinsinden açıya çevirir (iğne deliği kamera modeli).
	"""
	focal_length_pixels = (goruntu_genislik / 2.0) / math.tan(yatay_fov_rad / 2.0)
	angle_x = x_isareti * math.atan2(ofset_x_piksel, focal_length_pixels)
	angle_y = y_isareti * math.atan2(ofset_y_piksel, focal_length_pixels)
	return angle_x, angle_y


def landing_target_gonder(vehicle, angle_x, angle_y, distance_m=0.0, target_num=0):
	"""
	MAVLink LANDING_TARGET mesajını ArduPilot'a iletir.
	distance_m > 0 ise mesafe verisini de pakete ekler.
	"""
	mesaj = vehicle.message_factory.landing_target_encode(
		0,                                   # time_usec (0 = ArduPilot kendi saatini kullanır)
		target_num,                          # target_num (Takip edilen marker ID'si)
		mavutil.mavlink.MAV_FRAME_BODY_FRD,  # AC_PrecLand_MAVLink SADECE bu frame'i kabul eder
		angle_x,
		angle_y,
		float(distance_m),                   # distance (metre, 0 ise yok sayılır)
		0, 0,                                # size_x, size_y (opsiyonel)
		0, 0, 0,                             # x, y, z
		(1, 0, 0, 0),                        # quaternion
		2,                                   # type: MAV_LANDING_TARGET_TYPE_VISION_FIDUCIAL
		0                                    # position_valid: 0 = açı bazlı iniş
	)
	vehicle.send_mavlink(mesaj)
