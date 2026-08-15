"""
Tek seferlik kurulum: SITL'de hassas inişi (precision landing) MAVLink
kaynağını kullanacak şekilde açar.

Gerçek üründe bu ayar genelde bir kere, uçuş kontrolcüsü ilk kurulurken
yapılır (navigasyon tarafının sorumluluğu) -- vizyon modülü her çalıştığında
bunu SESSİZCE değiştirmiyor (kamera_dinleyici.py sadece kontrol edip uyarıyor,
bkz. _plnd_kontrol_et). Bu script, SITL'de test ederken elle bir kere
çalıştırman için ayrı tutuldu.
"""

from dronekit import connect

iha = connect("udp:127.0.0.1:14550", wait_ready=True)

print("Önce:", iha.parameters['PLND_ENABLED'], iha.parameters['PLND_TYPE'])

iha.parameters['PLND_ENABLED'] = 1
iha.parameters['PLND_TYPE'] = 1  # 1 = MAVLink (AC_PrecLand.cpp: 0:None,1:MAVLink,2:IRLock,3:SITL_Gazebo,4:SITL)

print("Sonra:", iha.parameters['PLND_ENABLED'], iha.parameters['PLND_TYPE'])

iha.close()
