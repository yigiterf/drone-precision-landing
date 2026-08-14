from dronekit import connect, VehicleMode, LocationGlobalRelative
import time


iha = connect("udp:127.0.0.1:14550", wait_ready=True)
# bağlantıyı yaptık


def takeoff(irtifa):
	while not iha.is_armable: # armable OLANA KADAR bekle (GPS/EKF hazırlığı)
		print("İHA arm edilmeye hazırlanıyor...")
		time.sleep(1)

	print("İHA arm edilebilir")

	iha.mode = VehicleMode("GUIDED")
	# Guided uçuş modunda drone dışarıdan gelen komutları algılayabilir

	iha.armed = True # drone'u arm ediyorum

	while iha.armed is not True:
		print("İHA arm ediliyor...")
		time.sleep(0.5)

	# iha arm edildiğinde döngüden çıkacak ve:
	print("İHA arm edildi")
	time.sleep(1)
	iha.simple_takeoff(irtifa)  # KOMUTU verir, hedefe ulaşmayı BEKLEMEZ (non-blocking)

	# bu yüzden irtifayı kendimiz izlememiz gerekiyor, yoksa simple_goto
	# drone daha zemine yakınken devreye girebilir
	while True:
		mevcut_irtifa = iha.location.global_relative_frame.alt
		print(f"  irtifa: {mevcut_irtifa:.1f} m")
		if mevcut_irtifa >= irtifa * 0.95:
			print("Hedef irtifaya ulaşıldı")
			break
		time.sleep(1)
	
	
		
takeoff(10)

konum = LocationGlobalRelative(-35.36222273, 149.16507564, 20) # bu fonk içine enlem, boylam, irtifa 3 adet parametre alıyor
 
iha.simple_goto(konum) # bu fonk ise konumun değerini alacak













