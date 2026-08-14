from dronekit import connect, VehicleMode, LocationGlobalRelative
import time


iha = connect("udp:127.0.0.1:14550", wait_ready=True)
# bağlantıyı yaptık


# Failsafe: mod her değiştiğinde (biz mi değiştirdik, yoksa ArduPilot kendi kendine
# bir failsafe yüzünden mi değiştirdi fark etmeksizin) bunu görelim. Bu dinleyiciyi
# uçuş BAŞLAMADAN önce, en başta kaydediyoruz -- uçuştan sonra kaydedersek, uçuş
# sırasında olan hiçbir mod değişikliğini yakalayamayız çünkü henüz dinlemiyor oluruz.
@iha.on_attribute('mode')
def mod_degisti(self, attr_name, mode):
	print(f'MOD DEĞİŞTİ -> {mode.name}')


# Şu anki failsafe ayarlarını bilgi amaçlı yazdıralım (sadece okuyoruz, değiştirmiyoruz)
print("BATT_LOW_VOLT: ", iha.parameters['BATT_LOW_VOLT'])
print("BATT_FS_LOW_ACT: ", iha.parameters['BATT_FS_LOW_ACT'])
print("FS_GCS_ENABLE: ", iha.parameters['FS_GCS_ENABLE'])


# Başlangıç noktamızı kaydedelim, geri dönüşte kullanacağız. ArduPilot'ın kendi
# "home" tanımına güvenmiyoruz çünkü her arm ettiğinde home, o anki konuma
# sıfırlanıyor -- teslimat noktasında tekrar arm edince "home" oraya kayıyor,
# RTL de bizi hiçbir yere götürmüyor (bunu canlı yaşadık). Bu yüzden gerçek
# başlangıç konumunu, drone hiç hareket etmeden önce, kendimiz burada saklıyoruz.
orijinal_ev = LocationGlobalRelative(
	iha.location.global_relative_frame.lat,
	iha.location.global_relative_frame.lon,
	10
)


def durum_yazdir():
	print(f"  irtifa: {iha.location.global_relative_frame.alt:.1f} m | "
	      f"batarya: %{iha.battery.level} | "
	      f"GPS: {iha.gps_0.satellites_visible} uydu | "
	      f"hız: {iha.groundspeed:.1f} m/s")


def gps_kontrol_et():
	fix = iha.gps_0.fix_type
	uydu = iha.gps_0.satellites_visible
	print(f"GPS fix tipi: {fix}, görünen uydu: {uydu}")
	if fix < 3:
		print("UYARI: 3D GPS fix yok, kalkış güvenli olmayabilir")
		return False
	return True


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
		durum_yazdir()
		if iha.location.global_relative_frame.alt >= irtifa * 0.95:
			print("Hedef irtifaya ulaşıldı")
			break
		time.sleep(1)


def inis_yap():
	print("LAND moduna geçiliyor")
	iha.mode = VehicleMode("LAND")

	while iha.armed:
		irtifa = iha.location.global_relative_frame.alt
		print(f"  iniyor... irtifa: {irtifa:.1f} m")
		time.sleep(1)
	print("Yere indi, motorlar otomatik kilitlendi")


def kargo_birak():
	print("Kargo bırakılıyor (gerçek donanımda burada tetiklenir)")
	time.sleep(2)


def eve_don():
	# NOT: RTL kullanmıyoruz -- RTL "home"a döner, ama home ikinci arm'da
	# teslimat noktasına kaymış olur (yukarıdaki orijinal_ev açıklamasına bak).
	# Onun yerine kaydettiğimiz gerçek başlangıç konumuna kendimiz gidiyoruz.
	print("Eve dönülüyor (kaydedilen orijinal konuma gidiliyor)")
	iha.simple_goto(orijinal_ev)
	time.sleep(15)  # ~40m mesafe, ~5 m/s hızda kabaca 8-9 sn sürer, pay bırakıyoruz
	inis_yap()
	print("Ana üsse iniş tamamlandı")


def batarya_failsafe_test():
	# Bu fonksiyon SADECE test amaçlıdır, normal görev akışının bir parçası
	# DEĞİLDİR -- bu yüzden aşağıdaki ana akışta çağrılmıyor, sadece tanımlı.
	# Çağırırsan BATT_LOW_VOLT eşiğini anlık voltajın üstüne çekip failsafe'i
	# canlı tetikler. Eşik geri düşürülmediği için script'in geri kalanında
	# batarya hep "düşük" görünmeye devam eder -- test sonrası script'i
	# yeniden başlatmak gerekir.
	print(f'Şu anki voltaj: {iha.battery.voltage}')
	iha.parameters['BATT_FS_LOW_ACT'] = 1    # 1 = LAND
	iha.parameters['BATT_LOW_VOLT'] = iha.battery.voltage + 1.0 # eşiği anlık voltajın üstüne çek
	print("Eşik voltajın üstüne çekildi, birkaç saniye içinde failsafe tetiklenmeli")


# --- ANA GÖREV AKIŞI ---
# Buradan sonrası, yukarıdaki tüm fonksiyonlar ve dinleyici tanımlandıktan
# SONRA çalışıyor -- Python dosyayı yukarıdan aşağı okuduğu için, bir
# fonksiyonu çağırmadan önce tanımlamış olman gerekiyor.

if gps_kontrol_et():
	takeoff(10)

konum = LocationGlobalRelative(-35.36222273, 149.16507564, 20) # enlem, boylam, irtifa
iha.simple_goto(konum)
time.sleep(15)  # eve_don()'daki gibi, hedefe ulaşması için yeterli süre tanı

# batarya_failsafe_test()  # <-- failsafe'i canlı test etmek istersen bu satırı aç

inis_yap()
kargo_birak()

takeoff(10)
eve_don()

iha.close()
print("Bağlantı kapatıldı.")
