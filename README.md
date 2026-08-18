# drone-precision-landing

Teslimat dronunun görevini tamamlayıp eve döndüğünde, sadece GPS'e değil bir
**ArUco marker'a bakan bir kameraya** güvenerek santimetrik hassasiyetle inmesini
sağlayan görü (vision) modülü. Bu proje büyük teslimat sisteminin sadece
**iniş/hassas iniş** parçasıdır; kalkış, rota planlama ve teslimat mantığı
ayrı bir modülde (navigasyon ekibinde) yaşıyor.

## Bu proje ne yapıyor, neden var?

Standart GPS ile bir drone, iyi koşullarda bile pedin 1-3 metre yanına iner.
Bir teslimat pedi (veya şarj istasyonu) bu kadar toleranslı değil. Çözüm,
ArduPilot'un içinde zaten hazır duran **`AC_PrecLand`** hassas iniş sistemini
kullanmak: kamera bir ArUco marker'ı görür, konumunu hesaplar, bunu standart
bir MAVLink mesajıyla (`LANDING_TARGET`) uçuş kontrolcüsüne bildirir, ve
`AC_PrecLand` iniş sırasında drone'u markerin merkezine doğru yönlendirir.

Bu projenin tamamı, o tek MAVLink mesajını **doğru, zamanında ve güvenilir**
şekilde üretmekten ibaret. Gerisi (iniş kararının kendisi, hız profilleri,
hata durumunda ne yapılacağı) ArduPilot'un kendi kodu, bizim değil.

**Ölçülmüş sonuç:** Aynı zorlu koşulda (2m kasıtlı GPS hatası + gerçek
fiziksel rüzgar hamlesi), bu modül olmadan iniş sapması ~2.0m, bu modülle
~0.03m. Bkz. [Test paketi](#test-paketi).

## Sistemdeki yeri -- navigasyon tarafı için

Navigasyon kodunun bu modülle ilgili **yapması gereken tek şey**: drone eve
dönüşte `LAND` moduna geçirmek (ya da `RTL`'in doğal sonucu olarak `LAND`'e
düşmesine izin vermek). Vizyon modülü çalışıyorsa ve `PLND_ENABLED=1` ise,
düzeltme otomatik devreye girer -- navigasyon kodunun `LANDING_TARGET` diye
bir şeyden haberi olmasına bile gerek yok.

İki şeye ihtiyacın var:
1. **`kamera_dinleyici.py` sürekli arka planda çalışıyor olmalı** (ayrı bir
   ROS2 süreci, kendi terminalinde). Bu proje bir kütüphane değil, kendi
   başına çalışan bir servis.
2. **`PLND_ENABLED` ve `PLND_TYPE` doğru ayarlanmış olmalı** -- bir kere
   `plnd_ayarla.py` çalıştır, yeter (kalıcı parametre, EEPROM'da saklanır).

Drone'un iniş sırasında marker'ı görüp göremediğini merak edersen
`/precision_landing/status` ROS2 topic'ini dinle (`SEARCHING` / `TRACKING_ID_x`
/ `LOST` değerleri yayınlanır).

## Mimari

```mermaid
flowchart LR
    subgraph GZ["Gazebo Simülasyonu"]
        CAM["Drone kamerası<br/>(gimbal_small_2d, aşağı bakan)"]
        PAD["ArUco pedleri<br/>ID 0 = 0.50m (uzak)<br/>ID 1 = 0.10m (yakın)"]
    end

    CAM -- "ROS2 topic<br/>/iris/camera/image_raw" --> KD["kamera_dinleyici.py<br/>(ROS2 orkestratör)"]
    KD -- "görüntü" --> AT["aruco_tespit.py<br/>tespit + solvePnP poz"]
    AT -- "id, piksel ofset, x/y/z, mesafe" --> KD
    KD -- "açı (rad), mesafe (m)" --> LTG["landing_target_gonder.py<br/>MAVLink kodlama"]
    LTG -- "LANDING_TARGET<br/>(10 Hz)" --> FC["ArduPilot / AC_PrecLand<br/>(dahili, bizim kodumuz değil)"]
    FC -- "motor komutları" --> GZ
    KD -- "/precision_landing/status" --> NAV["Navigasyon / diğer ROS2 düğümleri"]
```

### Dosyaların görevi

| Dosya | Görev |
|---|---|
| `aruco_tespit.py` | Framework-bağımsız tespit çekirdeği. Görüntüde ArUco arar, öncelik listesine göre marker seçer, `solvePnP` ile 3D poz (x/y/z, mesafe) çıkarır. ROS/DroneKit'ten habersiz, saf OpenCV. |
| `landing_target_gonder.py` | Piksel ofsetini pinhole geometriyle açıya çevirir (`aci_hesapla`), `LANDING_TARGET` MAVLink mesajını kodlayıp gönderir (`landing_target_gonder`). |
| `kamera_dinleyici.py` | Her şeyi birbirine bağlayan ROS2 node. Kamerayı dinler, `aruco_tespit`'i çağırır, 10Hz'de `landing_target_gonder`'ı tetikler, durumu yayınlar. **Asıl çalıştırdığın program bu.** |
| `config.json` | Tüm ayarlar (kamera FOV/çözünürlük, marker boyutları, MAVLink bağlantı adresi, kalibrasyon işaretleri). Kod değişmeden davranışı ayarlamak için. |
| `plnd_ayarla.py` | Tek seferlik: `PLND_ENABLED=1`, `PLND_TYPE=1` (MAVLink) ayarlar. |
| `geofence_ayarla.py` | Tek seferlik: dairesel + max-irtifa geofence açar. Değerleri **placeholder**, gerçek göreve göre güncellenmeli. |

### Neden iki farklı boyutta marker?

10m irtifada 0.10m'lik bir marker kameradan pratikte görünmez; 0.5m'lik büyük
marker ise 0.3m irtifada kadrajı taşırır ve kenarları net ayırt edilemez.
Çözüm: büyük marker (ID 0) uzak menzili, küçük marker (ID 1) son birkaç
metredeki hassasiyeti karşılıyor. `config.json`'daki `oncelikli_id_listesi`
hangisinin tercih edileceğini belirliyor; ikisi de görünürse öncelik
listesindeki ilk ID kazanır.

### Kayıp hedef durumunda ne olur? (güvenlik açısından kritik)

ArduPilot kaynağına göre (`ArduCopter/mode.cpp`, `AC_PrecLand.cpp`): marker
görüş dışına çıkarsa sistem **eski/yanlış bir konuma geri dönmez**, anlık
yatay hızı sıfırlayıp olduğu konumda sabit kalır. `PLND_TIMEOUT` (varsayılan
4sn) boyunca böyle bekleyerek alçalmaya devam eder; bu süre içinde marker
tekrar görülürse kaldığı yerden düzeltmeye devam eder. 4 saniyede
bulunamazsa `PLND_STRICT` (varsayılan 1 = "Retry Landing") devreye girip
son bilinen konuma doğru tekrar dener. Bu davranış `test_hedef_kaybi_kurtarma.py`
ile ampirik olarak da doğrulandı (8 saniyelik tam görüş kaybında bile savrulma
yok, final sapma yine 0.03m).

## Hızlı başlangıç

### Ön koşullar (bu repo'nun DIŞINDA, makinende hazır olması gereken şeyler)

- ArduPilot SITL derlenmiş (`~/ardupilot`)
- `ardupilot_gazebo` plugin'i derlenmiş (`~/ardupilot_gazebo/build/libArduPilotPlugin.so`)
- ROS 2 Humble + Gazebo Classic 11 + `gazebo_ros_pkgs`
- **Özel Gazebo modelleri (bu proje klasöründe değil, ayrıca kurulmalı):**
  - `~/ardupilot_gazebo/models/aruco_landing_pad/` (büyük marker, ID 0)
  - `~/ardupilot_gazebo/models/aruco_landing_pad_small/` (küçük marker, ID 1)
  - `~/.gazebo/models/gimbal_small_2d/model.sdf` -- kamera ROS plugin'i ve FOV ayarı eklenmiş hali
  - `~/ardupilot_gazebo/models/iris_with_ardupilot/model.sdf` -- rüzgar/gust testleri için `gazebo_ros_force` plugin'i eklenmiş hali
  - `~/ardupilot_gazebo/worlds/iris_arducopter_runway.world` -- marker `<include>`'ları eklenmiş hali

  Bu dosyalar olmadan drone kalkar ama kamera hiçbir şey göremez.

### Her simülasyon oturumunda sırayla

```bash
# Terminal 1 -- Gazebo (görsel olarak izlemek istersen)
./start_gazebo.sh

# Terminal 2 -- ArduPilot SITL
./start_sitl.sh

# Terminal 3 -- Vizyon modülü (bunu SITL tamamen ayağa kalktıktan SONRA başlat)
source /opt/ros/humble/setup.bash
python3 kamera_dinleyici.py

# Bir kereliğine (parametreler EEPROM'da kalıcı, tekrar gerekmez)
python3 plnd_ayarla.py
python3 geofence_ayarla.py
```

## Konfigürasyon (`config.json`)

| Alan | Anlamı |
|---|---|
| `kamera.horizontal_fov_rad` | Kameranın yatay görüş açısı (radyan). Pinhole kamera matrisi bundan türetilir. |
| `kamera.genislik` / `yukseklik` | Görüntü çözünürlüğü (piksel). |
| `kamera.topic` | Kamera görüntüsünün geldiği ROS2 topic'i. |
| `aruco.sozluk` | OpenCV ArUco sözlüğü (örn. `DICT_6X6_250`). |
| `aruco.oncelikli_id_listesi` | Birden fazla marker görünürse hangisi tercih edilir (sırayla denenir). |
| `aruco.marker_boyutlari_m` | Her marker ID'sinin gerçek kenar uzunluğu (metre) -- `solvePnP` doğruluğu buna bağlı. |
| `mavlink.baglanti_adresi` | Uçuş kontrolcüsüne DroneKit bağlantı adresi. **`start_sitl.sh`'ın ikinci `--out` portuyla eşleşmeli.** |
| `mavlink.gonderim_hizi_hz` | `LANDING_TARGET` gönderim frekansı. |
| `mavlink.tespit_gecerlilik_sn` | Bu süreden eski bir tespit "bayat" sayılır, gönderim durur. |
| `kalibrasyon.x_isareti` / `y_isareti` | Açı hesabında işaret çevirici (kamera ters monteliyse -1 yapılır; şu an ikisi de 1). |

## ArduPilot tarafı parametreleri

| Parametre | Bu projede | Anlamı |
|---|---|---|
| `PLND_ENABLED` | 1 | Hassas iniş açık/kapalı. |
| `PLND_TYPE` | 1 | Hedef kaynağı = MAVLink (bizim gönderdiğimiz mesaj). |
| `PLND_XY_DIST_MAX` | 2.5 (varsayılan) | Hedef bu mesafeden uzaksa iniş düzeltmesi devreye girmez. |
| `PLND_STRICT` | 1 (varsayılan) | Hedef kaybolursa: 0=dikey in, **1=tekrar dene**, 2=sadece askıda kal. |
| `PLND_TIMEOUT` | 4 sn (varsayılan) | Hedef kaybolduktan sonra tekrar denemeden önce beklenen süre. |
| `FENCE_ENABLE` | 1 | Geofence açık. |
| `FENCE_TYPE` | 3 | Max irtifa + dairesel sınır. |
| `FENCE_RADIUS` / `FENCE_ALT_MAX` | 150m / 30m | **Placeholder** -- gerçek görev menzil/irtifasına göre güncellenmeli. |

## Test paketi

| Dosya | Ne kanıtlıyor | Sonuç |
|---|---|---|
| `test_aruco_tespit.py` | Tespit + `solvePnP` mantığı, sentetik görüntülerle izole test (pytest, 11 test). | `python3 -m pytest test_aruco_tespit.py -v` -- hepsi geçer |
| `test_hassas_inis.py` | Farklı GPS ofsetlerinde (1.5/3.0/4.5m) gerçek iniş sapması. | 2-3 cm sapma |
| `test_zorlu_arucosuz.py` | Zorlu koşulda (2m ofset + gerçek 4N rüzgar hamlesi) hassas iniş **kapalıyken** ne olur. | ~2.0 m sapma (düzeltme yok) |
| `test_zorlu_arucolu.py` | Aynı zorlu koşulda hassas iniş **açıkken** ne olur. | ~0.03 m sapma |
| `test_hedef_kaybi_kurtarma.py` | Kamera inişin ortasında 8 saniyeliğine kasıtlı olarak kör edilirse ne olur. | Savrulma yok, ~0.03 m sapma |

`test_zorlu_*` ve `test_hedef_kaybi_kurtarma.py` gzclient açıkken görsel olarak
izlenebilir; her biri kendi başlarken drone'u otomatik olarak pedin üstüne
(`0,0`) konumlandırır, elle müdahale gerekmez.

## Bilinen sınırlamalar

- **Donanım henüz belli değil.** Tüm testler SITL + Gazebo'da; gerçek bir
  Raspberry Pi / companion computer üzerinde hiç çalıştırılmadı. Kameranın
  gerçek dünyada FOV/çözünürlük/gecikme farklı olabilir, `config.json`
  değerleri yeniden kalibre edilmeli.
- **`SIM_WIND_*` parametreleri `gazebo-iris` modunda fiziği etkilemiyor**
  (ArduPilot-Gazebo köprüsü rüzgar verisi taşımıyor). Gerçekçi rüzgar/gust
  testleri bu yüzden `/iris/wind_force` topic'ine gerçek fiziksel kuvvet
  yayınlayan bir Gazebo plugin'i (`gazebo_ros_force`) üzerinden yapılıyor.
- Tek kamera, tek marker deseni (`DICT_6X6_250`) test edildi; farklı ışık/gölge
  koşulları, gerçek kamera gürültüsü, hareketli/eğik pedler test kapsamı dışında.
- `FENCE_RADIUS` / `FENCE_ALT_MAX` gerçek görev profiline göre ayarlanmalı.

## Sorun giderme

- **SITL'i yeniden başlattıktan sonra hassas iniş çalışmıyor, kamera loglarında
  marker görünüyor ama iniş düzeltmiyor:** `kamera_dinleyici.py`'yi de yeniden
  başlat. Onun DroneKit bağlantısı eski (artık ölü) SITL sürecine bağlı kalır;
  ROS/kamera tarafı çalışmaya devam ettiği için fark etmesi zor ama
  `LANDING_TARGET` sessizce gönderilmeyi durdurur. **Bu oturumda tespit edip
  düzelttiğimiz en sinsi hataydı.**
- **`reset_sim.sh` KULLANMA.** İçindeki `gz world -w default -r` komutu
  SITL bağlantısını güvenilmez şekilde bozuyor. Temiz bir durum için Gazebo +
  SITL'i tamamen kapatıp yeniden başlatmak daha güvenilir.
- **Drone arm olmuyor, "Need Position Estimate":** EKF/GPS henüz oturmamıştır,
  birkaç saniye bekleyip tekrar dene (test dosyalarındaki arm döngüsü bunu
  zaten otomatik dener).
- **`libArduPilotPlugin.so` yüklenemiyor:** `GAZEBO_PLUGIN_PATH`'e
  `~/ardupilot_gazebo/build` eklenmemiş demektir; ROS+Gazebo ortamını
  kaynakladıktan (`source`) SONRA bu yolu **ekle** (üzerine yazma, yoksa
  kamera/gimbal plugin'leri kırılır).
- **İki ayrı bağlantı (kamera_dinleyici + test script) aynı porta çakışıyor:**
  `start_sitl.sh` bu yüzden iki `--out` portu açıyor (14550 test/interaktif,
  14551 kamera_dinleyici). Yeni bir DroneKit istemcisi eklersen üçüncü bir
  port daha gerekir.
