"""
Tek seferlik kurulum: SITL'de temel bir geofence (uçuş sınırı) açar.

Şu ana kadarki tüm testler "drone pedin üstünde/yakınında" senaryosuydu --
gerçek bir teslimat görevinde drone evden uzaklaşıp geri dönüyor, yani
navigasyon tarafında bir hata (GPS sıçraması, kaçak waypoint, vs.) olursa
drone'u sonsuza kadar uzaklaşmaktan/kaybolmaktan koruyacak bir alt sınır yok.
AC_Fence (libraries/AC_Fence/AC_Fence.cpp) bunu ArduPilot'ta hazır sağlıyor,
bizim iş sadece parametreleri ayarlamak.

Kurulan sınırlar:
  - FENCE_TYPE = 3  -> bit 1 (ALT_MAX) + bit 2 (CIRCLE) birlikte
  - Dairesel sınır, HOME merkezli (poligon değil -- poligon için ayrıca
    mission-protokolü ile nokta yüklemek gerekir, bu script'in kapsamı dışında)
  - FENCE_ACTION = 1 (RTL or Land) -- sınır ihlalinde eve dönmeyi dener

ÖNEMLİ: FENCE_RADIUS ve FENCE_ALT_MAX burada SİMÜLASYON/PLACEHOLDER
değerleridir (150m / 30m). Gerçek teslimat görevine geçmeden önce bunlar
gerçek görev menziline ve irtifasına göre yeniden ayarlanmalı -- bu script
o kararı vermiyor, sadece mekanizmayı hazır hale getiriyor.
"""

from dronekit import connect

FENCE_RADIUS_M = 150.0   # PLACEHOLDER -- gerçek görev menziline göre ayarlanmalı
FENCE_ALT_MAX_M = 30.0   # PLACEHOLDER -- gerçek operasyon irtifasına göre ayarlanmalı

iha = connect("udp:127.0.0.1:14550", wait_ready=True)

print("Önce:", "FENCE_ENABLE =", iha.parameters['FENCE_ENABLE'],
      "FENCE_TYPE =", iha.parameters['FENCE_TYPE'])

iha.parameters['FENCE_TYPE'] = 3        # ALT_MAX(1) + CIRCLE(2)
iha.parameters['FENCE_ACTION'] = 1      # RTL or Land
iha.parameters['FENCE_RADIUS'] = FENCE_RADIUS_M
iha.parameters['FENCE_ALT_MAX'] = FENCE_ALT_MAX_M
iha.parameters['FENCE_ENABLE'] = 1

print("Sonra:", "FENCE_ENABLE =", iha.parameters['FENCE_ENABLE'],
      "FENCE_TYPE =", iha.parameters['FENCE_TYPE'],
      "FENCE_ACTION =", iha.parameters['FENCE_ACTION'],
      "FENCE_RADIUS =", iha.parameters['FENCE_RADIUS'],
      "FENCE_ALT_MAX =", iha.parameters['FENCE_ALT_MAX'])
print(f"\nUYARI: RADIUS={FENCE_RADIUS_M}m ve ALT_MAX={FENCE_ALT_MAX_M}m simülasyon "
      f"placeholder değerleridir, gerçek görev menzil/irtifasına göre güncellenmeli.")

iha.close()
