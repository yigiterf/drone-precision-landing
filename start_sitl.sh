#!/bin/bash
# ArduCopter SITL'i, Gazebo'daki iris modeline bağlanacak şekilde başlatır.
# Önce start_gazebo.sh'ın ayrı bir terminalde çalışıyor olması gerekir.
#
# İki ayrı çıkış portu: her DroneKit bağlantısı KENDİ portuna bağlanmalı.
# Aynı porta iki ayrı connect() çağrısı MAVLink paketlerini böler/çalar,
# ikisinden biri "heartbeat yok" diye çöker (bunu canlı yaşadık).
#   14550 -> hareket_kontrolu.py / 01_takeoff_goto.py (interaktif/test)
#   14551 -> kamera_dinleyici.py (görüntü işleme + LANDING_TARGET)

cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -f gazebo-iris --console --map \
	--out=udp:127.0.0.1:14550 \
	--out=udp:127.0.0.1:14551
