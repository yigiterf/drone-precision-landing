#!/bin/bash
# Gazebo sunucusunu (gzserver) ve istemcisini (gzclient) ayrı ayrı başlatır.
# Ayrı başlatmak, tek 'gazebo' komutunun bazen kaçırdığı görsel senkronizasyon
# sorununu önlüyor (drone'un görünmemesi sorununu bu sayede çözmüştük).
# İstemci penceresini kapattığında sunucu da otomatik kapanır, arka planda
# takılı kalmaz.

WORLD=~/ardupilot_gazebo/worlds/iris_arducopter_runway.world

gzserver --verbose "$WORLD" &
GZSERVER_PID=$!

echo "gzserver başlatıldı (PID $GZSERVER_PID), istemci için 5 saniye bekleniyor..."
sleep 5

gzclient

echo "İstemci kapandı, sunucu da kapatılıyor..."
kill "$GZSERVER_PID" 2>/dev/null
