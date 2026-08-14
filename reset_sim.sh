#!/bin/bash
# Gazebo çalışırken, dünyayı (drone'un pozisyonu dahil) başlangıç durumuna
# sıfırlar. Gazebo penceresini kapatmana gerek yok.
#
# Kullanım: önce SITL terminalinde Ctrl+C ile sim_vehicle.py'yi durdur,
# bunu çalıştır, sonra start_sitl.sh'ı tekrar başlat.

gz world -w default -r
echo "Dünya sıfırlandı (zaman + model konumları)."
