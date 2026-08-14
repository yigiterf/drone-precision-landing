#!/bin/bash
# ArduCopter SITL'i, Gazebo'daki iris modeline bağlanacak şekilde başlatır.
# Önce start_gazebo.sh'ın ayrı bir terminalde çalışıyor olması gerekir.
#
# --out=udp:127.0.0.1:14550 : DroneKit script'lerinin bağlanacağı sabit port.
# Bunu açıkça belirtiyoruz ki sim_vehicle.py'nin varsayılan portları
# sürüm farkıyla değişse bile script'lerimiz hep aynı adrese bağlansın.

cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -f gazebo-iris --console --map --out=udp:127.0.0.1:14550
