#!/bin/bash
# Turns the laptop's Wi-Fi into a 2.4 GHz hotspot for the robot, with the name and password
# saved by flash.sh. The laptop has no Wi-Fi internet while it is on.
#   bash hotspot.sh          start            bash hotspot.sh off      back to normal Wi-Fi
[ "$1" = off ] && { nmcli con down RobotHotspot; exit; }
f="$(dirname "$(readlink -f "$0")")/src/humanoid_hardware/firmware/esp32cam_stream/wifi_secrets.h"
[ -f "$f" ] || { echo "First run:  bash flash.sh wifi   and choose a new name and password (8 letters or more)"; exit 1; }
value() { sed -n "s/^#define $1 \"\(.*\)\"$/\1/p" "$f" | sed 's/\\\(.\)/\1/g'; }
iface="$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')"
nmcli dev wifi hotspot ifname "$iface" con-name RobotHotspot ssid "$(value WIFI_NAME)" password "$(value WIFI_PASSWORD)" band bg
