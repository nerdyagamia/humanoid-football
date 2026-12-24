#!/bin/bash
# Puts the programs on the two ESP32s over USB. Plug in ONE board at a time.
#   bash flash.sh camera          ESP32-CAM on its ESP32-CAM-MB base
#   bash flash.sh servos          servo ESP32, used through the USB cable
#   bash flash.sh servos wifi     servo ESP32, used over Wi-Fi
#   bash flash.sh wifi            change the saved Wi-Fi name and password
#   bash flash.sh check           only compile everything
cd "$(dirname "$(readlink -f "$0")")/src/humanoid_hardware/firmware" || exit 1
stop() { echo; echo "STOPPED: $1"; exit 1; }
cli="$(command -v arduino-cli || echo "$HOME/.local/bin/arduino-cli")"
[ -x "$cli" ] || stop "arduino-cli is not installed."

secrets() {                                    # same network for both boards
  echo "The Wi-Fi that the laptop is on too. It must be 2.4 GHz."
  read -rp "Wi-Fi name: " name; read -rsp "Password: " password; echo
  [ -n "$name" ] || stop "no name given."
  esc() { printf '%s' "$1" | sed 's/[\\"]/\\&/g'; }
  for d in esp32cam_stream humanoid_servos; do
    ( umask 077; printf '#pragma once\n#define WIFI_NAME "%s"\n#define WIFI_PASSWORD "%s"\n' \
        "$(esc "$name")" "$(esc "$password")" > "$d/wifi_secrets.h" )
  done
}
build() {                                      # sketch, board, extra flags
  echo "== compiling $1"
  "$cli" compile --fqbn "$2" --build-property "compiler.cpp.extra_flags=$3" "$1" || stop "$1 did not compile."
}
upload() {
  shopt -s nullglob; ports=(/dev/ttyUSB* /dev/ttyACM*)
  [ ${#ports[@]} -gt 0 ] || stop "no board found. Use a USB cable that carries data."
  [ ${#ports[@]} -eq 1 ] || stop "more than one board is plugged in (${ports[*]}). Leave only the one to flash."
  [ -w "${ports[0]}" ] || stop "no permission for ${ports[0]}. Log out and in again after joining the dialout group."
  echo "== uploading to ${ports[0]}   (stuck at Connecting? hold the board's BOOT or IO0 button)"
  "$cli" upload --fqbn "$2" -p "${ports[0]}" "$1" || stop "the upload failed."
}
CAM=esp32:esp32:esp32cam SERVO=esp32:esp32:esp32
case "$1" in
  wifi) secrets; echo "Saved. Flash the boards again." ;;
  camera)
    [ -f esp32cam_stream/wifi_secrets.h ] || secrets
    build esp32cam_stream $CAM ""; upload esp32cam_stream $CAM
    echo "DONE. Leave the camera's cable in the laptop: the video comes over it." ;;
  servos)
    wifi=0; [ "$2" = wifi ] && wifi=1
    [ $wifi = 0 ] || [ -f humanoid_servos/wifi_secrets.h ] || secrets
    build humanoid_servos $SERVO "-DUSE_WIFI=$wifi"; upload humanoid_servos $SERVO
    echo "DONE." ;;
  check)
    tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
    cp -r esp32cam_stream humanoid_servos "$tmp/"; cd "$tmp" || exit 1
    for d in esp32cam_stream humanoid_servos; do printf '#define WIFI_NAME "x"\n#define WIFI_PASSWORD "x"\n' > $d/wifi_secrets.h; done
    mkdir w; cp -r humanoid_servos w/           # its own copy, so that all three build at once
    (build esp32cam_stream $CAM "") & a=$!; (build humanoid_servos $SERVO "-DUSE_WIFI=0") & b=$!
    (build w/humanoid_servos $SERVO "-DUSE_WIFI=1") & c=$!
    wait $a && wait $b && wait $c || stop "see above."
    echo "Everything compiles." ;;
  *) echo "use: bash flash.sh camera | servos | servos wifi | wifi | check"; exit 1 ;;
esac
