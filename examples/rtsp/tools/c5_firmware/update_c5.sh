#!/bin/sh
# SPDX-FileCopyrightText: 2026 Stephen Cox
# SPDX-License-Identifier: Apache-2.0
#
# Build the ESP-Hosted firmware for the board's ESP32-C5 from the esp_hosted
# component this project uses (managed_components/), so that both sides run
# the same version, and optionally install it.
#
# Usage: tools/c5_firmware/update_c5.sh [-p serial-port] [camera-ip]
#   camera-ip  upload over the network; the camera writes it to the C5 over
#              SDIO (the C5 must already run an ESP-Hosted 2.x firmware)
#   -p         flash bootloader, partition table and app over the serial port,
#              with the board's slide switch down (C5)
#   With neither it only builds build/esp32c5_slave/network_adapter.bin.
# Run from the project directory, with the ESP-IDF environment exported and
# after a first build (which downloads the component).
set -e
PORT=
while getopts p: opt; do
    case $opt in
    p) PORT=$OPTARG ;;
    *) exit 2 ;;
    esac
done
shift $((OPTIND - 1))
HOST="$1"
SRC=managed_components/espressif__esp_hosted
OUT=build/esp32c5_slave
[ -d "$SRC/slave" ] || { echo "run 'idf.py build' first ($SRC missing)"; exit 1; }
VER=$(sed -n 's/^#define PROJECT_VERSION_\(MAJOR\|MINOR\|PATCH\)_1 \([0-9]*\).*/\2/p' \
      "$SRC/slave/main/esp_hosted_coprocessor_fw_ver.h" | paste -sd.)
echo "ESP-Hosted $VER for esp32c5"
rm -rf "$OUT" && mkdir -p "$OUT"
cp -r "$SRC" "$OUT/esp_hosted"
( cd "$OUT/esp_hosted/slave" && idf.py -B build set-target esp32c5 && idf.py -B build build ) \
    > "$OUT/build.log" 2>&1 || { tail -n 40 "$OUT/build.log"; echo "BUILD FAILED, see $OUT/build.log"; exit 1; }
cp "$OUT/esp_hosted/slave/build/network_adapter.bin" "$OUT/network_adapter.bin"
ls -l "$OUT/network_adapter.bin"

if [ -n "$PORT" ]; then
    echo "Flashing the ESP32-C5 over $PORT..."
    ( cd "$OUT/esp_hosted/slave" && idf.py -B build -p "$PORT" erase-otadata flash )
    exit 0
fi
[ -n "$HOST" ] || exit 0

echo "Uploading to $HOST (the camera restarts when the C5 is done)..."
curl -sf -X POST --data-binary @"$OUT/network_adapter.bin" \
     -H "Content-Type: application/octet-stream" "http://$HOST/api/wifi/c5_firmware" >/dev/null
while :; do
    sleep 3
    S=$(curl -s -m 3 "http://$HOST/api/wifi" | python3 -c \
        "import sys,json;w=json.load(sys.stdin)['wifi'];print(w['c5_update'],w['c5_update_pct'])" 2>/dev/null) || S=""
    echo "  ${S:-restarting}"
    case "$S" in ""|done*) break;; updating*) ;; *) echo "FAILED: $S"; exit 1;; esac
done
for i in $(seq 1 40); do
    sleep 3
    V=$(curl -s -m 3 "http://$HOST/api/wifi" | python3 -c \
        "import sys,json;print(json.load(sys.stdin)['wifi']['coprocessor_fw'])" 2>/dev/null) || V=""
    [ -n "$V" ] && break
done
echo "The C5 reports ESP-Hosted firmware: ${V:-unknown (Wi-Fi not started yet?)}"
[ "$V" = "$VER" ]
