#!/bin/sh
# SPDX-FileCopyrightText: 2026 Stephen Cox
# SPDX-License-Identifier: Apache-2.0
# Upload firmware to the camera over the network (POST /api/ota).
# Usage: tools/ota_upload.sh <camera-ip> [image.bin]
# Set OTA_TOKEN in the environment if CONFIG_OTA_TOKEN is set in the firmware.
# The board reboots into the new image; if that image crashes or resets within
# CONFIG_OTA_HEALTHY_AFTER_S seconds, the bootloader returns to the old one;
# the script waits for that outcome and exits 1 on a rollback.
set -e
HOST="${1:?usage: $0 <camera-ip> [image.bin]}"
BIN="${2:-build/rtsp_camera.bin}"
[ -f "$BIN" ] || { echo "no image at $BIN (run idf.py build)"; exit 1; }

echo "Uploading $BIN ($(wc -c < "$BIN") bytes) to $HOST"
REPLY=$(curl --fail-with-body -sS -X POST \
     -H "Content-Type: application/octet-stream" \
     ${OTA_TOKEN:+-H "X-OTA-Token: $OTA_TOKEN"} \
     --data-binary "@$BIN" "http://$HOST/api/ota") || { echo "$REPLY"; exit 1; }
echo "$REPLY"
SLOT=$(echo "$REPLY" | sed -n 's/.*"partition":"\([^"]*\)".*/\1/p')

# The board reboots about 1 s after replying. The new image then runs on
# probation; if it resets before being confirmed, the bootloader goes back
# to the old one. So wait for the outcome, not just for the first answer.
echo "Waiting for the new image to be confirmed..."
sleep 3
for i in $(seq 1 90); do
    if INFO=$(curl -s -m 2 "http://$HOST/api/ota"); then
        case "$INFO" in
        *"\"running\":\"$SLOT\",\"state\":\"valid\""*)
            echo "$INFO"
            echo "updated: running the new image from $SLOT"
            exit 0 ;;
        *"\"running\":\"$SLOT\""*)
            ;;   # on probation
        *)
            echo "$INFO"
            echo "ROLLED BACK: the new image in $SLOT reset before it was confirmed;"
            echo "the camera is running its previous image. See /api/log, then retry."
            exit 1 ;;
        esac
    fi
    sleep 2
done
echo "no outcome within 3 minutes"
exit 1
