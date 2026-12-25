# ESP32-C5 co-processor firmware

The ESP32-P4 has no radio: Wi-Fi runs on the board's ESP32-C5, with Espressif's
[ESP-Hosted](https://github.com/espressif/esp-hosted-mcu) firmware, over SDIO.
This example uses ESP-Hosted **2.13.1** on the ESP32-P4.

The prebuilt image in this repository's [`firmware/`](../../../../firmware)
directory is 2.12.9. It is enough to get onto the network; the log warns about
the version difference. `update_c5.sh` builds the matching version. Run it
from the project directory (`examples/rtsp`) after a first `idf.py build`:

```sh
tools/c5_firmware/update_c5.sh                    # build only
tools/c5_firmware/update_c5.sh <camera-ip>        # and install it over the network
tools/c5_firmware/update_c5.sh -p /dev/ttyACM0    # or flash it over the serial port
```

- **Over the network:** the camera writes the image to the C5 over SDIO, then
  restarts. A failed transfer leaves the C5 on its current firmware. This needs
  a C5 that already runs ESP-Hosted 2.x.
- **Over the serial port:** needed when the C5 is blank or its firmware does not
  answer. Set the board's slide switch **down (C5)** first, and back up (P4)
  afterwards. If esptool cannot connect, hold BOOT while pressing RESET.
