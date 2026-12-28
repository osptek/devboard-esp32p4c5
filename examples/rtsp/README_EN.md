# RTSP network camera

English | [简体中文](README.md)

Turns the OSPTEK ESP32-P4C5 development board and an SC2336 camera module into a
network camera: 1080p H.264 video with sound over RTSP, a web page to control
it, and firmware updates over the network. It works with VLC, ffmpeg, Frigate,
Scrypted (HomeKit Secure Video) and other RTSP clients.

| Feature | Details |
|---|---|
| Video | 1920 x 1080 at 15 fps, H.264 from the ESP32-P4's hardware encoder, a keyframe every second |
| Sound | On-board microphone through the ES8311, 16 kHz mono |
| RTSP | Up to 4 viewers per stream, over UDP or TCP |
| Network | Wi-Fi through the ESP32-C5, or Ethernet with the PoE adapter. With both, Ethernet is used and Wi-Fi takes over when it is unplugged |
| Picture | Automatic exposure and white balance, with presets for lamp light and daylight that switch with the light |
| USB camera | A USB (UVC) camera that offers H.264, plugged into the USB-A port, becomes a second stream |
| Updates | Over the network, with automatic return to the previous firmware if the new one crashes |

## What you need

- OSPTEK ESP32-P4C5 development board
- SC2336 camera module, in the 24-pin MIPI-CSI connector on the front
- the external antenna on the module's IPEX connector: without it Wi-Fi is too
  weak for video
- optional: PoE Ethernet adapter V1.2, USB camera
- ESP-IDF **v6.1.1**
  ([installation](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32p4/get-started/))

## Build and flash

1. **Give the camera your Wi-Fi network** (skip this with the PoE adapter):

   ```sh
   cd examples/rtsp
   cp main/wifi_default.h.example main/wifi_default.h
   ```

   Put your network name and password in `main/wifi_default.h`. Git ignores
   that file. You can change the network later on the web page.

2. **Flash the ESP32-C5** if it does not have ESP-Hosted firmware yet: see
   "C5 Wireless Co-processor Firmware" in the [main README](../../README_EN.md).

3. **Build and flash the ESP32-P4.** Set the slide switch **up (P4)** and connect
   the debug Type-C port:

   ```sh
   idf.py build
   idf.py -p /dev/ttyACM0 flash monitor      # Windows: -p COMx
   ```

The log ends with the camera's addresses:

```
app_main:   Main stream  : rtsp://192.168.1.50:554/stream
app_main:   USB camera   : rtsp://192.168.1.50:554/usb (when a UVC camera is plugged in)
app_main:   Web UI       : http://192.168.1.50:80/
```

## Watch the stream

```sh
ffplay -rtsp_transport tcp rtsp://<ip>:554/stream
vlc --network-caching=200 --rtsp-tcp rtsp://<ip>:554/stream
```

For Frigate:

```yaml
cameras:
  esp32_p4:
    ffmpeg:
      inputs:
        - path: rtsp://<ip>:554/stream
          input_args: preset-rtsp-generic
          roles: [record, detect]
      output_args:
        record: preset-record-generic-audio-aac   # the sound is PCM; MP4 needs AAC
```

## Web page

Open `http://<ip>/`:

- **Overview:** stream addresses, network status and Wi-Fi settings.
- **SC2336 camera:** live exposure and white balance, colour matrix, tone curve,
  noise reduction, sharpening, and presets. Changes show in the video at once;
  save them to keep them after a restart. The focus score helps to focus the
  lens: turn it slowly and stop where the score peaks.
- **USB camera:** status and the camera's own controls.

**Overview**

<p align="center"><img alt="Overview page: streams, network and camera status" src="./images/web-overview.png" width="800" /></p>

**SC2336 camera**

<p align="center"><img alt="SC2336 camera page: presets, white balance and image processing" src="./images/web-camera.png" width="700" /></p>

The page uses a JSON API that you can call yourself; the endpoints are listed at
the top of [`main/web_server.c`](main/web_server.c). For example:

```sh
curl http://<ip>/api/sensor                       # exposure, gain, white balance
curl http://<ip>/api/log                          # recent log, without a serial cable
curl -X POST -H 'Content-Type: application/json' \
     -d '{"action":"apply","name":"Outdoor Natural Light"}' http://<ip>/api/presets
```

> **Security:** the streams, the web page and the update function have no
> password. Use the camera on a network you trust. `OTA_TOKEN` in menuconfig
> makes updates require a token.

## Update over the network

```sh
idf.py build
tools/ota_upload.sh <ip>
```

The script waits until the new firmware has run for 30 seconds. If it crashes
before that, the board returns to the previous firmware and the script says so.

## Configuration

`idf.py menuconfig` → **RTSP Camera Configuration** has the video, network, USB
camera and pin options. To change a default for good, edit
`sdkconfig.defaults`, delete `sdkconfig` and rebuild.

Set `ETH_ENABLE` to off for a board without the PoE adapter: Wi-Fi then starts
at once, and GPIO 53 is free to enable the speaker amplifier (the adapter uses
that pin for Ethernet).

Exposure is set up in [`main/cfg/sc2336_custom.json`](main/cfg/sc2336_custom.json).
Its anti-flicker frequency (`ac_freq`) is 50 Hz: change it to 60 where the mains
is 60 Hz.

## How it works

```
SC2336 ─MIPI CSI─► ISP ─► capture + H.264 encode ─┐
ES8311 microphone ────────────────────────────────┴► one queue and sender task per viewer ─► /stream
USB camera (H.264) ─► USB host ─► relay ───────────► one queue and sender task per viewer ─► /usb
```

A slow viewer only delays itself: when its queue fills up, it skips to the next
keyframe.

| File | Purpose |
|---|---|
| `main/app_main.c` | Start-up order |
| `main/camera_init.c` | Camera capture, white balance, focus score |
| `main/isp_tuning.c`, `main/presets.c` | Picture settings and presets |
| `main/h264_encoder.c` | Hardware H.264 encoder |
| `main/rtsp_server.c` | RTSP and RTP |
| `main/audio_init.c` | ES8311 microphone |
| `main/usb_camera.c` | USB camera |
| `main/network.c`, `main/ethernet_init.c` | Wi-Fi and Ethernet |
| `main/web_server.c`, `main/www/` | JSON API and web page |
| `main/ota_update.c` | Updates and rollback |
| `components/` | Two Espressif components with small patches ([why](components/README.md)) |
| `tools/c5_firmware/` | Builds matching ESP32-C5 firmware ([guide](tools/c5_firmware/README.md)) |

### Pins

| Function | GPIO |
|---|---|
| I2C SCL / SDA (camera and ES8311) | 8 / 7 |
| I2S MCLK / BCLK / WS / DOUT / DIN | 13 / 12 / 10 / 9 / 11 |
| ESP32-C5 SDIO CLK / CMD / D0–D3 / reset | 18 / 19 / 14–17 / 54 |
| PoE adapter MDC / MDIO / PHY reset / 50 MHz clock | 53 / 49 / 36 / 50 |
| PoE adapter TX_EN / TXD0 / TXD1 / CRS_DV / RXD0 / RXD1 | 33 / 34 / 35 / 51 / 52 / 47 |

## Troubleshooting

| Problem | What to do |
|---|---|
| The web page says the camera was not detected | Check the camera's ribbon cable, then restart. The page still offers the log and updates. |
| `co-processor did not answer` in the log | The ESP32-C5 has no ESP-Hosted firmware: flash it (step 2). |
| Wi-Fi connects but the camera cannot be reached | Set `CONFIG_ESP_HOSTED_SDIO_CLOCK_FREQ_KHZ=20000` in `sdkconfig.defaults`. |
| Video over Wi-Fi stutters | Fit the antenna and use one viewer; several viewers work best over Ethernet. |
| The bitrate is far above 4 Mbit/s | The encoder may not lower the quality beyond `VIDEO_MAIN_QP_MAX` (default 44), even to meet the target. Sensor noise in dim light needs the most bits. Raise the limit for a lower bitrate, or lower it for a sharper picture. |
| Flashing stops partway | Use a lower speed: `idf.py -p PORT -b 115200 flash`. |
| The first start after power-on resets once | Expected on this chip revision; the second start is normal. |
| The board restarts when a USB camera is plugged in | The supply voltage dips: use a direct USB-C cable and a good 5 V supply. |

## Licence

This example is licensed under the [Apache License 2.0](LICENSE), unlike the
documents in the rest of the repository. The components in `components/` are
Espressif's, also under Apache 2.0, with the changes marked. The exposure
settings in `main/cfg/sc2336_custom.json` and the default picture settings are
based on Espressif's for the SC2336. Components downloaded during the build have
their own licences, in `managed_components/`.
