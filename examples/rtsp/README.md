# RTSP 网络摄像头

[English](README_EN.md) | 简体中文

本示例将 OSPTEK ESP32-P4C5 开发板和 SC2336 摄像头模组变成一台网络摄像头：通过 RTSP
输出带声音的 1080p H.264 视频，提供网页控制界面，并支持通过网络更新固件。可配合 VLC、
ffmpeg、Frigate、Scrypted（HomeKit Secure Video）等 RTSP 客户端使用。

| 功能 | 说明 |
|---|---|
| 视频 | 1920 x 1080，15 fps，由 ESP32-P4 硬件编码器输出 H.264，每秒一个关键帧 |
| 声音 | 板载麦克风，经 ES8311 采集，16 kHz 单声道 |
| RTSP | 每路视频流最多 4 个客户端同时观看，支持 UDP 和 TCP |
| 网络 | 通过 ESP32-C5 使用 Wi-Fi，或通过 PoE 以太网转接板使用以太网。两者都可用时优先使用以太网，拔掉网线后自动切换到 Wi-Fi |
| 画面 | 自动曝光和自动白平衡，内置灯光和日光预设，可随光线自动切换 |
| USB 摄像头 | 将支持 H.264 的 USB（UVC）摄像头插入 USB-A 口，即可作为第二路视频流 |
| 固件更新 | 通过网络更新；新固件崩溃时自动恢复到之前的固件 |

## 所需物品

- OSPTEK ESP32-P4C5 开发板
- SC2336 摄像头模组，接到正面的 24P MIPI-CSI 接口
- 外接天线，接到核心板的 IPEX 接口：不接天线时 Wi-Fi 信号太弱，无法传输视频
- 可选：PoE 以太网转接板 V1.2、USB 摄像头
- ESP-IDF **v6.1.1**
  （[安装说明](https://docs.espressif.com/projects/esp-idf/zh_CN/v6.1.1/esp32p4/get-started/)）

## 编译与烧录

1. **设置 Wi-Fi 网络**（使用 PoE 以太网转接板时可跳过）：

   ```sh
   cd examples/rtsp
   cp main/wifi_default.h.example main/wifi_default.h
   ```

   在 `main/wifi_default.h` 中填写网络名称和密码。Git 会忽略该文件。之后也可以在网页上
   更改网络。

2. **烧录 ESP32-C5**：如果 C5 中还没有 ESP-Hosted 固件，请按照[主 README](../../README.md)
   中的“C5 无线协处理器固件”一节操作。

3. **编译并烧录 ESP32-P4**。将拨动开关**往上拨到 P4**，用 USB 线连接调试口 Type-C：

   ```sh
   idf.py build
   idf.py -p /dev/ttyACM0 flash monitor      # Windows：-p COMx
   ```

启动日志的末尾会显示摄像头的各个地址：

```
app_main:   Main stream  : rtsp://192.168.1.50:554/stream
app_main:   USB camera   : rtsp://192.168.1.50:554/usb (when a UVC camera is plugged in)
app_main:   Web UI       : http://192.168.1.50:80/
```

## 观看视频

```sh
ffplay -rtsp_transport tcp rtsp://<ip>:554/stream
vlc --network-caching=200 --rtsp-tcp rtsp://<ip>:554/stream
```

Frigate 配置：

```yaml
cameras:
  esp32_p4:
    ffmpeg:
      inputs:
        - path: rtsp://<ip>:554/stream
          input_args: preset-rtsp-generic
          roles: [record, detect]
      output_args:
        record: preset-record-generic-audio-aac   # 音频为 PCM，而 MP4 需要 AAC
```

## 网页界面

在浏览器中打开 `http://<ip>/`（界面为英文）：

- **概览（Overview）**：视频流地址、网络状态和 Wi-Fi 设置。
- **SC2336 摄像头（SC2336 camera）**：实时曝光和白平衡、色彩矩阵、色调曲线、降噪、锐化和
  预设。修改会立即在视频中生效；保存后，重启也不会丢失。对焦评分可帮助镜头对焦：缓慢转动
  镜头，在评分最高处停下。
- **USB 摄像头（USB camera）**：摄像头状态及其自带的控制项。

**概览（Overview）**

<p align="center"><img alt="概览页面：视频流、网络和摄像头状态" src="./images/web-overview.png" width="800" /></p>

**SC2336 摄像头（SC2336 camera）**

<p align="center"><img alt="SC2336 摄像头页面：预设、白平衡和图像处理" src="./images/web-camera.png" width="700" /></p>

网页使用 JSON API，您也可以直接调用；接口列表见
[`main/web_server.c`](main/web_server.c) 文件开头。例如：

```sh
curl http://<ip>/api/sensor                       # 曝光、增益、白平衡
curl http://<ip>/api/log                          # 最近的日志，无需串口线
curl -X POST -H 'Content-Type: application/json' \
     -d '{"action":"apply","name":"Outdoor Natural Light"}' http://<ip>/api/presets
```

> **安全提示：** 视频流、网页和固件更新功能均没有密码保护，请仅在可信的网络中使用。
> 在 menuconfig 中设置 `OTA_TOKEN` 后，更新固件时必须提供令牌。

## 通过网络更新固件

```sh
idf.py build
tools/ota_upload.sh <ip>
```

脚本会一直等到新固件运行满 30 秒。如果新固件在此之前崩溃，开发板会恢复到之前的固件，脚本
也会给出提示。

## 配置

视频、网络、USB 摄像头和引脚选项位于 `idf.py menuconfig` → **RTSP Camera Configuration**。
如需永久更改默认值，请编辑 `sdkconfig.defaults`，删除 `sdkconfig`，然后重新编译。

如果没有 PoE 以太网转接板，可关闭 `ETH_ENABLE`：Wi-Fi 会在开机后立即启动，GPIO 53 也可用于
使能扬声器功放（转接板的以太网会占用该引脚）。

曝光参数位于 [`main/cfg/sc2336_custom.json`](main/cfg/sc2336_custom.json)。其中的抗频闪频率
（`ac_freq`）为 50 Hz；在市电频率为 60 Hz 的地区，请改为 60。

## 工作原理

```
SC2336 ─MIPI CSI─► ISP ─► 采集 + H.264 编码 ─┐
ES8311 麦克风 ───────────────────────────────┴► 每个客户端一个队列和发送任务 ─► /stream
USB 摄像头（H.264）─► USB 主机 ─► 转发 ───────► 每个客户端一个队列和发送任务 ─► /usb
```

网速慢的客户端只会影响自己：队列满时，会直接跳到下一个关键帧。

| 文件 | 用途 |
|---|---|
| `main/app_main.c` | 启动顺序 |
| `main/camera_init.c` | 摄像头采集、白平衡、对焦评分 |
| `main/isp_tuning.c`、`main/presets.c` | 画面设置和预设 |
| `main/h264_encoder.c` | H.264 硬件编码器 |
| `main/rtsp_server.c` | RTSP 和 RTP |
| `main/audio_init.c` | ES8311 麦克风 |
| `main/usb_camera.c` | USB 摄像头 |
| `main/network.c`、`main/ethernet_init.c` | Wi-Fi 和以太网 |
| `main/web_server.c`、`main/www/` | JSON API 和网页 |
| `main/ota_update.c` | 固件更新和回滚 |
| `components/` | 两个带有少量补丁的乐鑫组件（[修改说明，英文](components/README.md)） |
| `tools/c5_firmware/` | 编译版本匹配的 ESP32-C5 固件（[使用说明，英文](tools/c5_firmware/README.md)） |

### 引脚

| 功能 | GPIO |
|---|---|
| I2C SCL / SDA（摄像头和 ES8311） | 8 / 7 |
| I2S MCLK / BCLK / WS / DOUT / DIN | 13 / 12 / 10 / 9 / 11 |
| ESP32-C5 SDIO CLK / CMD / D0–D3 / 复位 | 18 / 19 / 14–17 / 54 |
| PoE 以太网转接板 MDC / MDIO / PHY 复位 / 50 MHz 时钟 | 53 / 49 / 36 / 50 |
| PoE 以太网转接板 TX_EN / TXD0 / TXD1 / CRS_DV / RXD0 / RXD1 | 33 / 34 / 35 / 51 / 52 / 47 |

## 常见问题

| 问题 | 解决方法 |
|---|---|
| 网页提示未检测到摄像头 | 检查摄像头排线，然后重启。此时网页仍可查看日志和更新固件。 |
| 日志中出现 `co-processor did not answer` | ESP32-C5 中没有 ESP-Hosted 固件，请先烧录（见“编译与烧录”第 2 步）。 |
| Wi-Fi 已连接，但无法访问摄像头 | 在 `sdkconfig.defaults` 中设置 `CONFIG_ESP_HOSTED_SDIO_CLOCK_FREQ_KHZ=20000`。 |
| 通过 Wi-Fi 观看时视频卡顿 | 接好天线，并只用一个客户端观看；多个客户端同时观看时，建议使用以太网。 |
| 码率远高于 4 Mbit/s | 即使码率超出目标，编码器也不会让画质低于 `VIDEO_MAIN_QP_MAX`（默认 44）限定的水平。光线较暗时，传感器噪点占用的码率最多。调高该值可降低码率，调低该值可使画面更清晰。 |
| 烧录中途停止 | 降低烧录速度：`idf.py -p PORT -b 115200 flash`。 |
| 上电后第一次启动时会重启一次 | 该芯片版本的正常现象，第二次启动即恢复正常。 |
| 插入 USB 摄像头时开发板重启 | 供电电压瞬间下降：请将 USB-C 线直接连接到开发板，并使用质量可靠的 5 V 电源。 |

## 许可证

本示例采用 [Apache License 2.0](LICENSE) 许可证，与本仓库其他资料所用的许可证不同。
`components/` 中的组件来自乐鑫，同样采用 Apache 2.0 许可证，修改之处均已标注。
`main/cfg/sc2336_custom.json` 中的曝光参数和默认画面设置基于乐鑫为 SC2336 提供的参数。编译时
下载的组件适用各自的许可证，见 `managed_components/`。
