# esphome-mjpeg-tft

ESPHome external component that shows a camera feed directly on an ILI9488 SPI display. Supported sources:

- `rtsp://` streams with MJPEG video (RTP/JPEG, RFC 2435), e.g. a Hikvision sub-stream set to MJPEG: `rtsp://camera/Streaming/Channels/102`. RTP is received interleaved over the RTSP TCP connection; basic and digest authentication are supported.
- HTTP MJPEG streams (`multipart/x-mixed-replace`), e.g. motion/MotionPlus.
- HTTP URLs returning single JPEG images (e.g. Hikvision `/ISAPI/Streaming/channels/102/picture`, Home Assistant `/api/camera_proxy/...`), polled as fast as the camera answers.

H.264/H.265 streams are not supported; the ESP32 cannot decode them.

Frames are decoded block by block with [JPEGDEC](https://github.com/bitbank2/JPEGDEC) and sent to the display via SPI DMA while the next block is decoded. There is no framebuffer, so a plain ESP32 without PSRAM is enough. Network, decoding and drawing run in their own FreeRTOS task and never block the ESPHome main loop.

## Usage

```yaml
external_components:
  - source: github://pfisterer/esphome-mjpeg-tft@v1.1.0
    components: [mjpeg_tft]

mjpeg_tft:
  id: cam
  url: http://camera.local:8080/0/mjpg/substream
  username: admin            # optional, HTTP basic auth
  password: !secret cam_password
  # bearer_token: !secret ha_token   # alternative to username/password, e.g. for Home Assistant
  mosi_pin: GPIO23
  clk_pin: GPIO18
  cs_pin: GPIO15
  dc_pin: GPIO2
  reset_pin: GPIO4           # optional
  spi_frequency: 40MHz       # default 40MHz
  rotation: 90               # 0, 90, 180, 270
  scale: 1                   # 1, 2, 4, 8 (JPEG is downscaled by this factor)
  crop_x: center             # left, center, right: visible part of a picture wider than the screen
  crop_y: center             # top, center, bottom
  color_order: rgb           # bgr if red and blue are swapped
  # Optional: shown while `url` delivers no picture (e.g. the camera's MJPEG encoder hangs); `url` is retried every 30 s.
  fallback_url: http://camera/ISAPI/Streaming/channels/101/picture?videoResolutionWidth=1280&videoResolutionHeight=720
  fallback_scale: 2          # defaults to scale
  max_frame_size: 65536      # bytes of one compressed frame
  fps:
    name: Camera FPS         # optional sensor

script:
  - id: show_camera
    mode: restart
    then:
      - mjpeg_tft.start: cam
      - delay: 60s
      - mjpeg_tft.stop: cam
```

The picture is centred on the screen and cropped if it is larger. The stream is only open between `mjpeg_tft.start` and `mjpeg_tft.stop`; on stop the screen is cleared. A complete example (doorbell display triggered via MQTT, backlight, Home Assistant buttons) is in [`example/doorcam-display.yaml`](example/doorcam-display.yaml).

## Notes

- Only plain `http://` and `rtsp://` are supported (no TLS). HTTP requests use HTTP/1.0 so the server does not use chunked transfer encoding.
- Decoding and drawing a 640x360 frame takes about 160 ms on an ESP32, so about 5 fps is the ceiling. Limit the camera to what the ESP32 can show (e.g. 4 fps).
- For RTSP the TCP receive window must hold a whole frame while the previous one is decoded, otherwise the camera drops frames. With ~40 KB frames this works well:

  ```yaml
  esp32:
    framework:
      type: esp-idf
      sdkconfig_options:
        CONFIG_LWIP_TCP_WND_DEFAULT: "49152"
        CONFIG_LWIP_TCP_RECVMBOX_SIZE: "48"
        CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM: "64"
        CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM: "16"
        CONFIG_ESP_WIFI_RX_BA_WIN: "16"
  wifi:
    power_save_mode: none
  ```

  and keep `max_frame_size` small (e.g. `49152`) to leave RAM for it.
- The frame rate is often limited by the camera: motion defaults to `stream_maxrate 1`.
- Tested with ESP32 (ESP-IDF framework) and ILI9488 (18 bit colour over SPI).

## License

[Apache License 2.0](LICENSE)
