# esphome-mjpeg-tft

ESPHome external component that streams an MJPEG camera feed (HTTP `multipart/x-mixed-replace`, e.g. from motion/MotionPlus) directly onto an ILI9488 SPI display. URLs that return single JPEG images (e.g. Hikvision `/ISAPI/Streaming/channels/102/picture`, Home Assistant `/api/camera_proxy/...`) are polled as fast as the camera answers.

Frames are decoded block by block with [JPEGDEC](https://github.com/bitbank2/JPEGDEC) and sent to the display via SPI DMA while the next block is decoded. There is no framebuffer, so a plain ESP32 without PSRAM is enough. Network, decoding and drawing run in their own FreeRTOS task and never block the ESPHome main loop.

## Usage

```yaml
external_components:
  - source: github://pfisterer/esphome-mjpeg-tft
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

- Only plain `http://` is supported. The component requests HTTP/1.0 so the server does not use chunked transfer encoding.
- The frame rate is often limited by the camera: motion defaults to `stream_maxrate 1`.
- Tested with ESP32 (ESP-IDF framework) and ILI9488 (18 bit colour over SPI).

## License

[Apache License 2.0](LICENSE)
