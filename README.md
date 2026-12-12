# esphome-mjpeg-tft

ESPHome external component that shows a camera feed directly on an ILI9488 SPI display. Supported sources:

- `rtsp://` streams with MJPEG video (RTP/JPEG, RFC 2435), e.g. a Hikvision sub-stream set to MJPEG: `rtsp://camera/Streaming/Channels/102`. RTP is received interleaved over the RTSP TCP connection; basic and digest authentication are supported.
- HTTP MJPEG streams (`multipart/x-mixed-replace`), e.g. motion/MotionPlus.
- HTTP URLs returning single JPEG images (e.g. Hikvision `/ISAPI/Streaming/channels/102/picture`, Home Assistant `/api/camera_proxy/...`), polled as fast as the camera answers.

H.264/H.265 streams are not supported; the ESP32 cannot decode them.

Frames are decoded block by block with [JPEGDEC](https://github.com/bitbank2/JPEGDEC) and sent to the display via SPI DMA while the next block is decoded. There is no framebuffer, so a plain ESP32 without PSRAM is enough. Buffers (about 70 KB with the default `max_frame_size`) are only allocated while the camera is shown. Network, decoding and drawing run in their own FreeRTOS task and never block the ESPHome main loop.

The display hangs on an ESPHome `spi:` bus. It can be shared with an ESPHome display component, e.g. to show an LVGL dashboard the rest of the time (see below).

## Usage

```yaml
external_components:
  - source: github://pfisterer/esphome-mjpeg-tft@v2.0.0
    components: [mjpeg_tft]

spi:
  clk_pin: GPIO18
  mosi_pin: GPIO23
  interface: hardware        # required: the component queues its own DMA transfers on this bus

mjpeg_tft:
  id: cam
  url: http://camera.local:8080/0/mjpg/substream
  username: admin            # optional, HTTP basic auth
  password: !secret cam_password
  # bearer_token: !secret ha_token   # alternative to username/password, e.g. for Home Assistant
  cs_pin: GPIO15
  dc_pin: GPIO2
  reset_pin: GPIO4           # optional
  data_rate: 40MHz           # default 40MHz
  rotation: 90               # 0, 90, 180, 270
  scale: 1                   # 1, 2, 4, 8 (JPEG is downscaled by this factor)
  crop_x: center             # left, center, right: visible part of a picture wider than the screen
  crop_y: center             # top, center, bottom
  color_order: rgb           # bgr if red and blue are swapped
  init_display: true         # false if another display component owns the panel, see below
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

The picture is centred on the screen and cropped if it is larger. The stream is only open between `mjpeg_tft.start` and `mjpeg_tft.stop`; on stop the screen is cleared. A complete example (LVGL clock, camera on a doorbell event via MQTT, Home Assistant buttons) is in [`example/doorcam-display.yaml`](example/doorcam-display.yaml).

## Sharing the display with LVGL

Let an ESPHome display component (e.g. `mipi_spi`, model `ILI9488_A`) own the panel and draw an LVGL dashboard; pause LVGL while the camera is shown:

```yaml
display:
  - platform: mipi_spi
    id: tft
    model: ILI9488_A
    cs_pin: {number: GPIO15, allow_other_uses: true}
    dc_pin: {number: GPIO2, allow_other_uses: true}
    reset_pin: GPIO4
    dimensions: {width: 480, height: 320}
    transform: {swap_xy: true, mirror_x: false, mirror_y: false}   # landscape, in hardware
    auto_clear_enabled: false
    update_interval: never

lvgl:
  displays: tft
  buffer_size: 10%

mjpeg_tft:
  id: cam
  url: rtsp://camera/Streaming/Channels/102
  cs_pin: {number: GPIO15, allow_other_uses: true}
  dc_pin: {number: GPIO2, allow_other_uses: true}
  init_display: false        # neither reset nor re-orient the panel, keep its MADCTL
  color_order: bgr           # match the display component (its log shows "Color order")
  rotation: 90               # only selects 480x320 vs 320x480 here

script:
  - id: show_camera
    mode: restart
    then:
      - lvgl.pause:
      - mjpeg_tft.start: cam
      - delay: 60s
      - mjpeg_tft.stop: cam   # returns once no camera pixel is drawn any more
      - lvgl.resume:
      - lvgl.widget.redraw:
```

The component adds its own device to the bus and locks the bus only while drawing a frame. With `init_display: false` the screen is not cleared on stop; LVGL redraws it.

## Notes

- Only plain `http://` and `rtsp://` are supported (no TLS). HTTP requests use HTTP/1.0 so the server does not use chunked transfer encoding.
- Decoding and drawing a 640x360 frame takes about 140 ms on an ESP32, so about 5 fps is the ceiling. Limit the camera to what the ESP32 can show (e.g. 4 fps).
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
        CONFIG_LWIP_TCP_TMR_INTERVAL: "50"   # send delayed ACKs sooner; with a Linux server (e.g. go2rtc) the stream otherwise stalls at ~2 fps
  wifi:
    power_save_mode: none
  ```

  and keep `max_frame_size` small (e.g. `49152`) to leave RAM for it. Single images with a `Content-Length` are decoded straight from the socket and may be larger than `max_frame_size`.
- The frame rate is often limited by the camera: motion defaults to `stream_maxrate 1`.
- If the camera's own MJPEG encoder is unreliable, let [go2rtc](https://github.com/AlexxIT/go2rtc) transcode its H.264 stream, e.g. `einfahrt: ffmpeg:rtsp://user:pass@camera/Streaming/Channels/102#video=mjpeg#width=640#height=360#raw=-r 4`, and use `url: http://go2rtc-host:1984/api/stream.mjpeg?src=einfahrt`.
- Tested with ESP32 (ESP-IDF framework) and ILI9488 (18 bit colour over SPI).

## License

[Apache License 2.0](LICENSE)
