#pragma once

#include <atomic>
#include <string>

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/spi/spi.h"

#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

struct jpeg_draw_tag;
struct jpeg_file_tag;
class JPEGDEC;

namespace esphome::mjpeg_tft {

// Streams an MJPEG feed (HTTP multipart/x-mixed-replace, single JPEG images polled over HTTP, or RTSP with RTP/JPEG payload per RFC 2435) and decodes each frame block by block straight onto an ILI9488 SPI display. No framebuffer: the only large buffer is one compressed JPEG frame, allocated only while streaming. Network, decoding and SPI run in a dedicated FreeRTOS task so the ESPHome main loop never blocks; SPI DMA transfers overlap with decoding. The display hangs on an ESPHome spi: bus and can be shared with an ESPHome display (e.g. for LVGL) that is paused while the camera is shown.
class MjpegTft : public PollingComponent,
                 public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW, spi::CLOCK_PHASE_LEADING, spi::DATA_RATE_40MHZ> {
 public:
  void set_url(const std::string &url) { this->url_ = url; }
  // Shown while the primary source delivers no pictures (e.g. a camera's MJPEG encoder hangs); the primary source is retried periodically.
  void set_fallback(const std::string &url, int scale) {
    this->fallback_url_ = url;
    this->fallback_scale_ = scale;
  }
  void set_credentials(const std::string &user, const std::string &pass);
  void set_bearer_token(const std::string &token) { this->auth_header_ = "Authorization: Bearer " + token + "\r\n"; }
  void set_dc_pin(GPIOPin *pin) { this->dc_pin_ = pin; }
  void set_reset_pin(GPIOPin *pin) { this->reset_pin_ = pin; }
  // false when another display component initializes and owns the panel: then the panel is neither reset nor cleared, only pixel format and orientation are set on each start.
  void set_init_display(bool init) { this->init_display_ = init; }
  void set_rotation(int degrees) { this->rotation_ = degrees; }
  void set_scale(int scale) {
    this->scale_ = scale;
    this->primary_scale_ = scale;
  }
  // 0 = left/top, 1 = center, 2 = right/bottom: which part of a picture larger than the screen stays visible
  void set_crop(int x, int y) {
    this->crop_x_ = x;
    this->crop_y_ = y;
  }
  void set_bgr(bool bgr) { this->bgr_ = bgr; }
  void set_max_frame_size(size_t size) { this->max_frame_size_ = size; }
  void set_fps_sensor(sensor::Sensor *sensor) { this->fps_sensor_ = sensor; }

  void setup() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  // Thread-safe; may be called from automations at any time. stop() returns once no more pixels are drawn, so another display component can take over right after it.
  void start();
  void stop();
  bool is_running() const { return this->wanted_.load(); }

 protected:
  // --- display ---
  bool init_spi_();
  void reset_display_();
  void configure_display_();
  bool allocate_();
  void release_();
  void begin_draw_();
  void end_draw_();
  void set_dc_(bool data);
  void write_command_(uint8_t cmd, const uint8_t *data = nullptr, size_t len = 0);
  void set_window_(int x0, int y0, int x1, int y1);
  void push_block_(int x, int y, int w, int h, const uint16_t *pixels, int stride);
  void fill_screen_(uint16_t color);
  void wait_dma_();
  static int jpeg_draw_cb_(jpeg_draw_tag *draw);
  static int32_t jpeg_read_cb_(jpeg_file_tag *file, uint8_t *buf, int32_t len);
  static int32_t jpeg_seek_cb_(jpeg_file_tag *file, int32_t pos);
  static void jpeg_close_cb_(void *handle) {}

  // --- network ---
  bool parse_url_(const std::string &url);
  void use_source_(bool fallback);
  bool fall_back_();
  bool connect_();
  void disconnect_();
  int fill_rx_();
  int read_byte_();
  bool read_line_(char *buf, size_t size);
  bool read_exact_(uint8_t *dst, size_t len);
  bool skip_bytes_(size_t len);
  int read_frame_();
  int read_single_();

  // --- RTSP (RTP/JPEG over interleaved TCP) ---
  bool rtsp_connect_();
  int rtsp_request_(const char *method, const std::string &uri, const std::string &extra, std::string *body);
  std::string rtsp_auth_(const char *method, const std::string &uri);
  int read_rtsp_frame_();
  bool skip_rtsp_message_();
  size_t build_jpeg_header_(uint8_t *out);

  // --- task ---
  static void task_entry_(void *arg);
  void task_loop_();
  bool draw_(const uint8_t *data, size_t len);
  // data == nullptr: decode len bytes straight from the socket
  bool show_frame_(const uint8_t *data, size_t len);

  std::string url_;
  std::string fallback_url_;
  int primary_scale_{1}, fallback_scale_{1};
  bool fallback_active_{false};
  bool shown_since_connect_{false};
  uint32_t fallback_since_ms_{0};
  static constexpr uint32_t FALLBACK_RETRY_MS = 30000;
  std::string auth_header_;
  std::string host_;
  std::string path_;
  uint16_t port_{80};
  bool rtsp_{false};
  std::string user_, pass_;

  // RTSP session state
  std::string rtsp_uri_;  // request URI without credentials
  std::string rtsp_session_;
  std::string rtsp_content_base_;
  std::string digest_realm_, digest_nonce_;
  uint32_t rtsp_cseq_{0};
  uint32_t last_keepalive_ms_{0};
  // RTP/JPEG frame assembly; scan data is written at frame_buf_ + JPEG_HDR_RESERVE
  static constexpr size_t JPEG_HDR_RESERVE = 1024;
  bool rtp_frame_ok_{false};
  uint32_t rtp_expected_off_{0};
  uint8_t rtp_type_{0}, rtp_q_{0};
  uint16_t rtp_width_{0}, rtp_height_{0}, rtp_dri_{0};
  uint8_t rtp_qtables_[128]{};
  bool rtp_qtables_valid_{false};
  const uint8_t *frame_ptr_{nullptr};
  uint32_t dropped_{0};
  uint32_t rx_bytes_{0};

  GPIOPin *dc_pin_{nullptr};
  GPIOPin *reset_pin_{nullptr};
  bool init_display_{true};
  int rotation_{90};
  int scale_{1};
  int crop_x_{1}, crop_y_{1};
  bool bgr_{false};
  int width_{480}, height_{320};
  size_t max_frame_size_{65536};
  sensor::Sensor *fps_sensor_{nullptr};

  spi_device_handle_t spi_{nullptr};
  static constexpr size_t DMA_PIXELS = 1364;  // 4092 bytes: the maximum transfer size of ESPHome's SPI bus
  uint8_t *dma_buf_[2]{nullptr, nullptr};
  spi_transaction_t dma_trans_[2]{};
  int dma_cur_{0};
  int dma_in_flight_{0};

  int sock_{-1};
  static constexpr size_t RX_SIZE = 2048;
  uint8_t *rx_buf_{nullptr};
  size_t rx_pos_{0}, rx_len_{0};
  bool single_image_{false};
  long content_length_{-1};
  bool logged_connect_{false};

  JPEGDEC *jpeg_{nullptr};
  uint8_t *frame_buf_{nullptr};
  int off_x_{0}, off_y_{0};

  TaskHandle_t task_{nullptr};
  SemaphoreHandle_t draw_lock_{nullptr};  // held while drawing; stop() takes it so no pixel is drawn after it returns
  bool allocated_{false};
  std::atomic<bool> wanted_{false};
  std::atomic<uint32_t> frames_{0};
  std::atomic<uint32_t> errors_{0};
  uint32_t last_frames_{0};
  uint32_t last_update_ms_{0};
  bool init_ok_{false};
};

template<typename... Ts> class StartAction : public Action<Ts...>, public Parented<MjpegTft> {
 public:
  void play(const Ts &...x) override { this->parent_->start(); }
};

template<typename... Ts> class StopAction : public Action<Ts...>, public Parented<MjpegTft> {
 public:
  void play(const Ts &...x) override { this->parent_->stop(); }
};

}  // namespace esphome::mjpeg_tft
