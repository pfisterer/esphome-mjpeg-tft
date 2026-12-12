#pragma once

#include <atomic>
#include <string>

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"

#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

struct jpeg_draw_tag;
class JPEGDEC;

namespace esphome::mjpeg_tft {

// Streams an MJPEG feed (HTTP multipart/x-mixed-replace) and decodes each frame block by block straight onto an ILI9488 SPI display. No framebuffer: the only large buffer is one compressed JPEG frame. Network, decoding and SPI run in a dedicated FreeRTOS task so the ESPHome main loop never blocks; SPI DMA transfers overlap with decoding.
class MjpegTft : public PollingComponent {
 public:
  void set_url(const std::string &url) { this->url_ = url; }
  void set_credentials(const std::string &user, const std::string &pass);
  void set_bearer_token(const std::string &token) { this->auth_header_ = "Authorization: Bearer " + token + "\r\n"; }
  void set_pins(int mosi, int clk, int cs, int dc, int rst) {
    this->mosi_pin_ = mosi;
    this->clk_pin_ = clk;
    this->cs_pin_ = cs;
    this->dc_pin_ = dc;
    this->rst_pin_ = rst;
  }
  void set_spi_frequency(int hz) { this->spi_frequency_ = hz; }
  void set_rotation(int degrees) { this->rotation_ = degrees; }
  void set_scale(int scale) { this->scale_ = scale; }
  void set_max_frame_size(size_t size) { this->max_frame_size_ = size; }
  void set_fps_sensor(sensor::Sensor *sensor) { this->fps_sensor_ = sensor; }

  void setup() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  // Thread-safe; may be called from automations at any time.
  void start();
  void stop();
  bool is_running() const { return this->wanted_.load(); }

 protected:
  // --- display ---
  bool init_spi_();
  void init_display_();
  void write_command_(uint8_t cmd, const uint8_t *data = nullptr, size_t len = 0);
  void set_window_(int x0, int y0, int x1, int y1);
  void push_block_(int x, int y, int w, int h, const uint16_t *pixels, int stride);
  void fill_screen_(uint16_t color);
  void wait_dma_();
  static int jpeg_draw_cb_(jpeg_draw_tag *draw);

  // --- network ---
  bool parse_url_();
  bool connect_();
  void disconnect_();
  int fill_rx_();
  int read_byte_();
  bool read_line_(char *buf, size_t size);
  bool read_exact_(uint8_t *dst, size_t len);
  bool skip_bytes_(size_t len);
  int read_frame_();
  int read_single_();

  // --- task ---
  static void task_entry_(void *arg);
  void task_loop_();
  void show_frame_(size_t len);

  std::string url_;
  std::string auth_header_;
  std::string host_;
  std::string path_;
  uint16_t port_{80};

  int mosi_pin_{-1}, clk_pin_{-1}, cs_pin_{-1}, dc_pin_{-1}, rst_pin_{-1};
  int spi_frequency_{40000000};
  int rotation_{90};
  int scale_{1};
  int width_{480}, height_{320};
  size_t max_frame_size_{65536};
  sensor::Sensor *fps_sensor_{nullptr};

  spi_device_handle_t spi_{nullptr};
  static constexpr size_t DMA_PIXELS = 4096;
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
