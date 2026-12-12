#include "mjpeg_tft.h"

#include <JPEGDEC.h>

#include <algorithm>
#include <cstring>
#include <strings.h>

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::mjpeg_tft {

static const char *const TAG = "mjpeg_tft";

#if SOC_SPI_PERIPH_NUM > 2
static constexpr spi_host_device_t SPI_HOST_ID = SPI3_HOST;  // VSPI on ESP32: GPIO18/23 are its native IOMUX pins
#else
static constexpr spi_host_device_t SPI_HOST_ID = SPI2_HOST;
#endif

// ILI9488 commands
static constexpr uint8_t CMD_SWRESET = 0x01;
static constexpr uint8_t CMD_SLPOUT = 0x11;
static constexpr uint8_t CMD_DISPON = 0x29;
static constexpr uint8_t CMD_CASET = 0x2A;
static constexpr uint8_t CMD_RASET = 0x2B;
static constexpr uint8_t CMD_RAMWR = 0x2C;
static constexpr uint8_t CMD_MADCTL = 0x36;
static constexpr uint8_t CMD_COLMOD = 0x3A;

static constexpr uint8_t MADCTL_MY = 0x80;
static constexpr uint8_t MADCTL_MX = 0x40;
static constexpr uint8_t MADCTL_MV = 0x20;
static constexpr uint8_t MADCTL_BGR = 0x08;

static std::string base64_(const std::string &in) {
  static const char *const TABLE = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  size_t i = 0;
  while (i + 2 < in.size()) {
    uint32_t v = (uint8_t) in[i] << 16 | (uint8_t) in[i + 1] << 8 | (uint8_t) in[i + 2];
    out += TABLE[v >> 18 & 63];
    out += TABLE[v >> 12 & 63];
    out += TABLE[v >> 6 & 63];
    out += TABLE[v & 63];
    i += 3;
  }
  if (i + 1 == in.size()) {
    uint32_t v = (uint8_t) in[i] << 16;
    out += TABLE[v >> 18 & 63];
    out += TABLE[v >> 12 & 63];
    out += "==";
  } else if (i + 2 == in.size()) {
    uint32_t v = (uint8_t) in[i] << 16 | (uint8_t) in[i + 1] << 8;
    out += TABLE[v >> 18 & 63];
    out += TABLE[v >> 12 & 63];
    out += TABLE[v >> 6 & 63];
    out += '=';
  }
  return out;
}

void MjpegTft::set_credentials(const std::string &user, const std::string &pass) {
  this->auth_header_ = "Authorization: Basic " + base64_(user + ":" + pass) + "\r\n";
}

// ---------------------------------------------------------------------------
// Component lifecycle
// ---------------------------------------------------------------------------

void MjpegTft::setup() {
  if (!this->parse_url_()) {
    ESP_LOGE(TAG, "Unsupported URL '%s' (only http://host[:port]/path)", this->url_.c_str());
    this->mark_failed();
    return;
  }

  // Allocate the big buffers first, while the heap is still unfragmented.
  this->frame_buf_ = (uint8_t *) heap_caps_malloc(this->max_frame_size_, MALLOC_CAP_8BIT);
  this->rx_buf_ = (uint8_t *) heap_caps_malloc(RX_SIZE, MALLOC_CAP_8BIT);
  for (auto &buf : this->dma_buf_)
    buf = (uint8_t *) heap_caps_malloc(DMA_PIXELS * 3, MALLOC_CAP_DMA);
  this->jpeg_ = new JPEGDEC();  // NOLINT
  if (this->frame_buf_ == nullptr || this->rx_buf_ == nullptr || this->dma_buf_[0] == nullptr || this->dma_buf_[1] == nullptr || this->jpeg_ == nullptr) {
    ESP_LOGE(TAG, "Out of memory (max_frame_size=%u, largest free block=%u)", (unsigned) this->max_frame_size_, (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    this->mark_failed();
    return;
  }

  if (!this->init_spi_()) {
    this->mark_failed();
    return;
  }
  this->init_display_();
  this->fill_screen_(0x0000);

  // Core 0 leaves the core of the ESPHome loop free; priority 1 keeps WiFi/lwIP (much higher) responsive.
  if (xTaskCreatePinnedToCore(task_entry_, "mjpeg_tft", 6144, this, 1, &this->task_, 0) != pdPASS) {
    ESP_LOGE(TAG, "Could not create task");
    this->mark_failed();
    return;
  }
  this->init_ok_ = true;
}

void MjpegTft::dump_config() {
  ESP_LOGCONFIG(TAG,
                "MJPEG TFT (ILI9488):\n"
                "  Stream: http://%s:%u%s%s\n"
                "  Display: %dx%d, rotation %d, scale 1/%d\n"
                "  SPI: %d Hz, MOSI=%d CLK=%d CS=%d DC=%d RST=%d\n"
                "  Max frame size: %u bytes",
                this->host_.c_str(), this->port_, this->path_.c_str(), this->auth_header_.empty() ? "" : " (with authorization)", this->width_, this->height_, this->rotation_, this->scale_, this->spi_frequency_, this->mosi_pin_, this->clk_pin_, this->cs_pin_, this->dc_pin_, this->rst_pin_, (unsigned) this->max_frame_size_);
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "FPS", this->fps_sensor_);
}

void MjpegTft::update() {
  uint32_t now = millis();
  uint32_t frames = this->frames_.load();
  if (this->last_update_ms_ != 0 && this->fps_sensor_ != nullptr) {
    float fps = (frames - this->last_frames_) * 1000.0f / (float) (now - this->last_update_ms_);
    this->fps_sensor_->publish_state(fps);
  }
  this->last_frames_ = frames;
  this->last_update_ms_ = now;
}

void MjpegTft::start() {
  if (!this->init_ok_)
    return;
  if (!this->wanted_.exchange(true))
    ESP_LOGD(TAG, "Start streaming");
  xTaskNotifyGive(this->task_);
}

void MjpegTft::stop() {
  if (!this->init_ok_)
    return;
  if (this->wanted_.exchange(false))
    ESP_LOGD(TAG, "Stop streaming");
  this->logged_connect_ = false;
  xTaskNotifyGive(this->task_);
}

// ---------------------------------------------------------------------------
// Streaming task
// ---------------------------------------------------------------------------

void MjpegTft::task_entry_(void *arg) { static_cast<MjpegTft *>(arg)->task_loop_(); }

void MjpegTft::task_loop_() {
  bool dirty = false;  // something was drawn since the last clear
  for (;;) {
    if (!this->wanted_.load()) {
      this->disconnect_();
      if (dirty) {
        this->fill_screen_(0x0000);  // so the next start never flashes a stale picture
        dirty = false;
      }
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }

    if (this->sock_ < 0 && !this->connect_()) {
      this->errors_++;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));  // retry later, or earlier on start/stop
      continue;
    }

    int len;
    if (this->single_image_) {
      // The URL serves one JPEG per request: fetch it, close, and request the next one.
      len = this->read_single_();
      this->disconnect_();
      if (len < 0) {
        this->errors_++;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
        continue;
      }
    } else {
      len = this->read_frame_();
      if (len < 0) {
        ESP_LOGW(TAG, "Stream interrupted, reconnecting");
        this->errors_++;
        this->disconnect_();
        continue;
      }
    }
    if (len > 0 && this->wanted_.load()) {
      this->show_frame_(len);
      dirty = true;
    }
  }
}

void MjpegTft::show_frame_(size_t len) {
  JPEGDEC &jpeg = *this->jpeg_;
  if (!jpeg.openRAM(this->frame_buf_, (int) len, jpeg_draw_cb_)) {
    ESP_LOGW(TAG, "Invalid JPEG frame (%u bytes, error %d)", (unsigned) len, jpeg.getLastError());
    this->errors_++;
    return;
  }
  jpeg.setUserPointer(this);
  jpeg.setPixelType(RGB565_LITTLE_ENDIAN);

  int img_w = jpeg.getWidth() / this->scale_;
  int img_h = jpeg.getHeight() / this->scale_;
  int off_x = (this->width_ - img_w) / 2;
  int off_y = (this->height_ - img_h) / 2;
  if ((off_x != this->off_x_ || off_y != this->off_y_) && (off_x > 0 || off_y > 0))
    this->fill_screen_(0x0000);  // picture does not cover the screen: clear the border once
  this->off_x_ = off_x;
  this->off_y_ = off_y;

  int options = 0;
  switch (this->scale_) {
    case 2:
      options = JPEG_SCALE_HALF;
      break;
    case 4:
      options = JPEG_SCALE_QUARTER;
      break;
    case 8:
      options = JPEG_SCALE_EIGHTH;
      break;
  }
  uint32_t t0 = millis();
  jpeg.decode(0, 0, options);
  jpeg.close();
  this->wait_dma_();
  uint32_t n = ++this->frames_;
  if (n % 50 == 1)
    ESP_LOGD(TAG, "Frame %u: %dx%d, %u bytes, decode+draw %u ms", (unsigned) n, jpeg.getWidth(), jpeg.getHeight(), (unsigned) len, (unsigned) (millis() - t0));
}

int MjpegTft::jpeg_draw_cb_(JPEGDRAW *draw) {
  auto *self = static_cast<MjpegTft *>(draw->pUser);
  int x = draw->x + self->off_x_;
  int y = draw->y + self->off_y_;
  int w = draw->iWidthUsed > 0 ? draw->iWidthUsed : draw->iWidth;
  int h = draw->iHeight;
  const uint16_t *px = draw->pPixels;
  int stride = draw->iWidth;

  if (y >= self->height_)
    return 0;  // below the screen: abort decoding
  // clip to the screen
  if (x < 0) {
    px += -x;
    w += x;
    x = 0;
  }
  if (y < 0) {
    px += -y * stride;
    h += y;
    y = 0;
  }
  if (x + w > self->width_)
    w = self->width_ - x;
  if (y + h > self->height_)
    h = self->height_ - y;
  if (w > 0 && h > 0)
    self->push_block_(x, y, w, h, px, stride);
  return 1;
}

// ---------------------------------------------------------------------------
// ILI9488 over SPI (18 bit colour, the only mode the ILI9488 supports on SPI)
// ---------------------------------------------------------------------------

bool MjpegTft::init_spi_() {
  spi_bus_config_t bus{};
  bus.mosi_io_num = this->mosi_pin_;
  bus.miso_io_num = -1;
  bus.sclk_io_num = this->clk_pin_;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = DMA_PIXELS * 3;
  esp_err_t err = spi_bus_initialize(SPI_HOST_ID, &bus, SPI_DMA_CH_AUTO);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
    return false;
  }

  spi_device_interface_config_t dev{};
  dev.clock_speed_hz = this->spi_frequency_;
  dev.mode = 0;
  dev.spics_io_num = this->cs_pin_;
  dev.queue_size = 2;
  dev.flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY;
  err = spi_bus_add_device(SPI_HOST_ID, &dev, &this->spi_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
    return false;
  }

  gpio_reset_pin((gpio_num_t) this->dc_pin_);
  gpio_set_direction((gpio_num_t) this->dc_pin_, GPIO_MODE_OUTPUT);
  if (this->rst_pin_ >= 0) {
    gpio_reset_pin((gpio_num_t) this->rst_pin_);
    gpio_set_direction((gpio_num_t) this->rst_pin_, GPIO_MODE_OUTPUT);
  }
  return true;
}

void MjpegTft::init_display_() {
  if (this->rst_pin_ >= 0) {
    gpio_set_level((gpio_num_t) this->rst_pin_, 1);
    delay(5);
    gpio_set_level((gpio_num_t) this->rst_pin_, 0);
    delay(20);
    gpio_set_level((gpio_num_t) this->rst_pin_, 1);
    delay(150);
  } else {
    this->write_command_(CMD_SWRESET);
    delay(150);
  }

  // Init sequence as used by TFT_eSPI for the ILI9488.
  static const uint8_t PGAMCTRL[] = {0x00, 0x03, 0x09, 0x08, 0x16, 0x0A, 0x3F, 0x78, 0x4C, 0x09, 0x0A, 0x08, 0x16, 0x1A, 0x0F};
  static const uint8_t NGAMCTRL[] = {0x00, 0x16, 0x19, 0x03, 0x0F, 0x05, 0x32, 0x45, 0x46, 0x04, 0x0E, 0x0D, 0x35, 0x37, 0x0F};
  this->write_command_(0xE0, PGAMCTRL, sizeof(PGAMCTRL));
  this->write_command_(0xE1, NGAMCTRL, sizeof(NGAMCTRL));
  static const uint8_t PWCTRL1[] = {0x17, 0x15};
  this->write_command_(0xC0, PWCTRL1, sizeof(PWCTRL1));
  static const uint8_t PWCTRL2[] = {0x41};
  this->write_command_(0xC1, PWCTRL2, sizeof(PWCTRL2));
  static const uint8_t VMCTRL[] = {0x00, 0x12, 0x80};
  this->write_command_(0xC5, VMCTRL, sizeof(VMCTRL));

  uint8_t madctl;
  switch (this->rotation_) {
    case 90:
      madctl = MADCTL_MV | MADCTL_BGR;
      break;
    case 180:
      madctl = MADCTL_MY | MADCTL_BGR;
      break;
    case 270:
      madctl = MADCTL_MX | MADCTL_MY | MADCTL_MV | MADCTL_BGR;
      break;
    default:
      madctl = MADCTL_MX | MADCTL_BGR;
      break;
  }
  this->width_ = (this->rotation_ == 90 || this->rotation_ == 270) ? 480 : 320;
  this->height_ = (this->rotation_ == 90 || this->rotation_ == 270) ? 320 : 480;
  this->write_command_(CMD_MADCTL, &madctl, 1);

  static const uint8_t COLMOD[] = {0x66};  // 18 bit/pixel
  this->write_command_(CMD_COLMOD, COLMOD, sizeof(COLMOD));
  static const uint8_t IFMODE[] = {0x00};
  this->write_command_(0xB0, IFMODE, sizeof(IFMODE));
  static const uint8_t FRMCTR1[] = {0xA0};  // 60 Hz
  this->write_command_(0xB1, FRMCTR1, sizeof(FRMCTR1));
  static const uint8_t INVTR[] = {0x02};
  this->write_command_(0xB4, INVTR, sizeof(INVTR));
  static const uint8_t DISCTRL[] = {0x02, 0x02, 0x3B};
  this->write_command_(0xB6, DISCTRL, sizeof(DISCTRL));
  static const uint8_t ETMOD[] = {0xC6};
  this->write_command_(0xB7, ETMOD, sizeof(ETMOD));
  static const uint8_t ADJCTL3[] = {0xA9, 0x51, 0x2C, 0x82};
  this->write_command_(0xF7, ADJCTL3, sizeof(ADJCTL3));

  this->write_command_(CMD_SLPOUT);
  delay(120);
  this->write_command_(CMD_DISPON);
  delay(25);
}

void MjpegTft::wait_dma_() {
  while (this->dma_in_flight_ > 0) {
    spi_transaction_t *done;
    spi_device_get_trans_result(this->spi_, &done, portMAX_DELAY);
    this->dma_in_flight_--;
  }
}

void MjpegTft::write_command_(uint8_t cmd, const uint8_t *data, size_t len) {
  this->wait_dma_();  // polling transactions must not overlap queued ones, and DC must not change mid-transfer
  spi_transaction_t t{};
  t.flags = SPI_TRANS_USE_TXDATA;
  t.length = 8;
  t.tx_data[0] = cmd;
  gpio_set_level((gpio_num_t) this->dc_pin_, 0);
  spi_device_polling_transmit(this->spi_, &t);
  gpio_set_level((gpio_num_t) this->dc_pin_, 1);
  if (len == 0)
    return;
  spi_transaction_t d{};
  if (len <= 4) {
    d.flags = SPI_TRANS_USE_TXDATA;
    memcpy(d.tx_data, data, len);
  } else {
    d.tx_buffer = data;  // IDF copies non-DMA-capable buffers itself
  }
  d.length = len * 8;
  spi_device_polling_transmit(this->spi_, &d);
}

void MjpegTft::set_window_(int x0, int y0, int x1, int y1) {
  const uint8_t col[4] = {(uint8_t) (x0 >> 8), (uint8_t) x0, (uint8_t) (x1 >> 8), (uint8_t) x1};
  const uint8_t row[4] = {(uint8_t) (y0 >> 8), (uint8_t) y0, (uint8_t) (y1 >> 8), (uint8_t) y1};
  this->write_command_(CMD_CASET, col, 4);
  this->write_command_(CMD_RASET, row, 4);
  this->write_command_(CMD_RAMWR);  // leaves DC high for the pixel data
}

// Sends a w*h block of RGB565 pixels as RGB666. The conversion into one DMA buffer runs while the other buffer is still being transmitted.
void MjpegTft::push_block_(int x, int y, int w, int h, const uint16_t *pixels, int stride) {
  int rows_per_chunk = std::max<int>(1, DMA_PIXELS / w);
  for (int row = 0; row < h; row += rows_per_chunk) {
    int rh = std::min(rows_per_chunk, h - row);
    uint8_t *dst = this->dma_buf_[this->dma_cur_];
    for (int r = 0; r < rh; r++) {
      const uint16_t *src = pixels + (row + r) * stride;
      for (int c = 0; c < w; c++) {
        uint16_t p = src[c];
        *dst++ = (p >> 8) & 0xF8;
        *dst++ = (p >> 3) & 0xFC;
        *dst++ = (p << 3) & 0xF8;
      }
    }
    this->set_window_(x, y + row, x + w - 1, y + row + rh - 1);  // waits for the previous chunk
    spi_transaction_t &t = this->dma_trans_[this->dma_cur_];
    t = {};
    t.length = (size_t) w * rh * 3 * 8;
    t.tx_buffer = this->dma_buf_[this->dma_cur_];
    if (spi_device_queue_trans(this->spi_, &t, portMAX_DELAY) == ESP_OK)
      this->dma_in_flight_++;
    this->dma_cur_ ^= 1;
  }
}

void MjpegTft::fill_screen_(uint16_t color) {
  static uint16_t line[480];
  for (auto &p : line)
    p = color;
  int rows = DMA_PIXELS / this->width_;
  for (int y = 0; y < this->height_; y += rows) {
    int rh = std::min(rows, this->height_ - y);
    this->push_block_(0, y, this->width_, rh, line, 0);
  }
  this->wait_dma_();
}

// ---------------------------------------------------------------------------
// HTTP / MJPEG (multipart/x-mixed-replace). HTTP/1.0 is requested so the server does not use chunked transfer encoding.
// ---------------------------------------------------------------------------

bool MjpegTft::parse_url_() {
  const std::string prefix = "http://";
  if (this->url_.compare(0, prefix.size(), prefix) != 0)
    return false;
  std::string rest = this->url_.substr(prefix.size());
  size_t slash = rest.find('/');
  std::string authority = slash == std::string::npos ? rest : rest.substr(0, slash);
  this->path_ = slash == std::string::npos ? "/" : rest.substr(slash);
  size_t at = authority.rfind('@');
  if (at != std::string::npos) {
    std::string userinfo = authority.substr(0, at);
    authority = authority.substr(at + 1);
    if (this->auth_header_.empty()) {
      size_t colon = userinfo.find(':');
      this->set_credentials(userinfo.substr(0, colon), colon == std::string::npos ? "" : userinfo.substr(colon + 1));
    }
  }
  size_t colon = authority.rfind(':');
  if (colon != std::string::npos) {
    this->port_ = (uint16_t) atoi(authority.c_str() + colon + 1);
    authority = authority.substr(0, colon);
  }
  this->host_ = authority;
  return !this->host_.empty() && this->port_ != 0;
}

bool MjpegTft::connect_() {
  char port[8];
  snprintf(port, sizeof(port), "%u", this->port_);
  struct addrinfo hints {};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  struct addrinfo *res = nullptr;
  if (lwip_getaddrinfo(this->host_.c_str(), port, &hints, &res) != 0 || res == nullptr) {
    ESP_LOGW(TAG, "Cannot resolve %s", this->host_.c_str());
    return false;
  }
  int s = lwip_socket(res->ai_family, res->ai_socktype, 0);
  if (s < 0) {
    lwip_freeaddrinfo(res);
    return false;
  }
  struct timeval tv {};
  tv.tv_sec = 5;
  lwip_setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  lwip_setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  int one = 1;
  lwip_setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  int rc = lwip_connect(s, res->ai_addr, res->ai_addrlen);
  lwip_freeaddrinfo(res);
  if (rc != 0) {
    ESP_LOGW(TAG, "Cannot connect to %s:%u (errno %d)", this->host_.c_str(), this->port_, errno);
    lwip_close(s);
    return false;
  }
  this->sock_ = s;
  this->rx_pos_ = this->rx_len_ = 0;

  std::string req = "GET " + this->path_ + " HTTP/1.0\r\nHost: " + this->host_ + "\r\nUser-Agent: esphome-mjpeg_tft\r\n" + this->auth_header_ + "Connection: close\r\n\r\n";
  if (lwip_send(s, req.data(), req.size(), 0) != (int) req.size()) {
    ESP_LOGW(TAG, "Sending request failed");
    this->disconnect_();
    return false;
  }

  char line[160];
  if (!this->read_line_(line, sizeof(line)) || strncmp(line, "HTTP/", 5) != 0 || strstr(line, " 200") == nullptr) {
    ESP_LOGW(TAG, "Unexpected HTTP response: %s", line);
    this->disconnect_();
    return false;
  }
  this->single_image_ = false;
  this->content_length_ = -1;
  for (;;) {
    if (!this->read_line_(line, sizeof(line))) {
      this->disconnect_();
      return false;
    }
    if (line[0] == '\0')
      break;
    if (strncasecmp(line, "Content-Type:", 13) == 0) {
      const char *v = line + 13;
      while (*v == ' ')
        v++;
      this->single_image_ = strncasecmp(v, "image/", 6) == 0;
    } else if (strncasecmp(line, "Content-Length:", 15) == 0) {
      this->content_length_ = strtol(line + 15, nullptr, 10);
    }
  }
  if (!this->single_image_ && !this->logged_connect_) {
    ESP_LOGI(TAG, "Connected to MJPEG stream http://%s:%u%s", this->host_.c_str(), this->port_, this->path_.c_str());
  } else if (this->single_image_ && !this->logged_connect_) {
    ESP_LOGI(TAG, "http://%s:%u%s serves single images, polling", this->host_.c_str(), this->port_, this->path_.c_str());
  }
  this->logged_connect_ = true;
  return true;
}

void MjpegTft::disconnect_() {
  if (this->sock_ >= 0) {
    lwip_close(this->sock_);
    this->sock_ = -1;
  }
  this->rx_pos_ = this->rx_len_ = 0;
}

int MjpegTft::fill_rx_() {
  int n = lwip_recv(this->sock_, this->rx_buf_, RX_SIZE, 0);
  if (n <= 0)
    return -1;
  this->rx_pos_ = 0;
  this->rx_len_ = n;
  return n;
}

int MjpegTft::read_byte_() {
  if (this->rx_pos_ >= this->rx_len_ && this->fill_rx_() < 0)
    return -1;
  return this->rx_buf_[this->rx_pos_++];
}

// Reads one line, strips CR/LF. Overlong lines are truncated (the rest is consumed).
bool MjpegTft::read_line_(char *buf, size_t size) {
  size_t n = 0;
  for (;;) {
    int c = this->read_byte_();
    if (c < 0) {
      buf[n] = '\0';
      return false;
    }
    if (c == '\n')
      break;
    if (c != '\r' && n + 1 < size)
      buf[n++] = (char) c;
  }
  buf[n] = '\0';
  return true;
}

bool MjpegTft::read_exact_(uint8_t *dst, size_t len) {
  while (len > 0) {
    if (this->rx_pos_ >= this->rx_len_) {
      // Large reads go straight into the destination, without the copy through rx_buf_.
      if (len >= RX_SIZE) {
        int n = lwip_recv(this->sock_, dst, len, 0);
        if (n <= 0)
          return false;
        dst += n;
        len -= n;
        continue;
      }
      if (this->fill_rx_() < 0)
        return false;
    }
    size_t n = std::min(len, this->rx_len_ - this->rx_pos_);
    memcpy(dst, this->rx_buf_ + this->rx_pos_, n);
    this->rx_pos_ += n;
    dst += n;
    len -= n;
  }
  return true;
}

bool MjpegTft::skip_bytes_(size_t len) {
  while (len > 0) {
    if (this->rx_pos_ >= this->rx_len_ && this->fill_rx_() < 0)
      return false;
    size_t n = std::min(len, this->rx_len_ - this->rx_pos_);
    this->rx_pos_ += n;
    len -= n;
  }
  return true;
}

// Reads a single-image response body into frame_buf_. Returns its length, 0 if it was too large, -1 on error.
int MjpegTft::read_single_() {
  if (this->content_length_ >= 0) {
    if ((size_t) this->content_length_ > this->max_frame_size_) {
      ESP_LOGW(TAG, "Image of %ld bytes exceeds max_frame_size (%u)", this->content_length_, (unsigned) this->max_frame_size_);
      return 0;
    }
    return this->read_exact_(this->frame_buf_, this->content_length_) ? (int) this->content_length_ : -1;
  }
  // No Content-Length: the body ends when the server closes the connection (HTTP/1.0).
  size_t n = 0;
  for (;;) {
    if (this->rx_pos_ >= this->rx_len_ && this->fill_rx_() < 0)
      break;
    size_t chunk = this->rx_len_ - this->rx_pos_;
    if (n + chunk > this->max_frame_size_) {
      ESP_LOGW(TAG, "Image exceeds max_frame_size (%u)", (unsigned) this->max_frame_size_);
      return 0;
    }
    memcpy(this->frame_buf_ + n, this->rx_buf_ + this->rx_pos_, chunk);
    n += chunk;
    this->rx_pos_ = this->rx_len_;
  }
  return n > 0 ? (int) n : -1;
}

// Reads the next multipart part into frame_buf_. Returns its length, 0 if the part was skipped, -1 on a connection error.
int MjpegTft::read_frame_() {
  char line[160];
  // Skip to the boundary line ("--<boundary>").
  for (int i = 0;; i++) {
    if (!this->read_line_(line, sizeof(line)))
      return -1;
    if (line[0] == '-' && line[1] == '-')
      break;
    if (i > 20)
      return -1;  // not a multipart stream
  }
  long content_length = -1;
  for (;;) {
    if (!this->read_line_(line, sizeof(line)))
      return -1;
    if (line[0] == '\0')
      break;
    if (strncasecmp(line, "Content-Length:", 15) == 0)
      content_length = strtol(line + 15, nullptr, 10);
  }

  if (content_length < 0) {
    // No Content-Length: copy from SOI (FFD8) up to and including EOI (FFD9).
    int prev = -1, c;
    while ((c = this->read_byte_()) >= 0 && !(prev == 0xFF && c == 0xD8))
      prev = c;
    if (c < 0)
      return -1;
    size_t n = 0;
    this->frame_buf_[n++] = 0xFF;
    this->frame_buf_[n++] = 0xD8;
    prev = -1;
    while ((c = this->read_byte_()) >= 0) {
      if (n < this->max_frame_size_)
        this->frame_buf_[n] = (uint8_t) c;
      n++;
      if (prev == 0xFF && c == 0xD9)
        break;
      prev = c;
    }
    if (c < 0)
      return -1;
    if (n > this->max_frame_size_) {
      ESP_LOGW(TAG, "Frame of %u bytes exceeds max_frame_size (%u), skipped", (unsigned) n, (unsigned) this->max_frame_size_);
      return 0;
    }
    return (int) n;
  }

  if ((size_t) content_length > this->max_frame_size_) {
    ESP_LOGW(TAG, "Frame of %ld bytes exceeds max_frame_size (%u), skipped", content_length, (unsigned) this->max_frame_size_);
    return this->skip_bytes_(content_length) ? 0 : -1;
  }
  if (!this->read_exact_(this->frame_buf_, content_length))
    return -1;
  return (int) content_length;
}

}  // namespace esphome::mjpeg_tft
