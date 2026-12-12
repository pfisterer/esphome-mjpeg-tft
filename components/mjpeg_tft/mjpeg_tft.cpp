#include "mjpeg_tft.h"

#include <JPEGDEC.h>

#include <algorithm>
#include <cstring>
#include <strings.h>

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_rom_md5.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::mjpeg_tft {

static const char *const TAG = "mjpeg_tft";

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
  this->user_ = user;
  this->pass_ = pass;
  this->auth_header_ = "Authorization: Basic " + base64_(user + ":" + pass) + "\r\n";
}

// ---------------------------------------------------------------------------
// Component lifecycle
// ---------------------------------------------------------------------------

void MjpegTft::setup() {
  if (!this->parse_url_(this->url_) || (!this->fallback_url_.empty() && (!this->parse_url_(this->fallback_url_) || !this->parse_url_(this->url_)))) {
    ESP_LOGE(TAG, "Unsupported URL (only http:// and rtsp://)");
    this->mark_failed();
    return;
  }

  this->draw_lock_ = xSemaphoreCreateMutex();
  this->dc_pin_->setup();
  this->cs_->setup();
  this->cs_->digital_write(true);
  if (this->reset_pin_ != nullptr) {
    this->reset_pin_->setup();
    this->reset_pin_->digital_write(true);
  }
  if (this->draw_lock_ == nullptr || !this->init_spi_()) {
    this->mark_failed();
    return;
  }
  if (this->init_display_) {
    this->begin_draw_();
    this->reset_display_();
    this->end_draw_();
    if (this->allocate_()) {
      this->begin_draw_();
      this->configure_display_();
      this->fill_screen_(0x0000);
      this->end_draw_();
      this->release_();
    }
  }

  // Core 1 (APP CPU, shared with the mostly idle ESPHome loop at the same priority) leaves core 0 to WiFi and lwIP, so incoming packets are handled even while a frame is being decoded.
  if (xTaskCreatePinnedToCore(task_entry_, "mjpeg_tft", 6144, this, 1, &this->task_, portNUM_PROCESSORS - 1) != pdPASS) {
    ESP_LOGE(TAG, "Could not create task");
    this->mark_failed();
    return;
  }
  this->init_ok_ = true;
}

// Buffers live only while streaming, so the RAM is free for other components (e.g. LVGL) the rest of the time.
bool MjpegTft::allocate_() {
  if (this->allocated_)
    return true;
  this->frame_buf_ = (uint8_t *) heap_caps_malloc(this->max_frame_size_, MALLOC_CAP_8BIT);
  this->rx_buf_ = (uint8_t *) heap_caps_malloc(RX_SIZE, MALLOC_CAP_8BIT);
  for (auto &buf : this->dma_buf_)
    buf = (uint8_t *) heap_caps_malloc(DMA_PIXELS * 3, MALLOC_CAP_DMA);
  this->jpeg_ = new (std::nothrow) JPEGDEC();  // NOLINT
  this->allocated_ = true;
  if (this->frame_buf_ == nullptr || this->rx_buf_ == nullptr || this->dma_buf_[0] == nullptr || this->dma_buf_[1] == nullptr || this->jpeg_ == nullptr) {
    this->release_();
    ESP_LOGE(TAG, "Out of memory (max_frame_size=%u, free heap %u, largest free block %u)", (unsigned) this->max_frame_size_, (unsigned) heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    return false;
  }
  return true;
}

void MjpegTft::release_() {
  heap_caps_free(this->frame_buf_);
  heap_caps_free(this->rx_buf_);
  for (auto &buf : this->dma_buf_) {
    heap_caps_free(buf);
    buf = nullptr;
  }
  delete this->jpeg_;  // NOLINT
  this->frame_buf_ = this->rx_buf_ = nullptr;
  this->jpeg_ = nullptr;
  this->allocated_ = false;
}

void MjpegTft::dump_config() {
  ESP_LOGCONFIG(TAG,
                "MJPEG TFT (ILI9488):\n"
                "  Stream: %s://%s:%u%s%s\n"
                "  Display: %dx%d, rotation %d, scale 1/%d\n"
                "  SPI: %u Hz, CS=%d, init display: %s\n"
                "  Fallback: %s (scale 1/%d)\n"
                "  Max frame size: %u bytes",
                this->rtsp_ ? "rtsp" : "http", this->host_.c_str(), this->port_, this->path_.c_str(), this->auth_header_.empty() ? "" : " (with authorization)", this->width_, this->height_, this->rotation_, this->scale_, (unsigned) this->data_rate_, spi::Utility::get_pin_no(this->cs_), YESNO(this->init_display_), this->fallback_url_.empty() ? "none" : this->fallback_url_.c_str(), this->fallback_scale_, (unsigned) this->max_frame_size_);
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
  if (this->wanted_.load())
    ESP_LOGV(TAG, "%u frames shown, %u dropped, %u errors, %u bytes received", (unsigned) frames, (unsigned) this->dropped_, (unsigned) this->errors_.load(), (unsigned) this->rx_bytes_);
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
  // Wait for a frame being drawn right now; the task checks wanted_ under the lock before drawing again.
  if (xSemaphoreTake(this->draw_lock_, pdMS_TO_TICKS(1000)) == pdTRUE)
    xSemaphoreGive(this->draw_lock_);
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
      if (this->fallback_active_)
        this->use_source_(false);
      if (dirty && this->init_display_ && this->allocated_) {
        // So the next start never flashes a stale picture. Not when sharing the panel: its owner draws next.
        xSemaphoreTake(this->draw_lock_, portMAX_DELAY);
        if (!this->wanted_.load()) {
          this->begin_draw_();
          this->fill_screen_(0x0000);
          this->end_draw_();
        }
        xSemaphoreGive(this->draw_lock_);
      }
      dirty = false;
      if (!this->wanted_.load())
        this->release_();
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }

    if (!this->allocated_) {
      if (!this->allocate_()) {
        this->wanted_ = false;
        continue;
      }
      xSemaphoreTake(this->draw_lock_, portMAX_DELAY);
      if (this->wanted_.load()) {
        this->begin_draw_();
        this->configure_display_();  // another display component may have changed orientation or pixel format
        this->end_draw_();
      }
      xSemaphoreGive(this->draw_lock_);
    }

    if (this->fallback_active_ && millis() - this->fallback_since_ms_ > FALLBACK_RETRY_MS) {
      this->disconnect_();
      this->use_source_(false);
      ESP_LOGD(TAG, "Retrying primary source");
    }

    if (this->sock_ < 0) {
      this->shown_since_connect_ = false;
      if (!this->connect_()) {
        this->errors_++;
        if (!this->fall_back_())
          ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));  // retry later, or earlier on start/stop
        continue;
      }
    }

    int len;
    const uint8_t *data = this->frame_buf_;
    if (this->rtsp_) {
      len = this->read_rtsp_frame_();
      if (len < 0) {
        ESP_LOGW(TAG, "RTSP stream interrupted, reconnecting");
        this->errors_++;
        this->disconnect_();
        this->fall_back_();
        continue;
      }
      data = this->frame_ptr_;
    } else if (this->single_image_) {
      // The URL serves one JPEG per request: fetch it, close, and request the next one. With a known length it is decoded straight from the socket, so it may exceed max_frame_size.
      if (this->content_length_ > 0) {
        if (this->draw_(nullptr, this->content_length_))
          dirty = true;
        this->disconnect_();
        continue;
      }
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
        this->fall_back_();
        continue;
      }
    }
    if (len > 0 && this->draw_(data, len))
      dirty = true;
  }
}

// Draws a frame unless streaming was stopped. Returns true if a picture was shown.
bool MjpegTft::draw_(const uint8_t *data, size_t len) {
  bool shown = false;
  xSemaphoreTake(this->draw_lock_, portMAX_DELAY);
  if (this->wanted_.load()) {
    this->begin_draw_();
    shown = this->show_frame_(data, len);
    this->end_draw_();
  }
  xSemaphoreGive(this->draw_lock_);
  if (shown && !this->shown_since_connect_) {
    this->shown_since_connect_ = true;
    // The source works: from now on ride out longer hiccups (WiFi retransmissions) instead of reconnecting.
    struct timeval tv {};
    tv.tv_sec = 6;
    if (this->sock_ >= 0)
      lwip_setsockopt(this->sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  }
  return shown;
}

// Switches to the fallback source when the primary one failed without showing a picture since it was (re)connected. A stream that ran and then broke off gets one plain reconnect first.
bool MjpegTft::fall_back_() {
  if (this->fallback_active_ || this->fallback_url_.empty() || this->shown_since_connect_)
    return false;
  ESP_LOGW(TAG, "No picture from %s, showing %s for %u s", this->url_.c_str(), this->fallback_url_.c_str(), (unsigned) (FALLBACK_RETRY_MS / 1000));
  this->use_source_(true);
  this->fallback_since_ms_ = millis();
  return true;
}

// Must be called while disconnected.
void MjpegTft::use_source_(bool fallback) {
  this->fallback_active_ = fallback;
  this->parse_url_(fallback ? this->fallback_url_ : this->url_);
  this->scale_ = fallback ? this->fallback_scale_ : this->primary_scale_;
  this->logged_connect_ = false;
}

bool MjpegTft::show_frame_(const uint8_t *data, size_t len) {
  JPEGDEC &jpeg = *this->jpeg_;
  int ok = data != nullptr ? jpeg.openRAM((uint8_t *) data, (int) len, jpeg_draw_cb_) : jpeg.open((void *) this, (int) len, jpeg_close_cb_, jpeg_read_cb_, jpeg_seek_cb_, jpeg_draw_cb_);
  if (!ok) {
    ESP_LOGW(TAG, "Invalid JPEG frame (%u bytes, error %d)", (unsigned) len, jpeg.getLastError());
    this->errors_++;
    return false;
  }
  jpeg.setUserPointer(this);
  jpeg.setPixelType(RGB565_LITTLE_ENDIAN);

  int img_w = jpeg.getWidth() / this->scale_;
  int img_h = jpeg.getHeight() / this->scale_;
  // Smaller pictures are always centered; larger ones are cropped as configured.
  int off_x = img_w <= this->width_ || this->crop_x_ == 1 ? (this->width_ - img_w) / 2 : (this->crop_x_ == 0 ? 0 : this->width_ - img_w);
  int off_y = img_h <= this->height_ || this->crop_y_ == 1 ? (this->height_ - img_h) / 2 : (this->crop_y_ == 0 ? 0 : this->height_ - img_h);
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
  int decoded = jpeg.decode(0, 0, options);
  jpeg.close();
  this->wait_dma_();
  if (!decoded && jpeg.getLastError() != JPEG_SUCCESS) {
    ESP_LOGW(TAG, "JPEG decoding failed (%u bytes, error %d)", (unsigned) len, jpeg.getLastError());
    this->errors_++;
    return false;
  }
  uint32_t n = ++this->frames_;
  if (n % 50 == 1)
    ESP_LOGD(TAG, "Frame %u: %dx%d, %u bytes, decode+draw %u ms, %u dropped", (unsigned) n, jpeg.getWidth(), jpeg.getHeight(), (unsigned) len, (unsigned) (millis() - t0), (unsigned) this->dropped_);
  return true;
}

// JPEGDEC file callbacks for decoding straight from the socket. JPEGDEC only reads forward (seeking forward past large header segments).
int32_t MjpegTft::jpeg_read_cb_(JPEGFILE *file, uint8_t *buf, int32_t len) {
  auto *self = static_cast<MjpegTft *>(file->fHandle);
  int32_t n = std::min(len, file->iSize - file->iPos);
  if (n <= 0 || !self->read_exact_(buf, n))
    return 0;
  file->iPos += n;
  return n;
}

int32_t MjpegTft::jpeg_seek_cb_(JPEGFILE *file, int32_t pos) {
  auto *self = static_cast<MjpegTft *>(file->fHandle);
  if (pos < file->iPos || pos > file->iSize || !self->skip_bytes_(pos - file->iPos))
    return -1;
  file->iPos = pos;
  return pos;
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

// Adds our own device to the host of the ESPHome spi: bus, for queued DMA transfers. CS is driven by hand (like ESPHome does), so the pin can be shared with another display component.
bool MjpegTft::init_spi_() {
  spi_device_interface_config_t dev{};
  dev.clock_speed_hz = (int) this->data_rate_;
  dev.mode = 0;
  dev.spics_io_num = -1;
  dev.queue_size = 2;
  dev.flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY;
  esp_err_t err = spi_bus_add_device(this->parent_->get_interface(), &dev, &this->spi_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_add_device failed: %s (the spi: bus must use a hardware interface)", esp_err_to_name(err));
    return false;
  }
  return true;
}

// Locks the SPI bus for this device; transfers of other devices on the bus wait until end_draw_().
void MjpegTft::begin_draw_() {
  spi_device_acquire_bus(this->spi_, portMAX_DELAY);
  this->cs_->digital_write(false);
}

void MjpegTft::end_draw_() {
  this->wait_dma_();
  this->cs_->digital_write(true);
  spi_device_release_bus(this->spi_);
}

void MjpegTft::set_dc_(bool data) { this->dc_pin_->digital_write(data); }

void MjpegTft::reset_display_() {
  if (this->reset_pin_ != nullptr) {
    this->reset_pin_->digital_write(true);
    delay(5);
    this->reset_pin_->digital_write(false);
    delay(20);
    this->reset_pin_->digital_write(true);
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

// Orientation and pixel format, set on every start. When another display component owns the panel, its orientation (MADCTL) is kept, so our picture comes out the same way up as its content; only the pixel format is (re)set.
void MjpegTft::configure_display_() {
  uint8_t madctl;
  switch (this->rotation_) {
    case 90:
      madctl = MADCTL_MV;
      break;
    case 180:
      madctl = MADCTL_MY;
      break;
    case 270:
      madctl = MADCTL_MX | MADCTL_MY | MADCTL_MV;
      break;
    default:
      madctl = MADCTL_MX;
      break;
  }
  if (this->bgr_)
    madctl |= MADCTL_BGR;
  this->width_ = (this->rotation_ == 90 || this->rotation_ == 270) ? 480 : 320;
  this->height_ = (this->rotation_ == 90 || this->rotation_ == 270) ? 320 : 480;
  if (this->init_display_)
    this->write_command_(CMD_MADCTL, &madctl, 1);

  static const uint8_t COLMOD[] = {0x66};  // 18 bit/pixel
  this->write_command_(CMD_COLMOD, COLMOD, sizeof(COLMOD));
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
  this->set_dc_(false);
  spi_device_polling_transmit(this->spi_, &t);
  this->set_dc_(true);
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

// Sends a w*h block of RGB565 pixels as RGB666: one address window for the whole block, then the pixels in DMA chunks. The conversion into one buffer runs while the other buffer is still being transmitted.
void MjpegTft::push_block_(int x, int y, int w, int h, const uint16_t *pixels, int stride) {
  this->set_window_(x, y, x + w - 1, y + h - 1);  // waits for pending DMA, leaves DC high for the pixel data
  int rows_per_chunk = std::max<int>(1, DMA_PIXELS / w);
  for (int row = 0; row < h; row += rows_per_chunk) {
    int rh = std::min(rows_per_chunk, h - row);
    if (this->dma_in_flight_ >= 2) {
      // Transactions finish in order: the oldest one used the buffer we are about to fill.
      spi_transaction_t *done;
      spi_device_get_trans_result(this->spi_, &done, portMAX_DELAY);
      this->dma_in_flight_--;
    }
    uint8_t *dst = this->dma_buf_[this->dma_cur_];
    // Panel set to BGR by another display component (we leave its MADCTL alone): send blue first.
    bool swap = this->bgr_ && !this->init_display_;
    for (int r = 0; r < rh; r++) {
      const uint16_t *src = pixels + (row + r) * stride;
      for (int c = 0; c < w; c++) {
        uint16_t p = src[c];
        uint8_t red = (p >> 8) & 0xF8, green = (p >> 3) & 0xFC, blue = (p << 3) & 0xF8;
        *dst++ = swap ? blue : red;
        *dst++ = green;
        *dst++ = swap ? red : blue;
      }
    }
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

bool MjpegTft::parse_url_(const std::string &url) {
  std::string rest;
  this->rtsp_ = false;
  this->port_ = 80;
  if (url.compare(0, 7, "http://") == 0) {
    rest = url.substr(7);
  } else if (url.compare(0, 7, "rtsp://") == 0) {
    rest = url.substr(7);
    this->rtsp_ = true;
    this->port_ = 554;
  } else {
    return false;
  }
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
  this->rtsp_uri_ = "rtsp://" + this->host_ + ":" + std::to_string(this->port_) + this->path_;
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
  tv.tv_sec = 3;  // until the first picture: how long a hanging source keeps the screen waiting before the fallback takes over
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
  if (this->rtsp_)
    return this->rtsp_connect_();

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
  if (this->sock_ >= 0 && this->rtsp_ && !this->rtsp_session_.empty()) {
    // Release the session right away; cameras often allow only a few concurrent sessions and keep orphaned ones until they time out.
    std::string req = "TEARDOWN " + this->rtsp_uri_ + " RTSP/1.0\r\nCSeq: " + std::to_string(++this->rtsp_cseq_) + "\r\n" + this->rtsp_auth_("TEARDOWN", this->rtsp_uri_) + "Session: " + this->rtsp_session_ + "\r\n\r\n";
    lwip_send(this->sock_, req.data(), req.size(), MSG_DONTWAIT);
  }
  if (this->sock_ >= 0) {
    lwip_close(this->sock_);
    this->sock_ = -1;
  }
  this->rtsp_session_.clear();
  this->digest_nonce_.clear();
  this->rtp_frame_ok_ = false;
  this->rx_pos_ = this->rx_len_ = 0;
}

int MjpegTft::fill_rx_() {
  int n = lwip_recv(this->sock_, this->rx_buf_, RX_SIZE, 0);
  if (n <= 0)
    return -1;
  this->rx_bytes_ += n;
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
        this->rx_bytes_ += n;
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

// ---------------------------------------------------------------------------
// RTSP with RTP/JPEG payload (RFC 2326 + RFC 2435), RTP interleaved on the RTSP TCP connection.
// The JPEG scan data of each frame is collected at frame_buf_ + JPEG_HDR_RESERVE; when the frame is complete, the JPEG headers (DQT, SOF0, DHT, SOS) are rebuilt directly in front of it.
// ---------------------------------------------------------------------------

// Tables from RFC 2435 (quantizers in zig-zag order) and ITU T.81 Annex K (standard Huffman tables).
static const uint8_t LUMA_Q[64] = {16, 11, 12, 14, 12, 10, 16, 14, 13, 14, 18, 17, 16, 19, 24, 40, 26, 24, 22, 22, 24, 49, 35, 37, 29, 40, 58, 51, 61, 60, 57, 51, 56, 55, 64, 72, 92, 78, 64, 68, 87, 69, 55, 56, 80, 109, 81, 87, 95, 98, 103, 104, 103, 62, 77, 113, 121, 112, 100, 120, 92, 101, 103, 99};
static const uint8_t CHROMA_Q[64] = {17, 18, 18, 24, 21, 24, 47, 26, 26, 47, 99, 66, 56, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99};
static const uint8_t LUM_DC_LENS[16] = {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
static const uint8_t LUM_DC_SYMS[12] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b};
static const uint8_t LUM_AC_LENS[16] = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125};
static const uint8_t LUM_AC_SYMS[162] = {0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};
static const uint8_t CHM_DC_LENS[16] = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
static const uint8_t CHM_DC_SYMS[12] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b};
static const uint8_t CHM_AC_LENS[16] = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 119};
static const uint8_t CHM_AC_SYMS[162] = {0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};

static std::string md5_hex_(const std::string &in) {
  md5_context_t ctx;
  esp_rom_md5_init(&ctx);
  esp_rom_md5_update(&ctx, in.data(), in.size());
  uint8_t digest[16];
  esp_rom_md5_final(digest, &ctx);
  static const char *const HEX = "0123456789abcdef";
  std::string out;
  for (uint8_t b : digest) {
    out += HEX[b >> 4];
    out += HEX[b & 15];
  }
  return out;
}

// Extracts the value of key="value" from a WWW-Authenticate header.
static std::string auth_param_(const char *line, const char *key) {
  const char *p = strstr(line, key);
  if (p == nullptr)
    return "";
  p += strlen(key);
  if (*p++ != '=' || *p++ != '"')
    return "";
  const char *e = strchr(p, '"');
  return e == nullptr ? "" : std::string(p, e - p);
}

std::string MjpegTft::rtsp_auth_(const char *method, const std::string &uri) {
  if (this->user_.empty())
    return "";
  if (this->digest_nonce_.empty())
    return "Authorization: Basic " + base64_(this->user_ + ":" + this->pass_) + "\r\n";
  std::string ha1 = md5_hex_(this->user_ + ":" + this->digest_realm_ + ":" + this->pass_);
  std::string ha2 = md5_hex_(std::string(method) + ":" + uri);
  std::string response = md5_hex_(ha1 + ":" + this->digest_nonce_ + ":" + ha2);
  return "Authorization: Digest username=\"" + this->user_ + "\", realm=\"" + this->digest_realm_ + "\", nonce=\"" + this->digest_nonce_ + "\", uri=\"" + uri + "\", response=\"" + response + "\"\r\n";
}

// Sends an RTSP request and reads its response (skipping interleaved RTP data in between). Retries once with digest authentication on 401. Returns the status code or -1.
int MjpegTft::rtsp_request_(const char *method, const std::string &uri, const std::string &extra, std::string *body) {
  for (int attempt = 0; attempt < 2; attempt++) {
    std::string req = std::string(method) + " " + uri + " RTSP/1.0\r\nCSeq: " + std::to_string(++this->rtsp_cseq_) + "\r\nUser-Agent: esphome-mjpeg_tft\r\n" + this->rtsp_auth_(method, uri) + extra + "\r\n";
    if (lwip_send(this->sock_, req.data(), req.size(), 0) != (int) req.size())
      return -1;

    char line[256];
    for (;;) {
      int c = this->read_byte_();
      if (c < 0)
        return -1;
      if (c == '$') {
        uint8_t h[3];
        if (!this->read_exact_(h, 3) || !this->skip_bytes_(h[1] << 8 | h[2]))
          return -1;
        continue;
      }
      line[0] = (char) c;
      if (!this->read_line_(line + 1, sizeof(line) - 1))
        return -1;
      break;
    }
    if (strncmp(line, "RTSP/", 5) != 0 || strchr(line, ' ') == nullptr)
      return -1;
    int status = atoi(strchr(line, ' ') + 1);

    long content_length = 0;
    std::string realm, nonce;
    for (;;) {
      if (!this->read_line_(line, sizeof(line)))
        return -1;
      if (line[0] == '\0')
        break;
      if (strncasecmp(line, "Content-Length:", 15) == 0) {
        content_length = strtol(line + 15, nullptr, 10);
      } else if (strncasecmp(line, "Content-Base:", 13) == 0) {
        const char *v = line + 13;
        while (*v == ' ')
          v++;
        this->rtsp_content_base_ = v;
      } else if (strncasecmp(line, "Session:", 8) == 0) {
        const char *v = line + 8;
        while (*v == ' ')
          v++;
        const char *e = v;
        while (*e != '\0' && *e != ';' && *e != ' ')
          e++;
        this->rtsp_session_.assign(v, e - v);
      } else if (strncasecmp(line, "WWW-Authenticate:", 17) == 0 && strstr(line, "Digest") != nullptr) {
        realm = auth_param_(line, "realm");
        nonce = auth_param_(line, "nonce");
      }
    }
    if (content_length > 0) {
      if (body != nullptr) {
        body->resize(content_length);
        if (!this->read_exact_((uint8_t *) &(*body)[0], content_length))
          return -1;
      } else if (!this->skip_bytes_(content_length)) {
        return -1;
      }
    }
    if (status == 401 && attempt == 0 && !nonce.empty()) {
      this->digest_realm_ = realm;
      this->digest_nonce_ = nonce;
      continue;
    }
    return status;
  }
  return 401;
}

bool MjpegTft::rtsp_connect_() {
  this->rtsp_cseq_ = 0;
  this->rtsp_session_.clear();
  this->rtsp_content_base_.clear();
  this->rtp_frame_ok_ = false;

  std::string sdp;
  int status = this->rtsp_request_("DESCRIBE", this->rtsp_uri_, "Accept: application/sdp\r\n", &sdp);
  if (status != 200) {
    ESP_LOGW(TAG, "RTSP DESCRIBE failed (status %d)", status);
    this->disconnect_();
    return false;
  }
  size_t video = sdp.find("m=video");
  if (video == std::string::npos || sdp.find(" 26", video) == std::string::npos) {
    ESP_LOGW(TAG, "RTSP stream has no JPEG video track (set the camera's stream to MJPEG)");
    this->disconnect_();
    return false;
  }
  std::string base = this->rtsp_content_base_.empty() ? this->rtsp_uri_ : this->rtsp_content_base_;
  std::string track = base;
  size_t ctl = sdp.find("a=control:", video);
  if (ctl != std::string::npos) {
    size_t end = sdp.find_first_of("\r\n", ctl);
    std::string c = sdp.substr(ctl + 10, end == std::string::npos ? std::string::npos : end - ctl - 10);
    if (c.compare(0, 7, "rtsp://") == 0) {
      track = c;
    } else if (!c.empty() && c != "*") {
      track = base + (base.back() == '/' ? "" : "/") + c;
    }
  }

  status = this->rtsp_request_("SETUP", track, "Transport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n", nullptr);
  if (status != 200 || this->rtsp_session_.empty()) {
    ESP_LOGW(TAG, "RTSP SETUP failed (status %d)", status);
    this->disconnect_();
    return false;
  }
  status = this->rtsp_request_("PLAY", this->rtsp_uri_, "Session: " + this->rtsp_session_ + "\r\nRange: npt=0.000-\r\n", nullptr);
  if (status != 200) {
    ESP_LOGW(TAG, "RTSP PLAY failed (status %d)", status);
    this->disconnect_();
    return false;
  }
  this->last_keepalive_ms_ = millis();
  if (!this->logged_connect_)
    ESP_LOGI(TAG, "Playing RTSP stream %s", this->rtsp_uri_.c_str());
  this->logged_connect_ = true;
  return true;
}

// Skips an RTSP message (e.g. the reply to a keep-alive) whose first byte has already been read.
bool MjpegTft::skip_rtsp_message_() {
  char line[160];
  if (!this->read_line_(line, sizeof(line)))
    return false;
  long content_length = 0;
  for (;;) {
    if (!this->read_line_(line, sizeof(line)))
      return false;
    if (line[0] == '\0')
      break;
    if (strncasecmp(line, "Content-Length:", 15) == 0)
      content_length = strtol(line + 15, nullptr, 10);
  }
  return content_length <= 0 || this->skip_bytes_(content_length);
}

size_t MjpegTft::build_jpeg_header_(uint8_t *out) {
  uint8_t luma[64], chroma[64];
  const uint8_t *lqt = luma, *cqt = chroma;
  if (this->rtp_q_ >= 128) {
    lqt = this->rtp_qtables_;
    cqt = this->rtp_qtables_ + 64;
  } else {
    int f = std::min<int>(std::max<int>(this->rtp_q_, 1), 99);
    int scale = this->rtp_q_ < 50 ? 5000 / f : 200 - f * 2;
    for (int i = 0; i < 64; i++) {
      luma[i] = (uint8_t) std::min(std::max((LUMA_Q[i] * scale + 50) / 100, 1), 255);
      chroma[i] = (uint8_t) std::min(std::max((CHROMA_Q[i] * scale + 50) / 100, 1), 255);
    }
  }
  uint8_t *p = out;
  auto put = [&p](std::initializer_list<uint8_t> bytes) {
    for (uint8_t b : bytes)
      *p++ = b;
  };
  auto put_n = [&p](const uint8_t *src, size_t n) {
    memcpy(p, src, n);
    p += n;
  };
  put({0xFF, 0xD8});
  put({0xFF, 0xDB, 0x00, 0x43, 0x00});
  put_n(lqt, 64);
  put({0xFF, 0xDB, 0x00, 0x43, 0x01});
  put_n(cqt, 64);
  if (this->rtp_dri_ != 0)
    put({0xFF, 0xDD, 0x00, 0x04, (uint8_t) (this->rtp_dri_ >> 8), (uint8_t) this->rtp_dri_});
  bool yuv420 = (this->rtp_type_ & 0x3F) == 1;
  put({0xFF, 0xC0, 0x00, 0x11, 0x08, (uint8_t) (this->rtp_height_ >> 8), (uint8_t) this->rtp_height_, (uint8_t) (this->rtp_width_ >> 8), (uint8_t) this->rtp_width_, 0x03});
  put({0x01, (uint8_t) (yuv420 ? 0x22 : 0x21), 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01});
  struct Huff {
    uint8_t id;
    const uint8_t *lens;
    const uint8_t *syms;
    size_t nsyms;
  };
  const Huff tables[] = {{0x00, LUM_DC_LENS, LUM_DC_SYMS, sizeof(LUM_DC_SYMS)}, {0x10, LUM_AC_LENS, LUM_AC_SYMS, sizeof(LUM_AC_SYMS)}, {0x01, CHM_DC_LENS, CHM_DC_SYMS, sizeof(CHM_DC_SYMS)}, {0x11, CHM_AC_LENS, CHM_AC_SYMS, sizeof(CHM_AC_SYMS)}};
  for (const auto &t : tables) {
    size_t len = 3 + 16 + t.nsyms;
    put({0xFF, 0xC4, (uint8_t) (len >> 8), (uint8_t) len, t.id});
    put_n(t.lens, 16);
    put_n(t.syms, t.nsyms);
  }
  put({0xFF, 0xDA, 0x00, 0x0C, 0x03, 0x01, 0x00, 0x02, 0x11, 0x03, 0x11, 0x00, 0x3F, 0x00});
  return p - out;
}

// Reads RTP packets until a complete JPEG frame is assembled. Returns its length (frame_ptr_ points to it), or -1 on a connection error. Frames are dropped while more data is already waiting, so the picture never lags behind.
int MjpegTft::read_rtsp_frame_() {
  for (;;) {
    if (millis() - this->last_keepalive_ms_ > 25000) {
      std::string req = "GET_PARAMETER " + this->rtsp_uri_ + " RTSP/1.0\r\nCSeq: " + std::to_string(++this->rtsp_cseq_) + "\r\n" + this->rtsp_auth_("GET_PARAMETER", this->rtsp_uri_) + "Session: " + this->rtsp_session_ + "\r\n\r\n";
      lwip_send(this->sock_, req.data(), req.size(), 0);
      this->last_keepalive_ms_ = millis();
    }

    int c = this->read_byte_();
    if (c < 0) {
      ESP_LOGW(TAG, "RTSP: connection closed or timed out (errno %d)", errno);
      return -1;
    }
    if (c != '$') {
      ESP_LOGV(TAG, "RTSP: skipping non-RTP message (starts with 0x%02x)", c);
      if (!this->skip_rtsp_message_())
        return -1;
      continue;
    }
    uint8_t ih[3];
    if (!this->read_exact_(ih, 3))
      return -1;
    size_t len = ih[1] << 8 | ih[2];
    if (ih[0] != 0 || len < 12 + 8) {
      if (!this->skip_bytes_(len))
        return -1;
      continue;
    }

    uint8_t rtp[12];
    if (!this->read_exact_(rtp, 12))
      return -1;
    len -= 12;
    size_t csrc = (rtp[0] & 0x0F) * 4;
    bool has_ext = rtp[0] & 0x10;
    bool has_pad = rtp[0] & 0x20;
    bool marker = rtp[1] & 0x80;
    if (csrc > len)
      return -1;
    if (!this->skip_bytes_(csrc))
      return -1;
    len -= csrc;
    if (has_ext) {
      uint8_t e[4];
      if (len < 4 || !this->read_exact_(e, 4))
        return -1;
      size_t ext_len = (e[2] << 8 | e[3]) * 4;
      if (ext_len + 4 > len || !this->skip_bytes_(ext_len))
        return -1;
      len -= 4 + ext_len;
    }

    uint8_t jh[8];
    if (len < 8 || !this->read_exact_(jh, 8))
      return -1;
    len -= 8;
    uint32_t off = jh[1] << 16 | jh[2] << 8 | jh[3];
    uint8_t type = jh[4], q = jh[5];
    uint16_t dri = 0;
    if (type >= 64 && type <= 127) {
      uint8_t r[4];
      if (len < 4 || !this->read_exact_(r, 4))
        return -1;
      len -= 4;
      dri = r[0] << 8 | r[1];
    }
    if (off == 0) {
      this->rtp_frame_ok_ = (type & 0x3F) <= 1;  // only the baseline types 0 (4:2:2) and 1 (4:2:0) exist in practice
      this->rtp_expected_off_ = 0;
      this->rtp_type_ = type;
      this->rtp_q_ = q;
      this->rtp_width_ = jh[6] * 8;
      this->rtp_height_ = jh[7] * 8;
      this->rtp_dri_ = dri;
      if (q >= 128) {
        uint8_t qh[4];
        if (len < 4 || !this->read_exact_(qh, 4))
          return -1;
        len -= 4;
        size_t qlen = qh[2] << 8 | qh[3];
        if (qlen > len)
          return -1;
        if (qlen == 128 && qh[1] == 0) {
          if (!this->read_exact_(this->rtp_qtables_, 128))
            return -1;
          this->rtp_qtables_valid_ = true;
        } else {
          if (!this->skip_bytes_(qlen))
            return -1;
          if (qlen != 0 || !this->rtp_qtables_valid_)
            this->rtp_frame_ok_ = false;  // 16 bit tables are not supported
        }
        len -= qlen;
      }
    }

    size_t pos = JPEG_HDR_RESERVE + off;
    if (!this->rtp_frame_ok_ || off != this->rtp_expected_off_ || pos + len + 2 > this->max_frame_size_) {
      this->rtp_frame_ok_ = false;
      if (!this->skip_bytes_(len))
        return -1;
    } else {
      if (!this->read_exact_(this->frame_buf_ + pos, len))
        return -1;
      size_t n = len;
      if (has_pad && n > 0) {
        uint8_t pad = this->frame_buf_[pos + n - 1];
        n = pad <= n ? n - pad : 0;
      }
      this->rtp_expected_off_ = off + n;
    }

    if (!marker)
      continue;
    bool ok = this->rtp_frame_ok_ && this->rtp_expected_off_ > 2;
    this->rtp_frame_ok_ = false;
    if (!ok)
      continue;

    size_t end = JPEG_HDR_RESERVE + this->rtp_expected_off_;
    if (!(this->frame_buf_[end - 2] == 0xFF && this->frame_buf_[end - 1] == 0xD9)) {
      this->frame_buf_[end++] = 0xFF;
      this->frame_buf_[end++] = 0xD9;
    }
    // Drop this frame if the next one is already (mostly) waiting: we are slower than the camera.
    int avail = 0;
    lwip_ioctl(this->sock_, FIONREAD, &avail);
    avail += (int) (this->rx_len_ - this->rx_pos_);
    if ((size_t) avail > end - JPEG_HDR_RESERVE) {
      this->dropped_++;
      continue;
    }
    uint8_t header[640];
    size_t header_len = this->build_jpeg_header_(header);
    uint8_t *start = this->frame_buf_ + JPEG_HDR_RESERVE - header_len;
    memcpy(start, header, header_len);
    this->frame_ptr_ = start;
    return (int) (end - (JPEG_HDR_RESERVE - header_len));
  }
}

}  // namespace esphome::mjpeg_tft
