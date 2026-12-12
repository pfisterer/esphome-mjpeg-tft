"""Streams a camera feed (RTSP with MJPEG, HTTP MJPEG or single JPEG images) directly onto an ILI9488 SPI display, without a framebuffer."""

from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import sensor, spi
from esphome.components.esp32 import add_idf_component
import esphome.config_validation as cv
from esphome.const import (
    CONF_DC_PIN,
    CONF_ID,
    CONF_PASSWORD,
    CONF_RESET_PIN,
    CONF_ROTATION,
    CONF_URL,
    CONF_USERNAME,
    STATE_CLASS_MEASUREMENT,
)

DEPENDENCIES = ["network", "spi"]
AUTO_LOAD = ["sensor"]

CONF_INIT_DISPLAY = "init_display"
CONF_SCALE = "scale"
CONF_MAX_FRAME_SIZE = "max_frame_size"
CONF_FPS = "fps"
CONF_BEARER_TOKEN = "bearer_token"
CONF_CROP_X = "crop_x"
CONF_CROP_Y = "crop_y"
CONF_COLOR_ORDER = "color_order"
CONF_FALLBACK_URL = "fallback_url"
CONF_FALLBACK_SCALE = "fallback_scale"

mjpeg_tft_ns = cg.esphome_ns.namespace("mjpeg_tft")
MjpegTft = mjpeg_tft_ns.class_("MjpegTft", cg.PollingComponent, spi.SPIDevice)
StartAction = mjpeg_tft_ns.class_("StartAction", automation.Action)
StopAction = mjpeg_tft_ns.class_("StopAction", automation.Action)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MjpegTft),
            cv.Required(CONF_URL): cv.url,
            cv.Optional(CONF_FALLBACK_URL): cv.url,
            cv.Optional(CONF_FALLBACK_SCALE): cv.one_of(1, 2, 4, 8, int=True),
            cv.Exclusive(CONF_USERNAME, "auth"): cv.string,
            cv.Optional(CONF_PASSWORD): cv.string,
            cv.Exclusive(CONF_BEARER_TOKEN, "auth"): cv.string,
            cv.Required(CONF_DC_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_RESET_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_INIT_DISPLAY, default=True): cv.boolean,
            cv.Optional("mosi_pin"): cv.invalid("Since v2.0.0 the display hangs on an spi: bus; use spi_id, cs_pin and data_rate"),
            cv.Optional("clk_pin"): cv.invalid("Since v2.0.0 the display hangs on an spi: bus; use spi_id, cs_pin and data_rate"),
            cv.Optional("spi_frequency"): cv.invalid("Since v2.0.0 use data_rate"),
            cv.Optional(CONF_ROTATION, default=90): cv.one_of(0, 90, 180, 270, int=True),
            cv.Optional(CONF_SCALE, default=1): cv.one_of(1, 2, 4, 8, int=True),
            cv.Optional(CONF_CROP_X, default="center"): cv.one_of("left", "center", "right", lower=True),
            cv.Optional(CONF_CROP_Y, default="center"): cv.one_of("top", "center", "bottom", lower=True),
            cv.Optional(CONF_COLOR_ORDER, default="rgb"): cv.one_of("rgb", "bgr", lower=True),
            cv.Optional(CONF_MAX_FRAME_SIZE, default=65536): cv.int_range(min=8192, max=180000),
            cv.Optional(CONF_FPS): sensor.sensor_schema(
                unit_of_measurement="fps",
                icon="mdi:camera-iris",
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
        }
    )
    .extend(cv.polling_component_schema("5s"))
    .extend(spi.spi_device_schema(cs_pin_required=True, default_data_rate="40MHz")),
    cv.only_on_esp32,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await spi.register_spi_device(var, config, write_only=True)

    cg.add(var.set_url(config[CONF_URL]))
    if CONF_FALLBACK_URL in config:
        cg.add(var.set_fallback(config[CONF_FALLBACK_URL], config.get(CONF_FALLBACK_SCALE, config[CONF_SCALE])))
    if CONF_USERNAME in config:
        cg.add(var.set_credentials(config[CONF_USERNAME], config.get(CONF_PASSWORD, "")))
    if CONF_BEARER_TOKEN in config:
        cg.add(var.set_bearer_token(config[CONF_BEARER_TOKEN]))
    cg.add(var.set_dc_pin(await cg.gpio_pin_expression(config[CONF_DC_PIN])))
    if CONF_RESET_PIN in config:
        cg.add(var.set_reset_pin(await cg.gpio_pin_expression(config[CONF_RESET_PIN])))
    cg.add(var.set_init_display(config[CONF_INIT_DISPLAY]))
    cg.add(var.set_rotation(config[CONF_ROTATION]))
    cg.add(var.set_scale(config[CONF_SCALE]))
    align = {"left": 0, "top": 0, "center": 1, "right": 2, "bottom": 2}
    cg.add(var.set_crop(align[config[CONF_CROP_X]], align[config[CONF_CROP_Y]]))
    cg.add(var.set_bgr(config[CONF_COLOR_ORDER] == "bgr"))
    cg.add(var.set_max_frame_size(config[CONF_MAX_FRAME_SIZE]))
    if CONF_FPS in config:
        sens = await sensor.new_sensor(config[CONF_FPS])
        cg.add(var.set_fps_sensor(sens))

    cg.add_library("JPEGDEC", "1.8.4", "https://github.com/bitbank2/JPEGDEC#1.8.4")
    # JPEGDEC pulls in esp-dsp headers for its ESP32-S3 SIMD path (same as ESPHome's runtime_image).
    add_idf_component(name="espressif/esp-dsp", ref="1.8.2")


ACTION_SCHEMA = automation.maybe_simple_id({cv.GenerateID(): cv.use_id(MjpegTft)})


@automation.register_action("mjpeg_tft.start", StartAction, ACTION_SCHEMA, synchronous=True)
async def start_action_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    return var


@automation.register_action("mjpeg_tft.stop", StopAction, ACTION_SCHEMA, synchronous=True)
async def stop_action_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    return var
