/* ESP32-C3 <-> PN5180 SPI 桥
 *
 * 主机(树莓派)通过 USB-Serial/JTAG 发送定长帧，本固件负责
 * PN5180 的时序细节：CS 拉低→2ms→SPI 传输→等 BUSY 变高→CS 拉高→1ms→等 BUSY 变低
 *
 * 帧格式 (主机 -> C3):
 *   0xA5 | cmd | len | payload[len]
 * 应答 (C3 -> 主机):
 *   0xA5 | cmd|0x80 | len | payload[len]
 *
 * 命令:
 *   0x01 PING        无载荷              -> [ver_hi, ver_lo]
 *   0x02 STAT        无载荷              -> [busy, rst, speed(4B LE)]
 *   0x10 XFER_W      len 字节数据        -> [status]      0=ok 1/2/3=错
 *   0x11 XFER_R      len = 要读的字节数  -> [status, data...]
 *   0x12 DELAY       u16 LE 毫秒         -> [0]
 *   0x13 RST         [0|1]               -> [0]
 *   0x14 RESET_PULSE 无载荷              -> [0]
 *   0x15 SET_SPEED   u32 LE Hz           -> [0|1]
 *   0x16 SCAN       无载荷              -> [lv_up(3),lv_dn(3),lv_up(7),lv_dn(7),
 *                                            lv_up(10),lv_dn(10)]
 *                                          每脚先拉上读、再拉下读，看完自动恢复
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ---- 接线（可改这里重新编译）---- */
#define PIN_SCK   4
#define PIN_MOSI  6
#define PIN_MISO  5
#define PIN_CS    7
#define PIN_BUSY  10
#define PIN_RST   3

#define MAGIC       0xA5
#define FW_VER_HI   1
#define FW_VER_LO   2
#define MAXPAYLOAD  250

static spi_device_handle_t s_spi;
static uint32_t s_speed = 1000000;

static inline void delay_us(uint32_t us) { esp_rom_delay_us(us); }

static bool wait_busy(int level, uint32_t timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_BUSY) != level) {
        if ((esp_timer_get_time() - t0) / 1000 > (int64_t)timeout_ms) {
            return false;
        }
    }
    return true;
}

/* 0=ok, 1=前置BUSY超时, 2=SPI错误, 3=发送后BUSY未起来 */
static int spi_frame(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (!wait_busy(0, 300)) return 1;
    gpio_set_level(PIN_CS, 0);
    delay_us(2000);

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = len * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    esp_err_t e = spi_device_polling_transmit(s_spi, &t);
    if (e != ESP_OK) {
        gpio_set_level(PIN_CS, 1);
        return 2;
    }
    bool saw_high = wait_busy(1, 300);
    gpio_set_level(PIN_CS, 1);
    delay_us(1000);
    wait_busy(0, 300);
    return saw_high ? 0 : 3;
}

static void reply(uint8_t cmd, const uint8_t *data, size_t len)
{
    uint8_t hdr[3] = { MAGIC, (uint8_t)(cmd | 0x80), (uint8_t)len };
    usb_serial_jtag_write_bytes(hdr, 3, pdMS_TO_TICKS(200));
    if (len) {
        usb_serial_jtag_write_bytes(data, len, pdMS_TO_TICKS(200));
    }
}

static bool read_n(uint8_t *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        int r = usb_serial_jtag_read_bytes(buf + got, n - got, pdMS_TO_TICKS(2000));
        if (r <= 0) return false;
        got += (size_t)r;
    }
    return true;
}

static void hw_init(void)
{
    gpio_config_t io = { 0 };
    io.mode = GPIO_MODE_OUTPUT;
    io.pin_bit_mask = (1ULL << PIN_CS) | (1ULL << PIN_RST);
    gpio_config(&io);

    gpio_config_t in = { 0 };
    in.mode = GPIO_MODE_INPUT;
    in.pin_bit_mask = (1ULL << PIN_BUSY);
    in.pull_up_en = GPIO_PULLUP_DISABLE;
    in.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&in);

    gpio_set_level(PIN_CS, 1);
    gpio_set_level(PIN_RST, 1);

    spi_bus_config_t bus = { 0 };
    bus.mosi_io_num = PIN_MOSI;
    bus.miso_io_num = PIN_MISO;
    bus.sclk_io_num = PIN_SCK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 512;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = { 0 };
    dev.clock_speed_hz = (int)s_speed;
    dev.mode = 0;
    dev.spics_io_num = -1;      /* CS 由本固件手动控制 */
    dev.queue_size = 1;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &s_spi));
}

static void serial_init(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = 2048,
        .rx_buffer_size = 2048,
    };
    usb_serial_jtag_driver_install(&cfg);
}

/* 把 CS/RST 恢复成输出、BUSY 恢复成不带上下拉的输入 */
static void restore_gpio(void)
{
    gpio_config_t o = { 0 };
    o.mode = GPIO_MODE_OUTPUT;
    o.pin_bit_mask = (1ULL << PIN_CS) | (1ULL << PIN_RST);
    gpio_config(&o);
    gpio_set_level(PIN_CS, 1);
    gpio_set_level(PIN_RST, 1);

    gpio_config_t i = { 0 };
    i.mode = GPIO_MODE_INPUT;
    i.pin_bit_mask = (1ULL << PIN_BUSY);
    gpio_config(&i);
}

/* 用指定上下拉读一次引脚电平 */
static uint8_t read_pull(int pin, int pull /*0=无 1=上拉 2=下拉*/)
{
    gpio_config_t c = { 0 };
    c.mode = GPIO_MODE_INPUT;
    c.pin_bit_mask = (1ULL << pin);
    c.pull_up_en = (pull == 1) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    c.pull_down_en = (pull == 2) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    gpio_config(&c);
    delay_us(3000);
    uint8_t v = (uint8_t)gpio_get_level(pin);
    return v;
}

void app_main(void)
{
    hw_init();
    serial_init();

    uint8_t buf[MAXPAYLOAD];
    uint8_t out[MAXPAYLOAD + 1];
    static uint8_t txbuf[MAXPAYLOAD];

    for (;;) {
        uint8_t b = 0;
        if (usb_serial_jtag_read_bytes(&b, 1, portMAX_DELAY) <= 0) continue;
        if (b != MAGIC) continue;

        uint8_t hdr[2];
        if (!read_n(hdr, 2)) continue;
        uint8_t cmd = hdr[0];
        uint8_t len = hdr[1];
        if (len > MAXPAYLOAD) continue;
        if (len && !read_n(buf, len)) continue;

        switch (cmd) {
        case 0x01: {                    /* PING */
            uint8_t r[2] = { FW_VER_HI, FW_VER_LO };
            reply(cmd, r, 2);
            break;
        }
        case 0x02: {                    /* STAT */
            out[0] = (uint8_t)gpio_get_level(PIN_BUSY);
            out[1] = (uint8_t)gpio_get_level(PIN_RST);
            memcpy(out + 2, &s_speed, 4);
            reply(cmd, out, 6);
            break;
        }
        case 0x10: {                    /* XFER_W */
            int st = spi_frame(buf, NULL, len);
            out[0] = (uint8_t)st;
            reply(cmd, out, 1);
            break;
        }
        case 0x11: {                    /* XFER_R: len = 字节数（收发分离缓冲） */
            memcpy(txbuf, buf, len);
            memset(out, 0xFF, sizeof(out));
            int st = spi_frame(txbuf, out + 1, len);
            out[0] = (uint8_t)st;
            reply(cmd, out, (size_t)len + 1);
            break;
        }
        case 0x19: {                    /* CLOCK_IDLE: CS 低时送 len 个 0x00, 看 MISO 空闲电平 */
            memset(out, 0xFF, sizeof(out));
            memset(txbuf, 0x00, (len > 0 && len <= 16) ? len : 8);
            int st = spi_frame(txbuf, out + 1, (len > 0 && len <= 16) ? len : 8);
            out[0] = (uint8_t)st;
            reply(cmd, out, ((len > 0 && len <= 16) ? len : 8) + 1);
            break;
        }
        case 0x12: {                    /* DELAY ms */
            uint32_t ms = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8);
            delay_us(ms * 1000);
            out[0] = 0;
            reply(cmd, out, 1);
            break;
        }
        case 0x13: {                    /* RST */
            gpio_set_level(PIN_RST, buf[0] ? 1 : 0);
            out[0] = 0;
            reply(cmd, out, 1);
            break;
        }
        case 0x14: {                    /* RESET_PULSE */
            gpio_set_level(PIN_RST, 0);
            delay_us(20000);
            gpio_set_level(PIN_RST, 1);
            delay_us(30000);
            out[0] = 0;
            reply(cmd, out, 1);
            break;
        }
        case 0x15: {                    /* SET_SPEED */
            uint32_t hz;
            memcpy(&hz, buf, 4);
            if (hz < 100000) hz = 100000;
            if (hz > 7000000) hz = 7000000;
            spi_device_interface_config_t d = { 0 };
            d.clock_speed_hz = (int)hz;
            d.mode = 0;
            d.spics_io_num = -1;
            d.queue_size = 1;
            spi_bus_remove_device(s_spi);
            esp_err_t e = spi_bus_add_device(SPI2_HOST, &d, &s_spi);
            if (e == ESP_OK) s_speed = hz;
            out[0] = (e == ESP_OK) ? 0 : 1;
            reply(cmd, out, 1);
            break;
        }
        case 0x16: {                    /* SCAN: RST / CS / BUSY 上下拉对比 */
            const int pins[3] = { PIN_RST, PIN_CS, PIN_BUSY };
            for (int k = 0; k < 3; k++) {
                out[k * 2]     = read_pull(pins[k], 1);
                out[k * 2 + 1] = read_pull(pins[k], 2);
            }
            restore_gpio();
            reply(cmd, out, 6);
            break;
        }
        case 0x17: {                    /* PINPROBE: payload=脚号列表 -> 每脚回 up,dn */
            int n = len;
            if (n > 32) n = 32;
            for (int k = 0; k < n; k++) {
                int p = buf[k];
                if (p > 21) { out[k * 2] = 0xFF; out[k * 2 + 1] = 0xFF; continue; }
                out[k * 2]     = read_pull(p, 1);
                out[k * 2 + 1] = read_pull(p, 2);
            }
            restore_gpio();
            reply(cmd, out, n * 2);
            break;
        }
        case 0x18: {                    /* REBOOT: 回一帧后软复位 */
            out[0] = 0;
            reply(cmd, out, 1);
            vTaskDelay(pdMS_TO_TICKS(50));
            esp_restart();
            break;
        }
        default:
            out[0] = 0xFF;
            reply(cmd, out, 1);
            break;
        }
    }
}
