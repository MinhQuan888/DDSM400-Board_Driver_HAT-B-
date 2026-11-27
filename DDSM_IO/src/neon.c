#include "neon.h"

#include <stdlib.h>
#include <string.h>

#include "driver/rmt_tx.h"
#include "esp_rom_sys.h"

/* Byte order sent on the wire. Most WS2812/WS2811 strips use GRB.
 * If "red" shows green, change to NEON_ORDER_RGB; if it shows blue, NEON_ORDER_BRG. */
#define NEON_ORDER_GRB 0
#define NEON_ORDER_RGB 1
#define NEON_ORDER_BRG 2
#ifndef NEON_ORDER
#define NEON_ORDER NEON_ORDER_GRB
#endif

#define RMT_RES_HZ 10000000      /* 1 tick = 0.1 us */

static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_enc;
static uint8_t *s_buf;
static int s_max;

bool neon_init(int gpio, int max_pixels)
{
    rmt_tx_channel_config_t ch = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
    };
    /* WS281x 800 kHz: "0" = 0.3 us high + 0.9 us low, "1" = 0.9 us high + 0.3 us low */
    rmt_bytes_encoder_config_t enc = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
        .flags.msb_first = 1,
    };

    s_max = max_pixels;
    s_buf = calloc((size_t)max_pixels, 3);
    if (s_buf == NULL ||
        rmt_new_tx_channel(&ch, &s_chan) != ESP_OK ||
        rmt_new_bytes_encoder(&enc, &s_enc) != ESP_OK ||
        rmt_enable(s_chan) != ESP_OK) {
        return false;
    }
    return true;
}

static bool neon_write(uint8_t r, uint8_t g, uint8_t b, int first, int count,
                       int frame_pixels)
{
    if (s_buf == NULL) {
        return false;
    }

    uint8_t c0, c1, c2;
#if NEON_ORDER == NEON_ORDER_RGB
    c0 = r; c1 = g; c2 = b;
#elif NEON_ORDER == NEON_ORDER_BRG
    c0 = b; c1 = r; c2 = g;
#else
    c0 = g; c1 = r; c2 = b;
#endif
    int end = first + count;
    memset(s_buf, 0, (size_t)first * 3);
    for (int i = first; i < end; i++) {
        s_buf[3 * i]     = c0;
        s_buf[3 * i + 1] = c1;
        s_buf[3 * i + 2] = c2;
    }
    memset(s_buf + 3 * end, 0, (size_t)(frame_pixels - end) * 3);

    rmt_transmit_config_t tx = { .loop_count = 0 };
    if (rmt_transmit(s_chan, s_enc, s_buf, (size_t)frame_pixels * 3, &tx) != ESP_OK ||
        rmt_tx_wait_all_done(s_chan, 100) != ESP_OK) {
        return false;
    }
    esp_rom_delay_us(300);             /* >280 us low = latch / reset */
    return true;
}

bool neon_fill(uint8_t r, uint8_t g, uint8_t b, int count)
{
    if (count <= 0 || count > s_max) {
        count = s_max;
    }
    return neon_write(r, g, b, 0, count, count);
}

bool neon_span(uint8_t r, uint8_t g, uint8_t b, int first, int count)
{
    if (first < 0 || first >= s_max || count <= 0 || count > s_max - first) {
        return false;
    }
    return neon_write(r, g, b, first, count, s_max);
}
