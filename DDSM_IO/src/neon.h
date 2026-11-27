#ifndef NEON_H
#define NEON_H

#include <stdbool.h>
#include <stdint.h>

/* Addressable LED strip (WS2812 / WS2811 / SK6812 "neon pixel") on one GPIO, via RMT. */
bool neon_init(int gpio, int max_pixels);
/* Set every pixel to one colour (0..255 each) and send it to the strip. */
bool neon_fill(uint8_t r, uint8_t g, uint8_t b, int count);
/* Light a range starting at the zero-based pixel index and clear the rest. */
bool neon_span(uint8_t r, uint8_t g, uint8_t b, int first, int count);

#endif
