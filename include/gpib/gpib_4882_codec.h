#ifndef GPIB_4882_CODEC_H
#define GPIB_4882_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Optional device-data codecs. Spans are logical DABs, not inverted GPIO.
 * Input and output buffers must be distinct. No NUL is appended.
 * Writers return zero on failure and leave the destination unchanged. */

/* 7.7.4 / 8.7.5-7. One complete unsigned token, radix 2, 8 or 16. */
bool gpib_4882_parse_radix(const char *src, size_t n, uint64_t *value);
size_t gpib_4882_format_radix(char *dst, size_t cap, unsigned radix, uint64_t value);

/* 7.7.5 / 8.7.8. Decode either delimiter. Encode with double quotes. */
bool gpib_4882_unquote(char *dst, size_t cap, const char *src, size_t n, size_t *used);
size_t gpib_4882_quote(char *dst, size_t cap, const char *src, size_t n);

/* 7.7.6 / 8.7.9-10. One standalone block ending in END. For definite
 * input, NL before END is optional. Output always includes the final NL,
 * to be sent with EOI. Parsing returns a borrowed view into src. */
bool gpib_4882_parse_block(const uint8_t *src, size_t n, const uint8_t **data, size_t *len);
size_t gpib_4882_format_block(uint8_t *dst, size_t cap, const uint8_t *data,
                              size_t len, bool indefinite);

/* 9.2. Width is the available field size in bytes (1, 2, 4, 8). */
bool gpib_4882_put_uint(uint8_t *dst, size_t width, uint64_t value);
bool gpib_4882_get_uint(const uint8_t *src, size_t width, uint64_t *value);
bool gpib_4882_put_int(uint8_t *dst, size_t width, int64_t value);
bool gpib_4882_get_int(const uint8_t *src, size_t width, int64_t *value);

/* 9.3. IEEE 754 binary32/64 hosts with matching integer/FP byte order.
 * Use put/get_uint directly for raw payloads (including signaling NaNs). */
void gpib_4882_put_f32(uint8_t dst[4], float value);
void gpib_4882_put_f64(uint8_t dst[8], double value);
float gpib_4882_get_f32(const uint8_t src[4]);
double gpib_4882_get_f64(const uint8_t src[8]);

#ifdef __cplusplus
}
#endif
#endif
