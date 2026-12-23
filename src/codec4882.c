#include "gpib/gpib_4882_codec.h"
#include <float.h>
#include <string.h>

static unsigned ascii(char c) {
    return (unsigned char)c & 127u;
}

bool gpib_4882_parse_radix(const char *src, size_t n, uint64_t *value) {
    if (!src || !value || n < 3 || ascii(src[0]) != '#') return false;
    unsigned shift;
    switch (ascii(src[1]) | 32u) {
    case 'h': shift = 4; break;
    case 'q': shift = 3; break;
    case 'b': shift = 1; break;
    default: return false;
    }
    uint64_t v = 0;
    for (size_t i = 2; i < n; ++i) {
        unsigned c = ascii(src[i]);
        unsigned lo = c | 32u;
        unsigned d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (lo >= 'a' && lo <= 'f') d = lo - 'a' + 10u;
        else return false;
        if (d >= (1u << shift) || v > (UINT64_MAX >> shift)) return false;
        v = (v << shift) | d;
    }
    *value = v;
    return true;
}

size_t gpib_4882_format_radix(char *dst, size_t cap, unsigned radix, uint64_t value) {
    if (!dst || (radix != 2 && radix != 8 && radix != 16)) return 0;
    unsigned shift = radix == 2 ? 1 : radix == 8 ? 3 : 4;
    size_t n = 3;
    for (uint64_t v = value >> shift; v; v >>= shift) ++n;
    if (cap < n) return 0;
    dst[0] = '#';
    dst[1] = radix == 2 ? 'B' : radix == 8 ? 'Q' : 'H';
    for (size_t i = n; i > 2; value >>= shift)
        dst[--i] = "0123456789ABCDEF"[value & (radix - 1u)];
    return n;
}

bool gpib_4882_unquote(char *dst, size_t cap, const char *src, size_t n, size_t *used) {
    if (!dst || !src || !used || n < 2) return false;
    unsigned q = ascii(src[0]);
    if ((q != '"' && q != '\'') || ascii(src[n-1]) != q) return false;
    size_t count = 0;
    for (size_t i = 1; i < n-1; ++i) {
        if (ascii(src[i]) == q && (++i == n-1 || ascii(src[i]) != q)) return false;
        ++count;
    }
    if (count > cap) return false;
    *used = count;
    for (size_t i = 1; i < n-1; ++i) {
        *dst++ = (char)ascii(src[i]);
        if (ascii(src[i]) == q) ++i;
    }
    return true;
}

size_t gpib_4882_quote(char *dst, size_t cap, const char *src, size_t n) {
    if (!dst || !src || cap < 2 || n > cap-2) return 0;
    size_t total = n + 2;
    for (size_t i = 0; i < n; ++i) {
        if ((unsigned char)src[i] > 127) return 0;
        if (src[i] == '"') {
            if (total == cap) return 0;
            ++total;
        }
    }
    *dst++ = '"';
    for (size_t i = 0; i < n; ++i) {
        *dst++ = src[i];
        if (src[i] == '"') *dst++ = '"';
    }
    *dst = '"';
    return total;
}

bool gpib_4882_parse_block(const uint8_t *src, size_t n, const uint8_t **data, size_t *len) {
    if (!src || !data || !len || n < 3 || (src[0] & 127u) != '#') return false;
    unsigned digits = (src[1] & 127u) - '0';
    if (digits > 9 || n < digits + 2u) return false;
    size_t count = 0;
    for (unsigned i = 0; i < digits; ++i) {
        unsigned d = (src[2+i] & 127u) - '0';
        if (d > 9 || count > (SIZE_MAX - d) / 10u) return false;
        count = count * 10u + d;
    }
    size_t rest = n - digits - 2;
    if (!digits) count = rest - 1;
    if (count > rest) return false;
    if (rest != count && (rest - count != 1 || src[n-1] != '\n')) return false;
    *data = src + digits + 2;
    *len = count;
    return true;
}

size_t gpib_4882_format_block(uint8_t *dst, size_t cap, const uint8_t *data,
                              size_t len, bool indefinite) {
    if (!dst || (!data && len) || (!indefinite && len > 999999999u)) return 0;
    unsigned digits = 0;
    if (!indefinite) {
        size_t v = len;
        do { ++digits; v /= 10; } while (v);
    }
    if (cap < digits + 3u || len > cap - digits - 3u) return 0;
    dst[0] = '#';
    dst[1] = (uint8_t)('0' + digits);
    size_t v = len;
    for (unsigned i = digits; i; --i) {
        dst[i+1] = (uint8_t)('0' + v % 10);
        v /= 10;
    }
    if (len) memcpy(dst + 2 + digits, data, len);
    dst[2 + digits + len] = '\n';
    return 3 + digits + len;
}

static bool field(size_t width) {
    return width == 1 || width == 2 || width == 4 || width == 8;
}

bool gpib_4882_put_uint(uint8_t *dst, size_t width, uint64_t value) {
    if (!dst || !field(width) || (width < 8 && (value >> (8 * width)))) return false;
    while (width) {
        dst[--width] = (uint8_t)value;
        value >>= 8;
    }
    return true;
}

bool gpib_4882_get_uint(const uint8_t *src, size_t width, uint64_t *value) {
    if (!src || !value || !field(width)) return false;
    uint64_t v = 0;
    for (size_t i = 0; i < width; ++i) v = (v << 8) | src[i];
    *value = v;
    return true;
}

bool gpib_4882_put_int(uint8_t *dst, size_t width, int64_t value) {
    if (!field(width)) return false;
    uint64_t mask = UINT64_MAX >> (8 * (8 - width));
    int64_t limit = (int64_t)(mask >> 1);
    if (value > limit || value < -limit - 1) return false;
    return gpib_4882_put_uint(dst, width, (uint64_t)value & mask);
}

bool gpib_4882_get_int(const uint8_t *src, size_t width, int64_t *value) {
    uint64_t v;
    if (!value || !gpib_4882_get_uint(src, width, &v)) return false;
    uint64_t mask = UINT64_MAX >> (8 * (8 - width));
    *value = (src[0] & 128u) ? -1 - (int64_t)(mask ^ v) : (int64_t)v;
    return true;
}

_Static_assert(FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128 &&
               sizeof(float) == 4, "binary32 required");
_Static_assert(DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024 && sizeof(double) == 8,
               "binary64 required");

void gpib_4882_put_f32(uint8_t dst[4], float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    gpib_4882_put_uint(dst, 4, bits);
}

void gpib_4882_put_f64(uint8_t dst[8], double value) {
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    gpib_4882_put_uint(dst, 8, bits);
}

float gpib_4882_get_f32(const uint8_t src[4]) {
    uint64_t v = 0;
    gpib_4882_get_uint(src, 4, &v);
    uint32_t bits = (uint32_t)v;
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

double gpib_4882_get_f64(const uint8_t src[8]) {
    uint64_t bits = 0;
    gpib_4882_get_uint(src, 8, &bits);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
