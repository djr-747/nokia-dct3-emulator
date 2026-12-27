/* A finite, looping line-level test source. The caller owns the immutable
 * RIFF bytes and serializes replacement with the audio clock. */
#ifndef DCT3_STEREO_WAVE_H
#define DCT3_STEREO_WAVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum { STEREO_WAVE_LIMIT = 32 * 1024 * 1024 };

typedef struct {
    const uint8_t *samples;
    size_t bytes, offset;
    uint64_t frames;
} StereoWave;

static inline uint16_t stereo_wave_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static inline uint32_t stereo_wave_u32(const uint8_t *p)
{
    return stereo_wave_u16(p) | ((uint32_t)stereo_wave_u16(p + 2) << 16);
}

static inline bool stereo_wave_open(StereoWave *wave, const uint8_t *data, size_t bytes,
                                    uint32_t rate)
{
    if (!wave || !data || bytes < 12 || bytes > STEREO_WAVE_LIMIT ||
        memcmp(data, "RIFF", 4) || stereo_wave_u32(data + 4) != bytes - 8 ||
        memcmp(data + 8, "WAVE", 4))
        return false;
    bool format = false;
    StereoWave next = {0};
    for (size_t at = 12; at < bytes; ) {
        if (bytes - at < 8)
            return false;
        const uint8_t *tag = data + at, *chunk = tag + 8;
        size_t n = stereo_wave_u32(tag + 4);
        at += 8;
        if (n > bytes - at || n + (n & 1) > bytes - at)
            return false;
        if (!memcmp(tag, "fmt ", 4)) {
            if (format || n < 16 || stereo_wave_u16(chunk) != 1 ||
                stereo_wave_u16(chunk + 2) != 2 || stereo_wave_u32(chunk + 4) != rate ||
                stereo_wave_u32(chunk + 8) != 4u * rate ||
                stereo_wave_u16(chunk + 12) != 4 || stereo_wave_u16(chunk + 14) != 16)
                return false;
            format = true;
        } else if (!memcmp(tag, "data", 4)) {
            if (next.samples || !n || (n & 3))
                return false;
            next.samples = chunk;
            next.bytes = n;
        }
        at += n + (n & 1);
    }
    if (!format || !next.samples)
        return false;
    *wave = next;
    return true;
}

static inline void stereo_wave_next(void *opaque, int16_t channels[2])
{
    StereoWave *wave = opaque;
    const uint8_t *p = wave->samples + wave->offset;
    channels[0] = (int16_t)stereo_wave_u16(p);
    channels[1] = (int16_t)stereo_wave_u16(p + 2);
    ++wave->frames;
    wave->offset += 4;
    if (wave->offset == wave->bytes)
        wave->offset = 0;
}

#endif
