#ifndef DCT3_DSP_HPI_H
#define DCT3_DSP_HPI_H

#include <stdint.h>

/* Correlated MCU aperture and DSP data words. Both sides address the
 * same cells across DSP hold, loader upload, and runtime. */
enum {
    DSP_HPI_HOST_BASE = 0x10000,
    DSP_HPI_DATA_BASE = 0x0800,
    DSP_HPI_WORD_COUNT = 0x0800,
    /* Word addresses in DSP data space. Each tail is followed by its head. */
    DSP_HPI_MDISND_TAIL = 0x0852,
    DSP_HPI_MDIRCV_TAIL = 0x08E4,
    DSP_HPI_HOST_BYTES = 2 * DSP_HPI_WORD_COUNT,
    DSP_HPI_HOST_LAST = DSP_HPI_HOST_BASE + DSP_HPI_HOST_BYTES - 1,
};

/* MCU byte addresses of the shared COBBA tone registers. Oscillator 1
 * carries a beep or the DTMF column, oscillator 2 the DTMF row.
 * A zero amplitude silences both oscillators. */
#define DCT3_TONE_OSC1 0x000100AEu   // reg 0x21 — osc1 freq (1/4 Hz)
#define DCT3_TONE_OSC2 0x000100B0u   // reg 0x22 — osc2 freq (1/4 Hz)
#define DCT3_TONE_AMP  0x000100B6u   // reg 0x25 — amplitude gate

static inline int dsp_hpi_mdi_cursor(uint16_t word)
{
    return (word & ~1u) == DSP_HPI_MDISND_TAIL ||
           (word & ~1u) == DSP_HPI_MDIRCV_TAIL;
}

static inline uint32_t dsp_hpi_host_address(uint32_t address, uint32_t alias_base)
{
    if (alias_base && address >= alias_base &&
        address - alias_base < DSP_HPI_HOST_BYTES)
        return DSP_HPI_HOST_BASE + (address - alias_base);
    return address;
}

static inline int dsp_hpi_host_contains(uint32_t address)
{
    return address - DSP_HPI_HOST_BASE < DSP_HPI_HOST_BYTES;
}

static inline int dsp_hpi_data_contains(uint16_t address)
{
    return address >= DSP_HPI_DATA_BASE &&
           address < DSP_HPI_DATA_BASE + DSP_HPI_WORD_COUNT;
}

/* Index of an address already checked against the host aperture. */
static inline uint32_t dsp_hpi_host_index(uint32_t address)
{
    return (address - DSP_HPI_HOST_BASE) >> 1;
}

/* Only committed receive words in [head, tail) belong to the host.
 * Treat invalid cursors, empty rings, and accesses that reach a cursor
 * or extend past the physical array as synchronized. */
static inline int dsp_hpi_ring_readable(unsigned first, unsigned count,
                                       unsigned base, unsigned slots,
                                       unsigned head, unsigned tail)
{
    if (!count || first - base >= slots || head - base >= slots || tail - base >= slots ||
        count > slots - (first - base))
        return 0;
    const unsigned published = (tail + slots - head) % slots;
    const unsigned offset = (first + slots - head) % slots;
    return offset < published && count <= published - offset;
}

/* Free send slots are [tail, head - 1) in ring order. The slot before
 * head must remain empty so publication cannot alias a full ring to empty. */
static inline int dsp_hpi_ring_writable(unsigned first, unsigned count,
                                       unsigned base, unsigned slots,
                                       unsigned head, unsigned tail)
{
    const unsigned head_offset = head - base;
    if (head_offset >= slots)
        return 0;
    const unsigned reserved = base + (head_offset ? head_offset - 1u : slots - 1u);
    return dsp_hpi_ring_readable(first, count, base, slots, tail, reserved);
}

/* The DSP sees a 16-bit word. A host LDRB selects the big-endian
 * lane, while STRB drives the same byte on both lanes (M4.lanes). */
static inline uint16_t dsp_hpi_read_lane(uint32_t address, int size, uint16_t word)
{
    if (size != 1) return word;
    return address & 1u ? word & 0xffu : word >> 8;
}

/* ARMv4 LDR reads the aligned pair with the high halfword first and
 * rotates the result using the original byte address. */
static inline uint32_t dsp_hpi_join_read32(uint32_t address, uint16_t high, uint16_t low)
{
    const uint32_t word = ((uint32_t)high << 16) | low;
    const unsigned rotate = (address & 3u) * 8u;
    return rotate ? (word >> rotate) | (word << (32u - rotate)) : word;
}

/* Both byte strobes reach DSPINT. Unlike the ARM interrupt controller,
 * DSPIF also accepts the same command in the low bits of a halfword. */
static inline int dsp_hpi_dspint_asserted(uint32_t address, int size, uint32_t value)
{
    return (address == 0x30000u || address == 0x30001u) &&
           size > 0 && (value & 4u);
}

typedef struct DspHpiWrite {
    uint16_t words[2];
    unsigned count;
} DspHpiWrite;

/* The modeled aperture transfers halfwords. A wide ARM store places
 * its high halfword at the lower address. The caller checks each word
 * against the aperture before storing it. */
static inline DspHpiWrite dsp_hpi_decode_write(int size, uint32_t value)
{
    if (size >= 4)
        return (DspHpiWrite){{ (uint16_t)(value >> 16), (uint16_t)value }, 2};
    if (size == 1) value = (uint8_t)value * 0x0101u;
    return (DspHpiWrite){{ (uint16_t)value, 0 }, 1};
}

#endif
