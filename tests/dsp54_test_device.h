#ifndef DCT3_TEST_DSP54_DEVICE_H
#define DCT3_TEST_DSP54_DEVICE_H

#include <assert.h>
#include "dsp/c54x/dsp54_device.h"
#include "dsp/host/dsp_hpi.h"

/* Keep the die's real memory map. Only shorten the supplied ROM prefix. */
static inline Dsp54 *dsp54_fixture_image(Dsp54ImageId id,
                                         const uint8_t *bytes, size_t size)
{
    Dsp54ImageSpec spec = *dsp54_image_spec(id);
    spec.geometry.file_bytes = size;
    spec.geometry.loaded_words = size / 2u;
    return dsp54_open_image(&spec, bytes, size, NULL);
}

static inline Dsp54 *dsp54_fixture_blank(Dsp54ImageId id)
{
    static const uint8_t zero[2] = {0};
    return dsp54_fixture_image(id, zero, sizeof zero);
}

static inline void dsp54_fixture_hpi_write(Dsp54 *dsp, uint16_t word, uint16_t value)
{
    dsp54_hpi_write(dsp, DSP_HPI_HOST_BASE + 2u * (word - DSP_HPI_DATA_BASE), value);
}

enum { DSP_FIXTURE_PC = 0x0e00 };

/* A synthetic program uses the same RAM overlay as an MCU upload.
 * Reset before raising any test IRQ. It preserves the uploaded words. */
static inline void dsp54_fixture_program(Dsp54 *dsp, const uint8_t *bytes, size_t size)
{
    assert(size && !(size & 1u));
    assert(size / 2u <= DSP_HPI_DATA_BASE + DSP_HPI_WORD_COUNT - DSP_FIXTURE_PC);
    for (size_t i = 0; i < size; i += 2)
        dsp54_fixture_hpi_write(dsp, DSP_FIXTURE_PC + i / 2,
                                (uint16_t)(bytes[i] << 8 | bytes[i + 1]));
    dsp54_warm_reset(dsp, DSP_FIXTURE_PC);
}

/* Issue ST #k, *(addr). Successive stores form one guest program, so
 * pending interrupts and peripheral state survive between instructions. */
static inline int dsp54_fixture_guest_store(Dsp54 *dsp, uint16_t address, uint16_t value)
{
    if (!dsp)
        return 0;
    Dsp54Status status;
    dsp54_status(dsp, &status);
    uint16_t pc = status.pc;
    if (pc < DSP_FIXTURE_PC || pc > DSP_HPI_DATA_BASE + DSP_HPI_WORD_COUNT - 3) {
        pc = DSP_FIXTURE_PC;
        dsp54_warm_reset(dsp, pc);
    }
    dsp54_fixture_hpi_write(dsp, pc, 0x76f8);
    dsp54_fixture_hpi_write(dsp, pc + 1, address);
    dsp54_fixture_hpi_write(dsp, pc + 2, value);
    return dsp54_step_cycles(dsp, 3) == 1;
}

#endif
