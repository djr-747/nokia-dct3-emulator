/* Test the opaque handset interface without any private firmware image. */
#include <assert.h>
#include <stdlib.h>
#include "dsp/c54x/dsp54_device.h"
#include "dsp/host/dsp_hpi.h"

static Dsp54 *phone(void)
{
    static const uint8_t bytes[65536 * 2] = { 0 };
    const Dsp54ImageSpec spec = {
        .status = DSP54_IMAGE_STATUS_SELECTABLE,
        .geometry = { .file_bytes = sizeof bytes, .loaded_words = 65536,
                      .address_words = 65536, .word_bits = 16, .ovly_end = 0x2800,
                      .word_order = DSP54_IMAGE_WORD_BE16 }
    };
    Dsp54 *d = dsp54_open_image(&spec, bytes, sizeof bytes, NULL);
    assert(d);
    return d;
}

static void upload(Dsp54 *d, uint16_t instruction)
{
    const uint16_t code[] = {
        0x7712, DSP_HPI_DATA_BASE + 6, /* STM #source,AR2 */
        0xec01, 0x7d92, 0x282d,        /* RPT #1 / MVDP *AR2+,282dh */
        0xf4e1, instruction, 0xf4e1
    };
    for (unsigned i = 0; i < sizeof code / sizeof *code; ++i)
        dsp54_hpi_write(d, DSP_HPI_HOST_BASE + 2 * i, code[i]);
    dsp54_warm_reset(d, DSP_HPI_DATA_BASE);
    assert(dsp54_step_cycles(d, 32) == 5);
    Dsp54Status status;
    dsp54_status(d, &status);
    assert(status.idle == 1 && status.ar[2] == DSP_HPI_DATA_BASE + 8);
}

static void expect_uploaded(Dsp54 *d, unsigned value)
{
    dsp54_warm_reset(d, 0x282d);
    assert(dsp54_step_cycles(d, 16) == 2);
    Dsp54Status s;
    dsp54_status(d, &s);
    assert(s.idle == 1 && s.acc_a == value);
}

static void pending_input(Dsp54 *d)
{
    Dsp54Status state;
    dsp54_status(d, &state);
    uint16_t mode = state.pmst;
    assert(!state.ifr && state.ifr_known == 0xffff);
    dsp54_host_interrupt_evidence(d, 20, DSP54_REQUEST_EDGE_POSSIBLE);
    dsp54_status(d, &state);
    assert(!state.ifr && state.ifr_known == 0xffef);
    dsp54_host_interrupt_evidence(d, 20, DSP54_REQUEST_EDGE_DEFINITE);
    dsp54_status(d, &state);
    assert(state.ifr == 0x10 && state.ifr_known == 0xffff && state.pmst == mode);
    dsp54_interrupt_clear(d, 20);
    dsp54_status(d, &state);
    assert(!state.ifr && state.ifr_known == 0xffff);
}

enum { SAMPLES = 672, INPUT = 0x27, BUFFER = 0x1200 };

static uint16_t receive(void *opaque, uint16_t port)
{
    unsigned *consumed = opaque;
    assert(port == INPUT && *consumed < SAMPLES);
    return (uint16_t)(0xa500 ^ (*consumed)++);
}

static void radio_block(void)
{
    const uint16_t code[] = {
        0x7716, BUFFER,        /* STM #buffer, AR6 */
        0xf070, SAMPLES - 1,   /* RPT #671 */
        0x74d6, INPUT,         /* PORTR 27h, *AR6+% with BK clear */
        0xf4e1                 /* IDLE 1 */
    };
    unsigned consumed = 0;
    Dsp54 *dsp = phone();
    dsp54_set_port_io_with_pc(dsp, receive, NULL, &consumed);
    for (unsigned i = 0; i < sizeof code / sizeof *code; ++i)
        dsp54_hpi_write(dsp, DSP_HPI_HOST_BASE + 2*i, code[i]);
    dsp54_cold_release(dsp, DSP_HPI_DATA_BASE);
    /* SWWSR=7fff gives nine clocks per repeated read. Split across
     * issues and check that all words arrived before IDLE retires. */
    for (unsigned left = SAMPLES * 9; left;) {
        unsigned clocks = left < 13 ? left : 13;
        dsp54_step_cycles(dsp, clocks);
        left -= clocks;
    }
    Dsp54Status status;
    dsp54_status(dsp, &status);
    assert(!status.idle && consumed == SAMPLES);
    dsp54_step_cycles(dsp, 13);
    dsp54_status(dsp, &status);
    assert(status.idle == 1 && consumed == SAMPLES);
    assert(status.ar[6] == BUFFER + SAMPLES);
    for (unsigned i = 0; i < SAMPLES; ++i)
        assert(dsp54_data_peek(dsp, BUFFER + i) == (0xa500 ^ i));
    dsp54_destroy(dsp);
}

/* A snapshot between adjacent pushes needs the live SP for the stack
 * write and the preceding SP for the next direct source address. */
static void stack_resume(void *image, size_t size)
{
    enum { TOP = 64, SP = DSP_HPI_DATA_BASE + TOP };
    const uint16_t code[] = {
        0x7718, SP, 0xf7be, 0xf495, 0xf495, /* STM #SP,SP / SSBX CPL / NOPs */
        0x4b07, 0x4b06, 0xf4e1              /* PSHD 7 / PSHD 6 / IDLE 1 */
    };
    Dsp54 *a = phone(), *b = phone();
    for (unsigned i = 0; i < sizeof code / sizeof *code; ++i)
        dsp54_hpi_write(a, DSP_HPI_HOST_BASE + 2 * i, code[i]);
    for (unsigned i = 5; i <= 7; ++i)
        dsp54_hpi_write(a, DSP_HPI_HOST_BASE + 2 * (TOP + i), 0x30 + i);
    dsp54_cold_release(a, DSP_HPI_DATA_BASE);
    assert(dsp54_step_cycles(a, 6) == 5);
    assert(dsp54_data_peek(a, SP - 1) == 0x37);
    assert(dsp54_device_save(a, image, size) == 0);
    dsp54_destroy(a);
    assert(dsp54_device_restore(b, image, size) == 0);
    assert(dsp54_step_cycles(b, 1) == 1);
    assert(dsp54_data_peek(b, SP - 2) == 0x36);
    dsp54_destroy(b);
}

int main(void)
{
    radio_block();
    size_t size = dsp54_device_state_size();
    void *image = malloc(size);
    assert(image);
    stack_resume(image, size);
    Dsp54 *a = phone(), *b = phone();
    pending_input(a);
    upload(a, 0xe82a);
    assert(dsp54_device_save(a, image, size) == 0);
    upload(b, 0xe805);
    expect_uploaded(b, 5);
    expect_uploaded(a, 42);
    dsp54_destroy(a);
    assert(dsp54_device_restore(b, image, size) == 0);
    expect_uploaded(b, 42);
    dsp54_destroy(b);
    free(image);
    return 0;
}
