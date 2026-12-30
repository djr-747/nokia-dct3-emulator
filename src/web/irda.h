/* Raw octets at the web handset's SIR transceiver. JavaScript owns
 * the peer and can pump either direction between execution batches. */
#pragma once

#include "dsp/host/dsp_irda.h"

typedef struct {
    DspIrda wire;
    uint8_t bytes[IRDA_CAPACITY];
} WebIrda;

static WebIrda *g_web_irda;

EMSCRIPTEN_KEEPALIVE
int dct3_web_irda_capacity(void)
{
    return machine_irda_dsp(&g_mach) ? IRDA_CAPACITY : 0;
}

static bool web_irda_attach(DspIrda *wire)
{
    const DspOps *dsp = machine_irda_dsp(&g_mach);
    if (!dsp || dsp_domain_sync(&g_mach) != 0)
        return false;
    return dsp->irda_attach(machine_dsp_ctx(&g_mach.mad2, dsp), wire);
}

/* After machine replacement the old worker has joined. The wire belongs
 * to this tab. Retain it across boot only if the new board supports it. */
static void web_irda_rebind(void)
{
    if (!g_web_irda)
        return;
    irda_init(&g_web_irda->wire);
    if (!web_irda_attach(&g_web_irda->wire)) {
        free(g_web_irda);
        g_web_irda = NULL;
    }
}

/* One optical peer per machine. Share a staging buffer with JS and keep
 * both queues private to the DSP and the bridge. */
EMSCRIPTEN_KEEPALIVE
uint8_t *dct3_web_irda_open(void)
{
    if (g_web_irda || !dct3_web_irda_capacity())
        return NULL;
    g_web_irda = malloc(sizeof *g_web_irda);
    web_irda_rebind();
    return g_web_irda ? g_web_irda->bytes : NULL;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_irda_close(void)
{
    if (g_web_irda && !web_irda_attach(NULL))
        return 0;
    free(g_web_irda);
    g_web_irda = NULL;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_irda_baud(void)
{
    if (!g_web_irda)
        return -1;
    if (atomic_load(&g_web_irda->wire.overrun))
        return -2;
    return g_mach.mad2.power_off ? 0 : (int)atomic_load(&g_web_irda->wire.baud);
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_irda_write(unsigned size)
{
    if (size > IRDA_CAPACITY || dct3_web_irda_baud() <= 0)
        return 0;
    return irda_input(&g_web_irda->wire, g_mach.mad2.rtc_mono,
                      g_web_irda->bytes, size) ? (int)size : 0;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_irda_read(void)
{
    if (!g_web_irda)
        return 0;
    int byte, n = 0;
    while (n < IRDA_CAPACITY &&
           (byte = irda_pop(&g_web_irda->wire.tx, g_mach.mad2.rtc_mono)) >= 0)
        g_web_irda->bytes[n++] = (uint8_t)byte;
    return n;
}
