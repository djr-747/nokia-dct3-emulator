#ifndef DSP54_MDISND_INJECT_H
#define DSP54_MDISND_INJECT_H

#include <stdint.h>

#include "dct3_dsp54.h"
#include "dsp/host/dsp_services.h"

typedef int (*Dsp54MdisndWrite)(void *ctx, const DspHostServices *svc,
                                uint32_t addr, int size, uint32_t value);

void dsp54_mdisnd_inject_hpi_write(
    struct Dsp54 *dsp, unsigned long long host_cycle, int dsp_run,
    void *ctx, const DspHostServices *svc, uint32_t addr, int size,
    Dsp54MdisndWrite write_cb);
void dsp54_mdisnd_inject_native_write(const DspHostServices *svc,
                                      uint32_t addr);

#endif
