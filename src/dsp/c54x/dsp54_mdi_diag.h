#ifndef DSP54_MDI_DIAG_H
#define DSP54_MDI_DIAG_H

#include <stdint.h>

#include "dct3_dsp54.h"
#include "dsp/host/dsp_services.h"

#if C54X_DIAGNOSTIC_BUILD
/* Only diagnostic builds may alter messages at the HPI boundary. */
int dsp54_mdircv_replace_enabled(void);
void dsp54_mdircv_replace(struct Dsp54 *dsp, uint32_t base, uint32_t end, uint16_t tail);

typedef int (*Dsp54MdisndWrite)(void *ctx, const DspHostServices *svc,
                                uint32_t addr, int size, uint32_t value);

void dsp54_mdisnd_inject_hpi_write(
    struct Dsp54 *dsp, unsigned long long host_cycle, int dsp_run,
    void *ctx, const DspHostServices *svc, uint32_t addr, int size,
    Dsp54MdisndWrite write_cb);
void dsp54_mdisnd_inject_native_write(const DspHostServices *svc,
                                      uint32_t addr);

#endif
#endif
