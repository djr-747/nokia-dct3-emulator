#ifndef DSP_C54X_MAD2_DSP_C54X_H
#define DSP_C54X_MAD2_DSP_C54X_H

#include <stdint.h>
#include "dsp/host/dsp_services.h"
#include "dsp54_machine_stamp.h"

/* Reset C54x execution and private transactions while retaining the owned
 * backend and the DSP's DARAM/API RAM. */
int mad2_dsp_c54x_can_warm_reset(const void *ctx);
void mad2_dsp_c54x_warm_reset(void *ctx,
                              const DspTickServices *tick_services,
                              Dsp54MachineStamp stamp, uint16_t pc);

#endif
