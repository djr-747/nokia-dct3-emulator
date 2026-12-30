#ifndef DSP_C54X_MAD2_DSP_C54X_H
#define DSP_C54X_MAD2_DSP_C54X_H

#include <stdint.h>
#include "dsp/host/dsp_services.h"
#include "dsp54_machine_stamp.h"

/* Select the receiving C54x context and load its core if necessary. */
void c54x_hub_lazy_init(void *ctx);

/* Reset C54x execution and private transactions while retaining the owned
 * backend and the DSP's DARAM/API RAM. */
int mad2_dsp_c54x_can_warm_reset(const void *ctx);
void mad2_dsp_c54x_warm_reset(void *ctx,
                              const DspTickServices *tick_services,
                              Dsp54MachineStamp stamp, uint16_t pc);
/* The board and its selected image stay connected across a supply cut. */
void mad2_dsp_c54x_power_cycle(void *ctx, const DspTickServices *tick_services,
                               Dsp54MachineStamp stamp);

/* Apply the selected board at power-on, before any guest instruction. */
void mad2_dsp_c54x_bind_cobba_serial(void *ctx, const uint8_t *serial);

struct Mu4Board;
/* The native machine owner retains the music board through this binding. */
bool mad2_dsp_c54x_bind_mu4(void *ctx, struct Mu4Board *board);

typedef struct Dsp54GrantStats {
    uint64_t grants;
    uint64_t clocks_granted;
    uint64_t clocks_elapsed;
    uint64_t instructions_retired;
    uint64_t hpi_stall_clocks;
} Dsp54GrantStats;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
void mad2_dsp_c54x_collect_grant_stats(int enabled);
Dsp54GrantStats mad2_dsp_c54x_grant_stats(void);
#endif

#endif
