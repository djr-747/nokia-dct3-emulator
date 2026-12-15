/* dsp54_bridge_hpi: pure HPI window mapping predicates (dsp54 refactor
 * Unit 5, slice 1).  Extracted verbatim from mad2_dsp_c54x.c; the handler
 * bodies that consume them migrate in later slices. */
#ifndef DSP54_BRIDGE_HPI_H
#define DSP54_BRIDGE_HPI_H

#include <stdint.h>
#include "dsp/host/dsp_hpi.h"
#include "dsp/mdi/mdi.h"

struct Mad2;

/* Normalise the 3210's aliased bulk-upload window (MCU 0x11xxx) down to the
 * canonical HPI window (0x10000) so the shared window/DSP-word mapping sees
 * it uniformly.  No-op for every model with dsp_hpi_alias_base==0 (alias
 * coincides with the control window).  See models/model.h
 * ModelProfile.dsp_hpi_alias_base. */
uint32_t dsp54_hpi_norm(struct Mad2* m, uint32_t addr);

struct Dsp54BridgeCtx;
/* DSPIF control-space decode ([0x30000] APIMODE/DSPINT doorbell).  Always a
 * side-effect-only consumer: the ordinary MAD2 MMIO write still proceeds
 * afterwards.  `gate_run` carries the bridge's held-DSP gating
 * (g_dsp_run, set only by the 0x20002 release edge); `hpivec` is the configured HPINT vector. */
void dsp54_hpi_dspif_doorbell(struct Dsp54BridgeCtx* c,
                              uint32_t addr, int size, uint32_t value,
                              int hpivec, int gate_run);

enum {
    COLD_UPLOAD_HEADER_FIRST = 0x100f6u,
    COLD_UPLOAD_BANK0_MAILBOX = 0x100feu,
    COLD_UPLOAD_BANK1_MAILBOX = 0x10100u,
    COLD_UPLOAD_HEADER_LAST = 0x10102u,
};

static inline unsigned cold_upload_mailbox_bit(uint32_t address)
{
    if (address == COLD_UPLOAD_BANK0_MAILBOX)
        return 1u;
    if (address == COLD_UPLOAD_BANK1_MAILBOX)
        return 2u;
    return 0u;
}

typedef struct Dsp54HpiResident {
    uint16_t receive[MDI_RING_SLOTS];
    uint16_t receive_head, receive_tail;
    uint16_t send_head, send_tail;
    uint8_t active;
} Dsp54HpiResident;

struct DspHostServices;
void dsp54_hpi_resident_read(struct Dsp54BridgeCtx *bridge,
                             const struct DspHostServices *svc,
                             uint32_t address, int size);
void dsp54_hpi_resident_write(struct Dsp54BridgeCtx *bridge,
                              uint32_t address, int size);
void dsp54_hpi_resident_reset(struct Dsp54BridgeCtx *bridge);
int dsp54_cold_upload_batch_supported(struct Dsp54BridgeCtx *bridge,
                                      const struct DspHostServices *svc);

#endif /* DSP54_BRIDGE_HPI_H */
