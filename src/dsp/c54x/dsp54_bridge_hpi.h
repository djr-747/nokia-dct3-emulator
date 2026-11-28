/* dsp54_bridge_hpi: pure HPI window mapping predicates (dsp54 refactor
 * Unit 5, slice 1).  Extracted verbatim from mad2_dsp_c54x.c; the handler
 * bodies that consume them migrate in later slices. */
#ifndef DSP54_BRIDGE_HPI_H
#define DSP54_BRIDGE_HPI_H

#include <stdint.h>

struct Mad2;

/* Canonical MCU-side HPI window: DSP data words 0x0800..0x0FFF aliased here
 * (dct3_dsp54.h). */
#define DSP54_HPI_LO 0x00010000u
#define DSP54_HPI_HI 0x00010FFFu

/* Legacy spellings used throughout the bridge body. */
#define HPI_LO DSP54_HPI_LO
#define HPI_HI DSP54_HPI_HI

/* Normalise the 3210's aliased bulk-upload window (MCU 0x11xxx) down to the
 * canonical HPI window (0x10000) so the shared window/DSP-word mapping sees
 * it uniformly.  No-op for every model with dsp_hpi_alias_base==0 (alias
 * coincides with the control window).  See models/model.h
 * ModelProfile.dsp_hpi_alias_base. */
uint32_t dsp54_hpi_norm(struct Mad2* m, uint32_t addr);

int dsp54_hpi_in_window(uint32_t addr);

/* DSP data-word index of an in-window MCU address. */
uint32_t dsp54_hpi_word_index(uint32_t addr);

struct Dsp54BridgeCtx;
/* DSPIF control-space decode ([0x30000] APIMODE/DSPINT doorbell).  Always a
 * side-effect-only consumer: the ordinary MAD2 MMIO write still proceeds
 * afterwards.  `gate_run` carries the bridge's held-DSP gating
 * (g_dsp_run, set only by the 0x20002 release edge); `hpivec` is the configured HPINT vector. */
void dsp54_hpi_dspif_doorbell(struct Dsp54BridgeCtx* c,
                              uint32_t addr, int size, uint32_t value,
                              int hpivec, int gate_run);

#endif /* DSP54_BRIDGE_HPI_H */
