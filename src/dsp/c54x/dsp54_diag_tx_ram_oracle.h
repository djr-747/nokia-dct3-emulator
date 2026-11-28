/* Compatibility surface for the retired diagnostic oracle tests.  Production
 * C54x code uses dsp54_coded_xcch_tx.h directly; this header is intentionally
 * kept only for old policy/signature fixtures. */
#ifndef DSP54_DIAG_TX_RAM_ORACLE_H
#define DSP54_DIAG_TX_RAM_ORACLE_H

#include <stddef.h>
#include <stdint.h>

#include "dsp54_coded_xcch_tx.h"
#include "models/dsp_image_catalog.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DSP54_DIAG_TX_RAM_ORACLE_WORDS       DSP54_CODED_XCCH_TX_WORDS
#define DSP54_DIAG_TX_RAM_ORACLE_CODED_BITS  DSP54_CODED_XCCH_TX_CODED_BITS
#define DSP54_DIAG_TX_RAM_ORACLE_PAD_BITS    DSP54_CODED_XCCH_TX_PAD_BITS
#define DSP54_DIAG_TX_RAM_ORACLE_BURSTS      DSP54_CODED_XCCH_TX_LANES
#define DSP54_DIAG_TX_RAM_ORACLE_BURST_BITS  DSP54_CODED_XCCH_TX_LANE_BITS
#define DSP54_DIAG_TX_RAM_ORACLE_FIRST_ADDR  DSP54_CODED_XCCH_TX_FIRST_ADDR
#define DSP54_DIAG_TX_RAM_ORACLE_LAST_ADDR   DSP54_CODED_XCCH_TX_LAST_ADDR

typedef Dsp54CodedXcchTxStatus Dsp54DiagTxRamOracleStatus;
#define DSP54_DIAG_TX_RAM_ORACLE_OFF       DSP54_CODED_XCCH_TX_OFF
#define DSP54_DIAG_TX_RAM_ORACLE_WAITING   DSP54_CODED_XCCH_TX_WAITING
#define DSP54_DIAG_TX_RAM_ORACLE_STARTED   DSP54_CODED_XCCH_TX_STARTED
#define DSP54_DIAG_TX_RAM_ORACLE_WORD      DSP54_CODED_XCCH_TX_WORD
#define DSP54_DIAG_TX_RAM_ORACLE_READY     DSP54_CODED_XCCH_TX_READY
#define DSP54_DIAG_TX_RAM_ORACLE_CONSUMED  DSP54_CODED_XCCH_TX_CONSUMED
#define DSP54_DIAG_TX_RAM_ORACLE_REJECTED  DSP54_CODED_XCCH_TX_REJECTED
#define DSP54_DIAG_TX_RAM_ORACLE_INVALID   DSP54_CODED_XCCH_TX_INVALID

typedef struct Dsp54DiagTxRamOraclePolicy {
    int diagnostic_build;
    int private_mutation_enabled;
    int oracle_enabled;
    Dsp54ImageId image_id;
    Dsp54RfProtocol protocol;
    const uint8_t *program_data;
    size_t program_bytes;
} Dsp54DiagTxRamOraclePolicy;

/* Per-C54-instance, transient state. It must be reset on backend reset and
 * after snapshot restore; pending diagnostic work is not snapshot-replayable. */
typedef Dsp54CodedXcchTxState Dsp54DiagTxRamOracleState;

/* Legacy spelling; production uses dsp54_coded_xcch_tx_enable(). */
void dsp54_diag_tx_ram_oracle_enable(Dsp54DiagTxRamOracleState *state);

/* Config is evaluated once at image bind. The policy must already represent
 * strict host switches: only exact value "1" enables each opt-in. */
Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_configure(
    Dsp54DiagTxRamOracleState *state,
    const Dsp54DiagTxRamOraclePolicy *policy);

/* Staging-only DARAM callback. Accepts one ordered 0x0456..0x0439 destination
 * stream; unrelated DARAM writes are ignored, while malformed ordering or
 * overlap within this range poisons the candidate until the next start. */
Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_data_write(
    Dsp54DiagTxRamOracleState *state, uint16_t address, uint16_t value);

/* Atomically consume a verified block once. Lane bits are chronological
 * 114-bit coded bursts; the DARAM stream is reversed, then its 24 zero pad
 * bits are checked and removed before splitting into four bursts. */
Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_take_lanes(
    Dsp54DiagTxRamOracleState *state,
    uint8_t lanes[DSP54_DIAG_TX_RAM_ORACLE_BURSTS]
                 [DSP54_DIAG_TX_RAM_ORACLE_BURST_BITS],
    uint32_t *generation);

void dsp54_diag_tx_ram_oracle_reset(Dsp54DiagTxRamOracleState *state);

/* Cancel a partial or ready transaction at a C54 warm-reset boundary while
 * retaining the validated process-local opt-in and generation sequence. */
void dsp54_diag_tx_ram_oracle_cancel_pending(
    Dsp54DiagTxRamOracleState *state);

/* Testable named layout signature. This binds the diagnostic address range
 * to the verified ROM6 P39/7FDC firmware code windows, not a runtime verdict. */
int dsp54_diag_tx_ram_oracle_rom6_layout_signature(
    const uint8_t *program_data, size_t program_bytes);

#ifdef __cplusplus
}
#endif

#endif /* DSP54_DIAG_TX_RAM_ORACLE_H */
