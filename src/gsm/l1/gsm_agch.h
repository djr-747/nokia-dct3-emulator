// GSM RR Immediate Assignment / AGCH helpers (TS 04.08, 05.02, 05.03).
//
// This module owns only the bit-level RR payload and the immutable non-combined
// CCCH block calendar.  RF scheduling and BTS/network state live outside this package.
#ifndef MAD2_GSM_AGCH_H
#define MAD2_GSM_AGCH_H

#include <stdint.h>

#define GSM_AGCH_L2_BYTES       23u
#define GSM_AGCH_BURSTS          4u
#define GSM_AGCH_BURST_BITS    148u
#define GSM_AGCH_CCCH_BLOCKS     9u

/* The native 5110 registration fixture has one deliberately frozen
 * non-hopping SDCCH/8 allocation.  Keep this contract in the pure builder so
 * callers cannot accidentally turn a standards-valid but unproven allocation
 * into a different native setup. */
#define GSM_AGCH_FIXED_TN       1u
#define GSM_AGCH_FIXED_SUBSLOT  0u
#define GSM_AGCH_FIXED_TSC      5u
#define GSM_AGCH_FIXED_ARFCN    1u

typedef struct GsmAgchAssignment {
    uint8_t tn;       /* physical timeslot, 0..7 */
    uint8_t subslot;  /* SDCCH/8 subslot, 0..7 */
    uint8_t tsc;      /* training sequence code, 0..7 */
    uint16_t arfcn;   /* non-hopping RF channel, 1..1023 */
} GsmAgchAssignment;

enum gsm_agch_result {
    GSM_AGCH_OK = 0,
    GSM_AGCH_BAD_ARGUMENT = -1,
    GSM_AGCH_BAD_ASSIGNMENT = -2,
};

/* Return nonzero only for the frozen native allocation above. */
int gsm_agch_assignment_is_canonical(const GsmAgchAssignment *assignment);

/* The 9 non-combined C-channel block starts in a 51-frame multiframe. */
extern const uint8_t gsm_agch_ccch_block_starts[GSM_AGCH_CCCH_BLOCKS];

/* Return the GSM 04.08 Request Reference's T1'|T3|T2 fields packed into the
 * two octets used by Immediate Assignment.  The input is reduced modulo
 * 42432 (32 * 1326), as required by the RR request-reference definition. */
uint16_t gsm_agch_request_reference(uint32_t fn);

/* Build the 23-byte L2 Immediate Assignment payload.  `assignment` is a
 * frozen BTS/network allocation, never a DSP or receiver-derived value. */
int gsm_agch_build_immediate_assignment(uint8_t ra, uint32_t fn,
                                        const GsmAgchAssignment *assignment,
                                        uint8_t out[GSM_AGCH_L2_BYTES]);

/* Cell-relative variant: the frozen slot shape (TN1/S0/TSC5) on the
 * installed lab carrier `cell_arfcn`. The assignment must name that cell;
 * admission of the carrier itself stays with the install gate. */
int gsm_agch_build_immediate_assignment_on_cell(uint8_t ra, uint32_t fn,
                                        const GsmAgchAssignment *assignment,
                                        uint16_t cell_arfcn,
                                        uint8_t out[GSM_AGCH_L2_BYTES]);

/* Return the first CCCH block start strictly after `after_fn`.  The result is
 * an absolute FN in the same 32-bit epoch as the input (wrapping only the
 * 51-frame multiframe calendar). */
int gsm_agch_next_ccch_block(uint32_t after_fn, uint32_t *block_fn,
                             unsigned *block_index);

#endif
