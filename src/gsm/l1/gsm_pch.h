/* GSM 04.08 Paging Request Type 1 builder + GSM 05.02 non-combined-CCCH
 * paging-group frame arithmetic.
 *
 * Pure module: no RF/BTS state, no allocation, no I/O. The handset-side
 * immutable-BTS page transaction consumes these helpers and its unit tests
 * pin them byte-exactly against the ROM-4 HLE oracle vector shape.
 *
 * Pinned firmware context: Nokia 5110 NSE-1 v5.30 A native co-sim
 * (`DSP54_COSIM=1`); cell contract = the laboratory snapshot installed by
 * mad2_init (ARFCN 1, BSIC 5, CCCH_CONF 0 = non-combined, BS_PA_MFRMS 2).
 */
#ifndef MAD2_GSM_PCH_H
#define MAD2_GSM_PCH_H

#include <stddef.h>
#include <stdint.h>

/* One CCCH L2 block is 23 bytes (LAPDm N201 on the common control channel). */
#define GSM_PCH_L2_BYTES 23

/* Non-combined CCCH carries nine blocks per 51-frame multiframe on TS0.
 * These are the T3 frame starts of each block (matches gsm_ts0_sched());
 * the ROM4/ROM6 HLE adapters index this table for paging-group and
 * block-FN selection instead of keeping private copies. */
#define GSM_PCH_CCCH_BLOCKS 9u
extern const uint8_t GSM_PCH_CCCH_BLOCK_STARTS[GSM_PCH_CCCH_BLOCKS];

/* Encode an ASCII IMSI digit string into the 8-byte Mobile Identity value a
 * Paging Request Type 1 addresses: octet[0] = d1<<4 | type(001)<<1 | odd/even,
 * remaining digits semi-octet packed with 0xF tail filler (GSM 04.08
 * 10.5.1.4). Returns 1 on success, 0 when imsi is not 5..15 digits. */
int gsm_pch_encode_mobid_imsi(const char *imsi, uint8_t mobid[8]);

/* Build the exact 23-byte CCCH L2 block:
 *   {31 06 21 10 08 <mobid[0..7]> 2B...}
 * (L2 pseudo-length | RR PD | Paging Request Type 1 | channel-needed 0x10 |
 * mobile identity LV {08 ...} | N201 padding) — byte-exact against the
 * ROM-4 HLE page vector. Returns 1, or 0 on null arguments. */
int gsm_pch_build_page_type1(const uint8_t mobid[8],
                             uint8_t l2[GSM_PCH_L2_BYTES]);

/* Paging group index for our cell: group = (last three IMSI digits) mod
 * ((GSM_PCH_CCCH_BLOCKS - reserved) * mss), mss = BS_PA_MFRMS. Requires 5..15
 * digits; returns UINT_MAX on malformed input. */
unsigned gsm_pch_group_from_imsi(const char *imsi, unsigned mss, unsigned reserved);

/* First strictly-future absolute TDMA frame whose 51-multiframe index has
 * parity `phase` (mod mss) at CCCH block start `block`. now_fn is the locked
 * BTS timeline frame. A page queued at the current instant can never occupy
 * the current or any earlier frame. */
uint32_t gsm_pch_next_page_frame(uint32_t now_fn, unsigned mss,
                                 unsigned phase, unsigned block);

#endif
