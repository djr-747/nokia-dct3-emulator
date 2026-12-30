// GSM LAPDm UA response and SDCCH/8 downlink scheduling helpers.
// Pure functions: no RF, BTS clock, MCU, or DSP dependencies.
#ifndef MAD2_GSM_UA_H
#define MAD2_GSM_UA_H

#include <stdint.h>

#define GSM_UA_L2_BYTES       23u
#define GSM_UA_FN_MODULUS     2715648u
#define GSM_UA_SDCCH8_PERIOD  51u

/* Fixed-length LAPDm blocks use 0x2B after the last information byte.
 * Each message parser supplies the first unused byte of its own frame. */
static inline int gsm_ua_fill_tail_valid(const uint8_t *frame, unsigned start)
{
    if (!frame || start > GSM_UA_L2_BYTES)
        return 0;
    for (unsigned i = start; i < GSM_UA_L2_BYTES; ++i)
        if (frame[i] != 0x2Bu)
            return 0;
    return 1;
}

/* Return non-zero only for the one-octet, SAPI-0 SABM forms accepted by the
 * BTS LAPDm boundary.  This predicate is shared by the trigger and builder
 * so an unsupported parsed block cannot accidentally create a UA. */
int gsm_ua_sabm_valid(const uint8_t sabm[GSM_UA_L2_BYTES]);

/* Build a fixed-length UA which acknowledges a SAPI-0 SABM.  The valid
 * address and length are preserved, the UA control P/F bit mirrors SABM, the
 * information field is copied exactly, and unused bytes are GSM fill. */
int gsm_ua_build_from_sabm(const uint8_t sabm[GSM_UA_L2_BYTES],
                           uint8_t ua[GSM_UA_L2_BYTES]);

/* The 5110 registration path sends a fixed-length SAPI-0 Location Updating
 * request.  Keep this predicate structural: the BTS accepts only a complete
 * 18-byte request with the standard MM message/identity IE markers, never a
 * generic SABM or an MCU/DSP-labelled payload. */
int gsm_ua_lu_request_valid(const uint8_t sabm[GSM_UA_L2_BYTES]);

/* Build the network-owned MM Location Updating Accept carried on the next
 * dedicated SDCCH/8 block.  PLMN/LAC are supplied by the frozen BTS cell
 * snapshot and the identity is copied from the decoded request. */
int gsm_ua_build_lu_accept(const uint8_t sabm[GSM_UA_L2_BYTES],
                           const uint8_t plmn[3], uint16_t lac,
                           uint8_t lu_accept[GSM_UA_L2_BYTES]);

/* Build the network-owned MM TMSI Reallocation Command (GSM 04.08 9.2.15b)
 * carried on the dedicated SDCCH/8 block after the LU accept: MM header
 * 05 1A, the cell LAI, and the allocated TMSI mobile identity
 * (LV 05 F4 + four TMSI octets, 10.5.1.4).  PLMN/LAC match the accept so
 * the handset sees no location-area change mid-transaction.  The command
 * is a UI frame (no N(S) step), so the release keeps N(S)=1. */
int gsm_ua_build_tmsi_realloc_cmd(const uint8_t plmn[3], uint16_t lac,
                                  uint32_t tmsi,
                                  uint8_t cmd[GSM_UA_L2_BYTES]);

/* Validate a network-owned TMSI Reallocation Command block: SAPI-0 BTS
 * response address, UI command, MM 05 1A, LAI, TMSI MI, GSM fill. */
int gsm_ua_tmsi_realloc_cmd_valid(const uint8_t cmd[GSM_UA_L2_BYTES]);

/* Build the network-owned MM Ciphering Mode Command (GSM 04.08 9.2.9)
 * carried on the dedicated SDCCH/8 block between the LU accept and the
 * TMSI Reallocation Command: MM header 05 35 plus the Ciphering Mode
 * Setting octet (10.5.3.9).  The setting is always "no ciphering, no
 * IMEISV request" (0x00): the procedure advances the handset MM
 * sub-state while the air stays unciphered, and the Complete carries
 * no Mobile Identity.  Like the TMSI command this is a UI frame (no
 * N(S) step), so the release keeps N(S)=1. */
int gsm_ua_build_ciphering_mode_cmd(uint8_t cmd[GSM_UA_L2_BYTES]);

/* Validate a network-owned Ciphering Mode Command block: SAPI-0 BTS
 * response address, UI command, MM 05 35, no-ciphering setting, fill. */
int gsm_ua_ciphering_mode_cmd_valid(const uint8_t cmd[GSM_UA_L2_BYTES]);

/* Validate the handset's Ciphering Mode Complete (GSM 04.08 9.2.10):
 * SAPI-0 MS I-frame carrying exactly MM 05 36 plus GSM fill.  The BTS
 * accepts and ignores it, exactly like the Reallocation Complete; the
 * predicate fails closed on any other block so an unexpected uplink
 * can never advance BTS state or crash. */
int gsm_ua_ciphering_complete_valid(const uint8_t ul[GSM_UA_L2_BYTES]);

/* The SMS exchange expects RR 06 32 in the first SAPI-0 I-frame.
 * N(S) is 0, N(R) is 1 and either P/F value is accepted. */
int gsm_ua_sms_ciphering_complete_valid(const uint8_t ul[GSM_UA_L2_BYTES]);

/* Validate the handset's TMSI Reallocation Complete (GSM 04.08 9.2.15a):
 * SAPI-0 MS I-frame carrying exactly MM 05 1B plus GSM fill.  The BTS
 * accepts and ignores it; the predicate fails closed on any other block
 * so an unexpected uplink can never advance BTS state or crash. */
int gsm_ua_tmsi_complete_valid(const uint8_t ul[GSM_UA_L2_BYTES]);

/* The native handset acknowledges the network's first dedicated downlink
 * with one complete SAPI-0 RR frame: N(S)=0, N(R)=1, no information, and
 * fixed transport fill.  Keep this stricter than the generic LAPDm
 * classifier so a stale/replayed RR or another SAPI cannot advance the BTS
 * transaction. */
int gsm_ua_rr_ack_valid(const uint8_t rr[GSM_UA_L2_BYTES]);
int gsm_ua_rr_ack_nr_valid(const uint8_t rr[GSM_UA_L2_BYTES], unsigned nr);

/* The native 5110 sends a second SAPI-0 RR acknowledgement (N(R)=2) after
 * the BTS Channel Release.  Keep this exact fixed transport predicate
 * separate from the first ACK so a later RR cannot create another Release. */
int gsm_ua_rr_release_ack_valid(const uint8_t rr[GSM_UA_L2_BYTES]);


/* Validate the handset's post-release DISC and build the empty network UA
 * used to acknowledge it.  The current native trace is exactly
 * 01 53 01 + twenty fill octets -> 01 73 01 + twenty fill octets. */
int gsm_ua_disc_valid(const uint8_t disc[GSM_UA_L2_BYTES]);
int gsm_ua_build_disc_ua(uint8_t ua[GSM_UA_L2_BYTES]);

/* Build the BTS-owned RR Channel Release sent after the native RR ACK. */
int gsm_ua_build_rr_release(uint8_t release[GSM_UA_L2_BYTES]);

/* Build the BTS-owned RR Channel Release sent after a TMSI exchange:
 * N(S)=1 (the UI-framed command consumed no sequence step) and N(R)=1
 * acknowledges the handset's Reallocation Complete
 * (03 22 0D 06 0D 00 + fill).  The legacy builder above is untouched
 * for the no-TMSI path. */
int gsm_ua_build_rr_release_followup(uint8_t release[GSM_UA_L2_BYTES]);

/* Stateless LAPDm S-frame RR supervisory reply: BSS response address for
 * the SAPI, N(R) in bits 8-6, F set from `final`, zero-length info.
 * Stateless so HLE adapters encode polls without owning the S-frame
 * layout; sequencing (when to poll) stays with the link owner. */
void gsm_ua_build_rr_supervisory(uint8_t rr[GSM_UA_L2_BYTES], uint8_t sapi,
                                 uint8_t nr, int final);

/* Return the next SDCCH/8 subslot-0 downlink block after a four-burst uplink
 * block.  The canonical mapping is UL FN 7717..7720 -> DL FN 7752..7755;
 * the result is modulo the GSM FN domain and is purely arithmetic. */
int gsm_ua_next_sdcch8_block(uint32_t uplink_block_fn,
                             uint32_t *downlink_block_fn);

/* Return the strictly future subslot-0 SDCCH/8 downlink block after any air
 * frame. An already aligned downlink advances exactly one multiframe (the
 * LU Accept after SABM UA contract); an asynchronous decision rounds forward
 * to the next valid opportunity. Pure modulo-FN arithmetic. */
int gsm_ua_next_sdcch8_block_after(uint32_t air_fn,
                                   uint32_t *next_downlink_block_fn);

#endif
