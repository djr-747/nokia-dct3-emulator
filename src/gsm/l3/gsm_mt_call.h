#ifndef MAD2_GSM_MT_CALL_H
#define MAD2_GSM_MT_CALL_H

#include <stddef.h>
#include <stdint.h>
#include "gsm/l3/gsm_call_timeout.h"

#define GSM_MT_CALL_FRAME_BYTES 23u
#define GSM_MT_CALL_FILL 0x2Bu

typedef enum { GSM_MT_CALL_READY = 0, GSM_MT_CALL_WAIT_CONFIRMED,
               GSM_MT_CALL_WAIT_ALERTING, GSM_MT_CALL_WAIT_CIPHER_COMPLETE,
               GSM_MT_CALL_WAIT_LATE_ASSIGNMENT,
               GSM_MT_CALL_WAIT_ASSIGNMENT,
               GSM_MT_CALL_WAIT_CONNECT,
               GSM_MT_CALL_COMPLETE,
               GSM_MT_CALL_WAIT_RELEASE_COMPLETE,
               /* T301 no-answer clearing (network-originated, GSM 04.08 5.4):
                * WAIT_NETWORK_RELEASE awaits the handset RELEASE answering
                * our DISCONNECT cause 19; WAIT_NETWORK_CHANNEL_RELEASE holds
                * the consumed RELEASE + delivered RELEASE COMPLETE while the
                * adapter originates RR Channel Release.  Names mirror the MO
                * network-clearing states. */
               GSM_MT_CALL_WAIT_NETWORK_RELEASE,
               GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE,
               GSM_MT_CALL_WAIT_CHANNEL_RELEASE,
               GSM_MT_CALL_WAIT_UA_DELIVERY,
               GSM_MT_CALL_RELEASED,
               GSM_MT_CALL_FAILED,
               GSM_MT_CALL_WAIT_INITIAL_CIPHER } GsmMtCallState;
typedef enum { GSM_MT_CALL_REASON_NONE = 0, GSM_MT_CALL_REASON_BAD_ARGUMENT,
               GSM_MT_CALL_REASON_BAD_ADDRESS, GSM_MT_CALL_REASON_BAD_CONTROL,
               GSM_MT_CALL_REASON_BAD_LENGTH, GSM_MT_CALL_REASON_BAD_MESSAGE,
               GSM_MT_CALL_REASON_BAD_SEQUENCE, GSM_MT_CALL_REASON_DUPLICATE,
               GSM_MT_CALL_REASON_OUT_OF_ORDER } GsmMtCallReason;

typedef struct { GsmMtCallState before, after; unsigned source_sequence;
                 GsmMtCallReason reason; uint8_t outbound_valid;
                 /* Clearing cause carried by this transition, if any: 16 on
                  * handset normal clearing, 17 on the pre-answer user-busy
                  * reject, 19 on network T301 no-answer.  Commit copies a
                  * valid cause onto the call; once recorded it sticks. */
                 uint8_t clear_cause;
                 uint8_t clear_cause_valid;
                 uint8_t retransmit;
                 /* Pure supervisory reply (RR): acknowledges the handset's
                  * poll without advancing either sequence space and without
                  * re-arming CONNECT ACKNOWLEDGE delivery bookkeeping. */
                 uint8_t supervisory;
                 /* CONNECT arrived on the SDCCH before traffic assignment.
                  * The prepared response is the late Assignment Command, or
                  * the later CONNECT ACK paired with Assignment Complete. */
                 uint8_t late_assignment;
                 uint8_t outbound[GSM_MT_CALL_FRAME_BYTES]; } GsmMtCallResult;
typedef struct { GsmMtCallState state; unsigned source_sequence;
                 uint8_t tx_ns, rx_ns; uint8_t timeout_release_cause;
    uint8_t release_acknowledged; GsmMtCallReason reason;
                 uint16_t tch_arfcn;
                 uint8_t tch_tsc, tch_tn, tch_valid;
                 uint8_t traffic_link_admitted;
                 /* The handset answered before RR traffic assignment.  Keep
                  * CC CONNECT pending while the ordinary Assignment/SABM/UA
                  * path establishes the fresh FACCH link. */
                 uint8_t connect_before_assignment;
                 /* TEMP-DIAG no-cipher A/B (revert with verdict). */
                 uint8_t no_cipher;
                 uint8_t cipher_algorithm;
                 /* Recorded CC clearing cause for this call (16/17/19, see
                  * above).  Adapters surface it as the coordinator's
                  * ms.clear_cause(_valid) evidence for negative-leg verdicts;
                  * it is cleared by init and by SETUP admission. */
                 uint8_t clear_cause;
                 uint8_t clear_cause_valid; } GsmMtCall;

void gsm_mt_call_init(GsmMtCall *call);
/* Configure the BTS-owned target carried by the later RR Assignment Command.
 * This is protocol data, not a handset-state gate: the command is still sent
 * only after a physically decoded ALERTING frame. */
int gsm_mt_call_configure_tch(GsmMtCall *call, uint16_t arfcn,
                              uint8_t tsc, uint8_t tn);
/* TEMP-DIAG no-cipher A/B (revert with verdict). */
void gsm_mt_call_set_no_cipher(GsmMtCall *call, int on);
int gsm_mt_call_configure_ciphering(GsmMtCall *call, unsigned algorithm);
/* Admit the first dedicated command only after the physical endpoint has
 * queued it. A5/1 starts with CIPHERING MODE COMMAND. */
int gsm_mt_call_admit_initial_cipher(GsmMtCall *call);
int gsm_mt_call_admit_setup(GsmMtCall *call);
/* Prepare the caller's SETUP in the sequence space established by the
 * handset's CIPHERING MODE COMPLETE. Commit after queue admission. */
int gsm_mt_call_prepare_ciphered_setup(const GsmMtCall *call,
                                      const uint8_t uplink[GSM_MT_CALL_FRAME_BYTES],
                                      const uint8_t setup[GSM_MT_CALL_FRAME_BYTES],
                                      GsmMtCallResult *result);
/* CC CONNECT can be the SDCCH I-frame acknowledging Assignment.
 * Its CC response still waits for the fresh FACCH link. */
int gsm_mt_call_admit_assignment_connect(GsmMtCall *call, const uint8_t *uplink);
/* Admit the post-Assignment-Command LAPDm link only after the handset's
 * traffic SABM has received a physically delivered UA on the configured
 * TCH/F.  SABM establishes a fresh sequence space for FACCH signalling. */
int gsm_mt_call_admit_traffic_link(GsmMtCall *call);
/* Close the traffic LAPDm link only after the generic FACCH endpoint reports
 * delivery of the exact UA prepared from the handset's physical DISC.  The
 * native radio assignment remains firmware-owned and is not changed here. */
int gsm_mt_call_admit_ua_delivery(GsmMtCall *call);
/* Local release admission/transmission/quiet expiry; no air acknowledgement
 * or source sequence is invented. Fail closed outside the release tail. */
int gsm_mt_call_admit_release_timeout(GsmMtCall *call);
/* RR Ciphering Mode Command with the configured A5/0 or A5/1 policy.
 * The adapter owns scheduling and the BTS owns burst ciphering. */
int gsm_mt_call_build_ciphering_command(const GsmMtCall *call,
                                        uint8_t frame[GSM_MT_CALL_FRAME_BYTES]);
int gsm_mt_call_build_setup(uint8_t frame[GSM_MT_CALL_FRAME_BYTES]);
int gsm_mt_call_build_setup_cli(uint8_t frame[GSM_MT_CALL_FRAME_BYTES],
                                const uint8_t *cli, size_t cli_len);
/* Stateless CC SETUP L3 info over caller-supplied BCD: fixed speech-bearer
 * prefix + Signal IE + Calling-Party-BCD IE (unknown/ISDN, 0x81). At most
 * 10 BCD octets (20 digits) fit the 23-octet L2 info field. Returns the
 * info length, 0 on bad arguments or overflow. Stateless so HLE adapters
 * encode variable caller IDs without owning the SETUP layout. */
#define GSM_MT_CALL_SETUP_INFO_MAX 23u
unsigned gsm_mt_call_setup_info(uint8_t out[GSM_MT_CALL_SETUP_INFO_MAX],
                                const uint8_t *bcd, unsigned bcd_bytes);
/* Network-side dedicated-mode SACCH L2 fill: a SAPI-0 unnumbered-information
 * frame with a zero-length information field over the standard fill octet.
 * Pure BTS serving-stream transport content; it carries no CC/MM semantics. */
int gsm_mt_call_build_sacch_fill(uint8_t frame[GSM_MT_CALL_FRAME_BYTES]);
/* Network-originated supervisory link poll on the established traffic link:
 * S-format RR, P=1, our current receive state, zero-length information.
 * The handset must answer with RR/F, keeping L2 and the radio schedule
 * alive exactly as on a live network. */
int gsm_mt_call_build_rr_poll(const GsmMtCall *call,
                              uint8_t frame[GSM_MT_CALL_FRAME_BYTES]);
/* Prepare/commit split for transport admission.  Prepare validates a strict
 * physical uplink and builds the exact RR response without changing `call`.
 * Commit applies that prepared response only after the generic endpoint has
 * accepted its block. */
int gsm_mt_call_prepare(const GsmMtCall *call,
                        const uint8_t uplink[GSM_MT_CALL_FRAME_BYTES],
                        GsmMtCallResult *result);
/* T301 no-answer expiry: originate network CC DISCONNECT cause 19 (no
 * answer from user, user alerted) in WAIT_CONNECT and await the handset
 * RELEASE in WAIT_NETWORK_RELEASE.  Non-mutating like prepare; commit only
 * after the generic endpoint admits the DISCONNECT block.  The owner drives
 * this from its own alerting timer: T301 starts on ALERTING, so expiry can
 * only land in WAIT_CONNECT (the pre-answer resting state). */
int gsm_mt_call_prepare_t301_disconnect(const GsmMtCall *call,
                                        GsmMtCallResult *result);
/* Network clearing of the resting call: originate normal CC DISCONNECT
 * cause 16 and await the handset RELEASE in WAIT_NETWORK_RELEASE.
 * Accepted in every established transaction state (setup through
 * COMPLETE); refused with no transaction (READY), once gone
 * (RELEASED/FAILED), or while another clearing owns the teardown
 * states.  Non-mutating like prepare; commit only after the generic
 * endpoint admits the DISCONNECT block.  The existing
 * WAIT_NETWORK_RELEASE tail (handset RELEASE, channel release, DISC/UA)
 * closes the link exactly as after T301 clearing, on whatever bearer
 * the adapter queued. */
int gsm_mt_call_prepare_network_disconnect(const GsmMtCall *call,
                                           GsmMtCallResult *result);
/* Originate RR Channel Release after network clearing consumed the handset
 * RELEASE and delivered RELEASE COMPLETE (WAIT_NETWORK_CHANNEL_RELEASE ->
 * WAIT_CHANNEL_RELEASE).  The existing DISC/UA/RELEASED tail closes the
 * link exactly as after handset clearing. */
int gsm_mt_call_prepare_network_channel_release(const GsmMtCall *call,
                                                GsmMtCallResult *result);
int gsm_mt_call_commit(GsmMtCall *call, const GsmMtCallResult *result);
int gsm_mt_call_step(GsmMtCall *call,
                     const uint8_t uplink[GSM_MT_CALL_FRAME_BYTES],
                     GsmMtCallResult *result);
const char *gsm_mt_call_reason_name(GsmMtCallReason reason);

/* Network timeout prepare/commit never consumes a mobile receive slot.
 * Commit revalidates the exact prepared action after transport admission. */
int gsm_mt_call_prepare_timeout(const GsmMtCall *call, GsmCallTimeout timeout,
                            GsmMtCallResult *result);
int gsm_mt_call_commit_timeout(GsmMtCall *call, GsmCallTimeout timeout,
                           const GsmMtCallResult *result);
/* Bounded local radio deactivation if the network cannot transmit its
 * timeout action. Distinct from a physical or handset acknowledgement. */
int gsm_mt_call_admit_cc_radio_timeout(GsmMtCall *call);

#endif
