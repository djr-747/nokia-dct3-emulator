#ifndef ROM6_CSD_TRACE_H
#define ROM6_CSD_TRACE_H

#include <stdint.h>

/* HLE-owned, value-only adapters for the ROM6 CSD diagnostic observer. */
void rom6_csd_trace_rlp_d2m(uint16_t header, uint8_t vs, uint8_t vr,
                            uint8_t established);
void rom6_csd_trace_assignment_command(uint8_t timeslot, uint16_t arfcn,
                                       uint8_t tsc, uint8_t mode);
void rom6_csd_trace_assignment_complete(uint8_t cause, uint64_t dsp_steps);
void rom6_csd_trace_assignment_done(void);
void rom6_csd_trace_assignment_failure(uint8_t cause);
void rom6_csd_trace_cipher_complete(void);
void rom6_csd_trace_duplicate_setup(uint8_t ti, uint8_t call_state);
void rom6_csd_trace_cc_proceeding(uint8_t bcap_len);
void rom6_csd_trace_mo_setup(const char *remote_number, uint8_t bearer,
                             uint8_t transfer_mode);
void rom6_csd_trace_mt_confirmed(void);
void rom6_csd_trace_mt_alerting(void);
void rom6_csd_trace_mt_answered(void);
void rom6_csd_trace_cc_connected(uint64_t dsp_steps);
void rom6_csd_trace_data_armed(uint8_t logch, uint8_t frames);
void rom6_csd_trace_cc_disconnect(void);
void rom6_csd_trace_cc_release_complete(void);
void rom6_csd_trace_text_submit(const char *remote_number, const char *sms_text);

#endif /* ROM6_CSD_TRACE_H */
