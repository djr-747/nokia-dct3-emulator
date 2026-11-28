#ifndef GSM_CALL_CALLER_ID_H
#define GSM_CALL_CALLER_ID_H

#include <stdint.h>

#include "gsm/l3/gsm_mt_call.h"

/* Validate decimal caller digits (with an optional leading '+') and encode
 * the complete CC SETUP information field used by the MT call adapter. */
int gsm_call_caller_id_encode_setup_info(
    uint8_t out[GSM_MT_CALL_SETUP_INFO_MAX], uint8_t *out_len,
    const char *number);

int gsm_call_caller_id_build_setup(
    uint8_t frame[GSM_MT_CALL_FRAME_BYTES],
    const uint8_t info[GSM_MT_CALL_SETUP_INFO_MAX], uint8_t info_len);

#endif /* GSM_CALL_CALLER_ID_H */
