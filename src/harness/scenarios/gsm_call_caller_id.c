#include "harness/scenarios/gsm_call_caller_id.h"
#include "harness/scenarios/gsm_call_adapter.h"

static int caller_number_bcd(const char *number, uint8_t out[10],
                             unsigned *out_len)
{
    unsigned digits = 0u;
    uint8_t nibbles[20];

    if (!number || !out || !out_len)
        return 0;
    for (const char *p = number; *p; ++p) {
        if (p == number && *p == '+')
            continue;
        if (*p < '0' || *p > '9' || digits >= sizeof nibbles)
            return 0;
        nibbles[digits++] = (uint8_t)(*p - '0');
    }
    if (!digits)
        return 0;
    *out_len = (digits + 1u) / 2u;
    for (unsigned i = 0u; i < *out_len; ++i) {
        uint8_t high = 0x0Fu;
        if (2u * i + 1u < digits)
            high = nibbles[2u * i + 1u];
        out[i] = (uint8_t)(nibbles[2u * i] | (uint8_t)(high << 4));
    }
    return 1;
}

int gsm_call_caller_id_encode_setup_info(
    uint8_t out[GSM_MT_CALL_SETUP_INFO_MAX], uint8_t *out_len,
    const char *number)
{
    uint8_t bcd[10];
    unsigned bcd_len;
    unsigned setup_len;

    if (!out || !out_len || !caller_number_bcd(number, bcd, &bcd_len))
        return 0;
    setup_len = gsm_mt_call_setup_info(out, bcd, bcd_len);
    if (!setup_len || setup_len > GSM_MT_CALL_SETUP_INFO_MAX ||
        setup_len > GSM_MT_CALL_FRAME_BYTES - 3u)
        return 0;
    *out_len = (uint8_t)setup_len;
    return 1;
}

int gsm_call_caller_id_build_setup(
    uint8_t frame[GSM_MT_CALL_FRAME_BYTES],
    const uint8_t info[GSM_MT_CALL_SETUP_INFO_MAX], uint8_t info_len)
{
    if (!frame)
        return 0;
    if (!info_len)
        return gsm_mt_call_build_setup(frame);
    return gsm_mt_call_build_setup_cli(frame, info, info_len);
}

int gsm_call_p1_set_caller_number(GsmCallP1Adapter *a, const char *number)
{
    if (!a || a->provisioned || a->call.stage != GSM_CALL_IDLE)
        return 0;
    return gsm_call_caller_id_encode_setup_info(a->setup_info,
                                                &a->setup_info_len, number);
}
