// Pure GSM LAPDm UA response and SDCCH/8 schedule helpers.
#include "gsm/l2/gsm_ua.h"

#include <string.h>

static int gsm_ua_parse_sabm(const uint8_t sabm[GSM_UA_L2_BYTES],
                             uint8_t *info_len)
{
    uint8_t length;
    unsigned len;

    if (!sabm || !info_len)
        return 0;

    /* LAPDm SAPI 0 uses the one-octet address values 01 (C/R=0) and
     * 03 (C/R=1).  Reject spare/high bits rather than treating arbitrary
     * parser-compatible bytes as a response-worthy address. */
    if (sabm[0] != 0x01u && sabm[0] != 0x03u)
        return 0;
    if ((sabm[1] & 0xEFu) != 0x2Fu)
        return 0;

    /* EA=1, M=0: this implementation intentionally handles only a single
     * complete LAPDm information field in the fixed 23-byte transport. */
    length = sabm[2];
    if ((length & 0x03u) != 0x01u)
        return 0;
    len = (unsigned)(length >> 2);
    if (len > GSM_UA_L2_BYTES - 3u || 3u + len > GSM_UA_L2_BYTES)
        return 0;
    *info_len = (uint8_t)len;
    return 1;
}

int gsm_ua_sabm_valid(const uint8_t sabm[GSM_UA_L2_BYTES])
{
    uint8_t info_len;

    return gsm_ua_parse_sabm(sabm, &info_len);
}

int gsm_ua_build_from_sabm(const uint8_t sabm[GSM_UA_L2_BYTES],
                           uint8_t ua[GSM_UA_L2_BYTES])
{
    uint8_t info_len;

    if (!ua || !gsm_ua_parse_sabm(sabm, &info_len))
        return 0;

    memset(ua, 0x2Bu, GSM_UA_L2_BYTES);
    ua[0] = sabm[0];
    ua[1] = (sabm[1] & 0x10u) ? 0x73u : 0x63u;
    ua[2] = (uint8_t)((info_len << 2) | 0x01u);
    memcpy(ua + 3u, sabm + 3u, info_len);
    return 1;
}

int gsm_ua_lu_request_valid(const uint8_t sabm[GSM_UA_L2_BYTES])
{
    /* The retained native request is a complete fixed 23-byte LAPDm block:
     * LI=18, MM Location Updating Request (05 08), CKSN + 5-octet LAI,
     * one Mobile Station Classmark 1 octet at [11], then the Mobile
     * Identity LV (length 08 + eight octets at [13..20]).  The two
     * transport fill octets are part of the fixed block and are checked
     * so a truncated/garbled SABM cannot create a downlink transaction.
     * Real DCT3 firmware varies the classmark octet (7110 NSE-5 sends
     * 0x33: ES IND + A5/1, RF power class 4; 5130 NSK-1 sends 0x20,
     * captured from a cosim air decode whose SABM info the BTS UA echoes
     * as ...FFFE 20 08595010...; 6150 NSM-1 sends 0x30 on DCS 1800),
     * so only explicitly observed classmark values are admitted.
     * Extend the set with captured bytes, never by
     * relaxing to any-octet. */
    if (!sabm || !gsm_ua_sabm_valid(sabm) || sabm[2] != 0x49u ||
        sabm[3] != 0x05u || sabm[4] != 0x08u ||
        (sabm[11] != 0x23u && sabm[11] != 0x33u &&
         sabm[11] != 0x20u && sabm[11] != 0x30u) ||
        sabm[12] != 0x08u ||
        sabm[21] != 0x2Bu || sabm[22] != 0x2Bu)
        return 0;
    return 1;
}

int gsm_ua_build_lu_accept(const uint8_t sabm[GSM_UA_L2_BYTES],
                           const uint8_t plmn[3], uint16_t lac,
                           uint8_t lu_accept[GSM_UA_L2_BYTES])
{
    uint8_t l3[7] = { 0x05u, 0x02u, 0u, 0u, 0u, 0u, 0u };

    if (!lu_accept || !plmn || !gsm_ua_lu_request_valid(sabm))
        return 0;

    memset(lu_accept, 0x2Bu, GSM_UA_L2_BYTES);
    lu_accept[0] = 0x03u; /* SAPI 0, BTS response address. */
    lu_accept[1] = 0x00u; /* I-format response, N(R)=0. */
    /* LAPDm LI stores the information length in bits 7..2, with EA=1. */
    lu_accept[2] = (uint8_t)((sizeof l3 << 2) | 0x01u);
    memcpy(l3 + 2u, plmn, 3u);
    l3[5] = (uint8_t)(lac >> 8);
    l3[6] = (uint8_t)lac;
    memcpy(lu_accept + 3u, l3, sizeof l3);
    return 1;
}

int gsm_ua_rr_ack_nr_valid(const uint8_t rr[GSM_UA_L2_BYTES], unsigned nr)
{
    if (!rr || nr >= 8u || rr[0] != 0x03u ||
        rr[1] != ((nr << 5) | 1u) || rr[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_UA_L2_BYTES; ++i) {
        if (rr[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_rr_ack_valid(const uint8_t rr[GSM_UA_L2_BYTES])
{
    return gsm_ua_rr_ack_nr_valid(rr, 1);
}

int gsm_ua_build_tmsi_realloc_cmd(const uint8_t plmn[3], uint16_t lac,
                                  uint32_t tmsi,
                                  uint8_t cmd[GSM_UA_L2_BYTES])
{
    /* MM TMSI Reallocation Command: 05 1A, five-octet LAI, then the
     * TMSI mobile identity LV (length 05, 10.5.1.4 type octet F4,
     * four TMSI octets). */
    uint8_t l3[13] = { 0x05u, 0x1Au, 0u, 0u, 0u, 0u, 0u,
                       0x05u, 0xF4u, 0u, 0u, 0u, 0u };

    if (!cmd || !plmn)
        return 0;

    memset(cmd, 0x2Bu, GSM_UA_L2_BYTES);
    cmd[0] = 0x03u; /* SAPI 0, BTS response address. */
    /* UI command (U-format 0x03, P=0): the MM payload reaches the
     * handset without consuming an N(S) step, so the release keeps
     * N(S)=1 and the proven N(R)=2 acknowledgement chain is untouched.
     * An I-frame here would force an N(S)=2 release whose N(R)=3
     * acknowledgement the BTS-side uplink dispatch cannot route. */
    cmd[1] = 0x03u;
    /* LAPDm LI stores the information length in bits 7..2, with EA=1. */
    cmd[2] = (uint8_t)((sizeof l3 << 2) | 0x01u);
    memcpy(l3 + 2u, plmn, 3u);
    l3[5] = (uint8_t)(lac >> 8);
    l3[6] = (uint8_t)lac;
    l3[9] = (uint8_t)(tmsi >> 24);
    l3[10] = (uint8_t)(tmsi >> 16);
    l3[11] = (uint8_t)(tmsi >> 8);
    l3[12] = (uint8_t)tmsi;
    memcpy(cmd + 3u, l3, sizeof l3);
    return 1;
}

int gsm_ua_tmsi_realloc_cmd_valid(const uint8_t cmd[GSM_UA_L2_BYTES])
{
    if (!cmd || cmd[0] != 0x03u || cmd[1] != 0x03u ||
        cmd[2] != (uint8_t)((13u << 2) | 0x01u) ||
        cmd[3] != 0x05u || cmd[4] != 0x1Au ||
        cmd[10] != 0x05u || cmd[11] != 0xF4u)
        return 0;
    for (unsigned i = 16u; i < GSM_UA_L2_BYTES; ++i) {
        if (cmd[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_build_ciphering_mode_cmd(uint8_t cmd[GSM_UA_L2_BYTES])
{
    /* MM Ciphering Mode Command, GSM 04.08 9.2.9: 05 35, then the
     * Ciphering Mode Setting octet (10.5.3.9).  0x00 means no
     * ciphering and no IMEISV request: the handset advances its MM
     * ciphering procedure without A5 ever engaging, so every later
     * block on this path stays in the clear. */
    static const uint8_t l3[3] = { 0x05u, 0x35u, 0x00u };

    if (!cmd)
        return 0;

    memset(cmd, 0x2Bu, GSM_UA_L2_BYTES);
    cmd[0] = 0x03u; /* SAPI 0, BTS response address. */
    /* UI command (U-format 0x03, P=0): the MM payload reaches the
     * handset without consuming an N(S) step, so the release keeps
     * N(S)=1 exactly as with the UI-framed TMSI command.  An I-frame
     * here would force an N(S)=2 release the uplink dispatch cannot
     * route. */
    cmd[1] = 0x03u;
    /* LAPDm LI stores the information length in bits 7..2, with EA=1. */
    cmd[2] = (uint8_t)((sizeof l3 << 2) | 0x01u);
    memcpy(cmd + 3u, l3, sizeof l3);
    return 1;
}

int gsm_ua_ciphering_mode_cmd_valid(const uint8_t cmd[GSM_UA_L2_BYTES])
{
    if (!cmd || cmd[0] != 0x03u || cmd[1] != 0x03u ||
        cmd[2] != (uint8_t)((3u << 2) | 0x01u) ||
        cmd[3] != 0x05u || cmd[4] != 0x35u || cmd[5] != 0x00u)
        return 0;
    for (unsigned i = 6u; i < GSM_UA_L2_BYTES; ++i) {
        if (cmd[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_ciphering_complete_valid(const uint8_t ul[GSM_UA_L2_BYTES])
{
    if (!ul || ul[0] != 0x01u || (ul[1] & 0x01u) != 0u ||
        ul[2] != (uint8_t)((2u << 2) | 0x01u) ||
        ul[3] != 0x05u || ul[4] != 0x36u)
        return 0;
    for (unsigned i = 5u; i < GSM_UA_L2_BYTES; ++i) {
        if (ul[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_tmsi_complete_valid(const uint8_t ul[GSM_UA_L2_BYTES])
{
    if (!ul || ul[0] != 0x01u || (ul[1] & 0x01u) != 0u ||
        ul[2] != (uint8_t)((2u << 2) | 0x01u) ||
        ul[3] != 0x05u || ul[4] != 0x1Bu)
        return 0;
    for (unsigned i = 5u; i < GSM_UA_L2_BYTES; ++i) {
        if (ul[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_rr_release_ack_valid(const uint8_t rr[GSM_UA_L2_BYTES])
{
    return gsm_ua_rr_ack_nr_valid(rr, 2);
}

int gsm_ua_disc_valid(const uint8_t disc[GSM_UA_L2_BYTES])
{
    if (!disc || disc[0] != 0x01u || disc[1] != 0x53u ||
        disc[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_UA_L2_BYTES; ++i) {
        if (disc[i] != 0x2Bu)
            return 0;
    }
    return 1;
}

int gsm_ua_build_disc_ua(uint8_t ua[GSM_UA_L2_BYTES])
{
    if (!ua)
        return 0;
    memset(ua, 0x2Bu, GSM_UA_L2_BYTES);
    ua[0] = 0x01u;
    ua[1] = 0x73u;
    ua[2] = 0x01u;
    return 1;
}

int gsm_ua_build_rr_release(uint8_t release[GSM_UA_L2_BYTES])
{
    if (!release)
        return 0;
    memset(release, 0x2Bu, GSM_UA_L2_BYTES);
    release[0] = 0x03u; /* SAPI 0, BTS response address. */
    release[1] = 0x02u; /* U-frame DISC/Release command. */
    release[2] = 0x0Du; /* Three information octets, plus EA. */
    release[3] = 0x06u; /* RR protocol discriminator. */
    release[4] = 0x0Du; /* Channel Release. */
    release[5] = 0x00u; /* cause/normal release value. */
    return 1;
}

int gsm_ua_build_rr_release_followup(uint8_t release[GSM_UA_L2_BYTES])
{
    if (!release)
        return 0;
    memset(release, 0x2Bu, GSM_UA_L2_BYTES);
    release[0] = 0x03u; /* SAPI 0, BTS response address. */
    /* I-frame N(S)=1 (the TMSI command was a UI frame and consumed no
     * sequence step), N(R)=1 acknowledges the Reallocation Complete. */
    release[1] = 0x22u;
    release[2] = 0x0Du; /* Three information octets, plus EA. */
    release[3] = 0x06u; /* RR protocol discriminator. */
    release[4] = 0x0Du; /* Channel Release. */
    release[5] = 0x00u; /* cause/normal release value. */
    return 1;
}

void gsm_ua_build_rr_supervisory(uint8_t rr[GSM_UA_L2_BYTES], uint8_t sapi,
                                 uint8_t nr, int final)
{
    if (!rr)
        return;
    memset(rr, 0x2Bu, GSM_UA_L2_BYTES);
    rr[0] = (uint8_t)(((sapi & 7u) << 2) | 0x01u);
    rr[1] = (uint8_t)((((nr & 7u) << 5)) | (final ? 0x11u : 0x01u));
    rr[2] = 0x01u;
}

int gsm_ua_next_sdcch8_block(uint32_t uplink_block_fn,
                             uint32_t *downlink_block_fn)
{
    uint64_t after;
    uint64_t delta;
    uint64_t candidate;

    if (!downlink_block_fn || uplink_block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    after = ((uint64_t)uplink_block_fn + 4u) % GSM_UA_FN_MODULUS;
    delta = (GSM_UA_SDCCH8_PERIOD - (after % GSM_UA_SDCCH8_PERIOD)) %
            GSM_UA_SDCCH8_PERIOD;
    candidate = (after + delta) % GSM_UA_FN_MODULUS;
    *downlink_block_fn = (uint32_t)candidate;
    return 1;
}

int gsm_ua_next_sdcch8_block_after(uint32_t air_fn,
                                   uint32_t *next_downlink_block_fn)
{
    if (!next_downlink_block_fn || air_fn >= GSM_UA_FN_MODULUS)
        return 0;
    /* A network decision can arrive at any air-frame phase. An aligned
     * downlink still advances one multiframe; other phases round forward
     * to the next real subslot-0 opportunity instead of retaining the phase. */
    *next_downlink_block_fn =
        (uint32_t)(((uint64_t)air_fn + GSM_UA_SDCCH8_PERIOD -
                    air_fn % GSM_UA_SDCCH8_PERIOD) %
                   GSM_UA_FN_MODULUS);
    return 1;
}
