#include "gsm/l3/gsm_mt_call.h"
#include "gsm/l2/gsm_ua.h"
#include <string.h>

static void frame_fill(uint8_t f[GSM_MT_CALL_FRAME_BYTES]) { memset(f, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES); }
static GsmMtCallReason parse_i(const uint8_t *f, unsigned *ns, unsigned *nr,
                               unsigned *len, unsigned *pf)
{
    if (!f || f[0] != 0x01u) return GSM_MT_CALL_REASON_BAD_ADDRESS;
    if (!ns || !nr || !len || !pf || (f[1] & 1u) != 0u)
        return GSM_MT_CALL_REASON_BAD_CONTROL;
    /* LI has EA=1, M=0, and no extension/reserved bits. */
    if ((f[2] & 3u) != 1u || (f[2] & 0xC0u) != 0u)
        return GSM_MT_CALL_REASON_BAD_LENGTH;
    *len = f[2] >> 2;
    if (*len > 20u || 3u + *len > GSM_MT_CALL_FRAME_BYTES)
        return GSM_MT_CALL_REASON_BAD_LENGTH;
    *ns = (f[1] >> 1) & 7u; *nr = (f[1] >> 5) & 7u;
    *pf = (f[1] >> 4) & 1u;
    for (unsigned i = 3u + *len; i < GSM_MT_CALL_FRAME_BYTES; ++i)
        if (f[i] != GSM_MT_CALL_FILL) return GSM_MT_CALL_REASON_BAD_LENGTH;
    return GSM_MT_CALL_REASON_NONE;
}
/* Supervisory (S-format) RR: the handset's acknowledgement/poll of the
 * network's outstanding I-frame.  Address may be either direction encoding;
 * control must be RR with a zero-length information field over fill. */
static GsmMtCallReason parse_rr(const uint8_t *f, unsigned *nr, unsigned *pf)
{
    if (!f || !nr || !pf)
        return GSM_MT_CALL_REASON_BAD_CONTROL;
    if (f[0] != 0x01u && f[0] != 0x03u)
        return GSM_MT_CALL_REASON_BAD_ADDRESS;
    if ((f[1] & 3u) != 1u || ((f[1] >> 2) & 3u) != 0u)
        return GSM_MT_CALL_REASON_BAD_CONTROL;
    if (f[2] != 0x01u)
        return GSM_MT_CALL_REASON_BAD_LENGTH;
    for (unsigned i = 3u; i < GSM_MT_CALL_FRAME_BYTES; ++i)
        if (f[i] != GSM_MT_CALL_FILL)
            return GSM_MT_CALL_REASON_BAD_LENGTH;
    *nr = (f[1] >> 5) & 7u;
    *pf = (f[1] >> 4) & 1u;
    return GSM_MT_CALL_REASON_NONE;
}

static void rr(uint8_t *f, unsigned nr, unsigned final)
{
    frame_fill(f);
    f[0] = 3u;
    f[1] = (uint8_t)(0x01u | ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 1u;
}

/* Network-side SAPI-0 RR RESPONSE (address 0x01), mirroring the MO
 * ACTIVE precedent: only a response with F=1 advances the handset V(A)
 * out of GSM 04.06 timer-recovery; an RR command (address 0x03) cannot. */
static void rr_response(uint8_t *f, unsigned nr, unsigned final)
{
    frame_fill(f);
    f[0] = 0x01u;
    f[1] = (uint8_t)(0x01u | ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 1u;
}

static void connect_acknowledge(unsigned tx_ns, unsigned nr, uint8_t *f,
                                unsigned final)
{
    frame_fill(f);
    /* CONNECT ACKNOWLEDGE is the network's first I-frame on the fresh
     * traffic link.  It acknowledges the handset's CONNECT N(S)=1 with
     * N(R)=2 and retains the network-originated transaction direction. */
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) |
                     ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 0x09u;
    f[3] = 0x03u;
    f[4] = 0x0fu;
}

static void release_message(unsigned tx_ns, unsigned nr, uint8_t *f,
                            unsigned final)
{
    frame_fill(f);
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) |
                     ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 0x09u;
    f[3] = 0x03u;
    f[4] = 0x2du;
}

static int disconnect_valid(const uint8_t *u, unsigned n)
{
    /* RR owns the MS N(SD) bit (TS 24.007 11.2.3.2.1): STATUS can
     * change it before clearing. Keep the reserved bit and Cause LV exact. */
    return u && n == 5u && u[3] == 0x83u && (u[4] & 0xbfu) == 0x25u &&
           u[5] == 0x02u && u[6] == 0xe0u && u[7] == 0x90u;
}

static int disconnect_user_busy_valid(const uint8_t *u, unsigned n)
{
    /* Live NSE-1 pre-answer reject: CC DISCONNECT, user busy (cause 17).
     * Observed on air as `01 02 15 83 25 02 E0 91` (T200-reposted with
     * P=1 as `01 12 ...` while the BTS stays silent): the base message
     * type (N(SD)=0, like the pre-answer CONNECT 0x07) with the exact
     * Cause LV.  Distinct from the post-answer 0x65 normal clearing. */
    return u && n == 5u && u[3] == 0x83u && (u[4] & 0xbfu) == 0x25u &&
           u[5] == 0x02u && u[6] == 0xe0u && u[7] == 0x91u;
}

static int unanswered_state(GsmMtCallState state)
{
    return state == GSM_MT_CALL_WAIT_CONFIRMED ||
           state == GSM_MT_CALL_WAIT_ALERTING ||
           state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE ||
           state == GSM_MT_CALL_WAIT_ASSIGNMENT ||
           state == GSM_MT_CALL_WAIT_CONNECT;
}

static int release_ms_valid(const uint8_t *u, unsigned n)
{
    /* Handset RELEASE answering network clearing. Either MS N(SD)
     * value is valid, including after an in-call STATUS. NSE-3 also
     * appends Cause 16; retain that exact optional LV beside the bare form. */
    return u && u[3] == 0x83u && (u[4] & 0xbfu) == 0x2du &&
           (n == 2u ||
            (n == 6u && u[5] == 0x08u && u[6] == 0x02u &&
             u[7] == 0xe0u && u[8] == 0x90u));
}

static void release_complete_message(unsigned tx_ns, unsigned nr, uint8_t *f,
                                     unsigned final)
{
    frame_fill(f);
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) |
                     ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 0x09u;
    f[3] = 0x03u;
    f[4] = 0x2au;
}

static void network_disconnect_cause(unsigned tx_ns, unsigned nr,
                                           uint8_t cause_octet, uint8_t *f)
{
    /* Network-originated DISCONNECT: base message type 0x25 (0x65
     * sets the MS-only N(SD) bit and is not valid network-originated).
     * Cause octet 3 mirrors the on-air MS shape (GSM PLMN coding), as
     * does the MO network-disconnect builder. */
    frame_fill(f);
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) | ((nr & 7u) << 5));
    f[2] = 0x15u;
    f[3] = 0x03u;
    f[4] = 0x25u;
    f[5] = 0x02u;
    f[6] = 0xe0u;
    f[7] = cause_octet;
}

static void network_disconnect_19(unsigned tx_ns, unsigned nr, uint8_t *f)
{
    /* T301 DISCONNECT cause 19 (no answer from user, user alerted). */
    network_disconnect_cause(tx_ns, nr, 0x93u, f);
}

static int release_complete_valid(const uint8_t *u, unsigned n)
{
    /* Handset RELEASE COMPLETE answering our RELEASE.  The N(SD) bit
     * (bit 6) toggles with each MS CC message, so post-answer clearing
     * sees the base 0x2A (3rd message) while pre-answer reject clearing
     * sees 0x6A (4th message, live on air as `01 24 09 83 6A`, P=0 first
     * response; a P=1 T200 retry takes the same dragnet).  Both are the
     * same RELEASE COMPLETE; all other base types stay invalid. */
    return u && n == 2u && u[3] == 0x83u && (u[4] & 0xbfu) == 0x2au;
}

static void channel_release(unsigned tx_ns, unsigned nr, uint8_t *f,
                            unsigned final)
{
    frame_fill(f);
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) |
                     ((nr & 7u) << 5) |
                     (final ? 0x10u : 0u));
    f[2] = 0x0du;
    f[3] = 0x06u;
    f[4] = 0x0du;
    f[5] = 0x00u;
}

static int assignment_complete_valid(const uint8_t *u, unsigned n)
{
    return u && n == 3u && u[3] == 0x06u && u[4] == 0x29u &&
           u[5] == 0x00u;
}

static int cm_complete_valid(const uint8_t *u, unsigned n)
{
    /* RR Ciphering Mode Complete: two-octet L3, no channel-mode payload. */
    return u && n == 2u && u[3] == 0x06u && u[4] == 0x32u;
}

static int connect_valid(const uint8_t *u, unsigned n)
{
    /* Live NSE-1 FACCH after the answer key: CC, network-originated
     * transaction 0 as viewed by the MS, CONNECT. */
    return u && n == 2u && u[3] == 0x83u && u[4] == 0x07u;
}

int gsm_mt_call_admit_assignment_connect(GsmMtCall *c, const uint8_t *u)
{
    unsigned ns, nr, n, pf;
    if (!c || !c->tch_valid || c->state != GSM_MT_CALL_WAIT_ASSIGNMENT ||
        c->traffic_link_admitted || c->connect_before_assignment ||
        parse_i(u, &ns, &nr, &n, &pf) != GSM_MT_CALL_REASON_NONE ||
        ns != c->rx_ns || nr != c->tx_ns || !connect_valid(u, n))
        return 0;
    c->connect_before_assignment = 1u;
    c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    return 1;
}

void gsm_mt_call_init(GsmMtCall *c) { if (c) memset(c, 0, sizeof *c); }

int gsm_mt_call_configure_tch(GsmMtCall *c, uint16_t arfcn,
                              uint8_t tsc, uint8_t tn)
{
    if (!c || c->state != GSM_MT_CALL_READY || arfcn == 0u ||
        arfcn > 1023u || tsc >= 8u || tn >= 8u)
        return 0;
    c->tch_arfcn = arfcn;
    c->tch_tsc = tsc;
    c->tch_tn = tn;
    c->tch_valid = 1u;
    return 1;
}

/* TEMP-DIAG no-cipher A/B (revert with verdict). */
void gsm_mt_call_set_no_cipher(GsmMtCall *c, int on)
{
    if (c) c->no_cipher = on ? 1u : 0u;
}

int gsm_mt_call_configure_ciphering(GsmMtCall *c, unsigned algorithm)
{
    if (!c || c->state != GSM_MT_CALL_READY || algorithm > 1u)
        return 0;
    c->cipher_algorithm = (uint8_t)algorithm;
    return 1;
}

int gsm_mt_call_admit_initial_cipher(GsmMtCall *c)
{
    if (!c || c->state != GSM_MT_CALL_READY || !c->tch_valid ||
        !c->cipher_algorithm)
        return 0;
    c->state = GSM_MT_CALL_WAIT_INITIAL_CIPHER;
    c->tx_ns = 1u;
    return 1;
}

int gsm_mt_call_admit_setup(GsmMtCall *c)
{
    if (!c || c->state != GSM_MT_CALL_READY || !c->tch_valid ||
        c->cipher_algorithm)
        return 0;
    c->state = GSM_MT_CALL_WAIT_CONFIRMED;
    /* SETUP was transmitted as network I-frame N(S)=0.  The handset must
     * therefore acknowledge N(R)=1 while originating its first I-frame at
     * N(S)=0. */
    c->tx_ns = 1u;
    c->rx_ns = 0u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    /* A new transaction carries no clearing cause yet. */
    c->clear_cause = 0u;
    c->clear_cause_valid = 0u;
    return 1;
}

static void ciphering_command(unsigned tx_ns, unsigned rx_nr,
                              uint8_t algorithm, uint8_t *f)
{
    frame_fill(f);
    /* RR Ciphering Mode Command. The network I-frame
     * consumes tx_ns and acknowledges the handset with N(R). */
    f[0] = 0x03u;
    f[1] = (uint8_t)(((tx_ns & 7u) << 1) | ((rx_nr & 7u) << 5));
    f[2] = 0x0du;
    f[3] = 0x06u; /* RR protocol discriminator */
    f[4] = 0x35u; /* Ciphering Mode Command */
    f[5] = algorithm;
}

static void assignment_command(const GsmMtCall *c, uint8_t *f)
{
    frame_fill(f);
    /* The network I-frame consumes tx_ns and acknowledges the handset's
     * last I-frame with N(R)=rx_ns+1.  Pre-ciphering this was N(S)=1/N(R)=2
     * (0x42); after the cipher round-trip it is N(S)=2/N(R)=3 (0x64). */
    f[0] = 0x03u;
    f[1] = (uint8_t)(((c->tx_ns & 7u) << 1) |
                     (((c->rx_ns + 1u) & 7u) << 5));
    f[2] = 0x21u;
    f[3] = 0x06u; /* RR protocol discriminator */
    f[4] = 0x2eu; /* Assignment Command */
    f[5] = (uint8_t)((0x01u << 3) | c->tch_tn); /* TCH/F + ACCHs */
    f[6] = (uint8_t)((c->tch_tsc << 5) |
                     ((c->tch_arfcn >> 8) & 0x03u));
    f[7] = (uint8_t)c->tch_arfcn;
    f[8] = 0x00u; /* Power Command */
    f[9] = 0x63u; /* Channel Mode IEI */
    f[10] = 0x01u; /* speech full rate or version 1 */
}

int gsm_mt_call_build_ciphering_command(const GsmMtCall *c,
                                        uint8_t f[GSM_MT_CALL_FRAME_BYTES])
{
    if (!c || !f)
        return 0;
    if (c->state == GSM_MT_CALL_READY && c->tch_valid && c->cipher_algorithm) {
        ciphering_command(0u, 0u, c->cipher_algorithm, f);
        return 1;
    }
    if (c->state != GSM_MT_CALL_WAIT_ALERTING || c->tx_ns != 1u)
        return 0;
    ciphering_command(c->tx_ns, (unsigned)(c->rx_ns + 1u) & 7u,
                      c->cipher_algorithm, f);
    return 1;
}

int gsm_mt_call_prepare_ciphered_setup(const GsmMtCall *c,
                                      const uint8_t u[GSM_MT_CALL_FRAME_BYTES],
                                      const uint8_t setup[GSM_MT_CALL_FRAME_BYTES],
                                      GsmMtCallResult *o)
{
    unsigned ns, nr, n, pf;

    if (!c || !u || !setup || !o || c->state != GSM_MT_CALL_WAIT_INITIAL_CIPHER ||
        parse_i(u, &ns, &nr, &n, &pf) != GSM_MT_CALL_REASON_NONE ||
        ns != c->rx_ns || nr != c->tx_ns || !cm_complete_valid(u, n))
        return 0;
    memset(o, 0, sizeof *o);
    o->before = c->state;
    o->after = GSM_MT_CALL_WAIT_CONFIRMED;
    o->source_sequence = c->source_sequence + 1u;
    o->outbound_valid = 1u;
    memcpy(o->outbound, setup, sizeof o->outbound);
    o->outbound[1] = (uint8_t)((c->tx_ns << 1) | (((ns + 1u) & 7u) << 5) |
                              (pf << 4));
    return 1;
}

int gsm_mt_call_build_setup(uint8_t f[GSM_MT_CALL_FRAME_BYTES])
{
    static const uint8_t l3[] = {
        /* CC SETUP, transaction identifier 0, network-originated. */
        0x03u, 0x05u,
        /* Bearer Capability: speech, circuit mode, full-rate support. */
        0x04u, 0x04u, 0x60u, 0x02u, 0x00u, 0x81u,
        /* Signal IE: alerting on receipt of SETUP. */
        0x34u, 0x01u,
        /* Calling Party BCD: unknown/ISDN numbering, 1234567890. */
        0x5cu, 0x06u, 0x81u, 0x21u, 0x43u, 0x65u, 0x87u, 0x09u
    };

    if (!f) return 0;
    frame_fill(f);
    f[0] = 3u;
    f[1] = 0u;
    f[2] = (uint8_t)((sizeof l3 << 2) | 1u);
    memcpy(f + 3u, l3, sizeof l3);
    return 1;
}
int gsm_mt_call_build_setup_cli(uint8_t f[GSM_MT_CALL_FRAME_BYTES], const uint8_t *cli, size_t n)
{
    /* CLI is deliberately opt-in and must still be a bounded opaque IE. */
    if (!f || !cli || n > 20u) return 0;
    frame_fill(f); f[0]=3u; f[1]=0u;
    f[2]=(uint8_t)((n<<2)|1u); memcpy(f+3, cli, n); return 1;
}
unsigned gsm_mt_call_setup_info(uint8_t out[GSM_MT_CALL_SETUP_INFO_MAX],
                                const uint8_t *bcd, unsigned bcd_bytes)
{
    static const uint8_t prefix[] = {
        /* CC SETUP, transaction identifier 0, network-originated. */
        0x03u, 0x05u,
        /* Bearer Capability: speech, circuit mode, full-rate support. */
        0x04u, 0x04u, 0x60u, 0x02u, 0x00u, 0x81u,
        /* Signal IE: alerting on receipt of SETUP. */
        0x34u, 0x01u
    };
    unsigned len;
    if (!out || (!bcd && bcd_bytes > 0u) || bcd_bytes > 10u)
        return 0u;
    len = 13u + bcd_bytes;
    memcpy(out, prefix, sizeof prefix);
    out[10] = 0x5cu; /* Calling Party BCD IEI */
    out[11] = (uint8_t)(bcd_bytes + 1u);
    out[12] = 0x81u; /* unknown numbering, ISDN plan */
    if (bcd_bytes)
        memcpy(out + 13, bcd, bcd_bytes);
    return len;
}

int gsm_mt_call_build_rr_poll(const GsmMtCall *c,
                              uint8_t f[GSM_MT_CALL_FRAME_BYTES])
{
    if (!c || !f)
        return 0;
    frame_fill(f);
    f[0] = 3u;
    /* S-format RR, P=1, N(R) = our next expected N(S). */
    f[1] = (uint8_t)(0x01u | ((c->rx_ns & 7u) << 5) | 0x10u);
    f[2] = 1u;
    return 1;
}

int gsm_mt_call_build_sacch_fill(uint8_t f[GSM_MT_CALL_FRAME_BYTES])
{
    /* LAPDm SAPI-0 UI, zero-length information: address 0x03 (same
     * network-side address octet as every other builder here), control
     * 0x10 (UI), length 0x01 (EL=1, M=0, length 0).  Transport fill only:
     * it asserts no call state and expects no acknowledgement. */
    if (!f) return 0;
    frame_fill(f); f[0]=3u; f[1]=0x10u; f[2]=1u; return 1;
}

int gsm_mt_call_prepare(const GsmMtCall *c,
                        const uint8_t u[GSM_MT_CALL_FRAME_BYTES],
                        GsmMtCallResult *o)
{
    unsigned ns, nr, n, pf;
    int assignment_retransmit = 0;
    GsmMtCallReason why = GSM_MT_CALL_REASON_NONE;

    if (!c || !u || !o)
        return 0;
    memset(o, 0, sizeof *o);
    o->before = c->state;
    o->after = c->state;
    o->source_sequence = c->source_sequence + 1u;
    if (o->source_sequence == 0u)
        o->source_sequence = 1u;

    if (c->state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
        c->state == GSM_MT_CALL_WAIT_UA_DELIVERY) {
        /* Channel Release is followed by the handset's exact SAPI-0 DISC.
         * Reply with the standards-shaped empty UA on the same generic
         * FACCH transport.  A repeated DISC while that UA is still on air
         * replaces the pending response without changing sequence space. */
        if (!gsm_ua_disc_valid(u))
            why = GSM_MT_CALL_REASON_BAD_MESSAGE;
        else if (!gsm_ua_build_disc_ua(o->outbound))
            why = GSM_MT_CALL_REASON_BAD_ARGUMENT;
        else {
            o->outbound_valid = 1u;
            o->retransmit = c->state == GSM_MT_CALL_WAIT_UA_DELIVERY;
            o->after = GSM_MT_CALL_WAIT_UA_DELIVERY;
        }
    } else if (c->state == GSM_MT_CALL_COMPLETE) {
        unsigned snr, spf;
        GsmMtCallReason sr = parse_rr(u, &snr, &spf);
        if (sr == GSM_MT_CALL_REASON_NONE) {
            /* The handset's RR acknowledges the network's outstanding
             * I-frame(s); with P=1 it demands an immediate reply.  Answer
             * with our receive state and mirror F, advancing neither
             * sequence space and leaving the call state untouched, so the
             * established LAPDm link and its radio schedule stay alive. */
            if (snr != c->tx_ns)
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            else {
                rr(o->outbound, c->rx_ns, spf);
                o->outbound_valid = 1u;
                o->retransmit = 1u;
                o->supervisory = 1u;
                o->after = GSM_MT_CALL_COMPLETE;
            }
        } else {
        GsmMtCallReason pr = parse_i(u, &ns, &nr, &n, &pf);
        if (pr != GSM_MT_CALL_REASON_NONE)
            why = pr;
        else if (disconnect_valid(u, n)) {
            if (nr != c->tx_ns || ns != c->rx_ns)
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            else {
                release_message(c->tx_ns, c->rx_ns + 1u,
                                o->outbound, pf);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
                o->clear_cause = 16u;
                o->clear_cause_valid = 1u;
            }
        }
        else if (!connect_valid(u, n) ||
                 (c->connect_before_assignment && nr == c->tx_ns)) {
            /* A CONNECT carried across Assignment can reappear on the
             * new FACCH with N(R) already acknowledging the CC reply.
             * Only its link-layer sequence still needs an acknowledgement.
             * An in-sequence (or duplicate) I-frame whose L3 needs no CC
             * action here — live: CC STATUS cause 98 in the active call.
             * LAPDm still owes the acknowledgement or the handset
             * retransmits at T200 until the link dies (the ROM6
             * LOST_SERVICE chain).  Answer with the RR response: N(R)
             * consumes a new N(S), re-acks a duplicate, F mirrors P.
             * Out-of-window N(S) stays rejected.  Mirrors the MO ACTIVE
             * RR-ack precedent. */
            if (ns == c->rx_ns ||
                ns == ((c->rx_ns + 7u) & 7u)) {
                rr_response(o->outbound,
                            ns == c->rx_ns ? ((ns + 1u) & 7u)
                                           : c->rx_ns,
                            pf);
                o->outbound_valid = 1u;
                o->retransmit = 1u;
                o->supervisory = 1u;
                o->after = GSM_MT_CALL_COMPLETE;
            } else
                why = GSM_MT_CALL_REASON_DUPLICATE;
        }
        else if (!pf)
            why = GSM_MT_CALL_REASON_BAD_CONTROL;
        else if (nr != ((c->tx_ns + 7u) & 7u) ||
                 ns != ((c->rx_ns + 7u) & 7u))
            why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        else {
            /* T200 retry of the already consumed CONNECT.  Repeat the
             * original network I-frame with F=1; neither endpoint's LAPDm
             * sequence space advances a second time. */
            connect_acknowledge((c->tx_ns + 7u) & 7u, c->rx_ns,
                                o->outbound, 1u);
            o->outbound_valid = 1u;
            o->retransmit = 1u;
            o->after = GSM_MT_CALL_COMPLETE;
        }
        }
    } else if ((c->state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE ||
                c->state == GSM_MT_CALL_WAIT_NETWORK_RELEASE) &&
               parse_i(u, &ns, &nr, &n, &pf) == GSM_MT_CALL_REASON_NONE &&
               n >= 2u && u[3] == 0x06u) {
        /* RR can finish ciphering after CC has started clearing. LAPDm
         * still owes the acknowledgement, or that I-frame's T200 retries
         * block the handset's later CC release message. */
        if (nr != c->tx_ns ||
            (ns != c->rx_ns && ns != ((c->rx_ns + 7u) & 7u)))
            why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        else {
            rr_response(o->outbound,
                        ns == c->rx_ns ? ((ns + 1u) & 7u) : c->rx_ns, pf);
            o->outbound_valid = o->retransmit = o->supervisory = 1u;
        }
    } else if (!c->connect_before_assignment && unanswered_state(c->state) &&
               parse_i(u, &ns, &nr, &n, &pf) == GSM_MT_CALL_REASON_NONE &&
               disconnect_user_busy_valid(u, n)) {
        /* CC rejection remains valid while RR ciphering or assignment is
         * in progress. The current bearer and its LAPDm counters still
         * decide admission; a T200 repost mirrors F without bypassing RR. */
        if (nr != c->tx_ns || ns != c->rx_ns)
            why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        else {
            release_message(c->tx_ns, c->rx_ns + 1u, o->outbound, pf);
            o->outbound_valid = 1u;
            o->after = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
            o->clear_cause = 17u;
            o->clear_cause_valid = 1u;
        }
    } else if (c->state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
               !c->traffic_link_admitted) {
        why = GSM_MT_CALL_REASON_OUT_OF_ORDER;
    } else if (c->state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               parse_rr(u, &nr, &pf) == GSM_MT_CALL_REASON_NONE) {
        if (nr != c->tx_ns) why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        else {
            rr(o->outbound, c->rx_ns, pf);
            o->outbound_valid = o->retransmit = o->supervisory = 1u;
        }
    } else if (c->state == GSM_MT_CALL_WAIT_NETWORK_RELEASE) {
        unsigned snr, spf;
        GsmMtCallReason sr = parse_rr(u, &snr, &spf);
        if (sr == GSM_MT_CALL_REASON_NONE) {
            /* The handset may acknowledge our T301 DISCONNECT with a bare
             * supervisory RR.  Answer with our receive state and mirror F,
             * advancing neither sequence space, exactly as on COMPLETE. */
            if (snr != c->tx_ns)
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            else {
                rr(o->outbound, c->rx_ns, spf);
                o->outbound_valid = 1u;
                o->retransmit = 1u;
                o->supervisory = 1u;
                o->after = GSM_MT_CALL_WAIT_NETWORK_RELEASE;
            }
        } else {
            GsmMtCallReason pr = parse_i(u, &ns, &nr, &n, &pf);
            if (pr != GSM_MT_CALL_REASON_NONE)
                why = pr;
            else if (nr != c->tx_ns || ns != c->rx_ns)
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            else if (!release_ms_valid(u, n))
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            else {
                /* The handset RELEASE answers our DISCONNECT: consume it
                 * and queue RELEASE COMPLETE.  The clearing cause (19) was
                 * recorded when T301 originated the DISCONNECT.  A P=1
                 * RELEASE is the same I-frame retransmitted after a lost
                 * response; mirror F in that bounded retry case. */
                release_complete_message(c->tx_ns, c->rx_ns + 1u,
                                         o->outbound, pf);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE;
            }
        }
    } else {
        GsmMtCallReason pr = parse_i(u, &ns, &nr, &n, &pf);
        if (pr != GSM_MT_CALL_REASON_NONE)
            why = pr;
        else if (c->state == GSM_MT_CALL_WAIT_CONNECT) {
            assignment_retransmit = assignment_complete_valid(u, n);
            if (assignment_retransmit) {
                if (!pf)
                    why = GSM_MT_CALL_REASON_BAD_CONTROL;
                else if (nr != c->tx_ns ||
                         ns != ((c->rx_ns + 7u) & 7u))
                    why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            } else if (nr != c->tx_ns || ns != c->rx_ns) {
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
            }
        } else if (c->state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE) {
            /* The first RELEASE COMPLETE can be erased on FACCH.  NSE-1
             * then retries the same N(S)/N(R) with P=1 after T200.  From
             * the BTS side this is still the first consumed I-frame, so
             * accept it and mirror F in Channel Release below. */
            if (ns != c->rx_ns || (nr != c->tx_ns &&
                !(nr == ((c->tx_ns - 1u) & 7u) && release_ms_valid(u, n))))
                why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        } else if (pf) {
            why = GSM_MT_CALL_REASON_BAD_CONTROL;
        } else if (nr != c->tx_ns || ns != c->rx_ns) {
            why = GSM_MT_CALL_REASON_BAD_SEQUENCE;
        }

        if (why == GSM_MT_CALL_REASON_NONE &&
            c->state == GSM_MT_CALL_WAIT_CONFIRMED) {
            /* CALL CONFIRMED may carry Bearer Capability and CC
             * Capabilities IEs.  The live NSE-1 frame does; preserve the
             * strict LAPDm envelope while accepting its bounded optional
             * L3 IEs. */
            if (n < 2u || u[3] != 0x83u || u[4] != 0x08u)
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            else {
                rr(o->outbound, (c->rx_ns + 1u) & 7u, 0u);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_ALERTING;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_ALERTING) {
            if (n < 2u || u[3] != 0x83u || u[4] != 0x41u) {
                /* CC message type carries the two-bit send sequence number
                 * in bits 7..6.  NSE-1 emits its second CC message as
                 * SSN=1 plus ALERTING (0x40 | 0x01), exactly 0x41. */
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            } else {
                /* An early CMC and SETUP consume two network send slots.
                 * A saved call from the older sequence can still have
                 * sent only SETUP and must finish its pending ciphering. */
                if ((c->cipher_algorithm && c->tx_ns == 2u) ||
                    (c->no_cipher && !c->cipher_algorithm)) {
                    assignment_command(c, o->outbound);
                    o->outbound_valid = 1u;
                    o->after = GSM_MT_CALL_WAIT_ASSIGNMENT;
                } else {
                    ciphering_command(c->tx_ns, (unsigned)(c->rx_ns + 1u) & 7u,
                                      c->cipher_algorithm, o->outbound);
                    o->outbound_valid = 1u;
                    o->after = GSM_MT_CALL_WAIT_CIPHER_COMPLETE;
                }
            } /* end if (ALERTING) */
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE) {
            /* The handset's Ciphering Mode Complete is its N(S)=2 I-frame
             * acknowledging our N(S)=1.  Reply with Assignment Command as
             * network I-frame N(S)=2 with N(R)=3. */
            if (connect_valid(u, n)) {
                /* Late assignment: the answered handset may originate CC
                 * CONNECT on the SDCCH before RR has moved it to TCH/F.  It
                 * still acknowledges the ciphering command at LAPDm (N(R)=2).
                 * Use this exact in-sequence CONNECT to trigger Assignment;
                 * its CC acknowledgement is held until the fresh FACCH link
                 * is established by SABM/UA and Assignment Complete. */
                connect_acknowledge(c->tx_ns, c->rx_ns + 1u,
                                    o->outbound, pf);
                o->outbound_valid = 1u;
                o->late_assignment = 1u;
                o->after = GSM_MT_CALL_WAIT_LATE_ASSIGNMENT;
            } else if (!cm_complete_valid(u, n))
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            else {
                assignment_command(c, o->outbound);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_ASSIGNMENT;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_ASSIGNMENT) {
            /* Live NSE-1 FACCH: RR Assignment Complete, cause normal event.
             * Its traffic-link I-frame starts at N(S)=0/N(R)=0 after the
             * empty SABM/UA exchange above. */
            if (!assignment_complete_valid(u, n))
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            else if (c->connect_before_assignment) {
                /* Assignment Complete is N(S)=0 on the new FACCH link.  The
                 * first network I-frame both acknowledges it at LAPDm and
                 * completes the already-seen CC CONNECT transaction. */
                connect_acknowledge(c->tx_ns, c->rx_ns + 1u,
                                    o->outbound, pf);
                o->outbound_valid = 1u;
                o->late_assignment = 1u;
                o->after = GSM_MT_CALL_COMPLETE;
            }
            else {
                rr(o->outbound, 1u, 0u);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_CONNECT;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT) {
            /* After acknowledging the early CONNECT on SDCCH, ROM6 finishes
             * the already-started ciphering procedure. Its in-sequence Ciphering
             * Mode Complete is the physical trigger for late Assignment. */
            if (!cm_complete_valid(u, n))
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            else {
                assignment_command(c, o->outbound);
                o->outbound_valid = 1u;
                o->late_assignment = 1u;
                o->after = GSM_MT_CALL_WAIT_ASSIGNMENT;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_CONNECT) {
            if (assignment_retransmit) {
                /* T200 expiry retransmits the already accepted Assignment
                 * Complete with P=1.  Reply RR/F=1 without consuming another
                 * I-frame sequence number or leaving the answer-wait state. */
                rr(o->outbound, c->rx_ns, 1u);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_CONNECT;
            } else if (!connect_valid(u, n)) {
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            } else {
                /* A P=1 CONNECT is the same I-frame retransmitted after a
                 * lost response.  Reflect F=1 in that bounded retry case. */
                connect_acknowledge(c->tx_ns, c->rx_ns + 1u,
                                    o->outbound, pf);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_COMPLETE;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE &&
                   c->state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE) {
            if (!release_complete_valid(u, n) && !release_ms_valid(u, n)) {
                why = GSM_MT_CALL_REASON_BAD_MESSAGE;
            } else {
                channel_release(c->tx_ns, c->rx_ns + 1u,
                                o->outbound, pf);
                o->outbound_valid = 1u;
                o->after = GSM_MT_CALL_WAIT_CHANNEL_RELEASE;
            }
        } else if (why == GSM_MT_CALL_REASON_NONE) {
            why = GSM_MT_CALL_REASON_OUT_OF_ORDER;
        }
    }

    o->reason = why;
    return why == GSM_MT_CALL_REASON_NONE;
}

int gsm_mt_call_prepare_t301_disconnect(const GsmMtCall *c,
                                        GsmMtCallResult *o)
{
    if (!c || !o)
        return 0;
    memset(o, 0, sizeof *o);
    o->before = c->state;
    o->after = c->state;
    o->source_sequence = c->source_sequence + 1u;
    if (o->source_sequence == 0u)
        o->source_sequence = 1u;
    if (c->state != GSM_MT_CALL_WAIT_CONNECT) {
        o->reason = GSM_MT_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    /* T301 expiry has no uplink: the network I-frame consumes tx_ns and
     * acknowledges the handset's last I-frame with N(R)=rx_ns. */
    network_disconnect_19(c->tx_ns, c->rx_ns, o->outbound);
    o->outbound_valid = 1u;
    o->after = GSM_MT_CALL_WAIT_NETWORK_RELEASE;
    o->clear_cause = 19u;
    o->clear_cause_valid = 1u;
    o->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_prepare_network_disconnect(const GsmMtCall *c,
                                             GsmMtCallResult *o)
{
    if (!c || !o)
        return 0;
    memset(o, 0, sizeof *o);
    o->before = c->state;
    o->after = c->state;
    o->source_sequence = c->source_sequence + 1u;
    if (o->source_sequence == 0u)
        o->source_sequence = 1u;
    /* Network clearing of the resting call, answered, ringing, or
     * still setting up: normal CC DISCONNECT cause 16.  The network
     * I-frame consumes tx_ns and acknowledges the handset's last
     * I-frame with N(R)=rx_ns, exactly like the T301 DISCONNECT.
     * Refuses when no transaction exists yet (READY), when it is
     * already gone (RELEASED/FAILED), or while another clearing
     * owns the teardown states. */
    if (c->state != GSM_MT_CALL_COMPLETE &&
        c->state != GSM_MT_CALL_WAIT_CONNECT &&
        c->state != GSM_MT_CALL_WAIT_CONFIRMED &&
        c->state != GSM_MT_CALL_WAIT_ALERTING &&
        c->state != GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
        c->state != GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
        c->state != GSM_MT_CALL_WAIT_ASSIGNMENT) {
        o->reason = GSM_MT_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    network_disconnect_cause(c->tx_ns, c->rx_ns, 0x90u, o->outbound);
    o->outbound_valid = 1u;
    o->after = GSM_MT_CALL_WAIT_NETWORK_RELEASE;
    o->clear_cause = 16u;
    o->clear_cause_valid = 1u;
    o->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_prepare_network_channel_release(const GsmMtCall *c,
                                                GsmMtCallResult *o)
{
    if (!c || !o)
        return 0;
    memset(o, 0, sizeof *o);
    o->before = c->state;
    o->after = c->state;
    o->source_sequence = c->source_sequence + 1u;
    if (o->source_sequence == 0u)
        o->source_sequence = 1u;
    if (c->state != GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE) {
        o->reason = GSM_MT_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    channel_release(c->tx_ns, c->rx_ns, o->outbound, 0u);
    o->outbound_valid = 1u;
    o->after = GSM_MT_CALL_WAIT_CHANNEL_RELEASE;
    o->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_commit(GsmMtCall *c, const GsmMtCallResult *o)
{
    if (!c || !o || o->reason != GSM_MT_CALL_REASON_NONE ||
        !o->outbound_valid || o->before != c->state ||
        o->source_sequence == 0u ||
        o->source_sequence != c->source_sequence + 1u)
        return 0;
    if (o->retransmit &&
        !((o->before == GSM_MT_CALL_COMPLETE &&
           o->after == GSM_MT_CALL_COMPLETE) ||
          (o->before == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
           o->after == GSM_MT_CALL_WAIT_NETWORK_RELEASE) ||
          (o->before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           o->after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE) ||
          (o->before == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           o->after == GSM_MT_CALL_WAIT_UA_DELIVERY)))
        return 0;
    if (!(o->after == GSM_MT_CALL_WAIT_CONFIRMED &&
          o->before == GSM_MT_CALL_WAIT_INITIAL_CIPHER) &&
        o->after != GSM_MT_CALL_WAIT_ALERTING &&
        o->after != GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
        o->after != GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
        o->after != GSM_MT_CALL_WAIT_ASSIGNMENT &&
        o->after != GSM_MT_CALL_WAIT_CONNECT &&
        o->after != GSM_MT_CALL_COMPLETE &&
        o->after != GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        o->after != GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
        o->after != GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
        o->after != GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
        o->after != GSM_MT_CALL_WAIT_UA_DELIVERY)
        return 0;
    c->source_sequence = o->source_sequence;
    c->state = o->after;
    if (o->late_assignment &&
        o->before == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
        o->after == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT)
        c->connect_before_assignment = 1u;
    /* A valid transition cause sticks for the call lifetime: the first
     * clearing cause wins (no later commit may overwrite it), and
     * cause-less transitions (RR repeats, supervisory polls, originated
     * Channel Release) never erase it. */
    if (o->clear_cause_valid && !c->clear_cause_valid) {
        c->clear_cause = o->clear_cause;
        c->clear_cause_valid = 1u;
    }
    if (o->after == GSM_MT_CALL_WAIT_CONFIRMED) {
        c->tx_ns = 2u;
        c->rx_ns = 1u;
    } else if (o->after == GSM_MT_CALL_WAIT_ALERTING) {
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE) {
        /* Ciphering Mode Command is network I-frame N(S)=1 and
         * acknowledges the handset's ALERTING with N(R)=2. */
        c->tx_ns = 2u;
        c->rx_ns = 2u;
    } else if (o->after == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT) {
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_ASSIGNMENT &&
               o->before == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
               o->late_assignment) {
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_ASSIGNMENT) {
        /* Assignment Command is network I-frame N(S)=2 and acknowledges
         * the handset's Ciphering Mode Complete with N(R)=3. */
        c->tx_ns = 3u;
        c->rx_ns = 3u;
    } else if (o->after == GSM_MT_CALL_WAIT_CONNECT) {
        /* RR N(R)=1 acknowledges Assignment Complete without consuming a
         * network I-frame sequence number on the fresh traffic link. */
        c->tx_ns = 0u;
        c->rx_ns = 1u;
    } else if (o->after == GSM_MT_CALL_COMPLETE && !o->retransmit) {
        /* CONNECT ACKNOWLEDGE consumes the network's N(S)=0 and the
         * handset's CONNECT N(S)=1. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               (o->before == GSM_MT_CALL_COMPLETE ||
                unanswered_state(o->before))) {
        /* The handset DISCONNECT (cause 16 post-answer, cause 17
         * pre-answer) is consumed and RELEASE is sent. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               (o->before == GSM_MT_CALL_WAIT_CONNECT ||
                o->before == GSM_MT_CALL_COMPLETE ||
                o->before == GSM_MT_CALL_WAIT_CONFIRMED ||
                o->before == GSM_MT_CALL_WAIT_ALERTING ||
                o->before == GSM_MT_CALL_WAIT_CIPHER_COMPLETE ||
                o->before == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT ||
                o->before == GSM_MT_CALL_WAIT_ASSIGNMENT)) {
        /* Originated T301 DISCONNECT (pre-answer) or network DISCONNECT
         * consumes a network send slot; no uplink is consumed. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               o->before == GSM_MT_CALL_WAIT_NETWORK_RELEASE) {
        /* The handset RELEASE is consumed and RELEASE COMPLETE is sent. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               o->before == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE) {
        /* Originated RR Channel Release consumes a network send slot; no
         * uplink is consumed. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
    } else if (o->after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               o->before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE) {
        /* RELEASE COMPLETE N(S)=3 is consumed and RR Channel Release N(S)=2
         * is sent on the still-established traffic LAPDm link. */
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
        c->rx_ns = (uint8_t)((c->rx_ns + 1u) & 7u);
    }
    if (o->supervisory &&
        (o->after == GSM_MT_CALL_COMPLETE ||
         o->after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE ||
         o->after == GSM_MT_CALL_WAIT_NETWORK_RELEASE) &&
        o->before == o->after) {
        /* A supervisory RR carries the receive state we just emitted:
         * V(R) follows its N(R) (consumes a new N(S), identity on a
         * duplicate re-ack or a bare-RR reply). */
        c->rx_ns = (uint8_t)((o->outbound[1] >> 5) & 7u);
    }
    if (o->before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE && o->supervisory)
        c->release_acknowledged = 1u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_step(GsmMtCall *c, const uint8_t u[GSM_MT_CALL_FRAME_BYTES],
                     GsmMtCallResult *o)
{
    if (!c || !u || !o)
        return 0;
    if (!gsm_mt_call_prepare(c, u, o)) {
        c->reason = o->reason;
        return 0;
    }
    if (!gsm_mt_call_commit(c, o)) {
        c->reason = GSM_MT_CALL_REASON_OUT_OF_ORDER;
        o->reason = c->reason;
        o->after = c->state;
        return 0;
    }
    return 1;
}
const char *gsm_mt_call_reason_name(GsmMtCallReason r)
{ static const char *n[]={"none","bad-argument","bad-address","bad-control","bad-length","bad-message","bad-sequence","duplicate","out-of-order"}; return r<=GSM_MT_CALL_REASON_OUT_OF_ORDER?n[r]:"unknown"; }
