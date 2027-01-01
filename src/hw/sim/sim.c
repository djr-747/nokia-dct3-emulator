// MAD2 SIMI. Firmware drives this T=0 reader through 0x36–0x3F.
// The standalone card never sees a register, interrupt or guest clock.
#include "hw/mad2/mad2.h"
#include "hw/sim/sim.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef __EMSCRIPTEN__
#include "sim_bridge.h"
#endif

// SIMI_UART_INT bits, decoded from the firmware's FIQ6 ISR (0x2D490E). The ISR tests
// each bit with `lsr #n; bcc` (carry = bit n-1) and dispatches:
//   lsr #6 -> bit5 -> post SM "status 6"            (desc 0x32E748)
//   lsr #5 -> bit4 -> sim_advance 0x2D46E4 (TX-empty -> SM "status 7")
//   lsr #7 -> bit6 -> sim_receive 0x2D487C (RX data ready)
//   lsr #2 -> bit1 -> post SM "status 16"           (desc 0x32E770)
//   lsr #8 -> bit7 -> post SM "status 15"           (desc 0x32E768)
// So bit6 = RX-ready and bit4 = TX-empty/threshold (the one that yields status 7).
#define SIM_INT_RXRDY    0x40u   // bit6: RX data available
#define SIM_INT_TXEMPTY  0x10u   // bit4: TX FIFO drained (drives sim_advance -> status 7)

// --- RX FIFO helpers ---------------------------------------------------------
static int sim_rx_count(const Mad2* m) {
    return (int)((uint16_t)(m->sim.rx_tail - m->sim.rx_head));
}
static int sim_stage_count(const Mad2* m) {
    return (int)((uint16_t)(m->sim.rx_stage_tail - m->sim.rx_stage_head));
}
// Push directly into the VISIBLE RX FIFO the firmware reads.
static void sim_rx_push_raw(Mad2* m, uint8_t b) {
    if ((uint16_t)(m->sim.rx_tail - m->sim.rx_head) >= sizeof(m->sim.rx)) return; // full: drop
    m->sim.rx[m->sim.rx_tail % sizeof(m->sim.rx)] = b;
    m->sim.rx_tail++;
}
// Response emitters call sim_rx_push: when pacing is enabled the byte is STAGED (drip-fed
// one-per-cadence by sim_tick); when disabled it lands in the visible FIFO immediately.
static void sim_rx_push(Mad2* m, uint8_t b) {
    if (m->sim.rx_pace_cyc > 0) {
        if ((uint16_t)(m->sim.rx_stage_tail - m->sim.rx_stage_head) >= sizeof(m->sim.rx_stage)) return;
        m->sim.rx_stage[m->sim.rx_stage_tail % sizeof(m->sim.rx_stage)] = b;
        m->sim.rx_stage_tail++;
    } else {
        sim_rx_push_raw(m, b);
    }
}
static uint8_t sim_rx_pop(Mad2* m) {
    if (m->sim.rx_head == m->sim.rx_tail) return 0xFF;
    return m->sim.rx[m->sim.rx_head++ % sizeof(m->sim.rx)];
}
// Make the firmware notice queued RX bytes: report them via SIMI_RXD_QUE, set the
// RX-ready UART-int bit, and assert FIQ6. When pacing, the staged response is released
// byte-by-byte from sim_tick (which raises FIQ6 per byte); here we only arm the first
// release so no bytes are made visible faster than the serial rate.
static void sim_rx_signal(Mad2* m) {
    if (m->sim.rx_pace_cyc > 0) {
        if (sim_stage_count(m) > 0 && m->sim.rx_release_next_cyc <= m->rtc_mono)
            m->sim.rx_release_next_cyc = m->rtc_mono;   // release the first byte on the next tick
        peripheral_limit(&m->peripherals, sim_transport_deadline(&m->sim, 0));
        // still surface any bytes already visible in sim_rx[]
        if (sim_rx_count(m) > 0) { m->sim.uart_int |= SIM_INT_RXRDY; mad2_raise_fiq(m, 6); }
        return;
    }
    if (sim_rx_count(m) > 0) {
        m->sim.uart_int |= SIM_INT_RXRDY;
        mad2_raise_fiq(m, 6);          // FIQ6 = SIM-UART
    }
}
// Signal "TX FIFO drained" (bit4). The firmware's sim_advance reads the bytes-sent
// counter vs. the command length: when all bytes are out it posts SM status 7 (the
// "ACK, continue" the SELECT/data sends gate on); otherwise it transmits more. Our
// TX FIFO drains instantly (TXD_QUE reads 0), so we raise this right after a flush.
static void sim_txempty_signal(Mad2* m) {
    m->sim.uart_int |= SIM_INT_TXEMPTY;
    mad2_raise_fiq(m, 6);              // FIQ6 = SIM-UART (bit4 = TX-empty)
}


uint8_t simi_card_identity(const SimCard *card, char out[16])
{
    size_t n;
    const uint8_t *imsi = sim_file_data(card, 0x7F20, 0x6F07, &n);
    memset(out, 0, 16);
    sim_decode_imsi(imsi, n, out);
    const uint8_t *ad = sim_file_data(card, 0x7F20, 0x6FAD, &n);
    return ad && n >= 4 && (ad[3] & 15) == 3 ? 3 : 2;
}

static void cache_identity(SimState *st)
{
    st->mnc_digits = simi_card_identity(&st->card, st->imsi);
}

void mad2_sim_current_imsi(const Mad2* m, char out[16])
{
    if (!out) return;
    const char *imsi = m ? sim_subscription(&m->sim, &m->mbus).imsi : NULL;
    memcpy(out, imsi && imsi[0] ? imsi : "505010000000001", 16);
    out[15] = '\0';
}

void mad2_sim_home_plmn(uint8_t out[3])
{
    memcpy(out, (uint8_t[]){0x05, 0xF5, 0x10}, 3);
}

/* Parse a BTS PLMN override in "MCC-MNC" decimal form ("001-01",
 * "505-01", "310-260"). Produces 3-byte LAI packing (MNC filler 0xF for
 * 2-digit MNCs). Returns 1 on success, 0 on malformed input (caller keeps
 * its previous value). Refactor Phase 7.7: the BTS cell identity is
 * configured independently of SIM subscriber identity. */
int mad2_plmn_parse(const char *s, uint8_t out[3]) {
    unsigned mcc[3], mnc[3];
    int mnc_len = 0;
    size_t i = 0;
    if (!s || !out)
        return 0;
    for (int k = 0; k < 3; k++) {
        if (s[i] < '0' || s[i] > '9')
            return 0;
        mcc[k] = (unsigned)(s[i] - '0');
        i++;
    }
    if (s[i] != '-')
        return 0;
    i++;
    while (mnc_len < 3 && s[i] >= '0' && s[i] <= '9') {
        mnc[mnc_len++] = (unsigned)(s[i] - '0');
        i++;
    }
    if ((mnc_len != 2 && mnc_len != 3) || s[i] != '\0')
        return 0;
    out[0] = (uint8_t)((mcc[1] << 4) | mcc[0]);
    out[1] = (uint8_t)(((mnc_len == 3 ? mnc[2] : 0x0Fu) << 4) | mcc[2]);
    out[2] = (uint8_t)((mnc[1] << 4) | mnc[0]);
    return 1;
}

void mad2_sim_current_plmn(const Mad2* m, uint8_t out[3]) {
    char imsi[16] = {0};
    mad2_sim_current_imsi(m, imsi);
    size_t n = strlen(imsi);
    if (n < 5u) {
        mad2_sim_home_plmn(out);
        return;
    }
    uint8_t d1 = (uint8_t)(imsi[0] - '0');
    uint8_t d2 = (uint8_t)(imsi[1] - '0');
    uint8_t d3 = (uint8_t)(imsi[2] - '0');
    uint8_t d4 = (uint8_t)(imsi[3] - '0');
    uint8_t d5 = (uint8_t)(imsi[4] - '0');
    uint8_t d6 = (n > 5u) ? (uint8_t)(imsi[5] - '0') : 0u;
    int mnc3 = m && sim_subscription(&m->sim, &m->mbus).mnc_digits == 3u;
    if (d1 > 9u || d2 > 9u || d3 > 9u || d4 > 9u || d5 > 9u ||
        (mnc3 && d6 > 9u)) {
        mad2_sim_home_plmn(out);
        return;
    }
    out[0] = (uint8_t)((d2 << 4) | d1);
    out[1] = (uint8_t)(((mnc3 ? d6 : 0x0Fu) << 4) | d3);
    out[2] = (uint8_t)((d5 << 4) | d4);
}

void simi_init(SimState *st, int present, const char *pin, const char *puk,
               int enabled, uint64_t threshold)
{
    memset(st, 0, sizeof *st);
    sim_init(&st->card, SIM_PROFILE_DEFAULT);
    if (!sim_set_code(&st->card, 0, pin && *pin ? pin : NULL,
                      puk && *puk ? puk : NULL, enabled))
        fprintf(stderr, "[sim] ignoring invalid SIMPIN/SIMPUK configuration\n");
    sim_begin_epoch(&st->card);
    cache_identity(st);
    st->rx_pace_cyc = 13542;  // 960 T=0 characters per second at 13 MHz
    st->wwt_threshold_cyc = threshold;
    st->present = !!present;
    st->log = getenv("SIMLOG") != NULL;
#ifndef __EMSCRIPTEN__
    const char *device = getenv("SIMBRIDGE");
    if (device && *device)
        st->reader = -1;
#endif
}

void simi_close(SimState *st)
{
#ifndef __EMSCRIPTEN__
    if (st->reader > 0) {
        sim_bridge_deactivate(st->reader - 1);
        sim_bridge_close(st->reader - 1);
    }
#endif
    st->reader = 0;
    sim_destroy(&st->card);
}

int simi_transport_valid(const SimState *st)
{
    return st->present <= 1 && st->present_seen <= 1 &&
        st->atr_pending <= 1 && st->t0_state <= 1 &&
        (!st->insert_cyc || !st->present) && st->rx_pace_cyc >= 0 &&
        (uint16_t)(st->rx_tail - st->rx_head) <= sizeof st->rx &&
        (uint16_t)(st->rx_stage_tail - st->rx_stage_head) <= sizeof st->rx_stage &&
        st->apdu_len <= sizeof st->apdu && st->tx_len <= sizeof st->tx &&
        st->imsi[15] == 0 && (st->mnc_digits == 2 || st->mnc_digits == 3);
}

void sim_warm_reset(SimState *st)
{
    if (!st) return;
    // Reset just the UART and volatile session. Retain the card, its
    // registration data, counters, clock policy and radio identity.
    st->present_seen = st->uart_int = st->ctrl = st->clk_ctrl = 0;
    st->txd_lwm = st->rxd_fl = st->txd_fl = 0;
    memset(st->rx, 0, sizeof st->rx);
    memset(st->rx_stage, 0, sizeof st->rx_stage);
    st->rx_head = st->rx_tail = st->rx_stage_head = st->rx_stage_tail = 0;
    st->rx_release_next_cyc = 0;
    memset(st->tx, 0, sizeof st->tx);
    memset(st->apdu, 0, sizeof st->apdu);
    st->tx_len = st->apdu_len = st->t0_state = st->atr_pending = 0;
    st->reader_file = 0;
    st->wwt_last_active_cyc = st->wwt_next_cyc = 0;
    sim_reset(&st->card);
}

void simi_detect_ack(const SimState *st, uint64_t cycle)
{
    if (st->log)
        printf("[sim] guest cleared FIQ7 present=%u cycle=%llu\n",
               st->present, (unsigned long long)cycle);
}

void mad2_sim_set_present(Mad2 *m, int present)
{
    SimState *st = &m->sim;
    st->insert_cyc = 0;
    if (st->present == !!present) return;
    sim_warm_reset(st);
    mad2_ack_fiq(m, 6);
    st->present = st->present_seen = !!present;
    mad2_raise_fiq(m, 7);
    if (st->log)
        printf("[sim] tray FIQ7 present=%u masked=%u cycle=%llu\n",
               st->present, m->fiq_mask >> 7, (unsigned long long)m->rtc_mono);
}

int simi_mount(Mad2 *m, const SimCard *card, int live)
{
    if (!card || !sim_image_size(card) || m->sim.reader) return 0;
    SimState *st = &m->sim;
    int swap = live && (st->present || st->insert_cyc);
    if (live) mad2_sim_set_present(m, 0);
    st->card = *card;
    sim_reset(&st->card);
    sim_begin_epoch(&st->card);
    cache_identity(st);
    if (swap) {
        st->insert_cyc = m->rtc_mono + 3900000u; /* 300 ms at 13 MHz */
        peripheral_schedule(&m->peripherals, st->insert_cyc);
    } else if (live)
        mad2_sim_set_present(m, 1);
    return 1;
}


// Push a computed T=0 response (data + SW) into the RX FIFO and signal the firmware.
// T=0 case-2 (data-out: STATUS/READ/GET RESPONSE) framing: the card echoes INS as a
// procedure byte BEFORE the outgoing data -> [INS][data][SW1 SW2]; the firmware's byte
// SM reads that ACK first. We previously pushed [data][SW] only, so the firmware read
// data[0] where it expected the INS ACK -> misframe -> STATUS re-poll loop (the
// SIM-recognition stall). (The case-3 data-IN procedure byte is emitted in sim_run_apdu;
// case-1/case-3 responses carry no outgoing data so n==0 -> unchanged.)
static void sim_push_resp(Mad2* m, uint8_t ins, const uint8_t* out, int n,
                          uint8_t sw1, uint8_t sw2) {
    if (n > 0) sim_rx_push(m, ins);   // procedure byte (INS echo) before data-out
    for (int i = 0; i < n; ++i) sim_rx_push(m, out[i]);
    sim_rx_push(m, sw1);
    sim_rx_push(m, sw2);
    // Associate EF reads with successful selections on either transport.
    if (ins == 0xA4 && m->sim.apdu_len == 7 &&
        (sw1 == 0x90 || sw1 == 0x9F || sw1 == 0x61 || sw1 == 0x91))
        m->sim.reader_file = (uint16_t)((m->sim.apdu[5] << 8) | m->sim.apdu[6]);
    /* A proactive command may be announced along with successful data.
     * The terminal can read IMSI and AD before fetching the menu. */
    if (ins == 0xB0 && m->sim.apdu_len == 5 &&
        !m->sim.apdu[2] && !m->sim.apdu[3] &&
        ((sw1 == 0x90 && !sw2) || sw1 == 0x91)) {
        if (m->sim.reader_file == 0x6F07 && n >= 9)
            sim_decode_imsi(out, (size_t)n, m->sim.imsi);
        if (m->sim.reader_file == 0x6FAD && n >= 4) {
            uint8_t digits = out[3] & 0x0F;
            if (digits == 2 || digits == 3) m->sim.mnc_digits = digits;
        }
    }
    m->sim.apdu_len = 0;
    m->sim.t0_state = 0;          // command retired -> re-arm the case-3 procedure byte
    sim_rx_signal(m);
}


static void log_bytes(const uint8_t *bytes, unsigned n, unsigned limit)
{
    for (unsigned i = 0; i < n && i < limit; ++i)
        printf(" %02X", bytes[i]);
    putchar('\n');
}

static void sim_dispatch_apdu(Mad2 *m)
{
    SimState *st = &m->sim;
    uint8_t *cmd = st->apdu;
    uint8_t out[SIM_RESPONSE_MAX];
    int n;
    ++st->apdus;
#ifdef DCT3_NME3
    m->mbus.handset.reader.selected = false;
#endif
    if (st->log) {
        printf("[sim] APDU CLA=%02X INS=%02X P1=%02X P2=%02X P3=%02X len=%u :",
               cmd[0], cmd[1], cmd[2], cmd[3], cmd[4], (unsigned)st->apdu_len);
        log_bytes(cmd, st->apdu_len, 32);
        fflush(stdout);
    }
#ifndef __EMSCRIPTEN__
    if (st->reader) {
        uint8_t hi, lo;
        int dir = sim_command_takes_data(cmd[1]) ? SIMB_DIR_IN :
            (cmd[4] || cmd[1] == 0xB0 || cmd[1] == 0xB2 || cmd[1] == 0xC0 ||
             cmd[1] == 0xF2 || cmd[1] == 0x12 ? SIMB_DIR_OUT : SIMB_DIR_NONE);
        n = 256;
        if (st->reader < 0 ||
            sim_bridge_apdu(st->reader - 1, cmd, dir, cmd + 5, st->apdu_len - 5,
                            out, &n, &hi, &lo) || n < 0 || n > 256) {
            fprintf(stderr, "[sim] physical reader did not respond\n");
            st->apdu_len = st->t0_state = 0;
            return;
        }
        out[n] = hi;
        out[n + 1] = lo;
        if (getenv("SIMBRIDGE_COMPARE")) {
            uint8_t ref[SIM_RESPONSE_MAX];
            int size = sim_transceive(&st->card, cmd, st->apdu_len, ref, sizeof ref);
            printf("[simcmp] INS=%02X %s\n", cmd[1],
                   size == n + 2 && !memcmp(ref, out, (size_t)size) ? "MATCH" : "DIFF");
        }
    } else
#endif
    {
        n = sim_transceive(&st->card, cmd, st->apdu_len, out, sizeof out) - 2;
        if (n < 0) return;
    }
    if (st->log) {
        printf("[sim]  -> SW%02X%02X len=%d :", out[n], out[n + 1], n);
        log_bytes(out, (unsigned)n, 48);
        fflush(stdout);
    }
    sim_push_resp(m, cmd[1], out, n, out[n], out[n+1]);
}

// Handle a TX flush (SIMI_TXD_FL -> 0): the firmware has queued a chunk of command
// bytes (sim_tx) and flushed the FIFO. T=0 over the DCT3 SIM UART is chunked: the
// firmware sends the 5-byte header, then (for case-3 commands like SELECT/VERIFY) the
// P3 data bytes one at a time, and after EACH chunk it expects a TX-empty interrupt
// (bit4 -> sim_advance -> SM "status 7" = ACK/continue). It does NOT want a procedure
// byte echoed during the send (that would be classified as a response data byte and
// abort the command). So we: (1) accumulate the chunk into the APDU assembly buffer,
// (2) raise TX-empty so the firmware advances, (3) once the whole command (+ case-3
// data) is in, process it and push the real response (data + SW) to the RX FIFO.
static void sim_run_apdu(Mad2* m) {
    // T=0 framing trace (SIMLOG). `stage` is the killer column: it is the undrained
    // byte-paced RX backlog, so a value that CLIMBS across the chunks of one data phase
    // means the card is talking during a phase where the firmware is only listening for
    // the SW — the response then lands behind stale bytes and the link desyncs.
    if (m->sim.log)
        printf("[sim.t0] flush chunk=%u asm=%u rx=%u stage=%u\n", (unsigned)m->sim.tx_len,
               (unsigned)m->sim.apdu_len, (unsigned)sim_rx_count(m), (unsigned)sim_stage_count(m));
    // Append this chunk to the assembly buffer.
    if (!m->sim.present) {
        m->sim.tx_len = 0;
        return;
    }
    for (uint16_t i = 0; i < m->sim.tx_len; ++i)
        if (m->sim.apdu_len < sizeof m->sim.apdu) m->sim.apdu[m->sim.apdu_len++] = m->sim.tx[i];
    m->sim.tx_len = 0;
    // TX FIFO drained -> raise the TX-empty interrupt so sim_advance posts status 7
    // (the firmware then sends the next chunk, or proceeds to read the response).
    sim_txempty_signal(m);

    // PPS (Protocol & Parameter Selection), ISO-7816-3 §9. Sent right after an ATR
    // that advertises non-default speed (TA1) — e.g. the real card's TA1=0x96. It is
    // NOT a T=0 APDU: the card confirms by ECHOING the PPS frame. Detect PPSS=0xFF,
    // wait for the full frame (PPSS, PPS0, optional PPS1-3 per PPS0 bits 4-6, PCK),
    // then echo it back. We confirm the proposed params as-is (the emulated UART link
    // and the fixed-rate bridge both run default timing regardless). Without this the
    // negotiation fails and the firmware rejects the card.
    if (m->sim.apdu_len >= 1 && m->sim.apdu[0] == 0xFF) {
        if (m->sim.apdu_len < 2) return;                       // need PPS0
        uint8_t pps0 = m->sim.apdu[1];
        int need = 2 + ((pps0 & 0x10) ? 1 : 0) + ((pps0 & 0x20) ? 1 : 0)
                     + ((pps0 & 0x40) ? 1 : 0) + 1;           // +PCK
        if (m->sim.apdu_len < need) return;                    // wait for full PPS frame
        if (m->sim.log) {
            printf("[sim] PPS request (confirm):");
            log_bytes(m->sim.apdu, (unsigned)need, (unsigned)need);
        }
        for (int i = 0; i < need; ++i) sim_rx_push(m, m->sim.apdu[i]);  // card echoes PPS
        m->sim.apdu_len = 0;
        sim_rx_signal(m);
        return;
    }

    // Decide whether the command is complete. Need at least the 5-byte header.
    if (m->sim.apdu_len < 5) return;
    uint8_t ins = m->sim.apdu[1];
    uint8_t p3  = m->sim.apdu[4];
    if (sim_command_takes_data(ins)) {
        // case-3 (SELECT/VERIFY/UPDATE RECORD/...): the card requests the P3 data with a
        // T=0 procedure byte (= INS); the firmware's byte SM classifies that as SM
        // status 11, which is what starts the data phase. Per ISO-7816-3 §10.3.3 that
        // ACK means "send ALL remaining P3 bytes" — so it is emitted EXACTLY ONCE per
        // command, on the first flush that leaves the command short. The firmware then
        // streams the data phase at its own pace (TX-FIFO low-water interrupt), and
        // expects nothing more from the card until the SW.
        //
        // Emitting one per TX chunk (the old behaviour) was invisible while every
        // exercised case-3 command had a data phase that fitted one flush (SELECT P3=2,
        // VERIFY P3=8). EF_SMS 6F3C UPDATE RECORD is 176 bytes = 12 chunks of 15, so it
        // queued 11 SURPLUS 0xDC bytes in the byte-paced RX stage (~1.042 ms/byte, far
        // slower than the firmware shovels chunks). The real 90 00 landed behind that
        // backlog, the firmware read a stale 0xDC as SW1, never saw the SW, retransmitted
        // the whole data phase, desynced into PPS re-negotiation and finally dropped the
        // card — presenting as "Insert SIM card" right after an incoming SMS. A 30-byte
        // ADN write (phonebook save) hit the same bug with 2 surplus bytes.
        uint16_t need = (uint16_t)(5 + p3);
        if (m->sim.apdu_len < need) {
            if (!m->sim.t0_state) {            // procedure byte = ACK -> SM status 11
                m->sim.t0_state = 1;
                sim_rx_push(m, ins);
                sim_rx_signal(m);
            }
            return;
        }
        sim_dispatch_apdu(m);                  // all data received -> SW response
    } else {
        // case-2 / case-1 (READ, GET RESPONSE, STATUS...): no data phase, the 5-byte
        // header is the whole command. The card now returns data + SW.
        sim_dispatch_apdu(m);
    }
}

static void sim_deliver_atr(Mad2 *m)
{
    SimState *st = &m->sim;
    if (!st->present) return;
    /* Direct convention, TB1 and TC1, default T=0 timing. */
    uint8_t atr[33] = {0x3B, 0x60, 0, 0};
    int atrlen = 4;
#ifndef __EMSCRIPTEN__
    if (st->reader) {
        if (st->reader < 0) {
            const char *dev = getenv("SIMBRIDGE");
            if (!dev || !*dev) return;
            int fd = sim_bridge_open(dev);
            if (fd < 0) return;
            st->reader = fd + 1;
        }
        atrlen = (int)sizeof atr;
        if (sim_bridge_activate(st->reader - 1, atr, &atrlen) ||
            atrlen < 2 || atrlen > (int)sizeof atr)
            return;
    }
#endif
    if (st->log) printf("[sim] deliver ATR (%d bytes)\n", atrlen);
    for (int i = 0; i < atrlen; ++i) sim_rx_push(m, atr[i]);
    ++st->reset_count;
    st->apdu_len = st->t0_state = 0;
    st->reader_file = 0x3F00;
    sim_reset(&st->card);
    sim_rx_signal(m);
}


// SIMI register read.
uint32_t sim_read(Mad2* m, uint8_t off) {
    switch (off) {
    case IO_SIM_RXD: {            // pop one received byte
        uint8_t b = sim_rx_pop(m);
        if (sim_rx_count(m) == 0) {
            m->sim.uart_int &= (uint8_t)~SIM_INT_RXRDY;
            // Draining RX frees the shifter, even if the next character is already due.
            peripheral_limit(&m->peripherals, sim_transport_deadline(&m->sim, 0));
        }
        return b;
    }
    case IO_SIM_UART_INT: return m->sim.uart_int;
    case IO_SIM_CTRL:
        // SIMI_CTRL read mixes the firmware's last write with hardware STATUS bits.
        // bit6 (0x40) = card active/clock-running (the firmware's transmit gate
        // 0x2D46B8 does `lsr #7` -> carry=bit6, requiring it set before sending an
        // APDU). The UART asserts it once a present card is powered (after the bit7
        // activate write); we set it whenever a card is present and was activated.
        return (uint8_t)((m->sim.ctrl & ~0x40u)
                         | ((m->sim.present && (m->sim.ctrl & 0x80)) ? 0x40u : 0u));
    case IO_SIM_CLK_CTRL: return m->sim.clk_ctrl;
    case IO_SIM_TXD_LWM:  return m->sim.txd_lwm;
    case IO_SIM_RXD_QUE:  return sim_rx_count(m) > 255 ? 255 : (uint8_t)sim_rx_count(m);   // bytes available to read
    case IO_SIM_RXD_FL:   return m->sim.rxd_fl;
    case IO_SIM_TXD_FL:   return m->sim.txd_fl;
    case IO_SIM_TXD_QUE:  return 0x00;       // TX FIFO bytes used = 0 (always empty:
                                             // sim_transmit computes free = 15 - QUE,
                                             // so 0 => full 15-byte room, drains instantly)
    case IO_SIM_TXD:      return 0x00;
    default:              return 0x00;
    }
}

// SIMI register write.
void sim_write(Mad2* m, uint8_t off, uint8_t v) {
    switch (off) {
    case IO_SIM_TXD:                          // firmware queued a TX byte (APDU)
        if (m->sim.tx_len < sizeof m->sim.tx) m->sim.tx[m->sim.tx_len++] = v;
        break;
    case IO_SIM_UART_INT:                     // write-1-to-clear the pending int lines
        m->sim.uart_int &= (uint8_t)~v;
        // FIQ6 stays asserted only while a SIM-UART int line is still pending (RX-ready
        // or TX-empty). The ISR write-backs clear the serviced lines.
        if ((m->sim.uart_int & (SIM_INT_RXRDY | SIM_INT_TXEMPTY)) == 0)
            mad2_ack_fiq(m, 6);
        break;
    case IO_SIM_CTRL: {
        uint8_t prev = m->sim.ctrl;
        m->sim.ctrl = v;
        // Activate / warm-reset edge: bit7 (0x80) rising = clock on, card emits ATR.
        // (sim_reset writes bit0 then bit7; we deliver the ATR on the bit7 edge.)
        if ((v & 0x80) && !(prev & 0x80)) {
            m->sim.rx_head = m->sim.rx_tail = 0;   // flush stale RX
            m->sim.rx_stage_head = m->sim.rx_stage_tail = 0;  // flush staged (paced) RX too
            m->sim.tx_len = 0; m->sim.apdu_len = 0; // abandon any partial APDU
            m->sim.atr_pending = 1;
            m->peripherals.next = 0;  // Present the answer on the next instruction boundary.
        }
        break;
    }
    case IO_SIM_CLK_CTRL: m->sim.clk_ctrl = v; break;
    case IO_SIM_TXD_LWM:  m->sim.txd_lwm = v;  break;
    case IO_SIM_RXD_FL:   m->sim.rxd_fl = v;   break;
    case IO_SIM_TXD_FL:
        // SIMI_TXD_FL: the firmware sets 0x04 to begin a send and 0x00 to flush. On
        // the flush (->0) hand the accumulated TX chunk to the T=0 APDU engine.
        if (v == 0x00 && m->sim.txd_fl != 0x00 && m->sim.tx_len > 0) sim_run_apdu(m);
        m->sim.txd_fl = v;
        break;
    case IO_SIM_RXD: case IO_SIM_RXD_QUE: case IO_SIM_TXD_QUE:
    default: break;            // read-only / no-effect-on-write SIMI regs
    }
}

static int sim_wwt_idle(const Mad2* m) {
    return m->sim.wwt_threshold_cyc > 0 && m->sim.present && (m->sim.ctrl & 0x80)
        && m->sim.reset_count > 0 && m->sim.apdus > 0
        && sim_rx_count(m) == 0 && m->sim.tx_len == 0
        && sim_stage_count(m) == 0 && m->sim.apdu_len == 0
        && !m->sim.atr_pending;
}

uint64_t sim_next_wake(Mad2* m) {
    SimState *s = &m->sim;
    uint64_t due = sim_transport_deadline(s, m->rtc_mono);
    if (!s->wwt_threshold_cyc)
        return due;
    if (!sim_wwt_idle(m)) {
        s->wwt_next_cyc = 0;
        s->wwt_last_active_cyc = m->rtc_mono;
        return due;
    }
    uint64_t timeout = s->wwt_next_cyc ? s->wwt_next_cyc : m->rtc_mono;
    return timeout < due ? timeout : due;
}

void sim_advance_to(Mad2* m, uint64_t cycles) {
    (void)cycles;                                      // rtc_mono is the shared clock
    if (m->sim.insert_cyc && m->rtc_mono >= m->sim.insert_cyc)
        mad2_sim_set_present(m, 1);
    if (m->sim.atr_pending) { m->sim.atr_pending = 0; sim_deliver_atr(m); }
    // Card insert/remove edge -> FIQ7 (card-detect). The firmware decides when to re-probe.
    if (m->sim.present != m->sim.present_seen) {
        m->sim.present_seen = m->sim.present;
        mad2_raise_fiq(m, 7);          // FIQ7 = SIM card detect
    }
    // NOTE: an HLE band-aid that clamped [0x11FD08] to suppress the SIM-recognition
    // timeout was tried + reverted. The byte is OVERLOADED by firmware: the SIM SM
    // @0x2AF238 uses it as a 0..185 retry counter, but TASK_5_UI's dispatcher
    // @0x2E4708 reads the same byte as an index into DISPATCHERS_TABLE 0x321EA0 (8B
    // stride). Any host-side clamp misdirects the dispatcher when task 5 runs
    // between SIM-SM ticks — slot 0 = NULL → `bx 0` → PC=0x4 crash; non-zero slots
    // route msgs to wrong handlers and SIM APDU exchange stops. The proper fix
    // requires modeling the upstream signal that resets the counter in firmware-
    // native code (a message from the recognition-complete msg handler). See
    // cont(2)/(3) for the kill-chain decode.
    // Byte-paced RX release (bitplane T=0 model): drip ONE staged byte into the visible FIFO
    // per cadence, raising FIQ6 each time, so the firmware consumes the SIM response over
    // successive interrupts rather than all at once. Only advance the clock once the previous
    // byte has been read (sim_rx drained) so we never outrun the firmware's reader.
    if (sim_rx_release_pending(&m->sim)
        && m->rtc_mono >= m->sim.rx_release_next_cyc) {
        uint8_t b = m->sim.rx_stage[m->sim.rx_stage_head % sizeof(m->sim.rx_stage)];
        m->sim.rx_stage_head++;
        sim_rx_push_raw(m, b);
        m->sim.uart_int |= SIM_INT_RXRDY;
        mad2_raise_fiq(m, 6);          // FIQ6 = SIM-UART (one char delivered)
        m->sim.rx_release_next_cyc = m->rtc_mono + (uint64_t)m->sim.rx_pace_cyc;
        m->sim.wwt_last_active_cyc = m->rtc_mono;   // byte activity resets the WWT idle anchor
        m->sim.wwt_next_cyc = m->sim.wwt_threshold_cyc
            ? m->rtc_mono + m->sim.wwt_threshold_cyc : 0;
    }
    // Keep FIQ6 asserted while unread RX bytes remain and the line is unmasked-ready.
    if (sim_rx_count(m) > 0 && (m->sim.uart_int & SIM_INT_RXRDY))
        mad2_raise_fiq(m, 6);
    // WWT timeout (SIMI_UART_INT bit 5). Real ISO-7816 WWT only ticks against an ACTIVE
    // card running the T=0 protocol — before activation (SIMI_CTRL bit7) and ATR delivery
    // the line is electrically dead and no WWT exists. We gate on:
    //  - SIM is present (the firmware wouldn't enable WWT for an empty slot)
    //  - SIM is activated (sim_ctrl bit7 set; firmware has powered the card)
    //  - ATR has been delivered + at least one APDU has flowed (proves the driver finished
    //    the activation handshake and is in steady-state byte exchange — only THEN does
    //    WWT firing match firmware expectations; spamming it during early init is what
    //    causes a FIQ6 storm that locks the CPU in FIQ mode before the SIM driver runs)
    //  - line is idle (no RX queued, no TX assembled, no in-flight APDU, no pending ATR)
    if (sim_wwt_idle(m)) {
        if (m->sim.wwt_next_cyc == 0) {
            m->sim.wwt_last_active_cyc = m->rtc_mono;     // first idle since SIM became active
            m->sim.wwt_next_cyc = m->rtc_mono + m->sim.wwt_threshold_cyc;
        } else if (m->rtc_mono >= m->sim.wwt_next_cyc) {
            m->sim.uart_int |= 0x20u;             // bit 5 = WWT timeout
            mad2_raise_fiq(m, 6);         // FIQ6 = SIM-UART
            m->sim.wwt_last_active_cyc = m->rtc_mono;
            uint64_t elapsed = m->rtc_mono - m->sim.wwt_next_cyc;
            uint64_t events = 1u + elapsed / m->sim.wwt_threshold_cyc;
            m->sim.wwt_next_cyc += events * m->sim.wwt_threshold_cyc;
        }
    } else {
        // Pre-active or in-flight: reset the idle anchor; next steady-idle restarts the WWT clock.
        m->sim.wwt_last_active_cyc = m->rtc_mono;
        m->sim.wwt_next_cyc = 0;
    }
}
