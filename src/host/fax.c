/* Single-slot fax adaptation, TS 43.045 section 5.2. The receiving
 * endpoint terminates T.30 digitally. It handles one A4 page at the
 * basic resolution with one-dimensional coding and no ECM. */
#include "host/fax.h"
#include "host/fax_bcs.h"
#include "host/fax_page.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum FaxPhase { ALIGN, WAIT_DCS, TRAIN, WAIT_PAGE, PAGE, WAIT_END, WAIT_DCN, CLOSED };
enum { DIS = 0x80, DCS = 0x83, CFR = 0x84, FTT = 0x44, MCF = 0x8c, RTN = 0x4c,
       EOP = 0x2f, DCN = 0xfb };
enum { BCS_REC = 1, MSG_REC = 3, MSG_TRA = 4 };

#define FAX_SYNC UINT64_C(0x3e375096c1c8af69)

struct FaxPeer {
    FaxPage page;
    FaxBcs rx, tx;
    enum FaxPhase phase;
    const char *path;
    bool log, damaged, sending_ack, transferring;
    unsigned repeats, syncs, tx_index, delay, retry, offers;
    unsigned training, errors;
    uint8_t votes[8];
};

FaxPeer *fax_peer_create(const char *path, bool log)
{
    FaxPeer *fax = calloc(1, sizeof *fax);
    if (fax) {
        fax->path = path;
        fax->log = log;
    }
    return fax;
}

void fax_peer_close(FaxPeer **slot)
{
    free(*slot);
    *slot = NULL;
}

static void reply(FaxPeer *fax, uint8_t signal)
{
    /* V.27ter and V.29 receiver, 215 mm, A4, zero minimum scan time. */
    static const uint8_t capabilities[] = {0x00, 0x0e, 0x70};
    fax_bcs_encode(&fax->tx, signal, capabilities, signal == DIS ? sizeof capabilities : 0);
    fax->tx_index = 0;
    fax->delay = 14u; /* At least 75 ms of guard time at 150 words/s. */
    fax->retry = 0;
    if (signal == DIS)
        ++fax->offers;
    if (fax->log)
        fprintf(stderr, "[fax] send fcf=%02X\n", signal);
}

static void end_page(FaxPeer *fax)
{
    bool ok = fax_page_complete(&fax->page);
    if (ok && fax->path && *fax->path && !fax_page_save(&fax->page, fax->path)) {
        fprintf(stderr, "[fax] cannot create the requested output file\n");
        ok = false;
    }
    if (fax->log)
        fprintf(stderr, "[fax] width=%u lines=%u accepted=%d\n",
                (unsigned)FAX_WIDTH, fax->page.lines, ok);
    reply(fax, ok ? MCF : RTN);
    fax->phase = ok ? WAIT_DCN : WAIT_DCS;
}

static void command(FaxPeer *fax, const FaxCommand *cmd)
{
    if (fax->log)
        fprintf(stderr, "[fax] receive fcf=%02X\n", cmd->type);
    if (cmd->type == DCN && !cmd->length) {
        fax->phase = CLOSED;
        fax->tx.length = 0;
    } else if (cmd->type == DCS && (fax->phase == WAIT_DCS || fax->phase == TRAIN)) {
        /* 9600 bit/s V.29, basic resolution, 1728 pels and no extensions. */
        if (cmd->length != 3 || cmd->info[0] || cmd->info[1] != 0x06 ||
            (cmd->info[2] & 0x8fu)) {
            reply(fax, FTT);
            fax->phase = WAIT_DCS;
            return;
        }
        fax->training = fax->errors = 0;
        fax->phase = TRAIN;
    } else if (cmd->type == EOP && !cmd->length) {
        if (fax->phase == WAIT_END)
            end_page(fax);
        else if (fax->phase == WAIT_DCN)
            reply(fax, MCF); /* Confirmation lost. Do not write the page again. */
    }
}

static void finish_bcs(FaxPeer *fax)
{
    FaxCommand cmd;
    if (!fax->repeats && !fax->damaged && fax_bcs_decode(&fax->rx, &cmd))
        command(fax, &cmd);
    fax->rx.length = fax->repeats = 0;
    fax->damaged = false;
    memset(fax->votes, 0, sizeof fax->votes);
}

/* At 9600 bit/s each V.21 octet occupies four consecutive STATUS
 * words. Each word contains four copies of the information octet. */
static void receive_bcs(FaxPeer *fax, uint64_t word)
{
    for (unsigned copy = 0; copy < 4; ++copy) {
        for (unsigned i = 0; i < 8; ++i)
            fax->votes[i] += (word >> i) & 1u;
        word >>= 16;
    }
    if (++fax->repeats != 4)
        return;
    uint8_t octet = 0;
    for (unsigned i = 0; i < 8; ++i) {
        if (fax->votes[i] == 8)
            fax->damaged = true;
        if (fax->votes[i] > 8)
            octet |= (uint8_t)(1u << i);
    }
    if (fax->rx.length < sizeof fax->rx.data)
        fax->rx.data[fax->rx.length++] = octet;
    else
        fax->damaged = true;
    fax->repeats = 0;
    memset(fax->votes, 0, sizeof fax->votes);
}

static bool status_is(uint64_t word, unsigned code)
{
    unsigned votes = 0;
    for (unsigned i = 0; i < 4; ++i) {
        votes += ((word >> 8) & 15u) == code;
        votes += ((word >> 12) & 15u) == code;
        word >>= 16;
    }
    return votes >= 5;
}

static bool is_sync(uint64_t word)
{
    const uint64_t diff = word ^ FAX_SYNC;
    return __builtin_popcount((uint32_t)diff) <= 3 &&
           __builtin_popcount((uint32_t)(diff >> 32)) <= 3;
}

static void receive_word(FaxPeer *fax, uint64_t word)
{
    const bool sync = is_sync(word);
    fax->syncs = sync ? fax->syncs + 1u : 0;
    if (fax->phase == PAGE) {
        if (sync) {
            if (fax->transferring && fax->syncs >= 5u)
                fax->phase = WAIT_END;
        } else if (fax->transferring || !status_is(word, MSG_REC)) {
            fax->transferring = true;
            for (int i = 63; i >= 0; --i)
                fax_page_bit(&fax->page, (word >> i) & 1u);
        }
        return;
    }
    if (fax->phase == ALIGN) {
        if (fax->syncs >= 5u) {
            fax->phase = WAIT_DCS;
            reply(fax, DIS);
        }
        return;
    }
    if (fax->phase == CLOSED)
        return;
    if (!sync && status_is(word, BCS_REC)) {
        receive_bcs(fax, word);
        return;
    }
    if (fax->rx.length || fax->repeats)
        finish_bcs(fax);
    if (fax->phase == TRAIN) {
        /* T.30 5.3.6.1.3. The 1.5 s zero sequence travels end-to-end,
         * without the MSG handshake. Each 64 bits takes 1/150 s. */
        if (!sync) {
            if (fax->training < 249u)
                ++fax->training;
            if (word)
                ++fax->errors;
        } else if (fax->training) {
            bool ok = fax->training >= 203u && fax->training <= 247u && !fax->errors;
            if (fax->log)
                fprintf(stderr, "[fax] training=%u errors=%u\n", fax->training, fax->errors);
            fax->phase = ok ? WAIT_PAGE : WAIT_DCS;
            reply(fax, ok ? CFR : FTT);
        }
    } else if (fax->phase == WAIT_PAGE && !sync && status_is(word, MSG_REC)) {
        fax_page_reset(&fax->page);
        fax->transferring = false;
        fax->sending_ack = true;
        fax->phase = PAGE;
    }
}

void fax_peer_receive(FaxPeer *fax, const uint8_t data[V110_USER_BITS])
{
    for (unsigned offset = 0; offset < V110_USER_BITS; offset += 64u) {
        uint64_t word = 0;
        for (unsigned i = 0; i < 64u; ++i)
            word = (word << 1) | (data[offset + i] & 1u);
        receive_word(fax, word);
    }
}

static uint64_t status_word(unsigned code, uint8_t info)
{
    return UINT64_C(0x0001000100010001) * ((code * 0x1100u) | info);
}

static uint64_t send_word(FaxPeer *fax)
{
    if (fax->delay) {
        --fax->delay;
    } else if (fax->tx_index < 4u * fax->tx.length) {
        return status_word(BCS_REC, fax->tx.data[fax->tx_index++ / 4u]);
    } else if (fax->phase == PAGE && !fax->transferring) {
        bool ack = fax->sending_ack;
        fax->sending_ack = !ack;
        if (ack)
            return status_word(MSG_TRA, 0x0f);
    } else if (fax->phase == WAIT_DCS && fax->offers < 3u &&
               !fax->rx.length && !fax->repeats && ++fax->retry >= 450u) {
        reply(fax, DIS);
    }
    return FAX_SYNC;
}

void fax_peer_send(FaxPeer *fax, uint8_t data[V110_USER_BITS])
{
    for (unsigned offset = 0; offset < V110_USER_BITS; offset += 64u) {
        uint64_t word = send_word(fax);
        for (unsigned i = 0; i < 64u; ++i)
            data[offset + i] = (word >> (63u - i)) & 1u;
    }
}
