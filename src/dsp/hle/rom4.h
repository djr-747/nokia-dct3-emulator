// mad2_dsp_rom4 — the network-capable ROM-4 DSP engine (5110/6110/3210/8810 + variants).
//
// Structure: the boot/codeblock/self-test/keep-alive transport skeleton is shared with the
// ROM-6 engine (dsp_rom6.c, jmacato's contributed reference engine — this file began as a
// copy of it). The radio/registration peer is a faithful C port of the ROM-4 protocol
// recovered and verified by **Gareth Davidson (bitplane)** in
// github.com/bitplane/nokia-dct3-re — see the credit block in dsp_rom4.c.
#ifndef MAD2_DSP_ROM4_H
#define MAD2_DSP_ROM4_H

#include <stdint.h>
#include "dsp/host/dsp_driver.h"
#include "dsp/mdi/mdi_queue.h"

struct Mad2;
struct DspOps;

// Top bring-up phases — mirror the real DSP boot order.
enum {
    ROM4_BOOT = 0,     // power-on: status/version handshake + code-block upload
    ROM4_UPLOAD,       // streaming code blocks (cb req/reply pump)
    ROM4_READY,        // boot-ready latched; steady state
};

// Radio-peer transaction phases — 1:1 with the recovered ROM-4 registration state machine
// (bitplane/nokia-dct3-re driver/nokia_radio_peer.cpp; 3210-verified through Location
// Updating Accept and steady camp). State numbers are implementation details; packet type,
// request correlation and observable firmware transitions are the contract.
enum {
    ROM4_RP_INACTIVE = 0,
    ROM4_RP_INITIAL_SEARCH,
    ROM4_RP_POST_DEACTIVATE_SEARCH,
    ROM4_RP_CANDIDATE_MEASUREMENT,
    ROM4_RP_CANDIDATE_SYNC,
    ROM4_RP_CANDIDATE_CHANNEL_CHANGE,
    ROM4_RP_CANDIDATE_RA_INFO,
    ROM4_RP_SERVING_BCCH,
    ROM4_RP_SERVING_IDLE_RA,
    ROM4_RP_CANDIDATE_RETRY,
    ROM4_RP_SELECTED_SEARCH,
    ROM4_RP_SERVING_CHANNEL_CHANGE,
    ROM4_RP_SELECTED_CHANNEL_CHANGE,
    ROM4_RP_SELECTED_BCCH,
    ROM4_RP_SELECTED_RA_INFO,
    ROM4_RP_SELECTED_BCCH_CHANNEL_CHANGE,
    ROM4_RP_RANDOM_ACCESS,
    ROM4_RP_ASSIGNED_CHANNEL_CHANGE,
    ROM4_RP_LAPDM_ESTABLISH,
    ROM4_RP_CONTENTION_RESOLUTION,
    ROM4_RP_LOCATION_UPDATE_ACCEPT,
    ROM4_RP_RR_CHANNEL_RELEASE,
    ROM4_RP_RELEASE_DECONFIGURE,
    ROM4_RP_RELEASE_CHANNEL_CHANGE,
    ROM4_RP_COUNT,
};

// One queued MDIRCV (d2m) record awaiting egress into the single hardware ring.
#define ROM4_RCVMAX     168u   // max d2m payload bytes (0x8B ALL_RSSI_RESULTS = 166)
#define ROM4_PENDING_N  48u    // FIFO of ready records
#define ROM4_DELAYED_N  48u    // time-ordered delayed queue

// Engine state machine — held by value in struct Mad2, zeroed by the core memset.
typedef struct Rom4Dsp {
    uint8_t  phase;              // ROM4_BOOT .. ROM4_READY (diagnostic)
    uint8_t  cobba_pdata;        // Output pins committed by the direct COBBA command.
    uint16_t cobba_audio_control; // Register 8 committed by the same mailbox.
    uint64_t currentCycles;      // last cycle delivered by DspOps.advance_to/sync_cycle
    // MCU/DSP driver handshake state, backend-owned (9A-2/9A-3/F-A):
    // mailbox acks, MDISND cursor, code-block upload, self-test, heartbeat,
    // running latch. Exactly one backend is active per boot, so no shared
    // Mad2 copy remains.
    DspDriverState drv;

    // --- Radio-peer transaction state (bitplane's recovered contract, ported 1:1) ---
    uint8_t  radioPhase;         // ROM4_RP_*
    uint8_t  reportsRemaining;   // reports left in the current correlated transaction
    uint8_t  searchMode;         // SEARCH_LIST control byte (payload[0])
    uint8_t  searchRound;        // ALL_RSSI emission counter (drives the RSSI history)
    uint8_t  searchHasArfcn1;    // SEARCH_LIST 512-bit ARFCN set includes ARFCN 1
    uint8_t  dual_band;         // slow-train class (profile bit): the initial
                                // scan train is paced slow so that firmware
                                // holds full service; the fast class camps fast
    uint16_t servingArfcn;       // lab-cell carrier the peer reports name (profile
                                // default, BTS_ARFCN wins; 0 = legacy ARFCN 1)
    uint8_t  schStreak;           // consecutive 0x83 SCH measurements since the last
                                // new search: the serving RXLEV converges B2 up
    uint8_t  servingSeen;         // an 0x86 accept went out: the peer reports the
                                // converged C1-C7/0001 serving measurement
    uint8_t  serveDefer;          // serving-cycle pacing override in frames (profile
                                // bit; 0 = legacy 51-frame stream)
    uint8_t  searchRequested;    // a newer SEARCH_LIST is queued behind a DEACTIVATE
    uint8_t  selFromServing;     // the selected search was issued from a CAMPED serving cell
    uint8_t  selectedReportsRemaining; // suspended selected-search report count
    uint8_t  accessRa;           // CHANNEL REQUEST random-access octet from IDLE_RA form 0
    uint32_t accessFrame;        // frame number reported by 0x84 RA_INFO / echoed by the IA
    uint8_t  contentionL3[64];   // SABM information field (the LU Request) for the UA echo
    uint8_t  contentionLen;
    uint8_t  registered;         // one organic LU/release cycle completed; PCH is now monitored
    uint8_t  idleCommonControlActive; // serving-cell IDLE_RA receiver has been configured
    uint8_t  pagePchActive;      // page fixture has explicitly opened the monitored PCH schedule
    uint8_t  incomingPagePending; // one host/network page is armed; consumed by a monitored PCH
    uint8_t  incomingPageTransmitted;
    uint8_t  pchFillDelivered;   // a no-identity fill preceded the one-shot page
    uint8_t  lastPchFrameValid;   // last advertised PCH frame is retained for page sequencing
    uint32_t lastPchFrame;        // page must not reuse the preceding fill's future frame
    uint8_t  pageReleaseAwaitingAck; // page RR release owns one handset BLOCK_REQUEST/ACK
    uint8_t  contentionIsPaging; // the assigned-channel SABM carried RR Paging Response
    uint8_t  pagingMobid[8];     // encoded IMSI mobile identity for Paging Request Type 1
    uint8_t  pagingMobidValid;
    uint8_t  pagingPhase;        // IMSI-derived BS_PA_MFRMS phase (the laboratory cell advertises 2)
    uint8_t  pagingOffset;       // monitored CCCH block offset within the 51-frame multiframe
    uint8_t  bcchFrameValid;      // page-active serving SI frame anchor is initialized
    uint32_t bcchFrameNumber;     // successive serving BCCH blocks advance one multiframe
    uint64_t nextReportCycle;    // pacing deadline for the next peer report (0 = emit now)

    // --- SIML (SIM local-security) responder sub-state ---
    // Real ROM-4 retail images run the local-security startup check on a real
    // network PLMN such as Telstra 505-01, so this responder (shared byte-for-byte with
    // the rom6 engine) is required for the SIM to be accepted — poke-free: the firmware's
    // own 0x287BE8 table fill accepts from the 0x34/0x35/0x36 records we synthesize.
    uint8_t  siml_want;          // pending d2m replies: bit0=0x34, bit1=0x35, bit2=0x36
    uint8_t  siml_blkidx;        // decoded-record index emitted so far
    uint8_t  siml_msid[13];      // MSID captured from the firmware's 0x70/0x13 request
    uint8_t  siml_block[24];     // security block captured from 0x70/0x16 (echoed as region B)
    uint8_t  siml_seed[4];       // seed captured from a 6-byte 0x70/0x13 (sub+0x04+seed32)
    uint8_t  siml_seed_valid;    // set when siml_seed holds a live download

    // --- MDIRCV egress software queues ---
    MdiQueue q;                  // shared d2m egress queues (mdi_queue.h)
} Rom4Dsp;

// Single build/destroy point — called from the mad2 boot/reset path.
void rom4_reset(void* ctx, const DspHostServices* svc);

// Queue one standards-shaped network page at the ROM-4 common-control boundary. The page is
// emitted only after an organic registration/release has left the receiver in serving IDLE_RA,
// and only through a monitored PCH opportunity; no MCU RAM or mailbox record is synthesized by
// this API. It intentionally stops after Paging Response + RR release/deconfigure and return to
// PCH: call-control/audio needs a separately evidenced Layer-3 stimulus.
int rom4_queue_incoming_page(struct Mad2* m, const struct DspOps *dsp);

// The engine vtable (src/dsp/hle/rom4.c) — the ROM-4 profiles' .dsp.
extern const struct DspOps mad2_dsp_rom4;

#endif // MAD2_DSP_ROM4_H
