#ifndef DCT3_HLE_HANDSET_H
#define DCT3_HLE_HANDSET_H

#include <stdint.h>

// Handset entry points remain available through the ROM headers while the
// boot code and frontends select their engine through the existing API.
struct Mad2;
struct DspOps;

// Queue one network page for an already registered, serving receiver.
// Delivery waits for a monitored PCH opportunity. The sequence ends with
// Paging Response, RR release and a return to the paging channel.
int rom4_queue_incoming_page(struct Mad2* m, const struct DspOps *dsp);

// Single build/destroy point — called from the mad2 boot/reset path.
void rom6_reset(struct Mad2* m);
int rom6_queue_incoming_call(struct Mad2* m, const struct DspOps *dsp, const char* calling_number);
int rom6_queue_incoming_sms(struct Mad2* m, const struct DspOps *dsp, const char* originator, const char* text);
// Binary SMS to an application port (8-bit data + port-addressing UDH): the
// envelope operator settings, ringtones and logos arrived in.
int rom6_queue_incoming_sms_bin(struct Mad2* m, const struct DspOps *dsp, const char* originator,
                                  const uint8_t* data, unsigned len,
                                  uint16_t destPort, uint16_t srcPort);

// The MCU stores the 13-byte {74 34} reply and reports it over MBUS.
// This hook supplies an override from the environment, persistent device
// identity or model profile. Return zero to leave the choice to the caller.
int dsp_msid_override(const struct Mad2* m, uint8_t out[13]);

// DSP ROM version digit for the local-security {74 C8} reply. OPT-IN via DSPROMVER —
// see dsp_rom_version() for why answering this query is not safe to default on.
// `dsp` is the resolved backend (10C-1): no device needed (env + identity only).
int dsp_rom_version(const struct DspOps *dsp, uint8_t* out);

// Live {74 34} MSID mint shared by the rom4/rom6 engines (hle_compat.c):
// out = encode(seed, cobba, A8A9AA60), byte-identical to the 6110 + 5110
// cosim responders. `cobba` is profile data (svc->sim.cobba_serial, resolved
// per boot). Returns 1 on success, 0 when the codec TU is not linked
// (callers keep their legacy path) or on bad args.
int dsp_mint_34_msid(const uint8_t seed[4], const uint8_t cobba[4], uint8_t out[13]);

// Shared {74 34} precedence for the rom4/rom6 engines (hle_compat.c):
// DSPMSID=<hex> -> live mint (unless DSPMSID=echo/off/0) -> pinned override
// -> legacy captured bytes. `sim` is the engine's DspSimPort, `captured` the
// legacy fallback (may be NULL). Returns 1 with out[13] filled.
struct DspSimPort;
int dsp_resolve_34_msid(const struct DspSimPort* sim, const uint8_t seed[4],
                        int seed_valid, const uint8_t captured[13],
                        uint8_t out[13]);

#endif
