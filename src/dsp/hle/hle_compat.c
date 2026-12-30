// The handset selects the active engine and supplies a snapshot of the
// current SIM identity. The engines own paging policy and all queue state.
#include "dsp/hle/handset.h"
#include "dsp/hle/hle_internal.h"
#include "hw/mad2/mad2.h"
#include "dsp/host/dsp_services.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

int rom4_queue_incoming_page(struct Mad2 *m, const DspOps *dsp)
{
    if (!m || dsp != &mad2_dsp_rom4) return 0;
    char imsi[16];
    mad2_sim_current_imsi(m, imsi);
    return rom4_queue_page(&m->rom4, imsi, m->rtc_mono, m->dsp_steps);
}

void rom6_reset(struct Mad2 *m)
{
    rom6_state_init(&m->rom6);
}

static Rom6Dsp *rom6_incoming_target(struct Mad2 *m, const DspOps *dsp, char imsi[16])
{
    if (!m || dsp != &mad2_dsp_rom6) return NULL;
    mad2_sim_current_imsi(m, imsi);
    return &m->rom6;
}

int rom6_queue_incoming_call(struct Mad2 *m, const DspOps *dsp, const char *calling_number)
{
    char imsi[16];
    Rom6Dsp *r = rom6_incoming_target(m, dsp, imsi);
    if (!r) return 0;
    return rom6_queue_incoming(r, ROM6_INCOMING_CALL, calling_number, NULL, imsi);
}

int rom6_queue_incoming_sms(struct Mad2 *m, const DspOps *dsp, const char *originator,
                            const char *text)
{
    char imsi[16];
    Rom6Dsp *r = rom6_incoming_target(m, dsp, imsi);
    if (!r) return 0;
    return rom6_queue_incoming(r, ROM6_INCOMING_SMS, originator, text, imsi);
}

int rom6_queue_incoming_sms_bin(struct Mad2 *m, const DspOps *dsp, const char *originator,
                                const uint8_t *data, unsigned len, uint16_t destPort,
                                uint16_t srcPort)
{
    char imsi[16];
    Rom6Dsp *r = rom6_incoming_target(m, dsp, imsi);
    if (!r) return 0;
    return rom6_queue_binary_sms(r, imsi, originator, data, len, destPort, srcPort);
}

// The MSID the DSP reports in its {74 34} reply. See handset.h and the
// model IdentitySpec for the sources of the override. Precedence:
//
//   1. DSPMSID=<hex>            explicit, wins over everything (up to 13 bytes, zero-padded
//                               the same way the echo pads the MCU's 4-byte seed).
//   2. DSPMSID=echo|off|0       force the raw seed echo — the A/B escape hatch, so a model
//                               with a pinned MSID can still be run the old way.
//   3. resolved EEPROM MSID    the machine-installed persistent identity, when valid.
//   4. model->identity.msid     the provisioning/fallback pin, when present.
//   5. (nothing)                the byte-for-byte seed echo.
//
// The env parse is done once; the profile lookup is per call, since the model is what the
// caller is asking about. Every model in the tree now pins one, so case 4 is the fallback for
// a profile that omits the field rather than the common case.
//
// Both engines use this during the guard boots. ROM6_LOG=1 traces the exchange.
// Pinning the profiles left all four guard hashes unchanged. The 3310 gate
// was byte-identical with the pinned identity and DSPMSID=echo.
enum { MSID_ENV_NONE = 0, MSID_ENV_VALUE = 1, MSID_ENV_ECHO = 2 };
static uint8_t msid_env_val[13];
static int msid_env_parse(void) {
    static int env_state = -1;
    if (env_state != -1) return env_state;
    env_state = MSID_ENV_NONE;
    const char* s = getenv("DSPMSID");
    if (s && *s) {
        if (!strcmp(s, "echo") || !strcmp(s, "off") || !strcmp(s, "0")) {
            env_state = MSID_ENV_ECHO;
            fprintf(stderr, "[dsp] DSPMSID=%s — pinned MSID disabled, echoing the "
                            "MCU's seed\n", s);
        } else {
            int n = 0;
            for (; s[0] && s[1] && n < 13; s += 2) {
                int hi = 0, lo = 0;
                for (int k = 0; k < 2; ++k) {
                    char c = s[k]; int d;
                    if      (c >= '0' && c <= '9') d = c - '0';
                    else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
                    else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
                    else { d = -1; }
                    if (d < 0) { n = -1; break; }
                    if (k == 0) hi = d; else lo = d;
                }
                if (n < 0) break;
                msid_env_val[n++] = (uint8_t)((hi << 4) | lo);
            }
            if (n > 0) {
                env_state = MSID_ENV_VALUE;
                fprintf(stderr, "[dsp] DSPMSID override: %d byte(s) substituted into the "
                                "{74 34} MSID reply\n", n);
            }
        }
    }
    return env_state;
}

int dsp_msid_override(const Mad2* m, uint8_t out[13]) {
    int env_state = msid_env_parse();
    if (env_state == MSID_ENV_VALUE) {
        for (int i = 0; i < 13; ++i) out[i] = msid_env_val[i];
        return 1;
    }
    if (env_state == MSID_ENV_ECHO) return 0;

    // Pinned per-model identity. An all-zero msid[] means the profile declares none.
    if (m && m->model) {
        const uint8_t* p = m->model->identity.msid;
        int any = 0;
        for (int i = 0; i < 13; ++i) any |= p[i];
        if (any) {
            for (int i = 0; i < 13; ++i) out[i] = p[i];
            return 1;
        }
    }
    return 0;
}

// DSP ROM version, as a raw digit for the local-security {74 C8} reply.
//
// The MCU asks with m2d {70 0A} and the d2m handler at 0x2412F2 takes ONE byte from
// msg[11], adds 0x30 to make it ASCII, NUL-terminates it and publishes it as string
// id 9 — which is exactly what service command 0xC8 sub 0x09 ("Get DSP Internal SW")
// returns. Answering with nothing is why real service tools report "cannot read ROM
// version (DSP)" (EepromTools) or render it blank (NokTool).
//
// The digit IS the ROM generation, so it follows whichever engine is actually
// answering: the ROM-6 engine reports 6, the ROM-4 engine reports 4.
//
// ON BY DEFAULT. Service command C8/09 "Get DSP Internal SW" returns <status> <chars> <NUL>,
// status 0x00 = OK / 0x01 = unavailable. Without this reply the MCU never gets a string to
// publish and C8/09 answers `01 00` — which is why tools report "cannot read ROM version
// (DSP)". (The sibling C8/12 answering `00 41 00`, 'A' for the PPM letter of v5.22 A,
// confirms the status-byte reading.)
//
// This was opt-in for a long time because answering drifted the 3310 guard boot to "SIM card
// not accepted" (3d4bc06b… vs 395a267e…). TWO theories were wrong before the cause turned up.
// It was NOT reply priority — giving the self-test the egress window ahead of 0xC8 changed
// nothing. It was NOT the d2m ring shortcut — a fully faithful ring still drifted. The reply
// record was simply the wrong SIZE: len 16, copied from the MSID reply, when only msg[11]
// carries the digit, which padded a 4-byte answer out to 9 ring words instead of 3. At len 4
// every gated model is byte-identical AND reports its version.
//
// The handler was never implicated. 0x2412F2 reads msg[11], adds 0x30, and 0x2C9356 memcpys
// the result into a fixed 10-byte buffer at 0x110EC0; RAMWATCH over a full boot shows nothing
// else touching those bytes.
//
// DSPROMVER=<digit> forces a value; DSPROMVER=0 suppresses the reply for an A/B.
// Returns 0 only when suppressed, else 1 with the digit in *out.
int dsp_rom_version(const DspOps *dsp, uint8_t* out) {
    const char* e = getenv("DSPROMVER");
    if (e && *e == '0' && !e[1]) return 0;                // DSPROMVER=0 -> do not answer (A/B)
    if (e && *e >= '1' && *e <= '9') { *out = (uint8_t)(*e - '0'); return 1; }
    // auto: the digit IS the ROM generation, so it follows whichever engine is answering.
    *out = (dsp && dsp == &mad2_dsp_rom4) ? 4u : 6u;
    return 1;
}

// Live {74 34} MSID mint, shared by the rom4/rom6 engines (one implementation,
// no duplication). Silicon answers the {70 13} seed download with an MSID
// minted from the downloaded seed: flash_crc = seed, COBBA = the modeled
// serial, hash = A8A9AA60 — verified byte-for-byte against the 6110 cosim
// (seed D7BCFC5C) and 5110 cosim (seed 054B7D89) responders.
//
// Weak codec fallback (mirrors the telemetry_backtrace fallback): native/web
// builds link services/dct3_calcul.c and the strong definition wins.
// Unit-test link lines that omit that TU keep linking with the mint disabled
// (callers keep their legacy path). The COBBA serial arrives as DATA (profile
// pin resolved per boot into svc->sim.cobba_serial) — no service call here.
__attribute__((weak)) int calcul_mint_msid(uint8_t algo, const uint8_t flash_crc[4],
                     const uint8_t cobba[4], const uint8_t hash[4],
                     uint8_t out[13]) {
    (void)algo; (void)flash_crc; (void)cobba; (void)hash; (void)out;
    return 0;
}
int dsp_mint_34_msid(const uint8_t seed[4], const uint8_t cobba[4], uint8_t out[13]) {
    static const uint8_t HASH[4] = { 0xA8, 0xA9, 0xAA, 0x60 };
    if (!seed || !cobba || !out) return 0;
    return calcul_mint_msid(0x82, seed, cobba, HASH, out);
}

// Shared {74 34} MSID resolution for the rom4/rom6 engines (one precedence,
// no duplication). Order: explicit DSPMSID=<hex> (documented substitution) ->
// live mint from the downloaded seed (silicon behavior; skipped in
// DSPMSID=echo/off/0 mode so the A/B hatch keeps working) -> pinned override
// (stable identity tools read) -> legacy captured bytes (caller-supplied).
// `sim` is the engine's resolved DspSimPort, `seed_valid` says a 6-byte
// {70 13} download was captured, `captured` is the legacy fallback.
int dsp_resolve_34_msid(const DspSimPort* sim, const uint8_t seed[4], int seed_valid,
                        const uint8_t captured[13], uint8_t out[13]) {
    int i;
    if (!sim || !out) return 0;
    if (msid_env_parse() == MSID_ENV_VALUE) {
        for (i = 0; i < 13; ++i) out[i] = msid_env_val[i];
        return 1;
    }
    if (msid_env_parse() != MSID_ENV_ECHO && sim->msid_runtime_identity &&
        sim->has_msid_override) {
        for (i = 0; i < 13; ++i) out[i] = sim->msid_override[i];
        return 1;
    }
    if (seed_valid && msid_env_parse() != MSID_ENV_ECHO &&
        dsp_mint_34_msid(seed, sim->cobba_serial, out))
        return 1;
    if (sim->has_msid_override && !sim->msid_runtime_identity) {
        for (i = 0; i < 13; ++i) out[i] = sim->msid_override[i];
        return 1;
    }
    if (captured) {
        for (i = 0; i < 13; ++i) out[i] = captured[i];
        return 1;
    }
    return 0;
}
