// DCT3 boot-trace harness (Phase 2/3, native).
//
// Loads a raw flash image at physical 0x200000. dct3_boot_at selects the
// reset path. The normal handoff is to ARM code at 0x200040. CCONT and LCD
// transactions are decoded. On exit the LCD framebuffer is rendered.
//
//   make trace                 # default flash image
//   ./build/dct3_boot_trace <flash.bin> [budget]
//
// Expects a RAW flash dump (e.g. the .fls). FIASCO (.390) unwrapping is separate.

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <ctype.h>
#include <signal.h>
#include "core/dct3_core.h"
#include "harness/arm_boot_image.h"
#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "machine/machine.h"   // Harness owns a Dct3Machine (Phase 10.5b)
#include "machine/dsp_cold_boot.h"
#include "machine/dsp_domain.h"  // T3: DSP54_EXEC validation + worker detach
#include "dsp/c54x/mad2_dsp_c54x.h"
#include "dsp/c54x/dsp54_bridge_internal.h" // Dsp54BridgeCtx for the c54x driver-block fallback
#include "mad2/cobba.h"        // whole-machine snapshot: RF/BTS statics save/load
#include "host/audio.h"     // emu_keyline: shared KeyId -> active model's (row,col)
#include "models/model.h"
#include "models/mcu_id.h"
#include "dsp/mdi/mdi_trace.h" // run-origin tags for [mdi]/[send] lines
#include "harness/harness.h"   // shared fault-detect + reset-recovery (Phase 8 H0)
#include "harness/dsp_image_request.h"
#include "harness/dsp_machine_init.h"
#include "harness/diagnostics/dsp54_a5_p0f_contract.h" // opt-in A5/P0F expiry summary
#include "dsp/host/dsp54_rx_conjugation_control.h" // one-shot ROM6 RX diagnostic request
#include "harness/snapshot.h"  // whole-machine SNAPSHOT_OUT/IN serialization (Phase 4)
#include "harness/provenance/provenance.h"  // timeline + replay + servewatch + verdict engine
#include "harness/provenance/registration_run.h"  // R0 census join (observation-only)
#include "harness/provenance/registration_bts_observer.h"  // BTS-visible LU readiness (arming gate)
#include "gui.h"               // optional SDL overlay (DCT3_SDL); NO-OP stubs otherwise
#include "cosim_console.h"     // caller-owned GUI RX/TX monitor provider
#include "mbus_bridge.h"       // optional host-serial MBUS service bridge (MBUSPORT/MBUSPTY)
#ifndef DCT3_RELEASE
#include "flasher_port.h"
#endif
#include "boot_trace_sync_stats.h"
#include "boot_trace_config.h" // BootTraceConfig: every env knob, one table (Phase-2 J)
#include "mu4_native.h"
#include "fbus_bridge.h"
#include "fiasco.h"
#include "harness/observation.h" // W2: per-machine observation request, resolved once at composition
#include "services/identity_provision.h"   // REPROVISION=1 — EEPROM identity re-provisioning
#include "services/cobba_serial.h"       // modeled COBBA key for the identity edge
#include "services/rom6_identity.h"      // pre-boot COBBA/MSID decode + DSP provision (cosim)
#include "services/rom6_audio_provision.h"
#include "services/selftest_provision.h"  // pre-boot self-test chunk reseal
#include "rom6_identity_manifest.h"     // file cache for the identity search (this edge owns the I/O)
#include "harness/scenarios/gsm_call_adapter.h"          // opt-in host-owned P1 call harness
#include "harness/scenarios/gsm_mo_call_adapter.h"       // physical mobile-originated call peer
#include "harness/scenarios/gsm_mt_sms_adapter.h"        // physical mobile-terminated SMS peer
#include "harness/scenarios/gsm_mo_sms_adapter.h"        // physical mobile-originated SMS peer
#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_live_peer_link.h"
#include "harness/scenarios/gsm_live_peer_machine.h"             // GUI/co-sim model-neutral peer
#include "net/gsm_link_worker.h"
#include "gsm_link_bootstrap.h"
#include "gsm_live_peer_pcm.h"
#include "gsm_live_peer_script.h"
#include "gsm_live_peer_snapshot.h"
#include "gsm_live_peer_gui_queue.h"
#include "native_report_queue.h"
#include "gsm/radio/gsm_radio_tch_audio.h"              // live-peer TCH source edge
#include "gsm/radio/radio_ports.h"                    // WCRD guard deactivation ports
#include "harness/p1_stream.h"                           // sole native P1 event drain
#include "gsm/l3/gsm_sms_loopback.h"          // MO -> delayed self-addressed MT peer
#include "harness/mixed_chain.h"           // opt-in four-leg ownership coordinator
#include "harness/mixed_chain_runner.h"    // per-step chain runner: SIM/LCD evidence + handoff (Phase-2 L)
#include "harness/provenance/replay_runner.h" // per-step REPLAY timeline drive (Phase-2 L)
#include "host/pcm_loopback.h"              // deterministic A1 codec-ADC fixture
#include "host/pcm_input.h"                 // recorded host-mic PCM resampler
#include "host/tch_audio_fixture.h"         // host-owned GSM-FR fixture/config edge
#include "host/ppp.h"
#include "host/rlp.h"
#include "gsm/radio/radio_api.h"
#include "sim_host.h"
#include <time.h>              // MBUS-bridge wall-clock pacing
#include <mgba/internal/arm/decoder.h>
#include <mgba/internal/arm/isa-inlines.h>   // ThumbWritePC/_ARMSetMode for the CALL primitive

// --- DCT3_RELEASE: beta/GUI build — the GUI/GUIPWROFF/GUIQUITAT
// allowlist now lives with the single environment read point in
// tools/boot_trace_config.c (boot_trace_config_lookup). This TU performs no
// environment lookup at all; every knob arrives via g_boot_trace_config.

#define FLASH_BASE     0x00200000u
#define BOOT_ENTRY     0x00200040u
#define IO_LO          0x00010000u   // DSP mailbox / MMIO / BusC
#define IO_HI          0x00100000u   // RAM proper starts here
#define HIST_SIZE      0x00100000u

#define DEFAULT_FW     "flash/My 3310 NR1 v5.79.fls"
#define DEFAULT_BUDGET 20000000L

// The early boot pipeline can briefly expose an out-of-range PC.
#define WILD_PC_BOOT_GRACE_STEPS 16LL

#ifdef DCT3_SDL
/* Signal handlers must not call SDL.  They only request the regular main-loop
 * exit, which reaches gui_shutdown() and closes the PipeWire/SDL stream. */
static sig_atomic_t g_gui_stop_requested;
_Static_assert(__atomic_always_lock_free(sizeof(g_gui_stop_requested), NULL),
               "GUI signal flag must be lock-free");

static bool gui_stop_requested(void)
{
    return __atomic_load_n(&g_gui_stop_requested, __ATOMIC_RELAXED);
}

static void gui_stop_signal_handler(int signo)
{
    (void)signo;
    __atomic_store_n(&g_gui_stop_requested, 1, __ATOMIC_RELAXED);
}

static void gui_install_stop_handlers(void)
{
    struct sigaction action;

    memset(&action, 0, sizeof action);
    action.sa_handler = gui_stop_signal_handler;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    (void)sigaction(SIGINT, &action, NULL);
    (void)sigaction(SIGTERM, &action, NULL);
}
#endif

typedef struct {
    Dct3Machine mach;   // whole handset; device model at h.mach.mad2
    int replay_build_supported;
    uint32_t* rd;       // read/write counts + last value per address
    uint32_t* wr;
    uint32_t* last;
    int iohist_on;      // W3: per-access hist counting+storage iff subscribed
    long verbose;       // remaining verbose I/O lines
} Harness;

/* Compose the narrow live-peer port at the host edge.  The coordinator and
 * radio packages receive typed sub-state pointers; environment/filesystem
 * policy stays in the host fixture and this frontend owns the aggregate. */


/* The GUI monitor is an optional host observer.  Keep its large RX ring out of
 * the Harness stack and out of the emulated machine/snapshot payload; the
 * caller (this frontend) owns both rings for the lifetime of one process. */
static CobbaRfMonitor g_gui_rx_monitor;
static TxEventMonitor g_gui_tx_monitor;
static CosimConsole g_gui_cosim;

static void boot_trace_live_peer_action(GsmLivePeer *peer,
                                         const GuiCosimAction *action)
{
    int accepted;

    if (!peer || !action)
        return;
    accepted = gsm_live_peer_apply_gui_action(peer, action);
    if (accepted)
        return;
    if (action->code == GUI_COSIM_ACTION_MT_CALL_CLEAR) {
        /* The handset's physical DISCONNECT is the clear primitive owned by
         * the call adapter.  Consume the GUI edge and leave that protocol
         * state untouched until a real handset clear is observed. */
        provenance_err("[gsm-live-peer] MT call clear awaits handset DISCONNECT\n");
    } else {
        provenance_err("[gsm-live-peer] GUI action rejected: %s\n",
                gsm_live_peer_reason_name(peer->reason));
    }
}

static const char* sz(int size) { return size == 4 ? "w" : size == 2 ? "h" : "b"; }

// Humanize a large count into a readable K/M/B string (writes into caller's buf so it
// is reentrant — safe to use several times in one printf). e.g. 1722700000 -> "1.72 B".
static const char* hnum(double v, char* buf, size_t n) {
    if      (v >= 1e9) snprintf(buf, n, "%.2f B", v / 1e9);
    else if (v >= 1e6) snprintf(buf, n, "%.1f M", v / 1e6);
    else if (v >= 1e3) snprintf(buf, n, "%.1f K", v / 1e3);
    else               snprintf(buf, n, "%.0f", v);
    return buf;
}

// MBUS register access logger (env MBUSLOG): control 0x18, status 0x19, data
// 0x1A, FIQ pending 0x08, FIQ mask 0x0A. Capped so it shows the transmit window.
static int mbus_log_addr(uint32_t a) {
    return a == 0x20018 || a == 0x20019 || a == 0x2001A;  // control/status/data only (late, rare)
}
static long g_mbus_log_cap = 0;
// SREAD=<addr>: log PC + flash-return call-stack on the first reads of <addr>
// (used to find who renders a given flash string/resource).
static struct DCT3Core* g_core = NULL;
static uint32_t g_sread = 0;
static long g_sread_cap = 0;
static uint32_t g_sread_len = 8;   // SREADLEN: window size (default 8; widen to watch a region)
static uint32_t rd32(DCT3Core* c, uint32_t a);

/* Firmware-owned serving-state byte, per model (FwAddrs.mmi_serving_state,
 * sig-located over the loaded flash; 0 = unlocated for this build).  This is a
 * provenance-only host read: it is logged for correlation but never gates
 * call/SMS adapter behavior — a real BTS cannot see handset MMI bytes. The
 * arming gate is gsm_bts_lu_accept_current() (BTS-side LU accept on
 * the current cell epoch).  Fail-closed: an unlocated model never reports
 * registered (one stderr note, then silence).  Bound from h.mach.mad2.fw after
 * each model_resolve() (boot + GUI warm-reboot paths below). */
static uint32_t g_mmi_serving_addr = 0;
static uint8_t g_mmi_serving_value = 0x80u;   // per-model registered byte (NSE MMI = 0x80, 3310/3330 MM flag = 1)
static const char* g_mmi_serving_model = "?";
static void gsm_p1_serving_state_bind(const char* model, uint32_t addr, uint32_t value) {
    g_mmi_serving_addr = addr;
    // A profile that locates the cell but forgets the value keeps the 0x80 default
    // rather than gating on 0 (which would read "registered" while unregistered).
    if (value > 0u && value <= 0xFFu) g_mmi_serving_value = (uint8_t)value;
    g_mmi_serving_model = (model && *model) ? model : "?";
}
static uint8_t gsm_p1_serving_state(DCT3Core* c) {
    const uint32_t a = g_mmi_serving_addr;
    if (!a) {
        static int noted = 0;
        if (!noted) {
            noted = 1;
            provenance_err("[gsm-p1] serving-state addr unlocated for model %s — registration gate stays closed\n",
                    g_mmi_serving_model);
        }
        return 0;
    }
    return c->ram[a & DCT3_RAM_MASK];
}

/* Legacy adapter arming callers already have an RF owner. Read the same
 * BTS fact without a ledger snapshot or a process-global verdict cache. */
static int gsm_bts_registration_known(const CobbaRfOwner *o)
{
    return o && o->bts &&
           gsm_bts_lu_accept_current(&o->bts->lu_accept, o->bts->epoch);
}

/* A call or SMS can start only after this subscriber's location update.
 * These observers run at every instruction while waiting. Reading the
 * whole diagnostic contract would also refresh the DSP-owned air cursor.
 * Sample the same serving bits as the registration census, and retain
 * the BTS clock only for the report when the adapter actually arms. */
typedef struct SubscriberRegistration {
    unsigned bts_timeline, bts_locked, bts_cfg_frozen;
    int wait_mask;
    uint64_t master_cycle;
} SubscriberRegistration;

static SubscriberRegistration subscriber_registration(CobbaRfState *rf)
{
    const CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    const int registered = gsm_bts_registration_known(&owner);
    SubscriberRegistration s;
    cobba_rf_contract_serving_bits(&owner, &s.bts_timeline, &s.bts_locked,
                                   &s.bts_cfg_frozen);
    /* ROM6 need not acquire a host SCH lock. Bit 8 still requires a
     * real LU accept on this cell epoch. The MMI byte is diagnostic. */
    s.wait_mask = (!s.bts_timeline ? 1 : 0) |
                  (!(s.bts_locked || registered) ? 2 : 0) |
                  (!s.bts_cfg_frozen ? 4 : 0) |
                  (!registered ? 8 : 0);
    s.master_cycle = owner.bts->clock.cycle;
    return s;
}

/* R0 registration census join (observation-only; never mutates guest or RF
 * state). The byte reader serves the profile-resolved MMI serving cell; the
 * validity callback reuses the BTS contract state the call/SMS paths already
 * gate on (timeline + lock + frozen config). Fail-closed like the P1 gate:
 * an unlocated cell or an unreadable byte yields an unknown sample. */
/* The join consumes every post-tick sample: the BTS observer is edge-based
 * and delivered/cleared ledger flags can turn over between decimated polls.
 * The handset stability window below is the debounce (about 80 ms emulated);
 * retention of a joined verdict until budget end is the real stability proof. */
#define BOOT_TRACE_REG_STABLE_NEEDED 1048576u
static int boot_trace_reg_read_byte(void *ctx, uint32_t address, uint8_t *value)
{
    DCT3Core *c = (DCT3Core *)ctx;
    uint32_t word;
    unsigned shift;
    if (!c || !address || !value)
        return 0;
    word = dct3_read32(c, address & ~3u);
    shift = (3u - (address & 3u)) * 8u;
    *value = (uint8_t)((word >> shift) & 0xFFu);
    return 1;
}
static void boot_trace_reg_sink(const char *line, void *ctx)
{
    (void)ctx;
    if (line)
        provenance_out("%s\n", line);
}
/* Generic GUI-content signal: the MMI rendered something (not a blank or
 * stuck screen). Model glyph verdicts stay in the profile-specific guards;
 * here any content only satisfies the GUI leg of the join — BTS exchange,
 * writer-backed handset state, stability and reset status decide with it. */
static int boot_trace_reg_gui_content(const DisplayState *d)
{
    /* Memoized on the producer generation: every framebuffer mutation
     * flows through lcd_data (which bumps data_writes) and init zeroes
     * both sides, so an unchanged key means a bit-identical framebuffer
     * and the verdict -- a pure function of fb bytes -- is exact.
     * Saves a full ~6KB scan per ARM step during the long blank-screen
     * boot (Callgrind: both scan lines ~11.5% each). */
    static const DisplayState *last_d;
    static uint64_t last_writes;
    static int last_seen, have_last;
    int seen_clear = 0, seen_set = 0;
    size_t i;
    int rv;
    if (!d)
        return 0;
    if (have_last && d == last_d && d->data_writes == last_writes)
        return last_seen;
    for (i = 0; i < sizeof d->fb; ++i) {
        if (d->fb[i] == 0x00u)
            seen_clear = 1;
        else
            seen_set = 1;
        if (seen_clear && seen_set)
            break;
    }
    rv = (seen_clear && seen_set) ? 1 : 0;
    last_d = d;
    last_writes = d->data_writes;
    last_seen = rv;
    have_last = 1;
    return rv;
}
/* NOTE: gsm_mixed_replay_leg_parse + gsm_mixed_parse_u64 moved to
 * src/harness/provenance/provenance.c with the REPLAY timeline parser. */

static int gsm_mt_sms_imsi_valid(const char *imsi) {
    size_t n;
    if (!imsi) return 0;
    n = strlen(imsi);
    if (n < 3u || n > 15u) return 0;
    for (size_t i = 0; i < n; ++i)
        if (imsi[i] < '0' || imsi[i] > '9') return 0;
    return 1;
}

/* MO auto-arm SMS editor gate: the stock composer/editor screen proof
 * plus an edge-triggered decision log.  The arm block below evaluates
 * this every step while the SMS adapter is unarmed, so logging every
 * evaluation would flood the log; only the first outcome and each
 * change are logged (*last tracks the previous outcome, -1 initially).
 * Lines are deterministic: outcome + resolved table model, no step or
 * clock.  The mixed-chain leg's own editor reads call
 * gsm_mixed_lcd_editor_present directly and stay quiet. */
static int gsm_mo_sms_editor_gate(const Mad2 *m, int *last)
{
    GsmMoGlyphModel model;
    const GsmMoGlyphEntry *glyphs;
    int present = gsm_mixed_lcd_editor_present(m);
    if (last && *last != present) {
        model = gsm_mixed_nsm_layout(m) ? GSM_MO_GLYPH_MODEL_NSM
                                        : GSM_MO_GLYPH_MODEL_5110;
        glyphs = gsm_mo_glyph_for_model(model);
        provenance_out("[gsm-mo-sms] editor-gate editor=%s model=%s\n",
               present ? "present" : "absent",
               (glyphs && glyphs->name) ? glyphs->name : "unknown");
        *last = present;
    }
    return present;
}

static int gsm_mt_sms_parse_scts(const char *text, uint8_t out[7]) {
    const char *p = text;
    if (!p || !out || !*p) return 0;
    for (unsigned i = 0; i < 7u; ++i) {
        char *end = NULL;
        unsigned long v;
        while (*p && isspace((unsigned char)*p)) ++p;
        errno = 0;
        /* Accept the normal decimal form (including leading zeroes) and an
         * explicit 0x-prefixed hexadecimal form; bare 08 must not be treated
         * as a truncated octal value. */
        v = strtoul(p, &end,
                    (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) ? 16 : 10);
        if (end == p || errno == ERANGE || v > 255u) return 0;
        out[i] = (uint8_t)v;
        p = end;
        if (i != 6u) {
            while (*p && isspace((unsigned char)*p)) ++p;
            if (*p != ',' && *p != ':') return 0;
            ++p;
        }
    }
    while (*p && isspace((unsigned char)*p)) ++p;
    return *p == '\0';
}

static uint32_t on_read(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value) {
    Harness* h = (Harness*)ctx;
    uint32_t v = mad2_read(&h->mach, pc, addr, size, ram_value);
    if (g_sread && g_core && addr >= g_sread && addr < g_sread + g_sread_len && g_sread_cap > 0) {
        provenance_out("[sread] RD%s [%06X]=%0*X pc=%06X  stack:", sz(size), addr, size * 2, v, pc);
        uint32_t sp = (uint32_t)g_core->cpu.gprs[13];
        for (int k = 0; k < 16; ++k) {
            uint32_t w = rd32(g_core, sp + (uint32_t)k * 4);
            if (w >= 0x200000 && w < 0x500000) provenance_out(" %06X", w & ~1u);  // 4 MB MCU range (3410)
        }
        provenance_out("\n"); g_sread_cap--;
    }
    if (h->iohist_on && addr < HIST_SIZE) { h->rd[addr]++; h->last[addr] = v; }
    if (g_mbus_log_cap > 0 && mbus_log_addr(addr)) {
        provenance_out("[mbus] RD [%05X]=%02X  pc=%06X\n", addr, v & 0xFF, pc); g_mbus_log_cap--;
    }
    if (h->verbose > 0) { provenance_out("  %08X  RD%s [%08X] = %08X\n", pc, sz(size), addr, v); h->verbose--; }
    return v;
}
static void on_write(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    Harness* h = (Harness*)ctx;
    { // WRWATCH=<periph addr>: log the writing PC for writes. WRWATCH_MAX raises the
      // default 24-write cap so the trace runs through a full crash window. For the
      // interrupt-control register the prior latched value is shown (prev->new) so a
      // partial write like 0x0A->0x40 (gate-clobber) is visible directly.
        static long wrw = -2, wrmax = 24; static long wrn = 0;
        if (wrw == -2) {
            wrw = g_boot_trace_config.wrwatch ? (long)strtoul(g_boot_trace_config.wrwatch, NULL, 0) : -1;
            if (g_boot_trace_config.wrwatch_max) wrmax = atol(g_boot_trace_config.wrwatch_max);
        }
        if (wrw >= 0 && addr == (uint32_t)wrw && wrn < wrmax) {
            provenance_out("[wrw] WR [%05X] %02X->%02X  pc=%06X (#%ld)\n",
                   addr, h->mach.mad2.int_ctrl, value & 0xFF, pc, wrn); wrn++;
        }
    }
    if (g_mbus_log_cap > 0 && mbus_log_addr(addr)) {
        provenance_out("[mbus] WR [%05X]=%02X  pc=%06X\n", addr, value & 0xFF, pc); g_mbus_log_cap--;
    }
    // FLASHLOG=<n> records the first n writes in the fitted NOR window.
    // Keep CPU addresses in the trace, including above the A21 transition.
    { static long fl = -2; static int fln = 0;
      if (fl == -2) fl = g_boot_trace_config.flashlog ? atol(g_boot_trace_config.flashlog) : -1;
      const FlashGeometry *geo = &h->mach.mad2.flash.geo;
      if (fl > 0 && fln < fl && addr - geo->base < geo->size) {
          const char* k = h->mach.mad2.flash.prog ? "PROGDATA" :
                          ((value&0xFF)==0x40||(value&0xFF)==0x10) ? "PROG-SET" :
                          ((value&0xFF)==0x20) ? "ERASE-SET" : ((value&0xFF)==0xD0) ? "CONFIRM" :
                          ((value&0xFF)==0x50) ? "CLR-STAT" : ((value&0xFF)==0x70) ? "RD-STAT" :
                          ((value&0xFF)==0x90) ? "RD-ID" : ((value&0xFF)==0xFF||(value&0xFF)==0xF0) ? "RD-ARR" : "?";
          provenance_out("[flash] WR%s [%06X]=%04X %-9s pc=%06X (#%d)\n",
                         sz(size), addr, value & 0xFFFF, k, pc, fln++);
          // Keep the record together and in order with the serial bridges
          // when a capture collects stdout and stderr in a single file.
          fflush(stdout);
      } }
    mad2_write(&h->mach, pc, addr, size, value);
    if (h->iohist_on && addr < HIST_SIZE) { h->wr[addr]++; h->last[addr] = value; }
    if (h->verbose > 0) { provenance_out("  %08X  WR%s [%08X] = %08X\n", pc, sz(size), addr, value); h->verbose--; }
}

static uint32_t rd32(DCT3Core* c, uint32_t a) {
    const uint8_t* p = c->ram + (a & DCT3_RAM_MASK);
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static void disasm(DCT3Core* c, uint32_t addr, int count, int thumb) {
    struct ARMInstructionInfo info;
    char buf[80];
    for (int i = 0; i < count; ++i) {
        if (thumb) {
            uint16_t op  = (uint16_t)((c->ram[addr & DCT3_RAM_MASK] << 8) | c->ram[(addr + 1) & DCT3_RAM_MASK]);
            uint16_t op2 = (uint16_t)((c->ram[(addr + 2) & DCT3_RAM_MASK] << 8) | c->ram[(addr + 3) & DCT3_RAM_MASK]);
            struct ARMInstructionInfo i1, i2, comb;
            ARMDecodeThumb(op, &i1);
            ARMDecodeThumb(op2, &i2);
            if (ARMDecodeThumbCombine(&i1, &i2, &comb)) {       // 32-bit Thumb (BL/BLX)
                ARMDisassemble(&comb, &c->cpu, NULL, addr + 4, buf, sizeof buf);
                provenance_out("    %08X: %04X %04X %s\n", addr, op, op2, buf); addr += 4;
            } else {
                ARMDisassemble(&i1, &c->cpu, NULL, addr + 4, buf, sizeof buf);
                provenance_out("    %08X: %04X      %s\n", addr, op, buf); addr += 2;
            }
        } else {
            uint32_t op = rd32(c, addr);
            ARMDecodeARM(op, &info);
            ARMDisassemble(&info, &c->cpu, NULL, addr + 8, buf, sizeof buf);
            provenance_out("    %08X: %08X  %s\n", addr, op, buf); addr += 4;
        }
    }
}

static uint8_t* slurp(const char* path, long* nout) {
    FILE* f = fopen(path, "rb");
    if (!f) { provenance_err("cannot open %s\n", path); return NULL; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t* b = malloc((size_t)n);
    if (!b || fread(b, 1, (size_t)n, f) != (size_t)n) { provenance_err("read failed\n"); fclose(f); free(b); return NULL; }
    fclose(f); *nout = n; return b;
}

// Load a flat image at raw_base or FIASCO records at their own addresses.
// Return the flash span from raw_base for model detection, or zero on failure.
static long fw_load(DCT3Core* c, const char* path, uint32_t raw_base, bool *split_mcu) {
    long sz; uint8_t* b = slurp(path, &sz);
    if (!b) return 0;
    long loaded;
    const bool split = sz > 0 && b[0] == 0x0b;
    if (split_mcu) *split_mcu = split;
    if (split) {
        FiascoSpan span;
        if (!fiasco_load(c->ram, DCT3_RAM_SIZE, FLASH_BASE, b, (size_t)sz, split_mcu != NULL, &span)) {
            provenance_err("Invalid or truncated FIASCO block in %s at byte %zu\n", path, span.offset);
            free(b);
            return 0;
        }
        provenance_out("  FIASCO %s: %zu blocks 0x%06X-0x%06X\n", path, span.blocks, span.lo, span.hi);
        loaded = (span.hi > raw_base) ? (long)(span.hi - raw_base) : sz;
    } else {
        if (raw_base > DCT3_RAM_SIZE || sz <= 0 || (size_t)sz > DCT3_RAM_SIZE - raw_base) {
            provenance_err("Image does not fit in memory: %s\n", path);
            free(b);
            return 0;
        }
        dct3_write_bytes(c, raw_base, b, (size_t)sz);
        provenance_out("  raw    %s: -> 0x%06X (%ld bytes)\n", path, raw_base, sz);
        loaded = sz;
    }
    free(b);
    return loaded;
}

/* Keep the validated replay checkpoint limited to the 3310 v5.79 image. */
#define REPLAY_3310_V579_BUILD_ID UINT32_C(0xEABB539E)

static void boot_trace_checkpoint_child(DCT3Core* c, Dct3Machine* mach,
                                        long max_steps)
{
    struct ARMCore* cpu = &c->cpu;
    for (long step = 0; step < max_steps; ++step) {
        uint32_t pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
        // Capture the same firmware diagnostics in every continuation.
        if (mach->mad2.fw.reboot_fn && pc == (mach->mad2.fw.reboot_fn & ~1u)) {
            mach->diag.reboot_entry_lr     = (uint32_t)cpu->gprs[ARM_LR];
            mach->diag.reboot_entry_reason = (uint32_t)cpu->gprs[0];
            mach->diag.reboot_entry_cpsr   = cpu->cpsr.packed;
            mach->diag.reboot_entry_sp     = (uint32_t)cpu->gprs[ARM_SP];
            mach->diag.reboot_entry_seen   = 1;
        }
        if (mach->mad2.fw.fatal_handler && pc == (mach->mad2.fw.fatal_handler & ~1u)
            && !cpu->cpsr.t) {
            mad2_record_fatal(mach, (uint8_t)cpu->cpsr.priv,
                              (uint32_t)cpu->gprs[ARM_LR], cpu->spsr.packed);
        }
        if (mach->mad2.fw.assert_log && pc == (mach->mad2.fw.assert_log & ~1u)) {
            mad2_record_assertion(mach,
                                  (uint16_t)(cpu->gprs[0] & 0xFFFFu),
                                  (uint16_t)(cpu->gprs[1] & 0xFFFFu),
                                  (uint32_t)cpu->gprs[ARM_LR]);
        }
        if (mach->mad2.fw.reason_setter && pc == (mach->mad2.fw.reason_setter & ~1u)) {
            mad2_record_stage(mach,
                              (uint8_t)(cpu->gprs[0] & 0xFFu),
                              (uint32_t)cpu->gprs[ARM_LR]);
        }
        if (mach->mad2.fw.malloc_fail && pc == (mach->mad2.fw.malloc_fail & ~1u))
            mad2_record_heap_fail(mach, (uint32_t)cpu->gprs[ARM_LR]);

        dct3_step(c);
        machine_tick(mach, (uint32_t)cpu->cycles);

        // Deliver interrupts observed after this instruction.
        int fiq = -1, irq = -1;
        dsp_domain_preempt_poll(mach, !cpu->cpsr.f, !cpu->cpsr.i, &fiq, &irq);
        if (!cpu->cpsr.f && fiq >= 0) {
            ARMRaiseFIQ(cpu);
            mach->mad2.fiqs_raised++;
        }
        if (!cpu->cpsr.i && irq >= 0) {
            ARMRaiseIRQ(cpu);
            mach->mad2.irqs_raised++;
        }
    }
}

// CFTRACE: short CPU-mode tag for the control-flow / interrupt trace.
static const char* cf_mode_str(uint32_t m) {
    switch (m) {
        case 0x10: return "usr"; case 0x11: return "fiq"; case 0x12: return "irq";
        case 0x13: return "svc"; case 0x17: return "abt"; case 0x1B: return "und";
        case 0x1F: return "sys"; default: return "???";
    }
}

/* GSM_MT_SMS diagnostics are emitted only at accepted/transition boundaries
 * below.  Keep this observer free of environment reads/other setup work: the run loop
 * is a timing-sensitive hot path, and a compact proof line is more useful
 * than per-step chatter. */
static const char *gsm_mt_sms_pending_name(uint8_t kind)
{
    switch (kind) {
        case GSM_MT_SMS_ADAPTER_PENDING_CIPHER: return "cipher";
        case GSM_MT_SMS_ADAPTER_PENDING_RR: return "rr";
        case GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM: return "sapi3-sabm";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_I: return "sms-i";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_RR: return "sms-rr";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK: return "sms-cp-ack";
        case GSM_MT_SMS_ADAPTER_PENDING_RELEASE: return "sms-release";
        case GSM_MT_SMS_ADAPTER_PENDING_DISC_UA: return "sms-disc-ua";
        default: return "none";
    }
}

static void gsm_mt_sms_diag(const GsmMtSmsAdapter *a)
{
    const GsmMtSmsAdapterPending *p;
    if (!a) return;
    p = &a->pending;
    provenance_out(" diag=adapter:%s pure:%s tuple:%u/%u/%u pending:%s/%llu/%u/%02X"
           " tx:%llu/%02X anchor:%u expected_ul:%u valid:%u"
           " blocks:cr=%u rr=%u sabm=%u ua=%u proof:link=%u complete=%u"
           " gen=%u ns=%u next=%u rx=%u cp=%zu off=%zu txpend=%u iei=%u rrstage=%u"
           " release=%u/%u disc=%u ua=%u/%u seen=%u/%u sapi0=%u/%u",
           gsm_mt_sms_adapter_state_name(a->state),
           gsm_mt_sms_state_name(a->sms.state),
           a->assignment_generation, a->config_epoch, a->native_config_epoch,
           gsm_mt_sms_pending_name(p->kind),
           (unsigned long long)p->source_seq, p->block_fn, p->provenance,
           (unsigned long long)a->last_tx_source_sequence,
           a->last_tx_provenance,
           a->sms_anchor_fn, a->sms_expected_ul_fn, a->sms_expected_ul_valid,
           a->cipher_block_fn, a->rr_block_fn, a->sapi3_sabm_block_fn,
           a->sapi3_ua_ul_block_fn,
           a->link_established, a->transaction_complete,
           a->sms.generation, a->sms.tx_ns, a->sms.tx_next, a->sms.rx_next,
           a->sms.cp_len, a->sms.tx_offset, a->sms_tx_pending,
           a->sms.cp_data_normative_iei, a->sms.rr_stage,
           a->release_block_fn, a->release_ack_ul_block_fn,
           a->disc_ul_block_fn, a->disc_ua_block_fn,
           a->disc_ua_block_fn
               ? (a->disc_ua_block_fn + 3u) % GSM_UA_FN_MODULUS : 0u,
           a->release_ack_seen, a->disc_seen,
           a->sapi0_tx_ns, a->sapi0_rx_nr);
}

static void gsm_mt_sms_expected_ul_diag(const CobbaRfP1Event *e,
                                        uint32_t expected_fn, int accepted)
{
    if (!e)
        return;
    provenance_out("[gsm-sms] expected-ul fn=%u seq=%llu accepted=%d kind=%u sapi=%u l2=",
           expected_fn, (unsigned long long)e->sequence, accepted,
           (unsigned)e->ul.lapdm.kind, (unsigned)e->ul.lapdm.sapi);
    for (unsigned i = 0; i < GSM_UA_L2_BYTES; ++i)
        provenance_out("%02X", e->ul.l2[i]);
    provenance_out("\n");
}

static const char *gsm_mo_sms_pending_name(uint8_t kind)
{
    switch (kind) {
        case GSM_MO_SMS_ADAPTER_PENDING_CIPHER: return "cipher";
        case GSM_MO_SMS_ADAPTER_PENDING_RR: return "rr";
        case GSM_MO_SMS_ADAPTER_PENDING_SAPI3_UA: return "sapi3-ua";
        case GSM_MO_SMS_ADAPTER_PENDING_SMS: return "sms";
        case GSM_MO_SMS_ADAPTER_PENDING_RELEASE: return "release";
        case GSM_MO_SMS_ADAPTER_PENDING_DISC_UA: return "disc-ua";
        default: return "none";
    }
}

static void gsm_mo_sms_diag(const GsmMoSmsAdapter *a)
{
    const GsmMoSmsAdapterPending *p;
    if (!a) return;
    p = &a->pending;
    provenance_out(" diag=adapter:%s pure:%s tuple:%u/%u/%u pending:%s/%llu/%u/%02X"
           " tx:%llu/%02X expected_ul:%u/%u blocks:cr=%u rr=%u sabm=%u ua=%u"
           " proof:link=%u protocol=%u physical=%u gen=%u ns=%u rx=%u"
           " cp=%zu payload=%u mr=%u outcome=%u release=%u/%u seen=%u/%u",
           gsm_mo_sms_adapter_state_name(a->state),
           gsm_mo_sms_state_name(a->sms.state),
           a->assignment_generation, a->config_epoch, a->native_config_epoch,
           gsm_mo_sms_pending_name(p->kind),
           (unsigned long long)p->source_seq, p->block_fn, p->provenance,
           (unsigned long long)a->last_tx_source_sequence,
           a->last_tx_provenance, a->expected_ul_fn, a->expected_ul_valid,
           a->cipher_block_fn, a->rr_block_fn, a->sapi3_sabm_block_fn,
           a->sapi3_ua_block_fn, a->link_established, a->protocol_complete,
           a->physical_complete, a->sms.generation, a->sms.tx_ns,
           a->sms.rx_next, a->sms.cp_len, a->sms.payload_valid,
           a->sms.rp_mr, (unsigned)a->sms.outcome,
           a->release_block_fn, a->release_ack_block_fn,
           a->release_ack_seen, a->disc_seen);
}

static void gsm_mo_sms_expected_ul_diag(const CobbaRfP1Event *e,
                                        uint32_t expected_fn, int accepted)
{
    if (!e) return;
    provenance_out("[gsm-mo-sms] expected-ul fn=%u seq=%llu accepted=%d kind=%u sapi=%u l2=",
           expected_fn, (unsigned long long)e->sequence, accepted,
           (unsigned)e->ul.lapdm.kind, (unsigned)e->ul.lapdm.sapi);
    for (unsigned i = 0; i < GSM_UA_L2_BYTES; ++i)
        provenance_out("%02X", e->ul.l2[i]);
    provenance_out("\n");
}

static int gsm_mo_sms_submit_matches_fixture(const GsmMoSmsAdapter *a,
                                               const char *text)
{
    static const uint8_t to[] = { 0x21u, 0x43u, 0xF5u };
    static const uint8_t smsc[] =
        { 0x91u, 0x21u, 0x43u, 0x65u, 0x87u, 0x09u };
    const size_t text_len = strlen(text);
    return a && a->sms.payload_valid &&
           a->sms.submit.first_octet == 0x11u &&
           a->sms.submit.validity_period == 0xa7u &&
           a->sms.submit.da_digits == 5u &&
           a->sms.submit.da_toa == 0x81u &&
           a->sms.submit.da_len == sizeof to &&
           memcmp(a->sms.submit.da, to, sizeof to) == 0 &&
           a->sms.submit.pid == 0u && a->sms.submit.dcs == 0u &&
           a->sms.submit.ud_len == text_len &&
           memcmp(a->sms.submit.ud, text, text_len) == 0 &&
           a->sms.rp.da_len == sizeof smsc &&
           memcmp(a->sms.rp.da, smsc, sizeof smsc) == 0;
}

// RAMDUMP: snapshot the full 16 MB RAM (flash + RAM + I/O, indexed by masked address) so
// disfw --ram can resolve RAM-resident table contents + live values. Writes <path> plus a
// <path>.regs sidecar (r0..r15 + cpsr) for an optional concrete-replay seed.
static void ramdump_write(DCT3Core* c, struct ARMCore* cpu, long steps, uint32_t pc,
                          const char* path) {
    FILE* f = fopen(path, "wb");
    if (!f) { provenance_err("[ramdump] cannot open %s\n", path); return; }
    size_t w = fwrite(c->ram, 1, DCT3_RAM_SIZE, f);
    fclose(f);
    char rp[1100];
    snprintf(rp, sizeof rp, "%s.regs", path);
    FILE* rf = fopen(rp, "w");
    if (rf) {
        fprintf(rf, "# ramdump regs @ step %ld pc=0x%06X\n", steps, pc & 0xFFFFFFu);
        for (int i = 0; i < 16; i++)
            fprintf(rf, "r%d=0x%08X\n", i, (uint32_t)cpu->gprs[i]);
        fprintf(rf, "cpsr=0x%08X\n", (uint32_t)cpu->cpsr.packed);
        fclose(rf);
    }
    provenance_err("[ramdump] wrote %s (%zu bytes) + .regs @ step %ld pc=0x%06X\n",
            path, w, steps, pc & 0xFFFFFFu);
}


// MEMLOG: a rolling ring of the last N memory accesses (writes always; reads with
// MEMLOGRD=1), flushed with the RAM dump as the "what happened just before the halt"
// window — each write as `old -> new @pc`, each read as `value @pc`.
typedef struct { uint32_t pc, addr, oldv, newv; uint8_t size, wr; } MemRec;
static MemRec* g_memring = NULL;
static long g_memring_n = 0, g_memring_head = 0, g_memring_count = 0;
static void memlog_cb(void* ctx, uint32_t pc, uint32_t addr, int size,
                      uint32_t oldv, uint32_t newv, int is_write) {
    (void)ctx;
    if (!g_memring) return;
    MemRec* r = &g_memring[g_memring_head];
    r->pc = pc; r->addr = addr; r->oldv = oldv; r->newv = newv;
    r->size = (uint8_t)size; r->wr = (uint8_t)is_write;
    g_memring_head = (g_memring_head + 1) % g_memring_n;
    if (g_memring_count < g_memring_n) g_memring_count++;
}
static void memlog_flush(const char* dumppath) {
    if (!g_memring || g_memring_count == 0) return;
    char p[1100];
    snprintf(p, sizeof p, "%s.memlog", dumppath);
    FILE* f = fopen(p, "w");
    if (!f) return;
    fprintf(f, "# last %ld memory accesses before dump (oldest -> newest)\n", g_memring_count);
    long start = (g_memring_head - g_memring_count + g_memring_n) % g_memring_n;
    for (long i = 0; i < g_memring_count; i++) {
        MemRec* r = &g_memring[(start + i) % g_memring_n];
        int w = r->size * 2;
        if (r->wr)
            fprintf(f, "WR%d [%06X] 0x%0*X -> 0x%0*X  pc=%06X\n",
                    r->size, r->addr, w, r->oldv, w, r->newv, r->pc & 0xFFFFFFu);
        else
            fprintf(f, "RD%d [%06X] = 0x%0*X  pc=%06X\n",
                    r->size, r->addr, w, r->newv, r->pc & 0xFFFFFFu);
    }
    fclose(f);
    provenance_err("[memlog] wrote %s (%ld records)\n", p, g_memring_count);
}

// CALLLOG: rolling ring of taken BL/BLX/BX (calls + indirect jumps, not local `b`)
// with target, LR, and CPU mode — the control-flow companion to MEMLOG, flushed with
// the dump so the exact call path into the halt is visible alongside the data trail.
typedef struct { uint32_t pc, target, lr; uint8_t kind, mode; } CallRec;
static CallRec* g_callring = NULL;
static long g_callring_n = 0, g_callring_head = 0, g_callring_count = 0;
static void callring_push(uint32_t pc, uint32_t target, uint32_t lr, uint8_t kind, uint8_t mode) {
    if (!g_callring) return;
    CallRec* r = &g_callring[g_callring_head];
    r->pc = pc; r->target = target; r->lr = lr; r->kind = kind; r->mode = mode;
    g_callring_head = (g_callring_head + 1) % g_callring_n;
    if (g_callring_count < g_callring_n) g_callring_count++;
}
static void callring_flush(const char* dumppath) {
    if (!g_callring || g_callring_count == 0) return;
    char p[1100];
    snprintf(p, sizeof p, "%s.calllog", dumppath);
    FILE* f = fopen(p, "w");
    if (!f) return;
    static const char* MK[] = { "", "BL ", "BLX", "BX " };
    fprintf(f, "# last %ld calls/jumps before dump (oldest -> newest)\n", g_callring_count);
    long start = (g_callring_head - g_callring_count + g_callring_n) % g_callring_n;
    for (long i = 0; i < g_callring_count; i++) {
        CallRec* r = &g_callring[(start + i) % g_callring_n];
        fprintf(f, "%s %06X -> %06X  lr=%06X  m=%s\n",
                MK[r->kind], r->pc & 0xFFFFFFu, r->target & 0xFFFFFFu,
                r->lr & 0xFFFFFFu, cf_mode_str(r->mode));
    }
    fclose(f);
    provenance_err("[calllog] wrote %s (%ld records)\n", p, g_callring_count);
}

// --- PCMSINK=1: HAL PCM channel demo binding ---------------
// Counts samples per channel + tracks ch1 peak; summary at exit. The point is a
// zero-dependency consumer of mad2.pcm_sink so the channel has a native proof.
static long g_pcmsink_n[2];
static int  g_pcmsink_pk;
static uint64_t g_pcmsink_nonzero[2];
static uint32_t g_pcmsink_hash[2];
static struct {
    uint64_t samples;
    uint64_t nonzero;
    uint32_t hash;
    int peak;
    int active;
} g_pcmsink_window;
static void pcmsink_count(Mad2* m, int ch, int16_t sample) {
    (void)m;
    if (ch == 0 || ch == 1) {
        uint16_t bits = (uint16_t)sample;
        if (!g_pcmsink_hash[ch]) g_pcmsink_hash[ch] = 2166136261u;
        g_pcmsink_n[ch]++;
        if (sample) ++g_pcmsink_nonzero[ch];
        g_pcmsink_hash[ch] ^= (uint8_t)bits;
        g_pcmsink_hash[ch] *= 16777619u;
        g_pcmsink_hash[ch] ^= (uint8_t)(bits >> 8);
        g_pcmsink_hash[ch] *= 16777619u;
    }
    if (ch == 1) {
        int a = sample < 0 ? -sample : sample;
        if (a > g_pcmsink_pk) g_pcmsink_pk = a;
        if (g_pcmsink_window.active) {
            if (!g_pcmsink_window.hash)
                g_pcmsink_window.hash = 2166136261u;
            ++g_pcmsink_window.samples;
            if (sample) ++g_pcmsink_window.nonzero;
            if (a > g_pcmsink_window.peak) g_pcmsink_window.peak = a;
            g_pcmsink_window.hash ^= (uint8_t)(uint16_t)sample;
            g_pcmsink_window.hash *= 16777619u;
            g_pcmsink_window.hash ^= (uint8_t)((uint16_t)sample >> 8);
            g_pcmsink_window.hash *= 16777619u;
        }
    }
}

static void pcmsink_window_start(void) {
    memset(&g_pcmsink_window, 0, sizeof g_pcmsink_window);
    g_pcmsink_window.hash = 2166136261u;
    g_pcmsink_window.active = 1;
}

static void pcmsink_window_stop(void) {
    g_pcmsink_window.active = 0;
}

enum {
    PCMIN_FIXTURE_VERSION = 2,
    PCMIN_FIXTURE_PREFIX = 1536,
    PCMIN_FIXTURE_TONE = 1792,
    PCMIN_FIXTURE_SUFFIX = 192,
    PCMIN_FIXTURE_PRBS_AMPLITUDE = 3000,
};
static struct {
    PcmLoopback tone;
    uint16_t prbs;
    uint64_t sample_index;
    uint64_t gate_denials;
    uint64_t underflows;
    uint64_t nonzero;
    uint64_t first_cycle;
    uint64_t last_cycle;
    uint32_t hash;
    int enabled;
    int bound;
} g_pcmin_fixture;

static struct {
    PcmInputAdapter adapter;
    int16_t *storage;
    size_t input_samples;
    uint64_t gate_denials;
    uint64_t start_rtc;
    uint64_t first_rtc;
    uint64_t last_rtc;
    uint32_t source_rate_hz;
    int enabled;
    int bound;
    int local;
    int timeline;
} g_pcmin_file;

static struct {
    uint64_t decoded;
    uint64_t returned;
    uint64_t return_failed;
    uint64_t non_silence;
    uint64_t first_source_generation;
    uint64_t last_source_generation;
    uint64_t first_return_sequence;
    uint64_t first_return_cycle;
    uint64_t first_return_output_sample;
    uint32_t first_burst_fn;
    uint32_t last_burst_fn;
    uint32_t codec_hash;
    uint64_t bit_errors;
    uint64_t tail_errors;
    uint64_t crc_errors;
} g_a1_tch;
static int g_a1_return_enabled = 1;

static uint32_t pcmin_fixture_hash_sample(uint32_t hash, int16_t sample)
{
    uint16_t value = (uint16_t)sample;
    hash ^= (uint8_t)value;
    hash *= 16777619u;
    hash ^= (uint8_t)(value >> 8);
    hash *= 16777619u;
    return hash;
}

static int pcmin_fixture_source(Mad2* m, int ch, uint64_t sample_cycle,
                                int16_t* sample)
{
    const uint64_t total = PCMIN_FIXTURE_PREFIX + PCMIN_FIXTURE_TONE +
                           PCMIN_FIXTURE_SUFFIX;
    int16_t value = 0;

    if (!m || ch != 1 || !sample || !g_pcmin_fixture.enabled)
        return 0;
    if (!gsm_live_peer_pcm_bts_tch_ready(m)) {
        ++g_pcmin_fixture.gate_denials;
        return 0;
    }
    if (g_pcmin_fixture.sample_index >= total) {
        ++g_pcmin_fixture.underflows;
        return 0;
    }
    if (g_pcmin_fixture.sample_index >= PCMIN_FIXTURE_PREFIX &&
        g_pcmin_fixture.sample_index <
            PCMIN_FIXTURE_PREFIX + PCMIN_FIXTURE_TONE) {
        if (!pcm_loopback_next(&g_pcmin_fixture.tone, &value, 1u,
                               1, 1, 1, NULL)) {
            ++g_pcmin_fixture.underflows;
            return 0;
        }
        /* A stationary sine is a poor speech-path discriminator: NSE-1's
         * native GSM-FR VAD correctly sends it through DTX/SID handling.
         * Add a deterministic wide-band component so the finite fixture
         * exercises ordinary speech frames while retaining the 440 Hz line
         * for spectral/latency measurements.  This remains a physical codec
         * sample; no encoded bits or DSP state are supplied by the host. */
        {
            uint16_t feedback = (uint16_t)((g_pcmin_fixture.prbs ^
                                            (g_pcmin_fixture.prbs >> 2) ^
                                            (g_pcmin_fixture.prbs >> 3) ^
                                            (g_pcmin_fixture.prbs >> 5)) & 1u);
            int32_t mixed;
            g_pcmin_fixture.prbs =
                (uint16_t)((g_pcmin_fixture.prbs >> 1) | (feedback << 15));
            mixed = (int32_t)value +
                    ((g_pcmin_fixture.prbs & 1u) ?
                         PCMIN_FIXTURE_PRBS_AMPLITUDE :
                        -PCMIN_FIXTURE_PRBS_AMPLITUDE);
            if (mixed > INT16_MAX) mixed = INT16_MAX;
            if (mixed < INT16_MIN) mixed = INT16_MIN;
            value = (int16_t)mixed;
        }
    }
    *sample = value;
    if (!g_pcmin_fixture.sample_index)
        g_pcmin_fixture.first_cycle = sample_cycle;
    g_pcmin_fixture.last_cycle = sample_cycle;
    if (value)
        ++g_pcmin_fixture.nonzero;
    g_pcmin_fixture.hash =
        pcmin_fixture_hash_sample(g_pcmin_fixture.hash, value);
    ++g_pcmin_fixture.sample_index;
    return 1;
}

static int pcmin_fixture_init(void)
{
    PcmLoopbackConfig config;

    memset(&g_pcmin_fixture, 0, sizeof g_pcmin_fixture);
    memset(&config, 0, sizeof config);
    config.sample_rate_hz = DCT3_CODEC_HZ;
    config.tone_hz = 440u;
    config.amplitude = 12000;
    config.frame_samples = 1u;
    config.source = PCM_LOOPBACK_SOURCE_TONE;
    config.enabled = 1u;
    if (!pcm_loopback_configure(&g_pcmin_fixture.tone, &config))
        return 0;
    g_pcmin_fixture.prbs = 0xace1u;
    g_pcmin_fixture.hash = 2166136261u;
    g_pcmin_fixture.enabled = 1;
    g_a1_tch.codec_hash = 2166136261u;
    return 1;
}

static int pcmin_file_next(uint64_t rtc, int16_t *sample)
{
    const uint64_t period = GSM_MCU_HZ / DCT3_CODEC_HZ;
    const int available = g_pcmin_file.timeline
        ? pcm_input_recording_sample(&g_pcmin_file.adapter,
                                     rtc / period - g_pcmin_file.start_rtc / period, sample)
        : pcm_input_next(&g_pcmin_file.adapter, sample);
    if (!available)
        return 0;
    if (!g_pcmin_file.first_rtc)
        g_pcmin_file.first_rtc = rtc;
    g_pcmin_file.last_rtc = rtc;
    return 1;
}

static int pcmin_file_source(Mad2 *m, int ch, uint64_t sample_cycle,
                             int16_t *sample)
{
    if (!m || ch != 1 || !sample || !g_pcmin_file.enabled)
        return 0;
    if (sample_cycle < g_pcmin_file.start_rtc)
        return DCT3_PCM_SOURCE_ABSENT;
    if (!gsm_live_peer_pcm_bts_tch_ready(m)) {
        ++g_pcmin_file.gate_denials;
        return 0;
    }
    return pcmin_file_next(sample_cycle, sample);
}

/* The call fixture follows the traffic assignment. Local file replay
 * supplies the analog input whenever the codec clocks an ADC frame. */
static int pcmin_file_pull_source(Mad2 *m, int ch, uint64_t sample_cycle,
                                  int16_t *sample)
{
    if (!m || ch != 1 || !sample || !g_pcmin_file.enabled ||
        sample_cycle < g_pcmin_file.start_rtc ||
        (!g_pcmin_file.local && !gsm_live_peer_pcm_bts_tch_ready(m)))
        return DCT3_PCM_SOURCE_ABSENT;
    return pcmin_file_next(sample_cycle, sample);
}

static int pcmin_file_bind_init(void)
{
    return g_pcmin_file.enabled;
}

static int pcmin_file_init(const char *path)
{
    FILE *file;
    long bytes;
    size_t samples;
    uint32_t source_rate = 48000u;
    const char *rate_env = g_boot_trace_config.dsp54_pcmin_rate;
    const char *start_env = g_boot_trace_config.dsp54_pcmin_start_rtc;
    const char *timeline_env = g_boot_trace_config.dsp54_pcmin_timeline;
    const int timeline = timeline_env && atoi(timeline_env) != 0;
    uint64_t start_rtc = 0;

    if (!path || !*path)
        return 0;
    if (rate_env && *rate_env)
        source_rate = (uint32_t)strtoul(rate_env, NULL, 0);
    if (timeline && source_rate != DCT3_CODEC_HZ) {
        provenance_err("[pcmin-file] DSP54_PCMIN_TIMELINE requires 8 kHz input\n");
        return 0;
    }
    if (start_env) {
        char *end;
        errno = 0;
        start_rtc = strtoull(start_env, &end, 0);
        if (!isdigit((unsigned char)start_env[0]) || *end || errno == ERANGE) {
            provenance_err("[pcmin-file] DSP54_PCMIN_START_RTC requires a guest clock value\n");
            return 0;
        }
    }
    file = fopen(path, "rb");
    if (!file) {
        provenance_err("[pcmin-file] cannot open %s: %s\n",
                path, strerror(errno));
        return 0;
    }
    if (fseek(file, 0, SEEK_END) != 0 || (bytes = ftell(file)) < 0 ||
        fseek(file, 0, SEEK_SET) != 0 || !bytes || (bytes & 1L)) {
        provenance_err("[pcmin-file] invalid raw S16LE file %s\n", path);
        fclose(file);
        return 0;
    }
    samples = (size_t)bytes / sizeof(int16_t);
    /* Bound a malformed/accidental input before allocating harness memory.
     * At 48 kHz this still admits more than five minutes of mono capture. */
    if (samples > 16000000u) {
        provenance_err("[pcmin-file] input too large: %zu samples\n", samples);
        fclose(file);
        return 0;
    }
    memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
    g_pcmin_file.storage = calloc(samples + 4u, sizeof *g_pcmin_file.storage);
    if (!g_pcmin_file.storage ||
        fread(g_pcmin_file.storage + 4u, sizeof *g_pcmin_file.storage,
              samples, file) != samples) {
        provenance_err("[pcmin-file] cannot read %s\n", path);
        fclose(file);
        free(g_pcmin_file.storage);
        memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
        return 0;
    }
    fclose(file);
    if (!pcm_input_configure(&g_pcmin_file.adapter,
                             g_pcmin_file.storage, samples + 4u,
                             source_rate, DCT3_CODEC_HZ, 0u) ||
        pcm_input_push(&g_pcmin_file.adapter,
                       g_pcmin_file.storage + 4u, samples) != samples) {
        provenance_err("[pcmin-file] resampler configuration failed\n");
        free(g_pcmin_file.storage);
        memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
        return 0;
    }
    g_pcmin_file.input_samples = samples;
    g_pcmin_file.source_rate_hz = source_rate;
    g_pcmin_file.timeline = timeline;
    g_pcmin_file.start_rtc = start_rtc;
    g_pcmin_file.enabled = 1;
    const char *local = g_boot_trace_config.dsp54_pcmin_local;
    g_pcmin_file.local = local && atoi(local) != 0;
    g_a1_tch.codec_hash = 2166136261u;
    provenance_err("[pcmin-file] ready path=%s input=%zu rate=%u target=%u "
                   "format=S16LE-mono finite=1 start_rtc=%llu timeline=%d\n",
            path, samples, source_rate, DCT3_CODEC_HZ, (unsigned long long)start_rtc, timeline);
    return 1;
}

/* BTS-driven test fixtures follow the physical speech assignment. Native
 * microphone input uses the codec frame clock independently of the radio. */
/* Source selection is stable between parked frontend lifecycle boundaries.
 * The executing thread owns binding flags and the source callback thereafter. */
static int g_pcmin_any_source_active;

static void pcmin_sync_bts_tch(Mad2 *machine, uint64_t rtc_mono)
{
    /* LB4: this sync runs once per DSP tick, but its outcome can only
     * change when an enable/bound flag or any PCM readiness field
     * changes. (The installed source needs no signature entry: only
     * this sync installs/clears it, always together with a bound
     * flag.) When the full signature is unchanged, every source sync
     * below is provably a no-op (bound+ready, or disabled+unbound),
     * so skip the calls. Any change re-runs the full sync once. */
    {
        static const Mad2 *sig_machine;
        static uint32_t sig_generation, sig_config_epoch;
        static uint32_t sig_bts_generation, sig_bts_epoch;
        static int sig_file_bound, sig_fixture_bound;
        static int sig_file_en, sig_fixture_en;
        static int sig_valid, sig_locked, sig_on, sig_bts_locked;
        static int sig_frozen, sig_valid_cache;
        static uint64_t sig_source_seq, sig_transaction_seq;
        static uint16_t sig_arfcn;
        static int sig_config_frozen, sig_channel_type, sig_tn;
        static int sig_subslot, sig_tsc, sig_bsic;
        const Dct3Machine *owner = machine_from_mad2(machine);
        const GsmBtsRxAssignment *asg = &owner->cobba_rf.radio.rx_assignment;
        if (sig_valid_cache && sig_machine == machine &&
            sig_generation == asg->generation &&
            sig_config_epoch == asg->config_epoch &&
            sig_bts_generation == owner->cobba_rf.bts.assignment_generation &&
            sig_bts_epoch == owner->cobba_rf.bts.epoch &&
            sig_file_bound == g_pcmin_file.bound &&
            sig_fixture_bound == g_pcmin_fixture.bound &&
            sig_file_en == g_pcmin_file.enabled &&
            sig_fixture_en == g_pcmin_fixture.enabled &&
            sig_valid == (asg->valid != 0) &&
            sig_locked == (asg->locked != 0) &&
            sig_config_frozen == (asg->config_frozen != 0) &&
            sig_channel_type == (int)asg->channel_type &&
            sig_source_seq == asg->source_seq &&
            sig_transaction_seq == asg->transaction_seq &&
            sig_tn == (int)asg->tn && sig_subslot == (int)asg->subslot &&
            sig_tsc == (int)asg->tsc && sig_arfcn == asg->arfcn &&
            sig_bsic == (int)asg->bsic &&
            sig_on == (owner->cobba_rf.bts_on != 0) &&
            sig_bts_locked == (owner->cobba_rf.bts_locked != 0) &&
            sig_frozen == (owner->cobba_rf.bts.frozen != 0))
            return;
        sig_machine = machine;
        sig_generation = asg->generation;
        sig_config_epoch = asg->config_epoch;
        sig_bts_generation = owner->cobba_rf.bts.assignment_generation;
        sig_bts_epoch = owner->cobba_rf.bts.epoch;
        sig_file_bound = g_pcmin_file.bound;
        sig_fixture_bound = g_pcmin_fixture.bound;
        sig_file_en = g_pcmin_file.enabled;
        sig_fixture_en = g_pcmin_fixture.enabled;
        sig_valid = asg->valid != 0;
        sig_locked = asg->locked != 0;
        sig_config_frozen = asg->config_frozen != 0;
        sig_channel_type = (int)asg->channel_type;
        sig_source_seq = asg->source_seq;
        sig_transaction_seq = asg->transaction_seq;
        sig_tn = (int)asg->tn;
        sig_subslot = (int)asg->subslot;
        sig_tsc = (int)asg->tsc;
        sig_arfcn = asg->arfcn;
        sig_bsic = (int)asg->bsic;
        sig_on = owner->cobba_rf.bts_on != 0;
        sig_bts_locked = owner->cobba_rf.bts_locked != 0;
        sig_frozen = owner->cobba_rf.bts.frozen != 0;
        sig_valid_cache = 1;
    }
    /* LB1: a disabled source with nothing bound is a no-op in the
     * sync (its only disabled-path effect is unbinding); skip the
     * call entirely on this per-tick path. */
    if (g_pcmin_file.enabled || g_pcmin_file.bound)
        gsm_live_peer_pcm_sync_named_at(
            machine, g_pcmin_file.enabled, &g_pcmin_file.bound,
            pcmin_file_bind_init, pcmin_file_source, "pcmin-file", rtc_mono);
    if (g_pcmin_fixture.enabled || g_pcmin_fixture.bound)
        gsm_live_peer_pcm_sync_named_at(
            machine, g_pcmin_fixture.enabled, &g_pcmin_fixture.bound,
            pcmin_fixture_init, pcmin_fixture_source, "pcmin-fixture", rtc_mono);
}

static void a1_tch_frame_consume(Mad2 *m,
                                 const GsmBtsTchFsUlFrame *frame)
{
    if (!frame)
        return;
    if (!g_a1_tch.codec_hash)
        g_a1_tch.codec_hash = 2166136261u;
    if (!g_a1_tch.decoded) {
        g_a1_tch.first_source_generation = frame->source_generation;
        g_a1_tch.first_burst_fn = frame->burst_fn[0];
    }
    ++g_a1_tch.decoded;
    g_a1_tch.last_source_generation = frame->source_generation;
    g_a1_tch.last_burst_fn = frame->burst_fn[GSM_TCH_FS_BURSTS - 1u];
    g_a1_tch.bit_errors += frame->decode.bit_errors;
    g_a1_tch.tail_errors += frame->decode.tail_errors;
    g_a1_tch.crc_errors += frame->decode.crc_errors;
    if (memcmp(frame->codec, gsm_tch_fs_silence_frame,
               sizeof frame->codec) != 0)
        ++g_a1_tch.non_silence;
    for (unsigned i = 0; i < sizeof frame->codec; ++i) {
        g_a1_tch.codec_hash ^= frame->codec[i];
        g_a1_tch.codec_hash *= 16777619u;
    }

    /* The observer ring is the sole dequeue owner.  A live-peer echo may
     * therefore receive this already-dequeued, RF-decoded GSM-FR frame here;
     * the TCH filler only re-encodes these exact codec bytes and never drains
     * the ring a second time. */
    if (m) {
        Dct3Machine *machine = machine_from_mad2(m);
        uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
        uint32_t group;

        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(machine ? &(machine->cobba_rf) : NULL);
        if (machine && gsm_radio_tch_audio_echo_accept(
                &machine->cobba_rf.radio, frame, codec, &group) &&
            cobba_rf_tchfill_set_codec_frame(
                &cobba_owner2, codec, frame->tsc))
            gsm_radio_tch_audio_mark_group(&machine->cobba_rf.radio, group);
    }

    /* The deterministic fixture's controlled return stays entirely in the
     * radio codec domain: BTS-decoded GSM-FR parameters are channel-coded
     * again and presented by the existing physical DL TCH bearer. */
    if (g_pcmin_fixture.enabled && g_pcmin_fixture.bound &&
        g_a1_return_enabled) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(machine_from_mad2(m)->cobba_rf));
        if (cobba_rf_tchfill_set_codec_frame(&cobba_owner, frame->codec, frame->tsc)) {
            if (!g_a1_tch.returned) {
                g_a1_tch.first_return_sequence = frame->seq;
                g_a1_tch.first_return_cycle = m ? m->rtc_mono : 0u;
                g_a1_tch.first_return_output_sample =
                    (uint64_t)g_pcmsink_n[1];
            }
            ++g_a1_tch.returned;
        } else {
            ++g_a1_tch.return_failed;
        }
    }
}


extern int mad2_dsp_c54x_test_snapshot_fidelity(struct Mad2* m,
                                                const void* env, size_t len);
// Driver handshake counters follow backend ownership (9A-2/F-A): HLE
// engines keep their own block; the c54x path reads its bridge context
// (NULL before the first backend init — same zeros the shared fields had).
static const DspDriverState *mach_dsp_drv(const Dct3Machine *mach) {
    const DspOps *d = machine_active_dsp(mach);
    if (d == &mad2_dsp_rom6) return &mach->mad2.rom6.drv;
    if (d == &mad2_dsp_rom4) return &mach->mad2.rom4.drv;
    if (mach->dsp_composition == DSP_COMPOSITION_C54X) {
        const Dsp54BridgeCtx *bc = (const Dsp54BridgeCtx *)mach->mad2.dsp_backend;
        if (bc) return &bc->drv;
    }
    return NULL;
}
static uint64_t mach_dsp_acks(const Dct3Machine *mach) {
    const DspDriverState *drv = mach_dsp_drv(mach);
    return drv ? drv->acks : 0u;
}
static uint64_t mach_dsp_cb_acks(const Dct3Machine *mach) {
    const DspDriverState *drv = mach_dsp_drv(mach);
    return drv ? drv->cb_acks : 0u;
}
static int mach_dsp_selftest_replied(const Dct3Machine *mach) {
    const DspDriverState *drv = mach_dsp_drv(mach);
    return drv ? (drv->selftest_replied != 0) : 0;
}

/* Phase-2 K: main() split into phase functions. Locals that cross a phase
 * boundary live here, in declaration order; setup phases assign each field
 * at its original site, in order. Phase-local variables stay function-local.
 * Zeroed by boot_trace_run_init; explicit assignments preserve every
 * initializer's position and evaluation order. */
typedef struct MixedMtSmsArmRequest {
    uint64_t cycle, step;
    uint8_t pending;
} MixedMtSmsArmRequest;

typedef struct MixedMoArmRequest {
    uint64_t cycle, step;
    uint8_t pending;
} MixedMoArmRequest;

typedef struct MixedP1ProvisionRequest {
    uint64_t cycle, step;
    uint8_t pending;
} MixedP1ProvisionRequest;

typedef struct MixedMoSmsArmRequest {
    uint64_t cycle, step;
    SubscriberRegistration state;
    uint8_t serving;
    uint8_t pending;
} MixedMoSmsArmRequest;

#include "boot_trace_power.h"

typedef struct BootTraceRun {
    Mu4Native *mu4;
#ifndef DCT3_RELEASE
    FlasherPort *flasher;
#endif
    ModelProfile board;
    Dsp54ImageRequest board_image;
    int board_modeled;
    int fubu;
    const char * path;  /* main @1688 */
    long budget;  /* main @1689 */
    BootTraceRfCellDbmChange rf_cell_dbm_changes[BOOT_TRACE_RF_CELL_DBM_MAX];
    size_t rf_cell_dbm_count;
    size_t rf_cell_dbm_next;
    uint64_t rf_bts_phase_cycle;
    uint32_t rf_bts_phase_qs;
    bool rf_bts_phase_pending;
    uint64_t rx_conjugate_after_cycle;
    uint64_t rx_conjugate_until_cycle;
    int rx_conjugate_pending;
    int gui_on;  /* main @1693 */
    uint64_t gui_quit_at;  /* main @1696 */
    int gui_quit_requested;  /* main @1700 */
    DCT3Core * c;  /* main @1711 */
    const ModelProfile * prof;  /* main @1720 */
    Harness h;  /* main @1735 */
    ObservationRequest obs_req;  /* W2: resolved once at composition; no producer reads env per step */
    Rom6IdentityReport rom6_identity;
    uint8_t rom6_identity_resolved;
    uint8_t rom6_identity_cobba_available;
    int gsm_live_peer_enabled;  /* main @1749 */
    GsmLivePeer gsm_live_peer;  /* main @1751 */
    RlpPeer csd_rlp;
    PppPeer csd_ppp;
    uint32_t csd_generation;
    uint64_t csd_last_uplink;
    uint8_t roller_phase;
    GsmLinkWorker link_worker;  /* internet handset link (opt-in GSM_LINK) */
    int link_worker_up;
    int link_reg_state;       /* last published registration readiness */
    uint64_t link_machine_epoch;
    GsmLivePeerConfig gsm_live_peer_cfg;  /* main @1752 */
    GsmLivePeerRadioPort gsm_live_peer_ports;  /* main @1753 */
    char gsm_live_peer_imsi[GSM_LIVE_PEER_IMSI_MAX+1u];  /* main @1754 */
    char gsm_live_peer_smsc[GSM_LIVE_PEER_NUMBER_MAX+2u];  /* main @1755 */
    int gsm_live_peer_initialized;  /* main @1756 */
    GsmLivePeerScript gsm_live_peer_script;  /* main @1757 */
    /* F4b: set when the domain service hook owns the live peer
     * (functional consumption on the tick thread; main only submits
     * requests and formats reports). */
    int gsm_live_peer_domain_owned;
    int pcm_input_domain_owned;
    BootTraceSyncStats *sync_stats;
    /* F4b: GUI actions cross main->worker as queued requests
     * (SPSC: main publishes tail, worker consumes head). */
    GsmLivePeerGuiQueue lp_gui_queue;
    /* Exclusive RTC bound from the last call service. Zero forces a poll. */
    uint64_t call_quiet_until;
    bool quiet_peer;
    SimHost sim_host;
    const char * snapshot_in_path;  /* main @1769 */
    GsmMixedChain gsm_mixed_chain;  /* main @1810 */
    int gsm_mixed_chain_enabled;  /* main @1812 */
    GsmCallP1Adapter gsm_p1;  /* main @1824 */
    char gsm_p1_imsi[16];  /* main @1826 */
    int gsm_p1_enabled;  /* main @1827 */
    unsigned gsm_p1_target;  /* main @1830 */
    uint64_t gsm_p1_after;  /* main @1833 */
    uint64_t gsm_p1_rearm_idle_steps;  /* main @1835 */
    int gsm_p1_provisioned;  /* main @1852 */
    int gsm_p1_audio_seen;  /* main @1853 */
    unsigned gsm_p1_cycle;  /* main @1854 */
    int gsm_p1_release_seen;  /* main @1855 */
    int gsm_p1_verdict_done;  /* main @1856 */
    int gsm_p1_rearm_dwell_pending;  /* main @1857 */
    uint64_t gsm_p1_rearm_due_step;  /* main @1858 */
    uint64_t gsm_p1_previous_source;  /* main @1859 */
    uint32_t gsm_p1_previous_assignment_generation;  /* main @1860 */
    uint32_t gsm_p1_previous_native_config_epoch;  /* main @1861 */
    GsmCallStage gsm_p1_last_stage;  /* main @1862 */
    GsmCallReason gsm_p1_last_reason;  /* main @1863 */
    int gsm_p1_service_unavailable;  /* main @1864 */
    uint8_t gsm_p1_last_serving;  /* main @1865 */
    int gsm_p1_last_wait_mask;  /* main @1866 */
    GsmMoCallP1Adapter gsm_mo;  /* main @1882 */
    char gsm_mo_called_expected_buf[21];  /* main @1897 */
    const char * gsm_mo_called_expected;  /* main @1899 */
    int gsm_mo_enabled;  /* main @1900 */
    int gsm_mo_network_clear;  /* main @1907 */
    uint64_t gsm_mo_after;  /* main @1910 */
    unsigned gsm_mo_alert_frames;  /* main @1912 */
    unsigned gsm_mo_target;  /* main @1914 */
    uint64_t gsm_mo_rearm_idle_steps;  /* main @1917 */
    int gsm_mo_armed;  /* main @1930 */
    int gsm_mo_verdict_done;  /* main @1931 */
    int gsm_mo_cycle_pass;  /* main @1932 */
    int gsm_mo_release_seen;  /* main @1933 */
    int gsm_mo_rearm_dwell_pending;  /* main @1934 */
    uint64_t gsm_mo_rearm_due_step;  /* main @1935 */
    uint64_t gsm_mo_wcrd_guard_stamp;  /* main @1936 */
    unsigned gsm_mo_wcrd_guard_seq;  /* main @1937 */
    unsigned gsm_mo_cycle;  /* main @1938 */
    uint64_t gsm_mo_previous_source;  /* main @1939 */
    uint32_t gsm_mo_previous_assignment_generation;  /* main @1940 */
    uint32_t gsm_mo_previous_native_config_epoch;  /* main @1941 */
    int gsm_mo_last_wait_mask;  /* main @1942 */
    int gsm_mo_ring_started;  /* main @1943 */
    int gsm_mo_ring_stopped;  /* main @1944 */
    int gsm_mo_network_clear_requested;  /* main @1945 */
    GsmMoCallState gsm_mo_last_state;  /* main @1946 */
    int gsm_sms_loopback_enabled;  /* main @1968 */
    uint64_t gsm_sms_loopback_delay_frames;  /* main @1970 */
    GsmSmsLoopback gsm_sms_loopback;  /* main @1973 */
    int gsm_sms_loopback_failed;  /* main @1974 */
    int gsm_sms_loopback_verdict_done;  /* main @1975 */
    uint64_t gsm_sms_loopback_mo_p1_sequence;  /* main @1976 */
    uint64_t gsm_sms_loopback_mo_native_sequence;  /* main @1977 */
    uint64_t gsm_sms_loopback_mo_source_sequence;  /* main @1978 */
    GsmMoSmsAdapter gsm_mo_sms;  /* main @2001 */
    GsmMoSmsConfig gsm_mo_sms_cfg;  /* main @2003 */
    const char *gsm_mo_sms_fixture_text;
    uint64_t gsm_mo_sms_after;  /* main @2009 */
    int gsm_mo_sms_enabled;  /* main @2011 */
    int gsm_mo_sms_armed;  /* main @2014 */
    int gsm_mo_sms_arm_failed;  /* main @2015 */
    int gsm_mo_sms_verdict_done;  /* main @2016 */
    int gsm_mo_sms_link_reported;  /* main @2017 */
    int gsm_mo_sms_release_reported;  /* main @2018 */
    int gsm_mo_sms_payload_checked;  /* main @2019 */
    int gsm_mo_sms_payload_ok;  /* main @2020 */
    int gsm_mo_sms_verdict_pass;  /* main @2021 */
    int gsm_mo_sms_retired;  /* main @2022 */
    int gsm_mo_sms_disc_ledger_seen;  /* main @2023 */
    int gsm_mo_sms_disc_ledger_lost;  /* main @2024 */
    int gsm_mo_sms_last_wait_mask;  /* main @2025 */
    int gsm_mo_sms_release_wait_mask;  /* main @2026 */
    int gsm_mo_sms_editor_last;  /* main @2029 */
    int mixed_mo_sms_domain_owned;
    NativeReportQueue mixed_native_reports;
    MixedMoSmsArmRequest mixed_mo_sms_arm;
    int mixed_p1_domain_owned;
    MixedP1ProvisionRequest mixed_p1_arm;
    int mixed_mo_domain_owned;
    MixedMoArmRequest mixed_mo_arm;
    int mixed_mt_sms_domain_owned;
    MixedMtSmsArmRequest mixed_mt_sms_arm;
    /* LA5: per-leg completion mirrors. The worker sets these when it
     * observes the release/complete predicate; main gates the release
     * blocks and the chain handoff on them plus a one-shot snapshot
     * sync instead of a per-step legacy barrier. */
    int mixed_mo_sms_complete;
    int mixed_p1_complete;
    int mixed_mo_complete;
    int mixed_mt_sms_complete;
    unsigned gsm_mixed_update_floor;  /* main @2030 */
    int gsm_mixed_mt_ef_sms_seen;  /* main @2031 */
    int gsm_mixed_mt_ef_sms_unread;  /* main @2032 */
    int gsm_mixed_mt_ef_sms_payload;  /* main @2033 */
    int gsm_mixed_mt_ui_envelope_seen;  /* main @2034 */
    int gsm_mixed_mo_ef_smss_seen;  /* main @2035 */
    int gsm_mixed_mo_ui_result_seen;  /* main @2036 */
    int gsm_mixed_mo_sms_c_exit_count;  /* main @2037 */
    int gsm_mixed_mo_sms_home_origin_seen;  /* main @2038 */
    int gsm_mixed_mo_sms_clean_start;  /* main @2041 */
    int gsm_mixed_mo2_c_exit_count;  /* main @2039 */
    int gsm_mixed_mo2_home_seen;  /* main @2040 */
    int gsm_mixed_mo_editor_seen;  /* main @2041 */
    unsigned gsm_mixed_update_seen;  /* main @2042 */
    int gsm_mixed_runtime_fault;  /* main @2043 */
    GsmMtSmsAdapter gsm_mt_sms;  /* main @2123 */
    GsmMtSmsConfig gsm_mt_sms_cfg;  /* main @2125 */
    uint8_t gsm_mt_sms_ud[160];  /* main @2126 */
    char gsm_mt_sms_imsi[16];  /* main @2127 */
    char gsm_mt_sms_from[32];  /* main @2128 */
    char gsm_mt_sms_smsc[32];  /* main @2129 */
    uint64_t gsm_mt_sms_after;  /* main @2130 */
    int gsm_mt_sms_enabled;  /* main @2131 */
    int gsm_mt_sms_armed;  /* main @2132 */
    int gsm_mt_sms_arm_failed;  /* main @2133 */
    int gsm_mt_sms_verdict_done;  /* main @2134 */
    int gsm_mt_sms_verdict_pass;  /* main @2135 */
    int gsm_mt_sms_link_reported;  /* main @2136 */
    int gsm_mt_sms_release_reported;  /* main @2137 */
    int gsm_mt_sms_last_wait_mask;  /* main @2138 */
    /* LA1: MT SMS domain ownership (worker service; main queues and
     * reads the status mirror only). */
    int mt_sms_domain_owned;
    int mt_sms_arm_requested;
    struct {
        int pending;
        uint64_t step;
        int timeline, locked, frozen;
        unsigned serving;
        uint64_t master_cycle;
        char imsi[16];
    } mt_sms_arm_req;
    NativeD2mReport mt_sms_native_q[64];
    unsigned mt_sms_native_head, mt_sms_native_tail;
    int mt_sms_native_overflow;
    int mt_sms_mirror_state;
    int mt_sms_mirror_complete;
    int gsm_mt_sms_release_wait_mask;  /* main @2139 */
    int gsm_mt_sms_imsi_overridden;  /* main @2150 */
    GsmMoAutoArm gsm_mo_auto_policy;  /* main @2289 */
    GsmMoAutoArm gsm_mo_sms_auto_policy;  /* main @2290 */
    int gsm_mo_knobs_present;  /* main @2291 */
    int gsm_mo_other_harness;  /* main @2296 */
    int gsm_mo_auto_disabled;  /* main @2307 */
    int gsm_mo_auto;  /* main @2316 */
    int gsm_mo_sms_auto;  /* main @2317 */
    BootPowerEvents power_events;
    const char * verbose_env;  /* main @2373 */
    const char * ccverbose_env;  /* main @2373 */
    int verbose_all;  /* main @2390 */
    long steps;  /* main @2452 */
    uint64_t gui_next_frame_cyc;  /* main @2456 */
    long SPIN_LIMIT;  /* main @2461 */
    long irqinj_period;  /* main @2468 */
    unsigned irqinj_mask;  /* main @2468 */
    long irqinj_after;  /* main @2468 */
    const char * reason;  /* main @2478 */
    uint32_t watch;  /* main @2479 */
    int watch_hits;  /* main @2480 */
    long wt_n;  /* main @2484 */
    struct { uint32_t lr,r0,r1,r2,r5,r6; long step; } * wt_ring;  /* main @2485 */
    long wt_w;  /* main @2486 */
    uint32_t poke_addr[64];  /* main @2495 */
    uint8_t poke_val[64];  /* main @2495 */
    int poke_n;  /* main @2495 */
    int getstr_enabled;  /* main @2566 */
    long getstr_cap;  /* main @2568 */
    long watch_max;  /* main @2570 */
    uint32_t call_fn;  /* main @2578 */
    uint32_t call_r[4];  /* main @2579 */
    long call_after;  /* main @2585 */
    long call_steps;  /* main @2586 */
    long call_n;  /* main @2590 */
    long call_every;  /* main @2591 */
    long call_count;  /* main @2592 */
    long call_fire_step;  /* main @2592 */
    int call_fired;  /* main @2593 */
    uint32_t call_r0list[32];  /* main @2596 */
    int call_r0n;  /* main @2596 */
    uint32_t call_fnlist[32];  /* main @2609 */
    int call_fnn;  /* main @2609 */
    long edge_n;  /* main @2623 */
    struct { uint32_t from, to, lr; } * edges;  /* main @2628 */
    uint32_t prev_pc;  /* main @2629 */
    long edge_w;  /* main @2629 */
    long edge_from;  /* main @2630 */
    long edge_to;  /* main @2631 */
    uint32_t ramw;  /* main @2634 */
    uint32_t ramw_len;  /* main @2635 */
    uint8_t ramw_prevb[256];  /* main @2637 */
    int ramw_hits;  /* main @2639 */
    int ramw_cap;  /* main @2640 */
    long ramw_from;  /* main @2641 */
    const char * ramdump_path;  /* main @2646 */
    long ramdump_at;  /* main @2647 */
    uint32_t ramdump_pc;  /* main @2648 */
    uint32_t ramdump_watch;  /* main @2649 */
    long ramdump_after;  /* main @2650 */
    int ramdump_stop;  /* main @2651 */
    int ramdump_done;  /* main @2652 */
    uint8_t ramdump_watch_pv;  /* main @2653 */
    long poke_after;  /* main @2668 */
    uint64_t key_release;  /* main @2674 */
    int key_released;  /* main @2676 */
    uint64_t key_press;  /* main @2682 */
    uint64_t key_press_dur;  /* main @2690 */
    int kp_col;  /* main @2693 */
    int kp_row;  /* main @2693 */
    int key_up;  /* main @2696 */
    int key_down;  /* main @2696 */
    uint64_t slide_open_at;  /* main @2721 */
    uint64_t slide_close_at;  /* main @2723 */
    int slide_closed;  /* main @2725 */
    int slide_opened;  /* main @2725 */
    ProvenanceConfig prov_cfg;  /* main @2736 */
    ProvenanceTimeline replay_tl;  /* main @2738 */
    ProvenanceTimelineGates replay_gates;  /* main @2746 */
    unsigned trace;  /* main @2840 */
    uint32_t TGATE;  /* main @2848 */
    uint8_t tr_verdict;  /* main @2849 */
    uint8_t tr_uploaded;  /* main @2850 */
    uint8_t tr_gate;  /* main @2851 */
    uint64_t tr_acks;  /* main @2852 */
    uint64_t tr_cbacks;  /* main @2852 */
    int tr_irq4;  /* main @2853 */
    int tr_selftest;  /* main @2853 */
    uint16_t tr_mdtail;  /* main @2853 */
    long irq2trace;  /* main @2857 */
    long irq2trace_after;  /* main @2858 */
    long irq2trace_left;  /* main @2859 */
    int irq2_seen;  /* main @2859 */
    uint32_t tracefrom;  /* main @2862 */
    long traceafter;  /* main @2863 */
    long tracen;  /* main @2864 */
    int trace_seen;  /* main @2865 */
    ProvenanceCheckpoint replay_ck;  /* main @2880 */
    HarnessConfig hc;  /* main @2899 */
    void (*audio_sink)(Mad2*, int, int16_t);  /* frontend-owned HAL binding */
    FbusBridge *fbus;
    uint64_t fbus_poll;
    int mbus_fd;  /* main @2971 */
    RegistrationRun reg_run;      /* R0 census join: handset + BTS + reset ledger */
    int reg_run_bound;            /* source bound from the resolved profile */
    uint64_t reg_source_epoch;    /* bumps on every profile/source boundary */
    uint64_t reg_last_reset_total;/* last diag.reset_total recorded in the ledger */
} BootTraceRun;

#ifndef DCT3_RELEASE
/* Internet handset-link composition (opt-in GSM_LINK; disabled by
 * default and inert when misconfigured).  Credentials arrive by file
 * path, never CLI/env plaintext; the relay answers get routed through
 * the harness intake by the peer poll below. */
static GsmLinkWorker *g_boot_link_worker;
static GsmLinkEndpoint *g_boot_link_endpoint;

static void boot_trace_link_down(void)
{
    if (g_boot_link_worker) {
        /* End-of-run link census: control records and voice datagrams in
         * both directions, plus drops.  Payload, credentials and tokens
         * never appear here (see GsmLinkAgentCounters).  The stop join
         * is the happens-before edge that makes the census read safe:
         * the worker thread owns the counters while started. */
        const GsmLinkAgentCounters *c;

        gsm_link_worker_stop(g_boot_link_worker);
        c = gsm_link_worker_counters(g_boot_link_worker);
        provenance_out("[gsm-link] down tx_rec=%llu rx_rec=%llu "
                       "tx_dgram=%llu rx_dgram=%llu rx_drop=%llu "
                       "reconnects=%llu dl_req=%u dl_cons=%u dl_stale=%u "
                       "dl_depth=%u dl_drop=%u\n",
                       (unsigned long long)c->tx_records,
                       (unsigned long long)c->rx_records,
                       (unsigned long long)c->tx_datagrams,
                       (unsigned long long)c->rx_datagrams,
                       (unsigned long long)(c->rx_malformed_dropped +
                                            c->rx_stale_dropped +
                                            c->rx_datagram_dropped),
                       (unsigned long long)c->reconnects,
                       gsm_link_dl_requests(g_boot_link_endpoint),
                       gsm_link_dl_consumed(g_boot_link_endpoint),
                       gsm_link_dl_stale(g_boot_link_endpoint),
                       gsm_link_dl_depth(g_boot_link_endpoint),
                       gsm_link_dl_dropped(g_boot_link_endpoint));
        gsm_link_worker_shutdown(g_boot_link_worker);
        g_boot_link_worker = NULL;
        g_boot_link_endpoint = NULL;
    }
}

/* Lifecycle barrier only: both peer owners must be stopped before rebuilding
 * its nonserialized endpoint. The durable SMS journal remains on disk. */
static void boot_trace_link_suspend(BootTraceRun *run)
{
    if (!run || !run->link_worker_up) return;
    boot_trace_link_down();
    run->link_worker_up = 0;
    run->link_reg_state = 0;
    run->link_machine_epoch = 0;
}

/* Internet-leg milestone observer: logs the harness/service-boundary
 * edges (MO ORIGINATE queued, MT alerting observed, leg connected,
 * leg disconnected) to the provenance log.  Notify-only callbacks;
 * decide_* stay NULL so admission policy is unchanged. */
static void boot_trace_link_notify_originate(void *ctx, const char *destination)
{
    (void)ctx;
    provenance_out("[gsm-link] mo-originate queued digits=%s\n",
                   destination && *destination ? destination : "(none)");
}

static void boot_trace_link_notify_alerting(void *ctx)
{
    (void)ctx;
    provenance_out("[gsm-link] mt-alerting observed\n");
}

static void boot_trace_link_notify_connected(void *ctx)
{
    (void)ctx;
    provenance_out("[gsm-link] leg connected\n");
}

static void boot_trace_link_notify_disconnected(void *ctx, int leg_is_mo,
                                                int origin, int gsm_cause)
{
    (void)ctx;
    provenance_out("[gsm-link] leg disconnected mo=%d origin=%d cause=%d\n",
                   leg_is_mo, origin, gsm_cause);
}

static void boot_trace_link_notify_network_clear(void *ctx, int leg, int origin, int cause)
{
    (void)ctx;
    provenance_out("[gsm-link] network clear mo=%d origin=%d cause=%d\n", leg, origin, cause);
}

static void boot_trace_link_init(BootTraceRun *run)
{
    GsmLinkOwnerConfig cfg;
    const char *error=NULL;
    if (!run || !run->gsm_live_peer_initialized || run->link_worker_up) return;
    int enabled=boot_link_configure(&g_boot_trace_config,&cfg,&error);
    if (enabled<=0) {
        if (enabled<0) provenance_err("[gsm-link] %s\n",error);
        return;
    }
    /* Bind (and reset) the endpoint BEFORE starting the worker: the
     * reset requires quiescence, and the pump thread starts touching
     * the queues on launch. */
    gsm_live_peer_link_bind(&run->gsm_live_peer, 1);
    if (!boot_link_bind_sms(&run->gsm_live_peer,&cfg,&error)) {
        provenance_err("[gsm-link] %s\n",error);
        return;
    }
    {
        /* The network worker owns the owner bundle (agent + QUIC) on
         * its own thread; the MCU loop below only drains arrivals. */
        GsmLinkWorkerConfig wcfg;

        memset(&wcfg, 0, sizeof wcfg);
        wcfg.owner = cfg;
        if (gsm_link_worker_start(&run->link_worker, &wcfg,
                                  &run->gsm_live_peer.link_endpoint) != 0) {
            provenance_err("[gsm-link] worker start failed (bad host/port/storage?)\n");
            gsm_link_sms_port_bind(&run->gsm_live_peer.link_endpoint.sms,0u,NULL);
            return;
        }
    }
    /* The agent holds REGISTER until the peer owner observes LU accept
     * at its control boundary. */
    run->link_reg_state = 0;
    run->link_machine_epoch = cfg.machine_epoch;
    run->link_worker_up = 1;
    g_boot_link_worker = &run->link_worker;
    g_boot_link_endpoint = &run->gsm_live_peer.link_endpoint;
    atexit(boot_trace_link_down);
    run->gsm_live_peer.service_ops.notify_mo_originate =
        boot_trace_link_notify_originate;
    run->gsm_live_peer.service_ops.notify_mt_alerting =
        boot_trace_link_notify_alerting;
    run->gsm_live_peer.service_ops.notify_connected =
        boot_trace_link_notify_connected;
    run->gsm_live_peer.service_ops.notify_disconnected =
        boot_trace_link_notify_disconnected;
    run->gsm_live_peer.service_ops.notify_network_clear = boot_trace_link_notify_network_clear;
    run->gsm_live_peer.service_ops.ctx = NULL;
    /* Faithful answering: internet MT legs run the real adapter and
     * wait for the handset answer key; nothing auto-connects. */
    run->gsm_live_peer.service_ops.answer_policy =
        GSM_LINK_ANSWER_MANUAL;
    provenance_out("[gsm-link] enabled to %s:%u as %s sms=%d\n",cfg.quic.host,
                   (unsigned)cfg.quic.port,cfg.device_id,!!cfg.sms_storage.database_path);
}

/* from_net intake drain at a control boundary.  The network worker
 * thread owns the owner (agent + QUIC) pump — including its wall-clock
 * reads — so this side only routes arrived records through the
 * harness intake on the peer's execution owner.  Call only where the
 * caller owns the peer: the main loop (legacy mode) or the domain
 * service (F4b mode).  Bounded and lock-free, so W64 tick-admission
 * scheduling is unchanged. */
static void boot_trace_link_drain(BootTraceRun *run)
{
    if (!run || !run->link_worker_up)
        return;
    if (gsm_live_peer_link_drain(&run->gsm_live_peer))
        run->call_quiet_until = 0;
    const GsmBtsState *bts = &run->h.mach.cobba_rf.bts;
    int ready = gsm_bts_lu_accept_current(&bts->lu_accept, bts->epoch);
    if (ready != run->link_reg_state) {
        run->call_quiet_until = 0;
        run->link_reg_state = ready;
        gsm_link_worker_set_registration(&run->link_worker, ready,
                                         run->link_machine_epoch);
        provenance_out("[gsm-link] registration %s (BTS-observed)\n",
                       ready ? "ready" : "lost");
    }
}
#endif


/* T6: main-thread consumer for worker-produced codec PCM. Owns the
 * codec latch, buzzer mix and sink delivery for queued samples, in
 * timestamp order, exactly where the legacy worker-side capture used
 * to perform them under the grant rendezvous. */
static void boot_trace_codec_pcm_consume(void *opaque, Dct3Machine *mach,
                                         uint64_t sample_cycle,
                                         uint32_t sample_rate_hz,
                                         int16_t sample)
{
    BootTraceRun *run = opaque;
    if (mach && run && run->audio_sink)
        emu_audio_mix_codec_frame(&mach->mad2, sample_cycle, sample_rate_hz, sample);
}

static void boot_trace_mo_sms_native(BootTraceRun *run,
                                     const NativeD2mReport *native_report)
{
    int native_accepted = gsm_mo_sms_adapter_service_native(
        &run->gsm_mo_sms, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-mo-sms] native_d2m seq=%llu op=%02X len=%u "
               "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->fn, native_accepted,
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
               run->gsm_mo_sms.assignment_generation,
               run->gsm_mo_sms.config_epoch,
               run->gsm_mo_sms.native_config_epoch,
               run->gsm_mo_sms.last_tx_provenance);
        gsm_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
    }
}

static void boot_trace_mo_sms_arm(BootTraceRun *run, GsmMixedLeg gsm_mixed_active_leg,
                                  const MixedMoSmsArmRequest *request)
{
    if (gsm_mo_sms_adapter_arm(&run->gsm_mo_sms)) {
            gsm_mo_auto_arm_armed(&run->gsm_mo_sms_auto_policy);
            gsm_mo_auto_arm_rearmed(&run->gsm_mo_sms_auto_policy);
            run->gsm_mo_sms_armed = 1;
            if (run->gsm_mixed_chain_enabled &&
                gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg) &&
                !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MIXED_MO_SMS_ARM_OWNER_REJECTED });
                gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                     GSM_MIXED_REASON_LEG_ORDER);
            }
        provenance_out("[gsm-mo-sms] armed step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X master_cycle=%llu state=%s",
               (unsigned long long)request->step, request->state.bts_timeline,
               request->state.bts_locked, request->state.bts_cfg_frozen, request->serving,
               (unsigned long long)request->state.master_cycle,
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state));
        gsm_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
    } else {
        /* A dead auto adapter must not keep draining the shared
         * P1 stream (it would starve a later call's RACH). */
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MO_SMS_ARM_REJECTED,
            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
            .mo_sms = &run->gsm_mo_sms, .mo_sms_diag = gsm_mo_sms_diag,
            .arm_failed = &run->gsm_mo_sms_arm_failed, .done = &run->gsm_mo_sms_verdict_done,
            .enabled = run->gsm_mo_sms_auto ? &run->gsm_mo_sms_enabled : NULL });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_ARM_REJECTED,
                .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
        }
    }
}

static void boot_trace_mo_sms_events(BootTraceRun *run)
{
    CobbaRfP1Event sms_event;
    unsigned sms_budget = 16u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
    while (sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner2, &sms_event) > 0) {
        if (run->gsm_mixed_chain_enabled &&
            !gsm_mixed_chain_route_p1(&run->gsm_mixed_chain, &sms_event))
            continue;
        enum gsm_mo_sms_adapter_state before = run->gsm_mo_sms.state;
        uint8_t expected_ul_valid = run->gsm_mo_sms.expected_ul_valid;
        uint32_t expected_ul_fn = run->gsm_mo_sms.expected_ul_fn;
        int expected_ul_opportunity = expected_ul_valid &&
            sms_event.type == COBBA_RF_P1_UL_BLOCK &&
            sms_event.block_fn == expected_ul_fn;
        int accepted = gsm_mo_sms_adapter_service_event(&run->gsm_mo_sms,
                                                         &sms_event);
        if (accepted > 0 || before != run->gsm_mo_sms.state ||
            expected_ul_opportunity) {
            provenance_out("[gsm-mo-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                   "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                   (unsigned long long)sms_event.sequence,
                   (unsigned)sms_event.type, sms_event.block_fn,
                   sms_event.delivery_fn, accepted,
                   gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                   run->gsm_mo_sms.assignment_generation,
                   run->gsm_mo_sms.config_epoch,
                   run->gsm_mo_sms.native_config_epoch,
                   run->gsm_mo_sms.last_tx_provenance);
            gsm_mo_sms_diag(&run->gsm_mo_sms);
            provenance_out("\n");
        }
        if (expected_ul_opportunity)
            gsm_mo_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                        accepted);
        if (!run->gsm_mo_sms_disc_ledger_seen && accepted > 0 &&
            run->gsm_mo_sms.state ==
                GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY) {
            CobbaRfContractState cs;
            GsmBtsSdcchDl sdcch;
            uint64_t now_qs;
            long long lead_qs;
            memset(&cs, 0, sizeof cs);
            memset(&sdcch, 0, sizeof sdcch);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_peek_state(&cobba_owner3, &cs);
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            cobba_rf_sdcch_dl_ledger(&cobba_owner4, &sdcch);
            now_qs = cs.master_qs + (uint64_t)cs.bts_phase_qs;
            lead_qs = sdcch.block_start_qs >= now_qs
                ? (long long)(sdcch.block_start_qs - now_qs)
                : -(long long)(now_qs - sdcch.block_start_qs);
            provenance_out("[gsm-mo-sms] disc-ua-admitted master_qs=%llu "
                   "phase_qs=%u now_qs=%llu block_fn=%u "
                   "start_qs=%llu end_qs=%llu lead_qs=%lld "
                   "pending=%u air=%u invalidated=%u\n",
                   (unsigned long long)cs.master_qs,
                   cs.bts_phase_qs,
                   (unsigned long long)now_qs,
                   sdcch.block_fn,
                   (unsigned long long)sdcch.block_start_qs,
                   (unsigned long long)sdcch.block_end_qs,
                   lead_qs,
                   sdcch.pending, sdcch.air_pending,
                   sdcch.invalidated);
            run->gsm_mo_sms_disc_ledger_seen = 1;
        }
    }
    {
        enum gsm_mo_sms_adapter_state before = run->gsm_mo_sms.state;
        int progressed = gsm_mo_sms_adapter_poll(&run->gsm_mo_sms);
        if (progressed > 0 || before != run->gsm_mo_sms.state) {
            provenance_out("[gsm-mo-sms] poll progressed=%d state=%s "
                   "tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                   progressed,
                   gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                   run->gsm_mo_sms.assignment_generation,
                   run->gsm_mo_sms.config_epoch,
                   run->gsm_mo_sms.native_config_epoch,
                   (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                   run->gsm_mo_sms.last_tx_provenance);
            gsm_mo_sms_diag(&run->gsm_mo_sms);
            provenance_out("\n");
        }
    }
    if (run->gsm_mo_sms_disc_ledger_seen &&
        !run->gsm_mo_sms_disc_ledger_lost &&
        run->gsm_mo_sms.state ==
            GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY) {
        GsmBtsSdcchDl sdcch;
        memset(&sdcch, 0, sizeof sdcch);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
        cobba_rf_sdcch_dl_ledger(&cobba_owner5, &sdcch);
        if (!sdcch.pending && !sdcch.air_pending &&
            sdcch.invalidated) {
            CobbaRfContractState cs;
            CobbaRfNativeChannelState native;
            GsmBtsRxAssignment assignment;
            memset(&cs, 0, sizeof cs);
            memset(&native, 0, sizeof native);
            memset(&assignment, 0, sizeof assignment);
            CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_peek_state(&cobba_owner6, &cs);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            (void)cobba_rf_bts_rx_assignment_state(&cobba_owner7, &assignment);
            provenance_out("[gsm-mo-sms] disc-ua-invalidated master_qs=%llu "
                   "phase_qs=%u native=%u/%u/%u/%u "
                   "assignment=%u/%u/%u ledger=%u/%u/%u/%u\n",
                   (unsigned long long)cs.master_qs,
                   cs.bts_phase_qs, native.valid,
                   native.generation, native.channel_type,
                   native.logical_channel, assignment.valid,
                   assignment.generation,
                   assignment.native_config_epoch,
                   sdcch.delivered, sdcch.missed,
                   sdcch.rejected, sdcch.invalidated);
            run->gsm_mo_sms_disc_ledger_lost = 1;
        }
    }
    if (!run->gsm_mo_sms_payload_checked && run->gsm_mo_sms.sms.payload_valid) {
        run->gsm_mo_sms_payload_checked = 1;
        run->gsm_mo_sms_payload_ok =
            gsm_mo_sms_submit_matches_fixture(&run->gsm_mo_sms,
                run->gsm_mo_sms_fixture_text);
        provenance_out("[gsm-mo-sms] submit-check=%s ti=%u rp_mr=%u tp_mr=%u "
               "to_digits=%u toa=%02X text_len=%u smsc_len=%u\n",
               run->gsm_mo_sms_payload_ok ? "PASS" : "FAIL",
               run->gsm_mo_sms.sms.cp_ti, run->gsm_mo_sms.sms.rp_mr,
               run->gsm_mo_sms.sms.submit.message_ref,
               run->gsm_mo_sms.sms.submit.da_digits,
               run->gsm_mo_sms.sms.submit.da_toa,
               run->gsm_mo_sms.sms.submit.ud_len,
               run->gsm_mo_sms.sms.rp.da_len);
    }
    if (!run->gsm_mo_sms_verdict_done &&
        run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_FAILED) {
        /* A dead auto adapter must not keep draining the shared
         * P1 stream (it would starve a later call's RACH). */
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MO_SMS_ADAPTER_FAILED,
            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
            .mo_sms = &run->gsm_mo_sms, .mo_sms_diag = gsm_mo_sms_diag,
            .done = &run->gsm_mo_sms_verdict_done,
            .enabled = run->gsm_mo_sms_auto ? &run->gsm_mo_sms_enabled : NULL });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_FAILED,
                .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
        }
    }
    if (!run->gsm_mo_sms_verdict_done && !run->gsm_mo_sms_link_reported &&
        gsm_mo_sms_adapter_established(&run->gsm_mo_sms)) {
        provenance_out("[gsm-mo-sms] progress physical-sapi3-link established "
               "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
               run->gsm_mo_sms.assignment_generation,
               run->gsm_mo_sms.config_epoch,
               run->gsm_mo_sms.native_config_epoch,
               (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
               run->gsm_mo_sms.last_tx_provenance);
        gsm_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
        run->gsm_mo_sms_link_reported = 1;
    }
}

static void boot_trace_p1_native(BootTraceRun *run,
                                const NativeD2mReport *native_report)
{
    int native_accepted = gsm_call_p1_service_native(
        &run->gsm_p1, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-call] native_d2m seq=%llu op=%02X len=%u "
               "head=%04X->%04X fn=%u accepted=%d stage=%s\n",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->head_before,
               native_report->head_after,
               native_report->fn, native_accepted,
               gsm_call_stage_name(run->gsm_p1.call.stage));
    }
}

static void boot_trace_p1_provision(BootTraceRun *run,
                                     const MixedP1ProvisionRequest *request)
{
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    if (!run->gsm_p1_provisioned) {
        const uint64_t completed_step = (uint64_t)run->steps + 1u;
        const uint8_t serving = gsm_p1_serving_state(run->c);
        const SubscriberRegistration cs = subscriber_registration(&run->h.mach.cobba_rf);
        const int wait_mask = cs.wait_mask;
        const int rearm_dwell = run->gsm_p1_rearm_dwell_pending &&
            completed_step < run->gsm_p1_rearm_due_step;
        /* The lower-bound gate is sampled once per completed ARM step,
         * but only state/value transitions are logged.  This keeps a
         * long registration wait readable without a per-tick storm. */
        if (wait_mask != 0 &&
            (wait_mask != run->gsm_p1_last_wait_mask ||
             serving != run->gsm_p1_last_serving)) {
            provenance_out("[gsm-call] wait after-lower-bound=%llu step=%llu "
                   "timeline=%u locked=%u frozen=%u serving=%02X "
                   "missing=%s%s%s%s\n",
                   (unsigned long long)run->gsm_p1_after,
                   (unsigned long long)request->step,
                   cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen,
                   serving,
                   !cs.bts_timeline ? "timeline " : "",
                   !cs.bts_locked ? "locked " : "",
                   !cs.bts_cfg_frozen ? "frozen " : "",
                   (wait_mask & 8) ? "serving" : "");
        }
        run->gsm_p1_last_wait_mask = wait_mask;
        run->gsm_p1_last_serving = serving;
        if (!rearm_dwell && wait_mask == 0) {
            if (gsm_call_p1_provision(&run->gsm_p1, run->gsm_p1_imsi)) {
                run->gsm_p1_provisioned = 1;
                if (run->gsm_mixed_chain_enabled &&
                    gsm_mixed_leg_is_mt_call(gsm_mixed_active_leg) &&
                    !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MIXED_MT_CALL_ARM_OWNER_REJECTED,
                        .enabled = &run->gsm_p1_enabled });
                    gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                }
                run->gsm_p1_rearm_dwell_pending = 0;
                run->gsm_p1_rearm_due_step = 0;
                if (!run->gsm_p1_cycle) run->gsm_p1_cycle = 1u;
                provenance_out("[gsm-call] provisioned cycle=%u stage=%s step=%llu timeline=%u locked=%u frozen=%u "
                       "serving=%02X seq=%llu\n",
                       run->gsm_p1_cycle,
                       gsm_call_stage_name(run->gsm_p1.call.stage),
                       (unsigned long long)request->step, cs.bts_timeline,
                       cs.bts_locked,
                       cs.bts_cfg_frozen, serving,
                       (unsigned long long)cs.master_cycle);
                run->gsm_p1_last_stage = run->gsm_p1.call.stage;
                run->gsm_p1_last_reason = run->gsm_p1.call.reason;
            } else {
                provenance_out("[gsm-call] provision rejected imsi=%s timeline=%u locked=%u frozen=%u\n",
                       run->gsm_p1_imsi, cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen);
                run->gsm_p1_enabled = 0;
            }
        }
    }
}

static void boot_trace_p1_events(BootTraceRun *run)
{
    if (run->gsm_p1_provisioned) {
        int accepted = gsm_call_p1_service_from_cobba(&run->gsm_p1, 16);
        if (accepted < 0 && !run->gsm_p1_service_unavailable) {
            provenance_out("[gsm-call] service transition=unavailable (COBBA ledger)\n");
            run->gsm_p1_service_unavailable = 1;
        } else if (accepted >= 0 && run->gsm_p1_service_unavailable) {
            provenance_out("[gsm-call] service transition=available (COBBA ledger)\n");
            run->gsm_p1_service_unavailable = 0;
        }
        if (run->gsm_p1.call.stage != run->gsm_p1_last_stage ||
            run->gsm_p1.call.reason != run->gsm_p1_last_reason) {
            provenance_out("[gsm-call] transition evidence_seq=%llu accepted=%d "
                   "stage=%s->%s reason=%s->%s\n",
                   (unsigned long long)run->gsm_p1.last_sequence, accepted,
                   gsm_call_stage_name(run->gsm_p1_last_stage),
                   gsm_call_stage_name(run->gsm_p1.call.stage),
                   gsm_call_reason_name(run->gsm_p1_last_reason),
                   gsm_call_reason_name(run->gsm_p1.call.reason));
            run->gsm_p1_last_stage = run->gsm_p1.call.stage;
            run->gsm_p1_last_reason = run->gsm_p1.call.reason;
        }
        /* Latch the adapter's real VOICE_READY/AUDIO_LOOP milestone
         * before teardown returns the pure call FSM to IDLE.  Once
         * observed, keep this as a one-shot: the trace is immutable
         * and rescanning it (or reasserting PCM activity) every ARM
         * step only burns hot-path cycles. */
        if (!run->gsm_p1_audio_seen) {
            if (run->gsm_p1.call.stage == GSM_CALL_AUDIO_LOOP) {
                run->gsm_p1_audio_seen = 1;
            } else {
                for (size_t ti = 0; ti < run->gsm_p1.call.trace_count; ++ti) {
                    if (run->gsm_p1.call.trace[ti].event == GSM_CALL_EV_VOICE_READY) {
                        run->gsm_p1_audio_seen = 1;
                        break;
                    }
                }
            }
            if (run->gsm_p1_audio_seen)
                gui_pcm_activity(1);
        }
    }
}

static void boot_trace_mo_native(BootTraceRun *run,
                                const NativeD2mReport *native_report)
{
                int native_accepted = gsm_mo_call_p1_service_native(
                    &run->gsm_mo, native_report);
                if (native_accepted > 0) {
                    provenance_out("[gsm-mo] native_d2m seq=%llu op=%02X len=%u "
                           "head=%04X->%04X fn=%u accepted=%d state=%s\n",
                           (unsigned long long)native_report->sequence,
                           native_report->op, native_report->len,
                           native_report->head_before,
                           native_report->head_after,
                           native_report->fn, native_accepted,
                           gsm_mo_call_p1_state_name(&run->gsm_mo));
                }
}

static void boot_trace_mo_arm(BootTraceRun *run,
                               const MixedMoArmRequest *request)
{
    if (run->gsm_mo_armed)
        return;
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    const uint8_t serving = gsm_p1_serving_state(run->c);
    const SubscriberRegistration cs = subscriber_registration(&run->h.mach.cobba_rf);
    const int wait_mask = cs.wait_mask;
    if (wait_mask != 0 && wait_mask != run->gsm_mo_last_wait_mask) {
        provenance_out("[gsm-mo] wait step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X missing=%s%s%s%s\n",
               (unsigned long long)request->step,
               cs.bts_timeline, cs.bts_locked,
               cs.bts_cfg_frozen, serving,
               !cs.bts_timeline ? "timeline " : "",
               !cs.bts_locked ? "locked " : "",
               !cs.bts_cfg_frozen ? "frozen " : "",
               (wait_mask & 8) ? "serving" : "");
    }
    run->gsm_mo_last_wait_mask = wait_mask;
    if (wait_mask == 0 &&
        (!run->gsm_mo_auto ||
         gsm_mo_auto_arm_should_arm(&run->gsm_mo_auto_policy)) &&
        gsm_mo_call_p1_arm(&run->gsm_mo)) {
        gsm_mo_auto_arm_armed(&run->gsm_mo_auto_policy);
        run->gsm_mo_armed = 1;
        if (run->gsm_mixed_chain_enabled &&
            gsm_mixed_leg_is_mo_call(gsm_mixed_active_leg) &&
            !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MIXED_MO_CALL_ARM_OWNER_REJECTED,
                .enabled = &run->gsm_mo_enabled });
            gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                 GSM_MIXED_REASON_LEG_ORDER);
        }
        provenance_out("[gsm-mo] armed step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X master_cycle=%llu\n",
               (unsigned long long)request->step,
               cs.bts_timeline, cs.bts_locked,
               cs.bts_cfg_frozen, serving,
               (unsigned long long)cs.master_cycle);
    }
}

static void boot_trace_mo_events(BootTraceRun *run)
{
    if (run->gsm_mo_armed &&
        (!run->gsm_mo_rearm_dwell_pending ||
         (uint64_t)run->steps + 1u >= run->gsm_mo_rearm_due_step)) {
        run->gsm_mo_rearm_dwell_pending = 0;
        const GsmMoCallState state_before = run->gsm_mo.call.state;
        const uint64_t seq_before = run->gsm_mo.last_sequence;
        int accepted = gsm_mo_call_p1_service_from_cobba(&run->gsm_mo, 16u);

        if (accepted < 0) {
            provenance_out("[gsm-mo] service unavailable (COBBA ledger)\n");
        } else if (accepted > 0 || run->gsm_mo.last_sequence != seq_before ||
                   run->gsm_mo.call.state != state_before) {
            provenance_out("[gsm-mo] evidence_seq=%llu accepted=%d state=%s "
                   "reason=%s source_seq=%llu provenance=%02X\n",
                   (unsigned long long)run->gsm_mo.last_sequence,
                   accepted, gsm_mo_call_p1_state_name(&run->gsm_mo),
                   gsm_mo_call_reason_name(run->gsm_mo.call.reason),
                   (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                   run->gsm_mo.last_tx_provenance);
        }

        if (run->gsm_mo.alerting_delivered && !run->gsm_mo_ring_started) {
            run->gsm_mo_ring_started = 1;
            pcmsink_window_start();
            provenance_out("[gsm-mo] ALERTING delivered block_fn=%u delivery_fn=%u "
                   "dwell_target_fn=%u pcm_codec_seen=%u\n",
                   run->gsm_mo.alerting_block_fn,
                   run->gsm_mo.alerting_delivery_fn,
                   run->gsm_mo.dwell_target_fn,
                   run->h.mach.mad2.pcm_codec_seen);
        }
        if (run->gsm_mo.assignment_delivered && run->gsm_mo_ring_started &&
            !run->gsm_mo_ring_stopped) {
            uint32_t dwell = (run->gsm_mo.assignment_delivery_fn +
                              GSM_UA_FN_MODULUS -
                              run->gsm_mo.alerting_delivery_fn) %
                             GSM_UA_FN_MODULUS;
            run->gsm_mo_ring_stopped = 1;
            pcmsink_window_stop();
            provenance_out("[gsm-mo] alert-dwell complete requested=%u actual=%u "
                   "assignment_block_fn=%u delivery_fn=%u "
                   "dsp_pcm_samples=%llu nonzero=%llu peak=%d hash=%08X\n",
                   run->gsm_mo_alert_frames, dwell,
                   run->gsm_mo.assignment_block_fn,
                   run->gsm_mo.assignment_delivery_fn,
                   (unsigned long long)g_pcmsink_window.samples,
                   (unsigned long long)g_pcmsink_window.nonzero,
                   g_pcmsink_window.peak, g_pcmsink_window.hash);
        }
        if (run->gsm_mo.active &&
            run->gsm_mo.call.state == GSM_MO_CALL_ACTIVE &&
            run->gsm_mo_last_state != GSM_MO_CALL_ACTIVE) {
            gui_pcm_activity(1);
            if (!run->gsm_mo_cycle) run->gsm_mo_cycle = 1u;
            provenance_out("[gsm-mo] ACTIVE called=%s assignment=%u/%u/%u "
                   "connect_delivered=%u connect_ack=%u traffic_svc=%u "
                   "codec=%u codec_epoch=%u source_seq=%llu provenance=%02X\n",
                   run->gsm_mo.call.called_number,
                   run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                   run->gsm_mo.native_config_epoch,
                   run->gsm_mo.connect_delivered, run->gsm_mo.connect_ack_seen,
                   run->gsm_mo.traffic_svc_after_connect,
                   run->gsm_mo.codec_valid, run->gsm_mo.codec_native_epoch,
                   (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                   run->gsm_mo.last_tx_provenance);
        }
        if (run->gsm_mo.active && !run->gsm_mo_cycle_pass &&
            run->gsm_mo.traffic_svc_after_connect >= 2u &&
            run->gsm_mo.codec_valid) {
            const uint32_t dwell =
                (run->gsm_mo.assignment_delivery_fn + GSM_UA_FN_MODULUS -
                 run->gsm_mo.alerting_delivery_fn) % GSM_UA_FN_MODULUS;
            const int pass =
                !strcmp(run->gsm_mo.call.called_number,
                        run->gsm_mo_called_expected) &&
                run->gsm_mo_ring_started && run->gsm_mo_ring_stopped &&
                dwell >= run->gsm_mo_alert_frames &&
                g_pcmsink_window.samples != 0u &&
                g_pcmsink_window.nonzero != 0u &&
                g_pcmsink_window.peak != 0 &&
                run->h.mach.mad2.pcm_codec_seen && run->gsm_mo.connect_delivered &&
                run->gsm_mo.connect_ack_seen &&
                run->gsm_mo.traffic_svc_after_connect >= 2u &&
                run->gsm_mo.codec_valid &&
                run->gsm_mo.codec_native_epoch == run->gsm_mo.native_config_epoch &&
                run->gsm_mo.last_tx_source_sequence != 0u &&
                run->gsm_mo.last_tx_provenance != 0u;
            run->gsm_mo_cycle_pass = pass;
            if (run->gsm_mo_auto) {
                provenance_out("[gsm-mo] auto-cycle result=%s cycle=%u called=%s dwell=%u/%u "
                       "ring_samples=%llu ring_nonzero=%llu ring_peak=%d "
                       "pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X\n",
                       pass ? "PASS" : "FAIL", run->gsm_mo_cycle,
                       run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)g_pcmsink_window.samples,
                       (unsigned long long)g_pcmsink_window.nonzero,
                       g_pcmsink_window.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
                if (!pass) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_AUTO_FAIL, .cycle = run->gsm_mo_cycle,
                        .done = &run->gsm_mo_verdict_done, .enabled = &run->gsm_mo_enabled });
                }
                /* A passing auto cycle stays open: the re-arm block
                 * below re-arms after RELEASED + idle instead of
                 * closing the run at count one. */
            } else if (run->gsm_mo_target == 1u && !run->gsm_mo_network_clear) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MO_ACTIVE,
                    .pass_str = pass ? "PASS" : "FAIL", .called = run->gsm_mo.call.called_number,
                    .dwell = dwell, .alert = run->gsm_mo_alert_frames,
                    .samples = g_pcmsink_window.samples, .nonzero = g_pcmsink_window.nonzero,
                    .peak = g_pcmsink_window.peak, .pcm_seen = run->h.mach.mad2.pcm_codec_seen,
                    .gen = run->gsm_mo.assignment_generation, .epoch = run->gsm_mo.config_epoch,
                    .native = run->gsm_mo.native_config_epoch,
                    .seq = run->gsm_mo.last_tx_source_sequence, .prov = run->gsm_mo.last_tx_provenance });
            } else if (run->gsm_mo_network_clear) {
                provenance_out("[gsm-mo] network-clear active-evidence=%s called=%s "
                       "dwell=%u/%u ring_samples=%llu ring_nonzero=%llu "
                       "ring_peak=%d pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X "
                       "(awaiting RELEASED + serving checkpoint)\n",
                       pass ? "PASS" : "FAIL", run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)g_pcmsink_window.samples,
                       (unsigned long long)g_pcmsink_window.nonzero,
                       g_pcmsink_window.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
            } else {
                provenance_out("[gsm-mo] cycle-verdict=%s cycle=%u/%u called=%s dwell=%u/%u "
                       "ring_samples=%llu ring_nonzero=%llu ring_peak=%d "
                       "pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X\n",
                       pass ? "PASS" : "FAIL", run->gsm_mo_cycle,
                       run->gsm_mo_target, run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)g_pcmsink_window.samples,
                       (unsigned long long)g_pcmsink_window.nonzero,
                       g_pcmsink_window.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
            }
            if (!pass && run->gsm_mo_target > 1u) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MO_CYCLES_FAIL,
                    .cycle = run->gsm_mo_cycle, .target = run->gsm_mo_target,
                    .enabled = &run->gsm_mo_enabled });
            }
            /* Count-one is the O1 active-only contract.  A multi-cycle
             * O2 run is not complete until the final call has also
             * crossed physical teardown and serving recovery below.
             * Auto mode never closes here: every passing cycle
             * re-arms through the block below. */
            if (!run->gsm_mo_auto &&
                (!pass || (!run->gsm_mo_network_clear && run->gsm_mo_target == 1u)))
                run->gsm_mo_verdict_done = 1;
        }
        /* Optional network-initiated clear.  The request is anchored
         * to the adapter's validated SACCH observation, never to
         * host/master time or a locally-derived frame number.  A
         * queue backpressure result owns the request once the adapter
         * publishes its immutable retry token; retry_response() then
         * advances it on the next physical P1 event.  Under the
         * chain the teardown is RR-only (CHANNEL RELEASE, no CC
         * DISCONNECT): the 5110 MO MMI never enters call UI, so a
         * CC clear addresses nobody and the phone reboots on it
         * (reason 0x6C); the RR release drops the link instead. */
        if (run->gsm_mo_network_clear && run->gsm_mo_cycle_pass &&
            !run->gsm_mo_network_clear_requested &&
            run->gsm_mo.call.state == GSM_MO_CALL_ACTIVE &&
            !run->gsm_mo.pending.pending && !run->gsm_mo.retry_valid &&
            run->gsm_mo.sacch_anchor_source_seq != 0u &&
            run->gsm_mo.sacch_anchor_block_fn < GSM_UA_FN_MODULUS) {
            const uint32_t anchor_fn = run->gsm_mo.sacch_anchor_block_fn;
            /* Proper CC DISCONNECT under the chain (not RR-only):
             * CONNECT ACKs and traffic flow, so RR-only would leave
             * CC ACTIVE and the phone never re-camps. */
            const int started =
                gsm_mo_call_p1_start_network_clear(
                    &run->gsm_mo, anchor_fn);
            if (started || run->gsm_mo.retry_valid) {
                run->gsm_mo_network_clear_requested = 1;
                provenance_out("[gsm-mo] network-clear request %s anchor_fn=%u "
                       "anchor_seq=%llu state=%s retry=%u\n",
                       started ? "accepted" : "owned-for-retry",
                       anchor_fn,
                       (unsigned long long)run->gsm_mo.sacch_anchor_source_seq,
                       gsm_mo_call_p1_state_name(&run->gsm_mo),
                       run->gsm_mo.retry_valid);
            }
        }
        /* WCRD guard-time release (network-side T3111-style
         * deactivation).  CHANNEL RELEASE is a UI frame with
         * no L2 ack: after it airs, a real BTS deactivates on
         * guard-timer instead of waiting for an ack our
         * self-consume ledger may never observe (call-2
         * teardown DL burst loss).  Any contrary uplink
         * evidence (source-sequence advance) restarts the
         * guard; leaving WCRD by the normal done-match path
         * disarms it, keeping the call-1 clean-mask admit
         * byte-identical.  The dwell mirrors the rearm idle
         * default (5M steps >> ~0.4M-step clean WCRD span).
         * Fire performs the full network-side deactivation:
         * FSM release, SACCH stream stop, dedicated-link
         * clear (assignment + UA + lanes, unblocking the
         * phone's next RACH), and native-channel invalidate
         * — the same invalidation half the DISC-completion
         * teardown performs, without requiring the DISC. */
        if (run->gsm_mo.call.state ==
            GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY) {
            if (!run->gsm_mo_wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->gsm_mo_wcrd_guard_seq) {
                run->gsm_mo_wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->gsm_mo_wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->gsm_mo_wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_channel_release_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner19);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] wcrd-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->gsm_mo_cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->gsm_mo_wcrd_guard_stamp,
                       run->gsm_mo_wcrd_guard_seq);
                run->gsm_mo_wcrd_guard_stamp = 0u;
            }
        } else if (run->gsm_mo.call.state == GSM_MO_CALL_WAIT_DISC) {
            /* DISC-quiet guard (network RR-release path and silent
             * handset tail alike): after a channel release the peer
             * may drop the link without the final LAPDm DISC/UA
             * exchange.  Any contrary uplink evidence restarts the
             * guard, so a live UA exchange always wins; firing
             * performs the same network-side deactivation as WCRD.
             * Shares the WCRD stamp: the two states are exclusive. */
            if (!run->gsm_mo_wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->gsm_mo_wcrd_guard_seq) {
                run->gsm_mo_wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->gsm_mo_wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->gsm_mo_wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_disc_quiet_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner20);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] disc-quiet-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->gsm_mo_cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->gsm_mo_wcrd_guard_stamp,
                       run->gsm_mo_wcrd_guard_seq);
                run->gsm_mo_wcrd_guard_stamp = 0u;
            }
        } else if (run->gsm_mo.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY) {
            /* UA quiet-guard (network-side UA deactivation): the UA
             * answer has no L2 confirmation, and the post-voice DL
             * observation may never report its airing.  After the UA
             * airs and the uplink stays quiet for the guard, a real
             * BTS deactivates instead of waiting for an ack that can
             * never arrive.  Any DISC repost commits (re-airs the UA
             * with a fresh token) and restarts the guard, so a live
             * UA exchange always wins.  Shares the WCRD stamp: the
             * states are exclusive. */
            if (!run->gsm_mo_wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->gsm_mo_wcrd_guard_seq) {
                run->gsm_mo_wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->gsm_mo_wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->gsm_mo_wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_ua_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner21);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] ua-quiet-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->gsm_mo_cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->gsm_mo_wcrd_guard_stamp,
                       run->gsm_mo_wcrd_guard_seq);
                run->gsm_mo_wcrd_guard_stamp = 0u;
            }
        } else {
            run->gsm_mo_wcrd_guard_stamp = 0u;
        }
        run->gsm_mo_last_state = run->gsm_mo.call.state;
    }
}

static void boot_trace_mt_sms_native(BootTraceRun *run,
                                   const NativeD2mReport *native_report)
{
    int native_accepted = gsm_mt_sms_adapter_service_native(
        &run->gsm_mt_sms, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-sms] native_d2m seq=%llu op=%02X len=%u "
               "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->fn, native_accepted,
               gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
               run->gsm_mt_sms.assignment_generation,
               run->gsm_mt_sms.config_epoch,
               run->gsm_mt_sms.native_config_epoch,
               run->gsm_mt_sms.last_tx_provenance);
        gsm_mt_sms_diag(&run->gsm_mt_sms);
        provenance_out("\n");
    }
}

static void boot_trace_mt_sms_arm(BootTraceRun *run,
                                  const MixedMtSmsArmRequest *request)
{
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    if (run->gsm_mt_sms_enabled && !run->gsm_mt_sms_armed && !run->gsm_mt_sms_arm_failed &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg)) &&
        (!run->gsm_sms_loopback_enabled ||
         run->gsm_sms_loopback.state == GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT) &&
        (uint64_t)run->steps + 1u >= run->gsm_mt_sms_after) {
        const uint8_t serving = gsm_p1_serving_state(run->c);
        const SubscriberRegistration cs = subscriber_registration(&run->h.mach.cobba_rf);
        const int wait_mask = cs.wait_mask;
        if (wait_mask != 0 && wait_mask != run->gsm_mt_sms_last_wait_mask) {
            provenance_out("[gsm-sms] wait after-lower-bound=%llu step=%llu "
                   "timeline=%u locked=%u frozen=%u serving=%02X "
                   "missing=%s%s%s%s\n",
                   (unsigned long long)run->gsm_mt_sms_after,
                   (unsigned long long)request->step,
                   cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen, serving,
                   !cs.bts_timeline ? "timeline " : "",
                   !cs.bts_locked ? "locked " : "",
                   !cs.bts_cfg_frozen ? "frozen " : "",
                   (wait_mask & 8) ? "serving" : "");
        }
        run->gsm_mt_sms_last_wait_mask = wait_mask;
        if (wait_mask == 0 && run->mt_sms_domain_owned) {
            /* LA1: main decides, the worker applies. The request
             * carries main's decision stamp and contract fields. */
            if (!run->mt_sms_arm_requested) {
                run->mt_sms_arm_req.step = (uint64_t)run->steps + 1u;
                run->mt_sms_arm_req.timeline = cs.bts_timeline;
                run->mt_sms_arm_req.locked = cs.bts_locked;
                run->mt_sms_arm_req.frozen = cs.bts_cfg_frozen;
                run->mt_sms_arm_req.serving = serving;
                run->mt_sms_arm_req.master_cycle = cs.master_cycle;
                snprintf(run->mt_sms_arm_req.imsi,
                         sizeof run->mt_sms_arm_req.imsi, "%s",
                         run->gsm_mt_sms_imsi);
                run->mt_sms_arm_req.pending = 1;
                run->mt_sms_arm_requested = 1;
            }
        } else if (wait_mask == 0) {
            if (run->gsm_sms_loopback_enabled) {
                run->gsm_mt_sms.next_tx_source_sequence =
                    run->gsm_sms_loopback_mo_source_sequence;
                run->gsm_mt_sms.last_sequence =
                    run->gsm_sms_loopback_mo_p1_sequence;
                run->gsm_mt_sms.native_last_sequence =
                    run->gsm_sms_loopback_mo_native_sequence;
            }
            if (gsm_mt_sms_adapter_arm(&run->gsm_mt_sms, run->gsm_mt_sms_imsi)) {
                run->gsm_mt_sms_armed = 1;
                if (run->gsm_mixed_chain_enabled &&
                    gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg) &&
                    !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MIXED_MT_SMS_ARM_OWNER_REJECTED,
                        .arm_failed = &run->gsm_mt_sms_arm_failed });
                    gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                }
                provenance_out("[gsm-sms] armed step=%llu timeline=%u locked=%u frozen=%u "
                       "serving=%02X master_cycle=%llu state=%s",
                       (unsigned long long)request->step,
                       cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen, serving,
                       (unsigned long long)cs.master_cycle,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state));
                gsm_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            } else {
                provenance_out("[gsm-sms] arm rejected imsi=%s timeline=%u locked=%u frozen=%u\n",
                       run->gsm_mt_sms_imsi, cs.bts_timeline, cs.bts_locked,
                       cs.bts_cfg_frozen);
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED,
                    .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                    .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = gsm_mt_sms_diag,
                    .arm_failed = &run->gsm_mt_sms_arm_failed, .done = &run->gsm_mt_sms_verdict_done });
                if (run->gsm_sms_loopback_enabled) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_ARM_REJECTED,
                        .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
                }
            }
        }
    }
    /* MT-SMS owns the same physical P1 stream as the call harnesses, so
     * the frontend is the sole consumer.  Feed immutable events to the
     * event-fed adapter; its poll() below only inspects retained ledgers
     * and never pops P1 itself. */
}

static void boot_trace_mt_sms_events(BootTraceRun *run)
{
    CobbaRfP1Event sms_event;
    unsigned sms_budget = 16u;
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
    while (!run->mt_sms_domain_owned && sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner15, &sms_event) > 0) {
        if (run->gsm_mixed_chain_enabled &&
            !gsm_mixed_chain_route_p1(&run->gsm_mixed_chain, &sms_event))
            continue;
        enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
        uint8_t expected_ul_valid = run->gsm_mt_sms.sms_expected_ul_valid;
        uint32_t expected_ul_fn = run->gsm_mt_sms.sms_expected_ul_fn;
        int expected_ul_opportunity =
            expected_ul_valid && sms_event.type == COBBA_RF_P1_UL_BLOCK &&
            sms_event.block_fn == expected_ul_fn;
        int accepted = gsm_mt_sms_adapter_service_event(&run->gsm_mt_sms,
                                                          &sms_event);
        if (accepted > 0 || before != run->gsm_mt_sms.state ||
            expected_ul_opportunity) {
            provenance_out("[gsm-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                   "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                   (unsigned long long)sms_event.sequence,
                   (unsigned)sms_event.type,
                   sms_event.block_fn, sms_event.delivery_fn, accepted,
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   run->gsm_mt_sms.last_tx_provenance);
            gsm_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
        }
        if (expected_ul_opportunity)
            gsm_mt_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                        accepted);
        if (run->gsm_sms_loopback_enabled && !run->gsm_sms_loopback_failed &&
            accepted > 0 && run->gsm_mt_sms.assigned &&
            run->gsm_sms_loopback.state ==
                GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT) {
            if (sms_event.sequence <=
                    run->gsm_sms_loopback_mo_p1_sequence ||
                !gsm_sms_loopback_commit_mt_assignment(
                    &run->gsm_sms_loopback,
                    run->gsm_mt_sms.assignment_generation,
                    run->gsm_mt_sms.config_epoch,
                    run->gsm_mt_sms.native_config_epoch)) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ASSIGNMENT_NOT_NEW,
                    .seq = sms_event.sequence, .seq2 = run->gsm_sms_loopback_mo_p1_sequence,
                    .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                    .native = run->gsm_mt_sms.native_config_epoch,
                    .mo_gen = run->gsm_sms_loopback.mo_assignment_generation,
                    .mo_epoch = run->gsm_sms_loopback.mo_config_epoch,
                    .mo_native = run->gsm_sms_loopback.mo_native_config_epoch,
                    .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done,
                    .armed_flag = &run->gsm_mt_sms_armed });
                break;
            }
            provenance_out("[gsm-loopback] MT assignment admitted seq=%llu "
                   "tuple=%u/%u/%u state=%s\n",
                   (unsigned long long)sms_event.sequence,
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   gsm_sms_loopback_state_name(
                       run->gsm_sms_loopback.state));
        }
    }
    if (!run->mt_sms_domain_owned) {
        enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
        int progressed = gsm_mt_sms_adapter_poll(&run->gsm_mt_sms);
        if (progressed > 0 || before != run->gsm_mt_sms.state)
            {
                provenance_out("[gsm-sms] poll progressed=%d state=%s tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X",
                       progressed,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                       run->gsm_mt_sms.last_tx_provenance);
                gsm_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
        if (gsm_mt_sms_adapter_retry_sapi3(&run->gsm_mt_sms, run->steps))
            provenance_out("[gsm-sms] sapi3 retry #%u queued at step=%llu\n",
                   run->gsm_mt_sms.sapi3_sabm_retries,
                   (unsigned long long)run->steps);
        if (gsm_mt_sms_adapter_retry_sms_i(&run->gsm_mt_sms, run->steps))
            provenance_out("[gsm-sms] sms-i retry #%u queued at step=%llu\n",
                   run->gsm_mt_sms.sms_i_retries,
                   (unsigned long long)run->steps);
    }
    if (!run->mt_sms_domain_owned &&
        !run->gsm_mt_sms_verdict_done &&
        run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_FAILED) {
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED,
            .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
            .armed = run->gsm_mt_sms_armed,
            .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
            .native = run->gsm_mt_sms.native_config_epoch,
            .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = gsm_mt_sms_diag,
            .done = &run->gsm_mt_sms_verdict_done });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_FAILED,
                .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
        }
    }
    if (!run->mt_sms_domain_owned &&
        !run->gsm_mt_sms_verdict_done &&
        !run->gsm_mt_sms_link_reported &&
        gsm_mt_sms_adapter_established(&run->gsm_mt_sms)) {
        provenance_out("[gsm-sms] progress physical-sapi3-link established "
               "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
               gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
               run->gsm_mt_sms.assignment_generation,
               run->gsm_mt_sms.config_epoch,
               run->gsm_mt_sms.native_config_epoch,
               (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
               run->gsm_mt_sms.last_tx_provenance);
        gsm_mt_sms_diag(&run->gsm_mt_sms);
        provenance_out("\n");
        run->gsm_mt_sms_link_reported = 1;
    }
    if (run->mt_sms_domain_owned &&
        !run->gsm_mt_sms_verdict_done &&
        run->mt_sms_mirror_complete)
        (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
}

/* F4b domain service: functional live-peer consumption at the domain
 * tick admission point, on the executing thread (worker threaded,
 * owner inline), at the tick's captured guest time. Applies queued
 * GUI requests and due script actions first (main used to apply them
 * before the per-step P1 drain), then consumes P1 events and polls
 * protocol timers, then emits the change report. Main no longer pops
 * P1, polls, or applies actions for the peer. */
/* LA1: MT SMS consumption on the domain (worker) thread at the tick
 * admission point, for the only-legacy MT configuration. Main queues
 * the ARM decision and native reports; this service owns the adapter:
 * P1 budget loop, poll, retries, and the state-driven emissions. The
 * complete/idle-wait block stays on main behind the status mirror. */
static void boot_trace_mt_sms_service(BootTraceRun *run, uint64_t steps)
{
    if (run->mt_sms_arm_req.pending) {
        uint64_t step = run->mt_sms_arm_req.step;
        int timeline = run->mt_sms_arm_req.timeline;
        int locked = run->mt_sms_arm_req.locked;
        int frozen = run->mt_sms_arm_req.frozen;
        unsigned serving = run->mt_sms_arm_req.serving;
        uint64_t master_cycle = run->mt_sms_arm_req.master_cycle;
        char imsi[16];
        snprintf(imsi, sizeof imsi, "%s", run->mt_sms_arm_req.imsi);
        run->mt_sms_arm_req.pending = 0;
        if (gsm_mt_sms_adapter_arm(&run->gsm_mt_sms, imsi)) {
            run->gsm_mt_sms_armed = 1;
            provenance_out("[gsm-sms] armed step=%llu timeline=%d locked=%d frozen=%d "
                   "serving=%02X master_cycle=%llu state=%s",
                   (unsigned long long)step,
                   timeline, locked, frozen, serving,
                   (unsigned long long)master_cycle,
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state));
            gsm_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
        } else {
            provenance_out("[gsm-sms] arm rejected imsi=%s timeline=%d locked=%d frozen=%d\n",
                   imsi, timeline, locked, frozen);
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED,
                .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = gsm_mt_sms_diag,
                .arm_failed = &run->gsm_mt_sms_arm_failed, .done = &run->gsm_mt_sms_verdict_done });
        }
    }
    while (run->mt_sms_native_tail != run->mt_sms_native_head) {
        NativeD2mReport native_report =
            run->mt_sms_native_q[run->mt_sms_native_tail++ % 64u];
        if (!run->gsm_mt_sms_armed)
            continue;
        {
            int native_accepted = gsm_mt_sms_adapter_service_native(
                &run->gsm_mt_sms, &native_report);
            if (native_accepted > 0) {
                provenance_out("[gsm-sms] native_d2m seq=%llu op=%02X len=%u "
                       "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                       (unsigned long long)native_report.sequence,
                       native_report.op, native_report.len,
                       native_report.fn, native_accepted,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       run->gsm_mt_sms.last_tx_provenance);
                gsm_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
        }
    }
    if (run->gsm_mt_sms_armed) {
        CobbaRfP1Event sms_event;
        unsigned sms_budget = 16u;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
        while (sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner, &sms_event) > 0) {
            enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
            uint8_t expected_ul_valid = run->gsm_mt_sms.sms_expected_ul_valid;
            uint32_t expected_ul_fn = run->gsm_mt_sms.sms_expected_ul_fn;
            int expected_ul_opportunity =
                expected_ul_valid && sms_event.type == COBBA_RF_P1_UL_BLOCK &&
                sms_event.block_fn == expected_ul_fn;
            int accepted = gsm_mt_sms_adapter_service_event(&run->gsm_mt_sms,
                                                              &sms_event);
            if (accepted > 0 || before != run->gsm_mt_sms.state ||
                expected_ul_opportunity) {
                provenance_out("[gsm-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                       "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                       (unsigned long long)sms_event.sequence,
                       (unsigned)sms_event.type,
                       sms_event.block_fn, sms_event.delivery_fn, accepted,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       run->gsm_mt_sms.last_tx_provenance);
                gsm_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
            if (expected_ul_opportunity)
                gsm_mt_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                            accepted);
        }
        {
            enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
            int progressed = gsm_mt_sms_adapter_poll(&run->gsm_mt_sms);
            if (progressed > 0 || before != run->gsm_mt_sms.state)
                {
                    provenance_out("[gsm-sms] poll progressed=%d state=%s tuple=%u/%u/%u "
                           "source_seq=%llu provenance=%02X",
                           progressed,
                           gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                           run->gsm_mt_sms.assignment_generation,
                           run->gsm_mt_sms.config_epoch,
                           run->gsm_mt_sms.native_config_epoch,
                           (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                           run->gsm_mt_sms.last_tx_provenance);
                    gsm_mt_sms_diag(&run->gsm_mt_sms);
                    provenance_out("\n");
                }
            if (gsm_mt_sms_adapter_retry_sapi3(&run->gsm_mt_sms, steps))
                provenance_out("[gsm-sms] sapi3 retry #%u queued at step=%llu\n",
                       run->gsm_mt_sms.sapi3_sabm_retries,
                       (unsigned long long)steps);
            if (gsm_mt_sms_adapter_retry_sms_i(&run->gsm_mt_sms, steps))
                provenance_out("[gsm-sms] sms-i retry #%u queued at step=%llu\n",
                       run->gsm_mt_sms.sms_i_retries,
                       (unsigned long long)steps);
        }
        if (!run->gsm_mt_sms_verdict_done &&
            run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_FAILED) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED,
                .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                .armed = run->gsm_mt_sms_armed,
                .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                .native = run->gsm_mt_sms.native_config_epoch,
                .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = gsm_mt_sms_diag,
                .done = &run->gsm_mt_sms_verdict_done });
        }
        if (!run->gsm_mt_sms_verdict_done &&
            !run->gsm_mt_sms_link_reported &&
            gsm_mt_sms_adapter_established(&run->gsm_mt_sms)) {
            provenance_out("[gsm-sms] progress physical-sapi3-link established "
                   "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                   run->gsm_mt_sms.last_tx_provenance);
            gsm_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
            run->gsm_mt_sms_link_reported = 1;
        }
    }
    run->mt_sms_mirror_state = (int)run->gsm_mt_sms.state;
    run->mt_sms_mirror_complete =
        gsm_mt_sms_adapter_complete(&run->gsm_mt_sms);
}

static void __attribute__((noinline)) boot_trace_drain_tch_pending(Dct3Machine *mach)
{
    GsmBtsTchFsUlFrame frame;
    unsigned budget = 16u;
    while (budget-- && cobba_rf_tx_ul_take_tch_fs(&mach->cobba_rf.bts, &frame) > 0)
        a1_tch_frame_consume(&mach->mad2, &frame);
}

static inline void boot_trace_drain_tch(Dct3Machine *mach)
{
    if (mach->cobba_rf.bts.tch_fs_ul.count)
        boot_trace_drain_tch_pending(mach);
}

static int boot_trace_scenario_owns_tch(const BootTraceRun *run)
{
    return !g_pcmin_fixture.enabled &&
           (run->mixed_mo_sms_domain_owned || run->mt_sms_domain_owned);
}

static void boot_trace_csd_service(BootTraceRun *run, CobbaRfState *rf)
{
    CobbaRadio *radio = &rf->radio;
    uint32_t generation = radio->rx_assignment.generation;
    if (!radio->rx_assignment.valid ||
        !gsm_bts_traffic_is_csd(&rf->bts.traffic_assignment.pub, generation)) {
        run->csd_generation = 0u;
        return;
    }
    if (run->csd_generation != generation) {
        rlp_peer_reset(&run->csd_rlp);
        ppp_reset(&run->csd_ppp);
        wap_host_configure(&run->csd_ppp.wap);
        run->csd_generation = generation;
        run->csd_last_uplink = 0u;
    }

    RlpPeer *rlp = &run->csd_rlp;
    PppPeer *ppp = &run->csd_ppp;
    int log = observation_wants(&run->obs_req, OBS_FEATURE_MDI_TRACE);
    uint8_t bytes[128];
    unsigned length;
    if (radio->tch_f96_generation == generation && radio->tch_f96_frame_end &&
        radio->tch_f96_frame_end != run->csd_last_uplink) {
        run->csd_last_uplink = radio->tch_f96_frame_end;
        if (rlp_peer_on_air_uplink(rlp, radio->tch_f96_frame)) {
            uint16_t header = 0u;
            for (unsigned bit = 0; bit < 16u; ++bit)
                header |= (uint16_t)radio->tch_f96_frame[bit] << bit;
            if (log && header != 0x3df8u)
                fprintf(stderr, "[csd] uplink fn=%llu RLP=%04x\n",
                    (unsigned long long)run->csd_last_uplink, header);
            while ((length = rlp_peer_take_rx(rlp, bytes, sizeof bytes)) != 0u)
                ppp_rx_bytes(ppp, bytes, length, log);
        }
    }
    if (!rlp->uaPending && !rlp->xidPending && !rlp->testPending && !rlp->established)
        return;
    if (radio->tchfill.data_idle_generation != generation || radio->tchfill.data_queued)
        return;

    wap_host_pump(&ppp->wap);
    /* Keep queued PPP bytes until the RLP relay has room for them. */
    unsigned space = (unsigned)(sizeof rlp->txq - rlp->txqLen);
    while (space && (length = ppp_tx_take(ppp, bytes,
                                   space < sizeof bytes ? space : sizeof bytes)) != 0u) {
        rlp_peer_queue_tx(rlp, bytes, length);
        space -= length;
    }
    uint8_t bits[GSM_TCH_F96_INFO_BITS];
    uint16_t header = rlp_peer_next_air_downlink(rlp, bits);
    if (cobba_rf_tch_f96_queue(radio, generation, bits) && log &&
        rlp_hdr_ns(header) != 62u)
        fprintf(stderr, "[csd] queued downlink RLP=%04x\n", header);
}

static inline bool boot_trace_sms_active(const GsmLivePeer *peer)
{
    return peer->state == GSM_LIVE_PEER_MT_SMS || peer->state == GSM_LIVE_PEER_MO_SMS ||
           peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK;
}

static inline bool boot_trace_peer_call_quiet(const BootTraceRun *run,
                                              const CobbaRfState *rf,
                                              int p1_ready, uint64_t through)
{
    const GsmBtsSacchDl *sacch = &rf->bts.sacch_dl.pub;
    return through < run->call_quiet_until && rf->bts.clock.cycle < run->call_quiet_until &&
           !p1_ready && !rf->bts.tch_fs_ul.count &&
           (sacch->pending || sacch->air_pending ||
            (run->gsm_live_peer.state == GSM_LIVE_PEER_MT_CALL &&
             !run->gsm_live_peer.mt_call.sacch_stream_on)) &&
           (!rf->radio.rx_assignment.valid || !gsm_bts_traffic_is_csd(
               &rf->bts.traffic_assignment.pub, rf->radio.rx_assignment.generation));
}

/* Only connected voice can admit an empty network interval. The
 * consumer samples the same publication cursor as the link drain.
 * Retained responses, loss of service and a queued remote control
 * all require the ordinary service before the next native tick. */
static bool boot_trace_peer_inputs_quiet(void *opaque, uint64_t through)
{
    const BootTraceRun *run = opaque;
    if (gsm_live_peer_gui_queue_due(&run->lp_gui_queue, through))
        return false;
#ifndef DCT3_RELEASE
    if (run->link_worker_up) {
        const GsmLivePeer *peer = &run->gsm_live_peer;
        const GsmBtsState *bts = &run->h.mach.cobba_rf.bts;
        return peer->audio_connected && through < run->call_quiet_until &&
               gsm_bts_lu_accept_current(&bts->lu_accept, bts->epoch) == run->link_reg_state &&
               !gsm_live_peer_link_drain_pending(peer);
    }
#endif
    return true;
}

static bool boot_trace_peer_quiet_through(void *opaque, uint64_t through);

static void boot_trace_domain_service(void *opaque, Dct3Machine *mach,
                                      uint64_t rtc, uint64_t steps)
{
    BootTraceRun *run = opaque;
    CobbaRfOwner owner;
    CobbaRfP1Event event;
    unsigned budget = 16u;
    if (!run)
        return;
    if (run->mixed_mo_sms_domain_owned) {
        const GsmMixedLeg leg = gsm_mixed_chain_leg(&run->gsm_mixed_chain);
        QueuedNativeReport queued;
        while (native_report_queue_take(&run->mixed_native_reports, rtc, &queued)) {
            if (queued.leg != (unsigned)leg ||
                !gsm_mixed_chain_route_native(&run->gsm_mixed_chain, &queued.report))
                continue;
            if (gsm_mixed_leg_is_mo_sms(leg) &&
                run->gsm_mo_sms_armed && !run->gsm_mo_sms_retired)
                boot_trace_mo_sms_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mt_call(leg) && run->gsm_p1_provisioned)
                boot_trace_p1_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mo_call(leg) && run->gsm_mo_armed)
                boot_trace_mo_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mt_sms(leg) && run->gsm_mt_sms_armed)
                boot_trace_mt_sms_native(run, &queued.report);
        }
        if (gsm_mixed_leg_is_mo_sms(leg)) {
            if (run->mixed_mo_sms_arm.pending && run->mixed_mo_sms_arm.cycle <= rtc) {
                boot_trace_mo_sms_arm(run, leg, &run->mixed_mo_sms_arm);
                run->mixed_mo_sms_arm.pending = 0u;
            }
            if (run->gsm_mo_sms_armed && !run->gsm_mo_sms_retired)
                boot_trace_mo_sms_events(run);
            if (run->gsm_mo_sms_armed && !run->gsm_mo_sms_retired &&
                (gsm_mo_sms_adapter_physical_complete(&run->gsm_mo_sms) ||
                 (run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_COMPLETE &&
                  run->gsm_mo_sms.protocol_complete)))
                run->mixed_mo_sms_complete = 1;
        }
        if (run->mixed_mt_sms_domain_owned && gsm_mixed_leg_is_mt_sms(leg)) {
            if (run->gsm_mt_sms_enabled && !run->gsm_mt_sms_armed) {
                if (run->mixed_mt_sms_arm.pending && run->mixed_mt_sms_arm.cycle <= rtc) {
                    boot_trace_mt_sms_arm(run, &run->mixed_mt_sms_arm);
                    run->mixed_mt_sms_arm.pending = 0u;
                }
            } else if (run->gsm_mt_sms_armed) {
                boot_trace_mt_sms_events(run);
            }
            if (run->gsm_mt_sms_armed &&
                (gsm_mt_sms_adapter_complete(&run->gsm_mt_sms) ||
                 (run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE &&
                  run->gsm_mt_sms.transaction_complete)))
                run->mixed_mt_sms_complete = 1;
        }
        if (run->mixed_mo_domain_owned && gsm_mixed_leg_is_mo_call(leg)) {
            if (run->gsm_mo_enabled && !run->gsm_mo_armed) {
                if (run->mixed_mo_arm.pending && run->mixed_mo_arm.cycle <= rtc) {
                    boot_trace_mo_arm(run, &run->mixed_mo_arm);
                    run->mixed_mo_arm.pending = 0u;
                }
            } else if (run->gsm_mo_armed) {
                boot_trace_mo_events(run);
            }
            if (run->gsm_mo_armed &&
                run->gsm_mo.call.state == GSM_MO_CALL_RELEASED &&
                run->gsm_mo_cycle_pass)
                run->mixed_mo_complete = 1;
        }
        if (run->mixed_p1_domain_owned && gsm_mixed_leg_is_mt_call(leg)) {
            if (run->gsm_p1_enabled && !run->gsm_p1_provisioned) {
                if (run->mixed_p1_arm.pending && run->mixed_p1_arm.cycle <= rtc) {
                    boot_trace_p1_provision(run, &run->mixed_p1_arm);
                    run->mixed_p1_arm.pending = 0u;
                }
            } else if (run->gsm_p1_provisioned) {
                boot_trace_p1_events(run);
            }
            if (run->gsm_p1_provisioned &&
                run->gsm_p1.call.stage == GSM_CALL_IDLE &&
                run->gsm_p1.mt_call.state == GSM_MT_CALL_RELEASED &&
                run->gsm_p1.call.reason == GSM_CALL_REASON_NONE &&
                (gsm_mixed_leg_is_negative(leg) || run->gsm_p1_audio_seen))
                run->mixed_p1_complete = 1;
            /* Terminal paths must still reach main promptly: a worker-side
             * failure or DONE with no fresh completion would otherwise read
             * stale on main until the step budget ends. */
            if (gsm_mixed_chain_failed(&run->gsm_mixed_chain) ||
                gsm_mixed_chain_done(&run->gsm_mixed_chain)) {
                run->mixed_mo_sms_complete = 1;
                run->mixed_p1_complete = 1;
                run->mixed_mo_complete = 1;
                run->mixed_mt_sms_complete = 1;
            }
        }
    }
    if (run->mt_sms_domain_owned)
        boot_trace_mt_sms_service(run, steps);
    if (!run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized) {
        if (boot_trace_scenario_owns_tch(run)) boot_trace_drain_tch(mach);
        return;
    }
    /* Requests carry main's guest submission time. A lagging worker must
     * retain a future head instead of applying it in its captured past. */
    GuiCosimAction action;
    while (gsm_live_peer_gui_queue_take_due(&run->lp_gui_queue, rtc, &action)) {
        run->quiet_peer = false;
        run->call_quiet_until = 0;
        boot_trace_live_peer_action(&run->gsm_live_peer, &action);
    }
    GsmLivePeerScript *script = &run->gsm_live_peer_script;
    if (script->next < script->count && rtc >= script->actions[script->next].cycle) {
        run->quiet_peer = false;
        run->call_quiet_until = 0;
        gsm_live_peer_script_service(script, &run->gsm_live_peer, rtc);
    }
    bool link_polled = false;
#ifndef DCT3_RELEASE
    /* Internet handset-link intake on the peer's execution owner: the
     * domain service is the F4b control boundary (the main loop skips
     * its drain while domain_owned). */
    boot_trace_link_drain(run);
    link_polled = run->link_worker_up;
#endif
    CobbaRfState *rf = &run->h.mach.cobba_rf;
    const int p1_ready = cobba_rf_p1_has_work(&rf->bts, &rf->radio);
    /* A settled local peer needs service again at the original callback
     * stamp when an action, P1 publication or media transition is due. */
    const GsmLivePeer *lp = &run->gsm_live_peer;
    if (boot_trace_peer_call_quiet(run, rf, p1_ready, rtc) ||
        (run->quiet_peer && boot_trace_sms_active(lp) && !p1_ready &&
         !rf->bts.tch_fs_ul.count && gsm_live_peer_sms_poll_quiet(lp, rtc))) {
        return;
    }
    if (p1_ready) {
        owner = cobba_rf_owner_from_state(rf);
        while (budget-- && cobba_rf_p1_stream_pop(&owner, &event) > 0)
            (void)gsm_live_peer_service_p1(&run->gsm_live_peer, &event);
    }
    (void)gsm_live_peer_poll(&run->gsm_live_peer, 1u);
    boot_trace_csd_service(run, rf);
    gsm_live_peer_script_report(&run->gsm_live_peer_script,
                                &run->gsm_live_peer, rtc);
    boot_trace_drain_tch(mach);
    /* No peer mutation is possible between these polls without a GUI,
     * script, link or P1 event. Recheck the live radio on every grant.
     * Keep T301, CC retries and radio release deadlines exclusive. */
    bool sms_wait = false;
    run->call_quiet_until = 0;
    if (!run->mixed_mo_sms_domain_owned && !run->mt_sms_domain_owned &&
        !observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN) && !run->csd_generation) {
        if (lp->audio_connected && gsm_live_peer_voice_poll_stable(lp, link_polled))
            run->call_quiet_until = UINT64_MAX;
        else if (!link_polled && lp->state == GSM_LIVE_PEER_MT_CALL)
            run->call_quiet_until = gsm_live_peer_mt_wait_until(lp, rtc);
        else if (!run->gsm_mixed_chain_enabled && !mach->native_d2m.poll_enabled)
            sms_wait = boot_trace_sms_active(lp);
    }
    /* Ringing, pending local FACCH delivery and connected speech all
     * preserve exclusive timer edges. The offer rechecks pending input,
     * RF work and the proposed end before every group. SMS rechecks
     * the current block and deadlines even on ungrouped grants. */
    run->quiet_peer = link_polled
        ? lp->audio_connected && run->call_quiet_until
        : run->call_quiet_until || lp->state == GSM_LIVE_PEER_READY ||
          (lp->state == GSM_LIVE_PEER_MO_CALL && !lp->audio_connected) || sms_wait;
}

static void boot_trace_live_peer_bind_owner(BootTraceRun *run, bool restored)
{
    dsp_domain_materialize(&run->h.mach);
    run->quiet_peer = false;
    run->call_quiet_until = 0;
    if (!restored)
        gsm_live_peer_gui_queue_reset(&run->lp_gui_queue);
    /* C54x runs the service on its tick owner. Event DSP RF commits
     * return to the MCU owner, which services the peer after the step. */
    run->gsm_live_peer_domain_owned =
        run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
    if (run->gsm_live_peer_domain_owned) {
        dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
        if (!boot_trace_config_tick_diagnostics_requested())
            dsp_domain_set_quiet_service(&run->h.mach, boot_trace_domain_service,
                                         &run->quiet_peer,
                                         boot_trace_peer_quiet_through,
                                         boot_trace_peer_inputs_quiet);
    }
}

/* F4 step 3: does any functional GSM consumer still run on the main
 * thread this run? The F4a frontier sync is required only while one
 * does; with the peer/media domain-owned and no legacy scenario or
 * host PCM source active, main exchanges only requests/status and
 * the parallel window stays open between bus funnels. */
static DspSyncReason boot_trace_main_gsm_sync_reason(const BootTraceRun *run)
{
    if (!run) return DSP_SYNC_LEGACY_SERVICE;
    /* A legacy adapter forces the barrier only while it is NOT domain
     * owned. In the mixed chain the standalone enables stay on (the legs
     * run), so each enable is paired with its mixed ownership flag. */
    {
        const int mixed = run->gsm_mixed_chain_enabled;
        const int p1_owned = mixed && run->mixed_p1_domain_owned;
        const int mo_owned = mixed && run->mixed_mo_domain_owned;
        const int mo_sms_owned = mixed && run->mixed_mo_sms_domain_owned;
        const int mt_sms_owned = mixed && run->mixed_mt_sms_domain_owned;
        if ((run->gsm_p1_enabled && !p1_owned) ||
            (run->gsm_mo_enabled && !mo_owned) ||
            (run->gsm_mo_sms_enabled && !mo_sms_owned) ||
            (run->gsm_mt_sms_enabled && !run->mt_sms_domain_owned && !mt_sms_owned) ||
            (mixed && !(p1_owned && mo_owned && mo_sms_owned && mt_sms_owned)))
            return DSP_SYNC_LEGACY_SERVICE;
    }
    if (!run->gsm_live_peer_domain_owned &&
        run->gsm_live_peer_enabled && run->gsm_live_peer_initialized)
        return DSP_SYNC_LEGACY_SERVICE;
    if (g_pcmin_any_source_active && !run->pcm_input_domain_owned)
        return DSP_SYNC_PCM_INPUT;
    return DSP_SYNC_UNCLASSIFIED;
}

static void boot_trace_pcm_after_tick(void *opaque, Dct3Machine *mach,
                                       uint64_t rtc, uint64_t steps)
{
    (void)opaque; (void)steps;
    pcmin_sync_bts_tch(&mach->mad2, rtc);
}

/* Called after GUI/snapshot/reset setup, before issuing any new ticks. */
static int boot_trace_pcm_bind_domain(BootTraceRun *run)
{
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) return 0;
    const int native = run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
    const DspOps *dsp = machine_active_dsp(&run->h.mach);
    const int event_backend = !native && dsp && dsp->inspect_event;
    const int codec_backend = native || event_backend;
    const int gui_mic = gui_pcm_source_active();
    const int local_file = codec_backend && g_pcmin_file.enabled && g_pcmin_file.local;
    const int local_mic = codec_backend && gui_mic && !g_pcmin_file.enabled && !g_pcmin_fixture.enabled;
    g_pcmin_any_source_active = (g_pcmin_file.enabled && !local_file && !event_backend) ||
        g_pcmin_fixture.enabled;
    /* Classify the other consumers with PCM provisionally domain-owned.
     * Legacy scenario drains retain their original platform-step ordering. */
    run->pcm_input_domain_owned = native;
    if (g_pcmin_fixture.enabled || boot_trace_main_gsm_sync_reason(run) != DSP_SYNC_UNCLASSIFIED)
        run->pcm_input_domain_owned = 0;
    if (!codec_backend) return 1;
    Mad2 *m = &run->h.mach.mad2;
    /* The event codec pulls on the machine thread. The file adapter checks
     * TCH readiness at each sample when local-file mode is off. */
    const int pull_file = (event_backend || run->pcm_input_domain_owned) && g_pcmin_file.enabled;
    if (local_mic || local_file || pull_file) {
        if (native && !dsp_domain_set_after_tick_service(&run->h.mach, NULL, run))
            return 0;
        emu_set_pcm_source(m, local_mic ? gui_pcm_source : pcmin_file_pull_source);
        return 1;
    }
    emu_clear_audio_input(m, gui_pcm_source);
    emu_clear_audio_input(m, pcmin_file_pull_source);
    return !native || dsp_domain_set_after_tick_service(&run->h.mach,
        run->pcm_input_domain_owned && g_pcmin_any_source_active
            ? boot_trace_pcm_after_tick : NULL, run);
}

/* LA1: bind MT SMS domain ownership for the only-legacy MT
 * configuration.
 * Called after GUI/snapshot/reset setup, before issuing any new ticks. */
static int boot_trace_mt_sms_bind_domain(BootTraceRun *run)
{
    /* The domain owns all four mixed legs' admission and stream
     * consumption. Main's release observations run behind per-leg
     * completion mirrors plus a one-shot snapshot sync, and the chain
     * handoff runs gated the same way; the legacy per-step barrier is
     * retired for this configuration (standalone legacy legs keep it). */
    if (run->gsm_mixed_chain_enabled && run->h.mach.dsp_composition == DSP_COMPOSITION_C54X) {
        if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0)
            return 0;
        dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
        run->mixed_mo_sms_domain_owned = 1;
        run->mixed_mo_sms_arm.pending = 0;
        run->mixed_p1_domain_owned = 1;
        run->mixed_p1_arm.pending = 0;
        run->mixed_mo_domain_owned = 1;
        run->mixed_mo_arm.pending = 0;
        run->mixed_mt_sms_domain_owned = 1;
        run->mixed_mt_sms_arm.pending = 0;
        run->mixed_mo_sms_complete = 0;
        run->mixed_p1_complete = 0;
        run->mixed_mo_complete = 0;
        run->mixed_mt_sms_complete = 0;
        run->mixed_native_reports.head = run->mixed_native_reports.tail = 0;
        return 1;
    }
    if (!run->gsm_mt_sms_enabled || run->gsm_mo_sms_enabled ||
        run->gsm_p1_enabled || run->gsm_mo_enabled ||
        run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
        run->gsm_live_peer_enabled)
        return 1;
    if (run->h.mach.dsp_composition != DSP_COMPOSITION_C54X)
        return 1;
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) return 0;
    dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
    run->mt_sms_domain_owned = 1;
    return 1;
}


/* R0 census helpers needing the complete BootTraceRun type. The validity
 * callback reuses the BTS contract state the call/SMS paths already gate
 * on (timeline + lock + frozen config). */

/* Per-step owner without the by-value copy (Callgrind: the 272B return
 * copy runs 2x/step across the join + serving callback). The aggregate
 * object lives at a stable address, so the built owner is cached keyed on
 * that address; consumers dereference it live and use it immediately, so
 * a same-address hit is exact. Single-threaded use only. */
static CobbaRfOwner *boot_trace_cached_owner(CobbaRfState *rf)
{
    static CobbaRfOwner slot;
    static CobbaRfState *last_rf = NULL;
    static CobbaRfOwner *last_owner = NULL;
    if (!rf)
        return NULL;
    if (rf != last_rf) {
        slot = cobba_rf_owner_from_state(rf);
        last_rf = rf;
        last_owner = &slot;
    }
    return last_owner;
}
static int boot_trace_reg_serving_valid(void *ctx, uint8_t *valid)
{
    BootTraceRun *run = (BootTraceRun *)ctx;
    const CobbaRfOwner *cobba_owner;
    unsigned timeline = 0u, locked = 0u, frozen = 0u;
    if (!run || !valid)
        return 0;
    cobba_owner = boot_trace_cached_owner(&run->h.mach.cobba_rf);
    cobba_rf_contract_serving_bits(cobba_owner, &timeline, &locked,
                                   &frozen);
    *valid = (uint8_t)((timeline && locked && frozen) ? 1u : 0u);
    if (!*valid) {
        /* ROM6 DSP-side SCH never takes the host lock commit, so the
         * contract above stays false while the BTS demonstrably serves the
         * cell. Fall back to the same served-cell evidence the BTS
         * observer bootstraps from (live cell + assigned channel +
         * accepted LU). ROM4 locks before any LU exists, so its locked
         * path above is unchanged. */
        /* Hot fallback (Callgrind: the full registration ledger snapshot
         * is ~9% of a 5M-step boot, mostly the cell/assignment/LU
         * memcpys). served_cell_evident() below is a pure function of ten
         * slow-moving scalars, so cache the verdict keyed on those
         * scalars read straight from live BTS state. Equal key
         * implies an identical verdict; any change takes the full ledger
         * path as before. Read-only scalar loads: no new aggregate
         * reachability beyond the BTS readiness check. */
        const GsmBtsState *fbts = (cobba_owner && cobba_owner->bts) ?
                                      cobba_owner->bts : NULL;
        const CobbaRadio *fradio = (cobba_owner && cobba_owner->radio) ?
                                       cobba_owner->radio : NULL;
        static uint32_t cached_epoch = 0u;
        static uint16_t cached_arfcn = 0u;
        static uint8_t cached_bsic = 0u;
        static unsigned cached_timeline = 0u;
        static uint8_t cached_assign_valid = 0u;
        static uint32_t cached_assign_generation = 0u;
        static uint64_t cached_lu_seq = 0u;
        static int cached_evident = 0;
        static int have_evident_cache = 0;
        uint32_t key_epoch = fbts ? fbts->epoch : 0u;
        uint16_t key_arfcn = fbts ? fbts->cfg.arfcn : 0u;
        uint8_t key_bsic = fbts ? fbts->cfg.bsic : 0u;
        unsigned key_timeline =
            (cobba_owner && cobba_owner->bts_on && *cobba_owner->bts_on) ?
                1u : 0u;
        uint8_t key_assign_valid =
            fradio ? fradio->rx_assignment.valid : 0u;
        uint32_t key_assign_generation =
            fradio ? fradio->rx_assignment.generation : 0u;
        uint64_t key_lu_seq = fbts ? fbts->lu_accept.seq : 0u;
        GsmBtsRegistrationLedger reg_ledger;
        int reg_ledger_fresh = 0;
        if (have_evident_cache && key_epoch == cached_epoch &&
            key_arfcn == cached_arfcn && key_bsic == cached_bsic &&
            key_timeline == cached_timeline &&
            key_assign_valid == cached_assign_valid &&
            key_assign_generation == cached_assign_generation &&
            key_lu_seq == cached_lu_seq) {
            *valid = (uint8_t)(cached_evident ? 1u : 0u);
        } else {
            cobba_rf_registration_ledger(cobba_owner, &reg_ledger);
            reg_ledger_fresh = 1;
            cached_evident = gsm_bts_registration_served_cell_evident(
                                 &reg_ledger) ? 1 : 0;
            cached_epoch = key_epoch;
            cached_arfcn = key_arfcn;
            cached_bsic = key_bsic;
            cached_timeline = key_timeline;
            cached_assign_valid = key_assign_valid;
            cached_assign_generation = key_assign_generation;
            cached_lu_seq = key_lu_seq;
            have_evident_cache = 1;
            *valid = (uint8_t)(cached_evident ? 1u : 0u);
        }
        if (!*valid && run->reg_run.have_completion) {
            /* The exchange already COMPLETED on this cell and the teardown
             * consumed the live evidence above. Pin serving on the latched
             * completion while the cell is unchanged so the handset
             * stability window can converge post-registration. Barriers
             * clear have_completion, so a reset starts over. */
            /* A cache hit above leaves reg_ledger unfetched; the latched
             * completion compares full cell identity, so fetch it here.
             * Rare path (post-completion + unlocked): exactness first. */
            if (!reg_ledger_fresh) {
                cobba_rf_registration_ledger(cobba_owner, &reg_ledger);
                reg_ledger_fresh = 1;
            }
            *valid = (uint8_t)registration_run_cell_matches(&run->reg_run,
                                                              &reg_ledger);
        }
    }
    return 1;
}
/* (Re)bind the census source after every model_resolve(): MCU firmware is
 * the serving-byte producer on this frontend, so the backend is NATIVE for
 * every profile; an unlocated cell stays fail-closed (UNKNOWN handset). */
static void boot_trace_reg_bind_source(BootTraceRun *run)
{
    RegistrationSourceConfig cfg;
    if (!run)
        return;
    if (!run->reg_run_bound)
        registration_run_init(&run->reg_run, BOOT_TRACE_REG_STABLE_NEEDED, 1u);
    memset(&cfg, 0, sizeof cfg);
    cfg.backend = REGISTRATION_BACKEND_NATIVE;
    cfg.source_epoch = ++run->reg_source_epoch;
    cfg.serving_addr = run->h.mach.mad2.fw.mmi_serving_state;
    cfg.serving_value = (uint8_t)run->h.mach.mad2.fw.mmi_serving_value;
    if (cfg.serving_value == 0u)
        cfg.serving_value = 0x80u;
    cfg.read_byte = boot_trace_reg_read_byte;
    cfg.read_ctx = run->c;
    cfg.serving_valid = boot_trace_reg_serving_valid;
    cfg.serving_ctx = run;
    registration_run_set_sink(&run->reg_run, boot_trace_reg_sink, NULL);
    registration_run_bind_source(&run->reg_run, &cfg);
    run->reg_run_bound = 1;
}

/* A bridge policy fault can terminate the process from inside dct3_step(),
 * before the ARM loop reaches its configured RAMDUMP trigger. Keep only the
 * currently executing run eligible for this exit-time fallback; controlled
 * returns clear it before main exits. */
static BootTraceRun *g_active_run_for_fault_dump;

static void boot_trace_warm_reset_rebind(void *opaque, DCT3Core *core,
                                         Dct3Machine *machine)
{
    BootTraceRun *run = (BootTraceRun *)opaque;
    if (!run || !core || !machine) return;
    emu_set_audio_sink(&machine->mad2, run->audio_sink);
    gui_buzzer_playback_attach(&machine->mad2);
    /* The C54x lifecycle retires core-bound monitor/oracle pointers during the
     * machine reset. Retire and attach the frontend sidecar at this boundary,
     * so the next machine tick can publish against the new backend identity. */
    cosim_console_detach(&g_gui_cosim);
    cosim_console_clear_protocol_actions(&g_gui_cosim);
    (void)cosim_console_bind_machine(&g_gui_cosim, machine);
    (void)cosim_console_try_attach(&g_gui_cosim);
    harness_init(&run->hc, machine, 0, run->SPIN_LIMIT,
                 (int64_t)run->steps + WILD_PC_BOOT_GRACE_STEPS);
}

static int boot_trace_consume_warm_reset(BootTraceRun *run)
{
    MachineWarmResetHooks hooks = {
        NULL,
        boot_trace_warm_reset_rebind,
        run
    };
    MachineWarmResetResult result;
    if (!run || !run->c || !run->h.mach.mad2.reset_request) return 0;
    result = machine_warm_reset(run->c, &run->h.mach, &hooks);
    if (result == MACHINE_WARM_RESET_INVALID) {
        provenance_err("[reset] warm reset request rejected by machine lifecycle\n");
        run->reason = "RESET lifecycle rejected";
        return -1;
    }
    if (result == MACHINE_WARM_RESET_DONE) {
        provenance_out("[reset] firmware request consumed; warm reset complete\n");
        /* Lifecycle boundary: re-arm both observers. The verdict stays RESET;
         * the ledger recorded at CATCH time invalidates this capture. */
        registration_run_barrier(&run->reg_run,
                                 GSM_BTS_REGISTRATION_RESET_BARRIER,
                                 (uint64_t)run->steps);
        return 1;
    }
    return 0;
}

static void ramdump_on_process_exit(void)
{
    BootTraceRun *run = g_active_run_for_fault_dump;
    struct ARMCore *cpu;
    uint32_t pc;

    if (!run || !run->ramdump_path || run->ramdump_done || !run->c)
        return;

    cpu = &run->c->cpu;
    pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
    provenance_err("[ramdump] fault-exit fallback: step=%ld rtc_mono=%llu "
                   "reason=process terminated during active ARM run; "
                   "see preceding typed fault record\n",
                   run->steps,
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
    ramdump_write(run->c, cpu, run->steps, pc, run->ramdump_path);
    memlog_flush(run->ramdump_path);
    callring_flush(run->ramdump_path);
    run->ramdump_done = 1;
}

/* Phase protocol: BT_CONTINUE runs the next phase; BT_EXIT ends main() with
 * *status; BT_REBOOT (GUI only) runs the warm-reboot phase, then re-runs the
 * run and verdict phases with fresh locals. */
enum { BT_CONTINUE = 0, BT_EXIT = 1, BT_REBOOT = 2 };

/* Zero the run context. Every field with an initializer is assigned at its
 * original site; zeroing only fixes the value of never-assigned fields
 * (uninitialized stack garbage before). */
static void boot_trace_run_init(BootTraceRun *run) {
    memset(run, 0, sizeof *run);
    /* Resolve observation subscriptions once here.  No producer reads the
     * environment per step; with no request the session stays absent. */
    observation_request_init(&run->obs_req);
    observation_request_resolve(&run->obs_req);
    /* -1 = no bridge. The memset zero would read as fd 0 (stdin); every close
     * site guards on >= 0, so the sentinel must be established here. */
    run->mbus_fd = -1;
}

/* Phase args: command-line parsing, disassembly probe, header.
 * Was main() lines 1678-1709. Hoisted locals read run->...; the rest are
 * function-local. Returns BT_CONTINUE / BT_EXIT(*status). */
static int boot_trace_phase_args(int argc, char **argv, const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    // Probe mode:  dis <hexaddr> <count>  -- disassemble Thumb in flash and exit.
    if (argc >= 4 && strcmp(argv[1], "dis") == 0) {
        long n; uint8_t* img = slurp(DEFAULT_FW, &n);
        if (!img) { *status = (1); return BT_EXIT; }
        DCT3Core* dc = dct3_core_create();
        dct3_write_bytes(dc, FLASH_BASE, img, (size_t)n);
        int thumb_mode = !(argc >= 5 && strcmp(argv[4], "arm") == 0);
        disasm(dc, (uint32_t)strtoul(argv[2], NULL, 0), atoi(argv[3]), thumb_mode);
        { *status = (0); return BT_EXIT; }
    }
    run->path = argc > 1 ? argv[1] : DEFAULT_FW;
    run->budget = argc > 2 ? atol(argv[2]) : DEFAULT_BUDGET;
#ifdef DCT3_SDL
    // Optional SDL overlay: GUI=1 env or a --gui arg. When on, run effectively
    // unbounded (until window-close / fault); headless behaviour is unchanged.
    run->gui_on = cfg->gui ? atoi(cfg->gui) : 0;
    // GUIQUITAT is an optional absolute ARM-step measurement seam.  Cache it once
    // before entering the run loop; environment reads must stay out of the GUI hot path.
    run->gui_quit_at = UINT64_MAX;
    const char* gui_quit_env = cfg->guiquitat;
    if (gui_quit_env && *gui_quit_env)
        run->gui_quit_at = strtoull(gui_quit_env, NULL, 0);
    run->gui_quit_requested = 0;
    for (int ai = 1; ai < argc; ++ai) if (strcmp(argv[ai], "--gui") == 0) run->gui_on = 1;
    if (run->gui_on) {
        run->budget = 0x7FFFFFFFFFFFFFFFLL;   // run until close/fault
        gui_install_stop_handlers();
    }
#endif

    provenance_out("DCT3 boot trace\n  entry  : 0x%08X (ARM, BE)\n  budget : %ld insns\n  images :\n",
           BOOT_ENTRY, run->budget);
    return BT_CONTINUE;
}

/* Status sink for the pre-boot identity flow: the service formats every line,
 * this edge owns the destination. */
static void rom6_identity_sink(void* ctx, const char* text) {
    (void)ctx;
    fputs(text, stderr);
}

/* Resolve/bake persistent ROM6 identity before machine construction. Install
 * the result as machine runtime identity after machine_init; C54x co-sim also
 * receives the decoded COBBA register values before its first DSP step. */
static void boot_trace_rom6_identity(const BootTraceConfig* cfg, BootTraceRun* run,
                                     long mcu_sz) {
    const char* off = cfg->rom6_identity;
    const char* p5 = cfg->dsp54_cobba_reg5;
    const char* p6 = cfg->dsp54_cobba_reg6;
    Rom6IdentityConfig icfg;
    Rom6IdentityReport rep;
    memset(&icfg, 0, sizeof icfg);
    memset(&rep, 0, sizeof rep);
    icfg.opt_out = off && (*off == '0' || !strcmp(off, "off"));
    icfg.opt_out_value = off;
    icfg.key_lo = (cfg->rom6_key_lo && *cfg->rom6_key_lo)
        ? (uint32_t)strtoul(cfg->rom6_key_lo, NULL, 0) : ROM6_ID_KEY_LO_DEFAULT;
    icfg.key_hi = (cfg->rom6_key_hi && *cfg->rom6_key_hi)
        ? (uint32_t)strtoul(cfg->rom6_key_hi, NULL, 0) : ROM6_ID_KEY_HI_DEFAULT;
    icfg.have_user_regs = (p5 && *p5) || (p6 && *p6);
    icfg.origimei_slot = run->prof->fw.origimei_slot;
    icfg.origimei_journal = run->prof->origimei_journal;
    const IdentitySpec *board = model_boot_identity(run->prof,
        run->c->ram + FLASH_BASE, (size_t)mcu_sz);
    cobba_serial_resolve_msid(board->msid, icfg.dsp_key);
    icfg.emit = rom6_identity_sink;
    icfg.emit_ctx = NULL;
    /* Manifest cache (SEARCH path only): the key is the FNV-1a-64 over the
     * 0x38 identity-block bytes AS FOUND — hashed here, before the flow can
     * bake records over them. A HIT feeds the cached COBBA to the service as
     * a first-try candidate (verify-pass provisions, stale falls through to
     * the full search); a MISS searches, then stores below. The virgin/bake
     * path never consults the cache (it already skips the search); opt-out
     * and undescribed boots do no manifest I/O at all. */
    const char* mdir = (cfg->rom6_manifest && *cfg->rom6_manifest)
        ? cfg->rom6_manifest : ROM6_MANIFEST_DIR_DEFAULT;
    /* Locate only for the manifest's pre-bake content key and the diagnostic
     * security-code report. Identity selection, baking, and bake-only FFS
     * refresh belong to the backend-neutral frontend below. */
    uint32_t block_off = 0;
    int have_block = 0;
    uint32_t ee_file_off = 0;
    size_t ee_len = 0;
    if (run->prof->rom6_identity && model_defaults_to_rom6(run->prof) &&
        run->prof->mem.eeprom_base >= FLASH_BASE) {
        ee_file_off = run->prof->mem.eeprom_base - FLASH_BASE;
        if ((size_t)ee_file_off < (size_t)mcu_sz) {
            ee_len = run->prof->mem.eeprom_size;
            if (ee_len > (size_t)mcu_sz - ee_file_off)
                ee_len = (size_t)mcu_sz - ee_file_off;
            uint32_t rel = 0;
            if (rom6_identity_locate(run->c->ram + FLASH_BASE + ee_file_off,
                                     ee_len, &rel)) {
                block_off = ee_file_off + rel;
                have_block = 1;
            }
        }
    }
    uint8_t* blk_bytes = NULL;
    uint64_t mkey = 0;
    int mhave = 0;
    uint8_t malgo = 0, mcobba[4] = { 0, 0, 0, 0 };
    if (have_block && !icfg.opt_out &&
        (uint64_t)block_off + ROM6_ID_BLOCK_LEN <= (size_t)mcu_sz) {
        blk_bytes = run->c->ram + FLASH_BASE + block_off;
        mkey = rom6_manifest_hash(blk_bytes, ROM6_ID_BLOCK_LEN);
        mhave = rom6_manifest_lookup(mdir, mkey, &malgo, mcobba);
        if (mhave) {
            icfg.have_cached_key = 1;
            icfg.cached_algo = malgo;
            memcpy(icfg.cached_cobba, mcobba, 4);
        }
    }
    if (ee_len && !icfg.opt_out &&
        rom6_audio_provision(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, run->prof->flash_audio_defaults,
            rom6_identity_sink, NULL) < 0)
        rom6_identity_sink(NULL, "[audio-provision] unknown or unsafe audio store; unchanged\n");
    if (ee_len && !icfg.opt_out &&
        rom6_ringing_provision(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, run->prof->ringing_profiles_fnv1a,
            rom6_identity_sink, NULL) < 0)
        rom6_identity_sink(NULL, "[audio-provision] unverified ringing profiles; unchanged\n");
    if (ee_len)
        rom6_identity_prepare(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, board->msid, board->imei14, &icfg, &rep);
    run->rom6_identity = rep;
    run->rom6_identity_resolved = (uint8_t)(
        rep.code == ROM6_ID_CONSISTENT || rep.code == ROM6_ID_BAKED);
    run->rom6_identity_cobba_available = (uint8_t)!icfg.have_user_regs;
    /* The bridge snapshots these registers when initialized, which may happen
     * during machine_init. Publish the recovered key only when no user pin was
     * supplied; explicit partial/full pins stay authoritative for both backends. */
    if (cfg->dsp54_cosim && run->rom6_identity_resolved &&
        !icfg.have_user_regs) {
        uint16_t reg5, reg6;
        char v5[16], v6[16];
        rom6_cobba_regs(rep.cobba, &reg5, &reg6);
        snprintf(v5, sizeof v5, "0x%X", reg5);
        snprintf(v6, sizeof v6, "0x%X", reg6);
        setenv("DSP54_COBBA_REG5", v5, 1);
        setenv("DSP54_COBBA_REG6", v6, 1);
        fprintf(stderr, "[identity] DSP COBBA regs provisioned: REG5=%s REG6=%s "
                "(serial %02X%02X%02X%02X)\n",
                v5, v6, rep.cobba[0], rep.cobba[1], rep.cobba[2], rep.cobba[3]);
    }
    if (have_block && !icfg.opt_out) {
        char code5[6];
        uint8_t enc8[8];
        int cksum_ok = 0;
        static const uint8_t enc_62628[8] =
            { 0xD5,0x40,0x6F,0x0C,0x00,0x00,0x03,0x0D };
        if (rom6_identity_seccode(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
                                  block_off, code5, &cksum_ok)) {
            int have_enc = rom6_identity_seccode_enc(run->c->ram + FLASH_BASE,
                (size_t)mcu_sz, block_off, enc8);
            fprintf(stderr, "[identity] stored security code: %s "
                    "(record checksum %s%s", code5, cksum_ok ? "ok" : "MISMATCH",
                    have_enc ? "; field 0x701 " : ")\n");
            if (have_enc) {
                int i;
                for (i = 0; i < 8; ++i) fprintf(stderr, "%02X", enc8[i]);
                fprintf(stderr, "%s)\n",
                    !memcmp(enc8, enc_62628, 8) ?
                    " DIVERGENT pair: real code 62628" : "");
            }
        } else
            fprintf(stderr, "[identity] stored security code: unreadable "
                    "(virgin slot or foreign layout)\n");
    }
    /* MISS → store: a full-default-range search actually ran (tested>0 rules
     * out the modeled-key fast path and manifest hits) and settled on a key
     * the cache didn't hold. Narrowed ROM6_KEY_LO/HI runs never store, so an
     * A/B range can neither pollute nor evict the full-range entry. */
    if (blk_bytes && rep.code == ROM6_ID_CONSISTENT && rep.tested > 0 &&
        (!cfg->rom6_key_lo || !*cfg->rom6_key_lo) &&
        (!cfg->rom6_key_hi || !*cfg->rom6_key_hi) &&
        !(mhave && malgo == rep.algo && !memcmp(mcobba, rep.cobba, 4)))
        rom6_manifest_store(mdir, mkey, rep.algo, rep.cobba);
}

#include "boot_trace_flasher.h"

static int boot_trace_same_type(const ModelProfile *a, const ModelProfile *b)
{
    if (a == b) return 1;
    const Dct3BoardProduct *p = dct3_board_product(a->name);
    const Dct3BoardProduct *q = dct3_board_product(b->name);
    return p && q && !strcmp(p->type, q->type);
}

static int boot_trace_resolve_board(const BootTraceConfig *cfg, BootTraceRun *run,
                                    size_t mcu_size, bool split_mcu)
{
    Dct3BoardRequest request = {
        .id = cfg->board, .chip = cfg->flashchip, .asic = cfg->flashasic,
        .raw = run->fubu, .cable = cfg->flashport != NULL,
        .flash = run->c->ram + FLASH_BASE, .length = mcu_size
    };
    const ModelProfile *fw = split_mcu ? model_detect_mcu(request.flash, (uint32_t)mcu_size)
                                       : model_detect(request.flash, (uint32_t)mcu_size);
    run->prof = cfg->model ? model_by_name(cfg->model)
              : cfg->board ? dct3_board_model(cfg->board) : fw;
    if (!run->prof) {
        provenance_err("[board] %s\n", cfg->model || cfg->board ? "unknown MODEL or BOARD" :
                       "no supported MCU identification. Select MODEL or BOARD for an unlabelled image.");
        return 0;
    }
    if (fw && !request.raw && !request.cable && !boot_trace_same_type(fw, run->prof)) {
        provenance_err("[board] %s firmware conflicts with receiving model %s\n",
                       fw->name, run->prof->name);
        return 0;
    }
    const char *error = dsp54_resolve_board_from_env(run->prof, request, &run->board,
                                                     &run->board_image);
    if (error) {
        provenance_err("[board] %s rejected before boot: %s\n",
                       run->board_image.has_program_override ? "DSP54_IMAGE" : run->prof->name,
                       error);
        return 0;
    }
    run->board_modeled = !cfg->dsp54_cosim && cfg->hle_cold_boot &&
        !strcmp(cfg->hle_cold_boot, "1") && dsp54_image_request_profile_only(&run->board_image);
    Dsp54ImageSelection selection = machine_select_dsp_image(&run->board,
        run->board_modeled ? NULL : &run->board_image);
    Dsp54ImageResolveError check = machine_check_dsp_image(&run->board, &selection,
        DCT3_HAS_C54X && cfg->dsp54_cosim != NULL);
    if (check) {
        provenance_err("[dspb] DSP54_IMAGE rejected before boot: %s\n",
                       dsp54_image_resolve_error_name(check));
        return 0;
    }
    const Dct3BoardBinding *b = &run->board.board;
    provenance_out("[board] id=%s type=%s busc=%08X asic=%02X mask=rom%u (%s)\n",
                   b->id, b->product->type, b->product->busc, b->fitted_dsp.asic_version,
                   (unsigned)b->fitted_dsp.protocol + 2, b->reason);
    const FlashGeometry nor = machine_flash_geometry(&run->board);
    provenance_out("[nor] id=%04X%04X revision=%s capacity=%u a21=%s\n",
                   nor.id_manufacturer, nor.id_device, dct3_flash_revision_name(nor.revision),
                   nor.size, nor.direct_a21 ? "direct" :
                   dct3_board_a21(b) == BOARD_A21_INVERTED ? "inverted" : "linear");
    if (b->mad || b->assembly) {
        const Dct3Assembly *a = b->assembly;
        const Dct3MadPart *mad = b->mad;
        provenance_out("[mad] family=%s order=%s version=%s code=%s mask=%s source=%s board=%s issue=%s\n",
                       mad ? mad->family : a->processor, mad ? mad->order : "unknown",
                       a && *a->version ? a->version : "unknown",
                       a && *a->component ? a->component : "unknown",
                       mad && mad->inferred ? "inferred" : "documented",
                       mad ? mad->source : a->evidence, a && *a->board ? a->board : "unknown",
                       a && *a->issue ? a->issue : "unknown");
    }
    return 1;
}

static Dsp54ImageResolveError boot_trace_init_machine(BootTraceRun *run, int *modeled)
{
    *modeled = run->board_modeled;
    return machine_init_with_image_request(&run->h.mach, &run->board,
                                           *modeled ? NULL : &run->board_image);
}

/* A download can change the MCU routines without changing the receiving
 * keypad, RF path, display, DSP mask or the fitted memory devices. */
static void boot_trace_resolve_firmware(BootTraceRun *run)
{
    const ModelProfile *fw = model_detect(run->c->ram + FLASH_BASE, run->board.mem.flash_size);
    if (!fw || boot_trace_same_type(fw, run->prof))
        fw = run->prof;
    else
        provenance_out("[board] firmware=%s receiving=%s\n", fw->name, run->board.board.id);
    model_resolve(fw, run->c->ram, DCT3_RAM_MASK, &run->h.mach.mad2.fw);
    gsm_p1_serving_state_bind(fw->name, run->h.mach.mad2.fw.mmi_serving_state,
                              run->h.mach.mad2.fw.mmi_serving_value);
}

static int boot_trace_configure_native_dsp(const BootTraceConfig *cfg, BootTraceRun *run,
                                           int modeled)
{
    Dct3Machine *mach = &run->h.mach;
    if ((cfg->bts_second_arfcn || cfg->bts_second_plmn) &&
        !machine_install_scan_cell(mach, cfg->bts_second_arfcn,
                                    cfg->bts_second_plmn)) {
        provenance_err("[rf] invalid secondary BTS carrier or PLMN\n");
        return -1;
    }
    if (cfg->hle_cold_boot && strcmp(cfg->hle_cold_boot, "1") == 0) {
        int attached = modeled ? machine_attach_profile_dsp_cold_boot(mach)
                               : machine_attach_selected_dsp_cold_boot(mach);
        if (attached != 0) {
            provenance_err("[dspb] HLE_COLD_BOOT requires a supported native stock profile\n");
            return -1;
        }
        provenance_out("[dspb] DSP backend = event-driven cold loader\n");
        if (modeled)
            provenance_out("[dspb] Using model profile without DSP image files\n");
    }
    run->fbus_poll = 0;
    if (!fbus_bridge_attach(&run->fbus, mach, cfg->fbusport, cfg->fbuspty, cfg->fbusbridge))
        return -1;
    if (!mu4_native_attach(&run->mu4, mach, cfg, run->gui_on,
                           observation_wants(&run->obs_req, OBS_FEATURE_MDI_TRACE))) {
        provenance_err("[mu4] music DSP assets, NAND state or backend unavailable\n");
        return -1;
    }
    return 0;
}

static void boot_trace_bind_runtime_identity(BootTraceRun *run)
{
    if (!run->rom6_identity_resolved)
        return;
    const Rom6IdentityReport *id = &run->rom6_identity;
    machine_set_runtime_identity(&run->h.mach, id->msid, id->have_msid, id->cobba,
                                 run->rom6_identity_cobba_available);
}

/* Load firmware, construct the machine and configure the harness. */
static int boot_trace_phase_config(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    if (cfg->dsp54_rom6_rx_conjugate_after ||
        cfg->dsp54_rom6_rx_conjugate_until) {
        if (!boot_trace_config_parse_rx_conjugation_window(
                cfg->dsp54_rom6_rx_conjugate_after,
                cfg->dsp54_rom6_rx_conjugate_until,
                &run->rx_conjugate_after_cycle,
                &run->rx_conjugate_until_cycle)) {
            provenance_err("[rx-conjugate] invalid window: AFTER is required; UNTIL must be unsigned decimal and either 0 or greater than AFTER\n");
            *status = 2;
            return BT_EXIT;
        }
        run->rx_conjugate_pending = 1;
    }
    if (cfg->rf_bts_phase_at) {
        if (!boot_trace_config_parse_rf_bts_phase_at(cfg->rf_bts_phase_at,
                &run->rf_bts_phase_cycle, &run->rf_bts_phase_qs)) {
            provenance_err("[rf-bts-phase] invalid RF_BTS_PHASE_AT (expected master_cycle:offset_quarter_symbols)\n");
            *status = 2;
            return BT_EXIT;
        }
        run->rf_bts_phase_pending = true;
    }
    if (cfg->rf_cell_dbm_at && *cfg->rf_cell_dbm_at) {
        run->rf_cell_dbm_count = boot_trace_config_parse_rf_cell_dbm_at(
            cfg->rf_cell_dbm_at, run->rf_cell_dbm_changes, BOOT_TRACE_RF_CELL_DBM_MAX);
        if (!run->rf_cell_dbm_count) {
            provenance_err("[rf-cell-dbm] invalid RF_CELL_DBM_AT (expected comma-separated master_cycle:arfcn:dbm with increasing cycles)\n");
            *status = 2;
            return BT_EXIT;
        }
    }
    run->c = dct3_core_create();
    if (!run->c) { *status = 1; return BT_EXIT; }
    bool supplied_boot = dct3_load_arm_boot_rom(run->c, DCT3_ARM_BOOT_PATH);
    provenance_out("[arm-boot] %s\n", supplied_boot ? DCT3_ARM_BOOT_PATH : "built-in MAD reset program");
    // Firmware images (FIASCO-unwrapped or raw). MCU (raw .fls or FIASCO .390),
    // then an optional separate PPM language pack, then an optional EEPROM/PMM.
    // The blank EEPROM partition in a raw .fls fails the NVRAM self-test, so a
    // virgin EEPROM is usually needed:  EEPROM=<.pmm>  PPM=<.39x>
    bool split_mcu = false;
    long mcu_sz = 0;
    run->fubu = cfg->fubu && !strcmp(cfg->fubu, "1");
    if (cfg->fubu && !run->fubu) {
        provenance_err("[fubu] use FUBU=1 for a full raw image\n");
        *status = 2; return BT_EXIT;
    }
    if (run->fubu) {
        uint8_t *image = slurp(run->path, &mcu_sz);
        if (!image || mcu_sz < 1 || mcu_sz > DCT3_RAM_SIZE - FLASH_BASE ||
            (cfg->ppm && *cfg->ppm) || (cfg->eeprom && *cfg->eeprom) || cfg->snapshot_in) {
            free(image);
            provenance_err("[fubu] expected one flat image without overlays or snapshots\n");
            *status = 2; return BT_EXIT;
        }
        dct3_write_bytes(run->c, FLASH_BASE, image, (size_t)mcu_sz);
        free(image);
    } else mcu_sz = fw_load(run->c, run->path, FLASH_BASE, &split_mcu);
    if (!mcu_sz) { *status = 2; return BT_EXIT; }

    if (!boot_trace_resolve_board(cfg, run, (size_t)mcu_sz, split_mcu)) {
        *status = 2; return BT_EXIT;
    }
    if (split_mcu && mcu_sz < run->prof->mem.flash_size)
        memset(run->c->ram + FLASH_BASE + mcu_sz, 0xff, run->prof->mem.flash_size - mcu_sz);
    provenance_out("  model  : %s — %s\n", run->prof->name, run->prof->description);
    // Origin rom= is the DSP ROM generation, owned by machine_init
    // (dsp_rom_tag) — never the MCU flash header: retired 2026-10-13.

    // An explicitly empty overlay path (EEPROM=/PPM=) means "no sidecar" —
    // honour it silently instead of slurping "" and scaring the log.
    if (cfg->ppm && cfg->ppm[0] && !fw_load(run->c, cfg->ppm, 0x340000, NULL)) {
        *status = 2;
        return BT_EXIT;
    }
    const long eeprom_span = cfg->eeprom && cfg->eeprom[0]
        ? fw_load(run->c, cfg->eeprom, run->prof->mem.eeprom_base, NULL) : 0;
    if (cfg->eeprom && cfg->eeprom[0] && !eeprom_span) { *status = 2; return BT_EXIT; }
    // Repair the MCU flash-region checksum so a file-patched image (e.g. NokiX
    // kill_faid_check, or any FAID/feature poke) passes the boot integrity check
    // instead of warm-rebooting (reset reason 4). No-op on an unpatched image, so
    // stock boots stay byte-identical. FLASHCKSUM_RAW=1 opts out (A/B the fault).
    if (!run->fubu && !cfg->flashcksum_raw && dct3_fix_mcu_checksum(run->c))
        provenance_out("  cksum  : MCU flash-region checksum repaired (patched image @0x200022)\n");
    // Resolve the persistent identity after image overlays but before machine
    // construction. C54x register publication happens before machine_init because
    // that bridge latches its COBBA identity registers at initialization; the typed
    // machine identity is still installed after machine_init for HLE and snapshots.
    if (!run->fubu && run->prof->rom6_identity && model_defaults_to_rom6(run->prof) &&
        run->prof->mem.eeprom_base >= FLASH_BASE) {
        long flash_span = mcu_sz;
        if (eeprom_span > 0 && run->prof->mem.eeprom_size) {
            const long partition = run->prof->mem.eeprom_size;
            const long end = run->prof->mem.eeprom_base - FLASH_BASE +
                (eeprom_span < partition ? eeprom_span : partition);
            if (end > flash_span)
                flash_span = end;
        }
        boot_trace_rom6_identity(cfg, run, flash_span);
    }
    // Self-test chunk reseal (pinned descriptors, e.g. 3610 TEXT): the
    // firmware's chunk walker warm-resets on a stale stored sum (donor PPM,
    // factory rewrite). Model-gated (all-zero list skips); runs on the
    // loaded image before machine construction, headless and GUI alike.
    {
        int di;
        for (di = 0; !run->fubu && di < 4; ++di) {
            uint32_t desc = run->prof->fw.chunk_descs[di];
            if (!desc) continue;
            {
                int sc = selftest_chunk_reseal(run->c->ram + FLASH_BASE,
                                               (size_t)mcu_sz, FLASH_BASE,
                                               desc);
                if (sc == 1)
                    provenance_out("[selftest] chunk 0x%06X stored resealed to image sum\n",
                                   desc);
                else if (sc == 2)
                    provenance_out("[selftest] chunk 0x%06X stored coherent, untouched\n",
                                   desc);
            }
        }
    }
#ifndef DCT3_RELEASE
    /* Let the programmer see the fully assembled board. Never apply factory
     * overlays, checksums or provisioning again after a verified download. */
    if (!boot_trace_cable(cfg, run)) { *status = 2; return BT_EXIT; }
    // A raw backup skips provisioning. Keep the physical serial bank of
    // its original virtual board when the entire saved partition matches.
    if (run->fubu && run->prof->factory_board) {
        const IdentitySpec *board = model_boot_identity(run->prof,
            run->c->ram + FLASH_BASE, (size_t)mcu_sz);
        if (board == run->prof->factory_board) {
            run->board.identity = *board;
            run->board.identity.use_board_cobba = 1;
        }
    }
#endif
    provenance_out("\n");

    run->h = (Harness) {0};
    run->h.replay_build_supported = run->prof == model_by_name("3310") &&
        dct3_mcu_build_id(run->c->ram + FLASH_BASE, run->board.mem.flash_size) ==
            REPLAY_3310_V579_BUILD_ID;
    {
        int modeled;
        const Dsp54ImageResolveError image_error = boot_trace_init_machine(run, &modeled);
        if (image_error != DSP54_IMAGE_RESOLVE_OK) {
            provenance_err("[dspb] DSP54_IMAGE rejected before boot: %s\n",
                    dsp54_image_resolve_error_name(image_error));
            dct3_core_destroy(run->c);
            run->c = NULL;
            *status = 2;
            return BT_EXIT;
        }
        if (boot_trace_configure_native_dsp(cfg, run, modeled) != 0) {
            dct3_core_destroy(run->c);
            run->c = NULL;
            *status = 2;
            return BT_EXIT;
        }
        /* T3: DSP54_EXEC fails before the first step (T0 freeze). */
        if (dsp_domain_exec_mode() < 0) {
            provenance_err("[dsp-domain] DSP54_EXEC unsupported (inline|threaded)\n");
            *status = 2; return BT_EXIT;
        }
        if (dsp_domain_exec_mode() == 1 &&
            run->h.mach.dsp_composition != DSP_COMPOSITION_C54X) {
            provenance_err("[dsp-domain] DSP54_EXEC=threaded requires native C54x composition\n");
            *status = 2; return BT_EXIT;
        }
        if (dsp_domain_sched_mode() < 0) {
            provenance_err("[dsp-domain] DSP54_THREAD_SCHED unsupported (exact|parallel)\n"); *status = 2; return BT_EXIT;
        }
        dsp_domain_set_codec_pcm_consumer(&run->h.mach,
                                          boot_trace_codec_pcm_consume,
                                          run);
        if (run->h.mach.dsp_image.has_override ||
            run->h.mach.dsp_image.has_protocol_override)
            provenance_out("[dsp-image] path=%s sha1=%s protocol=%u override=%u\n",
                    run->h.mach.dsp_image.program_path,
                    run->h.mach.dsp_image.program_sha1,
                    (unsigned)run->h.mach.dsp_image.protocol,
                    (unsigned)run->h.mach.dsp_image.has_protocol_override);
        boot_trace_bind_runtime_identity(run);
    }
    cosim_console_init(&g_gui_cosim, &g_gui_rx_monitor, &g_gui_tx_monitor);
    (void)cosim_console_bind_machine(&g_gui_cosim, &run->h.mach);
#ifdef DCT3_SDL
    const int gsm_live_peer_gui_enabled = run->gui_on != 0;
#else
    const int gsm_live_peer_gui_enabled = 0;
#endif
    /* The model-neutral peer is a native harness service, not a GUI feature.
     * GUI builds keep their historical peer-first behavior.  Headless policy
     * is resolved below, after all legacy scenario owners are parsed, so this
     * setup has one source of truth and no extra environment scan. */
    const int gsm_live_peer_override = gsm_live_peer_script_env_peer_override();
    run->gsm_live_peer_enabled = gsm_live_peer_override >= 0
        ? gsm_live_peer_override : gsm_live_peer_gui_enabled;
    memset(run->gsm_live_peer_imsi, 0, sizeof run->gsm_live_peer_imsi);
    memset(run->gsm_live_peer_smsc, 0, sizeof run->gsm_live_peer_smsc);
    run->gsm_live_peer_initialized = 0;
    const char *gsm_live_peer_script_path = gsm_live_peer_script_env_path();
    memset(&run->gsm_live_peer_ports, 0, sizeof run->gsm_live_peer_ports);
    memset(&run->gsm_live_peer_cfg, 0, sizeof run->gsm_live_peer_cfg);
    gsm_live_peer_script_init(&run->gsm_live_peer_script);
    run->snapshot_in_path = cfg->snapshot_in;
    if (!sim_host_start(&run->sim_host, &run->h.mach, cfg->sim_profile, cfg->sim_in,
                        cfg->sim_out, cfg->sim_events, run->snapshot_in_path)) {
        *status = 2;
        return BT_EXIT;
    }
    /* GSM_CALL_P1 is intentionally a host-only, opt-in harness.  It consumes
     * physical COBBA ledger evidence after each completed platform tick; it
     * never creates protocol bytes or mutates firmware/RAM. */
    /* GSM_MIXED_CHAIN is deliberately parsed/cached at setup.  The four-leg
     * coordinator owns stream admission, while the existing call/SMS blocks
     * below remain the only protocol owners.  Their active-leg predicates
     * ensure that one and only one adapter consumes each global P1/native
     * observation. */
    const char *gsm_mixed_chain_env = cfg->gsm_mixed_chain;
    run->gsm_mixed_chain_enabled = !run->gsm_live_peer_enabled &&
        gsm_mixed_chain_env && atoi(gsm_mixed_chain_env) == 1;
    gsm_mixed_chain_init(&run->gsm_mixed_chain);
    if (run->gsm_mixed_chain_enabled) {
        if (!gsm_mixed_chain_start(&run->gsm_mixed_chain)) {
            provenance_err("[gsm-mixed] coordinator start rejected\n");
            { *status = (2); return BT_EXIT; }
        }
        /* Handoffs require MCU-consumed D2M sequence and TCH epoch evidence. */
        observation_request_declare(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
        provenance_out("[gsm-mixed] sequence: mt-call-1 -> mo-call-1 -> mo-sms-1 -> "
               "mt-sms-1\n");
    }
    run->h.mach.native_d2m.poll_enabled =
        observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
    run->gsm_p1.rf = &run->h.mach.cobba_rf;
    memset(run->gsm_p1_imsi, 0, sizeof run->gsm_p1_imsi);
    run->gsm_p1_enabled = !run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled ||
         (cfg->gsm_call_p1 && atoi(cfg->gsm_call_p1) == 1));
    run->gsm_p1_target = cfg->gsm_call_p1_count
        ? (unsigned)strtoul(cfg->gsm_call_p1_count, NULL, 0) : 1u;
    if (!run->gsm_p1_target) run->gsm_p1_target = 1u;
    run->gsm_p1_after = cfg->gsm_call_p1_after
        ? strtoull(cfg->gsm_call_p1_after, NULL, 0) : 0;
    run->gsm_p1_rearm_idle_steps = 0;
    const char *gsm_p1_rearm_env = cfg->gsm_call_p1_rearm_idle_steps;
    if (gsm_p1_rearm_env && *gsm_p1_rearm_env) {
        errno = 0;
        char *end = NULL;
        unsigned long long parsed = strtoull(gsm_p1_rearm_env, &end, 0);
        /* Treat a range overflow as the largest representable delay.  A
         * saturated due-step below then fails closed without wrapping into an
         * immediately-eligible provision. */
        run->gsm_p1_rearm_idle_steps = (errno == ERANGE || !end || end == gsm_p1_rearm_env || *end != '\0')
            ? UINT64_MAX : (uint64_t)parsed;
    }
    /* Default dwell for multi-cycle runs: COUNT>1 without an explicit dwell
     * single-shots (rearm due immediately, racing the previous tail).  The
     * dwell stays a test-design parameter (short=stress, long=soak). */
    if ((!gsm_p1_rearm_env || !*gsm_p1_rearm_env) && run->gsm_p1_target > 1u)
        run->gsm_p1_rearm_idle_steps = 5000000u;
    run->gsm_p1_provisioned = 0;
    run->gsm_p1_audio_seen = 0;
    run->gsm_p1_cycle = 0;
    run->gsm_p1_release_seen = 0;
    run->gsm_p1_verdict_done = 0;
    run->gsm_p1_rearm_dwell_pending = 0;
    run->gsm_p1_rearm_due_step = 0;
    run->gsm_p1_previous_source = 0;
    run->gsm_p1_previous_assignment_generation = 0;
    run->gsm_p1_previous_native_config_epoch = 0;
    run->gsm_p1_last_stage = GSM_CALL_IDLE;
    run->gsm_p1_last_reason = GSM_CALL_REASON_NONE;
    run->gsm_p1_service_unavailable = 0;
    run->gsm_p1_last_serving = 0xFFu;
    run->gsm_p1_last_wait_mask = -1;
    gsm_call_p1_init(&run->gsm_p1, NULL, NULL);
    if (run->gsm_p1_enabled) {
        const char *ei = cfg->gsm_call_imsi;
        if (ei && *ei) snprintf(run->gsm_p1_imsi, sizeof run->gsm_p1_imsi, "%s", ei);
        else mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_p1_imsi);
        provenance_out("[gsm-call] opt-in enabled count=%u after-lower-bound=%llu "
               "rearm-idle-steps=%llu imsi=%s "
               "(registration gate: mmi_serving_state==registered)\n",
               run->gsm_p1_target, (unsigned long long)run->gsm_p1_after,
               (unsigned long long)run->gsm_p1_rearm_idle_steps, run->gsm_p1_imsi);
    }
    /* GSM_CALL_MO is a network-side peer for a call originated entirely by
     * the stock keypad/UI/MM/CC path.  All environment reads are cached here;
     * the post-slice service below consumes only physical COBBA/native
     * ledgers and never polls host configuration in the hot path. */
    run->gsm_mo.rf = &run->h.mach.cobba_rf;
    const char *gsm_mo_env = cfg->gsm_call_mo;
    const char *gsm_mo_after_env = cfg->gsm_call_mo_after;
    const char *gsm_mo_alert_env = cfg->gsm_call_mo_alert_frames;
    const char *gsm_mo_count_env = cfg->gsm_call_mo_count;
    const char *gsm_mo_rearm_env = cfg->gsm_call_mo_rearm_idle_steps;
    const char *gsm_mo_network_clear_env = cfg->gsm_call_mo_network_clear;
    /* Expected SETUP digits.  Single source of truth: the REPLAY is the
     * fixture — the digits it dials before the first originate key become
     * the expected number (derived after replay parse below; "c" resets
     * the dial buffer exactly like the MMI).  The 12345 default keeps the
     * stock fixture when MO runs without a replay.  Deliberately NOT an
     * env knob: DEBT-FRONTEND-001 forbids new environment parsing in
     * frontends. */
    strcpy(run->gsm_mo_called_expected_buf, GSM_MO_CALL_DEFAULT_CALLED_NUMBER);
    run->gsm_mo_called_expected = run->gsm_mo_called_expected_buf;
    run->gsm_mo_enabled = !run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled ||
         (gsm_mo_env && atoi(gsm_mo_env) == 1));
    /* Mixed-chain MO legs are user-driven like the MT legs (dial, originate,
     * hangup keys): the MMI must end the call itself to return to standby.
     * Forced network-clear would race the hangup key and leaves the MMI
     * off-standby, so it stays off under the chain unless explicitly
     * requested.  Exception: the 5110 MO MMI never enters
     * any call screen (proven via LCD captures — idle throughout a
     * fully-signaled ACTIVE+voice call), so no MMI hangup is possible
     * and neither objection materializes: there is no race (nothing to
     * race) and the MMI is already in standby.  Opt-in only — default
     * stays MMI-teardown-first, so a future MMI fix reverts by dropping
     * the env. */
    run->gsm_mo_network_clear = !run->gsm_live_peer_enabled &&
        (gsm_mo_network_clear_env && atoi(gsm_mo_network_clear_env) == 1);
    run->gsm_mo_after = gsm_mo_after_env && *gsm_mo_after_env
        ? strtoull(gsm_mo_after_env, NULL, 0) : 0u;
    run->gsm_mo_alert_frames = gsm_mo_alert_env && *gsm_mo_alert_env
        ? (unsigned)strtoul(gsm_mo_alert_env, NULL, 0) : 650u;
    run->gsm_mo_target = gsm_mo_count_env && *gsm_mo_count_env
        ? (unsigned)strtoul(gsm_mo_count_env, NULL, 0) : 1u;
    if (!run->gsm_mo_target) run->gsm_mo_target = 1u;
    run->gsm_mo_rearm_idle_steps = 0u;
    if (gsm_mo_rearm_env && *gsm_mo_rearm_env) {
        errno = 0;
        char *end = NULL;
        unsigned long long parsed = strtoull(gsm_mo_rearm_env, &end, 0);
        run->gsm_mo_rearm_idle_steps =
            (errno == ERANGE || !end || end == gsm_mo_rearm_env || *end != '\0')
                ? UINT64_MAX : (uint64_t)parsed;
    }
    /* Default dwell for multi-cycle runs (same as the P1 path): COUNT>1
     * without an explicit dwell single-shots. */
    if ((!gsm_mo_rearm_env || !*gsm_mo_rearm_env) && run->gsm_mo_target > 1u)
        run->gsm_mo_rearm_idle_steps = 5000000u;
    run->gsm_mo_armed = 0;
    run->gsm_mo_verdict_done = 0;
    run->gsm_mo_cycle_pass = 0;
    run->gsm_mo_release_seen = 0;
    run->gsm_mo_rearm_dwell_pending = 0;
    run->gsm_mo_rearm_due_step = 0u;
    run->gsm_mo_wcrd_guard_stamp = 0u;
    run->gsm_mo_wcrd_guard_seq = 0u;
    run->gsm_mo_cycle = 0u;
    run->gsm_mo_previous_source = 0u;
    run->gsm_mo_previous_assignment_generation = 0u;
    run->gsm_mo_previous_native_config_epoch = 0u;
    run->gsm_mo_last_wait_mask = -1;
    run->gsm_mo_ring_started = 0;
    run->gsm_mo_ring_stopped = 0;
    run->gsm_mo_network_clear_requested = 0;
    run->gsm_mo_last_state = GSM_MO_CALL_READY;
    gsm_mo_call_p1_init(&run->gsm_mo, run->gsm_mo_alert_frames);
    if (run->gsm_mo_enabled &&
        !gsm_mo_call_p1_configure_called_number(&run->gsm_mo,
                                                run->gsm_mo_called_expected)) {
        provenance_err("[gsm-mo] internal: stock called-number default rejected\n");
        { *status = (2); return BT_EXIT; }
    }
    if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->gsm_p1_enabled) {
        provenance_err("[gsm-mo] GSM_CALL_MO and GSM_CALL_P1 are mutually exclusive\n");
        { *status = (2); return BT_EXIT; }
    }

    /* GSM_SMS_LOOPBACK composes the proven MO and MT physical peers without
     * allowing concurrent P1 consumption.  The delay is BTS air time: the
     * 1020-frame default is twenty 51-frame multiframes (4.7088 seconds).
     * Cache both knobs outside the hot loop. */
    const char *gsm_sms_loopback_env = cfg->gsm_sms_loopback;
    const char *gsm_sms_loopback_delay_env =
        cfg->gsm_sms_loopback_delay_frames;
    run->gsm_sms_loopback_enabled = !run->gsm_live_peer_enabled &&
        gsm_sms_loopback_env && atoi(gsm_sms_loopback_env) == 1;
    run->gsm_sms_loopback_delay_frames =
        gsm_sms_loopback_delay_env && *gsm_sms_loopback_delay_env
            ? strtoull(gsm_sms_loopback_delay_env, NULL, 0) : 1020u;
    run->gsm_sms_loopback_failed = 0;
    run->gsm_sms_loopback_verdict_done = 0;
    run->gsm_sms_loopback_mo_p1_sequence = 0u;
    run->gsm_sms_loopback_mo_native_sequence = 0u;
    run->gsm_sms_loopback_mo_source_sequence = 0u;
    memset(&run->gsm_sms_loopback, 0, sizeof run->gsm_sms_loopback);
    if (run->gsm_sms_loopback_enabled &&
        (run->gsm_sms_loopback_delay_frames < 650u ||
         run->gsm_sms_loopback_delay_frames > 1084u ||
         !gsm_sms_loopback_init(&run->gsm_sms_loopback,
                                run->gsm_sms_loopback_delay_frames))) {
        provenance_err("[gsm-loopback] delay must be 650..1084 GSM frames (3..5 seconds)\n");
        { *status = (2); return BT_EXIT; }
    }
    if (!run->gsm_sms_loopback_enabled && gsm_sms_loopback_delay_env &&
        *gsm_sms_loopback_delay_env) {
        provenance_err("[gsm-loopback] GSM_SMS_LOOPBACK_DELAY_FRAMES requires GSM_SMS_LOOPBACK=1\n");
        { *status = (2); return BT_EXIT; }
    }

    /* GSM_MO_SMS is the network peer for a submission originated by the
     * unmodified stock composer.  Configuration selects only the network
     * outcome; recipient, text, SMSC, UI verdict and SIM writes remain
     * firmware-owned observations.  Cache every knob here, outside the hot
     * event loop. */
    run->gsm_mo_sms.rf = &run->h.mach.cobba_rf;
    const char *gsm_mo_sms_env = cfg->gsm_mo_sms;
    const char *gsm_mo_sms_after_env = cfg->gsm_mo_sms_after;
    const char *gsm_mo_sms_result_env = cfg->gsm_mo_sms_result;
    const char *gsm_mo_sms_error_env = cfg->gsm_mo_sms_rp_error;
    const char *gsm_mo_sms_cause_env = cfg->gsm_mo_sms_rp_cause;
    const char *entry = cfg->gsm_mo_sms_entry;
    bool t9 = run->prof == model_by_name("3310") || run->prof == model_by_name("3315");
    if (entry && *entry) {
        if (!strcmp(entry, "t9"))
            t9 = true;
        else if (!strcmp(entry, "multitap"))
            t9 = false;
        else {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS_ENTRY expects t9 or multitap\n");
            { *status = (2); return BT_EXIT; }
        }
    }
    run->gsm_mo_sms_fixture_text = t9 ? "Hello" : "HELLO";
    run->gsm_mo_sms_after = gsm_mo_sms_after_env && *gsm_mo_sms_after_env
        ? strtoull(gsm_mo_sms_after_env, NULL, 0) : 0u;
    run->gsm_mo_sms_enabled = !run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
         (gsm_mo_sms_env && atoi(gsm_mo_sms_env) == 1));
    run->gsm_mo_sms_armed = 0;
    run->gsm_mo_sms_arm_failed = 0;
    run->gsm_mo_sms_verdict_done = 0;
    run->gsm_mo_sms_link_reported = 0;
    run->gsm_mo_sms_release_reported = 0;
    run->gsm_mo_sms_payload_checked = 0;
    run->gsm_mo_sms_payload_ok = 0;
    run->gsm_mo_sms_verdict_pass = 0;
    run->gsm_mo_sms_retired = 0;
    run->gsm_mo_sms_disc_ledger_seen = 0;
    run->gsm_mo_sms_disc_ledger_lost = 0;
    run->gsm_mo_sms_last_wait_mask = -1;
    run->gsm_mo_sms_release_wait_mask = -1;
    /* Previous MO auto-arm editor-gate outcome for the edge-triggered
     * decision log (-1 until the first gate evaluation). */
    run->gsm_mo_sms_editor_last = -1;
run->gsm_mixed_update_floor = 0u;
run->gsm_mixed_mt_ef_sms_seen = 0;
run->gsm_mixed_mt_ef_sms_unread = 0;
run->gsm_mixed_mt_ef_sms_payload = 0;
run->gsm_mixed_mt_ui_envelope_seen = 0;
run->gsm_mixed_mo_ef_smss_seen = 0;
run->gsm_mixed_mo_ui_result_seen = 0;
run->gsm_mixed_mo_sms_c_exit_count = 0;
run->gsm_mixed_mo_sms_home_origin_seen = 0;
run->gsm_mixed_mo_sms_clean_start = 0;
run->gsm_mixed_mo2_c_exit_count = 0;
run->gsm_mixed_mo2_home_seen = 0;
run->gsm_mixed_mo_editor_seen = 0;
run->gsm_mixed_update_seen = 0u;
run->gsm_mixed_runtime_fault = 0;
    memset(&run->gsm_mo_sms_cfg, 0, sizeof run->gsm_mo_sms_cfg);
    run->gsm_mo_sms_cfg.outcome = GSM_MO_SMS_OUTCOME_SUCCESS;
    if (run->gsm_mo_sms_enabled) {
        int select_error = gsm_mo_sms_error_env &&
            atoi(gsm_mo_sms_error_env) == 1;
        if (gsm_mo_sms_result_env && *gsm_mo_sms_result_env) {
            if (!strcmp(gsm_mo_sms_result_env, "success")) {
                if (select_error) {
                    provenance_err("[gsm-mo-sms] conflicting success/RP-error outcome knobs\n");
                    { *status = (2); return BT_EXIT; }
                }
            } else if (!strcmp(gsm_mo_sms_result_env, "rp-error") ||
                       !strcmp(gsm_mo_sms_result_env, "error")) {
                select_error = 1;
            } else {
                provenance_err("[gsm-mo-sms] GSM_MO_SMS_RESULT must be success or rp-error\n");
                { *status = (2); return BT_EXIT; }
            }
        }
        if (select_error) {
            unsigned long cause = 21u;
            if (gsm_mo_sms_cause_env && *gsm_mo_sms_cause_env) {
                char *end = NULL;
                errno = 0;
                cause = strtoul(gsm_mo_sms_cause_env, &end, 0);
                if (errno == ERANGE || !end || end == gsm_mo_sms_cause_env ||
                    *end != '\0' || cause > 127u) {
                    provenance_err("[gsm-mo-sms] GSM_MO_SMS_RP_CAUSE must be a seven-bit RP cause (0..127)\n");
                    { *status = (2); return BT_EXIT; }
                }
            }
            run->gsm_mo_sms_cfg.outcome = GSM_MO_SMS_OUTCOME_RP_ERROR;
            run->gsm_mo_sms_cfg.rp_error_cause = (uint8_t)cause;
        } else if (gsm_mo_sms_cause_env && *gsm_mo_sms_cause_env) {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS_RP_CAUSE requires an RP-error outcome\n");
            { *status = (2); return BT_EXIT; }
        }
        if (run->gsm_sms_loopback_enabled &&
            run->gsm_mo_sms_cfg.outcome != GSM_MO_SMS_OUTCOME_SUCCESS) {
            provenance_err("[gsm-loopback] the MO leg requires network RP-ACK success\n");
            { *status = (2); return BT_EXIT; }
        }
        if (!run->gsm_mixed_chain_enabled && (run->gsm_p1_enabled || run->gsm_mo_enabled)) {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS is mutually exclusive with GSM_CALL_P1/GSM_CALL_MO\n");
            { *status = (2); return BT_EXIT; }
        }
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] network outcome configuration rejected\n");
            { *status = (2); return BT_EXIT; }
        }
        provenance_out("[gsm-mo-sms] opt-in enabled after-lower-bound=%llu outcome=%s cause=%02X "
               "fixture=stock-UI/12345/%s/SMSC:+1234567890 "
               "(registration gate: mmi_serving_state==registered)\n",
               (unsigned long long)run->gsm_mo_sms_after,
               run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                   ? "success" : "rp-error",
               run->gsm_mo_sms_cfg.rp_error_cause, run->gsm_mo_sms_fixture_text);
        if (run->gsm_sms_loopback_enabled)
            provenance_out("[gsm-loopback] opt-in delay_frames=%llu delay_qs=%llu "
                   "fixture=self:12345/HELLO state=%s\n",
                   (unsigned long long)run->gsm_sms_loopback.delay_frames,
                   (unsigned long long)run->gsm_sms_loopback.delay_qs,
                   gsm_sms_loopback_state_name(run->gsm_sms_loopback.state));
    } else {
        memset(&run->gsm_mo_sms, 0, sizeof run->gsm_mo_sms);
    }
if (run->gsm_mixed_chain_enabled)
        run->gsm_mixed_update_floor = run->gsm_mixed_update_seen = run->h.mach.mad2.sim.card.update.serial;

    /* GSM_MT_SMS is a physical, event-fed MT-SMS prelude.  Keep every
     * configuration read at setup time: the ARM/RF hot path must only consume
     * immutable adapter state and the one shared P1 stream.  The mode is
     * mutually exclusive with both call harnesses because each owns the same
     * handset P1 transaction. */
    run->gsm_mt_sms.rf = &run->h.mach.cobba_rf;
    memset(run->gsm_mt_sms_imsi, 0, sizeof run->gsm_mt_sms_imsi);
    memset(run->gsm_mt_sms_from, 0, sizeof run->gsm_mt_sms_from);
    memset(run->gsm_mt_sms_smsc, 0, sizeof run->gsm_mt_sms_smsc);
    run->gsm_mt_sms_after = 0u;
    run->gsm_mt_sms_enabled = 0;
    run->gsm_mt_sms_armed = 0;
    run->gsm_mt_sms_arm_failed = 0;
    run->gsm_mt_sms_verdict_done = 0;
    run->gsm_mt_sms_verdict_pass = 0;
    run->gsm_mt_sms_link_reported = 0;
    run->gsm_mt_sms_release_reported = 0;
    run->gsm_mt_sms_last_wait_mask = -1;
    run->gsm_mt_sms_release_wait_mask = -1;
    const char *gsm_mt_sms_env = cfg->gsm_mt_sms;
    const char *gsm_mt_sms_from_env = cfg->gsm_mt_sms_from;
    const char *gsm_mt_sms_smsc_env = cfg->gsm_mt_sms_smsc;
    const char *gsm_mt_sms_ti_env = cfg->gsm_mt_sms_ti;
    const char *gsm_mt_sms_mr_env = cfg->gsm_mt_sms_mr;
    const char *gsm_mt_sms_scts_env = cfg->gsm_mt_sms_scts;
    const char *gsm_mt_sms_text_env = cfg->gsm_mt_sms_text;
    const char *gsm_mt_sms_imsi_env = cfg->gsm_mt_sms_imsi;
    const char *gsm_mt_sms_after_env = cfg->gsm_mt_sms_after;
    const char *gsm_mt_sms_cp_iei_env = cfg->gsm_mt_sms_cp_iei;
    run->gsm_mt_sms_imsi_overridden = gsm_mt_sms_imsi_env && *gsm_mt_sms_imsi_env;
    if (!run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
         (gsm_mt_sms_env && atoi(gsm_mt_sms_env) == 1)))
        run->gsm_mt_sms_enabled = 1;
    if (!run->gsm_mixed_chain_enabled && run->gsm_mt_sms_enabled &&
        (run->gsm_p1_enabled || run->gsm_mo_enabled ||
         (run->gsm_mo_sms_enabled && !run->gsm_sms_loopback_enabled))) {
        provenance_err("[gsm-sms] GSM_MT_SMS is mutually exclusive with call/MO-SMS harnesses\n");
        { *status = (2); return BT_EXIT; }
    }
    memset(&run->gsm_mt_sms_cfg, 0, sizeof run->gsm_mt_sms_cfg);
    snprintf(run->gsm_mt_sms_from, sizeof run->gsm_mt_sms_from, "%s",
             gsm_mt_sms_from_env && *gsm_mt_sms_from_env ? gsm_mt_sms_from_env : "12345");
    snprintf(run->gsm_mt_sms_smsc, sizeof run->gsm_mt_sms_smsc, "%s",
             gsm_mt_sms_smsc_env && *gsm_mt_sms_smsc_env ? gsm_mt_sms_smsc_env : "98765");
    run->gsm_mt_sms_cfg.originator.digits = run->gsm_mt_sms_from;
    run->gsm_mt_sms_cfg.smsc.digits = run->gsm_mt_sms_smsc;
    run->gsm_mt_sms_cfg.cp_ti = gsm_mt_sms_ti_env && *gsm_mt_sms_ti_env
        ? (uint8_t)(strtoul(gsm_mt_sms_ti_env, NULL, 0) & 7u) : 0u;
    /* The physical NSE-1 peer passes the compact CP envelope to its RP parser.
     * Keep the normative IEI-bearing form as an explicit standards A/B. */
    run->gsm_mt_sms_cfg.cp_data_normative_iei =
        gsm_mt_sms_cp_iei_env && atoi(gsm_mt_sms_cp_iei_env) == 1;
    run->gsm_mt_sms_cfg.rp_mr = gsm_mt_sms_mr_env && *gsm_mt_sms_mr_env
        ? (uint8_t)strtoul(gsm_mt_sms_mr_env, NULL, 0) : 0x5Au;
    {
        static const uint8_t default_scts[7] =
            { 0x52u, 0x80u, 0x21u, 0x21u, 0x30u, 0x00u, 0x00u };
        memcpy(run->gsm_mt_sms_cfg.scts, default_scts, sizeof default_scts);
        if (gsm_mt_sms_scts_env &&
            !gsm_mt_sms_parse_scts(gsm_mt_sms_scts_env, run->gsm_mt_sms_cfg.scts)) {
            provenance_err("[gsm-sms] GSM_MT_SMS_SCTS requires exactly seven octets (0..255)\n");
            if (run->gsm_mt_sms_enabled) { *status = (2); return BT_EXIT; }
        }
    }
    {
        const char *text = gsm_mt_sms_text_env;
        if (!text || !*text) text = "HELLO";
        size_t n = strlen(text);
        if (n > sizeof run->gsm_mt_sms_ud) n = sizeof run->gsm_mt_sms_ud;
        for (size_t i = 0; i < n; ++i)
            run->gsm_mt_sms_ud[i] = (uint8_t)text[i] & 0x7Fu;
        run->gsm_mt_sms_cfg.septets = run->gsm_mt_sms_ud;
        run->gsm_mt_sms_cfg.septet_count = n;
    }
    if (run->gsm_mt_sms_enabled) {
        const char *ei = gsm_mt_sms_imsi_env;
        if (ei && *ei) snprintf(run->gsm_mt_sms_imsi, sizeof run->gsm_mt_sms_imsi, "%s", ei);
        else mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_mt_sms_imsi);
        run->gsm_mt_sms_after = gsm_mt_sms_after_env && *gsm_mt_sms_after_env
            ? strtoull(gsm_mt_sms_after_env, NULL, 0) : 0u;
        if (run->gsm_sms_loopback_enabled && gsm_mt_sms_after_env &&
            *gsm_mt_sms_after_env) {
            provenance_err("[gsm-loopback] MT arming is owned by the air-time delay; remove GSM_MT_SMS_AFTER\n");
            { *status = (2); return BT_EXIT; }
        }
        if (!gsm_mt_sms_imsi_valid(run->gsm_mt_sms_imsi)) {
            provenance_err("[gsm-sms] invalid IMSI '%s'\n", run->gsm_mt_sms_imsi);
            { *status = (2); return BT_EXIT; }
        }
        if (!gsm_mt_sms_adapter_init(&run->gsm_mt_sms, &run->gsm_mt_sms_cfg)) {
            provenance_err("[gsm-sms] configuration rejected (from=%s smsc=%s text-len=%zu)\n",
                    run->gsm_mt_sms_from, run->gsm_mt_sms_smsc, run->gsm_mt_sms_cfg.septet_count);
            { *status = (2); return BT_EXIT; }
        } else {
            if (run->gsm_sms_loopback_enabled &&
                (strcmp(run->gsm_mt_sms_from, "12345") != 0 ||
                 run->gsm_mt_sms_cfg.septet_count != 5u ||
                 memcmp(run->gsm_mt_sms_ud, "HELLO", 5u) != 0)) {
                provenance_err("[gsm-loopback] MT leg must deliver HELLO from fixture number 12345\n");
                { *status = (2); return BT_EXIT; }
            }
            provenance_out("[gsm-sms] opt-in enabled after-lower-bound=%llu imsi=%s from=%s smsc=%s "
                   "text-len=%zu ti=%u mr=%u cp-envelope=%s "
                   "(registration gate: mmi_serving_state==registered)\n",
                   (unsigned long long)run->gsm_mt_sms_after, run->gsm_mt_sms_imsi,
                   run->gsm_mt_sms_from, run->gsm_mt_sms_smsc,
                   run->gsm_mt_sms_cfg.septet_count, run->gsm_mt_sms_cfg.cp_ti,
                   run->gsm_mt_sms_cfg.rp_mr,
                   run->gsm_mt_sms_cfg.cp_data_normative_iei ? "normative-iei" : "compact");
        }
    } else {
        memset(&run->gsm_mt_sms, 0, sizeof run->gsm_mt_sms);
    }
    /* Give both observation streams to the native peer when no legacy
     * headless scenario claimed them. GUI selection was resolved above. */
    if (!run->gsm_live_peer_enabled &&
        !run->gsm_mixed_chain_enabled && !run->gsm_p1_enabled &&
        !run->gsm_mo_enabled && !run->gsm_sms_loopback_enabled &&
        !run->gsm_mo_sms_enabled && !run->gsm_mt_sms_enabled &&
        gsm_live_peer_override != 0)
        run->gsm_live_peer_enabled = 1;
    if (run->gsm_live_peer_enabled) {
        if (!gsm_live_peer_configure_machine(
                &run->gsm_live_peer_cfg, &run->gsm_live_peer_ports, &run->h.mach,
                run->gsm_live_peer_imsi, sizeof run->gsm_live_peer_imsi,
                run->gsm_live_peer_smsc, sizeof run->gsm_live_peer_smsc)) {
            provenance_err("[gsm-live-peer] host fixture/port setup failed\n");
            { *status = (2); return BT_EXIT; }
        }
        run->gsm_live_peer_cfg.mo_call_alert_dwell_frames =
            gsm_live_peer_gui_enabled && run->prof == model_by_name("3310")
                ? (gsm_mo_alert_env && *gsm_mo_alert_env ? run->gsm_mo_alert_frames : 1u) : 650u;
        run->gsm_live_peer_initialized = gsm_live_peer_init(&run->gsm_live_peer,
                                                       &run->gsm_live_peer_cfg);
        if (!run->gsm_live_peer_initialized) {
            provenance_err("[gsm-live-peer] initialization rejected: %s\n",
                    gsm_live_peer_reason_name(run->gsm_live_peer.reason));
            { *status = (2); return BT_EXIT; }
        }
        cosim_console_bind_live_peer(&g_gui_cosim, &run->gsm_live_peer);
#ifndef DCT3_RELEASE
        boot_trace_link_init(run);
#endif
        boot_trace_live_peer_bind_owner(run, false);
        provenance_out("[gsm-live-peer] native peer armed imsi=%s smsc=%s\n",
               run->gsm_live_peer_imsi, run->gsm_live_peer_smsc);
    }
    if (gsm_live_peer_script_path && *gsm_live_peer_script_path) {
        if (!run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized) {
            provenance_err("[gsm-live-script] requires the native live peer and "
                    "cannot share P1/native ownership with a legacy scenario\n");
            { *status = (2); return BT_EXIT; }
        }
        if (!gsm_live_peer_script_load(&run->gsm_live_peer_script,
                                              gsm_live_peer_script_path))
            { *status = (2); return BT_EXIT; }
        provenance_out("[gsm-live-script] loaded %u action(s) from %s "
               "(cycle-ordered; cycle=rtc_mono)\n",
               gsm_live_peer_script_count(&run->gsm_live_peer_script), gsm_live_peer_script_path);
    }
    /* MO auto-arm: no MO* knob passed and no other GSM harness owns the
     * P1 stream (the live peer resolved above, after all legacy owners).
     * The knob set is the GsmMoAutoArm contract in harness/mixed_chain.h;
     * presence reuses the cached environment reads above.  Auto mode
     * enables the MO call adapter with stock defaults and re-arms it after
     * every MO completion; any MO* knob keeps this disengaged and the
     * knob-driven path below byte-identical. */
    run->gsm_mo_knobs_present =
        gsm_mo_env || gsm_mo_after_env || gsm_mo_alert_env ||
        gsm_mo_count_env || gsm_mo_rearm_env || gsm_mo_network_clear_env ||
        gsm_mo_sms_env || gsm_mo_sms_after_env || gsm_mo_sms_result_env ||
        gsm_mo_sms_error_env || gsm_mo_sms_cause_env;
    run->gsm_mo_other_harness =
        run->gsm_live_peer_enabled || run->gsm_mixed_chain_enabled ||
        run->gsm_p1_enabled || run->gsm_sms_loopback_enabled ||
        run->gsm_mo_sms_enabled || run->gsm_mt_sms_enabled;
    /* GSM_MO_AUTO=0 is the opt-out override: it forces the manual path
     * even with no knobs.  Unset and any other value behave as before —
     * there is deliberately no force-on mode, since forcing auto with
     * knobs present would silently discard knob configuration.  One new
     * environment read here (DEBT-FRONTEND-001 rebase 254->255), cached
     * once and reused by both policy instances below. */
    const char *gsm_mo_auto_env = cfg->gsm_mo_auto;
    run->gsm_mo_auto_disabled =
        gsm_mo_auto_parse_override(gsm_mo_auto_env);
    gsm_mo_auto_arm_init(&run->gsm_mo_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    /* The SMS adapter owns a separate policy instance (separate
     * arm/complete/rearm state from the call adapter) fed by the same
     * once-computed signals. */
    gsm_mo_auto_arm_init(&run->gsm_mo_sms_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    run->gsm_mo_auto = gsm_mo_auto_arm_mode(&run->gsm_mo_auto_policy);
    run->gsm_mo_sms_auto = gsm_mo_auto_arm_mode(&run->gsm_mo_sms_auto_policy);
    /* Log the mode decision once: both instances share the inputs, so one
     * line covers both.  When several off-signals apply, the explicit
     * override is reported first, then knobs, then another harness. */
    provenance_out("[gsm-mo] auto-arm mode=%s signal=%s\n",
           run->gsm_mo_auto ? "on" : "off",
           run->gsm_mo_auto ? "none" :
           run->gsm_mo_auto_disabled ? "override" :
           run->gsm_mo_knobs_present ? "knobs" : "other-harness");
    if (run->gsm_mo_auto) {
        run->gsm_mo_enabled = 1;
        /* Same deterministic dwell as the COUNT>1 knob default: an
         * immediate re-arm races the previous tail. */
        run->gsm_mo_rearm_idle_steps = 5000000u;
        if (!gsm_mo_call_p1_configure_called_number(&run->gsm_mo,
                                                    run->gsm_mo_called_expected)) {
            provenance_err("[gsm-mo] internal: stock called-number default rejected\n");
            { *status = (2); return BT_EXIT; }
        }
        provenance_out("[gsm-mo] auto-arm engaged (no MO* knobs; re-arm after every MO)\n");
    }
    if (run->gsm_mo_sms_auto) {
        /* Same stock defaults as the knob path with GSM_MO_SMS=1 and no
         * outcome knobs (SUCCESS, cause 00, no after bound).  The adapter
         * was zeroed by the disabled path above, so rebind the owned RF
         * instance before init.  The arm stays editor-gated below: an
         * ungated arm would hijack a voice-call RACH. */
        run->gsm_mo_sms_enabled = 1;
        run->gsm_mo_sms.rf = &run->h.mach.cobba_rf;
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] internal: stock network outcome rejected\n");
            { *status = (2); return BT_EXIT; }
        }
        provenance_out("[gsm-mo-sms] auto-arm engaged (no MO* knobs; editor-gated; "
               "re-arm after every MO-SMS)\n");
        provenance_out("[gsm-mo-sms] opt-in enabled after-lower-bound=%llu outcome=%s cause=%02X "
               "fixture=stock-UI/12345/%s/SMSC:+1234567890 "
               "(registration gate: mmi_serving_state==registered)\n",
               (unsigned long long)run->gsm_mo_sms_after,
               run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                   ? "success" : "rp-error",
               run->gsm_mo_sms_cfg.rp_error_cause, run->gsm_mo_sms_fixture_text);
    }
    if (run->gsm_mo_network_clear && !run->gsm_mo_enabled) {
        provenance_err("[gsm-mo] GSM_CALL_MO_NETWORK_CLEAR requires GSM_CALL_MO=1\n");
        run->gsm_mo_network_clear = 0;
    } else if (run->gsm_mo_network_clear) {
        provenance_out("[gsm-mo] network-clear enabled (ACTIVE -> physical RELEASED/idle checkpoint)\n");
    }
    // Single env-read point for GUI warm-reboot knobs: cached here, reused by
    // the warm-reboot phase (no setenv touches these mid-process, so values persist).
    run->verbose_env = cfg->verbose;
    run->ccverbose_env = cfg->ccverbose;
    boot_power_init(&run->power_events, &run->h.mach, cfg);
#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    run->power_events.flasher = run->flasher;
#endif
    run->verbose_all = run->verbose_env ? 1 : 0;
    run->h.mach.mad2.verbose = run->ccverbose_env ? (int)atol(run->ccverbose_env) : 60;
    /* W3: the per-access I/O histogram exists only with a subscription
     * (IOHIST/VERBOSE). Unsubscribed runs allocate nothing and the hot
     * on_read/on_write paths skip counting entirely. */
    run->h.iohist_on = observation_wants(&run->obs_req, OBS_FEATURE_IOHIST) ? 1 : 0;
    if (run->h.iohist_on) {
        run->h.rd = calloc(HIST_SIZE, sizeof(uint32_t));
        run->h.wr = calloc(HIST_SIZE, sizeof(uint32_t));
        run->h.last = calloc(HIST_SIZE, sizeof(uint32_t));
    } else {
        run->h.rd = run->h.wr = run->h.last = NULL;
    }
    run->h.verbose = run->verbose_all ? 120 : 0;
    run->h.mach.mad2.mem = run->c->ram;             // flash device programs into the core's backing
    run->h.mach.mad2.mem_mask = DCT3_RAM_MASK;
    machine_roller_reset(&run->h.mach, &run->roller_phase);
    // Resolve firmware-build addresses (signatures over the loaded image, profile
    // fallbacks otherwise) into h.mach.mad2.fw.
    boot_trace_resolve_firmware(run);
    boot_trace_reg_bind_source(run);
    dct3_set_io_hooks(run->c, &run->h, IO_LO, IO_HI, on_read, on_write);
    const ModelProfile *receiver = run->h.mach.mad2.model;
    dct3_set_io_range2(run->c, receiver->mem.flash_base,
                       receiver->mem.flash_base + receiver->mem.flash_size);  // flash chip (device-owned)
    dct3_set_io2_fetch_hook(run->c, &run->h.mach, machine_flash_fetch_words);
    dct3_set_bus_timing(run->c, receiver->board.timing);

    return BT_CONTINUE;
}

static const char *rx_conjugation_request_status_name(
        Dsp54RxConjugationRequestStatus status)
{
    switch (status) {
    case DSP54_RX_CONJUGATION_REQUEST_ENABLED: return "enabled";
    case DSP54_RX_CONJUGATION_REQUEST_NOT_C54_BACKEND: return "not-c54-backend";
    case DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND: return "not-bound";
    case DSP54_RX_CONJUGATION_REQUEST_BEFORE_TARGET: return "before-target";
    case DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED: return "already-enabled";
    case DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY: return "refused-policy";
    case DSP54_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED: return "allocation-failed";
    case DSP54_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH: return "clock-mismatch";
    default: return "unknown-status";
    }
}

/* Phase setup: boot entry, pre-loop arming, GUI init.
 * Was main() lines 2447-2945. Hoisted locals read run->...; the rest are
 * function-local. Returns BT_CONTINUE / BT_EXIT(*status). */
static bool boot_trace_has_native_dsp(const BootTraceRun *run)
{
    return run->h.mach.dsp_composition == DSP_COMPOSITION_C54X ||
           run->h.mach.dsp_composition == DSP_COMPOSITION_EVENT;
}

static int boot_trace_configure_bts_cipher(const BootTraceConfig *cfg, BootTraceRun *run)
{
    const char *mode = cfg->gsm_bts_cipher;
    if (!mode || !strcmp(mode, "A5/0"))
        return 1;
    if (strcmp(mode, "A5/1") != 0 || !boot_trace_has_native_dsp(run)) {
        provenance_err("[gsm-cipher] A5/1 requires a cipher-capable native DSP backend\n");
        return 0;
    }
    uint8_t challenge[16];
    const char *fixture = cfg->replay_bts_rand;
    FILE *entropy = fopen(fixture ? fixture : "/dev/urandom", "rb");
    if (!entropy) {
        provenance_err("[gsm-cipher] could not open RAND input\n");
        return 0;
    }
    const size_t got = fread(challenge, 1, sizeof challenge, entropy);
    const bool exact = !fixture || (fgetc(entropy) == EOF && !ferror(entropy));
    fclose(entropy);
    if (got != sizeof challenge || !exact) {
        provenance_err("[gsm-cipher] RAND input must supply exactly 16 bytes for replay\n");
        return 0;
    }
    gsm_live_peer_test_auth(&run->h.mach.cobba_rf.bts.registration_auth, challenge);
    provenance_out("[gsm-cipher] A5/1 registration enabled\n");
    return 1;
}

static int boot_trace_configure_bts_time(const BootTraceConfig *cfg, BootTraceRun *run)
{
    const char *mode = cfg->gsm_bts_time;
    GsmMmNetworkTime network_time = {.year2 = 1, .month = 1, .day = 1};

    if (mode && strcmp(mode, "fixed") != 0 && strcmp(mode, "host") != 0) {
        provenance_err("[gsm-time] expected fixed or host\n");
        return 0;
    }
    if (!boot_trace_has_native_dsp(run))
        return 1;
    if (mode && strcmp(mode, "host") == 0) {
        time_t now = time(NULL);
        struct tm utc;
#ifdef _WIN32
        int have_utc = now != (time_t)-1 && gmtime_s(&utc, &now) == 0;
#else
        int have_utc = now != (time_t)-1 && gmtime_r(&now, &utc) != NULL;
#endif
        if (!have_utc) {
            provenance_err("[gsm-time] unable to sample host UTC\n");
            return 0;
        }
        network_time = (GsmMmNetworkTime){
            .year2 = (uint8_t)((utc.tm_year + 1900) % 100),
            .month = (uint8_t)(utc.tm_mon + 1),
            .day = (uint8_t)utc.tm_mday,
            .hour = (uint8_t)utc.tm_hour,
            .min = (uint8_t)utc.tm_min,
            .sec = (uint8_t)utc.tm_sec,
        };
    }
    gsm_mm_build_information(run->h.mach.cobba_rf.bts.registration_time_info,
                             &network_time);
    return 1;
}

static int boot_trace_phase_setup(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    if (!boot_trace_configure_bts_time(cfg, run) ||
        !boot_trace_configure_bts_cipher(cfg, run)) {
        *status = 2;
        return BT_EXIT;
    }
    provenance_out("=== boot entry ===\n");
    disasm(run->c, BOOT_ENTRY, 8, 0);
    provenance_out("\n=== execution ===\n");
    dct3_boot_at(run->c, BOOT_ENTRY);

    run->steps = 0;
#ifdef DCT3_SDL
    /* Per-boot GUI scheduler state.  Keep this outside the instruction loop so a
     * GUI warm reboot can explicitly rewind the frame deadline along with rtc_mono. */
    run->gui_next_frame_cyc = 216667u;
#endif
    // Spin/wild-PC detection moved into the shared harness (src/harness/fault.c). The
    // spin-window state now lives in HarnessConfig hc (initialised below); SPIN_LIMIT
    // is still read here and handed to harness_init.
    run->SPIN_LIMIT = cfg->spinlimit ? atol(cfg->spinlimit) : 16000000;  // ~3.3s emu (was 2M ~0.4s, too eager on bounded compute loops)
    // IRQINJECT=mask[,period][,after] (experimental): periodically OR `mask` into
    // irq_pending from step `after`. Used to discover which IRQ source(s) the 8850
    // waits on (it unmasks IRQ0/5/6 but our model only asserts 2/4). e.g.
    // IRQINJECT=0x01,30000 = pulse IRQ0 every 30k steps.
    run->irqinj_mask = 0;
    run->irqinj_period = 0;
    run->irqinj_after = 0;
    if (cfg->irqinject) {
        const char* p = cfg->irqinject;
        run->irqinj_mask = (unsigned)strtoul(p, (char**)&p, 0);
        if (*p == ',') { p++; run->irqinj_period = strtol(p, (char**)&p, 0); }
        if (*p == ',') { p++; run->irqinj_after  = strtol(p, (char**)&p, 0); }
        if (run->irqinj_period <= 0) run->irqinj_period = 30000;
        provenance_out("IRQINJECT: mask=0x%02X every %ld steps from step %ld\n",
               run->irqinj_mask, run->irqinj_period, run->irqinj_after);
    }
    run->reason = "budget reached";
    run->watch = (uint32_t)strtoul(cfg->watch ? cfg->watch : "0", NULL, 0);
    run->watch_hits = 0;
    // WATCHTAIL=<n>: instead of logging the first 12 hits of WATCH, keep a ring of
    // the LAST n hits (regs + step) and dump them on exit — for seeing what state a
    // watched PC is in right when the boot settles (e.g. a sweep stall point).
    run->wt_n = cfg->watchtail ? atol(cfg->watchtail) : 0;
    run->wt_ring = NULL;
    run->wt_w = 0;
    if (run->wt_n > 0) run->wt_ring = calloc((size_t)run->wt_n, sizeof(*run->wt_ring));
    g_mbus_log_cap = cfg->mbuslog ? atol(cfg->mbuslog) : 0;
    g_core = run->c;
    g_sread = (uint32_t)strtoul(cfg->sread ? cfg->sread : "0", NULL, 0);
    g_sread_cap = 6;
    g_sread_len = cfg->sreadlen ? (uint32_t)strtoul(cfg->sreadlen, NULL, 0) : 8;
    // POKE=addr=val,addr=val,... : force RAM bytes every step (diagnostic HLE of a
    // readiness/self-test flag the firmware never sets on its own).
    run->poke_n = 0;
    if (cfg->poke) {
        const char* p = cfg->poke;
        while (*p && run->poke_n < 64) {
            uint32_t a = (uint32_t)strtoul(p, (char**)&p, 0);
            if (*p == '=') p++;
            uint32_t v = (uint32_t)strtoul(p, (char**)&p, 0);
            run->poke_addr[run->poke_n] = a; run->poke_val[run->poke_n] = (uint8_t)v; run->poke_n++;
            if (*p == ',') p++;
        }
        provenance_out("POKE: %d byte(s) forced each step\n", run->poke_n);
    }
    // (SPIKE removed 2026-07-15: the historical FuBu v6.39 verdict-pin + SIM-gate
    // shorthand. Every image boots organically now — the DSP responder passes the
    // verdict and the SIM state machine advances disp49 itself. An explicit POKE
    // can still reproduce the old behaviour for RE.)
    /* These diagnostic knobs are sampled once before the ARM instruction loop.
     * Their values are process-stable, and retaining the presence/default/atol
     * semantics here keeps the disabled path free of libc environment scans.
     * Keep this in the setup phase: a GUI warm reboot re-invokes only the run
     * and verdict phases, and the old GETSTR cap was static process-lifetime state. */
    const char* getstr_env = cfg->getstr;
    run->getstr_enabled = getstr_env != NULL;
    const char* getstrn_env = run->getstr_enabled ? cfg->getstrn : NULL;
    run->getstr_cap = getstrn_env ? atol(getstrn_env) : 120;
    const char* watchmax_env = cfg->watchmax;
    run->watch_max = watchmax_env ? atol(watchmax_env) : 12;

    // CALL=<fn>[ CALLR0=.. CALLR1=.. CALLR2=.. CALLR3=..] : once boot has settled
    // (step >= CALLAFTER, default 6M) and the CPU is in a safe (System) mode, hijack
    // execution to invoke a firmware Thumb function with the given args, returning to
    // wherever we were. Then run CALLSTEPS more (default 3M) and dump the LCD. This is
    // a live in-emulator function call: lets us drive a single dispatcher/draw routine
    // (e.g. a screen handler with MSG_D_INIT) without perpetually pinning state via POKE.
    run->call_fn = (uint32_t)strtoul(cfg->call ? cfg->call : "0", NULL, 0);
    memcpy(run->call_r, (uint32_t[]) {
        (uint32_t)strtoul(cfg->callr0 ? cfg->callr0 : "0", NULL, 0),
        (uint32_t)strtoul(cfg->callr1 ? cfg->callr1 : "0", NULL, 0),
        (uint32_t)strtoul(cfg->callr2 ? cfg->callr2 : "0", NULL, 0),
        (uint32_t)strtoul(cfg->callr3 ? cfg->callr3 : "0", NULL, 0),
    }, sizeof run->call_r);
    run->call_after = cfg->callafter ? atol(cfg->callafter) : 6000000;
    run->call_steps = cfg->callsteps ? atol(cfg->callsteps) : 3000000;
    // CALLN=<n> CALLEVERY=<steps>: fire the call <n> times, spaced <steps> apart
    // (default n=1). Used to drive a blocking receive loop (e.g. the DSP task id19
    // waking on each posted response) — see the DSP responder below.
    run->call_n = cfg->calln ? atol(cfg->calln) : 1;
    run->call_every = cfg->callevery ? atol(cfg->callevery) : 200000;
    run->call_count = 0;
    run->call_fire_step = -1;
    run->call_fired = 0;  // set once the first call has fired
    // CALLR0LIST=a,b,c : on fire k use the k-th value as r0 (overrides CALLR0). Lets one
    // CALL= drive a fn over a list of args, e.g. resume a set of tasks via 0x298CE8.
    run->call_r0n = 0;
    if (cfg->callr0list) {
        const char* p = cfg->callr0list;
        while (*p && run->call_r0n < 32) {
            run->call_r0list[run->call_r0n++] = (uint32_t)strtoul(p, (char**)&p, 0);
            if (*p == ',') p++;
        }
        if (run->call_n < run->call_r0n) run->call_n = run->call_r0n;
        if (cfg->callevery == NULL) run->call_every = 3000;  // default tighter spacing for a list
    }
    // CALLFNLIST=a,b,c : on fire k call the k-th fn (overrides CALL=). Pairs with
    // CALLR0LIST so one script can drive several different firmware fns in sequence
    // (e.g. resume tasks via 0x298CE8, then post via a trampoline).
    run->call_fnn = 0;
    if (cfg->callfnlist) {
        const char* p = cfg->callfnlist;
        while (*p && run->call_fnn < 32) {
            run->call_fnlist[run->call_fnn++] = (uint32_t)strtoul(p, (char**)&p, 0);
            if (*p == ',') p++;
        }
        if (run->call_n < run->call_fnn) run->call_n = run->call_fnn;
        if (!run->call_fn) run->call_fn = run->call_fnlist[0];
        if (cfg->callevery == NULL) run->call_every = 50000;
    }
    // Control-flow edge ring: record (from -> to, lr) on each non-sequential PC
    // transition (calls/branches/returns). Dump the last EDGE_N on exit so the
    // exact path into a stop point is visible.  Enable with EDGES=<n>.
    run->edge_n = (long)strtoul(cfg->edges ? cfg->edges : "0", NULL, 0);
    if (run->edge_n > 4000) run->edge_n = 4000;
    run->edges = run->edge_n ? calloc((size_t)run->edge_n, sizeof(*run->edges)) : NULL;
    run->edge_w = 0;
    run->prev_pc = 0;
    run->edge_from = cfg->edge_from ? atol(cfg->edge_from) : 0;
    run->edge_to = cfg->edge_to   ? atol(cfg->edge_to)   : 0x7FFFFFFF;
    // RAM byte-change watch: log PC + new value whenever any byte in
    // [RAMWATCH, RAMWATCH+RAMWATCHLEN) changes (len defaults to 1).
    run->ramw = (uint32_t)strtoul(cfg->ramwatch ? cfg->ramwatch : "0", NULL, 0);
    run->ramw_len = cfg->ramwatchlen ? (uint32_t)strtoul(cfg->ramwatchlen, NULL, 0) : 1;
    if (run->ramw_len > 256) run->ramw_len = 256;
    for (uint32_t k = 0; run->ramw && k < run->ramw_len; ++k) run->ramw_prevb[k] = run->c->ram[(run->ramw + k) & DCT3_RAM_MASK];
    run->ramw_hits = 0;
    run->ramw_cap = cfg->ramwatchcap ? (int)atol(cfg->ramwatchcap) : 60;
    run->ramw_from = cfg->ramwatchfrom ? atol(cfg->ramwatchfrom) : 0;  // TEMP: gate RAMWATCH to steps >= this

    // RAMDUMP=<path>: snapshot full RAM (for disfw --ram). Trigger by step (RAMDUMPAT),
    // PC hit (RAMDUMPPC), or a byte change at RAMDUMPWATCH — all gated by RAMDUMPAFTER
    // (cycle window). RAMDUMPSTOP=1 ends the run after the dump.
    run->ramdump_path = cfg->ramdump;
    run->ramdump_at = cfg->ramdumpat    ? atol(cfg->ramdumpat) : -1;
    run->ramdump_pc = (uint32_t)strtoul(cfg->ramdumppc    ? cfg->ramdumppc    : "0", NULL, 0);
    run->ramdump_watch = (uint32_t)strtoul(cfg->ramdumpwatch ? cfg->ramdumpwatch : "0", NULL, 0);
    run->ramdump_after = cfg->ramdumpafter ? atol(cfg->ramdumpafter) : 0;
    run->ramdump_stop = cfg->ramdumpstop ? 1 : 0;
    run->ramdump_done = 0;
    run->ramdump_watch_pv = run->ramdump_watch ? run->c->ram[run->ramdump_watch & DCT3_RAM_MASK] : 0;

    // MEMLOG: install the rolling memory-access ring (flushed with the dump).
    if (cfg->memlog) {
        g_memring_n = cfg->memlogn ? atol(cfg->memlogn) : 512;
        if (g_memring_n < 1) g_memring_n = 512;
        g_memring = calloc((size_t)g_memring_n, sizeof(MemRec));
        dct3_set_mem_trace(run->c, &run->h, memlog_cb, cfg->memlogrd ? 1 : 0);
    }
    // CALLLOG: install the rolling call/jump ring (flushed with the dump).
    if (cfg->calllog) {
        g_callring_n = cfg->calllogn ? atol(cfg->calllogn) : 256;
        if (g_callring_n < 1) g_callring_n = 256;
        g_callring = calloc((size_t)g_callring_n, sizeof(CallRec));
    }
    run->poke_after = cfg->pokeafter ? atol(cfg->pokeafter) : 0;
    // KEYRELEASE=<cycle>: release the held power key on a monotonic hardware-cycle deadline,
    // modelling a real momentary power-button press->release. The boot needs PWR held
    // through the power-on-reason gate (~2M); the startup handler may wait for the
    // key-up before drawing the idle screen. -1 (default) = never release (hold).
    run->key_release = cfg->keyrelease
        ? strtoull(cfg->keyrelease, 0, 0) : UINT64_MAX;
    run->key_released = 0;
    // KEYPRESS=<cycle>[ KEYPRESSRC=<row>,<col> KEYPRESSDUR=<cycles>]: model a real
    // momentary press of a NORMAL matrix key on the shared hardware clock.
    // + raise IRQ0 again. The keypad is wake-on-keypress (any change -> IRQ bit0 ->
    // ISR 0x2E8C10 -> scan 0x2EBE80 -> keycode via table 0x32E718). Default key =
    // (row 1,col 2) = KEY_1 (a digit -> disp49 number-entry draw).
    run->key_press = cfg->keypress
        ? strtoull(cfg->keypress, 0, 0) : UINT64_MAX;
    const char* key_press_dur_env = cfg->keypressdur;
    /* Native key edges are scheduled on rtc_mono, unlike the web sequencer's
     * instruction-count hold. Serial-keypad firmware needs about 400k
     * instructions to cross its debounce FSM; H231 measured that 400k hardware
     * cycles is too short while 1.5M cycles reliably reaches the same path.
     * Keep the established MAD2 default and all explicit diagnostic overrides. */
    run->key_press_dur = key_press_dur_env
        ? strtoull(key_press_dur_env, 0, 0)
        : (run->prof->keypad.scan == KP_SCAN_SERIAL ? 1500000u : 400000u);
    run->kp_row = 1;
    run->kp_col = 2;
    if (cfg->keypressrc) sscanf(cfg->keypressrc, "%d,%d", &run->kp_row, &run->kp_col);
    run->kp_row &= 7; run->kp_col &= 7;
    run->key_down = 0;
    run->key_up = 0;
    // PCMSINK=1: bind the HAL PCM channel (mad2.h pcm_sink) to a counting sink —
    // proves the host audio channel end-to-end without a file capture (the cosim
    // DXR tap feeds it; cf. DSP54_PCMCAP which writes the same stream to disk).
    // Default OFF; summary prints at exit next to the LCD block.
    if (cfg->pcmsink || run->gsm_mo_enabled) {
        run->audio_sink = pcmsink_count;
        emu_set_audio_sink(&run->h.mach.mad2, run->audio_sink);
        gui_buzzer_playback_attach(&run->h.mach.mad2);
    }
    // DSP54_PCMIN_FIXTURE=1: prepare a finite, deterministic codec-ADC source.
    // The answer-key edge binds it below, before NSE-1's short post-CONNECT
    // encoder window but without seizing BDRR0 during ordinary alerting.
    if (cfg->dsp54_pcmin_fixture && !pcmin_fixture_init()) {
        provenance_err("[pcmin-fixture] configuration failed\n");
        { *status = (2); return BT_EXIT; }
    }
    if (cfg->dsp54_pcmin_fixture && cfg->dsp54_pcmin_file) {
        provenance_err("[pcmin] DSP54_PCMIN_FIXTURE and DSP54_PCMIN_FILE are mutually exclusive\n");
        { *status = (2); return BT_EXIT; }
    }
    if (cfg->dsp54_pcmin_file &&
        !pcmin_file_init(cfg->dsp54_pcmin_file))
        { *status = (2); return BT_EXIT; }
    if (cfg->dsp54_pcmin_return)
        g_a1_return_enabled = atoi(cfg->dsp54_pcmin_return) != 0;
    // Slide-cover host inputs are hardware-cycle deadlines too.
    run->slide_open_at = cfg->slideopen
        ? strtoull(cfg->slideopen, 0, 0) : UINT64_MAX;
    run->slide_close_at = cfg->slideclose
        ? strtoull(cfg->slideclose, 0, 0) : UINT64_MAX;
    run->slide_opened = 0;
    run->slide_closed = 0;

    // --- REPLAY=<json|file>: nav-style hardware-cycle event replay ---------------------
    // Parsed by the provenance engine (src/harness/provenance/provenance.c);
    // this frontend only owns the timeline cursor and the thin call sites.
    // Single env-read point for the REPLAY family: cached once here, injected
    // into both timeline and checkpoint parses (provenance is env-free).
    const char *replay_spec_env = cfg->replay, *replay_dur_env = cfg->replaydur;
    const char *replay_at_env = cfg->replay_at, *replay_after_env = cfg->replay_after;
    const char *replay_runs_env = cfg->replay_runs, *replay_outdir_env = cfg->replay_outdir;
    const int replay_shot_env = cfg->replayshot != NULL;
    run->prov_cfg = (ProvenanceConfig) { replay_spec_env, replay_shot_env, replay_dur_env,
        replay_at_env, replay_after_env, replay_runs_env, replay_outdir_env };
    run->replay_tl = (ProvenanceTimeline) {0};
    {
        int tl_rc = provenance_timeline_parse(&run->replay_tl, run->h.mach.mad2.model,
                                              run->gsm_mixed_chain_enabled,
                                              run->key_press_dur, emu_keyline,
                                              &run->prov_cfg);
        if (tl_rc) { *status = (tl_rc); return BT_EXIT; }
    }
    run->replay_gates = (ProvenanceTimelineGates) {
        &run->gsm_mixed_mo_sms_home_origin_seen,
        &run->gsm_mixed_mo_sms_c_exit_count,
        &run->gsm_mixed_mo2_c_exit_count,
        &run->gsm_mixed_mo_editor_seen,
        &run->gsm_mixed_mo2_home_seen,
        &run->gsm_mixed_mo_sms_clean_start,
    };

    /* The explicit keypad call scenario checks the first replayed number.
     * The live peer learns the destination from the received SETUP, including
     * when the handset originates from a saved contact or voice tag. */
    if (run->gsm_mo_enabled && run->replay_tl.evts && run->replay_tl.n > 0) {
        char dialed[21];
        size_t dialed_len = 0;
        int have_snapshot = 0;
        for (int e = 0; e < run->replay_tl.n; ++e) {
            const char *nm = run->replay_tl.evts[e].name;
            if (!strcmp(nm, "send") || !strcmp(nm, "menu") ||
                !strcmp(nm, "soft1")) {
                if (dialed_len > 0 && !have_snapshot) {
                    dialed[dialed_len] = '\0';
                    have_snapshot = 1;
                    /* First snapshot wins: later legs (SMS multitap and
                     * recipient digits share the same key names) must not
                     * overwrite the dialed-number buffer. */
                    break;
                }
                dialed_len = 0;
                continue;
            }
            if (!strcmp(nm, "c")) {
                dialed_len = 0;
                continue;
            }
            if (nm[0] >= '0' && nm[0] <= '9' && nm[1] == '\0' &&
                dialed_len < 20)
                dialed[dialed_len++] = nm[0];
        }
        if (!have_snapshot && dialed_len > 0) {
            dialed[dialed_len] = '\0';
            have_snapshot = 1;
        }
        if (have_snapshot) {
            strcpy(run->gsm_mo_called_expected_buf, dialed);
            if (!gsm_mo_call_p1_configure_called_number(
                    &run->gsm_mo, run->gsm_mo_called_expected_buf)) {
                provenance_err("[gsm-mo] internal: replay-derived digits rejected\n");
                { *status = (2); return BT_EXIT; }
            }
            provenance_out("[gsm-mo] expected digits derived from replay: %s\n",
                   dialed);
        }
    }
    if (run->gsm_mo_enabled) {
        provenance_out("[gsm-mo] opt-in enabled count=%u after-lower-bound=%llu "
               "alert-dwell-frames=%u rearm-idle-steps=%llu called=%s "
               "(stock keypad/UI origin required)\n",
               run->gsm_mo_target,
               (unsigned long long)run->gsm_mo_after, run->gsm_mo_alert_frames,
               (unsigned long long)run->gsm_mo_rearm_idle_steps,
               run->gsm_mo_called_expected);
    }

    // --- TRACE=<subsystems>: diffable event trace for real-vs-emulated comparison -----
    // Emits compact, timing-stripped `[T] <TAG> ... @<step>` records for the SIM and DSP
    // handshakes — the same events the on-device monitor will stream over MBUS, so a real
    // capture diffs 1:1 against the emulator (strip the `@<step>` suffix; compare the
    // event sequence). for the probe table + on-device mirror.
    //   TRACE=dsp  DSP boot/runtime handshake (verdict, mbox acks, code-blocks, MDIRCV, IRQ4)
    //   TRACE=sim  SIM recognition (disp49 gate eval, gate var, recognition timeout) + APDUs
    //   TRACE=all  both.  All addresses are per-build via h.mach.mad2.fw; SIM gate var is
    //              fw.sim_gate-0x1D and the struct offsets hang off it (v5.79-derived).
    run->trace = 0;
    if (cfg->trace) {
        const char* t = cfg->trace;
        if (strstr(t, "all")) run->trace = ~0u;
        if (strstr(t, "dsp")) run->trace |= 1u;
        if (strstr(t, "sim")) run->trace |= 2u;
        if (run->trace & 2u) run->h.mach.mad2.sim.log = 1;
    }
    run->TGATE = (run->h.mach.mad2.fw.sim_gate - 0x1D) & DCT3_RAM_MASK;  // gate var [0x11FCFE]
    run->tr_verdict = run->c->ram[run->h.mach.mad2.fw.verdict      & DCT3_RAM_MASK];
    run->tr_uploaded = run->c->ram[run->h.mach.mad2.fw.dsp_uploaded & DCT3_RAM_MASK];
    run->tr_gate = run->c->ram[run->TGATE];
    run->tr_acks = mach_dsp_acks(&run->h.mach);
    run->tr_cbacks = mach_dsp_cb_acks(&run->h.mach);
    run->tr_mdtail = 0;
    run->tr_irq4 = 0;
    run->tr_selftest = 0;
    // print N firmware PCs after each IRQ2 (CCONT cascade) delivery, to
    // map the cascade-dispatch path (vector -> common IRQ -> CCONT int service -> send msg).
    // IRQ2TRACE_AFTER gates to IRQ2s raised after a given step.
    run->irq2trace = cfg->irq2trace ? atol(cfg->irq2trace) : 0;
    run->irq2trace_after = cfg->irq2trace_after ? atol(cfg->irq2trace_after) : 0;
    run->irq2trace_left = 0;
    run->irq2_seen = 0;
    // when PC first hits TRACEFROM after step TRACEAFTER, print the next
    // TRACEN PCs (decode a routine's path). Reuses the irq2trace print.
    run->tracefrom = (uint32_t)strtoul(cfg->tracefrom ? cfg->tracefrom : "0", NULL, 0);
    run->traceafter = cfg->traceafter ? atol(cfg->traceafter) : 0;
    run->tracen = cfg->tracen ? atol(cfg->tracen) : 200;
    run->trace_seen = 0;
    // REPLAY=1: fork N identical full-system continuations at REPLAY_AT (see
    // provenance_checkpoint_parse/run in src/harness/provenance/provenance.c).
    run->replay_ck = (ProvenanceCheckpoint) {0};
    provenance_checkpoint_parse(&run->replay_ck, &run->prov_cfg);
    if (run->replay_ck.enabled && !run->h.replay_build_supported) {
        provenance_err("REPLAY: checkpoint replay requires 3310 v5.79\n");
        *status = 2;
        return BT_EXIT;
    }

    // --- Shared harness (Phase 8 H0): fault detection + reset lifecycle orchestration.
    // The per-step reboot/fatal/assert/stage/heap-fail snapshots, the post-step telemetry,
    // and the wild-PC/spin/CCONT-reset/power-off classification all live ONCE in
    // src/harness/ now (no CLI-vs-web reimplementation). boot_trace is a thin input
    // (keypad/replay) + output (PNG/stdout) driver calling harness_observe() per step.
    //
    run->hc = (HarnessConfig) {0};
    harness_init(&run->hc, &run->h.mach, 0, run->SPIN_LIMIT, WILD_PC_BOOT_GRACE_STEPS);
    provenance_out("HARNESS: recovery policy retired (warm lifecycle owns firmware reset), "
           "spin_limit=%ld, wild-PC armed @step %lld\n",
           run->SPIN_LIMIT, WILD_PC_BOOT_GRACE_STEPS);

#ifdef DCT3_SDL
    if (run->gui_on) {
        gui_sim_bind(&run->sim_host);
        gui_init(run->prof, run->mu4 != NULL);
        cosim_console_set_enabled(&g_gui_cosim, 1);
        {
            GuiCosimProvider provider = cosim_console_provider(&g_gui_cosim);
            gui_cosim_set_provider(&provider);
        }
        emu_audio_set_rf_interference(
            &run->h.mach.mad2, gui_speaker_interference_strength());
        if (gui_speaker_interference_strength())
            provenance_err("[audio] GSM speaker interference on\n");
        // DIAGNOSTIC: GUI_PCMTEST=<file> plays a PCM capture through the audio path with
        // NO core running (isolates consumption vs core-production artefacts). Exits after.
        if (gui_pcm_selftest()) { gui_shutdown(); { *status = (0); return BT_EXIT; } }
        // Route the HAL PCM channel to the GUI's SDL audio device so the DSP
        // codec earpiece (e.g. the 5110 cosim keypad beep) is audible live.
        // Observe the delivered samples when the call harness is armed.
        gui_audio_set_observer((cfg->pcmsink || run->gsm_mo_enabled)
            ? pcmsink_count : NULL);
        run->audio_sink = gui_pcm_sink;
        emu_set_audio_sink(&run->h.mach.mad2, run->audio_sink);
        gui_buzzer_playback_attach(&run->h.mach.mad2);
        // The initial wait can boot the already-initialized machine.
        if (cfg->guipwroff && !boot_power_charger_requested(cfg)) {
            provenance_err("[gui] GUIPWROFF: phone is OFF — press P or plug in a charger\n");
            if (!boot_power_wait(&run->power_events, &run->h.mach, &run->c->cpu,
                                 &run->roller_phase, 0, NULL)) {
                gui_shutdown();
                *status = 0;
                return BT_EXIT;
            }
            boot_power_resume(&run->power_events, &run->h.mach);
        }
    }
#endif
    return BT_CONTINUE;
}

#include "boot_trace_frontend.h"

/* Phase run: trace/snapshot setup, main run loop.
 * Was main() lines 2947-6243. Hoisted locals read run->...; the rest are
 * function-local. Returns BT_CONTINUE / BT_EXIT(*status) / BT_REBOOT. */
static int boot_trace_phase_run(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    /* Warm-reboot re-entry skips the verdict phase (which owns the bridge close),
     * so a bridge owned by the pre-reboot run is still open here. Keep it open:
     * closing would hang up the tool's end of the pair (tty0tty HUP on last
     * close) and kill win98-era tools that can't handle a line drop. */
    // CFTRACE: control-flow + interrupt trace. Logs every taken BL/BLX/BX (pc->target, lr)
    // and every FIQ/IRQ entry (with the raised line), each tagged with CPU mode — for diffing
    // 3310-vs-3410 early boot. Bounded by CFTRACE_AFTER/CFTRACE_UNTIL/CFTRACE_CAP. Addresses
    // are post-annotated to symbols via tools/cfannotate.py <build>.
    long cft_on    = cfg->cftrace ? 1 : 0;
    long cft_after = cfg->cftrace_after ? atol(cfg->cftrace_after) : 0;
    long cft_until = cfg->cftrace_until ? atol(cfg->cftrace_until) : 0;  // 0 = no upper bound
    long cft_cap   = cfg->cftrace_cap   ? atol(cfg->cftrace_cap)   : 500000;
    // INTFIRE: focused interrupt-fire trace (no BL/BLX spam). Logs each FIQ/IRQ delivery
    // with source, interrupted PC, mode-before (preemption tag), pending/mask, and the
    // 0x2000C master gate (int_ctrl) at fire time — to see which line leaks into a
    // guarded section before a wild-PC. INTFIRE_AFTER gates by step.
    long intfire       = cfg->intfire ? 1 : 0;
    long intfire_after = cfg->intfire_after ? atol(cfg->intfire_after) : 0;
    long intfire_cap   = cfg->intfire_cap   ? atol(cfg->intfire_cap)   : 4000000;

    // MBUS service bridge: present the phone's MBUS on a host serial port / PTY so a real
    // service tool (WinTesla/EepromTools/NokiX, e.g. Wine) drives the firmware's own service
    // handlers over the genuine protocol. MBUSPORT=<dev> uses that device; MBUSBRIDGE=1 or
    // MBUSTNT=1 auto-claims a tty0tty pair so the port presents REAL modem lines (DTR/RTS/DCD —
    // no shim); MBUSPTY=1 forces a bare PTY (the LD_PRELOAD-shim path). MBUSECHO=0 disables the
    // single-wire line echo. When active we pace the loop to wall-clock so the firmware's timers
    // + frame latency match what the tool expects (and we don't burn the step budget in seconds).
    // Pass a large step budget for an interactive session.
    if (run->mbus_fd >= 0) {
        /* Bridge survived the reboot: keep the fd up so the tool sees no line
         * drop; drain bytes staged for the dead session. */
        mbus_bridge_reboot();
    } else {
        run->mbus_fd = -1;
        {
            const char* mp = cfg->mbusport;
            int want = (mp && *mp) || cfg->mbuspty || cfg->mbusbridge || cfg->mbustnt;
            if (want) {
                int echo = cfg->mbusecho ? atoi(cfg->mbusecho) : 1;
                run->mbus_fd = mbus_bridge_open(mp, echo);
            }
        }
    }
    BootTraceUartClock serial_pace = {0};
    uint64_t mbus_poll_period_cyc = cfg->mbuspoll_cyc
        ? strtoull(cfg->mbuspoll_cyc, 0, 0) : 4096u;
    uint64_t mbus_poll_next_cyc = mbus_poll_period_cyc;

    // The ROM4 HLE paging fixture uses the paced radio scheduler.
    const char* incoming_page = cfg->incoming_page;
    // Host input deadlines use the same monotonic 13 MHz hardware-cycle clock
    // as RF/DSP events. Instruction count is not time: ARM instructions have
    // variable cost, and scheduling here by `steps` made the same nominal input
    // arrive at a completely different GSM frame than Noks.
    uint64_t incoming_at_cycle = cfg->incoming_at
        ? strtoull(cfg->incoming_at, 0, 0) : 35000000u;
    int incoming_queued = 0;

    // REPROVISION=1 — run the EEPROM re-provisioning service (services/identity_provision.c)
    // once the phone has booted into normal mode, so the identity write path is testable
    // headlessly instead of only through the web button. REPROVISION_AT=<step> moves the
    // trigger (default 40M, comfortably past standby on the models that carry an identity).
    long reprov_at = cfg->reprovision
        ? (cfg->reprovision_at ? atol(cfg->reprovision_at) : 40000000L) : -1;
    int reprov_started = 0, reprov_reported = 0;

    // SNAPSHOT_IN=<file>: resume the machine from a whole-machine snapshot
    // written by SNAPSHOT_OUT (below). All setup above ran normally; this
    // overwrites ARM/RAM/Mad2/BTS/DSP state and rewinds the step counter so
    // `budget` stays an absolute total-step target. A local peer snapshot
    // also carries the coordinator and its queued script and GUI actions.
    RegistrationCompletion saved_registration = {0};
    const GsmLivePeerSnapshotTarget peer_snapshot = {
        .peer = &run->gsm_live_peer,
        .script = &run->gsm_live_peer_script,
        .worker_actions = &run->lp_gui_queue,
        .console = &g_gui_cosim,
        .registration = &saved_registration,
    };
    {
        const char* sin = run->snapshot_in_path;
        if (sin && *sin) {
            char snapshot_busy_reason[128];
            if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0)
                { *status = (2); return BT_EXIT; }
            const bool local_peer = gsm_live_peer_snapshot_local(&run->gsm_live_peer);
            if (!local_peer && cosim_console_snapshot_busy(&g_gui_cosim,
                                            &run->gsm_live_peer,
                                            snapshot_busy_reason,
                                            sizeof snapshot_busy_reason)) {
                provenance_err("[gsm-live-peer] SNAPSHOT IN rejected: %s "
                        "(host peer state/actions are not in the machine snapshot)\n",
                        snapshot_busy_reason);
                { *status = (2); return BT_EXIT; }
            }
#ifndef DCT3_RELEASE
            boot_trace_link_suspend(run);
#endif
            int peer_restored;
            long resumed = gsm_live_peer_snapshot_load(sin, run->c, &run->h.mach,
                &run->replay_tl, local_peer ? &peer_snapshot : NULL, &peer_restored);
            if (resumed < 0) { *status = (2); return BT_EXIT; }
            /* The command-line snapshot seeds this run once. A GUI reboot
             * starts from the flash array carried through the reset. */
            run->snapshot_in_path = NULL;
            run->steps = resumed;
            /* A completed idle exchange can be retained as history. The
             * rebound handset source still has to prove current service. */
            registration_run_barrier(&run->reg_run,
                                     GSM_BTS_REGISTRATION_LOAD_BARRIER,
                                     (uint64_t)run->steps);
            boot_trace_reg_bind_source(run);
            CobbaRfOwner restore_owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            GsmBtsRegistrationLedger restored_registration;
            cobba_rf_registration_ledger(&restore_owner, &restored_registration);
            registration_run_restore_idle(&run->reg_run, &restored_registration,
                                          (uint64_t)run->steps);
            if (peer_restored)
                registration_run_restore_completion(&run->reg_run,
                    &saved_registration, &restored_registration, (uint64_t)run->steps);
            if (run->gsm_live_peer_enabled && !peer_restored) {
                if (!gsm_live_peer_configure_machine(
                        &run->gsm_live_peer_cfg, &run->gsm_live_peer_ports, &run->h.mach,
                        run->gsm_live_peer_imsi, sizeof run->gsm_live_peer_imsi,
                        run->gsm_live_peer_smsc, sizeof run->gsm_live_peer_smsc)) {
                    provenance_err("[gsm-live-peer] host fixture/port setup failed\n");
                    { *status = (2); return BT_EXIT; }
                }
                run->gsm_live_peer_initialized = gsm_live_peer_init(&run->gsm_live_peer,
                                                               &run->gsm_live_peer_cfg);
                if (!run->gsm_live_peer_initialized) {
                    provenance_err("[gsm-live-peer] snapshot resume rejected: %s\n",
                            gsm_live_peer_reason_name(run->gsm_live_peer.reason));
                    { *status = (2); return BT_EXIT; }
                }
#ifndef DCT3_RELEASE
                boot_trace_link_init(run);
#endif
            }
            if (run->gsm_live_peer_enabled) {
                cosim_console_bind_live_peer(&g_gui_cosim, &run->gsm_live_peer);
                boot_trace_live_peer_bind_owner(run, peer_restored);
            }
            /* The auxiliary P1 coordinator has its own step/timeline gate. */
            gsm_call_p1_init(&run->gsm_p1, NULL, NULL);
            run->gsm_p1_provisioned = 0;
            run->gsm_p1_audio_seen = 0;
            run->gsm_p1_cycle = 0;
            run->gsm_p1_release_seen = 0;
            run->gsm_p1_verdict_done = 0;
            run->gsm_p1_previous_source = 0;
            run->gsm_p1_previous_assignment_generation = 0;
            run->gsm_p1_previous_native_config_epoch = 0;
            run->gsm_p1_last_stage = GSM_CALL_IDLE;
            run->gsm_p1_last_reason = GSM_CALL_REASON_NONE;
            run->gsm_p1_service_unavailable = 0;
            run->gsm_p1_last_serving = 0xFFu;
            run->gsm_p1_last_wait_mask = -1;
            gsm_mo_call_p1_init(&run->gsm_mo, run->gsm_mo_alert_frames);
            gsm_mo_call_p1_configure_called_number(&run->gsm_mo,
                                                   run->gsm_mo_called_expected);
            run->gsm_mo_armed = 0;
            run->gsm_mo_verdict_done = 0;
            run->gsm_mo_cycle_pass = 0;
            run->gsm_mo_release_seen = 0;
            run->gsm_mo_rearm_dwell_pending = 0;
            run->gsm_mo_rearm_due_step = 0u;
            run->gsm_mo_cycle = 0u;
            run->gsm_mo_previous_source = 0u;
            run->gsm_mo_previous_assignment_generation = 0u;
            run->gsm_mo_previous_native_config_epoch = 0u;
            run->gsm_mo_last_wait_mask = -1;
            run->gsm_mo_ring_started = 0;
            run->gsm_mo_ring_stopped = 0;
            run->gsm_mo_network_clear_requested = 0;
            run->gsm_mo_last_state = GSM_MO_CALL_READY;
            gsm_mo_auto_arm_init(&run->gsm_mo_auto_policy, run->gsm_mo_knobs_present,
                                 run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
            if (run->gsm_mt_sms_enabled) {
                if (!gsm_mt_sms_adapter_init(&run->gsm_mt_sms, &run->gsm_mt_sms_cfg)) {
                    provenance_err("[gsm-sms] snapshot resume rejected SMS configuration\n");
                    { *status = (2); return BT_EXIT; }
                }
                run->gsm_mt_sms_armed = 0;
                run->mt_sms_arm_requested = 0;
                run->mt_sms_arm_req.pending = 0;
                run->mt_sms_native_head = run->mt_sms_native_tail = 0;
                run->mt_sms_mirror_complete = 0;
                run->gsm_mt_sms_arm_failed = 0;
                run->gsm_mt_sms_verdict_done = 0;
                run->gsm_mt_sms_verdict_pass = 0;
                run->gsm_mt_sms_link_reported = 0;
                run->gsm_mt_sms_release_reported = 0;
                run->gsm_mt_sms_last_wait_mask = -1;
                run->gsm_mt_sms_release_wait_mask = -1;
                if (!run->gsm_mt_sms_imsi_overridden)
                    mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_mt_sms_imsi);
                if (!gsm_mt_sms_imsi_valid(run->gsm_mt_sms_imsi)) {
                    provenance_err("[gsm-sms] restored snapshot has invalid IMSI '%s'\n",
                            run->gsm_mt_sms_imsi);
                    { *status = (2); return BT_EXIT; }
                }
                provenance_out("[gsm-sms] snapshot resume: fresh SMS host state\n");
            }
            if (run->gsm_mo_sms_enabled) {
                if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms,
                                                    &run->gsm_mo_sms_cfg)) {
                    provenance_err("[gsm-mo-sms] snapshot resume rejected network outcome\n");
                    { *status = (2); return BT_EXIT; }
                }
                run->gsm_mo_sms_armed = 0;
                run->gsm_mo_sms_arm_failed = 0;
                run->gsm_mo_sms_verdict_done = 0;
                run->gsm_mo_sms_verdict_pass = 0;
                run->gsm_mo_sms_retired = 0;
                run->gsm_mo_sms_link_reported = 0;
                run->gsm_mo_sms_release_reported = 0;
                run->gsm_mo_sms_payload_checked = 0;
                run->gsm_mo_sms_payload_ok = 0;
                run->gsm_mo_sms_last_wait_mask = -1;
                run->gsm_mo_sms_release_wait_mask = -1;
                run->gsm_mo_sms_editor_last = -1;
                gsm_mo_auto_arm_init(&run->gsm_mo_sms_auto_policy,
                                     run->gsm_mo_knobs_present,
                                     run->gsm_mo_other_harness,
                                     run->gsm_mo_auto_disabled);
                provenance_out("[gsm-mo-sms] snapshot resume: fresh MO-SMS host state\n");
            }
            if (run->gsm_sms_loopback_enabled) {
                if (!gsm_sms_loopback_init(&run->gsm_sms_loopback,
                                            run->gsm_sms_loopback_delay_frames)) {
                    provenance_err("[gsm-loopback] snapshot resume rejected coordinator configuration\n");
                    { *status = (2); return BT_EXIT; }
                }
                run->gsm_sms_loopback_failed = 0;
                run->gsm_sms_loopback_verdict_done = 0;
                run->gsm_sms_loopback_mo_p1_sequence = 0u;
                run->gsm_sms_loopback_mo_native_sequence = 0u;
                run->gsm_sms_loopback_mo_source_sequence = 0u;
                provenance_out("[gsm-loopback] snapshot resume: fresh coordinator state\n");
            }
            memset(&g_pcmsink_window, 0, sizeof g_pcmsink_window);
            if (run->gsm_p1_enabled)
                mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_p1_imsi);
            if (run->gsm_p1_enabled)
                provenance_out("[gsm-call] snapshot resume: fresh P1 host state\n");
            if (run->gsm_mo_enabled)
                provenance_out("[gsm-mo] snapshot resume: fresh MO host state\n");
        }
    }

    // SNAPSHOT_OUT=<file> SNAPSHOT_AT=<completed-step> [SNAPSHOT_CONT=1]:
    // write a whole-machine snapshot once that many ARM instructions have
    // COMPLETED, then exit (SNAPSHOT_CONT=1 keeps running instead — for
    // in-process A/B checks).  The loop variable names the instruction being
    // executed, so a post-step capture must persist steps+1.  Persisting
    // `steps` re-executes the boundary instruction in a fresh process and was
    // the source of immediate 130M snapshot divergence.  Version 3 rejects
    // the old off-by-one schema instead of trying to guess its boundary.
    const char* snap_out_path = cfg->snapshot_out;
    uint64_t snap_out_at = cfg->snapshot_at ? strtoull(cfg->snapshot_at, 0, 0) : 0;
    int snap_out_cont = cfg->snapshot_cont ? atoi(cfg->snapshot_cont) : 0;
    int snap_out_done = 0;
    /* SNAPTRACE_EVERY=<steps> [SNAPTRACE_FROM=<step>] emits a compact,
     * process-stable continuation fingerprint after each completed ARM step.
     * It is deliberately a harness observer: it neither snapshots nor changes
     * device state.  Compare a cold arm and a fresh SNAPSHOT_IN arm to locate
     * the first divergent interval before looking at a later registration or
     * LCD failure. */
    uint64_t snaptrace_every = cfg->snaptrace_every
        ? strtoull(cfg->snaptrace_every, 0, 0) : 0;
    uint64_t snaptrace_from = cfg->snaptrace_from
        ? strtoull(cfg->snaptrace_from, 0, 0) : 0;
    uint64_t snaptrace_next = snaptrace_from;

    // PERF: single master gate for the per-step diagnostic probes below
    // (reprovision/incoming/key/mbus/poke/call/ramwatch/
    // edges/getstr/watch/broker/trace/...). Each is startup-configured; with
    // nothing armed the whole block is one not-taken branch instead of ~40.
    // Behaviour is identical when anything is armed (every inner check runs
    // unchanged), and functional code (GUI frames, halt detection, CFTRACE,
    // TCH drain, observer polls) stays outside the bypass. Static-lazy
    // inits inside (ki/mbi/sl) have no readers elsewhere, and state flags
    // (reprov_started, incoming_queued, ...) are only ever set on paths this
    // same master enables.
    const int replay_armed = run->replay_tl.n > 0 || run->replay_tl.down;
    const int harness_dbg_probes =
        (reprov_at >= 0) ||
        (incoming_page) ||
        (cfg->keyseq != NULL) ||
        (cfg->mbusframe != NULL) ||
        (run->power_events.next != UINT64_MAX) ||
        (run->mbus_fd >= 0) ||
        (run->ramdump_path != NULL) ||
        (run->tracefrom != 0) ||
        (run->irq2trace != 0) ||
        (cfg->sendlog != NULL) ||
        (replay_armed && (cfg->sendlog_pc || cfg->sendlog_bytes)) ||
        (run->key_release != UINT64_MAX) ||
        (run->slide_open_at != UINT64_MAX) ||
        (run->slide_close_at != UINT64_MAX) ||
        (run->key_press != UINT64_MAX) ||
        (run->poke_n > 0) ||
        (run->call_fn != 0) ||
        (run->ramw != 0) ||
        (run->edges != NULL) ||
        run->getstr_enabled ||
        (run->watch != 0) ||
        (run->trace != 0);
    /* Legacy scenarios are selected at setup. A mixed chain can change
     * individual legs later, so keep the legacy path armed for the chain. */
    const int legacy_scenarios_armed =
        run->gsm_p1_enabled || run->gsm_mo_enabled || run->gsm_mo_sms_enabled ||
        run->gsm_mt_sms_enabled || run->gsm_sms_loopback_enabled ||
        run->gsm_mixed_chain_enabled;
    /* TEMP-DIAG stress leg-10 hang: knob-gated periodic heartbeat. Off
     * unless GSM_HEARTBEAT_STEPS=N>0 (emit every N completed steps).
     * Removed once the hang is located. */
    uint64_t gsm_heartbeat_every = 0u;
    {
        const char *hb = cfg->gsm_heartbeat_steps;
        if (hb && *hb)
            gsm_heartbeat_every = strtoull(hb, NULL, 0);
    }
    /* DSP54_EXEC_TOGGLE_AT=<completed-step>:<inline|threaded>[,...]:
     * a deterministic frontend request schedule for T7 live-transfer
     * proofs. Requests are submitted after a completed step and applied
     * by dsp_domain_tick before the next domain tick. */
    BootTraceExecToggle exec_toggles[BOOT_TRACE_EXEC_TOGGLE_MAX];
    size_t exec_toggle_count = 0u, exec_toggle_next = 0u;
    int exec_toggle_waiting = -1;
    if (cfg->dsp54_exec_toggle_at &&
        !boot_trace_config_parse_exec_toggles(
            cfg->dsp54_exec_toggle_at, exec_toggles,
            BOOT_TRACE_EXEC_TOGGLE_MAX, &exec_toggle_count)) {
        provenance_err("[dsp-domain] DSP54_EXEC_TOGGLE_AT invalid: %s\n",
                       cfg->dsp54_exec_toggle_at);
        *status = 2;
        return BT_EXIT;
    }
#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    if (run->gui_on && gui_timed_playback_available(cfg->dsp54_pcmcap != NULL) &&
        dsp_domain_set_codec_playback(&run->h.mach, gui_timed_codec_sample,
                                      gui_timed_codec_frontier))
        gui_timed_playback_attach(&run->h.mach);
#endif
    if (!boot_trace_pcm_bind_domain(run)) {
        provenance_err("[dsp-domain] PCM input ownership setup failed\n");
        *status = 2; return BT_EXIT;
    }
    if (!boot_trace_mt_sms_bind_domain(run)) {
        provenance_err("[dsp-domain] MT SMS ownership setup failed\n");
        *status = 2; return BT_EXIT;
    }
    if (!boot_trace_sync_stats_bind(&run->h.mach, &run->sync_stats,
                                      cfg->dsp54_sync_stats)) {
        provenance_err("[dsp-sync-stats] observer setup failed\n");
        *status = 2; return BT_EXIT;
    }
    uint64_t bench_limit = cfg->dsp54_bench_mcu_cycles
        ? strtoull(cfg->dsp54_bench_mcu_cycles, NULL, 10) : 0;
    const bool defer_frontend = !harness_dbg_probes && !legacy_scenarios_armed;
    /* Dormant host services have no work on normal live-peer steps. Recheck
     * dynamic queue/attachment state at the usual post-tick boundary. */
    const bool lean_post = !legacy_scenarios_armed && !gsm_heartbeat_every &&
        !snaptrace_every && !snap_out_path && !cfg->dsp54_snapshot_fidelity &&
        !run->trace && !run->irqinj_mask;

#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    const bool idle_wait = run->gui_on && defer_frontend && lean_post &&
        !cft_on && !g_callring && !intfire && !g_mbus_log_cap && !exec_toggle_count &&
        !run->replay_ck.enabled &&
        !observation_wants(&run->obs_req, OBS_FEATURE_REG_CENSUS) &&
        !harness_step_observers_active() &&
        run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
#endif

    uint64_t next_frontend_rtc = 0;
    for (; run->steps < run->budget && !run->h.mach.dsp_event_halted &&
           (!bench_limit || run->h.mach.mad2.rtc_mono < bench_limit); ++run->steps) {
        struct ARMCore* cpu = &run->c->cpu;
        uint32_t pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
        const GsmMixedLeg gsm_mixed_active_leg = run->gsm_mixed_chain_enabled
            ? gsm_mixed_chain_leg(&run->gsm_mixed_chain) : GSM_MIXED_LEG_FAILED;
        bool frontend_deferred = defer_frontend &&
            run->h.mach.mad2.rtc_mono < next_frontend_rtc;
#ifdef DCT3_SDL
        if (frontend_deferred && run->gui_on &&
            (gui_stop_requested() || ((uint64_t)run->steps & 0xfffu) == 0u))
            frontend_deferred = false;
#endif
#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
        const unsigned idle_phase = idle_wait && frontend_deferred && cpu->cpsr.t
            ? dct3_thumb_wait_phase(cpu->prefetch[0]) : 8u;
        if (idle_phase < 8u) {
            uint64_t stop = next_frontend_rtc;
            if (bench_limit && stop > bench_limit)
                stop = bench_limit;
            WaitBatchOutcome wait = boot_trace_idle_wait(run, idle_phase, stop);
            if (wait.continue_after_tick)
                goto idle_wait_after_tick;
            if (wait.steps) {
                --run->steps; /* Account for the outer loop increment. */
                continue;
            }
        }
#endif
        if (frontend_deferred)
            goto observe_instruction;
        if (run->steps >= run->sim_host.next) {
            if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) ||
                !sim_host_event(&run->sim_host, &run->h.mach, run->steps)) {
                *status = 2;
                return BT_EXIT;
            }
        }
        if (!boot_trace_poll_fbus(run, &serial_pace) || !boot_trace_apply_rf_events(run)) {
            *status = 2;
            return BT_EXIT;
        }
        if (run->rx_conjugate_pending &&
            run->h.mach.mad2.rtc_mono >= run->rx_conjugate_after_cycle) {
            dsp_domain_materialize(&run->h.mach);
            uint64_t actual_cycle = run->h.mach.mad2.rtc_mono;
            Dsp54RxConjugationRequestStatus result =
                dsp54_diag_rx_conjugation_request(&run->h.mach.mad2,
                        actual_cycle, run->rx_conjugate_after_cycle,
                        run->rx_conjugate_until_cycle);
            run->rx_conjugate_pending = 0;
            provenance_out("[rx-conjugate] requested_cycle=%llu actual_cycle=%llu until_cycle=%llu result=%s status=%d\n",
                    (unsigned long long)run->rx_conjugate_after_cycle,
                    (unsigned long long)actual_cycle,
                    (unsigned long long)run->rx_conjugate_until_cycle,
                    rx_conjugation_request_status_name(result), (int)result);
            if (result != DSP54_RX_CONJUGATION_REQUEST_ENABLED &&
                result != DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED) {
                *status = 2;
                return BT_EXIT;
            }
        }
#ifdef DCT3_SDL
        /* Window-close events normally flow through gui_frame() at the
         * emulated presentation cadence.  During expensive co-sim slices,
         * however, that can leave the desktop believing the app is hung.
         * Check only every 4K ARM steps and peek only for SDL_QUIT, preserving
         * the regular frame's keypad/mouse event ordering. */
        if (run->gui_on &&
            (gui_stop_requested() ||
             (((uint64_t)run->steps & 0xFFFu) == 0u && gui_quit_pending()))) {
            run->gui_quit_requested = 1;
            run->reason = gui_stop_requested() ? "GUI termination requested" :
                                           "GUI window closed";
            break;
        }
#endif


        /* MMPROV: observe the exact pre-instruction register state.  A receive
        return is recognized at the caller PC (the callee has already restored
        its context), so r0 is the returned message pointer. */
        if (!harness_dbg_probes) goto probes_bypass_pre;
        if (reprov_at >= 0 && !reprov_started && run->steps >= reprov_at) {
            reprov_started = 1;
            // REPROVISION=verify reads the identity back without writing anything.
            const char* rp = cfg->reprovision;
            const int vonly = rp && (!strcmp(rp, "verify") || !strcmp(rp, "2"));
            const int ui_reset = rp && !strcmp(rp, "with-ui-reset");
            if (!rp || (!vonly && !ui_reset && strcmp(rp, "1") != 0)) {
                reprov_reported = 1;
                provenance_out("[idprov] not started: use REPROVISION=verify, 1 or with-ui-reset\n");
            } else if (!(ui_reset ? identity_provision_with_ui_reset(&run->h.mach.mad2)
                                : identity_provision_run(&run->h.mach.mad2, vonly)))
                provenance_out("[idprov] not started: %s\n", identity_provision_status());
        }
        if (reprov_started && !reprov_reported) {
            int st = identity_provision_state();
            if (st == IDPROV_DONE || st == IDPROV_FAILED) {
                reprov_reported = 1;
                provenance_out("[idprov] %s: %s (step %ld, eeprom writes %llu)\n",
                       st == IDPROV_DONE ? "DONE" : "FAILED", identity_provision_status(),
                       run->steps, (unsigned long long)run->h.mach.mad2.flash.eeprom_programs);
            }
        }

        if (!run->gsm_live_peer_enabled && !incoming_queued &&
            run->h.mach.mad2.rtc_mono >= incoming_at_cycle) {
            int queued = 0;
            if (incoming_page && *incoming_page)
                queued |= rom4_queue_incoming_page(&run->h.mach.mad2, machine_active_dsp(&run->h.mach));
            incoming_queued = 1;
            if (incoming_page)
                provenance_out("[gsm] host input %s at cycle %llu (step %ld)\n",
                       queued ? "queued" : "rejected (reference DSP inactive/full)",
                       (unsigned long long)run->h.mach.mad2.rtc_mono, run->steps);
        }

        {
            /* KEYSEQ accepts matrix presses (r,c@rtc:hold) and 7110
             * optical detents (roll-up@rtc or roll-down@rtc).
             * presses matrix cell (r,c) when rtc_mono reaches rtc, holds for hold rtc
             * cycles, then releases — same path as the GUI. The rtc domain matches
             * the GUI keydump timeline (gui_keys_*.json cycles are rtc_mono), so a
             * tool-session recording replays exactly. Entries beyond 64 are ignored. */
            static int ks_n = -1;
            static uint64_t next_roller_cycle;
            static struct { int r, c; long at, hold; int st, roll; } ks[64];
            if (ks_n == -1) { ks_n = 0; const char* e = cfg->keyseq;
                if (e) { char* dup = malloc(strlen(e) + 1); strcpy(dup, e);
                    for (char* tok = strtok(dup, ";"); tok && ks_n < 64; tok = strtok(NULL, ";")) {
                        int r = 0, c = 0; long at = 0, hold = 300000;
                        int roll = 0;
                        if (sscanf(tok, "roll-up@%ld", &at) == 1)
                            roll = 1;
                        else if (sscanf(tok, "roll-down@%ld", &at) == 1)
                            roll = -1;
                        if (roll && at > 0) {
                            ks[ks_n].at = at;
                            ks[ks_n++].roll = roll;
                        } else if (sscanf(tok, "%d,%d@%ld:%ld", &r, &c, &at, &hold) >= 3 &&
                            r >= 0 && r < 8 && c >= 0 && c < 8 && at > 0) {
                            ks[ks_n].r = r; ks[ks_n].c = c;
                            ks[ks_n].at = at; ks[ks_n].hold = hold; ks[ks_n].st = 0; ks_n++;
                        }
                    }
                    free(dup); }
                if (ks_n) provenance_out("[keyseq] %d presses parsed\n", ks_n); }
            for (int ksi = 0; ksi < ks_n; ksi++) {
                long long now = (long long)run->h.mach.mad2.rtc_mono;
                if (ks[ksi].roll) {
                    if (ks[ksi].st == 0 && now >= ks[ksi].at &&
                        (uint64_t)now >= next_roller_cycle) {
                        int up = ks[ksi].roll > 0;
                        if (machine_roller_step(&run->h.mach, &run->roller_phase, up)) {
                            next_roller_cycle = (uint64_t)now + 216000u;
                            provenance_out("[keyseq] ROLL %s @rtc %lld\n", up ? "UP" : "DOWN", now);
                        }
                        ks[ksi].st = 2;
                    }
                    continue;
                }
                if (ks[ksi].st == 0 && now >= ks[ksi].at) {
                    run->h.mach.mad2.keypad.norm_cols[ks[ksi].r] |= (uint8_t)(1u << ks[ksi].c); mad2_keypad_irq(&run->h.mach.mad2.keypad, run->h.mach.mad2.mem, run->h.mach.mad2.mem_mask, run->h.mach.mad2.model ? run->h.mach.mad2.model->mem.mmio_base : 0, &run->h.mach.mad2.irq_pending);
                    ks[ksi].st = 1; provenance_out("[keyseq] PRESS (%d,%d) @rtc %lld\n", ks[ksi].r, ks[ksi].c, now);
                } else if (ks[ksi].st == 1 && now >= ks[ksi].at + ks[ksi].hold) {
                    run->h.mach.mad2.keypad.norm_cols[ks[ksi].r] &= (uint8_t)~(1u << ks[ksi].c); mad2_keypad_irq(&run->h.mach.mad2.keypad, run->h.mach.mad2.mem, run->h.mach.mad2.mem_mask, run->h.mach.mad2.model ? run->h.mach.mad2.model->mem.mmio_base : 0, &run->h.mach.mad2.irq_pending);
                    ks[ksi].st = 2; provenance_out("[keyseq] RELEASE @rtc %lld\n", now);
                }
            }
        }

        // MBUS frame injection (MBUSFRAME=<hex>): feed an MBus service frame to the
        // running firmware as if a tool were talking on the 1-wire bus. Bytes are paced
        // one at a time — pushed only when the RX FIFO has drained AND the firmware has
        // RX enabled (ctrl bit6 of 0x20018) — each push raising FIQ2, the accessory path
        // mbus_rx_signal documents. MBUSAT gates the start; MBUSLOG logs. This drives the
        // firmware's OWN MBUS service dispatch (B-path: the phone parses + writes its FFS).
        {
            // MBUSFRAME may carry a SEQUENCE of frames separated by ';' (e.g. a two-shot
            // service protocol). MBUSAT is a matching comma-list of per-frame inject steps;
            // a frame starts only once the previous one is fully delivered AND its own step
            // is reached — so a stateful command (write-after-arm) can be paced after the
            // firmware has processed the prior frame (handlers run asynchronously, ~1.5M
            // steps later). Single frame + single MBUSAT still works as before.
            #define MBF_MAXF 8
            static int mbi = -2, mblog = 0;
            static uint8_t mbf[MBF_MAXF][256]; static int mbn[MBF_MAXF]; static long mbat[MBF_MAXF];
            static int mbnf = 0, mbcur = 0, mbp = 0; static int mbcur_done = -1;
            static long mblast = -1, mbgap = 0;
            if (mbi == -2) {
                const char* hx = cfg->mbusframe;
                const char* at = cfg->mbusat;
                mblog = cfg->mbuslog ? 1 : 0;
                // MBUSGAP=<steps>: minimum spacing between injected bytes (wire pacing).
                // The gate alone dribbles at gate speed (~145 steps/byte); the live tool
                // paces at wire speed (~4000 steps/byte) and the firmware's RX task needs
                // that idle time to drain each byte — without it the frame never assembles.
                mbgap = cfg->mbusgap ? atol(cfg->mbusgap) : 0;
                while (hx && *hx && mbnf < MBF_MAXF) {                 // parse ';'-separated frames
                    int n = 0;
                    while (*hx && *hx != ';' && n < (int)sizeof(mbf[0])) {
                        while (*hx==' '||*hx==',') hx++;
                        if (*hx == ';' || !*hx) break;
                        unsigned v; if (sscanf(hx,"%2x",&v)==1){mbf[mbnf][n++]=(uint8_t)v;hx+=2;} else break;
                    }
                    if (n > 0) { mbn[mbnf] = n; mbat[mbnf] = 0; mbnf++; }
                    if (*hx == ';') hx++;
                }
                for (int k = 0; k < mbnf; k++) {                      // parse ','-separated inject steps
                    if (at && *at) { mbat[k] = atol(at); const char* ccomma = strchr(at, ','); at = ccomma ? ccomma+1 : at+strlen(at); }
                    else if (k > 0) mbat[k] = mbat[k-1];              // missing -> reuse previous
                }
                if (mbnf) provenance_out("[mbus] %d frame(s), inject steps:", mbnf);
                for (int k = 0; k < mbnf; k++) if (mbnf) provenance_out(" [%d]=%ldB@%ld", k, (long)mbn[k], mbat[k]);
                if (mbnf) provenance_out(" (RX-enable gated)\n");
                mbi = (mbnf > 0);
            }
            if (mbi == 1 && mbcur < mbnf) {
                if (mbp < mbn[mbcur] && run->steps >= mbat[mbcur]
                    && mbus_rx_enabled(&run->h.mach.mad2.mbus) && mbus_rx_count(&run->h.mach.mad2.mbus) == 0
                    && (mbgap <= 0 || mblast < 0 || run->steps - mblast >= mbgap)) {
                    uint8_t b = mbf[mbcur][mbp++];
                    mblast = run->steps;
                    mbus_rx_push(&run->h.mach.mad2.mbus, &run->h.mach.mad2.fiq_pending, b);   // RXDRDY + FIQ2 = MBUS RX
                    if (mblog) provenance_out("[mbus] frame %d inject [%d/%d] 0x%02X @step %ld\n", mbcur, mbp, mbn[mbcur], b, run->steps);
                } else if (mbp == mbn[mbcur] && mbcur_done != mbcur) {
                    mbcur_done = mbcur;
                    provenance_out("[mbus] frame %d delivered: fw read %llu MBUS bytes total @step %ld\n",
                           mbcur, (unsigned long long)run->h.mach.mad2.mbus.rx_bytes, run->steps);
                    mbcur++; mbp = 0;                                 // advance to next frame
                }
            }
        }

        // MBUS service bridge. RX is fed on each observed UART state transition so a byte lands the
        // instant the firmware drains the previous one — the firmware's RX-enable opens only
        // briefly between bytes, and a periodic feed skips past those windows so the frame
        // never assembles. The fd I/O + TX forward + wall-clock pacing stay batched (every
        // monotonic deadline to keep syscalls off the hot path.
        if (run->mbus_fd >= 0) mbus_bridge_feed(&run->h.mach.mad2);
        if (run->mbus_fd >= 0 && run->h.mach.mad2.rtc_mono >= mbus_poll_next_cyc) {
            uint64_t period = mbus_poll_period_cyc ? mbus_poll_period_cyc : 1u;
            mbus_poll_next_cyc +=
                (1u + (run->h.mach.mad2.rtc_mono - mbus_poll_next_cyc) / period) * period;
            mbus_bridge_poll(&run->h.mach.mad2, run->mbus_fd);
            boot_trace_pace_uart(&serial_pace, run->h.mach.mad2.rtc_mono);
        }
    probes_bypass_pre:
#ifdef DCT3_SDL
        // Poll controls and service audio at 60 Hz of guest time. The boundary
        // paces against wall time and joins the worker before the GUI reads it.
        if (run->gui_on && (run->h.mach.mad2.rtc_mono >= run->gui_next_frame_cyc
#ifndef DCT3_RELEASE
            || (run->flasher && flasher_port_held(run->flasher))
#endif
            )) {
            if (!boot_trace_gui_boundary(run)) { *status = 2; return BT_EXIT; }
#ifndef DCT3_RELEASE
            if (run->flasher) {
                enum FlasherAction action = boot_cable_poll(&run->power_events,
                    &run->h.mach, &run->c->cpu, &run->roller_phase, run->steps);
                if (action == FLASHER_FAILED) { *status = 2; return BT_EXIT; }
                if (action == FLASHER_REBOOT) return BT_REBOOT;
                if (action == FLASHER_QUIT) {
                    run->gui_quit_requested = 1;
                    run->reason = "GUI window closed during service";
                    break;
                }
            }
#endif
            run->gui_next_frame_cyc +=
                (1u + (run->h.mach.mad2.rtc_mono - run->gui_next_frame_cyc) / 216667u) * 216667u;
            GuiInput gi = gui_frame(&run->h.mach, &run->c->cpu,
                                    &run->roller_phase, run->steps, NULL);
            /* SDL only queues value actions.  Apply the monitor/panel queue
             * after gui_frame returns, at the emulation boundary. */
            cosim_console_apply_actions(&g_gui_cosim);
            if (gi.reboot) return BT_REBOOT;
            if (gi.quit) {
                run->gui_quit_requested = 1;
                run->reason = "GUI window closed";
                break;
            }
            if (!run->gui_quit_requested && run->gui_quit_at != UINT64_MAX &&
                run->steps >= 0 && (uint64_t)run->steps >= run->gui_quit_at) {
                run->gui_quit_requested = 1;
                uint64_t rtc_mono = run->h.mach.mad2.rtc_mono;
                uint64_t bts_abs_qs = run->h.mach.cobba_rf.bts.clock.qs +
                                      (uint64_t)run->h.mach.cobba_rf.bts_phase_qs;
                uint64_t fn = (bts_abs_qs / 5000u) % 2715648u;
                uint64_t tn = (bts_abs_qs % 5000u) / 625u;
                provenance_err("[gui] GUIQUITAT reached @step %ld rtc_mono_cycles=%llu "
                        "bts_abs_qs=%llu FN=%llu TN=%llu\n",
                        run->steps, (unsigned long long)rtc_mono,
                        (unsigned long long)bts_abs_qs,
                        (unsigned long long)fn, (unsigned long long)tn);
                run->reason = "GUIQUITAT reached";
                break;
            }
            while (gi.paused && !gi.quit) {
#ifndef DCT3_RELEASE
                if (run->flasher) {
                    enum FlasherAction action = boot_cable_poll(&run->power_events,
                        &run->h.mach, &run->c->cpu, &run->roller_phase, run->steps);
                    if (action == FLASHER_FAILED) { *status = 2; return BT_EXIT; }
                    if (action == FLASHER_REBOOT) return BT_REBOOT;
                    if (action == FLASHER_QUIT) { gi.quit = 1; break; }
                }
#endif
                gi = gui_frame(&run->h.mach, &run->c->cpu,
                               &run->roller_phase, run->steps, NULL);
                cosim_console_apply_actions(&g_gui_cosim);
            }
            if (gi.quit) {
                run->gui_quit_requested = 1;
                run->reason = "GUI window closed";
                break;
            }
        }
#endif
    observe_instruction: ;
        // Shared harness (UNCONDITIONAL — must precede the probes bypass below).
        // harness_observe() owns the per-step safety net: the reboot-entry
        // snapshot, the model-record hooks, the wild-PC / spin / CCONT-reset /
        // power-off classify, and the MCU-step clock stamp. It used to live
        // below inside the bypassed probe region, so a run with no debug knob
        // armed (no WATCH/SENDLOG/...) silently skipped it every step (found
        // 2026-10-13 via a zero mcu= clock on [mdi] lines). Probe-only blocks
        // (RAMDUMP/WATCH/GETSTR/...) stay behind the bypass; this one is functional.
        HarnessStatus hstatus = harness_observe(&run->hc, &run->h.mach, run->c, run->steps);
        if (hstatus == HARNESS_FAULT_HALT) {
            // Honest halt: the model already rendered the post-mortem for a caught reset;
            // harness_fault_report covers fault classes the model didn't (wild-PC/spin).
            harness_fault_report(&run->hc, &run->h.mach, run->c, run->hc.fault_reason);
            if (run->gsm_mixed_chain_enabled)
                run->gsm_mixed_runtime_fault = 1;
            run->reason = run->hc.fault_reason ? run->hc.fault_reason : "harness fault";
            break;
        }
        if (hstatus == HARNESS_POWERED_OFF) {
            if (run->gsm_mixed_chain_enabled)
                run->gsm_mixed_runtime_fault = 1;
            run->reason = run->hc.fault_reason ? run->hc.fault_reason : "powered off";
            break;   // graceful run-end, NO fault dump
        }
        if (!harness_dbg_probes) {
            if (replay_armed && !frontend_deferred) goto probes_keypad_replay;
            goto probes_bypass_post;
        }
        if (run->ramdump_path && !run->ramdump_done && run->steps >= run->ramdump_after) {
            int trig = 0;
            if (run->ramdump_at >= 0 && run->steps >= run->ramdump_at) trig = 1;
            else if (run->ramdump_pc && pc == run->ramdump_pc) trig = 1;
            else if (run->ramdump_watch) {
                uint8_t v = run->c->ram[run->ramdump_watch & DCT3_RAM_MASK];
                if (v != run->ramdump_watch_pv) trig = 1;
                run->ramdump_watch_pv = v;
            }
            if (trig) {
                ramdump_write(run->c, &run->c->cpu, run->steps, pc, run->ramdump_path);
                memlog_flush(run->ramdump_path);
                callring_flush(run->ramdump_path);
                run->ramdump_done = 1;
                if (run->ramdump_stop) { run->reason = "RAMDUMP done"; break; }
            }
        }
        if (run->tracefrom && pc == run->tracefrom && run->steps >= run->traceafter && run->trace_seen < 1) {
            run->trace_seen++; run->irq2trace_left = run->tracen;
            provenance_out("[trc] >>> hit %06X @step %ld\n", pc & 0xFFFFFFu, run->steps);
        }
        if (run->irq2trace_left > 0) { provenance_out("[irq2] %06X\n", pc & 0xFFFFFFu); run->irq2trace_left--; }
        // SENDLOG: log message sends. DEFAULT hook = the sig-resolved MMI poster
        // (fw.mmi_send, model-aware) — every menu/handler/dialog/note is raised through it,
        // so this is a per-model MMI message monitor (r0 high-16 = msgid|argc, r1/r2/r3 =
        // argv, LR = caller). SENDLOG_PC accepts up to three comma-separated hooks (e.g. the RTOS
        // task_send). Falls back to the 3310 RTOS-send constants if the sig missed: TASK_SEND,
        // TASK_SEND_IRQ, and TASK_SEND_TYPED (0x299134 — hooking only one of the three made
        // past SENDLOG runs blind to traffic via the others). SENDLOG_AFTER gates by step.
        {
            static long sl = -2, sla = 0; static long sln = 0; static long sl_max = 4000;
            static unsigned sl_bytes = 0;
            static uint32_t sl_pc[3] = {0x29921Cu, 0x2997B0u, 0x299134u};
            if (sl == -2) {
                sl = cfg->sendlog ? 1 : 0; sla = cfg->sendlog_after ? atol(cfg->sendlog_after) : 0;
                if (run->h.mach.mad2.fw.mmi_send) {
                    sl_pc[0] = run->h.mach.mad2.fw.mmi_send;
                    sl_pc[1] = sl_pc[2] = 0;
                }
                if (cfg->sendlog_pc &&
                    !boot_trace_config_parse_sendlog_pcs(cfg->sendlog_pc, sl_pc))
                    provenance_err("[send] invalid SENDLOG_PC (expected up to three comma-separated addresses)\n");
                if (cfg->sendlog_max) sl_max = atol(cfg->sendlog_max);
                if (cfg->sendlog_bytes &&
                    !boot_trace_config_parse_sendlog_bytes(cfg->sendlog_bytes, &sl_bytes)) {
                    provenance_err("[send] invalid SENDLOG_BYTES (expected decimal 0..32); byte prefix disabled\n");
                }
            }
            if (sl && run->steps >= sla && (pc == sl_pc[0] || pc == sl_pc[1] || pc == sl_pc[2]) && sln < sl_max) {
                sln++;
                char og[80]; mdi_trace_origin_fields(og, sizeof og);
                char suffix[88] = "";
                if (sl_bytes != 0) {
                    char prefix[65];
                    uint32_t addr = (uint32_t)cpu->gprs[1];
                    static const char hex[] = "0123456789ABCDEF";
                    int available = addr < DCT3_RAM_SIZE &&
                                    (size_t)sl_bytes <= (size_t)(DCT3_RAM_SIZE - addr);
                    if (available) {
                        for (unsigned i = 0; i < sl_bytes; ++i) {
                            uint8_t byte = run->c->ram[addr + i];
                            prefix[2u * i] = hex[byte >> 4];
                            prefix[2u * i + 1u] = hex[byte & 0x0Fu];
                        }
                        prefix[2u * sl_bytes] = '\0';
                    }
                    snprintf(suffix, sizeof suffix, " r1bytes=%s",
                             available ? prefix : "<unavailable>");
                }
                provenance_out("[send] %s r0=%08lX r1=%08lX r2=%08lX r3=%08lX LR=%06lX @%ld %s%s\n",
                       pc == sl_pc[0] ? "snd" : (pc == sl_pc[1] ? "irq" : "typed"),
                       (unsigned long)cpu->gprs[0], (unsigned long)cpu->gprs[1],
                       (unsigned long)cpu->gprs[2], (unsigned long)cpu->gprs[3],
                       (unsigned long)(cpu->gprs[14] & 0xFFFFFF), run->steps, og, suffix);
            }
        }
        if (run->key_release != UINT64_MAX && !run->key_released && run->h.mach.mad2.rtc_mono >= run->key_release) {
            run->h.mach.mad2.keypad.special_cols = 0; run->key_released = 1;
            // The keypad is wake-on-keypress: a key state change raises IRQ bit0
            // (handler 0x2E8C10 -> scan 0x2EBD76). Releasing the key without the
            // interrupt is invisible to the firmware, so assert bit0 here.
            run->h.mach.mad2.irq_pending |= 0x01;
            provenance_out("KEYRELEASE: power key released + keypad IRQ0 raised at cycle %llu (step %ld)\n",
                   (unsigned long long)run->h.mach.mad2.rtc_mono, run->steps);
        }
        if (run->slide_open_at != UINT64_MAX && !run->slide_opened && run->h.mach.mad2.rtc_mono >= run->slide_open_at) {
            machine_slide_set(&run->h.mach, 1); run->slide_opened = 1;
            provenance_out("SLIDEOPEN: reed switch -> open + cover IRQ at cycle %llu\n",
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
        }
        if (run->slide_close_at != UINT64_MAX && !run->slide_closed && run->h.mach.mad2.rtc_mono >= run->slide_close_at) {
            machine_slide_set(&run->h.mach, 0); run->slide_closed = 1;
            provenance_out("SLIDECLOSE: reed switch -> closed + cover IRQ at cycle %llu\n",
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
        }
        if (run->key_press != UINT64_MAX && !run->key_down && run->h.mach.mad2.rtc_mono >= run->key_press) {
            run->h.mach.mad2.keypad.norm_cols[run->kp_row] |= (uint8_t)(1u << run->kp_col);
            mad2_keypad_irq(&run->h.mach.mad2.keypad, run->h.mach.mad2.mem, run->h.mach.mad2.mem_mask, run->h.mach.mad2.model ? run->h.mach.mad2.model->mem.mmio_base : 0, &run->h.mach.mad2.irq_pending); run->key_down = 1;   // matrix edge (8850-class source bit too)
            provenance_out("KEYPRESS: key DOWN (row %d,col %d) + keypad IRQ0 at cycle %llu\n",
                   run->kp_row, run->kp_col, (unsigned long long)run->h.mach.mad2.rtc_mono);
        }
        if (run->key_down && !run->key_up && run->h.mach.mad2.rtc_mono >= run->key_press + run->key_press_dur) {
            run->h.mach.mad2.keypad.norm_cols[run->kp_row] &= (uint8_t)~(1u << run->kp_col);
            mad2_keypad_irq(&run->h.mach.mad2.keypad, run->h.mach.mad2.mem, run->h.mach.mad2.mem_mask, run->h.mach.mad2.model ? run->h.mach.mad2.model->mem.mmio_base : 0, &run->h.mach.mad2.irq_pending); run->key_up = 1;
            provenance_out("KEYPRESS: key UP + keypad IRQ0 at cycle %llu\n",
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
        }
    probes_keypad_replay: {
            // A relative event can need its leg anchor before its key edge is due.
            const ProvenanceTimeline *replay = &run->replay_tl;
            uint64_t replay_now = run->h.mach.mad2.rtc_mono;
            if (replay->down ? replay_now >= replay->up_cycle :
                replay->i < replay->n &&
                (replay->evts[replay->i].relative ||
                 replay_now >= replay->evts[replay->i].cycle)) {
                ReplayRunnerCtx replay_ctx = {
                    .tl = &run->replay_tl,
                    .mach = &run->h.mach,
                    .steps = run->steps,
                    .chain = &run->gsm_mixed_chain,
                    .chain_enabled = run->gsm_mixed_chain_enabled,
                    .gates = &run->replay_gates,
                    .core = run->c,
                    .serving_read = gsm_p1_serving_state,
                    .serving_expected = g_mmi_serving_value,
                    .lcd_envelope = gsm_mixed_lcd_envelope_present,
                    .lcd_home_menu = gsm_mixed_lcd_home_menu_present,
                };
                const char *tl_stop = replay_runner_step(&replay_ctx);
                if (tl_stop) { run->reason = tl_stop; break; }
            }
        }
        if (!harness_dbg_probes) goto probes_bypass_post;
        if (run->h.mach.mad2.rtc_mono >= run->power_events.next)
            boot_power_service(&run->power_events, &run->h.mach);
        if (run->steps >= run->poke_after)
            for (int pk = 0; pk < run->poke_n; ++pk) run->c->ram[run->poke_addr[pk] & DCT3_RAM_MASK] = run->poke_val[pk];
        // A hijacked call is "active" between fire and its return to the hijack PC; we
        // save the full register/flag context on fire and restore it on return, so the
        // call can be fired mid-execution (e.g. resuming tasks from any boot context)
        // without corrupting the interrupted code's registers (only RAM effects persist).
        static int call_active = 0; static uint32_t call_ret_pc = 0;
        static int32_t call_save_gpr[15]; static uint32_t call_save_cpsr = 0;
        if (call_active && pc == call_ret_pc) {                 // call returned: restore context
            for (int i = 0; i < 15; ++i) cpu->gprs[i] = call_save_gpr[i];
            cpu->cpsr.packed = call_save_cpsr;
            call_active = 0;
        }
        if (run->call_fn && !call_active && run->call_count < run->call_n && run->steps >= run->call_after + run->call_count * run->call_every
                && cpu->privilegeMode == MODE_SYSTEM) {
            for (int i = 0; i < 15; ++i) call_save_gpr[i] = (int32_t)cpu->gprs[i];
            call_save_cpsr = cpu->cpsr.packed; call_ret_pc = pc;
            uint32_t r0v = (run->call_count < run->call_r0n) ? run->call_r0list[run->call_count] : run->call_r[0];
            uint32_t fnv = (run->call_count < run->call_fnn) ? run->call_fnlist[run->call_count] : run->call_fn;
            cpu->gprs[0] = r0v; cpu->gprs[1] = run->call_r[1];
            cpu->gprs[2] = run->call_r[2]; cpu->gprs[3] = run->call_r[3];
            cpu->gprs[ARM_LR] = pc | (cpu->cpsr.t ? 1u : 0u);  // return to hijack point, same ISA
            cpu->gprs[ARM_PC] = fnv & ~1u;
            _ARMSetMode(cpu, MODE_THUMB); cpu->cpsr.t = 1;
            cpu->cycles += ThumbWritePC(cpu);
            provenance_out("CALL[%ld]: 0x%08X(r0=%08X r1=%08X r2=%08X r3=%08X)  fired @step %ld  (was PC=%08X SP=%08X)\n",
                   run->call_count, fnv, r0v, run->call_r[1], run->call_r[2], run->call_r[3], run->steps, pc, (uint32_t)cpu->gprs[ARM_SP]);
            run->call_fired = 1; run->call_count++; run->call_fire_step = run->steps;
            run->hc.spin_anchor = 0xFFFFFFFFu; run->hc.spin_count = 0;   // fresh basic-block window
            continue;
        }
        if (run->call_fired && !call_active && run->call_count >= run->call_n && run->steps - run->call_fire_step >= run->call_steps) {
            run->reason = "CALL window elapsed"; break;
        }
        // HEAPSAMPLE / HEAPGUARD / HEAPSHADOW moved into the shared core
        // (src/harness/heap_shadow.c, D-07) — dispatched from harness_observe above
        // so BOTH drivers inherit the allocator shadow + poison-free trap. The env
        // knobs (HEAPSAMPLE=<N> / HEAPGUARD=1 / HEAPSHADOW=1 / HEAPGUARD_NOSTOP=1)
        // are unchanged; a HEAPGUARD bad-free now returns HARNESS_FAULT_HALT.
        if (run->ramw) {
            for (uint32_t k = 0; k < run->ramw_len; ++k) {
                uint8_t v = run->c->ram[(run->ramw + k) & DCT3_RAM_MASK];
                if (v != run->ramw_prevb[k] && run->ramw_hits < run->ramw_cap && run->steps >= run->ramw_from) {
                    provenance_out("[ramw] [%08X] %02X -> %02X  at PC=%08X LR=%08X r0=%08X r4=%08X r5=%08X (step %ld)\n",
                           run->ramw + k, run->ramw_prevb[k], v, run->prev_pc, (uint32_t)cpu->gprs[14], (uint32_t)cpu->gprs[0], (uint32_t)cpu->gprs[4], (uint32_t)cpu->gprs[5], run->steps);
                    run->ramw_hits++;
                }
                run->ramw_prevb[k] = v;
            }
        }
        if (run->edges && run->steps >= run->edge_from && run->steps <= run->edge_to) {
            uint32_t d = pc - run->prev_pc;
            if (d != 2 && d != 4) {   // non-sequential => control-flow edge
                long last = (run->edge_w - 1) % run->edge_n;
                if (run->edge_w == 0 || run->edges[last].from != run->prev_pc || run->edges[last].to != pc) {
                    run->edges[run->edge_w % run->edge_n].from = run->prev_pc;   // skip repeats (tight loops)
                    run->edges[run->edge_w % run->edge_n].to   = pc;
                    run->edges[run->edge_w % run->edge_n].lr   = (uint32_t)cpu->gprs[14];
                    run->edge_w++;
                }
            }
        }
        run->prev_pc = pc;
        // GETSTR=1: trace get_string (0x2BBFAC) — log the caller, the decoded nokstr (PPM
        // string ID, or ascii), and the resolved text (read at the function's return). Maps
        // any on-screen string to the code that requests it. GETSTRN caps the number logged.
        if (run->getstr_enabled) {
            static uint32_t gs_ret = 0, gs_lr = 0, gs_in = 0; static int gs_wide = 0;
            uint32_t gs_pc  = run->h.mach.mad2.fw.get_string   ? run->h.mach.mad2.fw.get_string   : 0x002BBFACu;
            uint32_t gs_wpc = run->h.mach.mad2.fw.w_get_string ? run->h.mach.mad2.fw.w_get_string : 0x002BBCB8u;
            if ((pc == gs_pc || pc == gs_wpc) && gs_ret == 0 && run->getstr_cap > 0) {
                gs_in = (uint32_t)cpu->gprs[0];
                gs_lr = (uint32_t)cpu->gprs[14];
                gs_ret = gs_lr & ~1u;
                gs_wide = (pc == gs_wpc);
            } else if (gs_ret && pc == gs_ret) {
                uint32_t res = (uint32_t)cpu->gprs[0];
                uint8_t b0 = run->c->ram[gs_in & DCT3_RAM_MASK];
                uint8_t b1 = run->c->ram[(gs_in + 1) & DCT3_RAM_MASK];
                uint8_t b2 = run->c->ram[(gs_in + 2) & DCT3_RAM_MASK];
                char txt[64]; int n = 0, zeros = 0;          // skip 0 bytes (UCS-2), stop on 00 00
                for (int i = 0; i < 120 && n < 60; ++i) {
                    uint8_t ch = run->c->ram[(res + (uint32_t)i) & DCT3_RAM_MASK];
                    if (ch == 0) { if (++zeros >= 2) break; continue; }
                    zeros = 0; txt[n++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '.';
                }
                txt[n] = 0;
                const char* tag = gs_wide ? "w" : " ";
                if (b0 == 0x04 && b1 != 0xFF)
                    provenance_out("[getstr%s] id=%04X caller=%06X -> \"%s\"\n", tag, (b1 << 8) | b2, gs_lr, txt);
                else
                    provenance_out("[getstr%s] ascii  caller=%06X -> \"%s\"\n", tag, gs_lr, txt);
                run->getstr_cap--; gs_ret = 0;
            }
        }
        if (run->watch && pc == run->watch && run->wt_ring) {     // WATCHTAIL: ring of last n hits
            static long wvalr = -1;
            if (wvalr == -1) wvalr = cfg->watchval ? (long)strtoul(cfg->watchval,NULL,0) : -2;
            if (wvalr == -2 || (uint32_t)cpu->gprs[0] == (uint32_t)wvalr) {
                long i = run->wt_w % run->wt_n;
                run->wt_ring[i].lr = (uint32_t)cpu->gprs[14]; run->wt_ring[i].r0 = (uint32_t)cpu->gprs[0];
                run->wt_ring[i].r1 = (uint32_t)cpu->gprs[1]; run->wt_ring[i].r2 = (uint32_t)cpu->gprs[2];
                run->wt_ring[i].r5 = (uint32_t)cpu->gprs[5]; run->wt_ring[i].r6 = (uint32_t)cpu->gprs[6];
                run->wt_ring[i].step = run->steps; run->wt_w++;
            }
        }
        if (run->watch && pc == run->watch && !run->wt_ring && run->watch_hits < run->watch_max) {
            static long wval = -1;
            if (wval == -1) wval = cfg->watchval ? (long)strtoul(cfg->watchval,NULL,0) : -2;
            if (wval == -2 || (uint32_t)cpu->gprs[0] == (uint32_t)wval) {
                provenance_out("[watch] %08X  LR=%08X r0=%08X r1=%08X r2=%08X r5=%08X r6=%08X r7=%08X r9=%08X (step %ld)\n",
                       pc, (uint32_t)cpu->gprs[14], (uint32_t)cpu->gprs[0],
                       (uint32_t)cpu->gprs[1], (uint32_t)cpu->gprs[2],
                       (uint32_t)cpu->gprs[5],
                       (uint32_t)cpu->gprs[6], (uint32_t)cpu->gprs[7],
                       (uint32_t)cpu->gprs[9], run->steps);
                if (cfg->watchbuf) {
                    uint32_t bp = (uint32_t)cpu->gprs[1];
                    unsigned bn = cfg->watchbuflen ?
                        (unsigned)strtoul(cfg->watchbuflen, NULL, 0) : 16u;
                    if (bn > 64u) bn = 64u;
                    provenance_out("        r1buf:");
                    for (unsigned k = 0; k < bn; ++k)
                        provenance_out("%02X", run->c->ram[(bp + k) & DCT3_RAM_MASK]);
                    provenance_out("\n");
                }
                uint32_t sp = (uint32_t)cpu->gprs[13];
                provenance_out("        stack:");
                for (int k = 0; k < 12; ++k) {
                    uint32_t w = rd32(run->c, sp + (uint32_t)k*4);
                    if (w >= 0x200000 && w < 0x400000) provenance_out(" %08X", w);   // flash return addrs
                }
                provenance_out("\n");
                run->watch_hits++;
            }
        }
        // (Shared-harness observe + halt/power-off handling now runs unconditionally
        // above, before the probes bypass. This region is probe-only from here on.)
        // CFTRACE: classify the instruction about to execute (BL/BLX/BX), pre-step.
    probes_bypass_post:
        /* A scripted tray edge is scheduled in instruction steps, not RTC
         * cycles. Keep the normal fast path until a script is supplied. */
        if (defer_frontend && !frontend_deferred)
            next_frontend_rtc = run->sim_host.events ? 0 :
                boot_trace_next_frontend_rtc(run, replay_armed);
        uint32_t cft_site = 0; uint32_t cft_mode = 0;
        int cft_kind = 0, cft_size = 2, cft_print = 0;
        // Gated on cft_on/callring (see the master-guard note above): the opcode
        // fetch + decode below runs every step otherwise, while the post-step
        // consumer only acts when printing or recording (kind stays 0 here and
        // it skips too).
        if (cft_on || g_callring) {
        cft_site = pc; cft_mode = cpu->cpsr.priv;
        cft_size = cpu->cpsr.t ? 2 : 4;   // kind: 0 none 1 BL 2 BLX 3 BX
        cft_print = cft_on && run->steps >= cft_after && cft_cap > 0 && (!cft_until || run->steps <= cft_until);
        if (cft_print || g_callring) {
            uint32_t a = cft_site & DCT3_RAM_MASK;
            if (cpu->cpsr.t) {
                uint16_t op = (uint16_t)((run->c->ram[a] << 8) | run->c->ram[(a + 1) & DCT3_RAM_MASK]);
                if ((op & 0xF800u) == 0xF000u) {           // Thumb BL/BLX imm (32-bit)
                    uint16_t op2 = (uint16_t)((run->c->ram[(a + 2) & DCT3_RAM_MASK] << 8) | run->c->ram[(a + 3) & DCT3_RAM_MASK]);
                    cft_size = 4;
                    if ((op2 & 0xF800u) == 0xF800u) cft_kind = 1;        // BL
                    else if ((op2 & 0xF800u) == 0xE800u) cft_kind = 2;   // BLX imm
                } else if ((op & 0xFF80u) == 0x4700u) {    // Thumb BX / BLX reg
                    cft_kind = (op & 0x80u) ? 2 : 3;
                }
            } else {
                uint32_t ins = ((uint32_t)run->c->ram[a] << 24) | ((uint32_t)run->c->ram[(a + 1) & DCT3_RAM_MASK] << 16)
                             | ((uint32_t)run->c->ram[(a + 2) & DCT3_RAM_MASK] << 8) | run->c->ram[(a + 3) & DCT3_RAM_MASK];
                if ((ins & 0x0F000000u) == 0x0B000000u) cft_kind = 1;        // ARM BL
                else if ((ins & 0xFE000000u) == 0xFA000000u) cft_kind = 2;   // ARM BLX imm
                else if ((ins & 0x0FFFFFF0u) == 0x012FFF10u) cft_kind = 3;   // ARM BX
                else if ((ins & 0x0FFFFFF0u) == 0x012FFF30u) cft_kind = 2;   // ARM BLX reg
            }
        }
        } // end gated CFTRACE decode (cft_on || g_callring)
        dct3_step(run->c);
        // CFTRACE / CALLLOG: log/record the branch if taken (post-step PC diverged).
        if (cft_kind) {
            uint32_t newpc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
            if (newpc != cft_site + (uint32_t)cft_size) {
                if (cft_print) {
                    static const char* MK[] = { "", "BL ", "BLX", "BX " };
                    provenance_out("[cf] %s %06X->%06X lr=%06lX m=%s @%ld\n",
                           MK[cft_kind], cft_site & 0xFFFFFFu, newpc & 0xFFFFFFu,
                           (unsigned long)(cpu->gprs[14] & 0xFFFFFFu), cf_mode_str(cft_mode), run->steps);
                    cft_cap--;
                }
                if (g_callring)
                    callring_push(cft_site, newpc, (uint32_t)cpu->gprs[14],
                                  (uint8_t)cft_kind, (uint8_t)cft_mode);
            }
        }
        machine_tick(&run->h.mach, (uint32_t)cpu->cycles);
#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    idle_wait_after_tick:;
#endif
        if (run->h.mach.dsp_event_halted) {
            ++run->steps;
            break;
        }
        if (exec_toggle_waiting >= 0 &&
            !dsp_domain_request_pending(&run->h.mach)) {
            provenance_out("[dsp-domain] exec threaded=%d @step=%llu\n",
                           dsp_domain_threaded(&run->h.mach),
                           (unsigned long long)((uint64_t)run->steps + 1u));
            exec_toggle_waiting = -1;
        }
        if (exec_toggle_next < exec_toggle_count &&
            (uint64_t)run->steps + 1u >=
                exec_toggles[exec_toggle_next].completed_step) {
            if (!dsp_domain_request_threaded(
                    &run->h.mach, exec_toggles[exec_toggle_next].threaded)) {
                provenance_err("[dsp-domain] exec toggle rejected @step=%llu\n",
                               (unsigned long long)((uint64_t)run->steps + 1u));
                *status = 2;
                return BT_EXIT;
            }
            exec_toggle_waiting = (int)exec_toggle_next++;
        }
        /* Firmware reset is consumed at the completed-instruction boundary.
         * The lifecycle resets CPU/device state and rebinds frontend-owned
         * monitor/oracle pointers; it is never a harness terminal halt. */
        if (run->h.mach.mad2.reset_request && !run->h.mach.mad2.power_off) {
            /* Latch the CATCH-time cause into the run-level reset ledger
             * before the lifecycle rebuilds volatile machine state. */
            uint64_t reset_total = run->h.mach.diag.reset_total;
            if (reset_total != run->reg_last_reset_total) {
                run->reg_last_reset_total = reset_total;
                registration_run_note_reset_request(
                    &run->reg_run, run->h.mach.diag.reset_last_reason,
                    (uint64_t)(run->steps + 1));
            }
            int reset_result = boot_trace_consume_warm_reset(run);
            if (reset_result < 0) return BT_EXIT;
            if (reset_result > 0) {
                /* Firmware-initiated reset under the GUI: identical to the user
                 * pressing R — BT_REBOOT runs the same warm-reboot phase (full
                 * machine_init, flash/EEPROM retained, setup/provisioner NOT
                 * re-run), then re-runs. Headless keeps stepping: the capture
                 * policy owns the verdict there. */
                if (run->gui_on) {
                    provenance_out("[reset] firmware request consumed; GUI warm reboot (as R key)\n");
                    return BT_REBOOT;
                }
                continue;
            }
        }
        /* R0 census join (every post-tick sample, observation-only):
         * handset sample plus read-only BTS snapshot joined after the
         * completed platform slice. Runs only with a REG_CENSUS
         * subscription (MDILOG/VERBOSE); unsubscribed runs skip the
         * ledger build, trace step, verdict machine and GUI tracking.
         * Arming consults cached pure BTS scalars, not the census;
         * the completion latch (arming fallback) rides this same join
         * and is likewise subscribed-only — acceptable, as unsubscribed
         * runs never arm calls/SMS off a latched completion. */
        if (run->reg_run_bound &&
            observation_wants(&run->obs_req, OBS_FEATURE_REG_CENSUS)) {
            const CobbaRfOwner *reg_owner =
                boot_trace_cached_owner(&run->h.mach.cobba_rf);
            GsmBtsRegistrationLedger reg_ledger;
            cobba_rf_registration_ledger(reg_owner, &reg_ledger);
            registration_run_step(&run->reg_run, &reg_ledger,
                                  boot_trace_reg_gui_content(
                                      &run->h.mach.mad2.display),
                                  (uint64_t)(run->steps + 1));
        }
        bool snapshot_due = false;
        bool snapshot_local_peer = false;
        /* In the domain-owned peer path main only has work when it has
         * a host PCM source, a monitor to attach, or a record to deliver.
         * Keep servewatch at its original per-instruction sample point. */
        if (!legacy_scenarios_armed && run->gsm_live_peer_enabled &&
            run->gsm_live_peer_initialized && run->gsm_live_peer_domain_owned &&
            (!g_pcmin_any_source_active || run->pcm_input_domain_owned) &&
            !boot_trace_monitor_attach_pending(run) &&
            !g_gui_cosim.protocol_action_count &&
            !native_d2m_observer_pending(&run->h.mach)) {
            boot_trace_servewatch(run);
            if (lean_post) {
                harness_post_step(&run->hc, &run->h.mach, run->c);
                goto step_interrupts;
            }
            goto scenarios_heartbeat;
        }
        /* F4a (now conditional, F4 step 3): in parallel mode, GSM
         * drains that still run on main read and mutate the same
         * cobba_rf/BTS world the worker ticks, so park the worker at
         * its committed frontier before them. The harness loop is one
         * dct3_step(), making this per-instruction serialization —
         * it applies only while a functional main consumer is active
         * (legacy scenarios, non-domain-owned peer, host PCM source).
         * With peer/media domain-owned, main submits requests and
         * reads status only, and the window stays open between bus
         * funnels. Design:. */
        if (dsp_domain_sched_mode() == 1 &&
            boot_trace_main_gsm_sync_reason(run) != DSP_SYNC_UNCLASSIFIED &&
            dsp_domain_sync_reason(&run->h.mach, boot_trace_main_gsm_sync_reason(run)) != 0) {
            provenance_err("[dsp-domain] threaded frontier sync failed before GSM drains; halting\n");
            *status = 2;
            return BT_EXIT;
        }
        if (!run->pcm_input_domain_owned && g_pcmin_any_source_active)
            pcmin_sync_bts_tch(&run->h.mach.mad2,
                               run->h.mach.mad2.rtc_mono);
        /* Attach as soon as lazy init publishes the backend, while parked.
         * Steady GUI collection happens at the presentation boundary; its
         * ordinary monitor indices must never race the domain producer. */
        if (boot_trace_monitor_attach_pending(run)) {
            if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_MONITOR_ATTACH) != 0) {
                *status = 2; return BT_EXIT;
            }
            (void)cosim_console_try_attach(&g_gui_cosim);
        }
        if (run->gsm_live_peer_enabled && run->gsm_live_peer_initialized) {
            GuiCosimAction live_action;
            if (cosim_console_take_protocol_action(&g_gui_cosim,
                                                   &live_action)) {
                if (run->gsm_live_peer_domain_owned) {
                    /* F4b: main only submits the request; the domain
                     * service applies it at the next tick boundary. */
                    dsp_domain_materialize(&run->h.mach);
                    if (!gsm_live_peer_gui_queue_push(&run->lp_gui_queue,
                                    &live_action, run->h.mach.mad2.rtc_mono))
                        provenance_err("[gsm-live-peer] GUI action queue full; request dropped\n");
                } else {
                    boot_trace_live_peer_action(&run->gsm_live_peer, &live_action);
                }
            }
            if (!run->gsm_live_peer_domain_owned)
                gsm_live_peer_script_service(&run->gsm_live_peer_script, &run->gsm_live_peer, run->h.mach.mad2.rtc_mono);
#ifndef DCT3_RELEASE
            /* Internet handset-link intake: main-loop drain only while
             * the main thread owns the peer; the domain service drains
             * at its own tick admission in F4b mode. */
            if (!run->gsm_live_peer_domain_owned)
                boot_trace_link_drain(run);
#endif
        }
        /* Live peers and domain-owned scenarios consume the BTS speech queue
         * on its producer thread. Synchronized legacy consumers drain here. */
        if (!run->gsm_live_peer_domain_owned && !boot_trace_scenario_owns_tch(run))
            boot_trace_drain_tch(&run->h.mach);
        boot_trace_servewatch(run);
        if (!legacy_scenarios_armed && !run->gsm_live_peer_enabled)
            goto scenarios_bypass_post;
        /* Native D2M is a handset-side MCU-consumed observation.  Drain the
         * neutral observer before polling the BTS-owned COBBA ledger; a
         * COBBA d2m=0 completion marker is never used as native completion.
         * W2: adapter/peer native joins happen only with a NATIVE_JOIN
         * subscription.  The pop itself stays (W3 gates collection); the
         * dispatch below is the subscribed consumer. */
        {
            NativeD2mReport native_report;
            unsigned native_budget = 16u;
            const int native_joined =
                observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
            while (native_budget-- &&
                   native_d2m_observer_pop(&run->h.mach, &native_report) > 0) {
                if (!native_joined)
                    continue;
                if (run->mixed_mo_sms_domain_owned &&
                    (gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg) ||
                     gsm_mixed_leg_is_mt_call(gsm_mixed_active_leg) ||
                     gsm_mixed_leg_is_mo_call(gsm_mixed_active_leg) ||
                     gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg))) {
                    if (!native_report_queue_push(&run->mixed_native_reports, &native_report,
                                                  run->h.mach.mad2.rtc_mono, gsm_mixed_active_leg)) {
                        provenance_err("[gsm-mo-sms] native report queue overflow\n");
                        *status = 2; return BT_EXIT;
                    }
                    continue;
                }
                if (run->gsm_live_peer_enabled && run->gsm_live_peer_initialized) {
                    (void)gsm_live_peer_service_native(&run->gsm_live_peer,
                                                       &native_report);
                } else if (run->gsm_mixed_chain_enabled &&
                    !gsm_mixed_chain_route_native(&run->gsm_mixed_chain,
                                                  &native_report))
                    continue;
                if (run->gsm_mo_sms_enabled && run->gsm_mo_sms_armed &&
                    (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg)) &&
                    !run->gsm_mo_sms_retired) {
                    boot_trace_mo_sms_native(run, &native_report);
                } else if (run->mt_sms_domain_owned) {
                    /* LA1: queue the report for the worker service;
                     * it drops or accepts exactly as the armed gate
                     * did here. Overflow is loud, never silent. */
                    if (run->mt_sms_native_head - run->mt_sms_native_tail < 64u) {
                        run->mt_sms_native_q[run->mt_sms_native_head++ % 64u] =
                            native_report;
                    } else if (!run->mt_sms_native_overflow) {
                        run->mt_sms_native_overflow = 1;
                        provenance_err("[gsm-sms] native queue overflow; report dropped\n");
                    }
                } else if (run->gsm_mt_sms_enabled && run->gsm_mt_sms_armed &&
                           (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg))) {
                    boot_trace_mt_sms_native(run, &native_report);
                                } else if (run->gsm_p1_enabled && run->gsm_p1_provisioned &&
                           (!run->gsm_mixed_chain_enabled ||
                            gsm_mixed_leg_is_mt_call(gsm_mixed_active_leg))) {
                    boot_trace_p1_native(run, &native_report);
                } else if (run->gsm_mo_enabled && run->gsm_mo_armed &&
                           (!run->gsm_mixed_chain_enabled ||
                            gsm_mixed_leg_is_mo_call(gsm_mixed_active_leg))) {
                    boot_trace_mo_native(run, &native_report);
                }
            }
        }
        if (run->gsm_live_peer_enabled && run->gsm_live_peer_initialized &&
            !run->gsm_live_peer_domain_owned) {
            /* Legacy owner-thread consumption. When the domain owns
             * the peer (F4b), boot_trace_domain_service performs this
             * exact sequence at the tick admission point instead. */
            CobbaRfP1Event live_event;
            unsigned live_budget = 16u;
            CobbaRfOwner *live_owner =
                boot_trace_cached_owner(&run->h.mach.cobba_rf);
            while (live_budget-- &&
                   cobba_rf_p1_stream_pop(live_owner,
                                          &live_event) > 0)
                (void)gsm_live_peer_service_p1(&run->gsm_live_peer, &live_event);
            (void)gsm_live_peer_poll(&run->gsm_live_peer, 1u);
            boot_trace_csd_service(run, &run->h.mach.cobba_rf);
#ifndef DCT3_RELEASE
            boot_trace_link_drain(run);
#endif
            gsm_live_peer_script_report(&run->gsm_live_peer_script, &run->gsm_live_peer, run->h.mach.mad2.rtc_mono);
        }
        if (!legacy_scenarios_armed) goto scenarios_heartbeat;
        /* MO-SMS begins only when the stock UI causes a real access attempt.
         * Arming establishes the shared-stream baseline; it does not inject a
         * page, RACH, assignment, protocol byte, UI result, or SIM write. */
        if (run->gsm_mo_sms_enabled && !run->gsm_mo_sms_armed &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg)) &&
            !run->gsm_mo_sms_arm_failed && !run->gsm_mo_sms_retired &&
            (uint64_t)run->steps + 1u >= run->gsm_mo_sms_after) {
            const uint8_t serving = gsm_p1_serving_state(run->c);
            const SubscriberRegistration cs = subscriber_registration(&run->h.mach.cobba_rf);
            const int wait_mask = cs.wait_mask;
            if (wait_mask != 0 && wait_mask != run->gsm_mo_sms_last_wait_mask) {
                provenance_out("[gsm-mo-sms] wait after-lower-bound=%llu step=%llu "
                       "timeline=%u locked=%u frozen=%u serving=%02X "
                       "missing=%s%s%s%s\n",
                       (unsigned long long)run->gsm_mo_sms_after,
                       (unsigned long long)(run->steps + 1), cs.bts_timeline,
                       cs.bts_locked, cs.bts_cfg_frozen, serving,
                       !cs.bts_timeline ? "timeline " : "",
                       !cs.bts_locked ? "locked " : "",
                       !cs.bts_cfg_frozen ? "frozen " : "",
                       (wait_mask & 8) ? "serving" : "");
            }
            run->gsm_mo_sms_last_wait_mask = wait_mask;
            /* Auto mode arms (and re-arms: should_arm covers the first
             * arm, should_rearm the post-completion ones) only while the
             * stock composer/editor screen proves the phone is doing SMS.
             * Both adapters accept any RACH and this block pops the shared
             * P1 stream first, so an ungated arm would hijack a voice
             * call's RACH; the gate keeps call-only auto runs on the
             * proven call path untouched. */
            if (wait_mask == 0 &&
                (!run->gsm_mo_sms_auto ||
                 ((gsm_mo_auto_arm_should_arm(&run->gsm_mo_sms_auto_policy) ||
                   gsm_mo_auto_arm_should_rearm(&run->gsm_mo_sms_auto_policy)) &&
                  gsm_mo_sms_editor_gate(&run->h.mach.mad2,
                                         &run->gsm_mo_sms_editor_last)))) {
                const MixedMoSmsArmRequest request = {
                    .cycle = run->h.mach.mad2.rtc_mono, .step = (uint64_t)run->steps + 1u,
                    .state = cs, .serving = serving, .pending = 1u,
                };
                if (run->mixed_mo_sms_domain_owned) {
                    if (!run->mixed_mo_sms_arm.pending)
                        run->mixed_mo_sms_arm = request;
                } else {
                    boot_trace_mo_sms_arm(run, gsm_mixed_active_leg, &request);
                }
            }
        }
        /* The frontend is the sole P1 stream consumer.  The MO-SMS adapter
         * receives immutable records and its poll observes only queue/ledger
         * progress, so physical admission and delivery remain distinct. */
        if ((!run->gsm_mixed_chain_enabled || !run->mixed_mo_sms_domain_owned ||
             run->mixed_mo_sms_complete) &&
            run->gsm_mo_sms_enabled && run->gsm_mo_sms_armed &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg)) &&
            !run->gsm_mo_sms_retired) {
            if (run->mixed_mo_sms_domain_owned && run->mixed_mo_sms_complete)
                (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
            if (!run->mixed_mo_sms_domain_owned)
                boot_trace_mo_sms_events(run);
            if (!run->gsm_mo_sms_verdict_done &&
                gsm_mo_sms_adapter_physical_complete(&run->gsm_mo_sms)) {
                CobbaRfNativeChannelState native;
                GsmBtsRxAssignment assignment;
                GsmBtsSdcchDl sdcch;
                const uint8_t serving = gsm_p1_serving_state(run->c);
                int wait_mask;
                memset(&native, 0, sizeof native);
                memset(&assignment, 0, sizeof assignment);
                memset(&sdcch, 0, sizeof sdcch);
                cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
                CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                (void)cobba_rf_bts_rx_assignment_state(&cobba_owner8, &assignment);
                CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_sdcch_dl_ledger(&cobba_owner9, &sdcch);
                /* Bit 1 is BTS-visible registration; the MMI serving byte is
                 * provenance only. */
                const int mo_sms_rel_bts_registered =
                    gsm_bts_registration_known(&cobba_owner8);
                wait_mask = (!mo_sms_rel_bts_registered ? 1 : 0) |
                    (native.valid ? 2 : 0) |
                    (native.generation <= run->gsm_mo_sms.native_config_epoch ? 4 : 0) |
                    (assignment.valid ? 8 : 0) |
                    (sdcch.pending || sdcch.air_pending ? 16 : 0);
                if (!run->gsm_mo_sms_release_reported) {
                    provenance_out("[gsm-mo-sms] progress physical CP/RP and channel release complete "
                           "state=%s outcome=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                           gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                           run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                               ? "success" : "rp-error",
                           run->gsm_mo_sms.assignment_generation,
                           run->gsm_mo_sms.config_epoch,
                           run->gsm_mo_sms.native_config_epoch,
                           (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                           run->gsm_mo_sms.last_tx_provenance);
                    gsm_mo_sms_diag(&run->gsm_mo_sms);
                    provenance_out("\n");
                    run->gsm_mo_sms_release_reported = 1;
                }
                if (wait_mask != 0 &&
                    wait_mask != run->gsm_mo_sms_release_wait_mask) {
                    provenance_out("[gsm-mo-sms] idle-wait step=%llu serving=%02X "
                           "native=%u/%u assignment=%u/%u/%u sdcch=%u/%u mask=%d\n",
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch, sdcch.pending,
                           sdcch.air_pending, wait_mask);
                }
                run->gsm_mo_sms_release_wait_mask = wait_mask;
                if (wait_mask == 0) {
                    const int outcome_ok =
                        gsm_mo_sms_get_outcome(&run->gsm_mo_sms.sms) ==
                        run->gsm_mo_sms_cfg.outcome;
                    const int protocol_ok =
                        run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_COMPLETE &&
                        run->gsm_mo_sms.protocol_complete &&
                        gsm_mo_sms_done(&run->gsm_mo_sms.sms);
                    provenance_out("[gsm-mo-sms] serving-checkpoint step=%llu "
                           "serving=%02X native=%u/%u "
                           "assignment=%u/%u/%u sdcch=%u/%u\n",
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch, sdcch.pending,
                           sdcch.air_pending);
                    const int pass = run->gsm_mo_sms_payload_checked &&
                        run->gsm_mo_sms_payload_ok && outcome_ok && protocol_ok;
                    if (run->gsm_mo_sms_auto) {
                        provenance_out("[gsm-mo-sms] auto-cycle result=%s state=%s network=%s "
                               "tuple=%u/%u/%u source_seq=%llu provenance=%02X\n",
                               pass ? "PASS" : "FAIL",
                               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                               run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                                   ? "RP-ACK" : "RP-ERROR",
                               run->gsm_mo_sms.assignment_generation,
                               run->gsm_mo_sms.config_epoch,
                               run->gsm_mo_sms.native_config_epoch,
                               (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                               run->gsm_mo_sms.last_tx_provenance);
                        if (!pass) {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_MO_SMS_AUTO_FAIL,
                                .reason1 = !run->gsm_mo_sms_payload_checked || !run->gsm_mo_sms_payload_ok ?
                                "submit-fixture-mismatch" : "",
                                .reason2 = !outcome_ok ? " network-outcome-mismatch" :
                                !protocol_ok ? " protocol-completion-mismatch" : "",
                                .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                                .done = &run->gsm_mo_sms_verdict_done, .enabled = &run->gsm_mo_sms_enabled });
                        } else {
                            /* A passing auto cycle stays open: observe the
                             * completion, then re-init a fresh adapter and
                             * drop the frontend arm so the editor-gated arm
                             * block re-arms (rearmed() lands there, on the
                             * actual re-arm). */
                            run->gsm_mo_sms_verdict_pass = 1;
                            gsm_mo_auto_arm_observe_complete(
                                &run->gsm_mo_sms_auto_policy);
                            if (!gsm_mo_sms_adapter_init_config(
                                    &run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
                                provenance_verdict_report(&(ProvenanceVerdictEvent){
                                    .kind = PROVENANCE_VERDICT_MO_SMS_AUTO_REARM_REJECTED,
                                    .done = &run->gsm_mo_sms_verdict_done, .enabled = &run->gsm_mo_sms_enabled });
                            } else {
                                run->gsm_mo_sms_armed = 0;
                                run->gsm_mo_sms_verdict_pass = 0;
                                run->gsm_mo_sms_link_reported = 0;
                                run->gsm_mo_sms_release_reported = 0;
                                run->gsm_mo_sms_payload_checked = 0;
                                run->gsm_mo_sms_payload_ok = 0;
                                run->gsm_mo_sms_disc_ledger_seen = 0;
                                run->gsm_mo_sms_disc_ledger_lost = 0;
                                run->gsm_mo_sms_last_wait_mask = -1;
                                run->gsm_mo_sms_release_wait_mask = -1;
                                provenance_out("[gsm-mo-sms] auto-cycle re-arm pending "
                                       "completions=%u state=%s\n",
                                       run->gsm_mo_sms_auto_policy.completions,
                                       gsm_mo_sms_adapter_state_name(
                                           run->gsm_mo_sms.state));
                            }
                        }
                    } else if (pass) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_MO_SMS_PASS,
                            .network = run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS ?
                            "RP-ACK" : "RP-ERROR",
                            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                            .gen = run->gsm_mo_sms.assignment_generation, .epoch = run->gsm_mo_sms.config_epoch,
                            .native = run->gsm_mo_sms.native_config_epoch,
                            .seq = run->gsm_mo_sms.last_tx_source_sequence, .prov = run->gsm_mo_sms.last_tx_provenance,
                            .pass = &run->gsm_mo_sms_verdict_pass, .done = &run->gsm_mo_sms_verdict_done });
                    } else {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_MO_SMS_FAIL,
                            .reason1 = !run->gsm_mo_sms_payload_checked || !run->gsm_mo_sms_payload_ok ?
                            "submit-fixture-mismatch" : "",
                            .reason2 = !outcome_ok ? " network-outcome-mismatch" :
                            !protocol_ok ? " protocol-completion-mismatch" : "",
                            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                            .done = &run->gsm_mo_sms_verdict_done });
                    }
                    /* Auto mode never closes here: a passing cycle re-arms
                     * through the arm block; only knob mode (which alone can
                     * run the loopback/mixed tails below) finalizes. */
                    if (run->gsm_sms_loopback_enabled && run->gsm_mo_sms_verdict_pass) {
                        CobbaRfContractState loop_cs;
                        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
                        cobba_rf_contract_state(&cobba_owner10, &loop_cs);
                        if (!gsm_sms_loopback_commit_mo_idle(
                                &run->gsm_sms_loopback, loop_cs.master_qs,
                                run->gsm_mo_sms.assignment_generation,
                                run->gsm_mo_sms.config_epoch,
                                run->gsm_mo_sms.native_config_epoch)) {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_LOOPBACK_MO_IDLE_COMMIT_REJECTED,
                                .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                                .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
                        } else {
                            run->gsm_sms_loopback_mo_p1_sequence =
                                run->gsm_mo_sms.last_sequence;
                            run->gsm_sms_loopback_mo_native_sequence =
                                run->gsm_mo_sms.native_last_sequence;
                            run->gsm_sms_loopback_mo_source_sequence =
                                run->gsm_mo_sms.last_tx_source_sequence;
                            run->gsm_mo_sms_retired = 1;
                            run->gsm_mo_sms_armed = 0;
                            provenance_out("[gsm-loopback] MO leg complete master_qs=%llu "
                                   "due_qs=%llu tuple=%u/%u/%u p1_floor=%llu "
                                   "native_floor=%llu source_floor=%llu state=%s\n",
                                   (unsigned long long)loop_cs.master_qs,
                                   (unsigned long long)run->gsm_sms_loopback.due_qs,
                                   run->gsm_mo_sms.assignment_generation,
                                   run->gsm_mo_sms.config_epoch,
                                   run->gsm_mo_sms.native_config_epoch,
                                   (unsigned long long)
                                       run->gsm_sms_loopback_mo_p1_sequence,
                                   (unsigned long long)
                                       run->gsm_sms_loopback_mo_native_sequence,
                                   (unsigned long long)
                                       run->gsm_sms_loopback_mo_source_sequence,
                                   gsm_sms_loopback_state_name(
                                       run->gsm_sms_loopback.state));
                        }
                    } else if (run->gsm_sms_loopback_enabled) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_LOOPBACK_MO_LEG_VERDICT_FAILED,
                            .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
                    }
                }
            }
        }
        /* M3 dwell is a real-air interval between two fully released
         * transactions.  Any loss of registered idle during the dwell is a
         * failure; only the exact due boundary transfers P1 ownership to a
         * fresh MT adapter. */
        if (run->gsm_sms_loopback_enabled && !run->gsm_sms_loopback_failed &&
            run->gsm_sms_loopback.state == GSM_SMS_LOOPBACK_WAIT_DELAY) {
            CobbaRfContractState loop_cs;
            CobbaRfNativeChannelState native;
            GsmBtsRxAssignment assignment;
            GsmBtsPage page;
            GsmBtsSdcchDl sdcch;
            int idle_mask;
            memset(&native, 0, sizeof native);
            memset(&assignment, 0, sizeof assignment);
            memset(&page, 0, sizeof page);
            memset(&sdcch, 0, sizeof sdcch);
            CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_state(&cobba_owner11, &loop_cs);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            (void)cobba_rf_bts_rx_assignment_state(&cobba_owner12, &assignment);
            CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            cobba_rf_sdcch_dl_ledger(&cobba_owner13, &sdcch);
            /* Bit 1 is BTS-visible registration; the MMI serving byte is
             * provenance only. */
            const int loopback_bts_registered =
                gsm_bts_registration_known(&cobba_owner11);
            idle_mask = (!loopback_bts_registered ? 1 : 0) |
                (native.valid ? 2 : 0) | (assignment.valid ? 4 : 0) |
                (sdcch.pending || sdcch.air_pending ? 8 : 0);
            if (idle_mask != 0) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_LOOPBACK_DWELL_LEFT_IDLE,
                    .master_qs = loop_cs.master_qs, .due_qs = run->gsm_sms_loopback.due_qs,
                    .mask = idle_mask,
                    .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
            } else if (gsm_sms_loopback_arm_ready(&run->gsm_sms_loopback,
                                                   loop_cs.master_qs)) {
                if (!gsm_sms_loopback_commit_mt_arm(&run->gsm_sms_loopback,
                                                     loop_cs.master_qs)) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ARM_BOUNDARY_REJECTED,
                        .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                        .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
                } else {
                    provenance_out("[gsm-loopback] dwell complete master_qs=%llu "
                           "elapsed_qs=%llu frames=%llu state=%s\n",
                           (unsigned long long)loop_cs.master_qs,
                           (unsigned long long)(loop_cs.master_qs -
                               run->gsm_sms_loopback.mo_master_qs),
                           (unsigned long long)
                               run->gsm_sms_loopback.delay_frames,
                           gsm_sms_loopback_state_name(
                               run->gsm_sms_loopback.state));
                }
            }
        }
        /* Arm the SMS paging transaction only after the real BTS timeline is
         * locked/frozen and the BTS registration ledger shows an accepted LU
         * on the current cell epoch. This is a one-shot setup gate; all
         * subsequent work is event/ledger driven and therefore contains no
         * environment reads. */
            if (run->mixed_mt_sms_domain_owned) {
                if (!run->mixed_mt_sms_arm.pending)
                    run->mixed_mt_sms_arm = (MixedMtSmsArmRequest){
                        .cycle = run->h.mach.mad2.rtc_mono,
                        .step = (uint64_t)run->steps + 1u, .pending = 1u,
                    };
            } else {
                const MixedMtSmsArmRequest request = {
                    .cycle = run->h.mach.mad2.rtc_mono,
                    .step = (uint64_t)run->steps + 1u, .pending = 1u,
                };
                boot_trace_mt_sms_arm(run, &request);
            }
        if (run->gsm_mt_sms_enabled && run->gsm_mt_sms_armed &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg))) {
        if (run->gsm_mt_sms_enabled && run->gsm_mt_sms_armed &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg))) {
            if (!run->mixed_mt_sms_domain_owned)
                boot_trace_mt_sms_events(run);
        }
            if ((!run->mixed_mt_sms_domain_owned || run->mixed_mt_sms_complete) &&
                !run->gsm_mt_sms_verdict_done &&
                gsm_mt_sms_adapter_complete(&run->gsm_mt_sms)) {
                if (run->mixed_mt_sms_domain_owned && run->mixed_mt_sms_complete)
                    (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
                CobbaRfNativeChannelState native;
                GsmBtsRxAssignment assignment;
                GsmBtsSdcchDl sdcch;
                const uint8_t serving = gsm_p1_serving_state(run->c);
                int wait_mask;

                memset(&native, 0, sizeof native);
                memset(&assignment, 0, sizeof assignment);
                memset(&sdcch, 0, sizeof sdcch);
                cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
                CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                (void)cobba_rf_bts_rx_assignment_state(&cobba_owner16, &assignment);
                CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_sdcch_dl_ledger(&cobba_owner17, &sdcch);
                /* Bit 1 is BTS-visible registration; the MMI serving byte is
                 * provenance only. */
                const int mt_sms_rel_bts_registered =
                    gsm_bts_registration_known(&cobba_owner16);
                wait_mask = (!mt_sms_rel_bts_registered ? 1 : 0) |
                    (native.valid ? 2 : 0) |
                    (native.generation <= run->gsm_mt_sms.native_config_epoch ? 4 : 0) |
                    (assignment.valid ? 8 : 0) |
                    (sdcch.pending || sdcch.air_pending ? 16 : 0);
                if (!run->gsm_mt_sms_release_reported) {
                    provenance_out("[gsm-sms] progress physical CP/RP and channel release complete "
                           "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                           gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                           run->gsm_mt_sms.assignment_generation,
                           run->gsm_mt_sms.config_epoch,
                           run->gsm_mt_sms.native_config_epoch,
                           (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                           run->gsm_mt_sms.last_tx_provenance);
                    gsm_mt_sms_diag(&run->gsm_mt_sms);
                    provenance_out("\n");
                    run->gsm_mt_sms_release_reported = 1;
                }
                if (wait_mask != 0 &&
                    wait_mask != run->gsm_mt_sms_release_wait_mask) {
                    provenance_out("[gsm-sms] idle-wait step=%llu serving=%02X "
                           "native=%u/%u assignment=%u/%u/%u sdcch=%u/%u mask=%d\n",
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch, sdcch.pending,
                           sdcch.air_pending, wait_mask);
                }
                run->gsm_mt_sms_release_wait_mask = wait_mask;
                if (wait_mask == 0) {
                    run->gsm_mt_sms_verdict_pass = 1;
                    provenance_out("[gsm-sms] serving-checkpoint step=%llu "
                           "serving=%02X native=%u/%u "
                           "assignment=%u/%u/%u sdcch=%u/%u\n",
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch, sdcch.pending,
                           sdcch.air_pending);
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MT_SMS_PASS,
                        .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                        .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                        .native = run->gsm_mt_sms.native_config_epoch,
                        .seq = run->gsm_mt_sms.last_tx_source_sequence, .prov = run->gsm_mt_sms.last_tx_provenance,
                        .done = &run->gsm_mt_sms_verdict_done });
                    if (run->gsm_sms_loopback_enabled && run->gsm_mt_sms_verdict_pass) {
                        const int source_newer =
                            run->gsm_mt_sms.last_tx_source_sequence >
                            run->gsm_sms_loopback_mo_source_sequence;
                        if (!source_newer ||
                            !gsm_sms_loopback_commit_mt_idle(
                                &run->gsm_sms_loopback,
                                run->gsm_mt_sms.assignment_generation,
                                run->gsm_mt_sms.config_epoch,
                                run->gsm_mt_sms.native_config_epoch)) {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_LOOPBACK_MT_IDLE_OR_SOURCE_MISMATCH,
                                .seq = run->gsm_mt_sms.last_tx_source_sequence,
                                .seq2 = run->gsm_sms_loopback_mo_source_sequence,
                                .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                                .failed = &run->gsm_sms_loopback_failed, .done = &run->gsm_sms_loopback_verdict_done });
                        } else {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_LOOPBACK_PASS,
                                .delay_frames = run->gsm_sms_loopback.delay_frames,
                                .mo_gen = run->gsm_sms_loopback.mo_assignment_generation,
                                .mo_epoch = run->gsm_sms_loopback.mo_config_epoch,
                                .mo_native = run->gsm_sms_loopback.mo_native_config_epoch,
                                .mt_gen = run->gsm_sms_loopback.mt_assignment_generation,
                                .mt_epoch = run->gsm_sms_loopback.mt_config_epoch,
                                .mt_native = run->gsm_sms_loopback.mt_native_config_epoch,
                                .seq = run->gsm_sms_loopback_mo_source_sequence,
                                .seq2 = run->gsm_mt_sms.last_tx_source_sequence,
                                .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                                .done = &run->gsm_sms_loopback_verdict_done });
                        }
                    }
                }
            }
        }
        /* Mobile-originated network peer.  Arming establishes only an
         * observer baseline; the handset must still generate its own keypad
         * UI, RACH, assignment and CM SERVICE transaction. */
        if (run->gsm_mo_enabled &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_call(gsm_mixed_active_leg)) &&
            (uint64_t)run->steps + 1u >= run->gsm_mo_after) {
            if (run->mixed_mo_domain_owned) {
                if (!run->mixed_mo_arm.pending)
                    run->mixed_mo_arm = (MixedMoArmRequest){
                        .cycle = run->h.mach.mad2.rtc_mono,
                        .step = (uint64_t)run->steps + 1u, .pending = 1u,
                    };
            } else {
                const MixedMoArmRequest request = {
                    .cycle = run->h.mach.mad2.rtc_mono,
                    .step = (uint64_t)run->steps + 1u, .pending = 1u,
                };
                boot_trace_mo_arm(run, &request);
            }
            if (!run->mixed_mo_domain_owned)
                boot_trace_mo_events(run);
            /* O2 multi-cycle handset teardown: the adapter is re-armed only
             * after its pure RELEASED state and every physical serving/RF
             * teardown gate are visible. */
            if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->gsm_mo_armed &&
                (run->gsm_mo_network_clear || run->gsm_mo_target > 1u || run->gsm_mo_auto) &&
                (!run->gsm_mo_network_clear || run->gsm_mo_network_clear_requested) &&
                !run->gsm_mo_release_seen &&
                run->gsm_mo.call.state == GSM_MO_CALL_RELEASED) {
                run->gsm_mo_release_seen = 1;
                gsm_mo_auto_arm_observe_complete(&run->gsm_mo_auto_policy);
                gui_pcm_activity(0);
                if (run->gsm_mo_network_clear)
                    provenance_out("[gsm-mo] network-clear result=RELEASED cycle=%u "
                           "step=%llu\n", run->gsm_mo_cycle,
                           (unsigned long long)(run->steps + 1));
                provenance_out("[gsm-mo] released cycle=%u step=%llu assignment=%u/%u/%u "
                       "native=%u source_seq=%llu provenance=%02X\n",
                       run->gsm_mo_cycle, (unsigned long long)(run->steps + 1),
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       run->gsm_mo.native_config_valid,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
            }
            if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->gsm_mo_armed &&
                (run->gsm_mo_network_clear || run->gsm_mo_target > 1u || run->gsm_mo_auto) &&
                (!run->gsm_mo_network_clear || run->gsm_mo_network_clear_requested) &&
                (!run->gsm_mo_auto ||
                 gsm_mo_auto_arm_should_rearm(&run->gsm_mo_auto_policy)) &&
                run->gsm_mo_release_seen && !run->gsm_mo_verdict_done) {
                CobbaRfNativeChannelState native;
                GsmBtsRxAssignment assignment;
                GsmBtsFacchDl facch;
                GsmBtsSdcchDl sdcch;
                GsmBtsSacchDl sacch;
                const uint8_t serving = gsm_p1_serving_state(run->c);
                int wait_mask;

                memset(&native, 0, sizeof native);
                memset(&assignment, 0, sizeof assignment);
                memset(&facch, 0, sizeof facch);
                memset(&sdcch, 0, sizeof sdcch);
                memset(&sacch, 0, sizeof sacch);
                cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
                CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                (void)cobba_rf_bts_rx_assignment_state(&cobba_owner20, &assignment);
                CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_facch_dl_ledger(&cobba_owner21, &facch);
                CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_sdcch_dl_ledger(&cobba_owner22, &sdcch);
                CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_sacch_dl_ledger(&cobba_owner23, &sacch);
                /* No native.generation-advancement bit: the native epoch
                 * advances only on the NEXT transaction's bridge reset, so
                 * demanding it pre-rearm deadlocks against bit 8 (a live
                 * next assignment) — and a camped-idle phone never retunes,
                 * on real hardware or here.  The strictly-newer-epochs
                 * proof lives in the cycle-advance monotonic check below,
                 * exactly like the MT rearm.  Bit 4 stays unassigned. */
                /* Bit 1 is BTS-visible registration; the MMI serving byte is
                 * provenance only. */
                const int mo_rearm_bts_registered =
                    gsm_bts_registration_known(&cobba_owner20);
                wait_mask = (!mo_rearm_bts_registered ? 1 : 0) |
                    (native.valid ? 2 : 0) |
                    (assignment.valid ? 8 : 0) |
                    (facch.pending || facch.air_pending ? 16 : 0) |
                    (sdcch.pending || sdcch.air_pending ? 32 : 0) |
                    (sacch.pending || sacch.air_pending ? 64 : 0) |
                    (!run->gsm_mo_cycle_pass ? 128 : 0);
                /* For a network-clear run, use the adapter's complete public
                 * physical re-arm predicate as an additional idle checkpoint
                 * (target=1 must not pass on ACTIVE evidence alone). */
                if (run->gsm_mo_network_clear &&
                    !gsm_mo_call_p1_can_rearm(&run->gsm_mo,
                                              mo_rearm_bts_registered))
                    wait_mask |= 256;
                if (wait_mask != 0 && wait_mask != run->gsm_mo_last_wait_mask) {
                    provenance_out("[gsm-mo] rearm-wait cycle=%u step=%llu serving=%02X "
                           "native=%u/%u assignment=%u/%u/%u ledgers=%u/%u/%u "
                           "cycle_pass=%u\n", run->gsm_mo_cycle,
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch,
                           facch.pending || facch.air_pending,
                           sdcch.pending || sdcch.air_pending,
                           sacch.pending || sacch.air_pending,
                           run->gsm_mo_cycle_pass);
                }
                run->gsm_mo_last_wait_mask = wait_mask;
                if (wait_mask == 0 && run->gsm_mo_rearm_idle_steps != 0u &&
                    run->gsm_mo_rearm_due_step == 0u) {
                    run->gsm_mo_rearm_due_step =
                        run->gsm_mo_rearm_idle_steps >
                            UINT64_MAX - ((uint64_t)run->steps + 1u)
                        ? UINT64_MAX
                        : (uint64_t)run->steps + 1u +
                              run->gsm_mo_rearm_idle_steps;
                    run->gsm_mo_rearm_dwell_pending = 1;
                    provenance_out("[gsm-mo] idle-dwell cycle=%u step=%llu due=%llu "
                           "required=%llu serving=%02X\n",
                           run->gsm_mo_cycle,
                           (unsigned long long)(run->steps + 1),
                           (unsigned long long)run->gsm_mo_rearm_due_step,
                           (unsigned long long)run->gsm_mo_rearm_idle_steps,
                           serving);
                }
                if (wait_mask == 0 &&
                    (run->gsm_mo_rearm_due_step == 0u ||
                     (uint64_t)run->steps + 1u >= run->gsm_mo_rearm_due_step)) {
                    const uint64_t source = run->gsm_mo.last_tx_source_sequence;
                    const uint32_t assignment_generation =
                        run->gsm_mo.assignment_generation;
                    const uint32_t native_config_epoch =
                        run->gsm_mo.native_config_epoch;
                    const uint8_t provenance = run->gsm_mo.last_tx_provenance;
                    const int monotonic = source != 0u &&
                        (run->gsm_mo_cycle == 1u ||
                         (source > run->gsm_mo_previous_source &&
                          assignment_generation >
                              run->gsm_mo_previous_assignment_generation &&
                          native_config_epoch >
                              run->gsm_mo_previous_native_config_epoch));
                    if (!monotonic) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_MO_NON_MONOTONIC,
                            .cycle = run->gsm_mo_cycle, .target = run->gsm_mo_target,
                            .done = &run->gsm_mo_verdict_done, .enabled = &run->gsm_mo_enabled });
                    } else if (!run->gsm_mo_auto && run->gsm_mo_cycle >= run->gsm_mo_target) {
                        provenance_out("[gsm-mo] serving-checkpoint cycle=%u step=%llu "
                               "serving=%02X native=%u/%u "
                               "assignment=%u/%u/%u source_seq=%llu provenance=%02X\n",
                               run->gsm_mo_cycle, (unsigned long long)(run->steps + 1),
                               serving, native.valid, native.generation,
                               assignment.valid, assignment.generation,
                               assignment.config_epoch,
                               (unsigned long long)source,
                               run->gsm_mo.last_tx_provenance);
                        if (run->gsm_mo_network_clear)
                            provenance_out("[gsm-mo] network-clear result=PASS "
                                   "released=1 serving_checkpoint=1 cycle=%u/%u\n",
                                   run->gsm_mo_cycle, run->gsm_mo_target);
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_MO_PASS,
                            .cycle = run->gsm_mo_cycle, .target = run->gsm_mo_target,
                            .idle_dwell = run->gsm_mo_rearm_idle_steps,
                            .done = &run->gsm_mo_verdict_done });
                        run->gsm_mo_previous_source = source;
                    } else if (run->gsm_mo_cycle_pass &&
                               gsm_mo_call_p1_rearm(&run->gsm_mo,
                                                    mo_rearm_bts_registered)) {
                        run->gsm_mo_previous_source = source;
                        run->gsm_mo_previous_assignment_generation =
                            assignment_generation;
                        run->gsm_mo_previous_native_config_epoch =
                            native_config_epoch;
                        ++run->gsm_mo_cycle;
                        run->gsm_mo_release_seen = 0;
                        run->gsm_mo_cycle_pass = 0;
                        run->gsm_mo_ring_started = 0;
                        run->gsm_mo_ring_stopped = 0;
                        if (run->gsm_mo_network_clear)
                            run->gsm_mo_network_clear_requested = 0;
                        run->gsm_mo_last_wait_mask = -1;
                        run->gsm_mo_last_state = GSM_MO_CALL_READY;
                        run->gsm_mo_rearm_due_step = 0u;
                        run->gsm_mo_rearm_dwell_pending = 0;
                        gsm_mo_auto_arm_rearmed(&run->gsm_mo_auto_policy);
                        if (g_pcmin_fixture.enabled) {
                            gsm_live_peer_pcm_sync_named(
                                &run->h.mach.mad2, 0, &g_pcmin_fixture.bound,
                                pcmin_fixture_init, pcmin_fixture_source,
                                "pcmin-fixture");
                            (void)pcmin_fixture_init();
                        }
                        provenance_out("[gsm-mo] serving-checkpoint cycle=%u step=%llu "
                               "serving=%02X native=%u/%u assignment=%u "
                               "source_seq=%llu provenance=%02X\n",
                               run->gsm_mo_cycle - 1u,
                               (unsigned long long)(run->steps + 1), serving,
                               native.valid, native.generation,
                               assignment.valid,
                               (unsigned long long)source,
                               provenance);
                    }
                }
            }
        }
        /* P1 host service is strictly post-slice: only a locked/frozen BTS
         * timeline may arm the page, and ledger evidence is consumed before
         * any harness post-step or IRQ polling. */
        if (run->gsm_p1_enabled &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_call(gsm_mixed_active_leg)) &&
            (uint64_t)run->steps + 1u >= run->gsm_p1_after) {
            if (run->mixed_p1_domain_owned) {
                if (!run->mixed_p1_arm.pending)
                    run->mixed_p1_arm = (MixedP1ProvisionRequest){
                        .cycle = run->h.mach.mad2.rtc_mono,
                        .step = (uint64_t)run->steps + 1u, .pending = 1u,
                    };
            } else {
                const MixedP1ProvisionRequest request = {
                    .cycle = run->h.mach.mad2.rtc_mono,
                    .step = (uint64_t)run->steps + 1u, .pending = 1u,
                };
                boot_trace_p1_provision(run, &request);
            }
            if (!run->mixed_p1_domain_owned)
                boot_trace_p1_events(run);
            /* A second physical call is admitted only after the first
             * protocol session has closed and the firmware itself has
             * returned to registered idle serving.  No host/RAM/UI state is
             * touched at this boundary; the adapter rearm validates the
             * remaining immutable transport ledgers before clearing its
             * protocol state. */
            if ((!run->mixed_p1_domain_owned || run->mixed_p1_complete) &&
                run->gsm_p1_provisioned && !run->gsm_p1_release_seen &&
                run->gsm_p1.call.stage == GSM_CALL_IDLE &&
                run->gsm_p1.mt_call.state == GSM_MT_CALL_RELEASED) {
                if (run->mixed_p1_domain_owned && run->mixed_p1_complete)
                    (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
                run->gsm_p1_release_seen = 1;
                gui_pcm_activity(0);
                provenance_out("[gsm-call] released cycle=%u step=%llu "
                       "assignment_generation=%u config_epoch=%u "
                       "native_config_epoch=%u source_seq=%llu provenance=%02X\n",
                       run->gsm_p1_cycle, (unsigned long long)(run->steps + 1),
                       run->gsm_p1.assignment_generation, run->gsm_p1.config_epoch,
                       run->gsm_p1.native_config_epoch,
                       (unsigned long long)run->gsm_p1.last_tx_source_sequence,
                       run->gsm_p1.last_tx_provenance);
            }
            if (!run->gsm_mixed_chain_enabled && run->gsm_p1_provisioned && run->gsm_p1_release_seen &&
                !run->gsm_p1_verdict_done) {
                CobbaRfContractState rs;
                GsmBtsFacchDl facch;
                GsmBtsSdcchDl sdcch;
                GsmBtsPage page;
                CobbaRfNativeChannelState native;
                const uint8_t serving = gsm_p1_serving_state(run->c);
                int wait_mask;

                memset(&facch, 0, sizeof facch);
                memset(&sdcch, 0, sizeof sdcch);
                memset(&page, 0, sizeof page);
                memset(&native, 0, sizeof native);
                CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
                cobba_rf_contract_state(&cobba_owner25, &rs);
                CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_facch_dl_ledger(&cobba_owner26, &facch);
                CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_sdcch_dl_ledger(&cobba_owner27, &sdcch);
                CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_page_ledger(&cobba_owner28, &page);
                cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
                /* Bit 8 is BTS-visible registration; the MMI serving byte is
                 * provenance only. */
                const int p1_rearm_bts_registered =
                    gsm_bts_registration_known(&cobba_owner25);
                wait_mask = (!rs.bts_timeline ? 1 : 0) |
                    /* BTS readiness (see mo-sms): registration, not SCH lock. */
                    (!(rs.bts_locked || p1_rearm_bts_registered) ? 2 : 0) |
                    (!rs.bts_cfg_frozen ? 4 : 0) |
                    (!p1_rearm_bts_registered ? 8 : 0) |
                    (rs.assignment_generation != 0u ? 16 : 0) |
                    (rs.assignment_config_epoch != 0u ? 32 : 0) |
                    (rs.assignment_native_config_epoch != 0u ? 64 : 0) |
                    (facch.pending || facch.air_pending ? 128 : 0) |
                    (sdcch.pending || sdcch.air_pending ? 256 : 0) |
                    (page.pending || page.air_pending ? 512 : 0) |
                    (native.valid ? 1024 : 0);
                if (wait_mask != 0 &&
                    (wait_mask != run->gsm_p1_last_wait_mask ||
                     serving != run->gsm_p1_last_serving)) {
                    provenance_out("[gsm-call] rearm-wait cycle=%u step=%llu "
                           "timeline=%u locked=%u frozen=%u serving=%02X "
                           "assignment=%u/%u/%u native=%u/%u ledger=%u/%u/%u\n",
                           run->gsm_p1_cycle, (unsigned long long)(run->steps + 1),
                           rs.bts_timeline, rs.bts_locked, rs.bts_cfg_frozen,
                           serving, rs.assignment_generation,
                           rs.assignment_config_epoch,
                           rs.assignment_native_config_epoch,
                           native.valid, native.generation,
                           facch.pending || facch.air_pending,
                           sdcch.pending || sdcch.air_pending,
                           page.pending || page.air_pending);
                }
                run->gsm_p1_last_wait_mask = wait_mask;
                run->gsm_p1_last_serving = serving;
                if (wait_mask == 0) {
                    const uint64_t source = run->gsm_p1.last_tx_source_sequence;
                    const uint32_t assignment_generation = run->gsm_p1.assignment_generation;
                    const uint32_t config_epoch = run->gsm_p1.config_epoch;
                    const uint32_t native_config_epoch = run->gsm_p1.native_config_epoch;
                    const uint8_t provenance = run->gsm_p1.last_tx_provenance;
                    const int provenance_ok = source != 0u &&
                        provenance != 0u &&
                        source > run->gsm_p1_previous_source;
                    const int tuple_ok = run->gsm_p1_cycle == 1u ||
                        (assignment_generation >
                         run->gsm_p1_previous_assignment_generation &&
                         native_config_epoch >
                         run->gsm_p1_previous_native_config_epoch);

                    if (!provenance_ok || !tuple_ok) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_P1_FAIL,
                            .cycle = run->gsm_p1_cycle, .target = run->gsm_p1_target,
                            .reason = !provenance_ok ? "non-monotonic-or-missing-provenance" :
                            "assignment-or-native-epoch-not-newer",
                            .prev_gen = run->gsm_p1_previous_assignment_generation,
                            .prev_native = run->gsm_p1_previous_native_config_epoch,
                            .gen = assignment_generation, .native = native_config_epoch,
                            .seq = source, .seq2 = run->gsm_p1_previous_source, .prov = provenance,
                            .done = &run->gsm_p1_verdict_done, .enabled = &run->gsm_p1_enabled });
                    } else if (run->gsm_p1_cycle >= run->gsm_p1_target) {
                        provenance_out("[gsm-call] serving-checkpoint cycle=%u step=%llu "
                               "serving=%02X assignment_generation=%u "
                               "config_epoch=%u native_config_epoch=%u "
                               "native_valid=%u native_generation=%u source_seq=%llu provenance=%02X\n",
                               run->gsm_p1_cycle, (unsigned long long)(run->steps + 1),
                               serving, run->gsm_p1.assignment_generation,
                               run->gsm_p1.config_epoch, run->gsm_p1.native_config_epoch,
                               native.valid, native.generation,
                               (unsigned long long)source,
                               run->gsm_p1.last_tx_provenance);
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_P1_PASS,
                            .cycle = run->gsm_p1_cycle, .target = run->gsm_p1_target,
                            .done = &run->gsm_p1_verdict_done, .enabled = &run->gsm_p1_enabled });
                        run->gsm_p1_previous_source = source;
                        run->gsm_p1_previous_assignment_generation =
                            run->gsm_p1.assignment_generation;
                        run->gsm_p1_previous_native_config_epoch =
                            run->gsm_p1.native_config_epoch;
                    } else if (gsm_call_p1_rearm(&run->gsm_p1)) {
                        provenance_out("[gsm-call] serving-checkpoint cycle=%u step=%llu "
                               "serving=%02X assignment_generation=%u "
                               "config_epoch=%u native_config_epoch=%u "
                               "native_valid=%u native_generation=%u source_seq=%llu provenance=%02X\n",
                               run->gsm_p1_cycle, (unsigned long long)(run->steps + 1),
                               serving, assignment_generation,
                               config_epoch, native_config_epoch,
                               native.valid, native.generation,
                               (unsigned long long)source,
                               provenance);
                        run->gsm_p1_previous_source = source;
                        run->gsm_p1_previous_assignment_generation = assignment_generation;
                        run->gsm_p1_previous_native_config_epoch = native_config_epoch;
                        ++run->gsm_p1_cycle;
                        run->gsm_p1_release_seen = 0;
                        run->gsm_p1_provisioned = 0;
                        const uint64_t checkpoint_step = (uint64_t)run->steps + 1u;
                        const uint64_t due_step = run->gsm_p1_rearm_idle_steps >
                            UINT64_MAX - checkpoint_step
                            ? UINT64_MAX
                            : checkpoint_step + run->gsm_p1_rearm_idle_steps;
                        run->gsm_p1_rearm_due_step = due_step;
                        run->gsm_p1_rearm_dwell_pending = run->gsm_p1_rearm_idle_steps != 0u;
                        if (run->gsm_p1_rearm_dwell_pending) {
                            provenance_out("[gsm-call] rearm-dwell cycle=%u due_step=%llu\n",
                                   run->gsm_p1_cycle,
                                   (unsigned long long)run->gsm_p1_rearm_due_step);
                        }
                        if (!run->gsm_p1_rearm_dwell_pending) {
                            if (gsm_call_p1_provision(&run->gsm_p1, run->gsm_p1_imsi)) {
                                run->gsm_p1_provisioned = 1;
                                provenance_out("[gsm-call] provisioned cycle=%u stage=%s step=%llu "
                                       "timeline=%u locked=%u frozen=%u "
                                       "serving=%02X seq=%llu\n",
                                       run->gsm_p1_cycle,
                                       gsm_call_stage_name(run->gsm_p1.call.stage),
                                       (unsigned long long)(run->steps + 1),
                                       rs.bts_timeline, rs.bts_locked,
                                       rs.bts_cfg_frozen, serving,
                                       (unsigned long long)rs.master_cycle);
                            } else {
                                provenance_verdict_report(&(ProvenanceVerdictEvent){
                                    .kind = PROVENANCE_VERDICT_P1_REARM_PROVISION_REJECTED,
                                    .cycle = run->gsm_p1_cycle - 1u, .target = run->gsm_p1_target,
                                    .done = &run->gsm_p1_verdict_done, .enabled = &run->gsm_p1_enabled });
                            }
                        }
                    }
                }
            }
        }
        /* Mixed-chain scenario runner
         * (src/harness/mixed_chain_runner.c): read-only SIM-persistence
         * evidence, LCD UI evidence, then the centralized ownership
         * handoff.  The context below is the runner's whole footprint.
         * Its context contains run-stable pointers; retain it and refresh
         * only live scalars. Ordinary GUI service does not run this harness. */
        if (run->gsm_mixed_chain_enabled) {
            static int mixed_ctx_tpl_init = 0;
            static GsmMixedRunnerCtx mixed_ctx_tpl;
            if (!mixed_ctx_tpl_init) {
                mixed_ctx_tpl_init = 1;
                mixed_ctx_tpl = (GsmMixedRunnerCtx){
                .chain_enabled = run->gsm_mixed_chain_enabled,
                .gsm_mixed_chain = &run->gsm_mixed_chain,
                .gsm_p1 = &run->gsm_p1,
                .gsm_mo = &run->gsm_mo,
                .gsm_mt_sms = &run->gsm_mt_sms,
                .gsm_mt_sms_cfg = &run->gsm_mt_sms_cfg,
                .gsm_mo_sms = &run->gsm_mo_sms,
                .gsm_mo_sms_cfg = &run->gsm_mo_sms_cfg,
                .mach = &run->h.mach,
                .core = run->c,
                .steps = run->steps,
                .serving_value = g_mmi_serving_value,
                .serving_read = gsm_p1_serving_state,
                .pcm_activity = gui_pcm_activity,
                .gsm_mixed_mo2_c_exit_count = &run->gsm_mixed_mo2_c_exit_count,
                .gsm_mixed_mo2_home_seen = &run->gsm_mixed_mo2_home_seen,
                .gsm_mixed_mo_editor_seen = &run->gsm_mixed_mo_editor_seen,
                .gsm_mixed_mo_ef_smss_seen = &run->gsm_mixed_mo_ef_smss_seen,
                .gsm_mixed_mo_sms_c_exit_count = &run->gsm_mixed_mo_sms_c_exit_count,
                .gsm_mixed_mo_sms_home_origin_seen = &run->gsm_mixed_mo_sms_home_origin_seen,
                .gsm_mixed_mo_sms_clean_start = &run->gsm_mixed_mo_sms_clean_start,
                .gsm_mixed_mo_ui_result_seen = &run->gsm_mixed_mo_ui_result_seen,
                .gsm_mixed_mt_ef_sms_payload = &run->gsm_mixed_mt_ef_sms_payload,
                .gsm_mixed_mt_ef_sms_seen = &run->gsm_mixed_mt_ef_sms_seen,
                .gsm_mixed_mt_ef_sms_unread = &run->gsm_mixed_mt_ef_sms_unread,
                .gsm_mixed_mt_ui_envelope_seen = &run->gsm_mixed_mt_ui_envelope_seen,
                .gsm_mixed_update_floor = &run->gsm_mixed_update_floor,
                .gsm_mo_armed = &run->gsm_mo_armed,
                .gsm_mo_cycle_pass = &run->gsm_mo_cycle_pass,
                .gsm_mo_enabled = &run->gsm_mo_enabled,
                .gsm_mo_last_state = &run->gsm_mo_last_state,
                .gsm_mo_last_wait_mask = &run->gsm_mo_last_wait_mask,
                .gsm_mo_network_clear_requested = &run->gsm_mo_network_clear_requested,
                .gsm_mo_rearm_due_step = &run->gsm_mo_rearm_due_step,
                .gsm_mo_rearm_dwell_pending = &run->gsm_mo_rearm_dwell_pending,
                .gsm_mo_release_seen = &run->gsm_mo_release_seen,
                .gsm_mo_ring_started = &run->gsm_mo_ring_started,
                .gsm_mo_ring_stopped = &run->gsm_mo_ring_stopped,
                .gsm_mo_sms_arm_failed = &run->gsm_mo_sms_arm_failed,
                .gsm_mo_sms_armed = &run->gsm_mo_sms_armed,
                .gsm_mo_sms_last_wait_mask = &run->gsm_mo_sms_last_wait_mask,
                .gsm_mo_sms_link_reported = &run->gsm_mo_sms_link_reported,
                .gsm_mo_sms_payload_checked = &run->gsm_mo_sms_payload_checked,
                .gsm_mo_sms_payload_ok = &run->gsm_mo_sms_payload_ok,
                .gsm_mo_sms_release_reported = &run->gsm_mo_sms_release_reported,
                .gsm_mo_sms_release_wait_mask = &run->gsm_mo_sms_release_wait_mask,
                .gsm_mo_sms_retired = &run->gsm_mo_sms_retired,
                .gsm_mo_sms_verdict_done = &run->gsm_mo_sms_verdict_done,
                .gsm_mo_sms_verdict_pass = &run->gsm_mo_sms_verdict_pass,
                .gsm_mo_verdict_done = &run->gsm_mo_verdict_done,
                .gsm_mt_sms_arm_failed = &run->gsm_mt_sms_arm_failed,
                .gsm_mt_sms_armed = &run->gsm_mt_sms_armed,
                .gsm_mt_sms_last_wait_mask = &run->gsm_mt_sms_last_wait_mask,
                .gsm_mt_sms_link_reported = &run->gsm_mt_sms_link_reported,
                .gsm_mt_sms_release_reported = &run->gsm_mt_sms_release_reported,
                .gsm_mt_sms_release_wait_mask = &run->gsm_mt_sms_release_wait_mask,
                .gsm_mt_sms_verdict_done = &run->gsm_mt_sms_verdict_done,
                .gsm_mt_sms_verdict_pass = &run->gsm_mt_sms_verdict_pass,
                .gsm_p1_audio_seen = &run->gsm_p1_audio_seen,
                .gsm_p1_enabled = &run->gsm_p1_enabled,
                .gsm_p1_last_reason = &run->gsm_p1_last_reason,
                .gsm_p1_last_serving = &run->gsm_p1_last_serving,
                .gsm_p1_last_stage = &run->gsm_p1_last_stage,
                .gsm_p1_last_wait_mask = &run->gsm_p1_last_wait_mask,
                .gsm_p1_provisioned = &run->gsm_p1_provisioned,
                .gsm_p1_rearm_due_step = &run->gsm_p1_rearm_due_step,
                .gsm_p1_rearm_dwell_pending = &run->gsm_p1_rearm_dwell_pending,
                .gsm_p1_release_seen = &run->gsm_p1_release_seen,
                .gsm_p1_service_unavailable = &run->gsm_p1_service_unavailable,
                .gsm_p1_verdict_done = &run->gsm_p1_verdict_done,
                };
            }
            GsmMixedRunnerCtx *mixed_ctx = &mixed_ctx_tpl;
            mixed_ctx->steps = run->steps;
            mixed_ctx->serving_value = g_mmi_serving_value;
            mixed_ctx->chain_enabled = run->gsm_mixed_chain_enabled;
            gsm_mixed_runner_sim_observe(mixed_ctx);
            gsm_mixed_runner_ui_observe(mixed_ctx);
            if (provenance_timeline_leg_drained(&run->replay_tl,
                    gsm_mixed_chain_leg(&run->gsm_mixed_chain)) &&
                (!run->mixed_mo_sms_domain_owned || !run->mixed_p1_domain_owned ||
                 !run->mixed_mo_domain_owned || !run->mixed_mt_sms_domain_owned ||
                 run->mixed_mo_sms_complete || run->mixed_p1_complete ||
                 run->mixed_mo_complete || run->mixed_mt_sms_complete ||
                 gsm_mixed_chain_failed(&run->gsm_mixed_chain) ||
                 gsm_mixed_chain_done(&run->gsm_mixed_chain))) {
                if (run->mixed_mo_sms_domain_owned && run->mixed_p1_domain_owned &&
                    run->mixed_mo_domain_owned && run->mixed_mt_sms_domain_owned &&
                    (run->mixed_mo_sms_complete || run->mixed_p1_complete ||
                     run->mixed_mo_complete || run->mixed_mt_sms_complete ||
                     gsm_mixed_chain_failed(&run->gsm_mixed_chain) ||
                     gsm_mixed_chain_done(&run->gsm_mixed_chain)))
                    (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
                gsm_mixed_runner_handoff(mixed_ctx);
            }
        }
        /* Early-verdict stop: once the chain is DONE and every replay key
         * is consumed, the verdict is final and the adapters are idle;
         * further steps only burn CPU. */
        if (run->gsm_mixed_chain_enabled &&
            gsm_mixed_chain_done(&run->gsm_mixed_chain) &&
            !run->replay_tl.invalid && run->replay_tl.n > 0 &&
            run->replay_tl.i == run->replay_tl.n) {
            run->reason = "mixed chain complete";
            break;
        }
        /* A failed chain is final too: the verdict is FAIL whatever the
         * remaining budget, so stop instead of grinding. */
        if (run->gsm_mixed_chain_enabled && gsm_mixed_chain_failed(&run->gsm_mixed_chain)) {
            run->reason = "mixed chain failed";
            break;
        }
    scenarios_heartbeat:
        /* TEMP-DIAG stress leg-10 hang heartbeat (stderr: unbuffered, so it
         * survives SIGTERM; stdout buffering otherwise loses the tail).
         * step=completed ARM steps wall_ms=monotonic ms leg=chain leg
         * stage=call FSM mt=L3 state (4=WAIT_ASSIGNMENT 5=WAIT_CONNECT
         * 8=WAIT_NETWORK_RELEASE) t301/repage=dwell counters
         * sacch=anchor block_fn/source_seq fn=RF frame qs=master_qs
         * facch/page=pending/air_pending p1/native/tx=cursors
         * ul=total/accepted tuple=asg/cfg/native. */
        if (gsm_heartbeat_every &&
            (uint64_t)run->steps + 1u >= gsm_heartbeat_every &&
            (((uint64_t)run->steps + 1u) % gsm_heartbeat_every) == 0u) {
            CobbaRfContractState hb_cs;
            GsmBtsFacchDl hb_facch;
            GsmBtsPage hb_page;
            struct timespec hb_now;
            uint64_t hb_ms;
            memset(&hb_cs, 0, sizeof hb_cs);
            memset(&hb_facch, 0, sizeof hb_facch);
            memset(&hb_page, 0, sizeof hb_page);
            CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_peek_state(&cobba_owner34, &hb_cs);
            CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            cobba_rf_facch_dl_ledger(&cobba_owner35, &hb_facch);
            CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            cobba_rf_page_ledger(&cobba_owner36, &hb_page);
            clock_gettime(CLOCK_MONOTONIC, &hb_now);
            hb_ms = (uint64_t)hb_now.tv_sec * 1000u +
                (uint64_t)(hb_now.tv_nsec / 1000000);
            provenance_err("[heartbeat] step=%llu wall_ms=%llu leg=%s cycle=%u prov=%d "
                    "stage=%s(%d) reason=%s mt=%d t301_deadline=%llu repage_deadline=%llu "
                    "sacch=%u/%llu asg=%u setup=%u ch=%u/%u fn=%u "
                    "qs=%llu facch=%u/%u page=%u/%u serving=%02X p1=%llu "
                    "native=%llu tx=%llu ul=%llu/%llu tuple=%u/%u/%u "
                    "pc=%06X\n",
                    (unsigned long long)(run->steps + 1),
                    (unsigned long long)hb_ms,
                    run->gsm_mixed_chain_enabled
                        ? gsm_mixed_chain_leg_name(gsm_mixed_active_leg)
                        : "-",
                    run->gsm_p1_cycle, run->gsm_p1_provisioned,
                    gsm_call_stage_name(run->gsm_p1.call.stage),
                    (int)run->gsm_p1.call.stage,
                    gsm_call_reason_name(run->gsm_p1.call.reason),
                    (int)run->gsm_p1.mt_call.state,
                    (unsigned long long)run->gsm_p1.t301_deadline_cycle,
                    (unsigned long long)run->gsm_p1.repage_deadline_cycle,
                    run->gsm_p1.sacch_anchor_block_fn,
                    (unsigned long long)run->gsm_p1.sacch_anchor_source_seq,
                    run->gsm_p1.assigned, run->gsm_p1.setup_queued,
                    run->gsm_p1.channel_type, run->gsm_p1.subslot,
                    hb_cs.frame, (unsigned long long)hb_cs.master_qs,
                    hb_facch.pending, hb_facch.air_pending,
                    hb_page.pending, hb_page.air_pending,
                    gsm_p1_serving_state(run->c),
                    (unsigned long long)run->gsm_p1.last_sequence,
                    (unsigned long long)run->gsm_p1.native_last_sequence,
                    (unsigned long long)run->gsm_p1.next_tx_source_sequence,
                    (unsigned long long)run->gsm_p1.ul_evidence_total,
                    (unsigned long long)run->gsm_p1.ul_evidence_accepted,
                    run->gsm_p1.assignment_generation, run->gsm_p1.config_epoch,
                    run->gsm_p1.native_config_epoch,
                    ((uint32_t)cpu->gprs[15] -
                     (cpu->cpsr.t ? 4u : 8u)) & 0xFFFFFFu);
        }
    scenarios_bypass_post:
        if (snaptrace_every && (uint64_t)run->steps >= snaptrace_next) {
            dsp_domain_materialize(&run->h.mach);
            uint64_t trace_completed = (uint64_t)run->steps + 1u;
            uint32_t post_pc = (uint32_t)cpu->gprs[15] -
                (cpu->cpsr.t ? 4u : 8u);
            uint64_t ram_fnv = mach_fnv1a(run->c->ram, DCT3_RAM_SIZE);
            provenance_out("[snaptrace] completed=%llu pc=%06X cpsr=%08X rtc=%llu dsp=%llu "
                   "lcd=%llu ram=%016llx\n",
                   (unsigned long long)trace_completed, post_pc & 0xFFFFFFu,
                   (unsigned)cpu->cpsr.packed,
                   (unsigned long long)run->h.mach.mad2.rtc_mono,
                   (unsigned long long)run->h.mach.mad2.dsp_steps,
                   (unsigned long long)run->h.mach.mad2.display.data_writes,
                   (unsigned long long)ram_fnv);
            if (UINT64_MAX - snaptrace_next < snaptrace_every)
                snaptrace_every = 0;
            else
                snaptrace_next += snaptrace_every;
        }
        // Unit 10: backend snapshot load-fidelity probe.
        //   DSP54_SNAPSHOT_FIDELITY=<dsp_step>:<file>
        // At the step: capture an envelope, load it back into the live
        // instance, then verify byte-fidelity -- context section must equal
        // the live context, core section must equal a fresh capture of the
        // restored core. Prints [snap] FIDELITY PASS/FAIL once.
        {
            static uint64_t fd_at = 0;
            static char fd_path[512];
            static int fd_armed = -1, fd_done = 0;
            if (fd_armed == -1) {
                fd_armed = 0;
                const char *e = cfg->dsp54_snapshot_fidelity;
                if (e && *e) { char *c2 = strchr(e, ':');
                    if (c2) { fd_at = strtoull(e, 0, 0);
                              snprintf(fd_path, sizeof fd_path, "%s", c2 + 1);
                              fd_armed = 1; } }
            }
            if (fd_armed && !fd_done)
                dsp_domain_materialize(&run->h.mach);
            const DspOps *sd = fd_armed && !fd_done && run->h.mach.mad2.dsp_steps >= fd_at
                ? machine_active_dsp(&run->h.mach) : NULL;
            if (sd && sd->snapshot_save) {
                if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0) {
                    *status = 2;
                    return BT_EXIT;
                }
                void *fctx = machine_dsp_ctx(&run->h.mach.mad2, sd);
                size_t n = sd->snapshot_size(fctx);
                void* b1 = n ? malloc(n) : 0;
                int rc_s = b1 ? sd->snapshot_save(fctx, b1, n) : -1;
                DspHostServices fsvc = machine_dsp_services(&run->h.mach);
                int rc_l = rc_s ? -1 : sd->snapshot_load(fctx, b1, n, &fsvc);
                int rc_f = (rc_s || rc_l) ? -1
                    : mad2_dsp_c54x_test_snapshot_fidelity(&run->h.mach.mad2, b1, n);
                provenance_out("[snap] FIDELITY %s (save=%d load=%d cmp=%d @%llu)\n",
                       rc_f == 0 ? "PASS" : "FAIL", rc_s, rc_l, rc_f,
                       (unsigned long long)run->h.mach.mad2.dsp_steps);
                free(b1); fd_done = 1;
            }
        }
        // Synchronize the snapshot boundary before deciding this step's IRQ/FIQ.
        snapshot_due = snap_out_path && !snap_out_done &&
                       (uint64_t)run->steps + 1u >= snap_out_at;
        if (snapshot_due) {
            if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0)
                { *status = (2); return BT_EXIT; }
            snapshot_local_peer = gsm_live_peer_snapshot_local(&run->gsm_live_peer);
            if (run->csd_generation) {
                provenance_err("[gsm-live-peer] SNAPSHOT OUT rejected: active CSD host session\n");
                { *status = (2); return BT_EXIT; }
            }
            if (!snapshot_local_peer &&
                gsm_live_peer_script_busy(&run->gsm_live_peer_script)) {
                provenance_err("[gsm-live-script] SNAPSHOT OUT rejected: pending "
                        "headless action schedule is host-owned\n");
                { *status = (2); return BT_EXIT; }
            }
            char snapshot_busy_reason[128];
            if (!snapshot_local_peer && cosim_console_snapshot_busy(&g_gui_cosim,
                                            &run->gsm_live_peer,
                                            snapshot_busy_reason,
                                            sizeof snapshot_busy_reason)) {
                provenance_err("[gsm-live-peer] SNAPSHOT OUT rejected: %s "
                        "(host peer state/actions are not in the machine snapshot)\n",
                        snapshot_busy_reason);
                { *status = (2); return BT_EXIT; }
            }
            if (run->gsm_p1_enabled && run->gsm_p1.call.stage != GSM_CALL_IDLE) {
                provenance_err("[gsm-call] SNAPSHOT OUT rejected: active stage=%s (P1 state is host-owned)\n",
                        gsm_call_stage_name(run->gsm_p1.call.stage));
                { *status = (2); return BT_EXIT; }
            }
            {
                CobbaRfOwner snap_owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
                const int snap_bts_registered = gsm_bts_registration_known(&snap_owner);
                if (run->gsm_mo_enabled && run->gsm_mo_armed &&
                    run->gsm_mo.call.state != GSM_MO_CALL_READY &&
                    !gsm_mo_call_p1_can_rearm(&run->gsm_mo,
                                              snap_bts_registered)) {
                    provenance_err("[gsm-mo] SNAPSHOT OUT rejected: non-quiescent state=%s "
                            "(MO state is host-owned)\n",
                            gsm_mo_call_p1_state_name(&run->gsm_mo));
                    { *status = (2); return BT_EXIT; }
                }
            }
        }
        // Post-step telemetry (shared): mad2_timers_tick already ran above; the harness
        // records observers BEFORE the FIQ/IRQ raise, converging on canonical web ordering.
        // Firmware reset requests are consumed at the lifecycle boundary above; no
        // PC/CPSR recovery continuation is applied here.
        harness_post_step(&run->hc, &run->h.mach, run->c);
        if (run->trace & 1u) {   // DSP handshake state transitions (sampled post-step/tick)
            uint8_t v = run->c->ram[run->h.mach.mad2.fw.verdict & DCT3_RAM_MASK];
            if (v != run->tr_verdict) { provenance_out("[T] DSP.VERDICT %02X->%02X @%ld\n", run->tr_verdict, v, run->steps); run->tr_verdict = v; }
            uint8_t u = run->c->ram[run->h.mach.mad2.fw.dsp_uploaded & DCT3_RAM_MASK];
            if (u != run->tr_uploaded) {     // upload complete: report the mailbox/code-block totals
                provenance_out("[T] DSP.UPLOADED %02X->%02X (mbox=%llu cblk=%llu) @%ld\n", run->tr_uploaded, u,
                       (unsigned long long)mach_dsp_acks(&run->h.mach), (unsigned long long)mach_dsp_cb_acks(&run->h.mach), run->steps);
                run->tr_uploaded = u;
            }
            // The mailbox/code-block handshakes ping hundreds of times during the upload;
            // emit only the first of each (structure, not flood) — totals land on UPLOADED.
            if (mach_dsp_acks(&run->h.mach)   != run->tr_acks)   { if (run->tr_acks   == 0) provenance_out("[T] DSP.MBOX_BEGIN @%ld\n", run->steps);   run->tr_acks   = mach_dsp_acks(&run->h.mach); }
            if (mach_dsp_cb_acks(&run->h.mach) != run->tr_cbacks) { if (run->tr_cbacks == 0) provenance_out("[T] DSP.CBLOCK_BEGIN @%ld\n", run->steps); run->tr_cbacks = mach_dsp_cb_acks(&run->h.mach); }
            if (mach_dsp_selftest_replied(&run->h.mach) && !run->tr_selftest) { provenance_out("[T] DSP.SELFTEST_REPLY @%ld\n", run->steps); run->tr_selftest = 1; }
            uint32_t tp = run->h.mach.mad2.fw.mdircv_tail & DCT3_RAM_MASK;          // MDIRCV (DSP->MCU) queue
            uint16_t mt = (uint16_t)((run->c->ram[tp] << 8) | run->c->ram[tp + 1]);
            if (mt != run->tr_mdtail && mt > 0x80) {                          // skip the empty-init (->0x80)
                uint32_t q = run->h.mach.mad2.fw.mdircv_q & DCT3_RAM_MASK;
                provenance_out("[T] DSP.MDIRCV tail=%04X w0=%02X%02X p0=%02X p1=%02X @%ld\n",
                       mt, run->c->ram[q], run->c->ram[q + 1], run->c->ram[q + 2], run->c->ram[q + 3], run->steps);
            }
            if (mt != run->tr_mdtail) run->tr_mdtail = mt;
            int i4 = (run->h.mach.mad2.irq_pending & 0x10) ? 1 : 0;                // DSP block-done IRQ4
            if (i4 && !run->tr_irq4) provenance_out("[T] DSP.IRQ4 @%ld\n", run->steps);
            run->tr_irq4 = i4;
        }
        if (run->trace & 2u) {   // SIM recognition gate-var transition
            uint8_t g = run->c->ram[run->TGATE];
            if (g != run->tr_gate) { provenance_out("[T] SIM.GATE %02X->%02X @%ld\n", run->tr_gate, g, run->steps); run->tr_gate = g; }
        }
        if (run->irqinj_mask && run->steps >= run->irqinj_after && (run->steps % run->irqinj_period) == 0)
            run->h.mach.mad2.irq_pending |= (uint8_t)run->irqinj_mask;
    step_interrupts:;
        int raised = 0;
        int step_fiq = -1, step_irq = -1;
        dsp_domain_preempt_poll(&run->h.mach, !cpu->cpsr.f, !cpu->cpsr.i,
                                &step_fiq, &step_irq);
        if (!cpu->cpsr.f && step_fiq >= 0) {                      // FIQs enabled? (higher priority)
            int fiq = step_fiq;
            if (fiq >= 0) {
                if (g_mbus_log_cap > 0) { provenance_out("[mbus] >>> deliver FIQ%d (pending=%02X mask=%02X)\n",
                                                 fiq, run->h.mach.mad2.fiq_pending, run->h.mach.mad2.fiq_mask); g_mbus_log_cap--; }
                if (cft_on && run->steps >= cft_after && cft_cap > 0) {
                    uint32_t ipc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
                    provenance_out("[cf] FIQ%d @%06X m=%s->fiq line=%02X @%ld\n", fiq, ipc & 0xFFFFFFu,
                           cf_mode_str(cpu->cpsr.priv), run->h.mach.mad2.fiq_pending, run->steps); cft_cap--;
                }
                if (intfire && run->steps >= intfire_after && intfire_cap > 0) {
                    uint32_t ipc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
                    provenance_out("[int] FIQ%d @%06X %s->fiq  fact=%02X fmsk=%02X  iact=%02X imsk=%02X  ictrl=%02X f8=%02X @%ld\n",
                           fiq, ipc & 0xFFFFFFu, cf_mode_str(cpu->cpsr.priv),
                           run->h.mach.mad2.fiq_pending, run->h.mach.mad2.fiq_mask, run->h.mach.mad2.irq_pending, run->h.mach.mad2.irq_mask,
                           run->h.mach.mad2.int_ctrl, run->h.mach.mad2.fiq8_ctrl, run->steps); intfire_cap--;
                }
                ARMRaiseFIQ(cpu); run->h.mach.mad2.fiqs_raised++; raised = 1;
                telemetry_event_irq(&run->h.mach.mad2, fiq, 1, run->steps);   // IRQ/CCONT event log (gated)
                run->hc.spin_count = 0; run->hc.spin_anchor = 0xFFFFFFFFu;   // interrupt = fresh block
            }
        }
        if (!raised && !cpu->cpsr.i && step_irq >= 0) {   // IRQs globally enabled?
            int irq = step_irq;
            if (irq >= 0) {
                if (run->irq2trace && irq == 2 && run->steps >= run->irq2trace_after && run->irq2_seen < 3) {
                    provenance_out("[irq2] >>> IRQ2 raised @step %ld lines=%02X mask=%02X (pc-before=%06X)\n",
                           run->steps, run->h.mach.mad2.ccont.int_lines, run->h.mach.mad2.ccont.int_mask, pc & 0xFFFFFFu);
                    run->irq2trace_left = run->irq2trace; run->irq2_seen++;
                }
                if (cft_on && run->steps >= cft_after && cft_cap > 0) {
                    uint32_t ipc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
                    provenance_out("[cf] IRQ%d @%06X m=%s->irq line=%02X @%ld\n", irq, ipc & 0xFFFFFFu,
                           cf_mode_str(cpu->cpsr.priv), run->h.mach.mad2.irq_pending, run->steps); cft_cap--;
                }
                if (intfire && run->steps >= intfire_after && intfire_cap > 0) {
                    uint32_t ipc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
                    provenance_out("[int] IRQ%d @%06X %s->irq  fact=%02X fmsk=%02X  iact=%02X imsk=%02X  ictrl=%02X f8=%02X @%ld\n",
                           irq, ipc & 0xFFFFFFu, cf_mode_str(cpu->cpsr.priv),
                           run->h.mach.mad2.fiq_pending, run->h.mach.mad2.fiq_mask, run->h.mach.mad2.irq_pending, run->h.mach.mad2.irq_mask,
                           run->h.mach.mad2.int_ctrl, run->h.mach.mad2.fiq8_ctrl, run->steps); intfire_cap--;
                }
                ARMRaiseIRQ(cpu); run->h.mach.mad2.irqs_raised++;
                telemetry_event_irq(&run->h.mach.mad2, irq, 0, run->steps);   // IRQ/CCONT event log (gated)
                run->hc.spin_count = 0; run->hc.spin_anchor = 0xFFFFFFFFu;   // interrupt = fresh block
            }
        }
        // A completed step includes its interrupt entry. Persist the
        // vector and prefetch so restore begins at the next instruction.
        if (snapshot_due) {
            const uint64_t completed_steps = (uint64_t)run->steps + 1u;
            if (run->reg_run.have_completion && !run->reg_run.reset_ledger.count)
                saved_registration = run->reg_run.completion;
            if (gsm_live_peer_snapshot_write(snap_out_path, run->c, &run->h.mach,
                    (long)completed_steps, &run->replay_tl,
                    snapshot_local_peer ? &peer_snapshot : NULL) != 0)
                { *status = (2); return BT_EXIT; }
            snap_out_done = 1;
            if (!snap_out_cont)
                provenance_out("[mach] SNAPSHOT OUT complete — exiting at step %ld "
                       "(budget was %ld; SNAPSHOT_CONT=1 to keep running)\n",
                       (long)completed_steps, run->budget);
            if (!snap_out_cont) { gui_shutdown(); { *status = (0); return BT_EXIT; } }
        }
        if (run->replay_ck.enabled && run->replay_ck.at && run->steps + 1 == run->replay_ck.at) {
            provenance_checkpoint_run(&run->replay_ck, run->c, &run->h.mach,
                                      boot_trace_checkpoint_child);
            run->replay_ck.done = 1;
            run->reason = "REPLAY complete";
            break;
        }
    }
    if (bench_limit && run->h.mach.mad2.rtc_mono >= bench_limit) {
        run->reason = "budget reached";
        run->gui_quit_requested = 1;
    }
    if (run->h.mach.dsp_event_halted)
        run->reason = "HLE v2 halted on an unmodeled DSP request";
    return BT_CONTINUE;
}

/* Phase verdict: exit tail, summaries, FINAL VERDICT, cleanup.
 * Was main() lines 6245-6565. Hoisted locals read run->...; the rest are
 * function-local. Returns BT_CONTINUE / BT_EXIT(*status) / BT_REBOOT. */
static int boot_trace_phase_verdict(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    if (run->replay_ck.done) {
        if (!sim_host_finish(&run->sim_host, &run->h.mach))
            { *status = (2); return BT_EXIT; }
        free(run->h.rd); free(run->h.wr); free(run->h.last);
        { *status = (0); return BT_EXIT; }
    }

    struct ARMCore* cpu = &run->c->cpu;
    int thumb = cpu->cpsr.t;
    uint32_t pc = (uint32_t)cpu->gprs[15] - (thumb ? 4u : 8u);

    // True total cycles live in mad2.rtc_mono (cpu->cycles is rebased down by
    // 0x20000000 to avoid 32-bit overflow, so it wraps — printing it gave a bogus
    // cyc/insn and emulated-time). Use rtc_mono for cycles/time/cpi, and humanize the
    // big counts so the line is readable.
    uint64_t tcyc = run->h.mach.mad2.rtc_mono;
    double   tsec = (double)tcyc / 13.0e6;
    char hb1[24], hb2[24];
    /* R0 exit gate: the joined census verdict for this capture. A reset,
     * halt, or non-budget stop keeps SEARCHING/UNKNOWN from finalizing as
     * a pass; only a clean budget end can report TIMED_OUT. */
    if (run->reg_run_bound) {
        int reg_halted = !run->reason || strcmp(run->reason, "budget reached") != 0;
        registration_run_finish(&run->reg_run, reg_halted, 0,
                                (uint64_t)run->steps);
    }
    if (cfg->dsp54_lu_timeout_dump) {
        /* LU-accept timeout dump: names the dropping guard to the
         * resolution of the outcome counters (lu_accept.h:28-32).
         * drop=NO-UL with all counters zero means no UL block ever
         * reached rf_lu_accept_enqueue (SDCCH UL decode never emitted
         * it); otherwise the dominant nonzero counter names the guard:
         * LATE=air-timing, PENDING=pending-dup, GUARD=NO-UA/ASSIGNMENT/
         * REQUEST/FN, QUEUED=admitted. */
        GsmBtsLuAccept lu_dump;
        GsmBtsUa ua_dump;
        CobbaRfOwner lu_dump_owner =
            cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
        const char *lu_drop;
        memset(&lu_dump, 0, sizeof lu_dump);
        memset(&ua_dump, 0, sizeof ua_dump);
        cobba_rf_lu_accept_ledger(&lu_dump_owner, &lu_dump);
        cobba_rf_ua_ledger(&lu_dump_owner, &ua_dump);
        if (lu_dump.request_count)
            lu_drop = "QUEUED";
        else if (lu_dump.missed_count)
            lu_drop = "LATE";
        else if (lu_dump.duplicate_count)
            lu_drop = "PENDING";
        else if (lu_dump.rejected_count)
            lu_drop = "GUARD";
        else
            lu_drop = "NO-UL";
        provenance_out("[lu-dump] drop=%s request=%u rejected=%u missed=%u "
               "duplicate=%u pending=%u seq=%llu ua_pending=%u "
               "ua_air=%u ua_history=%u\n",
               lu_drop, lu_dump.request_count, lu_dump.rejected_count,
               lu_dump.missed_count, lu_dump.duplicate_count,
               lu_dump.pending, (unsigned long long)lu_dump.seq,
               ua_dump.pending, ua_dump.air_pending,
               ua_dump.history_valid);
    }
    provenance_out("\n=== stopped: %s ===\n  steps=%ld (%s)  PC=0x%08X (%s)  mode=0x%02X  stub/ill=%d/%d\n",
           run->reason, run->steps, hnum((double)run->steps, hb1, sizeof hb1),
           pc, thumb ? "Thumb" : "ARM", cpu->privilegeMode, run->c->stub_count, run->c->illegal_count);
    provenance_out("  cycles=%llu (%s)  ~%.1f s (%.2f min) emulated @ 13 MHz  (%.2f cyc/insn)\n",
           (unsigned long long)tcyc, hnum((double)tcyc, hb2, sizeof hb2),
           tsec, tsec / 60.0, run->steps ? (double)tcyc / (double)run->steps : 0.0);
    provenance_out("  CCONT: %llu rd / %llu wr   LCD: %llu data / %llu cmd\n",
           (unsigned long long)run->h.mach.mad2.ccont.reads, (unsigned long long)run->h.mach.mad2.ccont.writes,
           (unsigned long long)run->h.mach.mad2.display.data_writes, (unsigned long long)run->h.mach.mad2.display.cmd_writes);
    provenance_out("  IRQs raised: %llu  FIQs raised: %llu   irq_pending=%02X irq_mask=%02X fiq_mask=%02X  t0_dest=%04X t0_cnt=%04X  DSP acks=%llu\n",
           (unsigned long long)run->h.mach.mad2.irqs_raised, (unsigned long long)run->h.mach.mad2.fiqs_raised,
           run->h.mach.mad2.irq_pending, run->h.mach.mad2.irq_mask, run->h.mach.mad2.fiq_mask,
           run->h.mach.mad2.t0.dest, ctsi_t0_value(&run->h.mach.mad2.t0, run->h.mach.mad2.rtc_mono), (unsigned long long)mach_dsp_acks(&run->h.mach));
    provenance_out("  FIQ5 sleep events: %llu   activity ticks (100 Hz): %llu\n",
           (unsigned long long)mad2_sleep_events(run->h.mach.mad2.rtc_mono),
           (unsigned long long)run->h.mach.mad2.fiq8_ticks);
    provenance_out("  FLASH: %llu programs (%llu in EEPROM partition) / %llu erases   last=%06X sub-EEPROM write=%08X %s\n",
           (unsigned long long)run->h.mach.mad2.flash.programs, (unsigned long long)run->h.mach.mad2.flash.eeprom_programs,
           (unsigned long long)run->h.mach.mad2.flash.erases, run->h.mach.mad2.flash.last_cmd_addr,
           run->h.mach.mad2.flash.codewrite, run->h.mach.mad2.flash.codewrite ? "(non-EEPROM region — legit for a custom FFS)" : "(none)");

    if (run->h.iohist_on) {   // ~2k lines: every I/O address touched — opt-in via OBS_FEATURE_IOHIST
        provenance_out("\n=== peripheral histogram ===\n");
        long distinct = 0;
        for (uint32_t a = IO_LO; a < IO_HI; ++a)
            if (run->h.rd[a] || run->h.wr[a]) { provenance_out("  %08X : r=%-7u w=%-7u last=%08X\n", a, run->h.rd[a], run->h.wr[a], run->h.last[a]); distinct++; }
        provenance_out("  (%ld distinct)\n", distinct);
    }

    provenance_out("\n=== exception vectors / IRQ state ===\n");
    provenance_out("  cpsr I(rq-masked)=%d F=%d  mode=0x%02X\n",
           (int)((cpu->cpsr.packed >> 7) & 1), (int)((cpu->cpsr.packed >> 6) & 1), cpu->privilegeMode);
    provenance_out("  @0x000000:"); for (int i = 0; i < 8; ++i) provenance_out(" %08X", rd32(run->c, (uint32_t)i * 4)); provenance_out("\n");
    provenance_out("  @0x100000:"); for (int i = 0; i < 8; ++i) provenance_out(" %08X", rd32(run->c, 0x100000u + (uint32_t)i * 4)); provenance_out("\n");

    if (run->edges) {
        long total = run->edge_w < run->edge_n ? run->edge_w : run->edge_n;
        long start = run->edge_w < run->edge_n ? 0 : run->edge_w;
        provenance_out("\n=== control-flow edges (last %ld) ===\n", total);
        for (long i = 0; i < total; ++i) {
            long idx = (start + i) % run->edge_n;
            provenance_out("  %08X -> %08X   (lr=%08X)\n", run->edges[idx].from, run->edges[idx].to, run->edges[idx].lr);
        }
    }

    if (run->wt_ring) {
        long total = run->wt_w < run->wt_n ? run->wt_w : run->wt_n;
        long start = run->wt_w < run->wt_n ? 0 : run->wt_w;
        provenance_out("\n=== WATCHTAIL %08X (last %ld of %ld hits) ===\n", run->watch, total, run->wt_w);
        for (long i = 0; i < total; ++i) {
            long idx = (start + i) % run->wt_n;
            provenance_out("  step %-10ld LR=%08X r0=%08X r1=%08X r2=%08X r5=%08X r6=%08X\n",
                   run->wt_ring[idx].step, run->wt_ring[idx].lr, run->wt_ring[idx].r0, run->wt_ring[idx].r1,
                   run->wt_ring[idx].r2, run->wt_ring[idx].r5, run->wt_ring[idx].r6);
        }
    }

    if (cfg->dump) {
        uint32_t da = (uint32_t)strtoul(cfg->dump, NULL, 0);
        provenance_out("\n=== RAM dump @%08X ===\n", da);
        for (int r = 0; r < 8; ++r) {
            provenance_out("  %08X:", da + (uint32_t)r*16);
            for (int b = 0; b < 16; ++b) provenance_out(" %02X", run->c->ram[(da + (uint32_t)r*16 + (uint32_t)b) & DCT3_RAM_MASK]);
            provenance_out("\n");
        }
    }

    provenance_out("\n=== disasm around stop PC ===\n");
    disasm(run->c, (pc & ~1u) - 48u, 44, thumb);

    if (run->h.mach.mad2.display.data_writes) {
        provenance_out("\n=== LCD framebuffer (%llu data bytes) ===\n",
               (unsigned long long)run->h.mach.mad2.display.data_writes);
        mad2_render_ascii(&run->h.mach.mad2.display);
        // LCDOUT=<path> redirects the screen dump. The default build/lcd.pgm is a SHARED
        // path: two runs in the same working tree (e.g. a GUI session in one terminal and a
        // headless boot in another) silently overwrite each other's screen, and whoever
        // reads the file afterwards attributes the wrong screen to their own run. Cost us a
        // bogus "the 5110 registers" reading on 2026-07-26. Set LCDOUT per run when boots
        // may overlap; tools/eeprom/secsweep.sh sidesteps it with a per-boot cwd instead.
        const char* lcd_out = cfg->lcdout;
        if (!lcd_out || !*lcd_out) lcd_out = "build/lcd.pgm";
        if (mad2_save_pgm(&run->h.mach.mad2.display, lcd_out) == 0) provenance_out("(saved %s)\n", lcd_out);
    } else {
        provenance_out("\n(no LCD data written yet)\n");
    }

    if (run->audio_sink == pcmsink_count)
        provenance_out("\n[pcmsink] ch1=%ld samples nonzero=%llu peak=%d hash=%08X "
               "ch0=%ld nonzero=%llu hash=%08X (rate %.0f Hz)\n",
               g_pcmsink_n[1],
               (unsigned long long)g_pcmsink_nonzero[1],
               g_pcmsink_pk, g_pcmsink_hash[1], g_pcmsink_n[0],
               (unsigned long long)g_pcmsink_nonzero[0],
               g_pcmsink_hash[0],
               run->h.mach.mad2.pcm_rate ? run->h.mach.mad2.pcm_rate : 0.0);

    if (run->gsm_mo_enabled)
        provenance_out("\n[gsm-mo] summary armed=%d cycle=%u/%u state=%s released=%u called=%s "
               "alert=%u/%u dwell_target=%u assignment=%u/%u "
               "traffic=%u active=%u codec=%u verdict=%s\n",
               run->gsm_mo_armed, run->gsm_mo_cycle, run->gsm_mo_target,
               gsm_mo_call_p1_state_name(&run->gsm_mo), run->gsm_mo_release_seen,
               run->gsm_mo.call.called_number,
               run->gsm_mo.alerting_block_fn, run->gsm_mo.alerting_delivery_fn,
               run->gsm_mo.dwell_target_fn, run->gsm_mo.assignment_block_fn,
               run->gsm_mo.assignment_delivery_fn,
               run->gsm_mo.traffic_assigned,
               (run->gsm_mo.call.state == GSM_MO_CALL_RELEASED ? 0u : run->gsm_mo.active),
               run->gsm_mo.codec_valid,
               run->gsm_mo_verdict_done ? "emitted" : "pending");

    if (g_pcmin_fixture.enabled)
        provenance_out("\n[pcmin-fixture] version=%u rate=%u prefix=%u tone_prbs=%u "
               "suffix=%u tone_hz=440 tone_amplitude=12000 prbs_amplitude=%u "
               "bound=%d supplied=%llu "
               "nonzero=%llu first_cycle=%llu last_cycle=%llu "
               "gate_denials=%llu underflows=%llu hash=%08X\n",
               PCMIN_FIXTURE_VERSION, DCT3_CODEC_HZ,
               PCMIN_FIXTURE_PREFIX, PCMIN_FIXTURE_TONE,
               PCMIN_FIXTURE_SUFFIX, PCMIN_FIXTURE_PRBS_AMPLITUDE,
               g_pcmin_fixture.bound,
               (unsigned long long)g_pcmin_fixture.sample_index,
               (unsigned long long)g_pcmin_fixture.nonzero,
               (unsigned long long)g_pcmin_fixture.first_cycle,
               (unsigned long long)g_pcmin_fixture.last_cycle,
               (unsigned long long)g_pcmin_fixture.gate_denials,
               (unsigned long long)g_pcmin_fixture.underflows,
               g_pcmin_fixture.hash);

    /* F4b: A1 facts are worker-produced when the domain owns the
     * peer; park the worker for a consistent end-of-run read. */
    if (run->gsm_live_peer_domain_owned)
        (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SHUTDOWN);
    if (g_a1_tch.decoded)
        provenance_out("\n[a1-tch] decoded=%llu return_enabled=%d returned=%llu "
               "return_failed=%llu "
               "non_silence=%llu codec_hash=%08X source_gen=%llu..%llu "
               "burst_fn=%u..%u first_return_seq=%llu "
               "first_return_cycle=%llu first_return_output_sample=%llu "
               "errors=%llu/%llu/%llu\n",
               (unsigned long long)g_a1_tch.decoded,
               g_a1_return_enabled,
               (unsigned long long)g_a1_tch.returned,
               (unsigned long long)g_a1_tch.return_failed,
               (unsigned long long)g_a1_tch.non_silence,
               g_a1_tch.codec_hash,
               (unsigned long long)g_a1_tch.first_source_generation,
               (unsigned long long)g_a1_tch.last_source_generation,
               g_a1_tch.first_burst_fn, g_a1_tch.last_burst_fn,
               (unsigned long long)g_a1_tch.first_return_sequence,
               (unsigned long long)g_a1_tch.first_return_cycle,
               (unsigned long long)g_a1_tch.first_return_output_sample,
               (unsigned long long)g_a1_tch.bit_errors,
               (unsigned long long)g_a1_tch.tail_errors,
               (unsigned long long)g_a1_tch.crc_errors);

    if (g_pcmin_file.enabled) {
        PcmInputMetrics metrics;
        pcm_input_metrics(&g_pcmin_file.adapter, &metrics);
        provenance_out("\n[pcmin-file] input=%zu source_rate=%u target_rate=%u "
               "output=%llu nonzero=%llu peak=%u hash=%08X "
               "underflow=%llu overflow_drop=%llu latency_drop=%llu "
               "gate_denials=%llu first_rtc=%llu last_rtc=%llu\n",
               g_pcmin_file.input_samples, g_pcmin_file.source_rate_hz,
               DCT3_CODEC_HZ,
               (unsigned long long)metrics.output_samples,
               (unsigned long long)metrics.nonzero_samples,
               metrics.peak, metrics.hash,
               (unsigned long long)metrics.underflows,
               (unsigned long long)metrics.overflow_drops,
               (unsigned long long)metrics.latency_drops,
               (unsigned long long)g_pcmin_file.gate_denials,
               (unsigned long long)g_pcmin_file.first_rtc,
               (unsigned long long)g_pcmin_file.last_rtc);
    }

    // hexdump a RAM region at exit (16 bytes/line). For task
    // census (TCB table 0x106130, pending counts 0x104884).
    // NOTE: RAMDUMP is ALSO the snapshot-path knob (line ~887). Only treat it as an
    // addr-hexdump when it parses as a number — a path like "/tmp/w" parses nothing
    // (endptr unmoved) and must NOT trigger this (else it spams "0x000000..0x000040").
    if (cfg->ramdump) {
        const char* p = cfg->ramdump;
        const char* start = p;
        uint32_t da = (uint32_t)strtoul(p, (char**)&p, 0);
        uint32_t dl = (*p == ',') ? (uint32_t)strtoul(p + 1, NULL, 0) : 64;
        if (p == start) goto skip_ramdump_hexdump;  // RAMDUMP=<path>, not an address
        provenance_out("\n=== RAMDUMP 0x%06X..0x%06X ===\n", da, da + dl);
        for (uint32_t i = 0; i < dl; i += 16) {
            provenance_out("  %06X:", da + i);
            for (uint32_t j = 0; j < 16 && i + j < dl; ++j)
                provenance_out(" %02X", run->c->ram[(da + i + j) & DCT3_RAM_MASK]);
            provenance_out("\n");
        }
        skip_ramdump_hexdump: ;
    }

    // dump fall-through MMIO access table.
    mad2_mmio_audit_dump(&run->h.mach);

#ifdef DCT3_SDL
    // Keep the window alive after the run ends so the crash/halt LCD + reason stay
    // visible. Pass the halt `reason` boot_trace already computed; close to exit. A
    // 30s PWR hold here (gi.reboot) hard-resets a powered-off / wild-PC'd phone.
    if (run->gui_on) {
        if (!run->gui_quit_requested && !(run->ramdump_done && run->ramdump_stop)) {
            if (boot_power_wait(&run->power_events, &run->h.mach, &run->c->cpu,
                                &run->roller_phase, run->steps, run->reason))
                return BT_REBOOT;
        }
        gui_shutdown();
    }
#endif

    // EE5110SAVE=<file>: persist the serial-bus external 24C16 EEPROM (5110/6110/3210 have no in-flash
    // EEPROM partition) — captures any runtime write (e.g. a SETFAID bake) for re-load via EE5110=.
    if (cfg->ee5110save) ext_eeprom_save(&run->h.mach.mad2, cfg->ee5110save);
    if (!sim_host_finish(&run->sim_host, &run->h.mach)) {
        if (run->mbus_fd >= 0) mbus_bridge_close(run->mbus_fd);
        free(run->h.rd); free(run->h.wr); free(run->h.last);
        free(run->replay_tl.evts);
        free(g_pcmin_file.storage);
        { *status = (2); return BT_EXIT; }
    }
    /* End-of-run FINAL VERDICT emission lives in the provenance engine;
     * this frontend only gathers the read-only verdict inputs. */
    int gsm_mixed_exit_status = 0;
    {
        ProvenanceVerdictArgs vargs = {
            .chain_enabled = run->gsm_mixed_chain_enabled,
            .chain = &run->gsm_mixed_chain,
            .tl = &run->replay_tl,
            .runtime_fault = run->gsm_mixed_runtime_fault,
            .cur_leg = gsm_mixed_chain_leg(&run->gsm_mixed_chain),
            .cur_leg_is_mo_sms = gsm_mixed_leg_is_mo_sms(gsm_mixed_chain_leg(&run->gsm_mixed_chain)),
            .mo_sms = &run->gsm_mo_sms,
            .mo_sms_enabled = run->gsm_mo_sms_enabled,
            /* In auto mode the per-cycle markers own the verdict: a passed
             * cycle (or a never-engaged adapter, e.g. call-only runs)
             * must not print the knob-mode budget FAIL at exit.  Only an
             * engaged-but-incomplete transaction (RACH seen, no
             * completion) still reports. */
            .mo_sms_done = run->gsm_mo_sms_verdict_done ||
                (run->gsm_mo_sms_auto &&
                 (run->gsm_mo_sms_auto_policy.completions > 0u ||
                  !run->gsm_mo_sms.rach_seen)),
            .mo_sms_pass = run->gsm_mo_sms_verdict_pass,
            .mo_sms_armed = run->gsm_mo_sms_armed,
            .mo_sms_payload_checked = run->gsm_mo_sms_payload_checked,
            .mo_sms_payload_ok = run->gsm_mo_sms_payload_ok,
            .mo_ef_smss_seen = run->gsm_mixed_mo_ef_smss_seen,
            .mo_ui_result_seen = run->gsm_mixed_mo_ui_result_seen,
            .mo_sms_diag = gsm_mo_sms_diag,
            .mt_sms = &run->gsm_mt_sms,
            .mt_sms_enabled = run->gsm_mt_sms_enabled,
            .mt_sms_done = run->gsm_mt_sms_verdict_done,
            .mt_sms_pass = run->gsm_mt_sms_verdict_pass,
            .mt_sms_armed = run->gsm_mt_sms_armed,
            .mt_sms_diag = gsm_mt_sms_diag,
            .loopback = &run->gsm_sms_loopback,
            .loopback_enabled = run->gsm_sms_loopback_enabled,
            .loopback_done = run->gsm_sms_loopback_verdict_done,
            .loopback_failed = run->gsm_sms_loopback_failed,
            .p1_enabled = run->gsm_p1_enabled,
            .p1_done = run->gsm_p1_verdict_done,
            .p1_cycle = run->gsm_p1_cycle,
            .p1_target = run->gsm_p1_target,
            .mach = &run->h.mach,
            .core = run->c,
            .serving_read = gsm_p1_serving_state,
        };
        gsm_mixed_exit_status = provenance_emit_final_verdicts(&vargs);
    }
    if (run->h.mach.dsp_event_halted)
        gsm_mixed_exit_status = 2;
    gui_pcm_activity(0);
    cosim_console_report(&g_gui_cosim);
    if (run->mbus_fd >= 0) mbus_bridge_close(run->mbus_fd);
    free(run->h.rd); free(run->h.wr); free(run->h.last);
    free(run->replay_tl.evts);
    free(g_pcmin_file.storage);
    { *status = (gsm_mixed_exit_status); return BT_EXIT; }
}

/* Phase warm_reboot: GUI warm-reboot reset (re-invoked setup).
 * Was main() lines 6569-6766. The SDL gate is original: headless builds
 * never produce BT_REBOOT, so the phase is empty there. */
static int boot_trace_phase_warm_reboot(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
#ifdef DCT3_SDL
    /* Join before any RAM/frontend/backend teardown, then stop callbacks
     * before freeing their context. The rebuilt machine binds a new domain. */
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_WARM_RESET) != 0) { *status = 2; return BT_EXIT; }
    dsp_domain_detach(&run->h.mach);
#ifndef DCT3_RELEASE
    boot_trace_link_suspend(run);
#endif
    /* GUI restart rebuilds MAD2/DSP, asserts flash RP#, then boots directly
     * from the preserved array. Interrupted flash work has invalid contents. */
    FlashState flash;
    if (flash_set_reset(&run->h.mach.mad2.flash, run->c->ram, DCT3_RAM_MASK,
                         run->h.mach.mad2.rtc_mono, 1) != 0) { *status = 2; return BT_EXIT; }
    flash = run->h.mach.mad2.flash;
    if (flash_rebase_time(&flash, 0) != 0) { *status = 2; return BT_EXIT; }
    MachineExternalEepromState eeprom;
    machine_save_external_eeprom(&run->h.mach, &eeprom);
    SimState tray;
    machine_save_sim_tray(&run->h.mach, &tray);
    const MachinePowerInputs power_inputs = machine_save_power_inputs(&run->h.mach);
    provenance_out("\n=== GUI: warm reboot (PWR / R) — core+mad2 reset, flash persists ===\n");
    fflush(stdout);
    /* Frontend restart policy clears SRAM and the mailbox for a fresh DSP
     * download. This is preparation, not a claim that reset clears real SRAM. */
    memset(run->c->ram, 0, run->prof->mem.flash_base);
    /* Release GUI/audio host state and destroy the owned DSP backend before
     * mad2_init() clears its context pointer.  This keeps callbacks from
     * observing a backend during teardown on a warm reboot. */
    gui_reset();
    cosim_console_detach(&g_gui_cosim);
    cosim_console_clear_protocol_actions(&g_gui_cosim);
    gui_pcm_activity(0);
    mad2_dsp_backend_destroy(&run->h.mach.mad2, machine_active_dsp(&run->h.mach));
    if (!mu4_native_reset(run->mu4)) {
        provenance_err("[mu4] music board reset failed\n");
        *status = 2;
        return BT_EXIT;
    }
    {
        int modeled;
        const Dsp54ImageResolveError image_error = boot_trace_init_machine(run, &modeled);
        if (image_error != DSP54_IMAGE_RESOLVE_OK) {
            provenance_err("[dspb] DSP54_IMAGE rejected during warm reboot: %s\n",
                    dsp54_image_resolve_error_name(image_error));
            *status = 2;
            return BT_EXIT;
        }
        if (boot_trace_configure_native_dsp(cfg, run, modeled) != 0) {
            *status = 2;
            return BT_EXIT;
        }
        machine_restore_flash_after_reset(&run->h.mach, &flash);
        machine_restore_external_eeprom(&run->h.mach, &eeprom);
        machine_restore_sim_tray(&run->h.mach, &tray);
        boot_trace_bind_runtime_identity(run);
        /* W3: same run, same subscription — re-assert after the rebuild. */
        run->h.mach.native_d2m.poll_enabled =
            observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
        dsp_domain_set_codec_pcm_consumer(&run->h.mach,
                                          boot_trace_codec_pcm_consume,
                                          run);
        if (run->h.mach.dsp_image.has_override ||
            run->h.mach.dsp_image.has_protocol_override)
            provenance_out("[dsp-image] path=%s sha1=%s protocol=%u override=%u\n",
                    run->h.mach.dsp_image.program_path,
                    run->h.mach.dsp_image.program_sha1,
                    (unsigned)run->h.mach.dsp_image.protocol,
                    (unsigned)run->h.mach.dsp_image.has_protocol_override);
    }
    g_pcmin_file.bound = 0;
    g_pcmin_fixture.bound = 0;
    (void)cosim_console_bind_machine(&g_gui_cosim, &run->h.mach);
    emu_audio_set_rf_interference(
        &run->h.mach.mad2, gui_speaker_interference_strength());
    // mad2_init memset the whole struct, so REBIND everything the initial boot set up
    // after it (lines ~498-517) — most critically m->mem (the core RAM pointer): without
    // it the next guest access NULL-derefs. Mirror the original env overrides + resolve.
    run->h.mach.mad2.verbose  = run->ccverbose_env ? (int)atol(run->ccverbose_env) : (run->verbose_env ? 60 : 0);
    run->h.mach.mad2.mem      = run->c->ram;                  // <- the fix: rebind core RAM (memset nulled it)
    run->h.mach.mad2.mem_mask = DCT3_RAM_MASK;
    machine_restore_power_inputs(&run->h.mach, power_inputs);
    boot_power_resume(&run->power_events, &run->h.mach);
    machine_roller_reset(&run->h.mach, &run->roller_phase);
    boot_trace_resolve_firmware(run);
    /* Fresh capture on the GUI reboot path: drop the previous verdict/ledger. */
    run->reg_run_bound = 0;
    run->reg_last_reset_total = 0;
    boot_trace_reg_bind_source(run);
    if (run->gsm_live_peer_enabled) {
        if (!gsm_live_peer_configure_machine(
                &run->gsm_live_peer_cfg, &run->gsm_live_peer_ports, &run->h.mach,
                run->gsm_live_peer_imsi, sizeof run->gsm_live_peer_imsi,
                run->gsm_live_peer_smsc, sizeof run->gsm_live_peer_smsc)) {
            provenance_err("[gsm-live-peer] host fixture/port setup failed\n");
            { *status = (2); return BT_EXIT; }
        }
        run->gsm_live_peer_initialized = gsm_live_peer_init(&run->gsm_live_peer,
                                                       &run->gsm_live_peer_cfg);
        if (!run->gsm_live_peer_initialized) {
            provenance_err("[gsm-live-peer] GUI warm reboot rejected: %s\n",
                    gsm_live_peer_reason_name(run->gsm_live_peer.reason));
            { *status = (2); return BT_EXIT; }
        }
#ifndef DCT3_RELEASE
        boot_trace_link_init(run);
#endif
        cosim_console_bind_live_peer(&g_gui_cosim, &run->gsm_live_peer);
        boot_trace_live_peer_bind_owner(run, false);
    }
    gsm_live_peer_script_reset(&run->gsm_live_peer_script);
    /* A GUI warm reboot starts a new host harness over the retained flash.
     * Recreate every coordinator/adapter observer here, rather than carrying
     * ownership, provenance floors, verdicts, or replay cursors across the
     * reset.  The firmware remains the source of truth; this only clears
     * volatile host bookkeeping so the next run is equivalent to a fresh
     * process (with the same persistent flash/SIM state). */
    gsm_mixed_chain_init(&run->gsm_mixed_chain);
    if (run->gsm_mixed_chain_enabled && !gsm_mixed_chain_start(&run->gsm_mixed_chain)) {
        provenance_err("[gsm-mixed] GUI warm reboot coordinator start rejected\n");
        { *status = (2); return BT_EXIT; }
    }
    gsm_call_p1_init(&run->gsm_p1, NULL, NULL);
    run->gsm_p1_provisioned = 0;
    run->gsm_p1_audio_seen = 0;
    run->gsm_p1_cycle = 0;
    run->gsm_p1_release_seen = 0;
    run->gsm_p1_verdict_done = 0;
    run->gsm_p1_rearm_dwell_pending = 0;
    run->gsm_p1_rearm_due_step = 0;
    run->gsm_p1_previous_source = 0;
    run->gsm_p1_previous_assignment_generation = 0;
    run->gsm_p1_previous_native_config_epoch = 0;
    run->gsm_p1_last_stage = GSM_CALL_IDLE;
    run->gsm_p1_last_reason = GSM_CALL_REASON_NONE;
    run->gsm_p1_service_unavailable = 0;
    run->gsm_p1_last_serving = 0xFFu;
    run->gsm_p1_last_wait_mask = -1;
    mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_p1_imsi);
    gsm_mo_call_p1_init(&run->gsm_mo, run->gsm_mo_alert_frames);
    gsm_mo_call_p1_configure_called_number(&run->gsm_mo, run->gsm_mo_called_expected);
    run->gsm_mo_armed = 0;
    run->gsm_mo_verdict_done = 0;
    run->gsm_mo_cycle_pass = 0;
    run->gsm_mo_release_seen = 0;
    run->gsm_mo_rearm_dwell_pending = 0;
    run->gsm_mo_rearm_due_step = 0;
    run->gsm_mo_cycle = 0;
    run->gsm_mo_previous_source = 0;
    run->gsm_mo_previous_assignment_generation = 0;
    run->gsm_mo_previous_native_config_epoch = 0;
    run->gsm_mo_last_wait_mask = -1;
    run->gsm_mo_ring_started = 0;
    run->gsm_mo_ring_stopped = 0;
    run->gsm_mo_network_clear_requested = 0;
    run->gsm_mo_last_state = GSM_MO_CALL_READY;
    gsm_mo_auto_arm_init(&run->gsm_mo_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    run->gsm_mixed_update_floor = run->h.mach.mad2.sim.card.update.serial;
    run->gsm_mixed_mt_ef_sms_seen = 0;
    run->gsm_mixed_mt_ef_sms_unread = 0;
    run->gsm_mixed_mt_ef_sms_payload = 0;
    run->gsm_mixed_mt_ui_envelope_seen = 0;
    run->gsm_mixed_mo_ef_smss_seen = 0;
    run->gsm_mixed_mo_ui_result_seen = 0;
    run->gsm_mixed_mo2_c_exit_count = 0;
    run->gsm_mixed_mo2_home_seen = 0;
    run->gsm_mixed_mo_editor_seen = 0;
    run->gsm_mixed_update_seen = run->h.mach.mad2.sim.card.update.serial;
    run->gsm_mixed_runtime_fault = 0;
    provenance_timeline_warm_reset(&run->replay_tl);
    run->key_down = 0;
    run->key_up = 0;
    run->key_released = 0;
    run->slide_opened = 0;
    run->slide_closed = 0;
    memset(&g_pcmsink_window, 0, sizeof g_pcmsink_window);
    /* P1/observer state is volatile hardware state and mad2_init() reset it
     * above.  Keep the opt-in SMS host peer on the same reset boundary: a
     * retained armed adapter would otherwise compare fresh stream epochs
     * against stale assignment/delivery tokens after a GUI warm reboot. */
    if (run->gsm_mt_sms_enabled) {
        if (!gsm_mt_sms_adapter_init(&run->gsm_mt_sms, &run->gsm_mt_sms_cfg)) {
            provenance_err("[gsm-sms] GUI warm reboot rejected SMS configuration\n");
            { *status = (2); return BT_EXIT; }
        }
        run->gsm_mt_sms_armed = 0;
        run->mt_sms_arm_requested = 0;
        run->mt_sms_arm_req.pending = 0;
        run->mt_sms_native_head = run->mt_sms_native_tail = 0;
        run->mt_sms_mirror_complete = 0;
        run->gsm_mt_sms_arm_failed = 0;
        run->gsm_mt_sms_verdict_done = 0;
        run->gsm_mt_sms_verdict_pass = 0;
        run->gsm_mt_sms_link_reported = 0;
        run->gsm_mt_sms_release_reported = 0;
        run->gsm_mt_sms_last_wait_mask = -1;
        run->gsm_mt_sms_release_wait_mask = -1;
        if (!run->gsm_mt_sms_imsi_overridden)
            mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_mt_sms_imsi);
        if (!gsm_mt_sms_imsi_valid(run->gsm_mt_sms_imsi)) {
            provenance_err("[gsm-sms] GUI warm reboot has invalid IMSI '%s'\n",
                    run->gsm_mt_sms_imsi);
            { *status = (2); return BT_EXIT; }
        }
        provenance_out("[gsm-sms] GUI warm reboot: fresh SMS host state\n");
    }
    if (run->gsm_mo_sms_enabled) {
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] GUI warm reboot rejected network outcome\n");
            { *status = (2); return BT_EXIT; }
        }
        run->gsm_mo_sms_armed = 0;
        run->gsm_mo_sms_arm_failed = 0;
        run->gsm_mo_sms_verdict_done = 0;
        run->gsm_mo_sms_verdict_pass = 0;
        run->gsm_mo_sms_retired = 0;
        run->gsm_mo_sms_link_reported = 0;
        run->gsm_mo_sms_release_reported = 0;
        run->gsm_mo_sms_payload_checked = 0;
        run->gsm_mo_sms_payload_ok = 0;
        run->gsm_mo_sms_last_wait_mask = -1;
        run->gsm_mo_sms_release_wait_mask = -1;
        run->gsm_mo_sms_editor_last = -1;
        gsm_mo_auto_arm_init(&run->gsm_mo_sms_auto_policy,
                             run->gsm_mo_knobs_present,
                             run->gsm_mo_other_harness,
                             run->gsm_mo_auto_disabled);
        provenance_out("[gsm-mo-sms] GUI warm reboot: fresh MO-SMS host state\n");
    }
    if (run->gsm_sms_loopback_enabled) {
        if (!gsm_sms_loopback_init(&run->gsm_sms_loopback,
                                    run->gsm_sms_loopback_delay_frames)) {
            provenance_err("[gsm-loopback] GUI warm reboot rejected coordinator configuration\n");
            { *status = (2); return BT_EXIT; }
        }
        run->gsm_sms_loopback_failed = 0;
        run->gsm_sms_loopback_verdict_done = 0;
        run->gsm_sms_loopback_mo_p1_sequence = 0u;
        run->gsm_sms_loopback_mo_native_sequence = 0u;
        run->gsm_sms_loopback_mo_source_sequence = 0u;
        provenance_out("[gsm-loopback] GUI warm reboot: fresh coordinator state\n");
    }
    dct3_refresh_io2_fetch(run->c);
    dct3_boot_at(run->c, BOOT_ENTRY);
    harness_init(&run->hc, &run->h.mach, 0, run->SPIN_LIMIT, WILD_PC_BOOT_GRACE_STEPS);
    gui_reset();
    run->audio_sink = gui_pcm_sink;
    emu_set_audio_sink(&run->h.mach.mad2, run->audio_sink);
    gui_buzzer_playback_attach(&run->h.mach.mad2);
    run->steps  = 0;
    run->reason = "budget reached";
    run->gui_next_frame_cyc = 216667u;
    return BT_CONTINUE;
#else
    (void)cfg;
    (void)run;
    (void)status;
    return BT_CONTINUE;
#endif
}

static int boot_trace_main(int argc, char **argv)
{
    const BootTraceConfig *cfg = &g_boot_trace_config;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    mad2_dsp_c54x_collect_grant_stats(cfg->dsp54_bench_mcu_cycles != NULL);
#endif

    /* The event DSP always acquires the cell from the native RF backend.
     * Configure it before constructing any COBBA state. */
    if (cfg->hle_cold_boot && strcmp(cfg->hle_cold_boot, "1") == 0 &&
        (setenv("DSP54_RFMODEL", "1", 1) || setenv("DSP54_RF_BTS", "1", 1))) {
        provenance_err("[dspb] could not configure native RF for HLE v2\n");
        return 2;
    }
    BootTraceRun run;
    boot_trace_run_init(&run);
    int status = 0;
    int rc;
    rc = boot_trace_phase_args(argc, argv, cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    rc = boot_trace_phase_config(cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    rc = boot_trace_phase_setup(cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    if (cfg->audio_accessory && !boot_trace_attach_audio(&run, cfg->audio_accessory)) {
        provenance_err("[accessory] unsupported AUDIO_ACCESSORY for this phone. Use none, "
                       "headset or handsfree. The 5510 with MU4 also accepts stereo and "
                       "line-in, alone or comma-separated with headset.\n");
        status = 2;
        goto done;
    }
    if (run.ramdump_path && atexit(ramdump_on_process_exit) != 0) {
        provenance_err("[ramdump] warning: could not register fault-exit fallback\n");
    }
    // Warm-reboot loop (was: the in-function jump flow). Setup runs once;
    // each reboot re-invokes the reset phase, then re-runs run + verdict
    // with fresh locals - the same order and re-init as the jump-back.
    for (;;) {
        dsp54_a5_p0f_contract_capture_begin();
        g_active_run_for_fault_dump = &run;
        rc = boot_trace_phase_run(cfg, &run, &status);
        /* Complete the final DSP grant before inspecting or resetting the machine. */
        if (dsp_domain_sync_reason(&run.h.mach, DSP_SYNC_SHUTDOWN) != 0) { status = 2; rc = BT_EXIT; }
        g_active_run_for_fault_dump = NULL;
        if (rc == BT_EXIT) {
            /* Includes SNAPSHOT_OUT: it exits from inside the loop before the
             * configured run budget is exhausted. */
            dsp54_a5_p0f_contract_capture_summary(0);
            goto done;
        }
        if (rc == BT_REBOOT) {
            dsp54_a5_p0f_contract_capture_summary(0);
            rc = boot_trace_phase_warm_reboot(cfg, &run, &status);
            if (rc != BT_CONTINUE) goto done;
            continue;
        }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        if (cfg->dsp54_bench_mcu_cycles) {
            Dsp54GrantStats stats = mad2_dsp_c54x_grant_stats();
            provenance_out("[dsp-grants] mcu_cycles=%llu grants=%llu clocks_granted=%llu "
                           "clocks_elapsed=%llu retired=%llu hpi_stall_clocks=%llu\n",
                           (unsigned long long)run.h.mach.mad2.rtc_mono,
                           (unsigned long long)stats.grants,
                           (unsigned long long)stats.clocks_granted,
                           (unsigned long long)stats.clocks_elapsed,
                           (unsigned long long)stats.instructions_retired,
                           (unsigned long long)stats.hpi_stall_clocks);
        }
#endif

        rc = boot_trace_phase_verdict(cfg, &run, &status);
        {
            const int capture_complete =
                run.steps == run.budget &&
                !run.replay_ck.done;
            dsp54_a5_p0f_contract_capture_summary(capture_complete);
            if (rc != BT_REBOOT) goto done;
        }
        rc = boot_trace_phase_warm_reboot(cfg, &run, &status);
        if (rc != BT_CONTINUE) goto done;
    }
done:
#ifndef DCT3_RELEASE
    flasher_port_close(run.flasher);
#endif
    if (dsp_domain_sync_reason(&run.h.mach, DSP_SYNC_SHUTDOWN) != 0) status = 2;
    cosim_console_detach(&g_gui_cosim);
    dsp_domain_detach(&run.h.mach);
    /* Event HLE owns a separate worker that can still reference the MU4 board.
     * Join it while both the board and the handset's RAM are live. */
    const DspOps *dsp = machine_active_dsp(&run.h.mach);
    if (dsp && dsp->inspect_event && run.h.mach.mad2.dsp_backend)
        mad2_dsp_backend_destroy(&run.h.mach.mad2, dsp);
    fbus_bridge_close(run.fbus);
    if (!mu4_native_close(run.mu4)) {
        provenance_err("[mu4] could not save NAND state\n");
        status = 2;
    }
#ifndef DCT3_RELEASE
    if (run.gsm_live_peer_initialized) boot_link_sms_report(&run.gsm_live_peer);
#endif
    boot_trace_sync_stats_finish(&run.sync_stats, run.h.mach.mad2.rtc_mono);
    simi_close(&run.h.mach.mad2.sim);
    dct3_core_destroy(run.c);
    return status;
}

int main(int argc, char **argv)
{
    boot_trace_config_populate();  // one lookup per knob; use sites read cfg
    /* Service and reset events share the capture with serial chip
     * diagnostics. Emit complete lines before either worker starts. */
    if (g_boot_trace_config.i2clog && setvbuf(stdout, NULL, _IOLBF, BUFSIZ)) {
        provenance_err("[i2c] could not enable line buffering for the trace\n");
        return 2;
    }
#ifdef DCT3_SDL
    const char *worker = g_boot_trace_config.gui_mcu_worker;
    if (worker && !strcmp(worker, "1")) {
        bool gui = g_boot_trace_config.gui && atoi(g_boot_trace_config.gui);
        for (int i = 1; !gui && i < argc; ++i)
            gui = !strcmp(argv[i], "--gui");
        if (gui)
            return gui_run_on_worker(boot_trace_main, argc, argv);
    }
#endif
    return boot_trace_main(argc, argv);
}
