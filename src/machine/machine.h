/* Dct3Machine composition root (refactor Phase 10.5a): the whole emulated
 * handset as one ownable value. Today the root owns exactly the MAD2 device
 * model; later slices rehome the scheduler/runloop holder, the DSP bridge
 * handle, and the shell-owned env/bridge pointers here, so every shell
 * (boot_trace, web, gui, dbgcon) constructs the machine the same way.
 *
 * Compatibility wrapper: for valid no-override paths machine_init() delegates
 * to the same device-construction body as mad2_init() with zero behavioural
 * change — same call order, same defaults, same event order.
 * Since 10.10 mad2_init's body lives here (device construction is the
 * composition root's job); mad2.h keeps the declaration for existing callers. */
#ifndef MACHINE_MACHINE_H
#define MACHINE_MACHINE_H

#include "hw/mad2/mad2.h"
#include "harness/d2m_observe.h"
#include "dsp/mdi/mdi_gsm.h"
#include "dsp/host/dsp_services.h"
#include "models/dsp_image_catalog.h"
#include "models/model.h"
#include "core/dct3_core.h"

#include <stddef.h>
#include <stdint.h>

/* Reset recovery + diagnostic narrative, owned by the machine (10A-1).
 * Moved out of Mad2 so no application/diagnostic policy is reachable through
 * hardware structures. Plain data; travels in the snapshot MCORE image.
 * (reset_ctrl/reset_request stay in Mad2: they are 0x20001 MMIO registers.) */
#define MAD2_ASSERT_RING_N 16
#define MAD2_STAGE_RING_N 4
typedef struct {
    uint8_t  reset_last_reason;
    uint64_t reset_total;
    uint64_t reset_counts[16];
    uint32_t reset_last_pc;
    uint32_t reset_last_cpsr;
    uint32_t reset_last_lr;
    uint64_t reset_recovered;
    uint8_t  recover_enabled;
    uint8_t  recover_pending;
    uint32_t recover_pc;
    uint32_t recover_cpsr;
    uint32_t recover_sp;
    uint8_t  recover_pop[256];
    uint8_t  recover_reasons[256];
    uint32_t reboot_entry_lr;
    uint32_t reboot_entry_reason;
    uint32_t reboot_entry_cpsr;
    uint32_t reboot_entry_sp;
    uint8_t  reboot_entry_seen;
    uint8_t  reboot_early;
    struct { uint64_t cyc; uint32_t lr; uint16_t code; uint16_t data; } assert_ring[MAD2_ASSERT_RING_N];
    uint32_t assert_w;
    struct { uint64_t cyc; uint32_t lr; uint8_t reason; } stage_ring[MAD2_STAGE_RING_N];
    uint32_t stage_w;
    uint64_t heap_fail_count;
    uint32_t heap_fail_lr;
    uint64_t heap_fail_cyc;
    uint64_t heap_fail_first_cyc;
    uint8_t  fatal_mode;
    uint32_t fatal_lr;
    uint32_t fatal_spsr;
    char     postmortem[1024];
    uint16_t postmortem_len;
    uint64_t postmortem_at_cyc;
} MachineDiag;

/* The composition edge resolves image identity exactly once. Fixed-size path
 * and digest values are immutable host evidence, safe in the machine snapshot
 * and passed to lazy C54x image installation without environment rereads. */
#define DSP54_IMAGE_PATH_MAX 1024u
#define DSP54_IMAGE_SHA1_HEX_LEN 41u
typedef struct Dsp54ImageSelection {
    Dsp54ImageId id;
    Dsp54ImageResolveError error;
    Dsp54ImageResolveError load_error;
    Dsp54RfProtocol protocol;
    uint8_t has_override;
    uint8_t has_protocol_override;
    uint8_t load_drom;
    uint8_t has_program_identity;
    uint8_t has_drom_identity;
    uint32_t drom_address_base;
    uint32_t drom_address_words;
    char program_path[DSP54_IMAGE_PATH_MAX];
    char program_sha1[DSP54_IMAGE_SHA1_HEX_LEN];
    char drom_path[DSP54_IMAGE_PATH_MAX];
    char drom_sha1[DSP54_IMAGE_SHA1_HEX_LEN];
} Dsp54ImageSelection;

/* Frontends resolve environment/filesystem policy before machine composition.
 * This value carries only copied paths, SHA-1 evidence and typed choices. */
typedef struct Dsp54ImageRequest {
    char program_path[DSP54_IMAGE_PATH_MAX];
    char program_sha1[DSP54_IMAGE_SHA1_HEX_LEN];
    char drom_path[DSP54_IMAGE_PATH_MAX];
    char drom_sha1[DSP54_IMAGE_SHA1_HEX_LEN];
    Dsp54RfProtocol protocol_override;
    uint32_t drom_address_base;
    uint32_t drom_address_words;
    uint8_t has_program_override;
    uint8_t program_available;
    uint8_t has_program_identity;
    uint8_t has_protocol_override;
    uint8_t protocol_override_valid;
    uint8_t has_drom_override;
    uint8_t drom_available;
    uint8_t has_drom_identity;
    uint8_t disable_drom;
    uint8_t has_drom_geometry;
    uint8_t drom_geometry_valid;
    uint8_t program_path_too_long;
    uint8_t drom_path_too_long;
} Dsp54ImageRequest;

/* Machine composition capability, kept separate from DSP image protocol and
 * board topology. It selects which scheduler services the machine owns and
 * is set at the composition edge. */
typedef enum DspCompositionKind {
    DSP_COMPOSITION_UNKNOWN = 0,
    DSP_COMPOSITION_HLE = 1,
    DSP_COMPOSITION_C54X = 2,
    DSP_COMPOSITION_EVENT = 3
} DspCompositionKind;

typedef struct MachineRuntimeIdentity {
    uint8_t msid[13];
    uint8_t cobba_serial[4];
    uint8_t has_msid;
    uint8_t has_cobba_serial;
} MachineRuntimeIdentity;

typedef struct RegisterAudit {
    uint32_t r[0x100];
    uint32_t w[0x100];
    uint32_t first_pc[0x100];
    uint32_t first_pc_w[0x100];
    uint8_t  first_val_w[0x100];
} RegisterAudit;

/* Host subscriptions are outside the saved device state. A runner with
 * no active probes installs the MAD2 callbacks themselves. */
typedef struct {
    dct3_io_read_fn read;
    dct3_io_write_fn write;
    dct3_io_write_fn before_write[3];
    unsigned write_count;
    uint64_t strobes, interrupts;
    uint32_t ccont_writes[16];  // Clock sampler, packed as count << 8 | last byte
    RegisterAudit audit;
} MachineBus;

struct Dct3Machine {
    /* Mad2 MUST stay the first member: machine_from_mad2() recovers the
     * owning machine from a bare Mad2* by container cast (offset zero). */
    Mad2 mad2;
    /* Owned DSP backend SELECTION (slice 3.2): the machine resolves the
     * COSIM/fallback precedence once at init via machine_select_dsp()
     * and owns the result here. The same pointer is mirrored into
     * mad2.dsp_override TRANSITIONALLY — Mad2-field readers in scheduler/bus/
     * snapshot/mdi still read the mirror and migrate in later slices; the
     * mirror write in machine_init() is the only writer. */
    const DspOps *dsp_selected;
    /* Typed backend capability from the composition edge.  Snapshot pods
     * clear this live capability; rebind restores it from the live machine. */
    DspCompositionKind dsp_composition;
    /* Resolved persistent identity is installed once by the host edge after
     * machine construction and before the first DSP step. Profile identity
     * remains the fallback/provisioning template. */
    MachineRuntimeIdentity runtime_identity;
    /* Cached from the joined event backend and restored with its snapshot.
     * Keep the persisted runtime identity at its established offset. */
    bool dsp_event_halted;
    /* Owned MDI observation + GSM-bridge cell state (slice 3.3, by value;
     * constructed/reset by machine_init). Both are plain data and travel in
     * the snapshot image as D2MOBS/MDIGSM components. */
    NativeD2mObserver native_d2m;
    MdiGsmState mdi_gsm;
    /* Owned COBBA RF/BTS runtime (slice 3.4, by value; was the Mad2 member
     * that replaced process-global g_rf). Constructed by cobba_rf_state_init
     * + BTS cell install from machine_init; travels in the snapshot image
     * as the COBBA component. */
    CobbaRfState cobba_rf;
    /* Reset recovery + diagnostic narrative (10A-1, by value). Constructed
     * by machine_init; travels in MCORE. */
    MachineDiag diag;
    /* Cached DSP host-services snapshot (perf: ~24% of HLE runtime was
     * rebuilding this per ARM step — memsets + MSID/IMSI string work for
     * inputs that change maybe once per boot). Owned here at the composition
     * edge; travels in MCORE (consistent by construction: saves happen
     * between steps when cache==live, loads restore both together).
     * Hit rule (all value-checked, no explicit invalidation needed):
     * magic (set only by machine_init — legacy bare-mad2 fixtures keep
     * today's rebuild-every-call behaviour and are never written to) +
     * valid + mem/mask (rebind detector: snapshot roundtrips rebind m->mem)
     * + sim.imsi/mnc_digits (only runtime-mutated inputs). Everything else
     * (model/msid source, fw facts, cfg knobs, ports) is set at init/reboot
     * boundaries that memset this struct first. Hits refresh the clock and
     * the current immutable observer sample. */
#define DCT3_DSP_SVC_MAGIC 0x44535643u  /* "DSVC" */
    uint32_t dsp_svc_magic;
    DspHostServices dsp_svc_cache;
    uint8_t *dsp_svc_mem;
    uint32_t dsp_svc_mem_mask;
    char dsp_svc_imsi[16];
    uint8_t dsp_svc_mnc;
    uint8_t dsp_svc_valid;
    /* Composition result, plain value state.  It is set once by machine_init
     * before a lazy C54x backend can observe the machine. */
    Dsp54ImageSelection dsp_image;
    /* T3 threaded-adapter runtime (heap-owned, opaque here). Never
     * snapshotted: pod/rebind do not copy it (see snapshot.c), and the
     * worker is parked between grants whenever state can be captured.
     * Detached explicitly on warm reboot and teardown. */
    void *domain_rt;
    /* Frontend presentation binding for MCU-owned PWM register writes.
     * Lifecycle-only, outside every snapshot component. */
    void (*buzzer_control_sink)(uint64_t cycle, uint16_t divider,
                                uint8_t enabled);
    /* Optional pre-mix monitor of the physical mono outputs. */
    void (*codec_output_sink)(int16_t earpiece, int16_t external);

    /* MCORE ends here. The host log observes a running machine and
     * starts fresh on restore, independently of the native D2M queue. */
    _Alignas(uint64_t) MdiTrace mcu_mdi_trace;
    MachineBus bus;
};

/* DSP backend selection policy (slice 3.2, remote bridge deleted in 9C):
 * COSIM/fallback precedence. Lives at the composition edge, so the DSP54_COSIM
 * env read happens here. Returns the override backend, or NULL for the
 * profile's own .dsp. */
const DspOps *machine_select_dsp(const ModelProfile *prof);

/* Resolve the catalog/profile contract at the host composition edge. The
 * handles, callbacks, or process-local pointers. */
Dsp54ImageSelection machine_select_dsp_image(
    const ModelProfile *prof, const Dsp54ImageRequest *request);
/* Validate a pinned selection before exposing a programming cable. */
Dsp54ImageResolveError machine_check_dsp_image(const ModelProfile *prof,
                                               Dsp54ImageSelection *image, int cosim);
FlashGeometry machine_flash_geometry(const ModelProfile *board);
/* Read immutable image selection from the projected machine object. */
Dsp54ImageSelection machine_dsp_image_selection(const void *machine);

/* The active SIM's write observer follows subscriber changes. The
 * physical trays are addressed separately for card insertion and export. */
static inline const SimUpdate *machine_sim_update(const Dct3Machine *m)
{
    return &sim_subscription(&m->mad2.sim, &m->mad2.mbus).card->update;
}

/* Install a validated card. Use live=0 only before executing guest code. */
int machine_mount_sim(Dct3Machine *m, const SimCard *card, int live);
#ifdef DCT3_NME3
int machine_mount_handset_sim(Dct3Machine *m, const SimCard *card, int live);
bool machine_handset_sim_present(Dct3Machine *m, bool present);
/* A parked GUI has no live smart-card supply or running contact timer. */
void machine_settle_parked_trays(Dct3Machine *m);
#endif
/* Only for a reboot that restarts the guest cycle counter at zero.
 * A machine snapshot instead preserves the in-flight protocol and clock. */
void machine_save_sim_tray(const Dct3Machine *m, SimState *tray);
void machine_restore_sim_tray(Dct3Machine *m, const SimState *tray);

/* machine_init() selects the DSP backend once into dsp_selected, then builds
 * the device with that selection (mirrored into mad2.dsp_override, see above).
 * A nonempty DSP54_IMAGE override that the typed catalog rejects returns its
 * exact Dsp54ImageResolveError before any MAD2/HLE/backend construction.
 * Same valid defaults, same event order as mad2_init(). */
Dsp54ImageResolveError machine_init(Dct3Machine *m, const ModelProfile *prof);
/* Cold clock input in seconds since midnight, before the first cycle.
 * Warm restarts restore the battery state instead. */
void machine_seed_rtc(RtcState *clock, uint32_t seconds);
/* Install a second broadcast cell from the native launcher configuration. */
int machine_install_scan_cell(Dct3Machine *m, const char *carrier,
                              const char *plmn);
Dsp54ImageResolveError machine_init_with_image_request(
    Dct3Machine *m, const ModelProfile *prof,
    const Dsp54ImageRequest *request);
void machine_set_runtime_identity(Dct3Machine *mach, const uint8_t msid[13],
                                  int has_msid, const uint8_t cobba[4],
                                  int has_cobba);

typedef enum MachineWarmResetResult {
    MACHINE_WARM_RESET_NONE = 0,
    MACHINE_WARM_RESET_DONE = 1,
    MACHINE_WARM_RESET_INVALID = -1
} MachineWarmResetResult;
typedef struct MachineWarmResetHooks {
    void (*new_boot)(void *opaque);
    void (*rebind)(void *opaque, DCT3Core *core, Dct3Machine *machine);
    void *opaque;
} MachineWarmResetHooks;
/* Consume one pending reset. Software requests keep the powered SRAM.
 * Flash, EEPROM, SIM policy and diagnostics survive every restart.
 * Optional hooks notify the host once and rebind frontend-owned
 * pointers after the machine and core have been reset. */
MachineWarmResetResult machine_warm_reset(DCT3Core *core, Dct3Machine *machine,
                                          const MachineWarmResetHooks *hooks);
typedef enum {
    DCT3_ACCESSORY_NONE,
    DCT3_ACCESSORY_HEADSET,
    DCT3_ACCESSORY_HANDSFREE,
    DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC,
} Dct3AudioAccessory;

static inline bool dct3_audio_accessory_is_handsfree(Dct3AudioAccessory accessory)
{
    return accessory == DCT3_ACCESSORY_HANDSFREE ||
           accessory == DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC;
}

Dct3AudioConnector machine_audio_connector(const Dct3Machine *mach);
Dct3AudioAccessory machine_audio_accessory(const Dct3Machine *mach);
unsigned machine_nhm5_headset_bias_mv(const Dct3Machine *mach, uint16_t control, uint16_t pdata);
bool machine_genio_janette_button_bias(const Dct3Machine *mach);
uint32_t machine_audio_accessory_input(Dct3Machine *mach, uint32_t value);
void machine_audio_accessory_gpio_changed(Dct3Machine *mach);
void machine_sample_accessory_adc(Dct3Machine *mach);
extern const CcontSerialOps machine_ccont_serial;
void machine_write_ccont_serial(Dct3Machine *mach, uint8_t value);
void machine_charger_control_changed(Dct3Machine *mach);
void machine_pscc_control_changed(Dct3Machine *mach, bool cut_pin, bool high);
void machine_write_charger_control(Dct3Machine *mach, unsigned port, uint32_t value);
void machine_write_fiq_mask(Dct3Machine *mach, uint8_t value);
void machine_set_charger_adc(Dct3Machine *mach, uint16_t adc);
void machine_set_charger_connected(Dct3Machine *mach, bool connected);
void machine_start_on_charger(Dct3Machine *mach);
void machine_remove_battery(Dct3Machine *mach);
bool machine_connect_acp9(Dct3Machine *mach);
bool machine_audio_accessory_supported(const Dct3Machine *mach, Dct3AudioAccessory accessory);
bool machine_attach_audio_accessory(Dct3Machine *mach, Dct3AudioAccessory accessory);
bool machine_set_headset_hook(Dct3Machine *mach, bool pressed);
bool machine_extui_key_event(Dct3Machine *mach, uint8_t raw, bool down);
/* Drive a validated matrix contact. True indicates the remote handset. */
bool machine_matrix_key(Dct3Machine *mach, unsigned row, unsigned col, bool down);
#ifdef DCT3_NME3
bool machine_rte2hj_hook(Dct3Machine *mach, bool lifted);
bool machine_set_ignition(Dct3Machine *mach, bool on);
bool machine_set_dimmer(Dct3Machine *mach, unsigned duty);
unsigned machine_dimmer(const Dct3Machine *mach);
typedef struct {
    bool antenna, stereo_mute;
} MachineVehicleOutputs;
MachineVehicleOutputs machine_vehicle_outputs(const Dct3Machine *mach);
#endif
bool machine_mu4_stereo(Dct3Machine *mach, bool *inserted);
bool machine_set_mu4_stereo(Dct3Machine *mach, bool inserted);
bool machine_mu4_line_in(Dct3Machine *mach, bool *inserted);
bool machine_set_mu4_line_in(Dct3Machine *mach, bool inserted);
bool machine_toggle_hfu2_input(Dct3Machine *mach, MbusHfu2Input input);
// Advance only the battery-backed clock. Return true when the alarm
// requests power, leaving the frontend to restart the stopped machine.
bool machine_advance_power_off(Dct3Machine *mach, uint64_t elapsed_cycles);

// The pack, RTC, supply and wired accessories remain attached across a reset.
typedef struct {
    RtcState rtc;
    uint8_t rtc_lines, rtc_mask, wake_minute, wake_hour, rtc_calibration;
    bool rtc_wake;
    uint64_t supply_hold;
    uint32_t battery_rise_remaining;
    uint16_t vbatt, bsi, btemp, charger_adc, accessory_adc;
    uint8_t audio_accessory, hfu2_inputs;
    bool battery_removed, acp9, hfu2;
#ifdef DCT3_NME3
    bool ignition_off;
#endif
} MachinePowerInputs;
MachinePowerInputs machine_save_power_inputs(const Dct3Machine *mach);
void machine_restore_power_inputs(Dct3Machine *mach, MachinePowerInputs inputs);

/* Active DSP backend for machine-scoped dispatch (10A-6): same precedence as
 * mad2_active_dsp() but rooted at the machine-owned selection, so callers
 * that already hold the machine never read the mad2.dsp_override mirror.
 * Mad2-only entry points (DspOps/BusOps backends, SIM, audio) stay on
 * mad2_active_dsp() until their interfaces narrow. */
static inline const DspOps *machine_active_dsp(const Dct3Machine *mach) {
    return mach->dsp_selected ? mach->dsp_selected
        : (mach->mad2.model ? mach->mad2.model->dsp : 0);
}
/* A lazy backend may still be waiting for its first DSP reset. */
static inline const DspOps *machine_irda_dsp(const Dct3Machine *mach) {
    if (!model_supports_irda(mach->mad2.model, mach->dsp_image.protocol))
        return NULL;
    const DspOps *dsp = machine_active_dsp(mach);
    return dsp && dsp->irda_attach ? dsp : NULL;
}
/* Borrow the owned device model (shells pass this where they passed &mad2). */
static inline Mad2 *machine_mad2(Dct3Machine *m) { return &m->mad2; }
static inline const Mad2 *machine_mad2_ro(const Dct3Machine *m) { return &m->mad2; }
/* Backend instance root for flipped DspOps dispatch (10C flip): the engine
 * context belonging to the resolved backend — HLE engines embedded in Mad2,
 * the c54x bridge context at dsp_backend. Dispatch passes this as the hook's
 * ctx alongside the projected services. */
void *machine_dsp_ctx(Mad2 *m, const DspOps *dsp);
/* Project the narrow host-services aggregate for flipped DspOps dispatch
 * (10C flip): memory, firmware facts, clock, and boot config cross by value;
 * IRQ raise closes over the MAD2 fabric privately here at the composition
 * edge; the radio aggregate and observer token are machine-owned. The MDI
 * port stays unbound until the first backend-to-mailbox caller lands. */
DspHostServices machine_dsp_services(Dct3Machine *mach);
/* Hot-branch services view (P69-for-HLE): pointer to the machine-owned
 * snapshot with only the clock refreshed in place.  fw/cfg/sim projection is
 * boot-stable, so the per-ARM-step HLE dispatch pays ~10 instructions instead
 * of a 248-byte copy.  Callers must not mutate the pointed-to view. */
DspHostServices *machine_dsp_services_ref(Dct3Machine *mach);
/* Hot execution projection: excludes firmware/config/SIM fields that are not
 * inputs to the native C54x tick. */
DspTickServices machine_dsp_tick_services(Dct3Machine *mach);
/* Owner only, after every previously issued DSP grant has retired. */
void machine_observe_joined_dsp_ring(Dct3Machine *mach);
/* Same view with caller-supplied emulated clock/step count; never
 * samples the owner thread's live clock fields (worker-thread use). */
DspTickServices machine_dsp_tick_services_captured(Dct3Machine *mach,
                                                     uint64_t rtc_mono,
                                                     uint64_t dsp_steps);
/* Install the machine-owned value-only tick view for direct native callers
 * that may lazy-init the C54x without a scheduler tick.  ROM4/ROM6 HLE
 * contexts are embedded in Mad2 and leave dsp_backend NULL, so this API never
 * passes an HLE context to the native installer. */
void machine_project_dsp_tick_services(Dct3Machine *mach);
/* Reset a selected backend through the machine-owned composition edge.  The
 * typed owner keeps post-reset C54x service projection out of Mad2 helpers. */
void machine_dsp_backend_reset(Dct3Machine *mach, const DspOps *dsp);

/* Per-step scheduler (slice 3.1): thin machine-owned aliases for the Mad2
 * entries in src/machine/scheduler.c. Same call order, same args, zero
 * behavioural change — the bodies stay Mad2-based (hot-path LCD gates). */
void machine_tick(Dct3Machine *m, uint32_t cycles);
uint64_t machine_next_event_cycle(Dct3Machine *m);
/* A nonzero deadline permits clock-only steps on a read-only MCU wait loop
 * strictly before that RTC. Poll the DSP and interrupts at every step. */
uint64_t machine_wait_deadline(Dct3Machine *mach);

/* Generic core fetch-view callback; ctx is the owning Dct3Machine. */
const uint32_t *machine_flash_fetch_words(void *ctx, uint32_t *mask,
                                         dct3_io2_fetch_read_fn *read);
/* Restore the reset/rebased persistent chip into a newly rebuilt board.
 * Board-controlled supply outputs follow that board's reset state. */
void machine_restore_flash_after_reset(Dct3Machine *mach, const FlashState *saved);

/* A powered external chip survives both a CPU reset and a GUI reboot.
 * No serial bus edges are generated by the host save. */
typedef struct MachineExternalEepromState {
    uint8_t contents[sizeof(((Dct3Machine *)0)->mad2.i2c_eeprom)];
    SerialEepromPage programming; /* deadline is remaining time while detached */
    uint16_t current_address;
    uint8_t loaded, source_file, family_pending;
    uint32_t writes;
} MachineExternalEepromState;

void machine_save_external_eeprom(Dct3Machine *mach, MachineExternalEepromState *saved);
void machine_restore_external_eeprom(Dct3Machine *mach, const MachineExternalEepromState *saved);
void machine_roller_reset(Dct3Machine *mach, uint8_t *phase);
void machine_slide_set(Dct3Machine *mach, int open);
int machine_roller_step(Dct3Machine *mach, uint8_t *phase, int up);

/* TRANSITIONAL accessor (slices 3.3/3.4/10A-1): Mad2-based entry points reach
 * machine-owned state through this ONE inline — no scattered field reads,
 * no second mapping. Valid only for a Mad2 embedded as the first member of a
 * live Dct3Machine (never a standalone fixture). Removed by the Phase 10.9
 * interface-narrowing slice, when those entry points take the machine (or
 * narrow ports) directly. */
static inline Dct3Machine *machine_from_mad2(Mad2 *m) { return (Dct3Machine *)m; }
static inline const Dct3Machine *machine_from_mad2_ro(const Mad2 *m) {
    return (const Dct3Machine *)m;
}

#endif
