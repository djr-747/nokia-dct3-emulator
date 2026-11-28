#ifndef MAD2_GSM_MIXED_CHAIN_H
#define MAD2_GSM_MIXED_CHAIN_H

#include <stdint.h>

#include "mad2/cobba.h"
#include "harness/d2m_observe.h"

/*
 * The mixed-flow coordinator is deliberately a small ownership/provenance
 * layer.  The call/SMS adapters remain the only protocol implementations;
 * this object decides which already-running adapter may consume the shared
 * observer streams and when ownership can move to the next leg.
 */
/* Four-leg verification order: one MT call, one MO call, one MO SMS,
 * one MT SMS last (values 0-3 are stable and pinned by unit test).  MO
 * SMS runs on the clean phone: a preceding MT SMS notification owns the
 * screen and reshapes the Messages menu the composer keys navigate, so
 * the MT leg moved last (it verifies on BTS evidence alone and needs no
 * handset UI).  The older ten-leg stress order (repeat legs, negative
 * CC-cause legs) is preserved in git history; resurrect entries here if
 * it is ever needed again. */
typedef enum {
    GSM_MIXED_LEG_MT_CALL_1 = 0,
    GSM_MIXED_LEG_MO_CALL_1,
    GSM_MIXED_LEG_MO_SMS_1,
    GSM_MIXED_LEG_MT_SMS_1,
    GSM_MIXED_LEG_DONE,
    GSM_MIXED_LEG_FAILED
} GsmMixedLeg;

/*
 * Leg-descriptor table: the single source of truth for the mixed-chain
 * leg policy.  One entry per chain leg in enum order (values 0-3 are
 * stable and pinned by unit test); DONE/FAILED are chain states, not
 * legs, and have no descriptor.  Every kind predicate, the replay names,
 * and the transition/baseline verdict counts derive from this table —
 * no second copy of the policy may exist.
 */
typedef struct {
    GsmMixedLeg leg;
    const char *name;
    uint8_t is_call;
    uint8_t is_negative;
    /* Exact CC clearing cause that completes the leg; valid only when
     * is_negative is set, zero otherwise. */
    uint8_t expected_cause;
} GsmMixedLegDescriptor;

#define GSM_MIXED_LEG_COUNT 4u

/* Table access.  gsm_mixed_leg_table returns the descriptor array and, via
 * n_out, its length; gsm_mixed_leg_descriptor returns the entry for one
 * leg or NULL (DONE/FAILED/out of range have none). */
const GsmMixedLegDescriptor *gsm_mixed_leg_table(unsigned *n_out);
const GsmMixedLegDescriptor *gsm_mixed_leg_descriptor(GsmMixedLeg leg);
/* Verdict counts derived from the table: transitions == leg count,
 * baselines == leg count - 1 (one handoff baseline between legs). */
unsigned gsm_mixed_leg_expected_transitions(void);
unsigned gsm_mixed_leg_expected_baselines(void);
/* Kind predicates backed by the table. */
int gsm_mixed_leg_is_call_leg(GsmMixedLeg leg);
int gsm_mixed_leg_is_negative_leg(GsmMixedLeg leg);
uint8_t gsm_mixed_leg_expected_cause(GsmMixedLeg leg);
/* Replay-name parse backed by the table: 1 with *out set on a known leg
 * name, 0 otherwise (NULL inputs, DONE/FAILED/unknown names all fail). */
int gsm_mixed_leg_parse(const char *name, GsmMixedLeg *out);

typedef enum {
    GSM_MIXED_STREAM_P1 = 1,
    GSM_MIXED_STREAM_NATIVE = 2
} GsmMixedStream;

typedef enum {
    GSM_MIXED_REASON_NONE = 0,
    GSM_MIXED_REASON_BAD_ARGUMENT,
    GSM_MIXED_REASON_NOT_ARMED,
    GSM_MIXED_REASON_STALE_P1,
    GSM_MIXED_REASON_STALE_NATIVE,
    GSM_MIXED_REASON_STALE_SOURCE,
    GSM_MIXED_REASON_NOT_COMPLETE,
    GSM_MIXED_REASON_SERVING_NOT_IDLE,
    GSM_MIXED_REASON_NATIVE_STILL_VALID,
    GSM_MIXED_REASON_ASSIGNMENT_STILL_VALID,
    GSM_MIXED_REASON_PHYSICAL_LEDGER_BUSY,
    GSM_MIXED_REASON_LEG_ORDER
} GsmMixedReason;

/* Snapshot supplied by the active adapter/frontend at a post-slice boundary.
 * Every field is evidence only; observe() never edits RF, firmware, or an
 * adapter.  `config_epoch` identifies the frozen BTS configuration and must
 * remain stable for the entire four-leg run.  `native_config_epoch` identifies
 * the active native channel configuration; it advances when that channel is
 * replaced, allowing the coordinator to reject an older (or missing) native
 * report.  SDCCH SMS legs report zero (their transactions carry no native
 * config) and neither advance nor disturb the floor; call legs must advance
 * it strictly. */
typedef struct {
    /* The frontend must label the snapshot with the adapter it came from;
     * this prevents a completed old adapter from advancing a newly selected
     * leg. */
    GsmMixedLeg leg;
    uint8_t armed;
    uint8_t protocol_complete;
    uint8_t physical_complete;
    /* Calls must present a latched ACTIVE/codec milestone in addition to
     * RELEASED; SMS legs may set this once their protocol completion is
     * observed. */
    uint8_t active_evidence;
    /* Negative call legs (reject/no-answer) never produce audio; they must
     * instead present the exact CC clearing cause observed on air (17 for
     * user-busy reject, 19 for network no-answer timeout).  Positive call
     * legs leave both fields zero. */
    uint8_t clear_cause;
    uint8_t clear_cause_valid;
    /* Call adapters may set these to 1 at their physical teardown
     * checkpoint.  SMS adapters must set them only after the firmware-owned
     * UI/result and SIM persistence observations are complete. */
    uint8_t ui_complete;
    uint8_t persistence_complete;
    uint8_t serving_state;
    /* Per-model registered byte the serving_state above must equal (NSE MMI =
     * 0x80, NHM MM flag = 1). Set by the host alongside serving_state; never
     * assume 0x80 here — the NHM line registers with 1. */
    uint8_t serving_reg_value;
    uint8_t native_valid;
    uint8_t assignment_valid;
    uint8_t page_pending;
    uint8_t page_air_pending;
    uint8_t sdcch_pending;
    uint8_t sdcch_air_pending;
    uint8_t facch_pending;
    uint8_t facch_air_pending;
    uint8_t sacch_pending;
    uint8_t sacch_air_pending;
    uint64_t p1_sequence;
    uint64_t native_sequence;
    uint64_t source_sequence;
    /* Assignment and native-config generations are transaction identities;
     * each completed leg must report a strictly newer value. */
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    uint32_t native_generation;
} GsmMixedLegStatus;

typedef struct {
    GsmMixedLeg leg;
    GsmMixedReason reason;
    uint8_t started;
    uint8_t armed;
    uint8_t failed;
    uint8_t complete;
    /* Provenance floors live inside the sealed RF owner (DEBT-RADIO-001 exit);
     * this is the chain-custodied instance: floors live here, RF views stay
     * NULL.  Leaf names unchanged (owner.p1_floor etc.). */
    CobbaRfOwner owner;
    uint32_t assignment_floor;
    /* Anchored frozen BTS config identity (set by the first completed leg and
     * matched, rather than incremented, by every subsequent leg). */
    uint32_t config_floor;
    uint32_t native_config_floor;
    uint64_t p1_last;
    uint64_t native_last;
    uint64_t source_last;
    uint32_t transitions;
    /* A handoff is not reusable until the frontend has called the real
     * cobba_rf_p1_stream_baseline() once.  Keeping this acknowledgement in
     * the pure object makes duplicate/missing baselines fail closed. */
    uint8_t baseline_pending;
    uint32_t baseline_count;
} GsmMixedChain;

void gsm_mixed_chain_init(GsmMixedChain *chain);
int gsm_mixed_chain_start(GsmMixedChain *chain);

/* Mark the current, newly initialized adapter as the sole stream consumer. */
int gsm_mixed_chain_arm(GsmMixedChain *chain);
/* Abort the chain on an integration/provenance error.  This is intentionally
 * explicit so a frontend cannot silently disable one adapter and continue to
 * report a partial four-leg run as successful. */
void gsm_mixed_chain_fail(GsmMixedChain *chain, GsmMixedReason reason);

/*
 * Accept an immutable stream item for the active leg.  A zero return means
 * the item must not be passed to any adapter (wrong owner or stale sequence);
 * the coordinator is fail-closed and records the reason.  The event itself
 * is never changed or queued here.  If the frontend has already popped the
 * record from COBBA, that physical consumer cursor has necessarily advanced;
 * a rejected record still does not advance this coordinator's provenance
 * floors and can never be replayed into a later leg.
 */
int gsm_mixed_chain_route_p1(GsmMixedChain *chain,
                            const CobbaRfP1Event *event);
int gsm_mixed_chain_route_native(GsmMixedChain *chain,
                                const NativeD2mReport *report);

/*
 * Complete the current leg and select the next one.  The caller must first
 * have observed the adapter's own protocol and physical-complete states.  A
 * successful transition clears armed ownership; the next adapter is required
 * to re-arm explicitly, preventing stale adapter state from consuming events.
 */
int gsm_mixed_chain_observe_complete(GsmMixedChain *chain,
                                     const GsmMixedLegStatus *status);
int gsm_mixed_chain_baseline_done(GsmMixedChain *chain);

GsmMixedLeg gsm_mixed_chain_leg(const GsmMixedChain *chain);
const char *gsm_mixed_chain_leg_name(GsmMixedLeg leg);
const char *gsm_mixed_chain_reason_name(GsmMixedReason reason);
int gsm_mixed_chain_done(const GsmMixedChain *chain);
int gsm_mixed_chain_failed(const GsmMixedChain *chain);

/*
 * MO auto-arm policy (headless legacy MO harness: one instance per MO
 * adapter — the call adapter and the SMS adapter each own one).
 *
 * When NO MO* knob is passed and no other GSM harness owns the P1 stream,
 * the MO adapters arm automatically at start and re-arm automatically
 * after every MO completion.  When ANY MO* knob is passed (or another
 * harness is active), this policy stays disengaged and the frontend follows
 * the historical knob-driven path untouched.
 *
 * The two instances evolve independently: a call completion advances only
 * the call instance, an SMS completion only the SMS instance.  The frontend
 * additionally gates the SMS arm on the stock composer/editor LCD screen:
 * both adapters accept any RACH, so an ungated SMS arm would hijack a
 * voice-call RACH (the SMS frontend block pops the shared P1 stream
 * first).  The editor gate keeps call-only runs on the proven call path
 * byte-identically while letting composer-driven runs arm SMS.  Mixed
 * call+SMS sequences within one auto run are out of scope (the mixed
 * chain remains the mixed harness).
 *
 * Pure bookkeeping: no environment reads, no clocks, no RF access.  The
 * frontend feeds it knob presence (computed once from cached getenv
 * results) plus arm/complete/rearm observations; identical emulation
 * inputs yield identical transitions.
 *
 * The MO* knob set tested by the frontend ("no MO knobs passed" means every
 * one of these is absent from the environment):
 *   GSM_CALL_MO, GSM_CALL_MO_AFTER, GSM_CALL_MO_ALERT_FRAMES,
 *   GSM_CALL_MO_COUNT, GSM_CALL_MO_REARM_IDLE_STEPS,
 *   GSM_CALL_MO_NETWORK_CLEAR,
 *   GSM_MO_SMS, GSM_MO_SMS_AFTER, GSM_MO_SMS_RESULT, GSM_MO_SMS_RP_ERROR,
 *   GSM_MO_SMS_RP_CAUSE
 * Diagnostic MO_TCH_DIAG / MO_TD_DIAG / MO_CIPHER_DELIVERY_PROBE are not
 * arming knobs and do not suppress auto-arm.  GSM_MIXED_CHAIN,
 * GSM_SMS_LOOPBACK, GSM_LIVE_PEER and the MT harnesses are non-MO owners:
 * they suppress auto-arm through `other_harness`, not the knob set.
 *
 * GSM_MO_AUTO is an opt-out override, not a knob: the frontend maps its
 * value through gsm_mo_auto_parse_override() and feeds the result as the
 * `auto_disabled` init input.  Only the exact value "0" forces the manual
 * path; unset and any other value (including "1") keep the no-knob/no-owner
 * behavior above.  There is deliberately no force-on mode: forcing auto
 * with knobs present would silently discard knob configuration.
 */
typedef struct {
    /* Engaged: no MO* knob passed and no other harness active. */
    uint8_t auto_mode;
    /* Initial auto-arm observed. */
    uint8_t armed;
    /* Completion observed, re-arm outstanding. */
    uint8_t rearm_pending;
    /* Deterministic count of observed MO completions. */
    uint32_t completions;
} GsmMoAutoArm;

/* Map one GSM_MO_AUTO environment value to the `auto_disabled` init
 * input: 1 for the exact string "0" (opt-out: force the manual path),
 * 0 for NULL (unset) and every other value.  Exact match only — "00",
 * " 0", "false" and "1" all behave as unset. */
int gsm_mo_auto_parse_override(const char *env_value);

void gsm_mo_auto_arm_init(GsmMoAutoArm *policy, int mo_knobs_present,
                          int other_harness, int auto_disabled);
int gsm_mo_auto_arm_mode(const GsmMoAutoArm *policy);
int gsm_mo_auto_arm_should_arm(const GsmMoAutoArm *policy);
void gsm_mo_auto_arm_armed(GsmMoAutoArm *policy);
void gsm_mo_auto_arm_observe_complete(GsmMoAutoArm *policy);
int gsm_mo_auto_arm_should_rearm(const GsmMoAutoArm *policy);
void gsm_mo_auto_arm_rearmed(GsmMoAutoArm *policy);

/*
 * Model-keyed LCD glyph table for the MO auto-arm SMS editor gate.
 *
 * The editor gate proves the stock composer/editor screen from glyph
 * regions of the 84x48 LCD: the standby Menu soft-key label (home-menu
 * proof) and the editor Options label.  Masks are per keypad family —
 * NSM Family-A (2-softkey phones: 6110/6150) draws the labels
 * left/right-aligned, Family-B (5110) draws them centered — while the
 * ABC/HELLO editor regions match both layouts verbatim and stay shared
 * in the frontend.  One entry per supported model; the frontend resolves
 * the active model from the keypad family and scans the entry's masks.
 * Pure data: no environment reads, no clocks, no LCD access.
 */
typedef enum {
    /* Family-B centered labels (proven 5110 masks). */
    GSM_MO_GLYPH_MODEL_5110 = 0,
    /* NSM Family-A left/right-aligned labels (6110/6150). */
    GSM_MO_GLYPH_MODEL_NSM,
    GSM_MO_GLYPH_MODEL_COUNT
} GsmMoGlyphModel;

#define GSM_MO_GLYPH_MENU_ROWS 7u
#define GSM_MO_GLYPH_OPTIONS_ROWS 8u

typedef struct {
    GsmMoGlyphModel model;
    const char *name;
    /* Standby Menu label, GSM_MO_GLYPH_MENU_ROWS rows of 26 pixels. */
    const uint32_t *menu;
    /* Editor Options label, GSM_MO_GLYPH_OPTIONS_ROWS rows of 42 pixels. */
    const uint64_t *options;
} GsmMoGlyphEntry;

const GsmMoGlyphEntry *gsm_mo_glyph_table(unsigned *n_out);
const GsmMoGlyphEntry *gsm_mo_glyph_for_model(GsmMoGlyphModel model);

#endif
