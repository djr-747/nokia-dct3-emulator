#include "harness/diagnostics/rf_monitor.h"
#include "harness/diagnostics/tx_event_monitor.h"
#include "mad2/cobba.h"
#include "cosim_console.h"
#include "dct3_dsp54.h"
#include "dsp/c54x/dsp54_rf_monitor_bridge.h"
#include "dsp/c54x/dsp54_bridge_internal.h"
#include "dsp/c54x/dsp54_bridge_tx_monitor.h"
#include "machine/machine.h"
#include "host/audio.h"
#include "cosim_rf_monitor_test_support.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_ul.h"

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

int failures;
void test_tx_event_monitor_labels_and_timing(void);
void test_tx_ring_overflow_accounting(void);
void test_tx_iq_monitor_off_timing_guard_and_bound(void);
void test_tx_iq_p27_decode_failure_is_visible_without_feedback(void);
void test_tx_iq_p39_decode_failure_is_visible_without_feedback(void);

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++failures; \
    } \
} while (0)

static CobbaRfState rf_a;
static CobbaRfState rf_b;
static CobbaRfState rf_tx_iq_binding_state;
static CobbaRfMonitor monitor_a;
static CobbaRfMonitor monitor_b;
static CobbaRfMonitor tx_iq_binding_monitor;
static Dsp54BridgeCtx tx_iq_binding_bridge;
static Dsp54RfMonitorBinding tx_iq_binding;
static GsmLivePeerStatus fake_peer_status;

/* This closure links the local dsp54_* API stubs below, not the production
 * C54x core. Keep a valid aligned opaque token for those stubs to identify;
 * no DSP API in this test dereferences the token or assumes the private
 * Dsp54 layout. */
typedef union Dsp54StubToken {
    long double align_long_double;
    void *align_pointer;
    uint64_t align_u64;
    unsigned char storage[64];
} Dsp54StubToken;

/* The RF monitor closure does not instantiate a live protocol peer, but the
 * production snapshot callback still asks the optional peer for status. */
void gsm_live_peer_status(const GsmLivePeer *peer, GsmLivePeerStatus *status)
{
    (void)peer;
    if (status)
        *status = fake_peer_status;
}

/* The lifecycle test exercises the production binding and console wrapper
 * without constructing a real DSP image.  These shims retain the C54x port
 * token exactly as the core does; all RF sampling remains the real COBBA
 * P27 implementation below. */
static Dsp54 *stub_port_dsp;
static void *stub_port_opaque;
static const Dsp54BridgeCtx *stub_port_bridge;

static unsigned dsp_status_reads;
static int stub_serial_rx_enabled;
static Dct3AudioConnector stub_connector;

Dct3AudioConnector machine_audio_connector(const Dct3Machine *machine)
{
    (void)machine;
    return stub_connector;
}

bool emu_audio_cobba_mic_connected(Mad2 *mad2, uint16_t control, uint16_t gain, uint16_t pdata)
{
    (void)mad2;
    if (stub_connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE)
        return control == 0x626u && gain == 0xed4u && pdata == 0;
    return true;
}

int dsp54_serial_rx_enabled(const Dsp54 *dsp, unsigned port)
{
    CHECK(dsp != NULL && port == 0u);
    return stub_serial_rx_enabled;
}

void dsp54_status(const Dsp54 *dsp, Dsp54Status *out)
{
    CHECK(dsp != NULL);
    ++dsp_status_reads;
    memset(out, 0, sizeof *out);
    out->pc = 0x1234; out->xpc = 2; out->sp = 0x2345;
    out->ifr = 4; out->imr = 7; out->st1 = 0x800;
    out->st0 = 0x123; out->pmst = 0xffc0; out->idle = 1;
}

/* The observer test links the binding seam without the full C54x tick
 * orchestrator. Production defines this narrow cache setter in tick.c. */
void dsp54_bridge_tx_iq_observer_bind(
    struct Dsp54BridgeCtx *bridge,
    const struct GsmRadioTxIqObserver *observer)
{
    if (bridge)
        bridge->rach_service.tx_iq_observer = observer;
}

Dsp54BridgeCtx *dsp54_bridge_active_ctx(void)
{
    return NULL;
}

void dsp54_bridge_connect_ports(Dsp54 *dsp, const Dsp54BridgeCtx *bridge, void *token)
{
    stub_port_bridge = bridge;
    stub_port_dsp = dsp;
    stub_port_opaque = token;
}

void *dsp54_port_opaque(const Dsp54 *dsp)
{
    return dsp == stub_port_dsp ? stub_port_opaque : NULL;
}

/* Keep the fixture on the real P27 direct-sample path.  The radio is marked
 * initialized so the host environment cannot change the source while a test
 * is running; the sample still passes through cobba_rf_sample_impl(), which
 * returns the value and provenance that the DSP-facing port would consume. */
void setup_direct_rf(CobbaRfState *rf, unsigned phase)
{
    cobba_rf_state_init(rf);
    rf->radio.init = 1;
    rf->radio.on = 1;
    rf->radio.acquisition.fcch_on = 0;
    rf->radio.acquisition.rpf = 5000u;
    rf->radio.nreads = 0u;
    rf->radio.sync_advance = 0u;
    rf->handset.rx_enabled = 1;
    rf->handset.fifo_clocked = 0;
    rf->observer.raw_amp = 12345;
    rf->observer.tone_step = 1;
    rf->bts_on = 0;
    rf->phase = phase & 15u;
    rf->parity = 0u;
}

/* Only a strictly positive P0F release result is a valid P27 transaction:
 * zero means no active release, while -1 means the P27 payload had no paired
 * 01F4 request.  The wrapper must preserve that legacy tri-state contract. */
static void test_p27_release_wrapper_gate(void)
{
    CobbaRfState rf;
    DspRadioPort port;

    memset(&rf, 0, sizeof rf);
    memset(&port, 0, sizeof port);
    Dsp54RachTiming timing = { .request = 12u, .release = 72u,
                               .air_start = 72u, .report = 12u };
    CHECK(!dsp54_bridge_rach_tx(NULL, NULL, &port, 1, NULL, timing));
    cobba_rf_bind_radio(&port, &rf);
    CHECK(!dsp54_bridge_rach_tx(NULL, NULL, &port, 1, NULL, timing));
    CHECK(!rf.radio.init && !rf.observer.tx_trace_init);
    rf.radio.on = 1;
    CHECK(!dsp54_bridge_rach_tx(NULL, NULL, &port, -1, NULL, timing));
    CHECK(!rf.radio.init && !rf.observer.tx_trace_init);
    CHECK(!dsp54_bridge_rach_tx(NULL, NULL, &port, 0, NULL, timing));
    CHECK(!rf.radio.init && !rf.observer.tx_trace_init);

    /* A paired release with missing payload reaches the producer. */
    CHECK(!dsp54_bridge_rach_tx(NULL, NULL, &port, 1, NULL, timing));
    CHECK(rf.radio.init && rf.observer.tx_trace_init);
}

static void test_rx_observer_keeps_output_parity(void)
{
    CobbaRfState without_observer;
    CobbaRfState with_observer;
    CobbaRfMonitor monitor;
    CobbaRfSampleEvent records[4];
    CobbaRfMonitorSnapshot snapshot;
    unsigned i;

    setup_direct_rf(&without_observer, 3u);
    setup_direct_rf(&with_observer, 3u);
    without_observer.observer.transport_pattern = 1;
    with_observer.observer.transport_pattern = 1;
    cobba_rf_monitor_init(&monitor);
    CHECK(cobba_rf_monitor_attach(&monitor, &with_observer) == 1);

    for (i = 0u; i < 4u; ++i) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&without_observer);
        uint16_t bare = cobba_rf_sample(&cobba_owner, 1u);
        uint16_t observed = cobba_rf_monitor_sample(&monitor, 1u);

        CHECK(bare == observed);
        /* The observer is read-only with respect to the emulated RF state. */
        CHECK(memcmp(&without_observer, &with_observer,
                     sizeof without_observer) == 0);
    }
    cobba_rf_monitor_snapshot(&monitor, &snapshot);
    CHECK(snapshot.received == 4u);
    CHECK(snapshot.pending == 4u);
    CHECK(snapshot.ring_dropped == 0u);
    CHECK(snapshot.source_gaps == 0u);

    CHECK(cobba_rf_monitor_drain(&monitor, records, 4u, &snapshot) == 4u);
    CHECK(snapshot.pending == 0u);
    for (i = 0u; i < 4u; ++i) {
        CHECK(records[i].sequence == (uint64_t)i + 1u);
        CHECK(records[i].status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
        CHECK(records[i].status & COBBA_RF_SAMPLE_STATUS_DIRECT);
        CHECK(records[i].source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    }
}

static void test_fcch_lane_is_generator_owned(void)
{
    static CobbaRfState bare, observed;
    static CobbaRfMonitor monitor;
    CobbaRfSampleEvent records[4];
    for (unsigned mode = 0; mode < 4; ++mode) {
        unsigned fifo = mode & 1u;
        unsigned noise = mode & 2u;
        setup_direct_rf(&bare, 3u);
        bare.radio.acquisition.fcch_on = 1;
        bare.radio.acquisition.fcch_len = 592;
        bare.radio.acquisition.fcch_step = 2;
        /* Tone serialization honors the diagnostic IQMODE with the same
         * mapping as the direct path, so hunt-phase presentation A/B
         * reaches the FCCH tone the correlator consumes. Mode 1 swaps
         * both tone and noise lanes. A retune inside generation resets
         * this deliberately stale parity. */
        bare.radio.acquisition.iqmode = 1;
        bare.parity = 1;
        bare.lastch = UINT32_MAX;
        if (noise) {
            bare.handset.noise_force = 1;
            bare.radio.nreads = 50u * 5000u; /* idle frame */
        }
        observed = bare;
        cobba_rf_monitor_init(&monitor);
        CHECK(cobba_rf_monitor_attach(&monitor, &observed));
        if (fifo) {
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&bare);
            cobba_rf_clock_block(&cobba_owner, 1u, 4u);
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&observed);
            cobba_rf_clock_block(&cobba_owner2, 1u, 4u);
        }
        for (unsigned n = 0; n < 4; ++n) {
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&bare);
            uint16_t expected = cobba_rf_sample(&cobba_owner3, 1u);
            CHECK(cobba_rf_monitor_sample(&monitor, 1u) == expected);
            CHECK(memcmp(&bare, &observed, sizeof bare) == 0);
        }
        CHECK(cobba_rf_monitor_drain(&monitor, records, 4u, NULL) == 4u);
        for (unsigned n = 0; n < 4; ++n) {
            /* Mode 1 swaps tone lanes exactly like noise lanes. */
            CHECK(records[n].lane == ((n & 1u) ? 'I' : 'Q'));
            CHECK(records[n].burst == (noise ? 'I' : 'F'));
            CHECK(records[n].source == (fifo ? COBBA_RF_SAMPLE_SOURCE_FIFO
                                             : COBBA_RF_SAMPLE_SOURCE_DIRECT));
        }
        cobba_rf_monitor_detach(&monitor);
    }
}

static void test_rx_machine_rings_are_independent(void)
{
    CobbaRfSampleEvent a[2];
    CobbaRfSampleEvent b[2];
    CobbaRfMonitorSnapshot sa, sb;

    setup_direct_rf(&rf_a, 0u);
    setup_direct_rf(&rf_b, 8u);
    cobba_rf_monitor_init(&monitor_a);
    cobba_rf_monitor_init(&monitor_b);
    CHECK(cobba_rf_monitor_attach(&monitor_a, &rf_a) == 1);
    CHECK(cobba_rf_monitor_attach(&monitor_b, &rf_b) == 1);
    CHECK(cobba_rf_monitor_attach(&monitor_a, &rf_b) == 0);
    CHECK(monitor_a.rf == &rf_a);
    CHECK(monitor_a.observer_context.rf == &rf_a);
    CHECK(monitor_b.rf == &rf_b);
    CHECK(monitor_b.observer_context.rf == &rf_b);

    (void)cobba_rf_monitor_sample(&monitor_a, 11u);
    (void)cobba_rf_monitor_sample(&monitor_a, 11u);
    (void)cobba_rf_monitor_sample(&monitor_b, 22u);
    cobba_rf_monitor_snapshot(&monitor_a, &sa);
    cobba_rf_monitor_snapshot(&monitor_b, &sb);
    CHECK(sa.received == 2u);
    CHECK(sa.pending == 2u);
    CHECK(sb.received == 1u);
    CHECK(sb.pending == 1u);
    CHECK(cobba_rf_monitor_drain(&monitor_a, a, 2u, NULL) == 2u);
    CHECK(cobba_rf_monitor_drain(&monitor_b, b, 2u, NULL) == 1u);
    CHECK(a[0].arfcn == 11u && a[1].arfcn == 11u);
    CHECK(b[0].arfcn == 22u);
    CHECK(a[0].sequence == 1u && a[1].sequence == 2u);
    CHECK(b[0].sequence == 1u);
}

static void test_rx_detach_rebind_is_safe(void)
{
    CobbaRfState first;
    CobbaRfState second;
    CobbaRfMonitor monitor;
    CobbaRfSampleEvent record;
    CobbaRfMonitorSnapshot snapshot;

    setup_direct_rf(&first, 1u);
    setup_direct_rf(&second, 9u);
    cobba_rf_monitor_init(&monitor);
    CHECK(cobba_rf_monitor_attach(&monitor, &first) == 1);
    (void)cobba_rf_monitor_sample(&monitor, 31u);
    cobba_rf_monitor_detach(&monitor);
    CHECK(monitor.rf == NULL);
    CHECK(monitor.observer_context.observer == NULL);
    CHECK(monitor.observer_context.opaque == NULL);
    CHECK(monitor.observer_context.rf == NULL);
    CHECK(cobba_rf_monitor_sample(&monitor, 31u) == 0u);
    cobba_rf_monitor_snapshot(&monitor, &snapshot);
    CHECK(snapshot.received == 1u);
    CHECK(snapshot.pending == 1u);

    /* Rebinding starts a new history epoch; records from the first machine
     * must not be exposed after the callback is attached to the second. */
    CHECK(cobba_rf_monitor_attach(&monitor, &second) == 1);
    CHECK(monitor.rf == &second);
    CHECK(monitor.observer_context.rf == &second);
    cobba_rf_monitor_snapshot(&monitor, &snapshot);
    CHECK(snapshot.received == 0u);
    CHECK(snapshot.pending == 0u);
    CHECK(snapshot.next_sequence == 0u);
    (void)cobba_rf_monitor_sample(&monitor, 47u);
    CHECK(cobba_rf_monitor_drain(&monitor, &record, 1u, NULL) == 1u);
    CHECK(record.arfcn == 47u);
    CHECK(record.sequence == 1u);
}

static void fake_event_observe_rf(void *context, DspRfObservers observers)
{
    *(DspRfObservers *)context = observers;
}

static void fake_event_inspect(const void *context, DspEventStatus *status)
{
    (void)context;
    *status = (DspEventStatus){
        .phase = "MDI REPLY", .next_wake = 100000, .rom_version = 6,
        .mdi_consumer = 4, .mdi_producer = 9, .short_event = 0x0089, .mdi_posted = true,
    };
}

static void test_console_rebinds_after_c54x_reset(void)
{
    static Dct3Machine machine;
    static Dsp54BridgeCtx bridge;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    CobbaRfSampleEvent record;
    Dsp54 *old_dsp = (Dsp54 *)(uintptr_t)0x1001u;
    Dsp54 *new_dsp = (Dsp54 *)(uintptr_t)0x2001u;

    memset(&machine, 0, sizeof machine);
    memset(&bridge, 0, sizeof bridge);
    setup_direct_rf(&machine.cobba_rf, 4u);
    bridge.dsp = old_dsp;
    cobba_rf_bind_radio(&bridge.tick_svc.radio, &machine.cobba_rf);
    machine.mad2.dsp_backend = &bridge;

    cosim_console_init(&console, &monitor, &tx_monitor);
    cosim_console_set_enabled(&console, 1);
    machine.dsp_composition = DSP_COMPOSITION_HLE;
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(cosim_console_try_attach(&console) == 0);
    CHECK(console.attached == 0u);

    const DspOps event_dsp = {
        .observe_rf = fake_event_observe_rf, .inspect_event = fake_event_inspect,
    };
    DspRfObservers observers = {0};
    machine.dsp_selected = &event_dsp;
    machine.mad2.dsp_backend = &observers;
    CHECK(cosim_console_try_attach(&console) == 1);
    CHECK(observers.rx == &monitor.observer_context);
    CHECK(observers.tx_iq == &monitor.tx_iq_observer);
    CHECK(observers.tx_events == &tx_monitor);
    GuiCosimSnapshot event_snapshot = {0};
    CHECK(cosim_console_snapshot(&console, &event_snapshot) == 1);
    CHECK(!event_snapshot.dsp.valid && event_snapshot.event_dsp.rom_version == 6);
    CHECK(strcmp(event_snapshot.event_dsp.phase, "MDI REPLY") == 0);
    CHECK(event_snapshot.event_dsp.next_wake == 100000);
    CHECK(event_snapshot.event_dsp.mdi_consumer == 4);
    CHECK(event_snapshot.event_dsp.mdi_producer == 9);
    CHECK(event_snapshot.event_dsp.short_event == 0x0089 && event_snapshot.event_dsp.mdi_posted);
    cosim_console_detach(&console);
    CHECK(!console.attached && !observers.rx && !observers.tx_iq && !observers.tx_events);

    machine.dsp_selected = NULL;
    machine.mad2.dsp_backend = &bridge;
    machine.dsp_composition = DSP_COMPOSITION_C54X;
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(cosim_console_try_attach(&console) == 1);
    CHECK(console.attached == 1u);
    CHECK(console.binding.dsp == old_dsp);
    CHECK(monitor.observer_context.observer != NULL);
    CHECK(monitor.observer_context.rf == &machine.cobba_rf);
    CHECK(bridge.rach_service.tx_iq_observer ==
          &monitor.tx_iq_observer);
    CHECK(monitor.tx_iq_observer_attached == 1u);
    CHECK(cobba_rf_monitor_dispose(&monitor) == 0);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&monitor, 0) == 0);
    CHECK(bridge.rach_service.tx_iq_observer ==
          &monitor.tx_iq_observer);
    CHECK(monitor.tx_iq_ring != NULL);

    /* A receiver change does not necessarily replace the core. Never pair
     * RX from another handset with TX from this console's machine. */
    static CobbaRfState foreign;
    setup_direct_rf(&foreign, 4u);
    for (unsigned i = 0; i < 2u; ++i) {
        cobba_rf_bind_radio(&bridge.tick_svc.radio, i ? &foreign : NULL);
        CHECK(!cosim_console_try_attach(&console));
        CHECK(!console.attached && !console.binding.dsp);
        CHECK(!monitor.observer_context.rf && !monitor.tx_iq_observer_attached);
        CHECK(!bridge.rach_service.tx_iq_observer);
        CHECK(!tx_event_monitor_owner(&tx_monitor));
        CHECK(console.machine == &machine);
        cobba_rf_bind_radio(&bridge.tick_svc.radio, &machine.cobba_rf);
        CHECK(cosim_console_try_attach(&console) == 1);
        CHECK(console.binding.rf_owner == &machine.cobba_rf);
        CHECK(tx_event_monitor_owner(&tx_monitor) == &machine);
        CHECK(monitor.observer_context.rf == &machine.cobba_rf);
        CHECK(bridge.rach_service.tx_iq_observer == &monitor.tx_iq_observer);
        CHECK(monitor.tx_iq_observer_attached == 1u);
    }

    /* A machine snapshot restore can clear the callback stored in the live
     * bridge while preserving its identity. The regular attach retry must
     * restore both borrowed observer seams on that same DSP. */
    dsp54_bridge_tx_iq_observer_bind(&bridge, NULL);
    CHECK(bridge.rach_service.tx_iq_observer == NULL);
    CHECK(cosim_console_try_attach(&console) == 1);
    CHECK(bridge.rach_service.tx_iq_observer ==
          &monitor.tx_iq_observer);

    (void)cobba_rf_monitor_sample(&monitor, 73u);
    CHECK(cobba_rf_monitor_drain(&monitor, &record, 1u, NULL) == 1u);
    CHECK(record.arfcn == 73u);
    {
        GuiCosimProvider provider = cosim_console_provider(&console);
        GuiCosimAction page = {0}, hide = {0}, show = {0}, taken;
        GuiCosimSnapshot snapshot = {0};
        page.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
        strcpy(page.called_number, "12345");
        hide.code = GUI_COSIM_ACTION_PANEL_HIDE;
        show.code = GUI_COSIM_ACTION_PANEL_SHOW;
        provider.action(provider.opaque, &page);
        provider.action(provider.opaque, &hide);
        CHECK(console.attached == 1u); /* Deferred until the parked boundary. */
        cosim_console_apply_actions(&console);
        CHECK(console.enabled == 1u && console.monitor_enabled == 0u);
        CHECK(console.machine == &machine && console.attached == 0u);
        CHECK(monitor.rf == NULL && monitor.tx_iq_ring == NULL);
        CHECK(bridge.rach_service.tx_iq_observer == NULL);
        CHECK(dsp54_port_opaque(old_dsp) == &bridge);
        CHECK(tx_event_monitor_owner(&tx_monitor) == NULL);
        CHECK(tx_event_monitor_enabled(&tx_monitor) == 0);
        CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
        CHECK(cosim_console_take_protocol_action(&console, &taken) == 1);
        CHECK(taken.code == page.code && strcmp(taken.called_number, "12345") == 0);
        cosim_console_set_enabled(&console, 1); /* Hidden refresh stays unsubscribed. */
        CHECK(!console.monitor_enabled && !console.attached && monitor.rf == NULL);
        CHECK(cosim_console_try_attach(&console) == 0);
        provider.action(provider.opaque, &show);
        cosim_console_apply_actions(&console);
        CHECK(console.enabled && console.monitor_enabled && console.attached);
        CHECK(console.machine == &machine && monitor.rf == &machine.cobba_rf);
        CHECK(monitor.tx_iq_ring != NULL && monitor.tx_iq_observer_attached);
        CHECK(bridge.rach_service.tx_iq_observer == &monitor.tx_iq_observer);
        CHECK(dsp54_port_opaque(old_dsp) == &console.binding);
        CHECK(tx_event_monitor_enabled(&tx_monitor));
        puts("RF view: hidden detach, stable machine/actions, refresh and reattach PASS");
    }

    /* c54x_backend_reset() retires the old core token before clearing and
     * rebuilding its bridge envelope.  Refresh the same service aggregate
     * with the recreated core, then use the public console retry seam. */
    cobba_rf_monitor_clear(&monitor);
    (void)cobba_rf_monitor_sample(&monitor, 73u);
    dsp54_rf_monitor_detach(&console.binding);
    memset(&bridge, 0, sizeof bridge);
    bridge.dsp = new_dsp;
    cobba_rf_bind_radio(&bridge.tick_svc.radio, &machine.cobba_rf);
    machine.mad2.dsp_backend = &bridge;
    CHECK(console.binding.dsp == NULL);
    CHECK(monitor.observer_context.observer == NULL);
    CHECK(monitor.observer_context.opaque == NULL);

    CHECK(cosim_console_try_attach(&console) == 1);
    CHECK(console.attached == 1u);
    CHECK(console.binding.dsp == new_dsp);
    CHECK(console.binding.observer == &monitor.observer_context);
    /* The retry must restore the monitor callback that backend reset retired. */
    CHECK(monitor.observer_context.observer != NULL);
    CHECK(monitor.observer_context.opaque == &monitor);
    CHECK(monitor.observer_context.rf == &machine.cobba_rf);
    CHECK(cobba_rf_monitor_drain(&monitor, &record, 1u, NULL) == 1u);
    CHECK(record.arfcn == 73u);

    (void)cobba_rf_monitor_sample(&monitor, 91u);
    CHECK(cobba_rf_monitor_drain(&monitor, &record, 1u, NULL) == 1u);
    CHECK(record.arfcn == 91u);
    /* The recreated C54x observer starts a fresh source sequence.  The
     * important lifecycle guarantee here is that the new P27 event is
     * admitted and drained after rebind, rather than its source ordinal. */
    CHECK(record.sequence == 1u);

    cosim_console_set_enabled(&console, 0);
    CHECK(console.attached == 0u);
    CHECK(monitor.observer_context.observer == NULL);
    CHECK(bridge.rach_service.tx_iq_observer == NULL);
    CHECK(monitor.tx_iq_observer_attached == 0u);
    CHECK(monitor.tx_iq_ring == NULL);
}

static void test_tx_iq_binding_is_opt_in(void)
{
    Dsp54 *dsp = (Dsp54 *)(uintptr_t)0x3001u;

    memset(&tx_iq_binding_bridge, 0, sizeof tx_iq_binding_bridge);
    memset(&tx_iq_binding, 0, sizeof tx_iq_binding);
    stub_port_bridge = NULL;
    setup_direct_rf(&rf_tx_iq_binding_state, 0u);
    cobba_rf_monitor_init(&tx_iq_binding_monitor);
    CHECK(cobba_rf_monitor_attach(&tx_iq_binding_monitor,
                                  &rf_tx_iq_binding_state) == 1);
    CHECK(dsp54_rf_monitor_attach_with_tx_iq(
              &tx_iq_binding_bridge, dsp, &rf_tx_iq_binding_state,
              &tx_iq_binding, &tx_iq_binding_monitor.observer_context,
              NULL, NULL) == 1);
    CHECK(stub_port_bridge == &tx_iq_binding_bridge);
    CHECK(stub_port_opaque == &tx_iq_binding);
    CHECK(tx_iq_binding.tx_iq_observer == NULL);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer == NULL);

    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_binding_monitor, 1) == 1);
    CHECK(dsp54_rf_monitor_attach_with_tx_iq(
              &tx_iq_binding_bridge, dsp, &rf_tx_iq_binding_state,
              &tx_iq_binding, &tx_iq_binding_monitor.observer_context,
              NULL,
              cobba_rf_monitor_tx_iq_observer(&tx_iq_binding_monitor)) == 1);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer ==
          &tx_iq_binding_monitor.tx_iq_observer);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer->observe != NULL);
    CHECK(cobba_rf_monitor_set_tx_iq_observer_attached(
              &tx_iq_binding_monitor, 1) == 1);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_binding_monitor, 0) == 0);
    CHECK(tx_iq_binding_monitor.tx_iq_enabled == 1u);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer ==
          &tx_iq_binding_monitor.tx_iq_observer);
    CHECK(dsp54_rf_monitor_attach_with_tx_iq(
              &tx_iq_binding_bridge, dsp, &rf_tx_iq_binding_state,
              &tx_iq_binding, &tx_iq_binding_monitor.observer_context,
              NULL, NULL) == 1);
    CHECK(cobba_rf_monitor_set_tx_iq_observer_attached(
              &tx_iq_binding_monitor, 0) == 1);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_binding_monitor, 0) == 1);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer == NULL);
    CHECK(tx_iq_binding_monitor.tx_iq_ring == NULL);
    dsp54_rf_monitor_detach(&tx_iq_binding);
    CHECK(tx_iq_binding_bridge.rach_service.tx_iq_observer == NULL);
    CHECK(stub_port_bridge == &tx_iq_binding_bridge);
    CHECK(stub_port_opaque == &tx_iq_binding_bridge);
}

static void test_rf_monitor_reinit_releases_tx_ring(void)
{
    static CobbaRfMonitor monitor;
    CobbaRfTxIqMonitorSnapshot snapshot;

    cobba_rf_monitor_init(&monitor);
    CHECK(monitor.tx_iq_ring == NULL);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&monitor, 1) == 1);
    CHECK(monitor.tx_iq_ring != NULL);
    CHECK(cobba_rf_monitor_dispose(&monitor) == 1);
    CHECK(monitor.tx_iq_ring == NULL);
    CHECK(monitor.observer_context.observer == NULL);
    CHECK(monitor.tx_iq_observer.observe == NULL);

    /* Reinitialization is safe after disposing the previous TX allocation. */
    cobba_rf_monitor_init(&monitor);
    CHECK(monitor.tx_iq_ring == NULL);
    CHECK(cobba_rf_monitor_tx_iq_enabled(&monitor) == 0);
    cobba_rf_monitor_tx_iq_snapshot(&monitor, &snapshot);
    CHECK(snapshot.captured_samples == 0u && snapshot.pending == 0u);
    CHECK(snapshot.next_sequence == 1u);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&monitor, 1) == 1);
    CHECK(monitor.tx_iq_ring != NULL);
    CHECK(cobba_rf_monitor_dispose(&monitor) == 1);
    CHECK(monitor.tx_iq_ring == NULL);
}

static void test_console_monitor_gate(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;

    memset(&machine, 0, sizeof machine);
    setup_direct_rf(&machine.cobba_rf, 0u);
    cobba_rf_monitor_init(&monitor);
    tx_event_monitor_init(&tx_monitor);
    cosim_console_init(&console, &monitor, &tx_monitor);
    setenv("GUICOSIM", "0", 1);
    cosim_console_set_enabled(&console, 1);
    CHECK(console.enabled == 1u && console.monitor_enabled == 0u);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(cosim_console_try_attach(&console) == 0);
    CHECK(console.attached == 0u);
    CHECK(monitor.rf == NULL);
    CHECK(tx_event_monitor_owner(&tx_monitor) == NULL);
    CHECK(tx_event_monitor_enabled(&tx_monitor) == 0);
    CHECK(cobba_rf_monitor_sample(&monitor, 1u) == 0u);
    cosim_console_service(&console);
    CHECK(monitor.read_index == 0u);
    CHECK(tx_event_monitor_pending(&tx_monitor) == 0u);

    setenv("GUICOSIM", "1", 1);
    cosim_console_set_enabled(&console, 1);
    CHECK(console.monitor_enabled == 1u);
    CHECK(tx_event_monitor_enabled(&tx_monitor) == 1);
    /* This fixture has no C54x backend; the gate is exercised by the
     * observer service and TX monitor state, while attach remains a backend
     * integration responsibility. */
    CHECK(cosim_console_try_attach(&console) == 0);
    CHECK(console.attached == 0u);
    CHECK(cobba_rf_monitor_attach(&monitor, &machine.cobba_rf) == 1);
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    CHECK(monitor.read_index == 1u);
    cosim_console_set_enabled(&console, 0);
    setenv("GUICOSIM", "1", 1);
}

static void test_console_snapshot_accounts_rf_evidence(void)
{
    Dct3Machine machine;
    CosimConsole console;
    CobbaRfMonitor monitor;
    TxEventMonitor tx_monitor;
    TxEventMonitorNativeLane lane;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample rx[2];
    GuiCosimTxEvent tx[2];

    memset(&machine, 0, sizeof machine);
    memset(&console, 0, sizeof console);
    memset(&monitor, 0, sizeof monitor);
    memset(&tx_monitor, 0, sizeof tx_monitor);
    memset(&lane, 0, sizeof lane);
    setup_direct_rf(&machine.cobba_rf, 0u);
    machine.cobba_rf.radio.acquisition.fcch_on = 1;
    machine.cobba_rf.radio.acquisition.fcch_len = 592;
    machine.cobba_rf.radio.acquisition.fcch_step = 2;
    machine.cobba_rf.handset.synth_arfcn = 1u;
    machine.cobba_rf.observer.tx_trace_init = 1;
    setenv("GUICOSIM", "1", 1);
    cosim_console_init(&console, &monitor, &tx_monitor);
    cosim_console_set_enabled(&console, 1);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);

    for (unsigned i = 0u; i < 2u; ++i) {
        (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
    }
    lane.generation = 7u;
    lane.config_epoch = 3u;
    lane.start_cycle = 100u;
    lane.active_end_cycle = 200u;
    lane.end_cycle = 300u;
    lane.local_qs = 4u;
    lane.frame_fn = 9u;
    lane.frame_pos = 28u;
    lane.timeslot = 1u;
    lane.lane = 0u;
    lane.word_count = 1u;
    lane.bit_count = 8u;
    lane.words[0] = 0xA55Au;
    CHECK(tx_event_monitor_record_native_lane(&tx_monitor, &lane) == 1);

    provider = cosim_console_provider(&console);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = rx;
    snapshot.rx_iq_capacity = sizeof rx / sizeof rx[0];
    snapshot.tx_events = tx;
    snapshot.tx_event_capacity = sizeof tx / sizeof tx[0];
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_received != 0u);
    CHECK(snapshot.tx_event_count == 1u);
    CHECK(!snapshot.dsp.valid);
    CHECK(console.snapshot_calls == 1u);
    CHECK(console.snapshot_rx_nonzero == 1u);
    CHECK(console.snapshot_rx_iq_nonzero == 1u);
    CHECK(console.snapshot_tx_nonzero == 1u);
    CHECK(console.snapshot_tx_iq_nonzero == 0u);
    CHECK(console.snapshot_dsp_valid == 0u);
    CHECK(console.snapshot_max_rx_received == snapshot.rx_received);
    CHECK(console.snapshot_max_rx_iq_count == snapshot.rx_iq_count);
    CHECK(console.snapshot_max_tx_event_count == snapshot.tx_event_count);
    cosim_console_set_enabled(&console, 0);
}

static void test_console_counter_only_attach(void)
{
    static Dct3Machine machine;
    static Dsp54BridgeCtx bridge;
    static Dsp54StubToken dsp_token;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    Dsp54 *dsp = (Dsp54 *)(void *)&dsp_token;

    memset(&machine, 0, sizeof machine);
    memset(&bridge, 0, sizeof bridge);
    memset(&dsp_token, 0, sizeof dsp_token);
    setup_direct_rf(&machine.cobba_rf, 0u);
    machine.cobba_rf.observer.transport_pattern = 1;
    bridge.dsp = dsp;
    cobba_rf_bind_radio(&bridge.tick_svc.radio, &machine.cobba_rf);
    machine.dsp_composition = DSP_COMPOSITION_C54X;
    machine.mad2.dsp_backend = &bridge;
    setenv("GUICOSIM", "0", 1);
    setenv("DSP54_RF_PRECLOCK_DIRECT_COUNT", "0", 1);
    cosim_console_init(&console, &monitor, &tx_monitor);
    console.preclock_direct_count_enabled = 1u;
    cobba_rf_monitor_preclock_direct_configure(&monitor, 1, 1);
    cosim_console_set_enabled(&console, 1);
    CHECK(console.monitor_enabled == 0u);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(cosim_console_try_attach(&console) == 1);
    CHECK(console.attached == 1u);
    CHECK(stub_port_dsp == dsp);
    CHECK(stub_port_opaque == &console.binding);
    CHECK(dsp54_port_opaque(dsp) == &console.binding);
    CHECK(tx_event_monitor_owner(&tx_monitor) == NULL);
    CHECK(monitor.tx_iq_ring == NULL);
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    CHECK(cobba_rf_monitor_preclock_direct_hits(&monitor) == 1u);
    CHECK(monitor.received == 0u && monitor.write_index == 0u);
    cosim_console_detach(&console);
    setenv("GUICOSIM", "1", 1);
    unsetenv("DSP54_RF_PRECLOCK_DIRECT_COUNT");
}

static void test_console_off_startup_does_not_bind(void)
{
    Dct3Machine machine;
    CosimConsole console;
    CobbaRfMonitor monitor;
    TxEventMonitor tx_monitor;

    memset(&machine, 0, sizeof machine);
    setup_direct_rf(&machine.cobba_rf, 0u);
    setenv("GUICOSIM", "0", 1);
    cosim_console_init(&console, &monitor, &tx_monitor);
    CHECK(console.monitor_enabled == 0u);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(console.machine == &machine);
    CHECK(monitor.rf == NULL);
    CHECK(monitor.observer_context.rf == NULL);
    CHECK(monitor.fifo_counts_valid == 0u);
    CHECK(tx_event_monitor_owner(&tx_monitor) == NULL);
    CHECK(tx_event_monitor_enabled(&tx_monitor) == 0);
    cosim_console_set_enabled(&console, 1);
    CHECK(console.monitor_enabled == 0u);
    CHECK(monitor.rf == NULL);
    CHECK(tx_event_monitor_owner(&tx_monitor) == NULL);
    setenv("GUICOSIM", "1", 1);
}

static void test_console_bind_rolls_back_tx_conflict(void)
{
    Dct3Machine machine;
    CosimConsole console;
    CobbaRfMonitor monitor;
    TxEventMonitor tx_monitor;
    int foreign_owner;

    memset(&machine, 0, sizeof machine);
    setup_direct_rf(&machine.cobba_rf, 0u);
    setenv("GUICOSIM", "1", 1);
    cosim_console_init(&console, &monitor, &tx_monitor);
    cosim_console_set_enabled(&console, 1);
    CHECK(tx_event_monitor_attach(&tx_monitor, &foreign_owner) == 1);
    CHECK(cosim_console_bind_machine(&console, &machine) == 0);
    CHECK(console.machine == NULL);
    CHECK(monitor.rf == NULL);
    CHECK(monitor.observer_context.observer == NULL);
    CHECK(monitor.fifo_counts_valid == 0u);
    CHECK(tx_event_monitor_owner(&tx_monitor) == &foreign_owner);
    tx_event_monitor_detach(&tx_monitor);
    cosim_console_set_enabled(&console, 0);
}

static void test_console_rx_queue_is_durable_and_bounded(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[GUI_COSIM_RX_BATCH_MAX];
    GuiCosimTxEvent tx_events[GUI_COSIM_TX_BATCH_MAX];
    const unsigned pair_count = GUI_COSIM_RX_BATCH_MAX * 2u + 17u;

    memset(&machine, 0, sizeof machine);
    setup_direct_rf(&machine.cobba_rf, 0u);
    machine.cobba_rf.radio.acquisition.fcch_on = 1;
    machine.cobba_rf.radio.acquisition.fcch_len = 592;
    machine.cobba_rf.radio.acquisition.fcch_step = 2;
    machine.cobba_rf.handset.synth_arfcn = 1u;
    machine.cobba_rf.observer.tx_trace_init = 1;
    cobba_rf_monitor_init(&monitor);
    cosim_console_init(&console, &monitor, &tx_monitor);
    cosim_console_set_enabled(&console, 1);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);

    /* Service one component at a time.  The old transient batch lost every
     * pair before a 25 Hz snapshot; the durable queue must retain all pairs. */
    for (unsigned i = 0u; i < pair_count * 2u; ++i) {
        (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
    }
    provider = cosim_console_provider(&console);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    snapshot.tx_events = tx_events;
    snapshot.tx_event_capacity = GUI_COSIM_TX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == GUI_COSIM_RX_BATCH_MAX);
    CHECK(snapshot.rx_gaps != NULL);
    CHECK(samples[0].sequence == 2u);
    CHECK(samples[GUI_COSIM_RX_BATCH_MAX - 1u].sequence ==
          (uint64_t)GUI_COSIM_RX_BATCH_MAX * 2u);
    CHECK(samples[0].source_qs_valid);
    CHECK(samples[0].source_qs == 0u);

    /* A second provider poll drains the next contiguous 4K batch; no
     * producer tick is required between polls. */
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    snapshot.tx_events = tx_events;
    snapshot.tx_event_capacity = GUI_COSIM_TX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == GUI_COSIM_RX_BATCH_MAX);
    CHECK(samples[0].sequence ==
          (uint64_t)GUI_COSIM_RX_BATCH_MAX * 2u + 2u);

    /* At the nominal 541.667 kIQ/s rate, a 40 ms UI interval produces about
     * 21667 pairs.  Eight bounded 4K polls cover that interval without
     * forcing the producer to wait or dropping a queue record. */
    {
        GuiCosimAction clear;
        memset(&clear, 0, sizeof clear);
        clear.code = GUI_COSIM_ACTION_MONITOR_CLEAR;
        provider.action(provider.opaque, &clear);
        cosim_console_apply_actions(&console);
    }
    {
        const unsigned nominal_iq = 21667u;
        uint64_t drained = 0u;
        uint64_t previous_sequence = 0u;

        /* One parked frontend interval can accumulate more than a single
         * scratch batch. A boundary service must collect its whole prefix. */
        for (unsigned i = 0u; i < nominal_iq * 2u; ++i)
            (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
        CHECK(monitor.read_index == monitor.write_index);
        for (unsigned poll = 0u; poll < 8u; ++poll) {
            memset(&snapshot, 0, sizeof snapshot);
            snapshot.rx_iq = samples;
            snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
            snapshot.tx_events = tx_events;
            snapshot.tx_event_capacity = GUI_COSIM_TX_BATCH_MAX;
            CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
            if (snapshot.rx_iq_count) {
                if (previous_sequence)
                    CHECK(samples[0].sequence == previous_sequence + 2u);
                previous_sequence =
                    samples[snapshot.rx_iq_count - 1u].sequence;
                drained += snapshot.rx_iq_count;
            }
        }
        CHECK(drained == nominal_iq);
        CHECK(snapshot.rx_queue_dropped == 0u);
    }

    /* Fill beyond the bounded handoff capacity and verify the loss is
     * explicit.  The source ring is drained each tick, so this counts only
     * console-to-UI queue loss. */
    {
        GuiCosimAction clear;
        memset(&clear, 0, sizeof clear);
        clear.code = GUI_COSIM_ACTION_MONITOR_CLEAR;
        provider.action(provider.opaque, &clear);
        cosim_console_apply_actions(&console);
    }
    for (unsigned i = 0u; i < (COSIM_CONSOLE_RX_QUEUE + 3u) * 2u; ++i) {
        (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
    }
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    snapshot.tx_events = tx_events;
    snapshot.tx_event_capacity = GUI_COSIM_TX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_queue_dropped == 3u);
    CHECK(snapshot.rx_iq_count == GUI_COSIM_RX_BATCH_MAX);
    cosim_console_set_enabled(&console, 0);
}

static void test_console_tx_iq_provider_gate_drain_pause_and_clear(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    uint8_t bits[GSM_RACH_ACTIVE_BITS];
    GsmRadioTxWave wave;
    GsmRadioTxIqBlock metadata;
    GsmRadioTxIqObserver *observer;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimTxIqSample samples[312u];
    uint64_t produced = 0u;

    memset(&machine, 0, sizeof machine);
    setup_direct_rf(&machine.cobba_rf, 0u);
    cobba_rf_monitor_init(&monitor);
    tx_event_monitor_init(&tx_monitor);
    setenv("GUICOSIM", "0", 1);
    cosim_console_init(&console, &monitor, &tx_monitor);
    cosim_console_set_enabled(&console, 1);
    CHECK(cosim_console_bind_machine(&console, &machine) == 1);
    CHECK(monitor.tx_iq_ring == NULL);
    CHECK(console.tx_iq_event_batch == NULL);
    CHECK(console.tx_iq_batch == NULL);
    CHECK(cobba_rf_monitor_tx_iq_observer(&monitor) == NULL);

    provider = cosim_console_provider(&console);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 312u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.abi_version == GUI_COSIM_ABI_VERSION);
    CHECK(snapshot.tx_iq_count == 0u);
    CHECK(snapshot.tx_iq_received == 0u);
    CHECK(snapshot.tx_iq_ring_dropped == 0u);

    setenv("GUICOSIM", "1", 1);
    cosim_console_set_enabled(&console, 1);
    CHECK(console.monitor_enabled == 1u);
    CHECK(monitor.tx_iq_ring != NULL);
    CHECK(console.tx_iq_event_batch != NULL);
    CHECK(console.tx_iq_batch != NULL);
    observer = cobba_rf_monitor_tx_iq_observer(&monitor);
    CHECK(observer != NULL && observer->observe != NULL);

    for (unsigned i = 0u; i < GSM_RACH_ACTIVE_BITS; ++i)
        bits[i] = (uint8_t)(i & 1u);
    CHECK(gsm_radio_tx_wave_build_bits(bits, GSM_RACH_ACTIVE_BITS,
                                       1001u, &wave) == 0);
    metadata = (GsmRadioTxIqBlock){
        1001u, 77u, 42u, 62u, GSM_RACH_ACTIVE_BITS * 4u,
        3u, GSM_RADIO_TX_IQ_SOURCE_P27_RACH, 0xffu
    };
    observer->observe(observer->context, &wave, &metadata);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 4u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.tx_iq_count == 4u);
    CHECK(snapshot.tx_iq_received == 312u);
    CHECK(snapshot.tx_iq_pending == 308u);
    CHECK(snapshot.tx_iq_next_sequence == 313u);
    CHECK(snapshot.tx_iq_active_samples == 176u);
    CHECK(snapshot.tx_iq_guard_samples == 136u);
    CHECK(samples[0].sequence == 1u && samples[0].absolute_qs == 1002u);
    CHECK(samples[0].start_qs == 1001u);
    CHECK(samples[0].frame_fn == 42u && samples[0].arfcn == 62u);
    CHECK(samples[0].timeslot == 3u && samples[0].lane == 0xffu);
    CHECK(samples[0].source == GUI_COSIM_TX_IQ_SOURCE_P27_RACH);
    CHECK(samples[0].source_generation == 77u);
    CHECK(samples[0].status == GUI_COSIM_TX_IQ_STATUS_ACTIVE);

    /* Pause is an explicit emulation control; it does not clear history.
     * The renderer owns its separate local history freeze. */
    {
        GuiCosimAction action;
        memset(&action, 0, sizeof action);
        action.code = GUI_COSIM_ACTION_PAUSE_INSPECT;
        provider.action(provider.opaque, &action);
        cosim_console_apply_actions(&console);
        CHECK(console.paused == 1u);
    }

    /* Polling can drain the remainder without a producer tick. */
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 312u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.tx_iq_count == 308u);
    CHECK(snapshot.tx_iq_pending == 0u);
    CHECK(samples[0].sequence == 5u);
    CHECK(samples[307].sequence == 312u);

    /* Exercise bounded ring overflow and the provider's drop counter. */
    {
        GuiCosimAction action;
        memset(&action, 0, sizeof action);
        action.code = GUI_COSIM_ACTION_MONITOR_CLEAR;
        provider.action(provider.opaque, &action);
        cosim_console_apply_actions(&console);
    }
    for (unsigned i = 0u;
         i < COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY / 312u + 1u; ++i) {
        observer->observe(observer->context, &wave, &metadata);
        produced += 312u;
    }
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 4u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.tx_iq_count == 4u);
    CHECK(snapshot.tx_iq_ring_dropped ==
          produced - COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY);
    CHECK(samples[0].sequence == snapshot.tx_iq_ring_dropped + 1u);
    CHECK(snapshot.tx_iq_pending ==
          COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY - 4u);

    /* Clear resets the visible sample epoch and all provider counters while
     * preserving the opt-in callback for the next producer interval. */
    {
        GuiCosimAction action;
        memset(&action, 0, sizeof action);
        action.code = GUI_COSIM_ACTION_MONITOR_CLEAR;
        provider.action(provider.opaque, &action);
        cosim_console_apply_actions(&console);
    }
    CHECK(console.paused == 1u);
    CHECK(cobba_rf_monitor_tx_iq_observer(&monitor) == observer);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 312u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.tx_iq_count == 0u);
    CHECK(snapshot.tx_iq_received == 0u);
    CHECK(snapshot.tx_iq_pending == 0u);
    CHECK(snapshot.tx_iq_next_sequence == 1u);
    CHECK(snapshot.tx_iq_ring_dropped == 0u);

    observer->observe(observer->context, &wave, &metadata);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.tx_iq = samples;
    snapshot.tx_iq_capacity = 312u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.tx_iq_count == 312u);
    CHECK(samples[0].sequence == 1u);

    cosim_console_detach(&console);
    CHECK(console.tx_iq_event_batch == NULL);
    CHECK(console.tx_iq_batch == NULL);
    CHECK(monitor.tx_iq_ring != NULL);
    cosim_console_set_enabled(&console, 0);
    CHECK(monitor.tx_iq_ring == NULL);
    CHECK(console.tx_iq_event_batch == NULL);
    CHECK(console.tx_iq_batch == NULL);
    CHECK(monitor.tx_iq_observer.observe == NULL);
    setenv("GUICOSIM", "1", 1);
}

static void test_console_status_keeps_sms_roles_separate(void)
{
    static Dct3Machine machine;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    static GsmLivePeer peer;
    CosimConsole console;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample rx[1];
    GuiCosimTxEvent tx[1];

    memset(&machine, 0, sizeof machine);
    cobba_rf_monitor_init(&monitor);
    tx_event_monitor_init(&tx_monitor);
    cosim_console_init(&console, &monitor, &tx_monitor);
    console.enabled = 1u;
    console.machine = &machine;
    console.live_peer = &peer;

    memset(&fake_peer_status, 0, sizeof fake_peer_status);
    fake_peer_status.initialized = 1u;
    fake_peer_status.state = GSM_LIVE_PEER_MO_SMS;
    fake_peer_status.state_name = "MO SMS";
    fake_peer_status.reason_name = "active";
    fake_peer_status.progress_name = "on-air";
    fake_peer_status.mt_call_clear_name = "unavailable";
    memcpy(fake_peer_status.mo_sms_recipient, "+61422222222",
           sizeof "+61422222222");

    provider = cosim_console_provider(&console);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = rx;
    snapshot.rx_iq_capacity = 1u;
    snapshot.tx_events = tx;
    snapshot.tx_event_capacity = 1u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.protocol.sms_sender[0] == '\0');
    CHECK(strcmp(snapshot.protocol.sms_recipient, "+61422222222") == 0);
    memset(&fake_peer_status, 0, sizeof fake_peer_status);
}

static void test_rx_p27_provenance_and_source_gap(void)
{
    CobbaRfState rf;
    CobbaRfMonitor monitor;
    CobbaRfSampleEvent records[2];
    CobbaRfMonitorSnapshot snapshot;
    uint16_t first_value;
    uint16_t second_value;

    setup_direct_rf(&rf, 0u);
    cobba_rf_monitor_init(&monitor);
    CHECK(cobba_rf_monitor_attach(&monitor, &rf) == 1);

    first_value = cobba_rf_monitor_sample(&monitor, 37u);
    rf.radio.nreads += 4u;
    second_value = cobba_rf_monitor_sample(&monitor, 37u);
    CHECK(cobba_rf_monitor_drain(&monitor, records, 2u, &snapshot) == 2u);
    CHECK((uint16_t)records[0].value == first_value);
    CHECK((uint16_t)records[1].value == second_value);
    CHECK(records[0].source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    CHECK(records[0].status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
    CHECK(records[0].status & COBBA_RF_SAMPLE_STATUS_DIRECT);
    CHECK(records[0].source_qs == 0u);
    CHECK(records[0].source_fn == 0u);
    CHECK(records[0].source_pos == 0u);
    CHECK((records[0].status & COBBA_RF_SAMPLE_STATUS_SOURCE_GAP) == 0u);
    CHECK(records[1].source_qs == 4u);
    CHECK(records[1].status & COBBA_RF_SAMPLE_STATUS_SOURCE_GAP);
    CHECK(snapshot.source_gaps == 1u);
    CHECK(snapshot.next_sequence == 3u);
}

static void test_rx_ring_overflow_is_explicit(void)
{
    CobbaRfState rf;
    CobbaRfMonitor monitor;
    CobbaRfSampleEvent records[3];
    CobbaRfMonitorSnapshot snapshot;
    uint64_t total = (uint64_t)COBBA_RF_MONITOR_RING_CAPACITY + 3u;
    uint64_t i;

    /* The diagnostic provider/window/offset fields extend the event ABI by
     * 16 bytes; ordinary physical samples must leave all three zero. */
    CHECK(sizeof(CobbaRfSampleEvent) == 72u);
    setup_direct_rf(&rf, 0u);
    rf.observer.transport_pattern = 1;
    cobba_rf_monitor_init(&monitor);
    cobba_rf_monitor_preclock_direct_configure(&monitor, 1, 0);
    CHECK(cobba_rf_monitor_attach(&monitor, &rf) == 1);
    for (i = 0u; i < total; ++i)
        (void)cobba_rf_monitor_sample(&monitor, 1u);

    CHECK(cobba_rf_monitor_preclock_direct_hits(&monitor) == total);
    cobba_rf_monitor_snapshot(&monitor, &snapshot);
    CHECK(snapshot.received == total);
    CHECK(snapshot.pending == COBBA_RF_MONITOR_RING_CAPACITY);
    CHECK(snapshot.ring_dropped == 3u);
    CHECK(snapshot.oldest_sequence == 4u);
    CHECK(snapshot.next_sequence == total + 1u);
    CHECK(cobba_rf_monitor_drain(&monitor, records, 3u, NULL) == 3u);
    CHECK(records[0].sequence == 4u);
    CHECK(records[1].sequence == 5u);
    CHECK(records[2].sequence == 6u);
    CHECK(records[0].reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT);
    for (i = 0u; i < 3u; ++i) {
        CHECK(records[i].source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
        CHECK(records[i].diagnostic_provider == 0u);
        CHECK(records[i].diagnostic_window == 0u);
        CHECK(records[i].diagnostic_offset == 0u);
    }

    /* The process-lifetime reachability tally survives UI history clearing,
     * and counter-only mode counts without filling the bounded telemetry ring. */
    cobba_rf_monitor_clear(&monitor);
    cobba_rf_monitor_preclock_direct_configure(&monitor, 1, 1);
    for (i = 0u; i < 3u; ++i)
        (void)cobba_rf_monitor_sample(&monitor, 1u);
    CHECK(cobba_rf_monitor_preclock_direct_hits(&monitor) == total + 3u);
    cobba_rf_monitor_snapshot(&monitor, &snapshot);
    CHECK(snapshot.received == 0u);
    CHECK(snapshot.pending == 0u);
}

/* Reporters can write during exit. Drain their pipe before waiting and
 * reject any incomplete capture instead of checking a truncated prefix. */
static int capture_monitor_report(void (*report)(void), char *output, size_t capacity)
{
    int fds[2];
    if (!capacity || pipe(fds) != 0)
        return 0;
    pid_t child = fork();
    if (!child) {
        close(fds[0]);
        if (dup2(fds[1], STDERR_FILENO) < 0)
            _exit(21);
        if (fds[1] != STDERR_FILENO)
            close(fds[1]);
        report();
        exit(0);
    }
    close(fds[1]);
    if (child < 0) {
        close(fds[0]);
        return 0;
    }

    char chunk[4096];
    size_t used = 0;
    int complete = 1;
    for (;;) {
        ssize_t count = read(fds[0], chunk, sizeof chunk);
        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0) {
            if (count < 0)
                complete = 0;
            break;
        }
        if ((size_t)count >= capacity - used)
            complete = 0;
        if (complete) {
            memcpy(output + used, chunk, (size_t)count);
            used += (size_t)count;
        }
    }
    close(fds[0]);
    output[used] = '\0';
    int status = 0;
    pid_t waited;
    do {
        waited = waitpid(child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    return complete && waited == child && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

static void short_report_child(void)
{
    fputs("ok", stderr);
}

static void test_report_capture_capacity(void)
{
    char output[3] = {0};
    CHECK(capture_monitor_report(short_report_child, output, sizeof output));
    CHECK(strcmp(output, "ok") == 0);
    CHECK(!capture_monitor_report(short_report_child, output, sizeof output - 1));
}

static void preclock_report_child_release_monitor(void)
{
    if (setenv("DSP54_RF_PRECLOCK_DIRECT_COUNT", "1", 1) != 0)
        _exit(12);
    CobbaRfMonitor *monitor = calloc(1u, sizeof *monitor);

    if (!monitor)
        _exit(10);
    cobba_rf_monitor_init(monitor);
    if (!cobba_rf_monitor_preclock_direct_counter_init(monitor))
        _exit(11);
    /* The process-exit reporter must use its copied aggregate state. */
    memset(monitor, 0, sizeof *monitor);
    free(monitor);
}

static void test_preclock_report_copies_state_and_reports_zero(void)
{
    char output[1024];

    if (!capture_monitor_report(preclock_report_child_release_monitor, output, sizeof output)) {
        CHECK(0 && "complete monitor report");
        return;
    }
    CHECK(strstr(output,
                 "PRECLOCK_DIRECT_COUNT enabled=1 hits=0") != NULL);
    CHECK(strstr(output,
                 "PRECLOCK_DIRECT_FIRST enabled=1 present=0") != NULL);
}

static void producer_fn_filter_child(void)
{
    CobbaRfMonitor *monitor = calloc(1u, sizeof *monitor);
    CobbaRfProducerDecision event;

    if (!monitor || setenv("DSP54_RF_PRODUCER_OBS", "1", 1) != 0 ||
        setenv("DSP54_RF_PRODUCER_OBS_FN", "0x762", 1) != 0)
        _exit(20);
    cobba_rf_monitor_init(monitor);
    memset(&event, 0, sizeof event);
    event.fn = 0x761u;
    for (unsigned i = 0; i < 257u; ++i)
        monitor->observer_context.producer_observer(
            monitor->observer_context.producer_opaque, &event);
    event.fn = 0x762u;
    monitor->observer_context.producer_observer(
        monitor->observer_context.producer_opaque, &event);
    free(monitor);
}

static void test_producer_fn_filter_precedes_row_cap(void)
{
    char output[131072];
    size_t rows = 0u;
    const char *cursor;

    if (!capture_monitor_report(producer_fn_filter_child, output, sizeof output)) {
        CHECK(0 && "complete monitor report");
        return;
    }
    for (cursor = output; (cursor = strstr(cursor, "PRODUCER-DECISION"));
         cursor += sizeof "PRODUCER-DECISION" - 1u)
        ++rows;
    CHECK(rows == 1u);
    CHECK(strstr(output, "fn=1890") != NULL);
}

static void producer_qs_filter_child(void)
{
    CobbaRfMonitor *monitor = calloc(1u, sizeof *monitor);
    CobbaRfProducerDecision event;

    if (!monitor || setenv("DSP54_RF_PRODUCER_OBS", "1", 1) != 0 ||
        setenv("DSP54_RF_PRODUCER_OBS_QS", "0x9034f1", 1) != 0)
        _exit(24);
    cobba_rf_monitor_init(monitor);
    memset(&event, 0, sizeof event);
    event.source_qs = 9450736u;
    for (unsigned i = 0; i < 257u; ++i)
        monitor->observer_context.producer_observer(
            monitor->observer_context.producer_opaque, &event);
    event.provider = COBBA_RF_PRODUCER_DEDICATED;
    event.hit = 1u;
    event.dedicated_hit = 1u;
    event.source_qs = 9450737u;
    for (event.dedicated_subprovider = COBBA_RF_DEDICATED_FACCH_DL;
         event.dedicated_subprovider <= COBBA_RF_DEDICATED_SDCCH_DL;
         ++event.dedicated_subprovider)
        monitor->observer_context.producer_observer(
            monitor->observer_context.producer_opaque, &event);
    free(monitor);
}

static void test_producer_qs_filter_precedes_row_cap(void)
{
    char output[131072];
    size_t rows = 0u;
    const char *cursor;
    static const char *const dedicated_names[] = {
        "facch_dl", "sacch_dl", "ua", "lu_accept", "release", "disc",
        "sdcch_dl"
    };

    if (!capture_monitor_report(producer_qs_filter_child, output, sizeof output)) {
        CHECK(0 && "complete monitor report");
        return;
    }
    for (cursor = output; (cursor = strstr(cursor, "PRODUCER-DECISION"));
         cursor += sizeof "PRODUCER-DECISION" - 1u)
        ++rows;
    CHECK(rows == sizeof dedicated_names / sizeof dedicated_names[0]);
    CHECK(strstr(output, "source_qs=9450737") != NULL);
    for (size_t i = 0; i < sizeof dedicated_names / sizeof dedicated_names[0];
         ++i) {
        char expected[96];
        snprintf(expected, sizeof expected,
                 "dedicated_subprovider=%s dedicated_hit=1",
                 dedicated_names[i]);
        CHECK(strstr(output, expected) != NULL);
    }
}

static void producer_observer_attach_child(void)
{
    static Dct3Machine machine;
    static Dsp54BridgeCtx bridge;
    static Dsp54StubToken dsp_token;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    Dsp54 *dsp = (Dsp54 *)(void *)&dsp_token;

    if (setenv("GUICOSIM", "0", 1) != 0 ||
        setenv("DSP54_RF_PRODUCER_OBS", "1", 1) != 0)
        _exit(22);
    memset(&machine, 0, sizeof machine);
    memset(&bridge, 0, sizeof bridge);
    memset(&dsp_token, 0, sizeof dsp_token);
    setup_direct_rf(&machine.cobba_rf, 0u);
    bridge.dsp = dsp;
    cobba_rf_bind_radio(&bridge.tick_svc.radio, &machine.cobba_rf);
    machine.dsp_composition = DSP_COMPOSITION_C54X;
    machine.mad2.dsp_backend = &bridge;
    cosim_console_init(&console, &monitor, &tx_monitor);
    if (!cosim_console_producer_observation_enabled(&console) ||
        console.monitor_enabled ||
        !cosim_console_bind_machine(&console, &machine) ||
        !cosim_console_try_attach(&console) ||
        !console.attached || monitor.rf != &machine.cobba_rf ||
        stub_port_opaque != &console.binding ||
        dsp54_port_opaque(dsp) != &console.binding)
        _exit(23);
    cosim_console_detach(&console);
}

static void test_producer_observation_attaches_headless(void)
{
    pid_t child = fork();
    int status = 0;

    if (child < 0) {
        CHECK(0);
        return;
    }
    if (child == 0) {
        producer_observer_attach_child();
        _exit(0);
    }
    CHECK(waitpid(child, &status, 0) == child);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

static void test_console_dsp_snapshot_is_opt_in_and_read_only(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    Dsp54BridgeCtx bridge = {0};
    GuiCosimSnapshot snapshot = {0};
    int dsp_token, other_token;
    memset(&machine, 0, sizeof machine);
    memset(&console, 0, sizeof console);
    console.enabled = 1;
    console.machine = &machine;
    machine.mad2.dsp_backend = &bridge;
    bridge.dsp = (Dsp54 *)&dsp_token;
    console.binding.bridge = &bridge;
    console.binding.dsp = bridge.dsp;
    console.attached = 1;
    GuiCosimProvider provider = cosim_console_provider(&console);
    unsigned before = dsp_status_reads;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.dsp.valid && dsp_status_reads == before);
    console.monitor_enabled = 1;
    machine.dsp_composition = DSP_COMPOSITION_HLE;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.dsp.valid && dsp_status_reads == before);

    machine.dsp_composition = DSP_COMPOSITION_C54X;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.dsp.valid && dsp_status_reads == before + 1);
    CHECK(snapshot.dsp.pc == 0x1234 && snapshot.dsp.xpc == 2);
    CHECK(snapshot.dsp.sp == 0x2345 && snapshot.dsp.ifr == 4);
    CHECK(snapshot.dsp.imr == 7 && snapshot.dsp.st1 == 0x800);
    CHECK(snapshot.dsp.idle && snapshot.dsp.pmst == 0xffc0);
    CHECK(!snapshot.codec_mic_open);

    bridge.dsp_run = 1;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.codec_mic_open);
    stub_serial_rx_enabled = 1;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.codec_mic_open);

    bridge.selected_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    bridge.cobba_regs.reg[8] = 0x060a;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.dsp.valid && !snapshot.codec_mic_open);
    bridge.cobba_regs.reg[8] = 0x060b;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.dsp.valid && snapshot.codec_mic_open);
    stub_serial_rx_enabled = 0;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.dsp.valid && snapshot.codec_mic_open);
    stub_connector = DCT3_AUDIO_CONNECTOR_NHM5_JANETTE;
    bridge.cobba_regs.reg[8] = 0x626;
    bridge.cobba_regs.reg[9] = 0x207;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.codec_mic_open);
    bridge.cobba_regs.reg[9] = 0xed4;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.codec_mic_open);
    stub_connector = DCT3_AUDIO_CONNECTOR_UNMODELED;
    bridge.dsp_run = 0;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(snapshot.dsp.valid && !snapshot.codec_mic_open);
    unsigned after = dsp_status_reads;

    bridge.dsp = (Dsp54 *)&other_token;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.dsp.valid && !snapshot.codec_mic_open && dsp_status_reads == after);
    console.attached = 0;
    CHECK(provider.snapshot(provider.opaque, &snapshot));
    CHECK(!snapshot.dsp.valid && !snapshot.codec_mic_open && dsp_status_reads == after);
    stub_serial_rx_enabled = 0;
}

int main(void)
{
    setenv("GUICOSIM", "1", 1);
    test_report_capture_capacity();
    test_producer_observation_attaches_headless();
    test_producer_fn_filter_precedes_row_cap();
    test_producer_qs_filter_precedes_row_cap();
    test_console_dsp_snapshot_is_opt_in_and_read_only();
    test_p27_release_wrapper_gate();
    test_rx_observer_keeps_output_parity();
    test_fcch_lane_is_generator_owned();
    test_rx_machine_rings_are_independent();
    test_rx_detach_rebind_is_safe();
    test_console_rebinds_after_c54x_reset();
    test_tx_iq_binding_is_opt_in();
    test_rf_monitor_reinit_releases_tx_ring();
    test_console_monitor_gate();
    test_console_snapshot_accounts_rf_evidence();
    test_console_counter_only_attach();
    test_console_off_startup_does_not_bind();
    test_console_bind_rolls_back_tx_conflict();
    test_console_rx_queue_is_durable_and_bounded();
    failures += test_cosim_rf_rx_gaps();
    test_console_tx_iq_provider_gate_drain_pause_and_clear();
    test_console_status_keeps_sms_roles_separate();
    test_rx_p27_provenance_and_source_gap();
    test_rx_ring_overflow_is_explicit();
    test_preclock_report_copies_state_and_reports_zero();
    test_tx_event_monitor_labels_and_timing();
    test_tx_ring_overflow_accounting();
    test_tx_iq_monitor_off_timing_guard_and_bound();
    test_tx_iq_p27_decode_failure_is_visible_without_feedback();
    test_tx_iq_p39_decode_failure_is_visible_without_feedback();
    unsetenv("GUICOSIM");
    if (failures) {
        fprintf(stderr, "%d co-sim RF monitor checks failed\n", failures);
        return 1;
    }
    puts("co-sim RF monitor tests: ok");
    return 0;
}
