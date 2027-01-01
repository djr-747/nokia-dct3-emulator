/* Native local peer and optional Internet handset link. */
#include "boot_trace_link.h"
#include "boot_trace_scenarios.h"
#include "cosim_console.h"
#include "harness/scenarios/gsm_live_peer_machine.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

/* The scan list is needed before the DSP attaches on a cold boot. */
bool boot_trace_install_scan_cell(BootTraceRun *run)
{
    const BootTraceCell *cell = &run->cell;
    if (!cell->scan_arfcn && !cell->scan_plmn)
        return true;
    if (machine_install_scan_cell(&run->h.mach, cell->scan_arfcn, cell->scan_plmn))
        return true;
    provenance_err("[rf] invalid secondary BTS carrier or PLMN\n");
    return false;
}

static bool boot_trace_has_native_dsp(const BootTraceRun *run)
{
    return run->h.mach.dsp_composition == DSP_COMPOSITION_C54X ||
           run->h.mach.dsp_composition == DSP_COMPOSITION_EVENT;
}

/* The machine rebuild clears the virtual cell. Restore only its inputs,
 * leaving the new radio and registration session in their reset state. */
bool boot_trace_bind_cell(BootTraceRun *run)
{
    if (!boot_trace_has_native_dsp(run))
        return true;
    /* The phone has restarted, but its RF environment has not. Earlier
     * changes have already left the event queue. Apply them in order to
     * the fresh carrier list without rewinding the script or the radio. */
    if (run->h.mach.mad2.reset_ctrl == MAD2_RESET_SOFTWARE) {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
        for (size_t i = 0; i < run->rf_cell_dbm_next; ++i) {
            const BootTraceRfCellDbmChange *change = &run->rf_cell_dbm_changes[i];
            if (!cobba_rf_cell_dbm_set(&owner, change->arfcn, change->dbm)) {
                provenance_err("[rf] missing carrier %u after restart\n", (unsigned)change->arfcn);
                return false;
            }
        }
    }
    gsm_mm_build_information(run->h.mach.cobba_rf.bts.registration_time_info,
                             &run->cell.time);
    if (!run->cell.cipher)
        return true;
    uint8_t challenge[16];
    const char *fixture = run->cell.replay_input;
    FILE *entropy = fopen(fixture ? fixture : "/dev/urandom", "rb");
    if (!entropy) {
        provenance_err("[gsm-cipher] could not open RAND input\n");
        return false;
    }
    const size_t got = fread(challenge, 1, sizeof challenge, entropy);
    const bool exact = !fixture || (fgetc(entropy) == EOF && !ferror(entropy));
    fclose(entropy);
    if (got != sizeof challenge || !exact) {
        provenance_err("[gsm-cipher] RAND input must supply exactly 16 bytes for replay\n");
        return false;
    }
    gsm_live_peer_test_auth(&run->h.mach.cobba_rf.bts.registration_auth, challenge);
    provenance_out("[gsm-cipher] A5/1 registration enabled\n");
    return true;
}

bool boot_trace_init_cell(BootTraceRun *run, const BootTraceConfig *cfg)
{
    const char *mode = cfg->gsm_bts_time;
    GsmMmNetworkTime network_time = {.year2 = 1, .month = 1, .day = 1};

    if (mode && strcmp(mode, "fixed") != 0 && strcmp(mode, "host") != 0) {
        provenance_err("[gsm-time] expected fixed or host\n");
        return false;
    }
    if (boot_trace_has_native_dsp(run) && mode && !strcmp(mode, "host")) {
        time_t now = time(NULL);
        struct tm utc;
#ifdef _WIN32
        int have_utc = now != (time_t)-1 && gmtime_s(&utc, &now) == 0;
#else
        int have_utc = now != (time_t)-1 && gmtime_r(&now, &utc) != NULL;
#endif
        if (!have_utc) {
            provenance_err("[gsm-time] unable to sample host UTC\n");
            return false;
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
    const char *cipher = cfg->gsm_bts_cipher;
    const bool enabled = cipher && strcmp(cipher, "A5/0") != 0;
    if (enabled && (strcmp(cipher, "A5/1") != 0 || !boot_trace_has_native_dsp(run))) {
        provenance_err("[gsm-cipher] A5/1 requires a cipher-capable native DSP backend\n");
        return false;
    }
    run->cell.time = network_time;
    run->cell.replay_input = cfg->replay_bts_rand;
    run->cell.cipher = enabled;
    return boot_trace_bind_cell(run);
}

#ifndef DCT3_RELEASE
#include "gsm_link_bootstrap.h"
#include "harness/scenarios/gsm_live_peer_link.h"

#include <stdlib.h>

/* Normal completion joins the worker while the run is alive. The exit
 * callback covers an early exit() inside the driver. Register it only
 * once, even if GUI power cycles create several successive workers. */
static BootTraceRun *active_link;

static void stop_active_link(void)
{
    if (active_link)
        boot_trace_link_suspend(active_link);
}

void boot_trace_link_suspend(BootTraceRun *run)
{
    if (!run || !run->link_worker_up) return;
    if (run == active_link) active_link = NULL;
    GsmLinkWorker *worker = &run->link_worker;
    GsmLinkEndpoint *endpoint = &run->gsm_live_peer.link_endpoint;
    /* The worker owns its counters until the join. */
    gsm_link_worker_stop(worker);
    const GsmLinkAgentCounters *c = gsm_link_worker_counters(worker);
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
                   gsm_link_dl_requests(endpoint),
                   gsm_link_dl_consumed(endpoint),
                   gsm_link_dl_stale(endpoint),
                   gsm_link_dl_depth(endpoint),
                   gsm_link_dl_dropped(endpoint));
    gsm_link_worker_shutdown(worker);
    run->link_worker_up = 0;
    run->link_reg_state = 0;
    run->link_machine_epoch = 0;
}

void boot_trace_link_finish(BootTraceRun *run)
{
    if (run->gsm_live_peer_initialized) boot_link_sms_report(&run->gsm_live_peer);
    boot_trace_link_suspend(run);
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
    const char *error = NULL;
    if (!run || !run->gsm_live_peer_initialized || run->link_worker_up) return;
    int enabled = boot_link_configure(&g_boot_trace_config, &cfg, &error);
    if (enabled <= 0) {
        if (enabled < 0) provenance_err("[gsm-link] %s\n", error);
        return;
    }
    /* Bind (and reset) the endpoint BEFORE starting the worker: the
     * reset requires quiescence, and the pump thread starts touching
     * the queues on launch. */
    gsm_live_peer_link_bind(&run->gsm_live_peer, 1);
    if (!boot_link_bind_sms(&run->gsm_live_peer, &cfg, &error)) {
        provenance_err("[gsm-link] %s\n", error);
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
            gsm_link_sms_port_bind(&run->gsm_live_peer.link_endpoint.sms, 0u, NULL);
            return;
        }
    }
    /* The agent holds REGISTER until the peer owner observes LU accept
     * at its control boundary. */
    run->link_reg_state = 0;
    run->link_machine_epoch = cfg.machine_epoch;
    run->link_worker_up = 1;
    static bool registered;
    if (!registered) registered = atexit(stop_active_link) == 0;
    if (registered) active_link = run;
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
    provenance_out("[gsm-link] enabled to %s:%u as %s sms=%d\n", cfg.quic.host,
                   (unsigned)cfg.quic.port, cfg.device_id, !!cfg.sms_storage.database_path);
}

/* The worker performs transport I/O. Only the peer owner drains
 * arrivals and publishes changes in registration readiness. */
void boot_trace_link_drain(BootTraceRun *run)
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

static bool boot_trace_init_local_peer(BootTraceRun *run, const char *phase)
{
    if (!gsm_live_peer_configure_machine(
            &run->gsm_live_peer_cfg, &run->gsm_live_peer_ports, &run->h.mach,
            run->gsm_live_peer_imsi, sizeof run->gsm_live_peer_imsi,
            run->gsm_live_peer_smsc, sizeof run->gsm_live_peer_smsc)) {
        provenance_err("[gsm-live-peer] host fixture/port setup failed\n");
        return false;
    }
    run->gsm_live_peer_initialized =
        gsm_live_peer_init(&run->gsm_live_peer, &run->gsm_live_peer_cfg);
    if (!run->gsm_live_peer_initialized) {
        provenance_err("[gsm-live-peer] %s rejected: %s\n", phase,
                       gsm_live_peer_reason_name(run->gsm_live_peer.reason));
        return false;
    }
    return true;
}

/* The new BTS starts its event counters from zero. Retire sequence
 * floors and bearer state together, before it publishes its first event.
 * Keep the script cursor and selected audio source across the reset. */
bool boot_trace_peer_restart(BootTraceRun *run)
{
    if (!run->gsm_live_peer_initialized) return true;
#ifndef DCT3_RELEASE
    /* A running link worker owns its endpoint and its queues. */
    if (run->link_worker_up)
        return gsm_live_peer_rebind_audio(&run->gsm_live_peer);
#endif
    const GsmLivePeerAudioMode mode = run->gsm_live_peer.audio_mode;
    const GsmLiveServices ss = run->gsm_live_peer.ss;
    if (!boot_trace_init_local_peer(run, "machine restart") ||
        !gsm_live_peer_set_audio_mode(&run->gsm_live_peer, mode))
        return false;
    run->gsm_live_peer.ss = ss;
    boot_trace_live_peer_bind_owner(run, false);
    return true;
}

bool boot_trace_peer_connect(BootTraceRun *run, CosimConsole *console,
                             bool restored, const char *phase)
{
    if (!run->gsm_live_peer_enabled) return true;
    if (!restored && !boot_trace_init_local_peer(run, phase))
        return false;
    cosim_console_bind_live_peer(console, &run->gsm_live_peer);
#ifndef DCT3_RELEASE
    if (!restored) boot_trace_link_init(run);
#endif
    boot_trace_live_peer_bind_owner(run, restored);
    return true;
}
