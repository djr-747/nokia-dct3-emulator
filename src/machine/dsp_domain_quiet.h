#ifndef DCT3_MACHINE_DSP_DOMAIN_QUIET_H
#define DCT3_MACHINE_DSP_DOMAIN_QUIET_H

/* Private implementation included by dsp_domain.c after its grant helpers. */

#if DCT3_HAS_C54X
/* Materialize only stamps already issued under exclusive ownership. If the
 * bridge declines the combined debit, replay at every captured grant time. */
static void domain_flush_quiet(DspDomainRun *run)
{
    const uint64_t end = run->quiet_seq;
    const uint64_t rtc = run->grant_rtc[end & DSP_DOMAIN_GRANT_MASK];
    DspTickServices *svc = &run->services_base;
    run->quiet_seq = 0;
    run->quiet_until = 0;
    run->exec_seq = end;
    svc->clock.rtc_mono = rtc;
    svc->clock.dsp_steps = run->frontier_base + end - 1u;
    if (c54x_native_quiet_apply(run->ctx, svc)) {
        const uint64_t completed = run->frontier_base + end;
        run->mach->mad2.dsp_steps = completed;
        __atomic_store_n(&run->frontier_rtc, rtc, __ATOMIC_RELEASE);
        __atomic_store_n(&run->frontier, completed, __ATOMIC_RELEASE);
    } else {
        DspDomain dom = {run->mach, run->ctx};
        for (uint64_t seq = run->issue_published + 1u; seq <= end; ++seq) {
            run->exec_seq = seq;
            svc->clock.rtc_mono = run->grant_rtc[seq & DSP_DOMAIN_GRANT_MASK];
            svc->clock.dsp_steps = run->frontier_base + seq - 1u;
            dsp_domain_execute_with_services(&dom, run, svc);
        }
    }
    run->issue_published = end;
}

/* Keep the tail's published stamp as an exclusive input fence. New
 * MCU submissions use the live RTC, which is at or past that stamp.
 * They may tie the stamp, so its grant must take the ordinary path. */
static uint64_t domain_worker_quiet_prefix(DspDomainRun *run, uint64_t count)
{
    if (count < 9u || !run->services_valid || !run->quiet_ready ||
        !*run->quiet_ready || run->after_tick_service || run->sync_observer ||
        run->codec_playback_publish || run->codec_playback_commit ||
        run->mach->native_d2m.poll_enabled || wprobe_on() ||
        run->input_overflow || dsp_transport_count(&run->to_worker) ||
        dsp_transport_count(run->upload_writes))
        return 0;

    const uint64_t base = run->exec_seq;
    const uint64_t fence = run->grant_rtc[(base + count) & DSP_DOMAIN_GRANT_MASK];
    const uint64_t first = run->grant_rtc[(base + 1u) & DSP_DOMAIN_GRANT_MASK];
    const uint64_t until = c54x_native_quiet_until(run->ctx, &run->services_base, first);
    if (until <= first || fence <= first)
        return 0;
    const uint64_t limit = until < fence ? until : fence;
    uint64_t span = count - 1u;
    while (span >= 8u &&
           run->grant_rtc[(base + span) & DSP_DOMAIN_GRANT_MASK] >= limit)
        --span;
    if (span < 8u)
        return 0;
    const uint64_t seq = base + span;
    const uint64_t rtc = run->grant_rtc[seq & DSP_DOMAIN_GRANT_MASK];
    if (!run->quiet_offer(run->service_opaque, rtc))
        return 0;

    DspTickServices *svc = &run->services_base;
    svc->clock.rtc_mono = rtc;
    svc->clock.dsp_steps = run->frontier_base + seq - 1u;
    if (!c54x_native_quiet_apply(run->ctx, svc))
        return 0;
    run->exec_seq = seq;
    const uint64_t completed = run->frontier_base + seq;
    run->mach->mad2.dsp_steps = completed;
    __atomic_store_n(&run->frontier_rtc, rtc, __ATOMIC_RELEASE);
    __atomic_store_n(&run->frontier, completed, __ATOMIC_RELEASE);
    return span;
}

/* Leave space for the next issue before handing its stamp to the issuer.
 * Even readers between issue and interrupt admission see the configured cap. */
static void domain_limit_quiet_window(DspDomainRun *run)
{
    uint64_t count = run->issued - run->issue_published;
    if (count >= thread_window() || count >= DSP_DOMAIN_GRANT_CAP / 2u)
        domain_flush_quiet(run);
}

static bool domain_defer_quiet(DspDomainRun *run)
{
    const uint64_t now = run->issuer_stamp;
    if (!run->quiet_ready) return false;
    if (run->quiet_seq &&
        (now < run->grant_rtc[run->quiet_seq & DSP_DOMAIN_GRANT_MASK] ||
         now >= run->quiet_until ||
         !run->still_quiet(run->service_opaque, now)))
        domain_flush_quiet(run);
    if (!run->quiet_seq) {
        if (!*run->quiet_ready || now < run->quiet_retry_at ||
            run->after_tick_service || run->sync_observer ||
            run->codec_playback_publish || run->codec_playback_commit ||
            run->mach->native_d2m.poll_enabled || wprobe_on() ||
            run->input_overflow || dsp_transport_count(&run->to_worker) ||
            dsp_transport_count(run->upload_writes) || now > UINT64_MAX - 192u)
            return false;
        /* A failed quiet offer can retry after a few native grants. */
        run->quiet_retry_at = now + 24u;
        uint64_t through = c54x_native_quiet_until(run->ctx, &run->services_base, now);
        if (through <= now + 16u)
            return false;
        if (!run->quiet_offer(run->service_opaque, through)) return false;
        run->quiet_until = through;
    }
    run->grant_rtc[run->issued & DSP_DOMAIN_GRANT_MASK] = now;
    run->quiet_seq = run->issued;
    return true;
}
#endif

void dsp_domain_materialize(Dct3Machine *mach)
{
#if DCT3_HAS_C54X
    DspDomainRun *run = mach ? mach->domain_rt : NULL;
    if (run && run->quiet_seq) domain_flush_quiet(run);
#else
    (void)mach;
#endif
}

int dsp_domain_set_quiet_service(Dct3Machine *mach, DspDomainServiceFn service,
                                 const bool *ready,
                                 DspDomainQuietServiceFn offer,
                                 DspDomainQuietServiceFn still_quiet)
{
    DspDomainRun *run = mach ? mach->domain_rt : NULL;
    if (!run || !service || run->service != service ||
        !!ready != !!offer || !!ready != !!still_quiet)
        return 0;
    dsp_domain_materialize(mach);
    run->quiet_ready = ready;
    run->quiet_offer = offer;
    run->still_quiet = still_quiet;
    return 1;
}

int dsp_domain_prepare_restore(Dct3Machine *mach, uint64_t restored_rtc)
{
    DspDomainRun *run = mach ? mach->domain_rt : NULL;
    if (!run || !run->worker) return 0;
    if (dsp_domain_sync_reason(mach, DSP_SYNC_SNAPSHOT) != 0) return -1;
    dsp_domain_worker_destroy(run->worker);
    run->worker = NULL;
    dsp_transport_init(&run->to_worker);
    run->input_overflow = 0;
    run->codec_playback_frontier = restored_rtc;
    /* The frontend re-certifies readiness after restoring its service data. */
    run->quiet_ready = NULL;
    run->quiet_retry_at = 0;
    run->quiet_offer = NULL;
    run->still_quiet = NULL;
    return 0;
}

#if DCT3_HAS_C54X
static inline void domain_run_issuer_grant(DspDomainRun *run, uint64_t rtc)
{
    DspDomain dom = {run->mach, run->ctx};
    run->exec_seq = run->issued;
    run->services_base.clock.rtc_mono = rtc;
    run->services_base.clock.dsp_steps = run->frontier_base + run->exec_seq - 1u;
    dsp_domain_execute_with_services(&dom, run, &run->services_base);
    domain_playback_commit(run);
    run->issue_published = run->issued;
}
#endif

/* A dependency can run the unpublished suffix on the MCU thread once
 * the worker has completed its prefix. Keep the captured grant times
 * and the same visibility boundary in either case. */
static int domain_run_unpublished(DspDomainRun *run)
{
    if (!run->services_valid || run->issued == run->issue_published)
        return 0;
#if DCT3_HAS_C54X
    if (run->issuer_owns) {
        if (run->quiet_seq) {
            domain_flush_quiet(run);
            if (run->issued == run->issue_published) return 1;
        }
        domain_run_issuer_grant(run, run->issuer_stamp);
        return 1;
    }
    if (run->issuer_enabled && !run->sync_observer &&
        run->issued == run->issue_published + 1u &&
        dsp_domain_worker_claim_issuer(run->worker, run->issue_published)) {
        run->issuer_owns = 1;
        domain_run_issuer_grant(run,
            run->grant_rtc[run->issued & DSP_DOMAIN_GRANT_MASK]);
        return 1;
    }
#endif
    if (!dsp_domain_worker_run_unpublished(run->worker, run->issued))
        return 0;
    run->issue_published = run->issued;
    return 1;
}

#if DCT3_HAS_C54X
static inline bool domain_wait_can_issue(const Dct3Machine *mach,
                                         const DspDomainRun *run, bool allow_fiq)
{
    return allow_fiq && !(mach->mad2.intctrl_gate &&
           ctsi_fiq_blocked(mach->mad2.int_ctrl, mach->mad2.fiq_enable_steps)) &&
           !((mach->mad2.fiq_pending | mach->mad2.fiq_mask) & 1u) &&
           run && run->issuer_owns && !run->request_pending &&
           run->ctx == mach->mad2.dsp_backend && run->services_valid &&
           (run->issued == run->issue_published || run->issued == run->quiet_seq);
}

static inline bool domain_wait_has_output(const DspDomainRun *run)
{
    return run->edge_overflow || dsp_transport_count(&run->to_main) ||
           run->codec_overflow || (run->codec_consumer && run->codec_head != run->codec_tail);
}

/* The inline owner has no outstanding grants. Consume a proved idle
 * interval immediately. The caller owns the MCU deadline and retires
 * exactly the same instruction count when this succeeds. */
static unsigned domain_inline_wait_span(Dct3Machine *mach, DspDomainRun *run,
                                         bool allow_fiq, bool allow_irq,
                                         unsigned period, unsigned count, unsigned limit)
{
    const uint64_t now = mach->mad2.rtc_mono;
    if (run->threaded || run->request_pending || run->issuer_owns ||
        !run->quiet_ready || !run->quiet_offer ||
        !*run->quiet_ready || !period || !allow_fiq || limit < 2u ||
        now < run->quiet_retry_at || now > UINT64_MAX - 192u ||
        run->ctx != mach->mad2.dsp_backend || run->after_tick_service ||
        run->sync_observer || run->codec_playback_publish || run->codec_playback_commit ||
        mach->native_d2m.poll_enabled || wprobe_on() || domain_wait_has_output(run) ||
        run->input_overflow || dsp_transport_count(&run->to_worker) ||
        (run->upload_writes && dsp_transport_count(run->upload_writes)))
        return 0;

    run->quiet_retry_at = now + 24u;
    DspTickServices svc = machine_dsp_tick_services(mach);
    const uint64_t until = c54x_native_quiet_until(run->ctx, &svc, now);
    if (until <= now)
        return 0;
    const uint64_t available = (until - now - 1u) / period;
    const unsigned repeats = available < limit ? (unsigned)available : limit;
    if (repeats < 2u)
        return 0;
    int fiq, irq;
    mad2_preempt_poll(&mach->mad2, &fiq, &irq);
    if (fiq >= 0 || (allow_irq && irq >= 0))
        return 0;
    svc.clock.rtc_mono = now + (uint64_t)period * repeats;
    svc.clock.dsp_steps += (uint64_t)repeats * count - 1u;
    if (!run->quiet_offer(run->service_opaque, svc.clock.rtc_mono) ||
        !c54x_native_quiet_apply(run->ctx, &svc))
        return 0;
    mach->mad2.dsp_steps = svc.clock.dsp_steps + 1u;
    return repeats;
}

unsigned dsp_domain_wait_quiet_span(Dct3Machine *mach, bool allow_fiq, bool allow_irq,
                                    const uint8_t *offsets, unsigned count, unsigned limit)
{
    if (mach->mad2.fiq_enable_steps) return 0;
    DspDomainRun *run = mach->domain_rt;
    if (run && !run->worker && count && limit)
        return domain_inline_wait_span(mach, run, allow_fiq, allow_irq,
                                       offsets[count - 1u], count, limit);
    if (!run || !run->quiet_seq || !count || !limit || run->issued != run->quiet_seq ||
        !domain_wait_can_issue(mach, run, allow_fiq) || domain_wait_has_output(run))
        return 0;
    const uint64_t now = mach->mad2.rtc_mono;
    const unsigned period = offsets[count - 1u];
    const uint64_t pending = run->issued - run->issue_published;
    unsigned cap = thread_window();
    if (cap > DSP_DOMAIN_GRANT_CAP / 2u)
        cap = DSP_DOMAIN_GRANT_CAP / 2u;
    if (!period || pending >= cap || now >= run->quiet_until ||
        run->grant_rtc[run->quiet_seq & DSP_DOMAIN_GRANT_MASK] > now)
        return 0;

    unsigned repeats = (unsigned)(cap - pending) / count;
    if (repeats > limit)
        repeats = limit;
    uint64_t time_repeats = (run->quiet_until - now - 1u) / period;
    if (repeats > time_repeats)
        repeats = (unsigned)time_repeats;
    if (!repeats)
        return 0;
    if (!run->still_quiet(run->service_opaque, now + (uint64_t)period * repeats)) {
        if (repeats == 1u || !run->still_quiet(run->service_opaque, now + period))
            return 0;
        repeats = 1u;
    }

    int fiq, irq;
    mad2_preempt_poll(&mach->mad2, &fiq, &irq);
    if (fiq >= 0 || (allow_irq && irq >= 0))
        return 0;

    /* No edge, playback, or service is delivered inside the certified
     * window. Preserve every original stamp for the normal quiet flush. */
    uint64_t seq = run->issued;
    uint64_t rtc = now;
    for (unsigned turn = 0; turn < repeats; ++turn) {
        for (unsigned i = 0; i < count; ++i)
            run->grant_rtc[++seq & DSP_DOMAIN_GRANT_MASK] = rtc + offsets[i];
        rtc += period;
    }
    run->issued = run->quiet_seq = seq;
    run->issuer_stamp = rtc;
    return repeats;
}

/* Bounded wait-loop grant path. The regular path owns any case
 * outside the admitted already-retained issuer with a live FIQ0 source. */
bool dsp_domain_wait_issue(Dct3Machine *mach, bool allow_fiq)
{
    DspDomainRun *run = mach->domain_rt;
    if (!domain_wait_can_issue(mach, run, allow_fiq))
        goto ordinary;
    if (run->quiet_seq)
        domain_limit_quiet_window(run);
    /* A quiet fallback can emit output before this new grant. The initial
     * drain owns that output and may change interrupt admission. */
    if (domain_wait_has_output(run))
        goto ordinary;
    run->issuer_stamp = mach->mad2.rtc_mono;
    ++run->issued;
    return true;

ordinary:
    {
        DspDomain dom = {mach, mach->mad2.dsp_backend};
        if (run && !run->worker && !run->threaded && !run->request_pending &&
            !run->issuer_owns && run->ctx == dom.backend_ctx)
            dsp_domain_tick_inline(&dom);
        else
            dsp_domain_tick(&dom);
        return false;
    }
}

bool dsp_domain_wait_poll(Dct3Machine *mach, int *fiq, int *irq)
{
    DspDomainRun *run = mach->domain_rt;
    if (!domain_defer_quiet(run))
        domain_run_issuer_grant(run, run->issuer_stamp);
    bool edge = run->edge_overflow || dsp_transport_count(&run->to_main) != 0u;
    if (edge) {
        DspDomain dom = {mach, run->ctx};
        domain_drain_edges(&dom, run);
    }
    if (run->codec_overflow ||
        (run->codec_consumer && run->codec_head != run->codec_tail))
        domain_drain_codec_pcm(run);
    mad2_preempt_poll(&mach->mad2, fiq, irq);
    return edge;
}
#endif

#endif
