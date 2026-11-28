typedef struct SyncObserverProbe {
    pthread_t owner;
    DspSyncEvent events[256];
    unsigned count, bad;
} SyncObserverProbe;

static void sync_observation(void *opaque, const DspSyncEvent *event)
{
    SyncObserverProbe *p = opaque;
    if (!pthread_equal(p->owner, pthread_self()) || p->count >= 256u) {
        p->bad = 1u;
        return;
    }
    p->events[p->count++] = *event;
    if (event->result || (event->had_worker && event->wait.target > event->issued))
        p->bad = 1u;
}

static void test_sync_observer(Dct3Machine *mach, DspDomain *dom)
{
    SyncObserverProbe p = {0};
    p.owner = pthread_self();
    CHECK(dsp_domain_set_sync_observer(mach, sync_observation, &p));
    for (unsigned n = 0; n < 39u; ++n) {
        mach->mad2.rtc_mono += 7u + n % 5u;
        dsp_domain_tick(dom);
    }
    CHECK(dsp_domain_sync_access(mach, DSP_SYNC_BUS_READ, mach->mad2.fw.dsp_mbox0, 2u) == 0);
    CHECK(p.count && !p.bad);
    const DspSyncEvent *last = &p.events[p.count - 1u];
    CHECK(last->reason == DSP_SYNC_BUS_READ && last->has_access);
    CHECK(last->address == mach->mad2.fw.dsp_mbox0 && last->access_size == 2u);
    CHECK(last->had_worker && last->wait.target == last->issued);
    CHECK(dsp_domain_sync_reason(mach, DSP_SYNC_GUI_PRESENTATION) == 0);
    last = &p.events[p.count - 1u];
    CHECK(last->reason == DSP_SYNC_GUI_PRESENTATION && !last->has_access);
    CHECK(last->wait.ready_at_entry && !last->wait.spin_polls && !last->wait.condition_waits);
    /* Registration/clear must retain unpublished-tail completion and causality. */
    mach->mad2.rtc_mono += 19u;
    dsp_domain_tick(dom);
    CHECK(dsp_domain_set_sync_observer(mach, sync_observation, &p));
    last = &p.events[p.count - 1u];
    CHECK(last->reason == DSP_SYNC_SERVICE_CONFIGURATION);
    CHECK(dsp_domain_request_threaded(mach, 0));
    mach->mad2.rtc_mono += 23u;
    dsp_domain_tick(dom);
    CHECK(dsp_domain_sync_reason(mach, DSP_SYNC_SNAPSHOT) == 0);
    last = &p.events[p.count - 1u];
    CHECK(last->reason == DSP_SYNC_SNAPSHOT && !last->had_worker);
    CHECK(dsp_domain_request_threaded(mach, 1));
    mach->mad2.rtc_mono += 29u;
    dsp_domain_tick(dom);
    CHECK(dsp_domain_set_sync_observer(mach, NULL, NULL));
    CHECK(!p.bad);
    unsigned before = p.count;
    mach->mad2.rtc_mono += 31u;
    dsp_domain_tick(dom);
    CHECK(dsp_domain_sync(mach) == 0 && p.count == before);
    unsigned transfers = 0u;
    for (unsigned i = 0; i < p.count; ++i)
        transfers += p.events[i].reason == DSP_SYNC_EXECUTION_TRANSFER;
    CHECK(transfers == 1u);
    puts("dsp sync observer: reason/address, ready, main owner, transfer, join/clear PASS");
}
