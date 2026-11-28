// Legacy DSP mailbox accounting and HLE responses.

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "dsp/host/dsp_driver.h"

void dsp_mailbox_tick(Mad2* m, DspDriverState *drv) {
    // Free-running step counter lives in dispatch (10C flip): the scheduler
    // advances m->dsp_steps once ahead of every d->tick call, so this body —
    // reached via c54x_tick's tail on every step — must not advance it again.
    // The C54x owns DSP signals during co-simulation.
    if (m->dsp_hle_quiet) return;
    // DSP code-block ack: emulate the DSP consuming an uploaded block and asking for
    // the next. The firmware walks its OWN block list and POLLS the reply word to pace
    // the upload, so we clear the reply (DSP consumed it) and post a "next" request prod.
    //
    // IRQ4 = the DSP->MCU "block processed" signal. The firmware's DSP message pump
    // (0x2BB430) is dispatched from the Timer/IRQ handler (0x2E4F38 -> 0x2E6ED2) when
    // IRQ4 (bit4 of [0x20009]) is pending; the pump sets [0x11038C] (DSP-uploaded). The
    // boot subsystem-starter (0x2E0B26) checks [0x11038C] at ~step 2145168 and bails
    // (resuming only tasks 7,1,2) if it is still 0 -> the app/MMI layer never launches.
    // Without IRQ4 the pump only runs on a much later trigger (~2155796), losing the
    // race by ~10.6k steps. So raise IRQ4 here to fix the boot ordering FAITHFULLY (the
    // real DSP raises it per block) -- but ONLY while [0x11038C]==0: one IRQ4 after the
    // first block ack runs the pump and sets the flag in time. We must stop after that
    // because IRQ4 is shared with Timer0/the OS scheduler and our interrupt model
    // double-links the task list if a spurious IRQ4 races the FIQ4 worker (0x298B20)
    // once the app tasks are live (boot wedges in FIQ mode at 0x2EEBEA).
    if (drv->cb_deadline_cyc && m->rtc_mono >= drv->cb_deadline_cyc && m->mem) {
        drv->cb_deadline_cyc = 0;
        uint32_t reply = m->fw.dsp_cb_reply & m->mem_mask;
        uint32_t req   = m->fw.dsp_cb_req   & m->mem_mask;
        m->mem[reply] = 0x00; m->mem[reply + 1] = 0x00;   // DSP cleared reply: ready for more (both phases)
        // Codeblock requests are TWO-PHASE (RE'd 2026-07-16 + Dan):
        //   Phase 1 (early, pre-run): the MCU firmware itself drives the request word [0x100E2]
        //     for the verification/bootstrap blocks (writes 0x14 at HPI_CMD_SEND 0x2BAF52, 0x01 at
        //     0x2E4086) and reads them back in DSP_MSG_PUMP 0x2BB430 (index into table 0x1103B0).
        //     The DSP's ONLY job here is to consume the reply (above) — do NOT write [0x100E2] or
        //     we stomp the firmware's own verification sequence and skip the loader block upload.
        //   Phase 2 (DSP code live): the running DSP requests its blocks via [0x100E2]. Model that
        //     only once dsp_running is latched, so our request never collides with phase 1.
        if (drv->running) {
            // Real ROM6 demand-pages loader -> main -> overlay = 0x14 -> 0x01 -> 0x02
            // (bridge ground truth 2026-07-17: [0x100E2] 0x14,0x01,0x02). Start the
            // sequence at the loader; the reply handler advances it (resolves gap 6-1).
            if (!drv->cb_reqblk) drv->cb_reqblk = 0x14;   // running DSP pages the loader block first
            m->mem[req] = 0x00; m->mem[req + 1] = drv->cb_reqblk;  // routes via table 0x1103B0
        }
        // A real DSP cannot read [dsp_uploaded]; it knows only its OWN state ("have I acked a
        // real block yet"). The internal dsp_running latch is set only on a pump cycle armed
        // by a REAL block delivery (nonzero cb_reply write; dsp_cb_armed_nz) — the firmware
        // also clears [cb_reply]=0 during DSP init, and latching on THAT expiry suppresses the
        // real block-ack IRQ4, so the firmware pump never uploads block 2 (self-test then fails
        // C8->88; measured). One IRQ4 per boot on the first real block; the firmware's own
        // [dsp_uploaded] write follows ~100 steps later.
        if (!drv->running)
            mad2_raise_irq(m, 4);
        if (drv->cb_armed_nz) drv->running = 1;  // real block acked = DSP code live
        drv->cb_acks++;
    }
    // DSP Cobba command field [0x100E0]: the MCU writes a command halfword, signals the
    // DSP (DSPINT), and polls [0x100E0]==0 to know the DSP has consumed it. In Phase 2 the
    // idle/audio path (DSP command sender 0x2BB0B4) checks [0x100E0]==0 at entry (0x2BB0CE)
    // and bails (return 0) while it is non-zero. We don't run the DSP, so the first command
    // would stick at [0x100E0]!=0 forever and every later command would bail — the boot
    // wedges in the Phase-2 DSP poll (idle loop 0x2ADF84) and never clears the segment test.
    // Model the DSP as consuming the command (clear it after it is written) — but NOT on the
    // DSPIF strobe. RE-confirmed: the DSPIF doorbell [0x30000] bit2 is the SHARED
    // MCU->DSP interrupt for ALL three HPI producers — the codeblock reply pump (DSP_MSG_PUMP
    // 0x2BB5BC), the generic HPI sender (HPI_CMD_SEND 0x2BAB58), and the Cobba/audiopath
    // (0x2BB3DE). The FIRST DSPINT edge of boot is a codeblock reply (~2.79M), ~50k steps before
    // the first real [0x100E0] Cobba command (~2.84M). So clear-on-strobe is semantically WRONG:
    // it would ack [0x100E0] on unrelated codeblock-upload doorbells, prematurely un-bailing
    // COBBA_DISPATCH (0x2BB0CE polls [0x100E0]==0) and advancing state out of order — which
    // starves the MMI router UI_DISPATCHER 0x2E84B6. The faithful, DSP-observable gate is "the
    // DSP's own code is live" (it only services the Cobba mailbox once running): our dsp_running
    // latch (first REAL block ack, dsp_cb_armed_nz), NOT the MCU-private [dsp_uploaded] flag and
    // NOT the shared [0x30000] edge. The firmware signals "accepted" purely by [0x100E0]==0.
    if (m->mem && drv->running) {
        uint32_t cobba = m->fw.cobba & m->mem_mask;
        if (m->mem[cobba] || m->mem[cobba + 1]) {
            m->mem[cobba] = 0; m->mem[cobba + 1] = 0;
        }
    }
    // DSP self-test responder: faithful organic verdict pass (no spike). See mad2.h.
    // The firmware streams the self-test request to the DSP then marks verdict bit2
    // ([0x11FF15] |= 0x04, "DSP self-test pending") and blocks the self-test task on the
    // result. Model the DSP replying: post a group-0x74 result [13,0] into the (empty)
    // MDIRCV queue + raise FIQ0 -> dispatcher 0x2EE9B6 -> 0x2C2824 (forwards group+payload
    // to the self-test task) -> command-13 0x2414C2 clears bit2 (keeps bit6) -> 0xC8.
    // The MCU does the verdict write itself; we only deliver the mailbox reply. One-shot.
    if (m->mem && !m->dsp_selftest_off && !drv->selftest_replied) {
        uint32_t hp = m->fw.mdircv_head & m->mem_mask, tp = m->fw.mdircv_tail & m->mem_mask;
        uint16_t head = (uint16_t)((m->mem[hp] << 8) | m->mem[hp + 1]);
        uint16_t tail = (uint16_t)((m->mem[tp] << 8) | m->mem[tp + 1]);
        // Trigger: the observed MDISND {0x70,0x0D} "run self-test" request (dsp_st_req, set in
        // dsp_mailbox_write) — the record the MCU enqueues right AFTER parking on the pending
        // bit, so it fires at the right moment with no MCU-private RAM read.
        if (drv->st_req && head == tail && head >= 0x80 && head <= 0xE2) {
            // pending + queue EMPTY — anywhere in the ring, not just base. The
            // firmware parks and consumes on its own schedule: 3310's queue
            // sits empty-but-advanced when {0x70,0x0D} lands, and the old
            // exact-base gate stranded the reply forever -> selftest_replied
            // stuck 0 -> keep-alive protocol_ready stuck 0 -> task-4 starves
            // -> SWDSP 0xE4 -> reset reason 0x68.
            uint16_t w = head;
            uint16_t words = (uint16_t)(1 + (2 + 1) / 2);          // 2 words
            if (w + words > 0xE3) w = 0x80;   // record can't straddle wrap: relocate
            uint32_t q = (m->fw.mdircv_q + (uint32_t)(w - 0x80) * 2) & m->mem_mask;
            m->mem[q]     = 0x02;   // word0 high = payload len (copy 2 bytes)
            m->mem[q + 1] = 0x74;   // word0 low  = group 0x74 -> 0x2C2824 -> self-test cmd-13
            m->mem[q + 2] = 0x0D;   // payload[0] = sub-command 13
            m->mem[q + 3] = 0x00;   // payload[1] = status 0 (pass; keeps verdict bit6)
            uint16_t nt = (uint16_t)(w + words);
            m->mem[hp] = (uint8_t)(w >> 8);  m->mem[hp + 1] = (uint8_t)w;
            m->mem[tp] = (uint8_t)(nt >> 8); m->mem[tp + 1] = (uint8_t)nt;
            mad2_raise_fiq(m, 0);                                 // FIQ0: DSP signalled MDIRCV
            drv->selftest_replied = 1;
            drv->st_req = 0;                                    // request consumed
        }
    }
    // A low-rate MDIRCV record feeds the firmware's MDI activity watchdog.
    // Wait for the self-test reply and use only free words in the ring.
    if (!m->mem || m->dsp_selftest_off || drv->no_keepalive)
        return;
    if (!drv->running || !drv->selftest_replied) {
        drv->hb_next_cyc = 0;
        return;
    }
    if (drv->hb_next_cyc && m->rtc_mono < drv->hb_next_cyc)
        return;

    uint32_t hp = m->fw.mdircv_head & m->mem_mask;
    uint32_t tp = m->fw.mdircv_tail & m->mem_mask;
    uint16_t head = (uint16_t)((m->mem[hp] << 8) | m->mem[hp + 1]);
    uint16_t tail = (uint16_t)((m->mem[tp] << 8) | m->mem[tp + 1]);
    uint16_t next = tail == 0xE3 ? 0x80 : (uint16_t)(tail + 1u);
    if (head < 0x80 || head >= 0xE4 || tail < 0x80 || tail >= 0xE4 || next == head)
        return;

    uint32_t q = m->fw.mdircv_q & m->mem_mask;
    uint32_t offset = (uint32_t)(tail - 0x80) * 2u;
    m->mem[q + offset] = 0x03;  // high byte is the MDI group
    m->mem[q + offset + 1] = 0; // low byte is the record ID
    m->mem[tp] = (uint8_t)(next >> 8);
    m->mem[tp + 1] = (uint8_t)next;
    mad2_raise_fiq(m, 0);
    drv->hb_last = m->rtc_mono;
    drv->hb_next_cyc = m->rtc_mono + 25000000u;
    drv->hb_pulses++;
}
