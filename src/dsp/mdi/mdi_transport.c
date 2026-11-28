// DSP mailbox register transport (refactor Phase 11: src/dsp/mdi/mdi_transport.c):
// the boot-handshake/code-block/Cobba-consume MMIO read/write bodies, split
// verbatim from src/mad2/dsp/dsp_mailbox.c. Per-event trace logs retired;
// behavioral A/B knobs unchanged. Mad2-based entries (transitional).

#include "hw/mad2/mad2.h"
#include "dsp/host/dsp_driver.h"
#include <stdlib.h>
#include <string.h>

// DSP-region read. Returns 1 (and sets *out) if it owns this address, else 0.
// Non-static: the C54x co-sim backend (mad2_dsp_c54x.c) forwards to this faithful
// legacy mailbox model for the pass-through (non-co-sim) path. See mad2.h.
int dsp_mailbox_read(Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out, DspDriverState *drv) {
    (void)size;
    // DSP boot handshake: a slot reads 0 until the DSP acks (consume-once).
    if (addr == m->fw.dsp_mbox0) { *out = drv->ack[0]; drv->ack[0] = 0; return 1; }
    // dsp_mbox1 (0x10100) doubles as the MDIRCV runtime queue base. The legacy
    // boot-ack ping-pong only applies during the code-block upload, BEFORE the
    // firmware initialises the MDIRCV queue (head ptr mdircv_head set to 0x80 at
    // 0x2BAF74). Once initialised, mbox1 is the real queue word0 — return RAM
    // so injected DSP->MCU messages are read correctly (else word0 reads as 0).
    if (addr == m->fw.dsp_mbox1) {
        uint32_t hp = m->fw.mdircv_head & m->mem_mask;
        uint16_t head = (uint16_t)((m->mem[hp] << 8) | m->mem[hp + 1]);
        if (head == 0) { *out = drv->ack[1]; drv->ack[1] = 0; return 1; }
        *out = ram_value; return 1;                  // MDIRCV queue initialised: real word
    }
    // DSP boot-status word: MCU parks 0xFFFF and waits for the DSP to report ready.
    if (addr == 0x00010002u && (ram_value & 0xFFFF) == 0xFFFF) { *out = 0; return 1; }
    // Per-profile DSP boot-status slot: the firmware posts a command to the HPI
    // mailbox, pulses the DSP, parks this slot at 0xFFFF and polls it for the DSP's
    // ready/version reply. Returning dsp_boot_ready (5/6 on the 8850) lets the boot
    // proceed to the DSP code-block upload (handshaked via dsp_mbox0/1 above).
    if (m->fw.dsp_boot_status && addr == m->fw.dsp_boot_status &&
        (ram_value & 0xFFFF) == 0xFFFF) { *out = m->fw.dsp_boot_ready; return 1; }
    // Second boot-status word (5110/serial-bus): the loader requires [0x10004]==[0x10006] before it
    // accepts the DSP version reply (0x271AF4). The DSP writes the same version to both; model
    // it by returning dsp_boot_ready for the second word too, so the cross-check passes and the
    // firmware builds a valid branch table + sets dsp_uploaded itself. See docs §7e/§8e.
    if (m->fw.dsp_boot_status2 && addr == m->fw.dsp_boot_status2 &&
        (ram_value & 0xFFFF) == 0xFFFF) { *out = m->fw.dsp_boot_ready; return 1; }
    return 0;
}

// DSP-region write. Returns 1 if handled (stop further mad2_write processing), else 0.
int dsp_mailbox_write(Mad2* m, uint32_t addr, int size, uint32_t value, DspDriverState *drv) {
    (void)size;
    // Observe (never intercept — the register has real MMIO handling) the MCU asserting the
    // DSP control register [0x20002] back to its boot value 0x01 — the DSP reset/hold state
    // the boot sequence starts from (profile .dsp_reset_running: read-back 0x53 = running).
    // A DSP put back into reset loses its run state, so this is the faithful warm-reboot
    // re-arm for the dsp_running latch. (A read-level re-arm on the parked boot-status word
    // is WRONG: the parked 0xFFFF lingers in RAM — on the 3310 inside the MDISND ring itself
    // — so any later stray read/record would disarm the latch mid-run and stall Cobba.)
    if (addr == 0x00020002u && (value & 0xFFu) == 0x01u)
        drv->running = 0;
    // DSP boot handshake: writing one slot makes the DSP signal the paired slot
    // ready (echo the token so the MCU's "!= 0" wait passes).
    if (addr == m->fw.dsp_mbox0) { drv->ack[1] = (uint16_t)value ? (uint16_t)value : 1; drv->acks++; return 1; }
    if (addr == m->fw.dsp_mbox1) {                    // see read side: only the legacy
        uint32_t hp = m->fw.mdircv_head & m->mem_mask;// boot-ack phase (queue head==0);
        uint16_t head = (uint16_t)((m->mem[hp] << 8) | m->mem[hp + 1]);
        if (head == 0) { drv->ack[0] = (uint16_t)value ? (uint16_t)value : 1; drv->acks++; return 1; }
        return 0;                                     // queue initialised: let the core's RAM-back stand
    }
    // Observe (never intercept) the MCU bumping the MDISND write pointer — the moment a new
    // MCU->DSP request record becomes visible to the DSP. The record was already written at
    // the OLD tail (BE word0 = {len<<8 | group}, payload follows). The self-test protocol
    // streams the calibration blocks (group 0x70 subs 0x13..0x16), then enqueues {0x70, 0x0D}
    // = "run self-test, report result" — THAT record is the faithful trigger for the
    // group-0x74 {0x0D,0} completion reply (it arrives after the MCU is parked, so no race).
    if (m->fw.mdisnd_tail && m->mem && addr == m->fw.mdisnd_tail && size >= 2) {
        uint16_t prev = drv->mdisnd_prev;                   // record just enqueued starts here
        uint32_t ring = m->fw.mdisnd_tail - m->fw.mdisnd_q;   // ring byte size (3310 = 0xA4)
        uint32_t off0 = (uint32_t)prev * 2;                   // word0 never wraps (enqueue
        uint32_t offs = (off0 + 2u) % ring;
        if (off0 < ring && (value & 0xFFFFu) != prev &&       // a real enqueue, not a re-park
            m->mem[(m->fw.mdisnd_q + off0 + 1) & m->mem_mask] == 0x70 &&
            m->mem[(m->fw.mdisnd_q + offs)     & m->mem_mask] == 0x0D) drv->st_req = 1;
        drv->mdisnd_prev = (uint16_t)(value & 0xFFFFu);
        return 0;                                 // observe only: the write still lands
    }
    // DSP code-block reply (dsp_cb_reply): firmware acked an upload. 0x0002 = more to
    // go (model the DSP requesting the next block via IRQ4), 0x0004 = upload complete.
    if (addr == m->fw.dsp_cb_reply) {
        if ((value & 0xFFFFu) != 0x0004u) {
            drv->cb_deadline_cyc = m->rtc_mono + 256u; // asynchronous consume/next-block event
        } else if (drv->cb_reqblk == 0x14) {           // 0x0004 loader block done -> request main
            drv->cb_reqblk = 0x01; drv->cb_deadline_cyc = m->rtc_mono + 256u;
        } else if (drv->cb_reqblk == 0x01) {           // 0x0004 main block done -> request overlay
            drv->cb_reqblk = 0x02; drv->cb_deadline_cyc = m->rtc_mono + 256u;
        } else {
            drv->cb_deadline_cyc = 0;                  // overlay done -> upload complete
        }
        drv->cb_armed_nz = (value & 0xFFFFu) != 0;  // real block delivery vs [reply]=0 init clear
        return 1;
    }
    return 0;
}
