// MAD2 MMIO router for the 0x20000 I/O window, extracted from mad2.c.
// Public entry points are in mad2.h; offsets and clocks are in hw/mad2/mmio.h.

#include "hw/mad2/mad2.h"
#include "machine/machine.h" // Dct3Machine / MachineDiag ownership (10A)
#include "machine/dsp_domain.h" // gated-frontier sync for DSP transactions
#include "dsp/host/dsp_hpi.h"
#include "dsp/mdi/mdi_trace.h" // origin tags for the unified doorbell lines
#include "hw/mad2/mmio.h"
#include "hw/sim/sim.h"
#include "host/audio.h"     // emu_audio_render — flush the buzzer voice on register writes

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void publish_buzzer_control(const Dct3Machine *mach)
{
    if (mach->buzzer_control_sink)
        mach->buzzer_control_sink(mach->mad2.rtc_mono, mach->mad2.buzz_div,
                                  mach->mad2.buzz_on);
}

// --- dbgcon: emulator-only developer console (mad2.h DCT3_DBGCON_*) -----------
// Diagnostic patches print to the host console without changing machine state.
// Enabling one therefore leaves unpatched boot behavior unchanged.
static void dbgcon_flush(Mad2* m) {
    if (!m->dbgcon_len) return;
    printf("[dbgcon] %.*s\n", (int)m->dbgcon_len, m->dbgcon_buf);
    fflush(stdout);
    m->dbgcon_len = 0;
}
static void dbgcon_write(Mad2* m, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    m->dbgcon_writes++;
    switch (addr) {
        case DCT3_DBGCON_CHAR:
            for (int i = size - 1; i >= 0; --i) {          // MSB-first = BE store order
                char c = (char)(value >> (8 * i));
                if (c == '\n') { dbgcon_flush(m); continue; }
                if (c == '\0') continue;
                m->dbgcon_buf[m->dbgcon_len++] = c;
                if (m->dbgcon_len >= sizeof(m->dbgcon_buf) - 1) dbgcon_flush(m);
            }
            break;
        case DCT3_DBGCON_HEX:
            dbgcon_flush(m);                               // keep line/value order coherent
            printf("[dbgcon] pc=%06X val=%0*X (%u)\n", pc & 0xFFFFFFu,
                   size * 2, value & (size >= 4 ? 0xFFFFFFFFu : size >= 2 ? 0xFFFFu : 0xFFu),
                   value & (size >= 4 ? 0xFFFFFFFFu : size >= 2 ? 0xFFFFu : 0xFFu));
            fflush(stdout);
            break;
        case DCT3_DBGCON_FLUSH:
            dbgcon_flush(m);
            break;
        default: break;                                    // reserved slots: swallow
    }
}

/* T5d controller-blocked local window (threaded-sync-audit-20261117):
 * these operations touch only MCU-owned state. Both controller fabrics
 * must stay disabled; pending/ACK/mask and enabling control writes join,
 * so the unmasking write admits all due edges before enabling
 * delivery. A completed horizon also publishes the backend's initial
 * bind before consulting its otherwise generation-stable classifier. */
static int controller_blocked_local_access(Dct3Machine *mach, const DspOps *d,
                                 void *ctx, const ModelProfile *model,
                          uint32_t addr, int write, uint32_t value, int blocked)
{
    uint32_t off = addr - MMIO_BASE;
    int local = write
        ? (off == model->lcd.io_data || off == model->lcd.io_cmd ||
           off == IO_T0_DIV || off == IO_T0_DEST || off == IO_T0_DEST + 1u ||
           (off == IO_INT_CTRL && (value & 0x0Au) == 0x0Au))
        : (off == IO_T0_DIV || off == IO_T0_VAL || off == IO_T0_VAL + 1u ||
           off == IO_T0_DEST || off == IO_T0_DEST + 1u || off == IO_INT_CTRL);
    if (!local || !blocked || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        !d->crossing || !dsp_domain_threaded(mach) ||
        !dsp_domain_causal_horizon(mach))
        return 0;
    return !d->crossing(ctx, addr, write);
}

uint32_t mad2_read(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value) {
    Dct3Machine* mach = (Dct3Machine*)ctx;   // hook ctx is the owning machine (10A-5)
    Mad2* m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    m->cur_io_pc = pc;   // attribute CCONT reg-0x0E reads to the ISR
    if (addr >= m->model->mem.flash_base &&
        addr < m->model->mem.flash_base + m->model->mem.flash_size)
        return flash_read(&m->flash, m->mem, m->mem_mask, addr, size, ram_value);
    // dbgcon presence probe (mad2.h): reading DBGCON_CHAR answers "under the emulator?"
    // with 0xDEADBEEF, truncated per access size in BE order (byte=0xDE, half=0xDEAD).
    if (addr == DCT3_DBGCON_CHAR)
        return size >= 4 ? 0xDEADBEEFu : size >= 2 ? 0xDEADu : 0xDEu;
    // DSP mailbox / boot-status reads are per-model behaviour (DspOps; see models/model.h).
    // The machine-selected backend wins over the model default when set.
    { const DspOps* d = machine_active_dsp(mach);
      if (d && d->read) { void *ctx = machine_dsp_ctx(m, d);
        int parallel = dsp_domain_sched_mode() == 1;
        int blocked = m->intctrl_gate && (m->int_ctrl & 0x0Au) == 0x0Au;
        uint32_t published;
        if (parallel && dsp_domain_read_owned_hpi(mach, ctx,
                dsp_hpi_host_address(addr, m->model->dsp_hpi_alias_base),
                size, blocked, &published))
            return published;
        if (!parallel || !controller_blocked_local_access(mach, d, ctx, m->model,
                                                addr, 0, 0u, blocked)) {
            if (parallel) (void)dsp_domain_sync_access(mach, DSP_SYNC_BUS_READ, addr, (unsigned)size);
            DspHostServices svc = machine_dsp_services(mach);
            uint32_t out; if (d->read(ctx, &svc, addr, size, ram_value, &out)) return out;
        } } }
    // Per-model bus transport (BusOps; see models/model.h): the early-MAD2 serial-
    // attached models own the external-EEPROM I2C lines + the GENSIO status port.
    // Gets first crack like the DSP hook; NULL bus = the memory-mapped MAD2 path.
    if (m->model->bus && m->model->bus->read) {
        uint32_t out;
        if (m->model->bus->read(m, addr, size, ram_value, &out)) return out;
    }
    if (addr >= MMIO_BASE && addr < MMIO_END) {
        // CCONT readback over GENSIO — the port is profile DATA (MAD2 0x6C / serial-bus
        // 0x2D; 0 -> MAD2 default). Matched on READ, so it never collides with the
        // MAD2 START write at 0x2D. (: addressing as data.)
        uint8_t ccont_rp = m->model->gensio.ccont_r ? m->model->gensio.ccont_r : IO_GENSIO_CCONT_R;
        if ((addr - MMIO_BASE) == ccont_rp)
            return ccont_read(&m->ccont, &m->rtc, m->rtc_mono, m->model->adc_route, m->cur_io_pc, &m->verbose);
        // Keypad COLUMN read — port is profile DATA (MAD2 0x2A / serial-bus 0x30; 0 -> 0x2A).
        uint8_t kp_col = m->model->keypad.col_port ? m->model->keypad.col_port : 0x2A;
        if ((addr - MMIO_BASE) == kp_col) { m->keypad.reads++; return kbd_cols(&m->keypad); }
        switch (addr - MMIO_BASE) {
            case 0x00:                                   // MAD2 ASIC version (read-only)
                // Firmware copies this to the DSP shared-mem ASIC-ID slot 0x101E2
                // (0x2BB6DE) + NetMonitor. 3310 v5.79 real-HW value = 0xA1 (was 0x00,
                // which the DSP/NetMon then saw as a bogus ASIC ID). 0 = unset -> legacy
                // RAM fallthrough (unconfirmed models).
                if (m->model->asic.asic_version) return m->model->asic.asic_version;
                break;
            case 0x01: return m->reset_ctrl;             // MCU reset ctrl: bit0 powerup latch
            case 0x02:                                   // DSP reset control
                // Once the firmware releases the DSP (sets bit0, RMW at 0x2BAE22), real HW
                // brings the DSP up and asserts its clock/ready/API status bits — 3310 reads
                // 0x53 after a fresh boot. We only RAM-back bit0, so synthesise the HW status
                // once bit0 is set (ram_value carries the firmware's own bit0 write).
                {
                    uint8_t rel = m->model->asic.dsp_release_mask
                                ? m->model->asic.dsp_release_mask : 0x01;  // 3310 = bit0
                    if (m->model->asic.dsp_reset_running && (ram_value & rel))
                        return m->model->asic.dsp_reset_running;
                    // Release bit CLEAR = DSP held in reset: the ready/clock status bit
                    // (bit4) reads LOW on real HW. Mask it out of the RAM-backed value,
                    // because a firmware RMW while released can have latched the synthesised
                    // status (0x53, bit4 set) back into RAM — the 6250 v5.00 re-reset path
                    // clears the release bits then polls [0x20002] bit4-low, and the stale
                    // latched bit4 spun it forever. Gated to dsp_reset_running models so the
                    // legacy RAM fallthrough is untouched elsewhere.
                    if (m->model->asic.dsp_reset_running)
                        return (uint8_t)(ram_value & ~0x10u);
                }
                break;
            case 0x2B:  // 8850-class keypad interrupt-source status (IM_C): bit4 = matrix-key edge.
                if (m->keypad.uif_irq)
                    return (uint8_t)((ram_value & ~0x10u) | (m->keypad.im_status & 0x10u));
                break;  // 3310-class: RAM-backed (unchanged)
            case 0x34:  // later-serial (8810) keypad matrix interrupt-SOURCE: bits[4:0] = pressed
                        // columns. The ISR (0x2DE292) reads this to confirm a matrix-key IRQ
                        // before it scans; read-to-clear (the firmware never writes 0x34).
                if (m->keypad.irq_src34) {
                    uint8_t v = (uint8_t)((ram_value & ~0x1Fu) | (m->keypad.src34 & 0x1Fu));
                    m->keypad.src34 = 0;   // read clears the latched source
                    return v;
                }
                break;  // other models: RAM-backed (unchanged)
            case KEYPAD_SERIAL_SLIDE_SOURCE: case KEYPAD_SERIAL_SLIDE_LEVEL:
                if (m->keypad.has_slide == KEYPAD_SLIDE_SERIAL_IRQ0)
                    return keypad_serial_slide_read(&m->keypad, addr - MMIO_BASE, ram_value);
                break;
            case 0x28:  // KPD_R; 8850-family reed-switch input on bit 0.
                if (m->keypad.has_slide == KEYPAD_SLIDE_IRQ0)
                    return (uint8_t)((ram_value & ~0x01u) | (m->keypad.slide_open & 0x01u));
                break;  // non-slide: RAM-backed (unchanged)
            case 0x29:  // 8850 cover (reed-switch) interrupt source: bit0 = slide-edge pending
                if (m->keypad.has_slide == KEYPAD_SLIDE_IRQ0)
                    return (uint8_t)((ram_value & ~0x01u) | (m->keypad.cover_int_pending & 0x01u));
                break;
            case 0xF1:  // GenIO. The 7110 reed line shares the byte with roller phase A.
                if (m->keypad.has_slide == KEYPAD_SLIDE_IRQ7)
                    return (uint8_t)((ram_value & ~0x80u) | (m->keypad.slide_open ? 0u : 0x80u));
                break;
            case IO_SIM_TXD: case IO_SIM_RXD: case IO_SIM_UART_INT: case IO_SIM_CTRL:
            case IO_SIM_CLK_CTRL: case IO_SIM_TXD_LWM: case IO_SIM_RXD_QUE:
            case IO_SIM_RXD_FL: case IO_SIM_TXD_FL: case IO_SIM_TXD_QUE:
                return sim_read(m, (uint8_t)(addr - MMIO_BASE));   // SIM UART block
            case IO_GENSIO_STATUS: return 0x07;          // always ready (wr/txn/rd)
            case 0x18: return ram_value & 0x7Fu;          // MBUS control: bit7 (busy) always clear
            // MBUS status, hardware-driven (MADos MBUS_STATUS_*): bit6 SCL (bus idle =
            // ok to TX) always set; bit4 TXDRDY tracks the transmit engine; bit5 RXDRDY
            // (0x20) asserts when a received byte waits (empty by default = no accessory
            // talking). bits[2:0] BITCNT read 0 so the ISR 0x2EFB1C skips the 0x2E3638
            // branch and reaches the per-byte sender 0x2E3686 (firmware's |=7 scratch
            // writes here are ignored).
            case 0x19: return mbus_status(&m->mbus);
            case 0x1A: return mbus_rx_count(&m->mbus) > 0 ? mbus_rx_pop(&m->mbus, &m->fiq_pending) : (ram_value & 0xFF);  // MBUS RX byte
            case IO_IRQ_ACT:  return m->irq_pending;
            case IO_FIQ_ACT:  return m->fiq_pending;
            case IO_IRQ_MASK: return m->irq_mask;
            case IO_FIQ_MASK: return m->fiq_mask;
            /* Firmware saves/restores this latch in nested critical sections.
             * Hiding disable bits would reopen the outer section on restore. */
            case IO_INT_CTRL: return m->int_ctrl;
            case IO_ACCESSORY:
                if (size == 1) return machine_audio_accessory_input(mach, ram_value);
                break;
            case IO_T0_DIV:   return m->t0_div & 0xFF;
            case IO_T0_VAL:   return size >= 2 ? m->t0_counter : (m->t0_counter & 0xFF);
            case IO_T0_VAL + 1: return (m->t0_counter >> 8) & 0xFF;
            case IO_T0_DEST:  return size >= 2 ? m->t0_dest : (m->t0_dest & 0xFF);
            case IO_T0_DEST + 1: return (m->t0_dest >> 8) & 0xFF;
            // IO_CTSI_TMR1 (0x04/0x05): the 16-bit free-running Timer1 time base.
            // timer_get_raw_time reads it; the timebase derives from CPU cycles and
            // wraps -> FIQ5 (handled in mad2_timers_tick). This is the real Timer1
            // counter (was previously aliased to t0_counter). Top bit kept clear so a
            // sleep-counter consumer that expects a 15-bit value still works.
            case IO_SLEEP_CTR:   return size >= 2 ? (mad2_t1_value(m) & 0x7FFF) : (mad2_t1_value(m) & 0xFF);
            case IO_SLEEP_CTR + 1: return (mad2_t1_value(m) >> 8) & 0x7F;
            // 0x20006: sleep-clock companion read by the boot finalize gate 0x2E4278,
            // which requires ([0x20006] - [0x20004]) >= 30 sleep ticks before posting
            // init-complete (0x2E433A -> logo). The CTSI/sleep clock runs at ~33055 Hz
            // (= DCT3_T0_HZ), so 30 ticks ≈ 0.9 ms of real-HW wait (NOT 30 ms — earlier
            // comment was off by ~30x). We HLE it as Timer1 + 0x40 so the firmware's
            // check passes immediately. Skipping ~1ms is negligible for boot ordering;
            // keeping this shortcut.
            case IO_SLEEP_CTR + 2: {
                uint32_t v = (mad2_t1_value(m) & 0x7FFF) + 0x40;
                return size >= 2 ? (v & 0xFFFF) : (v & 0xFF);
            }
            case IO_SLEEP_CTR + 3: return (((mad2_t1_value(m) & 0x7FFF) + 0x40) >> 8) & 0xFF;
            case IO_CTSI_WDT: return m->wdt.reg;          // watchdog CTSI shadow readback
            case IO_PUP_FIQ8: return m->fiq8_ctrl;        // Timer1/FIQ8 enable readback
            default:
                // log fall-through MMIO reads (no explicit handler).
                // Per-offset counter; dump via mad2_mmio_audit_dump from boot_trace.
                if (getenv("MMIOAUDIT")) {
                    uint8_t o = (uint8_t)(addr - MMIO_BASE);
                    dg->mmio_audit_r[o]++;
                    if (dg->mmio_audit_r[o] == 1)
                        dg->mmio_audit_first_pc[o] = pc & 0xFFFFFFu;
                }
                break;                                    // other regs: RAM-backed
        }
    }
    return ram_value;
}

void mad2_write(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    Dct3Machine* mach = (Dct3Machine*)ctx;   // hook ctx is the owning machine (10A-5)
    Mad2* m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    m->cur_io_pc = pc;
    // MDILOG records DSPINT/AUDIOPATH doorbells; MDI ring traffic uses the unified observer.
    {
        static int mdilog = -1;
        if (mdilog < 0) mdilog = getenv("MDILOG") ? 1 : 0;
        if (mdilog && (addr == 0x00020002u || addr == 0x000100E0u)) {
            char og[80]; mdi_trace_origin_fields(og, sizeof og);
            printf("[mdi] mcu doorbell %s addr=0x%05X val=0x%04X pc=0x%06X step=%llu mcu=%llu %s\n",
                   addr == 0x00020002u ? "DSPINT" : "AUDIOPATH",
                   addr, value & 0xFFFFu, pc & 0xFFFFFFu,
                   (unsigned long long)m->dsp_steps,
                   (unsigned long long)m->mcu_steps, og);
        }
    }
    // DSPIF_LOG=1 (TEMP measurement): trace the MCU->DSP DSPIF doorbell at 0x30000
    // (16-bit reg, BE: bit1=APIMODE enable DSP mailbox access, bit2=DSPINT interrupt
    // the DSP). Question under test: does DSPINT fire as a bounded boot burst (~95 rings
    // => could clock the DSP->MCU MDIRCV keep-alive to idx 0xDF then go silent like real
    // HW) or sparsely forever (=> NOT the keep-alive clock)? Default OFF, no behaviour change.
    {
        static int dspiflog = -1; static unsigned long long dn = 0, dint = 0;
        if (dspiflog < 0) dspiflog = getenv("DSPIF_LOG") ? 1 : 0;
        if (dspiflog && addr >= 0x00030000u && addr <= 0x00030001u) {
            // byte/halfword writes to the reg both land here; bit2 in the low byte (BE 0x30001).
            uint16_t v16 = (size >= 2) ? (uint16_t)value
                         : (addr == 0x00030001u) ? (uint16_t)(value & 0xFF)
                         : (uint16_t)((value & 0xFF) << 8);
            int apimode = (v16 >> 1) & 1, dspint = (v16 >> 2) & 1;
            if (dspint) dint++;
            uint32_t hp = m->fw.mdircv_head & m->mem_mask, tp = m->fw.mdircv_tail & m->mem_mask;
            unsigned head = m->mem ? ((m->mem[hp] << 8) | m->mem[hp + 1]) : 0;
            unsigned tail = m->mem ? ((m->mem[tp] << 8) | m->mem[tp + 1]) : 0;
            if (dn < 60 || (dn & 0xFF) == 0)
                printf("[dspif] wr#%llu DSPINT-edges=%llu  [%05X]=%04X API=%d INT=%d  mdircv head=0x%02X tail=0x%02X @mono=%llu pc=%06X\n",
                       (unsigned long long)dn, (unsigned long long)dint, addr, v16, apimode, dspint,
                       head & 0xFF, tail & 0xFF, (unsigned long long)m->rtc_mono, pc & 0xFFFFFFu);
            dn++;
        }
    }
    if (addr >= m->model->mem.flash_base &&
        addr < m->model->mem.flash_base + m->model->mem.flash_size) {
        flash_advance_to(&m->flash, m->mem, m->mem_mask, m->rtc_mono);
        flash_write(&m->flash, m->mem, m->mem_mask, addr, value, size); return;
    }
    // dbgcon — emulator-only developer console (mad2.h DCT3_DBGCON_*): render writes on
    // the host console. Checked before the DSP/bus hooks so no backend can shadow it.
    if ((addr & ~0xFu) == (DCT3_DBGCON_CHAR & ~0xFu)) {
        dbgcon_write(m, pc, addr, size, value); return;
    }
    // DSP mailbox / code-block writes are per-model behaviour (DspOps; see models/model.h).
    { const DspOps* d = machine_active_dsp(mach);
      if (d && d->write) { void *ctx = machine_dsp_ctx(m, d);
        int parallel = dsp_domain_sched_mode() == 1;
        if (parallel && dsp_domain_try_queue_upload(
                mach, ctx, dsp_hpi_host_address(addr, m->model->dsp_hpi_alias_base),
                size, value))
            return;
        /* In particular IO_FIQ_ACT always joins here: its post-write
         * fiq_ack hook is a crossing even if d->write declines it. */
        int blocked = m->intctrl_gate && (m->int_ctrl & 0x0Au) == 0x0Au;
        if (!parallel || !controller_blocked_local_access(mach, d, ctx, m->model,
                                                addr, 1, value, blocked)) {
            if (parallel) (void)dsp_domain_sync_access(mach, DSP_SYNC_BUS_WRITE, addr, (unsigned)size);
            DspHostServices svc = machine_dsp_services(mach);
            if (d->write(ctx, &svc, addr, size, value)) return;
        } } }
    // Per-model bus transport (BusOps): the early-MAD2 serial bus owns the external
    // 24C16 EEPROM I2C lines (0x20/0x24). NULL bus = memory-mapped MAD2 (most models).
    if (m->model->bus && m->model->bus->write && m->model->bus->write(m, addr, size, value)) return;
    if (addr < MMIO_BASE || addr >= MMIO_END) return;
    // LCD + CCONT routing is profile DATA: per-model ports (MAD2 GENSIO LCD 0x2E/0x6E +
    // CCONT 0x2C/START 0x2D; serial-bus LCD 0x2B/0x2C + CC_WR 0x2A). ONE implementation each
    // (: addressing as data). LCD is matched FIRST so serial-bus's LCD-cmd
    // 0x2C wins; the CCONT ports are model-correct (serial-bus ccont_w=0x2A) so no collision.
    {
        uint32_t off = addr - MMIO_BASE;
        if (m->model->flash_pins.vpp_mask && off == m->model->flash_pins.vpp_port)
            flash_set_vpp(&m->flash, m->mem, m->mem_mask, m->rtc_mono,
                (value & m->model->flash_pins.vpp_mask) == m->model->flash_pins.vpp_mask);
        if (off == m->model->lcd.io_data || off == m->model->lcd.io_cmd) {
            int is_data = (off == m->model->lcd.io_data);
            if (m->lcdlog_on)
                m->lcdlog[m->lcdlog_w++ % LCDLOG_N] =
                    (uint16_t)((value & 0xFF) | (is_data ? 0x100 : 0) |
                               ((size == 2 ? 1u : size == 4 ? 2u : 0u) << 9));
            if (is_data) lcd_data(&m->display, (uint8_t)value);
            else         lcd_command(&m->display, (uint8_t)value);
            return;
        }
        uint8_t ccont_wp = m->model->gensio.ccont_w ? m->model->gensio.ccont_w : IO_GENSIO_CCONT_W;
        uint8_t start_p  = m->model->gensio.start   ? m->model->gensio.start   : IO_GENSIO_START;
        if (off == ccont_wp) {   // CCONT reg-select / value
            machine_write_ccont_serial(mach, (uint8_t)value);
            return;
        }
        if (off == start_p)  { m->ccont.have_addr = 0; return; }          // begin transaction
        // Keypad ROW-select + ROW-direction writes — profile data (MAD2 0x28/0xA8,
        // serial-bus 0x31/0x2F; 0 -> MAD2 default). The core still RAM-backs the port (the
        // has_slide read of 0x28 consumes ram_value), so latching here + returning is
        // byte-identical to the old switch cases.
        uint8_t kp_row = m->model->keypad.row_port ? m->model->keypad.row_port : 0x28;
        uint8_t kp_dir = m->model->keypad.dir_port ? m->model->keypad.dir_port : 0xA8;
        if (off == kp_row) { m->keypad.row_sig = (uint8_t)value; return; }   // ROW signal
        if (off == kp_dir) { m->keypad.row_dir = (uint8_t)value; return; }   // ROW direction
    }
    switch (addr - MMIO_BASE) {
        case 0x01:                                              // MCU reset ctrl
            // bit2 = software reset/reboot request: every firmware reset path bl's the
            // universal reboot fn (3310 v5.79 = 0x2EEBAE) with a reason in r0; that fn
            // persists the reason byte to RAM at m->fw.reboot_reason, writes [0x20001]|=4,
            // then spins at `b .`. A rising bit-2 edge is the hardware reset request;
            // host recovery policy must never redirect CPU execution around this edge.
            if (((uint8_t)value & 0x04) && !(m->reset_ctrl & 0x04)) {
                uint32_t mask = m->mem_mask ? m->mem_mask : 0x00FFFFFFu;
                uint8_t reason = 0;
                if (m->fw.reboot_reason && m->mem) {
                    reason = m->mem[m->fw.reboot_reason & mask];
                }
                dg->reset_last_reason = reason;
                dg->reset_total++;
                dg->reset_counts[reason < 16 ? reason : 15]++;
                dg->reset_last_pc = 0;
                dg->reset_last_cpsr = 0;
                dg->reset_last_lr = 0;
                const char* source = "reset-request";
                // Reason 5 has the fatal handler's 3-word save at m->fw.reboot_save:
                //   [save+0] = interrupted LR (PC to resume at; bit0=Thumb for Thumb code)
                //   [save+4] = SPSR (CPSR to resume with)
                if (reason == 5 && m->fw.reboot_save && m->mem) {
                    uint32_t a = m->fw.reboot_save & mask;
                    const uint8_t* p = m->mem + a;
                    uint32_t saved_lr   = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16)
                                        | ((uint32_t)p[2] <<  8) |  (uint32_t)p[3];
                    uint32_t saved_spsr = ((uint32_t)p[4] << 24) | ((uint32_t)p[5] << 16)
                                        | ((uint32_t)p[6] <<  8) |  (uint32_t)p[7];
                    dg->reset_last_lr   = saved_lr;
                    dg->reset_last_pc   = saved_lr;
                    dg->reset_last_cpsr = saved_spsr;
                    source = "exc-return-context";
                }
                // Other reasons: use the entry-LR snapshot captured by the host when the
                // reboot fn (m->fw.reboot_fn) was entered — that's the caller's return
                // address before the noreturn fn's internal bl's destroyed it. The capture
                // must have happened within this reset attempt (reboot_entry_reason matches).
                else if (dg->reboot_entry_seen && dg->reboot_entry_reason == reason
                         && dg->reboot_entry_lr != 0) {
                    dg->reset_last_lr   = dg->reboot_entry_lr;
                    dg->reset_last_pc   = dg->reboot_entry_lr;
                    dg->reset_last_cpsr = dg->reboot_entry_cpsr;
                    source = "lr-return-context";
                }
                // Recovery metadata remains diagnostic only. Never rewrite PC/SP/CPSR.
                m->reset_request = 1;
                fprintf(stderr,
                        "[reset] CATCH reason=%u (#%llu) WARM-RESET REQUESTED\n",
                        (unsigned)reason,
                        (unsigned long long)dg->reset_counts[reason < 16 ? reason : 15]);
                // Post-mortem render — both branches. Captures the firmware's own narrative
                // (assertion ring + caller-site label + exception type for reason 5) into
                // dg->postmortem for the web crash panel and stderr-dump.
                mad2_render_postmortem(mach, reason, dg->reset_last_pc, dg->reset_last_cpsr,
                                        dg->reset_last_lr,
                                        source);
                fputs(dg->postmortem, stderr);
                // Consume the entry-LR snapshot; if another reset fires later it must
                // re-capture (an entry on a stale snapshot would resume in the wrong place).
                dg->reboot_entry_seen = 0;
            }
            m->reset_ctrl = (uint8_t)value;
            break;
        case IO_CTSI_WDT:   // CTSI watchdog shadow: ccont_reset_wdt writes 0x31 (kick),
            // ccont_poweroff writes 0x00 (clean power-off). Feed the dog / latch power-off.
            // Service-mode: a WDT=0 write is logged but doesn't latch power_off, so the
            // emulator keeps running and the engineer can fault-find a live device.
            wdt_kick(&m->wdt, m->rtc_mono, (uint8_t)value, /*cc=*/0);
            if ((uint8_t)value == 0x00) {
                if (m->wdt.service_mode) {
                    m->wdt.inhibited_count++;
                    if (m->verbose > 0) { m->verbose--; printf("    [wdt] CTSI WDT=0 inhibited by service mode (#%llu)\n", (unsigned long long)m->wdt.inhibited_count); }
                } else {
                    m->power_off = 1;
                }
            }
            break;
        case IO_PUP_FIQ8:   // ct_timer (FIQ8) ctrl: bit0 EN, bit1 ACT, bit2 MSK. timer_enable
            // (0x2E6D8C) sets EN + clears MSK; timer_disable (0x2E6D74) writes 0x04 (MSK set).
            // bit1 ACT is the HARDWARE interrupt-pending flag, WRITE-1-TO-CLEAR (ack): mad2 sets
            // it each centisecond (mad2_timers_tick) and the FIQ8 handler 0x2E6DD4 acks it by
            // writing ACT=1 ([0x20016]|=2). ACT must NOT latch set on a firmware write, or the
            // FIQ dispatch loop 0x2E6FBE re-reads it as active and re-dispatches forever -> no
            // yield -> reason-5 watchdog reboot (the old Stopwatch-Start crash; see
            //). So a write clears ACT (the ack); EN/MSK latch. FIQ5
            // (Timer1 overflow) is a SEPARATE interrupt acked via 0x20008 by handler 0x2E4418,
            // so it is not touched here (it used to be, from the old FIQ5/FIQ8 conflation).
            {
                int was_running = (m->fiq8_ctrl & 0x01u) && !(m->fiq8_ctrl & 0x04u);
                m->fiq8_ctrl = (uint8_t)(value & ~0x02u);        // EN/MSK latch; ACT never latches set
                int now_running = (m->fiq8_ctrl & 0x01u) && !(m->fiq8_ctrl & 0x04u);
                if (!now_running) {
                    m->fiq8_next_cyc = 0;
                } else if (!was_running || !m->fiq8_next_cyc) {
                    uint64_t period = DCT3_ARM_HZ / (m->fiq8_hz ? m->fiq8_hz : 100u);
                    m->fiq8_next_cyc = m->rtc_mono + (period ? period : 1u);
                }
            }
            break;
        case 0x18:
            mbus_ctrl_write(&m->mbus, (uint8_t)value, &m->fiq_pending);
            break;
        case 0x1A:   // MBUS TX data: load byte; loading clears TX-empty, and the byte
            // completes asynchronously at its monotonic deadline -> TX-empty/FIQ2.
            mbus_tx_latch(&m->mbus, (uint8_t)value, m->rtc_mono, &m->fiq_pending);
            break;
        case 0x15: {  // PUP control: bit5 = buzzer enable, bit4 = vibra enable
            if (!mach->buzzer_control_sink)
                emu_audio_render(m, machine_active_dsp(mach));   // flush PCM up to now at the OLD level -> sample-accurate onset/end
            uint8_t newOn = (uint8_t)((value >> 5) & 1);        // (MBUS baud bits stay in RAM)
            if (newOn && !m->buzz_on) {                         // rising edge: latch the chirp so a
                if (m->buzz_edges < 0xFF) m->buzz_edges++;      // sub-frame beep is never missed
                m->buzz_div_at_edge = m->buzz_div;
            }
            m->buzz_on  = newOn;
            publish_buzzer_control(mach);
            m->vibra_on = (uint8_t)((value >> 4) & 1);
            break;
        }
        case 0x1B: m->vibra_ctrl = (uint8_t)value; break;       // vibrator freq/mode
        case 0x1C:   // buzzer divider HIGH byte (IO_PUP_BUZ_FH = bfreq>>8), or full 16-bit if word-written.
            // MADos hw/buzzer.c writes FH(0x1C)=high, FL(0x1D)=low; freq = 13MHz/divider.
            if (!mach->buzzer_control_sink)
                emu_audio_render(m, machine_active_dsp(mach));   // flush at the OLD pitch before the divider changes
            if (size >= 2) m->buzz_div = (uint16_t)value;
            else m->buzz_div = (uint16_t)((m->buzz_div & 0x00FF) | ((uint16_t)((uint8_t)value) << 8));
            m->buzz_writes++;
            publish_buzzer_control(mach);
            break;
        case 0x1D:   // divider LOW byte (IO_PUP_BUZ_FL)
            if (!mach->buzzer_control_sink)
                emu_audio_render(m, machine_active_dsp(mach));
            m->buzz_div = (uint16_t)((m->buzz_div & 0xFF00) | (uint8_t)value);
            publish_buzzer_control(mach);
            break;
        case 0x1E: m->buzz_vol = (uint8_t)value; break;         // buzzer volume
        // Keypad ROW-select (MAD2 0x28 / serial-bus 0x31) + ROW-direction (MAD2 0xA8 /
        // serial-bus 0x2F) writes are handled above the switch as profile data
        // (keypad.row_port / keypad.dir_port). Confirmed against v5.30 fw keypad
        // init (pc 0x290D7A writes 0x2F=0x1F, 0x290D80 writes 0x31=0x00).
        case 0x6B:  // IM_C ack: the 8850 IRQ0 dispatcher (0x301728) / scan write 0x6B|=0x1F to
                    // service the matrix keypad interrupt -> clear the modeled source bit4.
            if (m->keypad.uif_irq) m->keypad.im_status &= (uint8_t)~0x10u;
            break;  // 3310-class: no-op (it writes 0x6B too but never reads the 0x2B source)
        case KEYPAD_SERIAL_SLIDE_MASK: // Serial IM_R masks and consumes the slide source.
            if (m->keypad.has_slide == KEYPAD_SLIDE_SERIAL_IRQ0 &&
                (value & KEYPAD_SERIAL_SLIDE_BIT))
                m->keypad.cover_int_pending = 0;
            break;
        case 0x69:  // IM_R ack: the cover (reed-switch) handler (0x301748) writes 0x69|=1 to
                    // service the slide interrupt -> clear the modeled cover source bit0.
            if (m->keypad.has_slide == KEYPAD_SLIDE_IRQ0) m->keypad.cover_int_pending = 0;
            break;
        case IO_SIM_TXD: case IO_SIM_RXD: case IO_SIM_UART_INT: case IO_SIM_CTRL:
        case IO_SIM_CLK_CTRL: case IO_SIM_TXD_LWM: case IO_SIM_RXD_QUE:
        case IO_SIM_RXD_FL: case IO_SIM_TXD_FL: case IO_SIM_TXD_QUE:
            sim_write(m, (uint8_t)(addr - MMIO_BASE), (uint8_t)value); break;   // SIM UART block
        case 0x20: {  // LCD enable on boards wired to McuGenIO.
            machine_audio_accessory_gpio_changed(mach);
            if (m->ccont.charger_present) machine_charger_control_changed(mach);
            if (!(m->model && (m->model->led.cobba_lcd_mask ||
                  (m->model->led.control_port && m->model->led.control_port != 0x20)))) {
                uint8_t lmask = (m->model && m->model->led.lcd_mask) ? m->model->led.lcd_mask : 0x08;
                m->led_lcd = (value & lmask) ? 1 : 0;
                if (m->model && m->model->led.single_backlight)
                    m->led_kbd = m->led_lcd;
            }
            break;
        }
        case 0x24:  // MCUGenIO direction. A driven pin can bias a held hook.
            machine_audio_accessory_gpio_changed(mach);
            if (m->ccont.charger_present &&
                (m->model->battery.charger_circuit == DCT3_CHARGER_CHAPS_GENIO ||
                 m->model->battery.charger_circuit == DCT3_CHARGER_CHAPS_GENIO2))
                machine_charger_control_changed(mach);
            break;
        case IO_PUP_PCMIO: case 0x32:
            machine_write_charger_control(mach, addr - MMIO_BASE, value);
            break;
        case 0x33:  // CTRL-I/O-3 bit1 = keypad LEDs on most models. On the serial keypad
                    // (keypad.reg33_im_c) 0x33 is instead IM_C, the keypad interrupt-MASK
                    // register — the scan ISR masks columns (|=0x1F) while scanning (fw
                    // 0x290C4C/0x290D2E) and the no-key path unmasks (&=0xE0) to re-arm (fw
                    // 0x25AF3A). It is RAM-backed, so the read returns the last write and the
                    // RMW works; don't hijack it as led_kbd there (every scan would flip the
                    // modeled LED state).
            if (m->ccont.charger_present) machine_charger_control_changed(mach);
            if (m->model && m->model->led.single_backlight &&
                m->model->led.control_port == 0x33) {
                uint8_t lmask = m->model->led.lcd_mask ? m->model->led.lcd_mask : 0x20;
                m->led_lcd = m->led_kbd = (value & lmask) ? 1 : 0;
            } else if (!(m->model && (m->model->led.cobba_kbd_mask ||
                                      m->model->keypad.reg33_im_c ||
                                      m->model->led.single_backlight))) {
                uint8_t kmask = (m->model && m->model->led.kbd_mask) ?
                                m->model->led.kbd_mask : 0x02;
                m->led_kbd = (value & kmask) ? 1 : 0;
            }
            break;
        // GENSIO CCONT write + START are routed above the switch as profile data
        // (gensio.ccont_w / gensio.start) — see the LCD+CCONT block.
        case IO_IRQ_ACT:  m->irq_pending &= ~(uint8_t)value; cc_int_update(&m->ccont, &m->irq_pending); break;  // write 1 to clear; CCONT line re-asserts IRQ2 if still pending
        case IO_FIQ_ACT: {
            uint8_t written = (uint8_t)value;
            uint8_t cleared = (uint8_t)(m->fiq_pending & written);
            m->fiq_pending &= (uint8_t)~written;
            /* Keep the controller authoritative: backends see the write
             * strobe and the actual pending 1->0 transition, never a direct
             * pointer into MAD2 state. */
            {
                const DspOps* d = machine_active_dsp(mach);
                if (d && d->fiq_ack) {
                    DspFiqAckEvent event = { written, cleared };
                    DspHostServices svc = machine_dsp_services(mach);
                    d->fiq_ack(machine_dsp_ctx(m, d), &svc, &event);
                }
            }
            // Level-triggered sources are recomputed on the ACK event itself.
            // This replaces the old per-instruction "re-raise" polling.
            if (cleared & (1u << 7)) simi_detect_ack(&m->sim, m->rtc_mono);
            if ((written & (1u << 6)) && (m->sim.uart_int & 0x70u)) // RXRDY|WWT|TXEMPTY
                mad2_raise_fiq(m, 6);
            if ((written & (1u << 2)) && mbus_fiq2_level(&m->mbus))
                mad2_raise_fiq(m, 2);
            break;
        }
        case IO_IRQ_MASK: m->irq_mask = (uint8_t)value; break;
        case IO_FIQ_MASK:
            machine_write_fiq_mask(mach, (uint8_t)value);
            break;
        case IO_INT_CTRL: m->int_ctrl = (uint8_t)value; break;
        case IO_T0_DIV: {
            // The physical Timer0 counter keeps its current value when the prescaler is
            // reprogrammed — only the FUTURE tick rate changes. Our count is an absolute
            // function of (rtc_mono, divider), so a divider change would make it jump
            // discontinuously (the 3310 ROM writes 0x0F=0xFF once at 0x2E4156: a raw 256x
            // drop). Recompute a continuity offset so the visible count is unchanged at the
            // instant of the write; post-change it advances at the new rate from there.
            uint8_t newdiv = (uint8_t)value;
            if (newdiv != (uint8_t)m->t0_div) {
                uint16_t before = m->t0_counter;
                uint64_t nd = (uint64_t)newdiv + 1;
                uint16_t after_raw = (uint16_t)((m->rtc_mono * DCT3_T0_HZ) / (DCT3_ARM_HZ * nd));
                m->t0_offset = (uint16_t)(before - after_raw);
            }
            m->t0_div = newdiv;
            break;
        }
        case IO_T0_DEST:
            if (size >= 2) m->t0_dest = (uint16_t)value;
            else m->t0_dest = (uint16_t)((m->t0_dest & 0xFF00) | (uint8_t)value);
            // No IRQ4 ack here: Timer0 expiry drives the OS scheduler tick on FIQ4
            // (handler 0x2E5276 acks I/O 0x08 bit4), NOT IRQ4 — IRQ4 is the DSP
            // mailbox doorbell (handler 0x2BCEF0; Blacksphere §8. §3's
            // "Timer0->IRQ4" is the wrong line). Acking line 4 on a Timer0
            // reprogram wiped a pending DSP doorbell before the core sampled it
            // (6110 HINT edges 25/26 lost at rtc ~79.848M, mailbox never cleared,
            // MDI parked after #26) — a race the byte-identical MDI bisection
            // exposed through timing alone.
            break;
        case IO_T0_DEST + 1:
            m->t0_dest = (uint16_t)((m->t0_dest & 0x00FF) | ((uint8_t)value << 8));
            break;
        case IO_PUP_GENOUT:
            // MCUGenOut4 selects the CHAPS voltage limit on early boards.
            if (m->model->battery.charger_circuit == DCT3_CHARGER_CHAPS_GENOUT) {
                if (m->ccont.charger_present) machine_charger_control_changed(mach);
                break;
            }
            /* fall through */
        default:
            // log fall-through MMIO writes (no explicit handler).
            if (getenv("MMIOAUDIT")) {
                uint8_t o = (uint8_t)(addr - MMIO_BASE);
                dg->mmio_audit_w[o]++;
                if (dg->mmio_audit_w[o] == 1) {
                    dg->mmio_audit_first_pc_w[o] = pc & 0xFFFFFFu;
                    dg->mmio_audit_first_val_w[o] = (uint8_t)value;
                }
            }
            break;
    }
}
