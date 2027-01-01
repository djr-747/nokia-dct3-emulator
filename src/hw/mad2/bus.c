// MAD2 MMIO router for the 0x20000 I/O window, extracted from mad2.c.
// Public entry points are in mad2.h; offsets and clocks are in hw/mad2/mmio.h.

#include "hw/mad2/mad2.h"
#include "machine/machine.h" // Dct3Machine / MachineDiag ownership (10A)
#include "machine/dsp_domain.h" // gated-frontier sync for DSP transactions
#include "dsp/host/dsp_hpi.h"
#include "hw/mad2/mmio.h"
#include "hw/sim/sim.h"
#include "host/audio.h"     // emu_audio_render — flush the buzzer voice on register writes

#include <stdio.h>
#include <string.h>

#include "bus_internal.h"

static uint32_t read_ram(RegisterAudit *audit, uint32_t pc, uint32_t addr, uint32_t value)
{
    (void)audit;
    (void)pc;
    (void)addr;
    return value;
}

static void write_ram(RegisterAudit *audit, uint32_t pc, uint32_t addr, uint32_t value)
{
    (void)audit;
    (void)pc;
    (void)addr;
    (void)value;
}

void mad2_display_write(DisplayState *display, bool data, int size, uint32_t value)
{
    (void)size;
    if (data) lcd_data(display, (uint8_t)value);
    else lcd_command(display, (uint8_t)value);
}

RegisterPorts mad2_register_ports(void)
{
    return (RegisterPorts){read_ram, write_ram, mad2_display_write};
}

uint32_t mad2_read(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value) {
    Dct3Machine* mach = (Dct3Machine*)ctx;   // hook ctx is the owning machine (10A-5)
    Mad2* m = &mach->mad2;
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
            if (mach->dsp_composition == DSP_COMPOSITION_HLE && svc.mem.base) {
                uint32_t hpi = dsp_hpi_host_address(addr, m->model->dsp_hpi_alias_base);
                if (dsp_hpi_host_contains(hpi) && (hpi != addr || size == 1)) {
                    uint32_t data = hpi_ram_read(svc.mem, hpi, size), result;
                    if (d->read(ctx, &svc, size == 1 ? hpi & ~1u : hpi,
                                size == 1 ? 2 : size, data, &result)) data = result;
                    return size == 1 ? dsp_hpi_read_lane(hpi, size, (uint16_t)data) : data;
                }
            }
            uint32_t out; if (d->read(ctx, &svc, addr, size, ram_value, &out)) return out;
        } } }
    // The external EEPROM owns its GENIO lines independently of GENSIO.
    if (m->model->bus && m->model->bus->read) {
        uint32_t out;
        if (m->model->bus->read(m, addr, size, ram_value, &out)) return out;
    }
    if (addr >= MMIO_BASE && addr < MMIO_END) {
        const GensioSpec *serial = &m->model->gensio;
        uint32_t off = addr - MMIO_BASE;
        if (off == (serial->status ? serial->status : IO_GENSIO_STATUS))
            return m->gensio.status;
        if (off == (serial->ccont_r ? serial->ccont_r : IO_GENSIO_CCONT_R)) {
            uint8_t data = gensio_consume(&m->gensio, m->rtc_mono);
            peripheral_schedule(&m->peripherals, m->gensio.deadline);
            return data;
        }
        // Keypad COLUMN read — port is profile DATA (MAD2 0x2A / serial-bus 0x30; 0 -> 0x2A).
        uint8_t kp_col = m->model->keypad.col_port ? m->model->keypad.col_port : 0x2A;
        if ((addr - MMIO_BASE) == kp_col) { m->keypad.reads++; return kbd_cols(&m->keypad); }
        switch (addr - MMIO_BASE) {
            case 0x00: {  // Read-only MAD2 revision, also copied to the DSP and NetMonitor.
                // Measured A1 on 3310 v5.79. Zero keeps the legacy RAM fallthrough.
                uint8_t revision = model_dsp_board(m->model, m->board_protocol).asic_version;
                if (revision) return revision;
                break;
            }
            case 0x01: return m->reset_ctrl;             // MCU reset control and cause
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
                    if (m->model->board.io2_sampled || m->model->asic.dsp_reset_held)
                        return m->model->asic.dsp_reset_held;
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
            case IO_FIQ_ACT:
                return size == 2 ? ((uint32_t)m->fiq_pending << 8) | m->irq_pending
                                 : m->fiq_pending;
            case IO_IRQ_MASK: return m->irq_mask;
            case IO_FIQ_MASK: return m->fiq_mask;
            /* Firmware saves/restores this latch in nested critical sections.
             * Hiding disable bits would reopen the outer section on restore. */
            case IO_INT_CTRL: return m->int_ctrl;
            case IO_ACCESSORY:
                if (size == 1) return machine_audio_accessory_input(mach, ram_value);
                break;
            case IO_T0_DIV: return ctsi_t0_countdown(&m->t0, m->rtc_mono);
            case IO_T0_VAL: case IO_T0_VAL + 1:
            case IO_SLEEP_CTR: case IO_SLEEP_CTR + 1:
                return counter_read(&m->t0, m->model, m->rtc_mono,
                                    io_interval(m->model->board.timing, m->mem, m->mem_mask),
                                    addr, size);
            case IO_T0_DEST: case IO_T0_DEST + 1:
                return timer_read(m->t0.dest, addr, size);
            case IO_SLEEP_CTR + 2: case IO_SLEEP_CTR + 3:
                return timer_read(mad2_sleep_top(m->model), addr, size);
            case IO_CTSI_WDT: return wdt_read_mad(&m->wdt, m->rtc_mono);
            case IO_PUP_FIQ8: return m->fiq8_ctrl;        // centisecond activity
            default:
                return m->ports.read_ram(&mach->bus.audit, pc, addr, ram_value);
        }
    }
    return ram_value;
}

void mad2_write(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    Dct3Machine* mach = (Dct3Machine*)ctx;   // hook ctx is the owning machine (10A-5)
    Mad2* m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    if (addr >= m->model->mem.flash_base &&
        addr < m->model->mem.flash_base + m->model->mem.flash_size) {
        flash_advance_to(&m->flash, m->mem, m->mem_mask, m->rtc_mono);
        flash_write(&m->flash, m->mem, m->mem_mask, addr, value, size);
        peripheral_schedule(&m->peripherals, m->flash.deadline);
        return;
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
            if (mach->dsp_composition == DSP_COMPOSITION_HLE && svc.mem.base) {
                uint32_t hpi = dsp_hpi_host_address(addr, m->model->dsp_hpi_alias_base);
                if (dsp_hpi_host_contains(hpi) && (hpi != addr || size == 1)) {
                    hpi_ram_write(svc.mem, hpi, size, value);
                    if (size == 1) {
                        size = 2;
                        hpi &= ~1u;
                        value = hpi_ram_word(svc.mem, hpi);
                    }
                    addr = hpi;
                }
            }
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
        if (m->model->lcd.controller != LCD_RTE2HJ &&
            (off == m->model->lcd.io_data || off == m->model->lcd.io_cmd)) {
            m->ports.display(&m->display, off == m->model->lcd.io_data, size, value);
            return;
        }
        uint8_t ccont_wp = m->model->gensio.ccont_w ? m->model->gensio.ccont_w : IO_GENSIO_CCONT_W;
        uint8_t start_p  = m->model->gensio.start   ? m->model->gensio.start   : IO_GENSIO_START;
        if (off == start_p) {
            m->gensio.config = (uint8_t)value;
            m->gensio.period = 0;
            m->gensio.status = GENSIO_IDLE;
            m->gensio.deadline = 0;
            m->ccont.have_addr = 0;
            return;
        }
        if (off == ccont_wp) {
            GensioState *port = &m->gensio;
            if (port->status == GENSIO_TX || port->status == GENSIO_RX)
                return;
            const bool read = !m->ccont.have_addr && (value & 4u);
            m->ccont_serial->write(mach, pc, (uint8_t)value);
            if (read) {
                port->command_pc = pc;
                /* Only the fitted clock and matching BusC establish the
                 * instruction-to-serial clock ratio. Latch it at the command. */
                const Dct3BusTiming *timing = m->model->board.timing;
                port->period = port->config == 0x25 &&
                    dct3_bus_matches(timing, m->mem, m->mem_mask)
                    ? timing->gensio25 : 0;
                if (port->period) {
                    port->status = GENSIO_TX;
                    port->deadline = m->rtc_mono + GENSIO_PERIODS_PER_PHASE * port->period;
                    peripheral_schedule(&m->peripherals, port->deadline);
                } else {
                    port->status = GENSIO_RX;
                    port->deadline = m->rtc_mono;
                    gensio_advance(port, &m->ccont, &m->rtc, m->model->gensio.rx_ready,
                                   m->rtc_mono, m->ccont_serial);
                }
            }
            return;
        }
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
            // A read/modify/write can request another reset with the
            // previous software cause still set. Suppress only a repeated
            // assertion of the same pending command.
            if (((uint8_t)value & MAD2_RESET_SOFTWARE) &&
                (!(m->reset_ctrl & MAD2_RESET_SOFTWARE) || !m->reset_request)) {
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
                m->reset_request = MAD2_RESET_SOFTWARE;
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
        case IO_CTSI_WDT:
            wdt_write_mad(&m->wdt, m->rtc_mono, (uint8_t)value);
            peripheral_schedule(&m->peripherals, m->wdt.deadline_cyc);
            if (m->wdt.tripped) m->reset_request = MAD2_RESET_WATCHDOG;
            break;
        case IO_PUP_FIQ8: {
            /* EN starts the 100 Hz clock. MSK gates delivery only. ACT
             * survives control changes until firmware writes a one. */
            uint8_t pending = (uint8_t)(m->fiq8_ctrl & ~value & 2u);
            m->fiq8_ctrl = (uint8_t)((value & ~2u) | pending);
            if (!(value & 1u))
                m->fiq8_next_cyc = 0;
            else if (!m->fiq8_next_cyc) {
                m->fiq8_next_cyc = m->rtc_mono + MAD2_ACTIVITY_PERIOD;
                peripheral_schedule(&m->peripherals, m->fiq8_next_cyc);
            }
            break;
        }
        case 0x18:
            mbus_ctrl_write(&m->mbus, (uint8_t)value, &m->fiq_pending);
            break;
        case 0x1A:   // MBUS TX data: load byte; loading clears TX-empty, and the byte
            // completes asynchronously at its monotonic deadline -> TX-empty/FIQ2.
            mbus_tx_latch(&m->mbus, (uint8_t)value, m->rtc_mono, &m->fiq_pending);
            if (m->model->lcd.controller == LCD_RTE2HJ)
                m->mbus.deadline_cyc = m->rtc_mono + MBUS_CHAR_9600_RTC;
            peripheral_schedule(&m->peripherals, mbus_next_wake(&m->mbus));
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
        case IO_IRQ_ACT:
        case IO_FIQ_ACT: {
            /* A big-endian STRH acknowledges FIQ in the high byte and IRQ in the low. */
            const int irq_only = addr == MMIO_BASE + IO_IRQ_ACT;
            if (irq_only || size == 2) {
                m->irq_pending &= (uint8_t)~value;
                cc_int_update(&m->ccont, &m->irq_pending);
                if (irq_only) break;
            }
            uint8_t written = (uint8_t)(size == 2 ? value >> 8 : value);
            uint8_t cleared = (uint8_t)(m->fiq_pending & written);
            m->fiq_pending &= (uint8_t)~written;
            if (cleared & 0x10u) {
                ctsi_t0_rearm(&m->t0, m->rtc_mono, true);
                peripheral_limit(&m->peripherals, m->t0.sample);
            }
            /* A strobe can post a request even with no pending bit to clear. */
            const DspOps* d = machine_active_dsp(mach);
            if (d && d->fiq_ack) {
                DspFiqAckEvent event = { written, cleared };
                DspHostServices svc = machine_dsp_services(mach);
                d->fiq_ack(machine_dsp_ctx(m, d), &svc, &event);
            }
            // Recompute level-triggered sources on acknowledgement.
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
        case IO_INT_CTRL: {
            const uint8_t old = m->int_ctrl;
            m->int_ctrl = interrupt_control(old, (uint8_t)value);
            /* M6.matrix saved the flags of the next Thumb instruction
             * after opening the master FIQ gate. Count the end of STRB
             * and the next instruction. A disable takes effect at once. */
            if (m->int_ctrl & 2u)
                m->fiq_enable_steps = 0;
            else if ((old & 2u) && size == 1 && m->intctrl_gate &&
                     io_interval(m->model->board.timing, m->mem, m->mem_mask))
                m->fiq_enable_steps = 2;
            break;
        }
        case IO_T0_DIV:
            ctsi_t0_write_div(&m->t0, m->rtc_mono, (uint8_t)value);
            peripheral_limit(&m->peripherals, m->t0.reload);
            break;
        case IO_T0_DEST: case IO_T0_DEST + 1:
            if (size == 1)
                value = (addr & 1u) ? (m->t0.dest & 0xff00u) | (uint8_t)value
                                    : (m->t0.dest & 0x00ffu) | ((uint8_t)value << 8);
            /* The memory hook runs at instruction entry. A pulse during
             * STRH still samples the previous comparator (M3.rearm2). */
            m->t0.next_dest = (uint16_t)value;
            if (size == 2 && !(addr & 1u) &&
                io_interval(m->model->board.timing, m->mem, m->mem_mask)) {
                m->t0.dest_pending = 1;
                peripheral_limit(&m->peripherals, m->rtc_mono);
            } else {
                ctsi_t0_commit_dest(&m->t0, m->rtc_mono, &m->fiq_pending);
                peripheral_limit(&m->peripherals, m->t0.sample);
            }
            break;
        case IO_PUP_GENOUT:
            // MCUGenOut4 selects the CHAPS voltage limit on early boards.
            if (m->model->battery.charger_circuit == DCT3_CHARGER_CHAPS_GENOUT) {
                if (m->ccont.charger_present) machine_charger_control_changed(mach);
                break;
            }
            /* fall through */
        default:
            m->ports.write_ram(&mach->bus.audit, pc, addr, value);
            break;
    }
}
