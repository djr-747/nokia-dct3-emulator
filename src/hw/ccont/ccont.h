/* CCONT power/RTC/ADC/watchdog chip (refactor Phase 10): owned state.
 *
 * The CCONT owns the register file, the A/D channels, the interrupt cascade,
 * the wall-clock RTC, and the watchdog. The machine holds one of each by
 * value inside Mad2; the Phase-10 entry points take these structs (never
 * Mad2). Scheduler-owned edges (second/minute targets, delivery counters,
 * the monotonic clock) stay machine-side.
 */
#ifndef HW_CCONT_CCONT_H
#define HW_CCONT_CCONT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct CcontState {
    int      have_addr;       // a register address has been latched
    uint8_t  addr;            // selected CCONT register (0..15)
    uint8_t  regs[16];        // CCONT register model
    uint8_t  battery_removed; // open battery connector, independent of SIM presence
    uint16_t adc[8];          // A/D channels (2=Vbatt, 3=type, 4=temp, 5=charger)
    uint16_t adc_result;      // last 10-bit conversion, shared by registers 2 and 3
    int      adc_channel;     // A/D channel selected via CCONT reg00
    uint8_t  int_lines;       // reg 0x0E pending (firmware clears via write-1)
    uint8_t  int_mask;        // reg 0x0F (0=passed, 1=masked); reset = all masked
    uint8_t  charger_present; // debounced charger presence, for the INT3 edge
    uint8_t  charger_flags;    // Charger switch inputs and protection latch
    uint64_t reads, writes;   // transaction counters (diagnostic)
    uint32_t ccw_count[16];   // per-reg write count
    uint8_t  ccw_last[16];    // per-reg last value written
} CcontState;

typedef struct RtcState {
    uint32_t base_sec;        // wall time at base_cyc, as total seconds
    uint64_t base_cyc;        // rtc_mono snapshot when the clock was last set
    uint64_t min_next;        // cycle-cached next-minute target (recomputed at edge)
    uint8_t  alr_armed;       // an alarm time has been programmed (0x0B/0x0C written)
    uint8_t  alr_enabled;     // RTCALARM env knob: actually assert INT7 (cached at init)
    uint8_t  alr_min;         // 0x0B wakeup minute
    uint8_t  alr_hr;          // 0x0C wakeup hour
    uint8_t  alr_fired;       // one-shot guard: alarm matched this armed window
    uint64_t alr_edges;       // count of RTC-ALR (INT7) interrupts raised (diagnostic)
    uint64_t alr_assert_cyc;  // rtc_mono when INT7 was asserted (un-ack auto-release)
    uint64_t writes;          // count of firmware writes to RTC regs 0x07-0x0A
    uint32_t wr_pc;           // PC of the last RTC-reg write (diagnostic)
} RtcState;

typedef struct WdtState {
    uint8_t  reg;             // I/O 0x20003 IO_CTSI_WDT shadow (0x00 = power-off)
    uint8_t  cc;              // CCONT reg 0x05 watchdog value (CCONT-side kick mirror)
    uint64_t kicks;           // count of watchdog kicks (firmware fed the dog)
    uint64_t last_kick_cyc;   // rtc_mono snapshot at the last kick
    uint64_t deadline_cyc;    // explicit starvation deadline (0 = inactive)
    uint64_t starved;         // diagnostic: windows elapsed with no kick
    uint8_t  reset_armed;     // WDTRESET env knob: reset/halt on time-out (cached at init)
    uint8_t  tripped;         // latched: the watchdog time-out fired (diagnostic)
    uint8_t  disabled;        // WDT disabled via reg-0x05 = 0x3F; starvation paused
    uint64_t window_cyc;      // starvation window in cycles = reload seconds x ARM clock
    uint8_t  service_mode;    // WDTSERVICE env knob: WDT=0 logged, not latched (init)
    uint64_t inhibited_count; // count of WDT=0 writes ignored due to service mode
} WdtState;

// Seed register/ADC/cascade defaults from the profile facts (machine passes
// plain values; env overrides stay machine-side writing the public struct).
void ccont_init(CcontState *st, uint16_t vbatt, uint16_t bsi, uint16_t temp,
                uint16_t charger, uint8_t poweron_int);
// Seed the watchdog env knobs (register state zeroed with the machine).
void wdt_init(WdtState *st, int service_mode, int reset_armed);

// Machine-edge ports for the transaction entry points. Values are sampled at
// the call; pointers are raised/acked, counted down, or latched through.
typedef struct CcontPorts {
    uint8_t *irq_pending;  // raise/ack IRQ2 (cascade output)
    uint8_t *power_off;    // clean-shutdown latch (reg 0x05 WDT=0, non-service)
    uint8_t *clk_gates;    // reg 0x0D clock-gate shadow
    int     *verbose;      // countdown transaction log knob (host-owned)
    uint32_t io_pc;        // attributing PC of the in-progress MMIO write
    uint64_t dsp_steps;    // step counter (CCLOG write-path correlation)
    const uint8_t *adc_route; // board wiring, zero entries select the channel directly
} CcontPorts;

// Re-evaluate the CCONT interrupt cascade onto IRQ2 (level-driven).
void cc_int_update(CcontState *st, uint8_t *irq_pending);
enum { CCONT_CHARGER_PRESENT_ADC = 0x100 };

// CHAPS ICHAR from CCONT PWM and the board's charge cut, voltage limit,
// and sense divider inputs. The direct US8 and loaded ACP-8 paths also
// model the adapter voltage sampled by CCONT.
uint16_t ccont_chaps_current(CcontState *st, int cut, int high_limit, int sense_divider,
                            int direct_us8, int measure_acp8_load);
void ccont_charger_select_acp9(CcontState *st, bool selected);
bool ccont_charger_acp9_selected(const CcontState *st);
// NSE-8 PSCC. BSI ADC sees Vchout, above VBATT by the drop across R137.
enum { PSCC_VBATT_CUTOFF = 737 }; // First 4.7 mV ADC step above 3.46 V
void ccont_pscc_init(CcontState *st);
int ccont_pscc_control(CcontState *st, int cut_pin, int high);
uint16_t ccont_pscc_sense_drop(CcontState *st);
// Kick the watchdog (cc = CCONT-reg path, else CTSI shadow) at cycle mono.
void wdt_kick(WdtState *wdt, uint64_t mono, uint8_t value, int cc);
// GENSIO transaction halves: address-then-value read / write.
uint8_t ccont_read(CcontState *st, const RtcState *rtc, uint64_t mono,
                   uint32_t io_pc, int *verbose);
void    ccont_byte(CcontState *st, RtcState *rtc, WdtState *wdt, uint64_t mono,
                   const CcontPorts *ports, uint8_t b);

#endif // HW_CCONT_CCONT_H
