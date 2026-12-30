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
#include "hw/ccont/watchdog.h"

typedef struct CcontState {
    int      have_addr;       // a register address has been latched
    uint8_t  addr;            // selected CCONT register (0..15)
    uint8_t  regs[16];        // CCONT register model
    uint8_t  battery_removed; // open battery connector, independent of SIM presence
    uint16_t adc[8];          // A/D channels (2=Vbatt, 3=type, 4=temp, 5=charger)
    uint16_t adc_result;      // last 10-bit conversion, shared by registers 2 and 3
    int      adc_channel;     // A/D channel selected via CCONT reg00
    uint8_t  int_lines;       // reg 0x0E ready (bit 0) and pending causes (bits 1..7)
    uint8_t  int_mask;        // reg 0x0F (0=passed, 1=masked); reset = all masked
    uint8_t  charger_present; // debounced charger presence, for the INT3 edge
    uint8_t  charger_flags;    // Charger switch inputs and protection latch
    uint64_t reads, writes;   // transaction counters (diagnostic)
    uint8_t  reserved_ccw[80]; // Former per-register write history in saved images
} CcontState;

typedef struct RtcState {
    uint32_t base_sec;        // wall time at base_cyc, as total seconds
    uint64_t base_cyc;        // rtc_mono snapshot when the clock was last set
    uint64_t min_next;        // cycle-cached next-minute target (recomputed at edge)
    uint8_t  alr_armed;       // an alarm time has been programmed (0x0B/0x0C written)
    uint8_t  reserved;        // Retain offsets in existing machine snapshots
    uint8_t  alr_min;         // 0x0B wakeup minute
    uint8_t  alr_hr;          // 0x0C wakeup hour
    uint8_t  alr_fired;       // one-shot guard: alarm matched this armed window
    uint64_t alr_edges;       // count of RTC-ALR (INT7) interrupts raised (diagnostic)
    uint64_t alr_assert_cyc;  // Cycle of the pending INT7 edge, zero after ACK
    uint64_t writes;          // committed day or hour/minute loads
    uint32_t wr_pc;           // PC of the last RTC-reg write (diagnostic)
} RtcState;

// Seed register/ADC/cascade defaults from the profile facts (machine passes
// plain values; env overrides stay machine-side writing the public struct).
void ccont_init(CcontState *st, uint16_t vbatt, uint16_t bsi, uint16_t temp,
                uint16_t charger, uint8_t poweron_int);
// Machine-edge ports for the transaction entry points. Values are sampled at
// the call; pointers are raised, acknowledged or latched through.
typedef struct CcontPorts {
    uint8_t *irq_pending;  // raise/ack IRQ2 (cascade output)
    uint8_t *power_off;    // clean-shutdown latch (reg 0x05 WDT=0, non-service)
    uint32_t io_pc;        // attributing PC of the in-progress MMIO write
    const uint8_t *adc_route; // board wiring, zero entries select the channel directly
} CcontPorts;

// Switched VR1 output, routed to VIRDA on NPE-3 and NHM-3.
enum { CCONT_VR1_REG = 0x04, CCONT_VR1_SW = 0x04 };
static inline bool ccont_vr1_on(const CcontState *cc) {
    return (cc->regs[CCONT_VR1_REG] & CCONT_VR1_SW) != 0;
}

enum { CCONT_INT_SECOND = 0x10, CCONT_INT_MINUTE = 0x20, CCONT_INT_ALARM = 0x80 };
uint32_t ccont_rtc_seconds(const RtcState *rtc, uint64_t mono);
// The battery divider can be partway through a second at CPU cycle zero.
uint64_t ccont_rtc_next_second(const RtcState *rtc, uint64_t mono);
// Absolute cycle of the next matching minute carry, UINT64_MAX if disarmed.
uint64_t ccont_rtc_alarm_cycle(const RtcState *rtc);
// Latch elapsed minute and alarm edges, then update IRQ2.
uint64_t ccont_rtc_advance(CcontState *st, RtcState *rtc, uint64_t mono,
                           uint8_t *irq_pending);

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
// GENSIO transaction halves: address-then-value read / write.
uint8_t ccont_read(CcontState *st, const RtcState *rtc, uint64_t mono);
void    ccont_byte(CcontState *st, RtcState *rtc, WdtState *wdt, uint64_t mono,
                   const CcontPorts *ports, uint8_t b);

#endif // HW_CCONT_CCONT_H
