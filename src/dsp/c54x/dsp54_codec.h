/* COBBA's 8 kHz serial link to McBSP0. */
#ifndef DSP54_CODEC_H
#define DSP54_CODEC_H

#include "dsp54_cobba_registers.h"
#include "dsp54_bridge_ctsi_registers.h"
#include <stdbool.h>
#include <stdint.h>

struct Dsp54;
struct Mad2;
struct Mu4Board;

/* Borrowed only for an active frame. The saved clock remains in the
 * handset and requires no pointers or accessory binding. */
typedef struct {
    struct Dsp54 *core;
    struct Mad2 *handset;
    struct Mu4Board *mu4;
    const Dsp54CobbaRegs *regs;
    bool rom56;
} Dsp54CodecPort;

typedef struct {
    uint64_t due;  /* Original frame timestamp, zero when no frame fires. */
    uint64_t next;
} Dsp54CodecEvent;

/* Only a disabled, disarmed receiver has no sample edge. On either RRST
 * transition the ordinary tick must arm or clear the free-running grid. */
static inline uint64_t c54x_cobba_quiet_deadline(int enabled, uint64_t next)
{
    if (enabled)
        return next;
    return next ? 0 : UINT64_MAX;
}

static inline Dsp54CodecEvent dsp54_codec_schedule(bool enabled, uint64_t deadline,
                                                     uint64_t now, uint64_t period)
{
    /* RRST gates the receiver. On enable the first frame is strictly
     * after now, on the grid anchored at power-on. Late service delivers
     * one frame at its original timestamp and skips missed periods. */
    if (!enabled)
        return (Dsp54CodecEvent){0};
    if (now < deadline)
        return (Dsp54CodecEvent){ .next = deadline };
    return (Dsp54CodecEvent){
        .due = deadline,
        .next = ctsi_frame_roll_strict(deadline, now, period),
    };
}

bool dsp54_codec_boot_echo(struct Dsp54 *core, uint64_t host_cycle, uint64_t *first_echo);
uint16_t dsp54_codec_input(bool alaw, bool present, int16_t sample);
void dsp54_codec_output(Dsp54CodecPort port, uint16_t word, uint64_t cycle);
uint16_t dsp54_codec_transfer(Dsp54CodecPort port, uint64_t cycle);

#endif
