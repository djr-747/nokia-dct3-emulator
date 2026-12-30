#ifndef DCT3_WEB_DIAGNOSTICS_H
#define DCT3_WEB_DIAGNOSTICS_H

#include <stdint.h>

#include "core/dct3_core.h"

struct Dct3Machine;
void web_diag_bind_machine(struct Dct3Machine *machine, DCT3Core *core, const int64_t *step);
void dct3_web_lcdlog_on(int enabled);
double dct3_web_lcdlog_w(void);
int dct3_web_lcdlog_at(double i);

/* Only instruction snapshots need pre-execution state. */
void web_diag_step(struct ARMCore* cpu, uint8_t* mem, uint32_t mem_mask);

void dct3_web_snap_clear(void);
void dct3_web_snap_watch(int slot, uint32_t pc);
void dct3_web_snap_range(int slot, uint32_t addr, int len);
double dct3_web_snap_count(void);
uint32_t dct3_web_snap_pc(int i);
double dct3_web_snap_step(int i);
uint32_t dct3_web_snap_reg(int i, int r);
uint32_t dct3_web_snap_cpsr(int i);
uint32_t dct3_web_snap_string_addr(int i);
uint32_t dct3_web_snap_string_byte(int i, int b);
uint32_t dct3_web_snap_range_addr(int i, int r);
uint32_t dct3_web_snap_range_len(int i, int r);
uint32_t dct3_web_snap_range_byte(int i, int r, int b);

uint32_t dct3_web_wrrange_count(void);
uint32_t dct3_web_wrrange_dropped(void);
void dct3_web_wrrange_on(uint32_t addr, uint32_t len);
uint32_t dct3_web_wrrange_addr(int i);
uint32_t dct3_web_wrrange_size(int i);
uint32_t dct3_web_wrrange_pc(int i);
uint32_t dct3_web_wrrange_step(int i);
uint32_t dct3_web_wrrange_old(int i);
uint32_t dct3_web_wrrange_new(int i);

#endif
