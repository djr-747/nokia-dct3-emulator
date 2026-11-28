// 3610 memory-map agreement — regression test (native, gcc).
//
// Pins the 3610 (NAM-1 v5.11) profile geometry against the canonical flash
// partition map (, 3610 row):
//   4 MB device  [0x200000, 0x600000)
//   EEPROM/PMM   [0x550000, 0x600000)
// The on-hand v5.11 dump is a PARTIAL 0x350000-byte read (MCU+PPM) ending
// exactly at the EEPROM start, which corroborates the 0x550000 boundary.
//
// History: the scaffold first shipped with the 2100's 2 MB/top-64KB geometry
// (flash 0x350000, EEPROM 0x540000) copied over; the first boot spun forever
// polling flash status at 0x5FFF00 — outside the mapped array. The firmware's
// own flash-end constant (cmp r0, =0x600000 @0x170A1C) plus the partition-map
// row fixed it to 4 MB / 0x550000. If this test fails after a profile edit,
// the geometry regressed; look at the profile's .mem, not at the boot path.
//
// Link-light on purpose: the descriptor is referenced directly (extern), so
// the registry in model.c and the DSP engines stay out. The profile's .dsp
// pointer resolves to the stand-in below; never dereferenced here. No
// firmware files are read (firmware/ binaries are gitignored and may be
// absent); only profile constants are pinned.

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "models/model.h"
#include "models/mad2_sigs.h"   // MAD2_SIGS_2100 (shared 2100 FAID overlay)

// Stand-in for the ROM6 DSP engine: satisfies the profile's .dsp reference
// without linking the engine. Never dereferenced here.
const DspOps mad2_dsp_rom6;

extern const ModelProfile model_3610;

static int g_pass, g_fail;

#define CHECK(desc, cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s (line %d)\n", desc, __LINE__); } \
} while (0)

int main(void) {
    const ModelProfile *p = &model_3610;

    CHECK("name is 3610", p->name && strcmp(p->name, "3610") == 0);
    CHECK("flash base is DCT3 0x200000", p->mem.flash_base == 0x00200000u);
    CHECK("flash size is 4 MB (firmware 0x600000 end constant)",
          p->mem.flash_size == 0x00400000u);
    CHECK("boot entry is 0x200040", p->mem.boot_entry == 0x00200040u);
    CHECK("EEPROM base is 0x550000 (partition-map 3610 row)",
          p->mem.eeprom_base == 0x00550000u);
    CHECK("EEPROM size is 0xB0000 (0x550000..0x600000)",
          p->mem.eeprom_size == 0x000B0000u);
    CHECK("EEPROM partition ends at flash end",
          p->mem.eeprom_base + p->mem.eeprom_size ==
          p->mem.flash_base + p->mem.flash_size);
    CHECK("EEPROM base is above the partial-dump end (0x550000)",
          p->mem.eeprom_base == p->mem.flash_base + 0x00350000u);
    CHECK("ident match is NAM-1",
          p->ident.match && strcmp(p->ident.match, "NAM-1") == 0);
    // No length gate: the raw dump is 0x350000 bytes but padded/graft
    // derivatives are full 4 MB. NAM-1 (0x1FC header) is unique, so any
    // length with that header autodetects as 3610.
    CHECK("ident size is ungated (any length with NAM-1 header)",
          p->ident.flash_size == 0);
    CHECK("I/O window is ordered", p->mem.io_lo < p->mem.io_hi);
    CHECK("shares the 2100 FAID overlay",
          p->sigs2 == MAD2_SIGS_2100 && p->n_sigs2 == MAD2_N_SIGS_2100);
    CHECK("verdict byte located ([0x17FD74]+105)",
          p->fw.verdict == 0x0017FDDDu);
    CHECK("DSP self-test result flag located (accessor 0x3B927C, cmp==1)",
          p->fw.dsp_uploaded == 0x00142D88u);
    // x_mirror = 1: the 2026-10-30 CONTACT SERVICE boot rendered
    // segment-reversed (legible only after a horizontal flip), so the 3610
    // panel is wired reversed like the 5210. A 2100 scaffold re-sync must
    // not copy back the 2100's x_mirror = 0.
    CHECK("LCD panel is segment-reversed (x_mirror, pixel-proven)",
          p->lcd.x_mirror == 1);

    printf("3610 memmap: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail != 0;
}
