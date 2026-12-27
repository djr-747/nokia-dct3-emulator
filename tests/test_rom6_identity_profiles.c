// ROM6 identity profile contract: which models opt into the scan-located
// pre-boot flow.
//
// The flow (services/rom6_identity.c, edged in tools/boot_trace.c) locates
// the identity block by SCANNING the loaded EEPROM partition for the
// magic-framed PMM active block (rom6_identity_locate) — no per-model
// address exists anywhere in the path. ModelProfile.rom6_identity is the
// verified-set opt-in: 1 only for models whose active-block framing + record
// layout verified byte-identical (3310 measured; 8210/8850 framed magic in
// every v5.11-v5.31 image with the same frame words). Unverified ROM6 models
// stay at 0 (flow off), so the test names the set explicitly instead of
// sweeping the registry. It also pins the virgin-slot bake inputs the flow
// needs (14-digit imei14, valid MSID algo byte, described EEPROM base). The
// matrix below also pins the hardware-authority-confirmed RF board topology:
// The profiles below use HAGAR.
//
// Link-light on purpose: the descriptors are referenced directly (extern),
// so the registry in model.c and the DSP engines stay out. The profiles'
// .dsp pointer resolves to the stand-in below; this test pins descriptor
// fields, not engine behaviour.

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "models/model.h"
#include "models/mad2_sigs.h"
#include "services/cobba_serial.h"
#include "services/dct3_calcul.h"

// Stand-in for the ROM6 DSP engine: satisfies the profiles' .dsp reference
// without linking the engine. Never dereferenced here.
const DspOps mad2_dsp_rom6;

// Link-light stand-ins for the 5510's out-of-profile references (descriptor
// fields only, never dereferenced): its key lines (models/5510/keymap.c) and
// its EXT-UI bus peer (hw/extui/extui.c, which would drag in mbus).
#include "models/5510/keymap.h"
#include "models/5510/mu4.h"
#include "hw/extui/extui.h"
const KeyLine keylines_5510[1];
const Mu4Profile mu4_npm5;
const struct BusOps extui_bus_ops;
// Stand-ins for the NSK/NSB serial-bus profiles' descriptor references
// (never dereferenced here): the early-MAD2 serial bus and the ROM-4 HLE DSP.
const struct BusOps mad2_bus_serial;
const DspOps mad2_dsp_rom4;
const DspOps mad2_dsp_c54x;

extern const ModelProfile model_3310;
extern const ModelProfile model_8210;
extern const ModelProfile model_8850;
extern const ModelProfile model_3330;
extern const ModelProfile model_3350;
extern const ModelProfile model_3390;
extern const ModelProfile model_3395;
extern const ModelProfile model_3410;
extern const ModelProfile model_5210;
extern const ModelProfile model_5510;
extern const ModelProfile model_8250;
extern const ModelProfile model_8855;
extern const ModelProfile model_6210;
extern const ModelProfile model_6250;
extern const ModelProfile model_8890;
extern const ModelProfile model_8290;
extern const ModelProfile model_2100;
extern const ModelProfile model_5130;
extern const ModelProfile model_6130;
extern const ModelProfile model_6190;
extern const ModelProfile model_5110;
extern const ModelProfile model_5110i;

// Opted in, with the preconditions the scan-located flow needs: a described
// EEPROM partition to scan, and valid bake-branch identity inputs.
static void check_opted_in(const ModelProfile* p) {
    assert(p->rom6_identity);
    assert(p->mem.eeprom_base != 0u);
    assert(model_defaults_to_rom6(p));
    assert(p->identity.imei14 != NULL);
    assert(strlen(p->identity.imei14) == 14u);
    for (int i = 0; i < 14; ++i)
        assert(p->identity.imei14[i] >= '0' && p->identity.imei14[i] <= '9');
    assert(p->identity.msid[0] == 0x81 || p->identity.msid[0] == 0x82 ||
           p->identity.msid[0] == 0x83);
    {
        int nonzero = 0;
        for (int i = 0; i < 13; ++i) nonzero |= p->identity.msid[i];
        assert(nonzero);
    }
}

int main(void) {
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    const ModelProfile* verified[] = { &model_3310, &model_8210, &model_8850,
        &model_3330, &model_3350, &model_3410, &model_5210, &model_5510,
        &model_8250, &model_8855, &model_6210, &model_6250, &model_8890,
        &model_8290, &model_2100, &model_3390, &model_3395 };
    const char* names[] = { "3310", "8210", "8850",
        "3330", "3350", "3410", "5210", "5510",
        "8250", "8855", "6210", "6250", "8890",
        "8290", "2100", "3390", "3395" };
    const uint8_t expected_cobba[][4] = {
        {0x00, 0x33, 0x10, 0x42}, {0x00, 0x82, 0x10, 0x42},
        {0x00, 0x88, 0x50, 0x42}, {0x00, 0x33, 0x30, 0x42},
        {0x00, 0x33, 0x50, 0x42}, {0x00, 0x34, 0x10, 0x42},
        {0x00, 0x52, 0x10, 0x42}, {0x00, 0x55, 0x10, 0x42},
        {0x00, 0x82, 0x50, 0x42}, {0x00, 0x88, 0x55, 0x42},
        {0x00, 0x62, 0x10, 0x42}, {0x00, 0x62, 0x50, 0x42},
        {0x00, 0x88, 0x90, 0x42}, {0x00, 0x82, 0x90, 0x42},
        {0x00, 0x21, 0x00, 0x42}, {0x00, 0x33, 0x90, 0x42},
        {0x00, 0x33, 0x95, 0x42},
    };
    const Dsp54RfTopology topologies[] = {
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_HAGAR,
    };
    for (size_t i = 0; i < sizeof verified / sizeof *verified; ++i) {
        assert(!strcmp(verified[i]->name, names[i]));
        check_opted_in(verified[i]);
        uint8_t decoded[4], resolved[4];
        assert(calcul_decode_msid(verified[i]->identity.msid, NULL,
                                  decoded, NULL) != 0);
        assert(!memcmp(decoded, expected_cobba[i], sizeof decoded));
        assert(cobba_serial_resolve_msid(verified[i]->identity.msid,
                                         resolved) == 1);
        assert(!memcmp(resolved, expected_cobba[i], sizeof resolved));
        assert(verified[i]->rf_topology == topologies[i]);
        printf("[rom6id-prof] %s: identity flow on (eeprom_base 0x%x, rf_topology %d)\n",
               names[i], verified[i]->mem.eeprom_base,
               (int)verified[i]->rf_topology);
    }
    assert(model_6210.mem.eeprom_base == 0x005A0000u);
    assert(model_6210.mem.eeprom_size == 0x00060000u);
    assert(model_6250.mem.eeprom_base == 0x005A0000u);
    assert(model_6250.mem.eeprom_size == 0x00060000u);
    {
        static const uint8_t default_cobba[4] = { 0x00, 0x16, 0x00, 0x10 };
        uint8_t absent[13] = { 0 }, invalid[13] = { 0x80 }, resolved[4];
        assert(cobba_serial_resolve_msid(NULL, resolved) == 0);
        assert(!memcmp(resolved, default_cobba, sizeof resolved));
        assert(cobba_serial_resolve_msid(absent, resolved) == 0);
        assert(!memcmp(resolved, default_cobba, sizeof resolved));
        assert(cobba_serial_resolve_msid(invalid, resolved) == 0);
        assert(!memcmp(resolved, default_cobba, sizeof resolved));
    }
    {
        static const uint8_t key_5_only[4] = { 0x00, 0x23, 0x40, 0x10 };
        static const uint8_t key_6_only[4] = { 0x00, 0x16, 0x04, 0x56 };
        static const uint8_t key_both[4] = { 0x00, 0xAB, 0xCD, 0xEF };
        static const uint8_t key_explicit_defaults[4] = { 0x00, 0x16, 0x00, 0x10 };
        uint8_t resolved[4];

        setenv("DSP54_COBBA_REG5", "0x234", 1);
        unsetenv("DSP54_COBBA_REG6");
        assert(cobba_serial_resolve_msid(model_3410.identity.msid, resolved) == 0);
        assert(!memcmp(resolved, key_5_only, sizeof resolved));

        unsetenv("DSP54_COBBA_REG5");
        setenv("DSP54_COBBA_REG6", "0x456", 1);
        assert(cobba_serial_resolve_msid(model_3410.identity.msid, resolved) == 0);
        assert(!memcmp(resolved, key_6_only, sizeof resolved));

        setenv("DSP54_COBBA_REG5", "0xABC", 1);
        setenv("DSP54_COBBA_REG6", "0xDEF", 1);
        assert(cobba_serial_resolve_msid(model_3410.identity.msid, resolved) == 0);
        assert(!memcmp(resolved, key_both, sizeof resolved));

        setenv("DSP54_COBBA_REG5", "0x160", 1);
        setenv("DSP54_COBBA_REG6", "0x10", 1);
        assert(cobba_serial_resolve_msid(model_3410.identity.msid, resolved) == 0);
        assert(!memcmp(resolved, key_explicit_defaults, sizeof resolved));
        unsetenv("DSP54_COBBA_REG5");
        unsetenv("DSP54_COBBA_REG6");
    }
    // NSK serving-lattice coverage lives below; ROM6 overlays for
    // 8290/8855/8890 and the 5510 MMI52 wiring arrive with their own work
    // pieces and will extend these pins then.
    // NSK serving lattice (5130 NSK-1 / 6130 NSK-3): gen_sig-ported publish
    // heads (5130 @0x221EC6 base 0x10A8E0, 6130 @0x21B4A6 base 0x10ADE0 —
    // 87% fuzzy of the 5110/6110 heads) with the 0x80 store at +25, so the
    // fallbacks carry the ported cells and the +25 overlay self-heals sibling
    // NSK builds. State stays 0 (unlocated — same gap as 6110's MMI61).
    // 6190 (NSB-3) has its own NSB table below: the publish is an ORR-0x80 tail
    // inside the dispatch fn (not the NSK prologue head), so the shared NSK
    // entry would clean-miss. State stays 0 (unlocated — same gap as 6110's
    // MMI61 and the NSK line).
    assert(model_5130.sigs2 == MAD2_SIGS_MMI_NSK);
    assert(model_5130.n_sigs2 == MAD2_N_SIGS_MMI_NSK);
    assert(model_5130.fw.mmi_serving_state == 0x0010A8F9u && model_5130.fw.mmi_state == 0u);
    assert(model_5130.fw.mmi_serving_value == 0x80u);
    assert(model_5130.sigs2[0].sig.addend == 25);
    assert(model_6130.sigs2 == MAD2_SIGS_MMI_NSK);
    assert(model_6130.n_sigs2 == MAD2_N_SIGS_MMI_NSK);
    assert(model_6130.fw.mmi_serving_state == 0x0010ADF9u && model_6130.fw.mmi_state == 0u);
    assert(model_6130.fw.mmi_serving_value == 0x80u);
    assert(model_6130.sigs2[0].sig.addend == 25);
    // NSB serving latch (6190 NSB-3): display-struct byte 0x10AE26, resolved
    // from the ACTIVE `ldr r0,=cell; mov r1,#0x80; strb` store tail @0x21B880
    // (lit_off 12, addend 0 — the pool holds the absolute cell). The old
    // base+28 lattice (0x1089E0) never fires live headless. State stays 0
    // (unlocated — same gap as 6110's MMI61 and the NSK line).
    assert(model_6190.sigs2 == MAD2_SIGS_MMI6190);
    assert(model_6190.n_sigs2 == MAD2_N_SIGS_MMI6190);
    assert(model_6190.fw.mmi_serving_state == 0x0010AE26u && model_6190.fw.mmi_state == 0u);
    assert(model_6190.fw.mmi_serving_value == 0x80u);
    assert(model_6190.sigs2[0].sig.addend == 0);
    printf("[rom6id-prof] 5130/6130: NSK serving lattice pinned; 6190 NSB latch pinned\n");
    // NSE serving lattice (5110 NSE-1 / 5110i NSE-2): gen_sig-ported publish
    // head (5110 v5.30 @0x21FF68 base 0x109B60; 5110i v5.53 @0x224624 base
    // 0x10ABBC, self-scan UNIQUE) with the 0x80 publish at +29 and the state
    // cell at +39, so the fallbacks carry the ported cells and the overlay
    // self-heals sibling NSE builds.
    assert(model_5110.sigs2 == MAD2_SIGS_MMI_NSE);
    assert(model_5110.n_sigs2 == MAD2_N_SIGS_MMI_NSE);
    assert(model_5110.fw.mmi_serving_state == 0x00109B7Du && model_5110.fw.mmi_state == 0x00109B87u);
    assert(model_5110.fw.mmi_serving_value == 0x80u);
    assert(model_5110i.sigs2 == MAD2_SIGS_MMI_NSE);
    assert(model_5110i.n_sigs2 == MAD2_N_SIGS_MMI_NSE);
    assert(model_5110i.fw.mmi_serving_state == 0x0010ABD9u && model_5110i.fw.mmi_state == 0x0010ABE3u);
    assert(model_5110i.fw.mmi_serving_value == 0x80u);
    assert(!strcmp(model_5110i.sigs2[0].name, "mmi_serving_state"));
    assert(!strcmp(model_5110i.sigs2[1].name, "mmi_state"));
    assert(model_5110i.sigs2[0].sig.addend == 29);
    assert(model_5110i.sigs2[1].sig.addend == 39);
    printf("[rom6id-prof] 5110/5110i: NSE serving lattice pinned\n");
    // NAM-2 2100 restructured-FAID overlay: the shared FAID pattern misses the
    // drifted prologue (beq/mov-r0-#1 tail, ldr-r5 addend), so the 2100 line
    // carries its own sigs2 trio (check fn + stored-expected + addend cells).
    // Pins the wiring contract (names + FwAddrs targets + count macro); the
    // live boot sigdump proves the single-hit resolution on v5.84
    // (check 0x2FE8AE, expected 0x10FE7E, addend-cell 0x13FB6A).
    assert(model_2100.sigs2 != NULL);
    assert(model_2100.n_sigs2 == MAD2_N_SIGS_2100);
    assert(model_2100.n_sigs2 == 3);
    assert(!strcmp(model_2100.sigs2[0].name, "faid_check"));
    assert(!strcmp(model_2100.sigs2[1].name, "faid_expected"));
    assert(!strcmp(model_2100.sigs2[2].name, "faid_addend"));
    assert(model_2100.sigs2[0].field_off == offsetof(FwAddrs, faid_check));
    assert(model_2100.sigs2[1].field_off == offsetof(FwAddrs, faid_expected));
    assert(model_2100.sigs2[2].field_off == offsetof(FwAddrs, faid_addend));
    printf("[rom6id-prof] 2100: sigs2 overlay wired (3 faid entries)\n");
    return 0;
}
