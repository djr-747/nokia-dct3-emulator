// eeprom_provision — external-EEPROM factory-provisioning service. See eeprom_provision.h.
//
// This owns ALL load-time provisioning of the external 24Cxx EEPROM so the MAD2 load path
// (ext_eeprom.c) stays pure transport. The checksum/latch fix-ups were moved here verbatim
// from ext_eeprom.c (byte-identical behaviour); the FAID identity provisioning is new.
//
// FAID / factory-identity: reverse-engineered and first solved for the 3210 by Gareth Davidson
// (bitplane), github.com/bitplane/nokia-dct3-re — +
// tools/make_eeprom_profile.py. The firmware transforms, offsets, checksum algorithms and the
// IMEI check-digit routine are his; this is a C port into the emulator's load path, driven by a
// per-model ModelProfile.eeprom_faid descriptor so any external-EEPROM model can opt in.

#include "hw/mad2/mad2.h"
#include "models/model.h"
#include "services/eeprom_provision.h"
#include "services/dct3_calcul.h"
#include "services/cobba_serial.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---- FAID identity provisioning ------------------------------------------------------------

// Firmware 0x265244 (3210 v6.00): the standard Luhn check digit over the first 14 IMEI digits.
static unsigned faid_imei_check_digit(const char* first14) {
    unsigned total = 0;
    for (int i = 0; i < 14; ++i) {
        unsigned d = (unsigned)(first14[i] - '0');
        unsigned v = (i & 1) ? d * 2u : d;
        total += v / 10u + v % 10u;
    }
    return (10u - (total % 10u)) % 10u;
}

// The security-level byte the firmware installs itself when the stored setting reads
// "not configured" (5110 v5.30 0x270318: `mov r0,#17` -> level cell -> recompute the
// stored checksum -> write it back as record 0x070A). The identity checksum has to be
// summed against the SAME value or the validator rejects it on the next boot.
#define FAID_SECLEVEL_DEFAULT 0x11u

// Expand the 14 BCD identity digits at identity_off into the 15-character ASCII IMEI the
// firmware hashes, and return its 16-bit byte sum. This mirrors firmware 0x258798 selector
// 3 (BCD -> ASCII digits, then the Luhn check digit at index 14) feeding 0x28019C (byte 15
// zeroed) and the plain 16-bit sum 0x283194 — the 5110 v5.30 chain; every ROM-4 build has
// the same three functions. Returns 0 when no identity slot is declared.
static unsigned faid_identity_sum(const struct Mad2* m, const EepromFaid* f) {
    if (!f->identity_off) return 0;
    const uint8_t* id = &m->i2c_eeprom[f->identity_off];
    char imei[16];
    for (int i = 0; i < 7; ++i) {
        imei[i * 2]     = (char)('0' + (id[i] >> 4));
        imei[i * 2 + 1] = (char)('0' + (id[i] & 0x0F));
    }
    imei[14] = (char)('0' + faid_imei_check_digit(imei));
    imei[15] = '\0';
    unsigned s = 0;
    for (int i = 0; i < 15; ++i) s += (uint8_t)imei[i];
    return s & 0xFFFFu;
}

// Re-derive the stored security-settings checksum (secstate bytes 6-7, record 0x070A) from
// the identity ALREADY in the EEPROM, for models whose blob carries a real factory identity
// and only needs the security block made self-consistent again.
//
// The gate this feeds is the security-settings validator (5110 v5.30 0x28CC8C, 6110 v5.48
// 0x29FBAC — the same shape in every ROM-4 build):
//     (sum16(identity ASCII) + [security-level byte]) & 0xFFFF  ==  stored BE16
// On a mismatch the firmware treats the security block as foreign and demands the security
// code at power-up. The NokiX virgin blobs are repair templates: their stored checksum was
// baked for a DIFFERENT handset's identity (6110: stored 0x2449 vs derived 0x030D), so a
// factory-fresh boot stops on "Security code" no matter what the rest of the EEPROM says.
static void faid_refresh_security_cksum(struct Mad2* m, const EepromFaid* f) {
    unsigned s = (faid_identity_sum(m, f) + FAID_SECLEVEL_DEFAULT) & 0xFFFFu;
    m->i2c_eeprom[f->secstate_off + 6] = (uint8_t)(s >> 8);
    m->i2c_eeprom[f->secstate_off + 7] = (uint8_t)(s & 0xFF);
    if (getenv("I2CLOG"))
        printf("[faid] security-settings checksum @0x%X = 0x%04X (identity sum + level 0x%02X)\n",
               f->secstate_off + 6, s, FAID_SECLEVEL_DEFAULT);
}

// Provision the identity + derived security state (bitplane's provision_security_identity):
//   EEPROM[identity_off] = 14 IMEI digits, high-nibble-first BCD (+ 1 zero byte)
//   EEPROM[seccode_off]  = 5-digit security code, BCD
//   EEPROM[secstate_off] = 4-byte "encrypted" code, 2 zero, BE16 identity checksum
// The stored identity checksum (secstate bytes 6-7) is sum16(identity_ascii(15)) + the
// security-level byte 0x11 — the value the validator above recomputes and compares.
static void faid_provision_identity(struct Mad2* m, const EepromFaid* f) {
    uint8_t* ee = m->i2c_eeprom;
    const char* prefix = f->imei_prefix;
    const char* code = f->security_code ? f->security_code : "12345";

    // 15-digit IMEI as ASCII (14 supplied + computed check digit).
    char imei[16];
    for (int i = 0; i < 14; ++i) imei[i] = prefix[i];
    imei[14] = (char)('0' + faid_imei_check_digit(prefix));
    imei[15] = '\0';

    // identity: 7 BCD bytes (14 digits, high nibble first) + 1 zero byte.
    for (int i = 0; i < 7; ++i)
        ee[f->identity_off + i] = (uint8_t)(((prefix[i * 2] - '0') << 4) | (prefix[i * 2 + 1] - '0'));
    ee[f->identity_off + 7] = 0;

    // security code: BCD pairs {d0d1, d2d3, d4<<4}.
    uint8_t code_bcd[3] = {
        (uint8_t)(((code[0] - '0') << 4) | (code[1] - '0')),
        (uint8_t)(((code[2] - '0') << 4) | (code[3] - '0')),
        (uint8_t)((code[4] - '0') << 4),
    };
    if (f->seccode_off) {
        ee[f->seccode_off + 0] = code_bcd[0];
        ee[f->seccode_off + 1] = code_bcd[1];
        ee[f->seccode_off + 2] = code_bcd[2];
    }

    if (f->secstate_off) {
        // encrypted[i] = packed_code[i] ^ imei_ascii[11+i] ^ xor[i], xor = {00,FF,FF,FF}.
        const uint8_t packed_code[4] = { 5, code_bcd[0], code_bcd[1], code_bcd[2] };
        static const uint8_t xor4[4] = { 0x00, 0xFF, 0xFF, 0xFF };
        for (int i = 0; i < 4; ++i)
            ee[f->secstate_off + i] =
                (uint8_t)(packed_code[i] ^ (uint8_t)imei[11 + i] ^ xor4[i]);
        ee[f->secstate_off + 4] = 0;
        ee[f->secstate_off + 5] = 0;
        // identity checksum = sum16(imei_ascii[0..14]) + the security-level byte, stored BE16.
        unsigned s = 0;
        for (int i = 0; i < 15; ++i) s += (uint8_t)imei[i];
        s += FAID_SECLEVEL_DEFAULT;
        s &= 0xFFFFu;
        ee[f->secstate_off + 6] = (uint8_t)(s >> 8);
        ee[f->secstate_off + 7] = (uint8_t)(s & 0xFF);
    }
}

// Finalize the two identity integrity checksums (firmware 0x264c56 tune/security, 0x234588
// contact/config). Recomputed AFTER the identity is written, so writing the identity into the
// summed regions cannot break them.
static void faid_finalize_checksums(struct Mad2* m, const EepromFaid* f) {
    uint8_t* ee = m->i2c_eeprom;
    if (f->tunesec_cksum_off && f->tunesec_sum_end) {
        // Zero the 4-byte store, sum [0, tunesec_sum_end), write the 16-bit result as BE32
        // (the two overlap bytes at the store are therefore zero, as the firmware expects).
        ee[f->tunesec_cksum_off + 0] = 0; ee[f->tunesec_cksum_off + 1] = 0;
        ee[f->tunesec_cksum_off + 2] = 0; ee[f->tunesec_cksum_off + 3] = 0;
        unsigned s = 0;
        for (unsigned i = 0; i < f->tunesec_sum_end; ++i) s += ee[i];
        s &= 0xFFFFu;
        ee[f->tunesec_cksum_off + 2] = (uint8_t)(s >> 8);
        ee[f->tunesec_cksum_off + 3] = (uint8_t)(s & 0xFF);
        if (getenv("I2CLOG")) printf("[faid] tune/security checksum @0x%X = 0x%04X\n",
                                     f->tunesec_cksum_off, s);
    }
    if (f->config_start && f->config_cksum_off) {
        // sum [config_start, config_cksum_off) minus the two correction bytes, stored BE16.
        unsigned s = 0;
        for (unsigned i = f->config_start; i < f->config_cksum_off; ++i) s += ee[i];
        if (f->config_corr0) s -= ee[f->config_corr0];
        if (f->config_corr1) s -= ee[f->config_corr1];
        s &= 0xFFFFu;
        ee[f->config_cksum_off + 0] = (uint8_t)(s >> 8);
        ee[f->config_cksum_off + 1] = (uint8_t)(s & 0xFF);
        if (getenv("I2CLOG")) printf("[faid] contact/config checksum @0x%X = 0x%04X\n",
                                     f->config_cksum_off, s);
    }
}

// ---- 5110 (NSE-1 v5.30) FAID — record-derive variant --------------------------------------
// The 5110 factory-ID check (fw 0x25F378, verdict [0x10B09C], gate = bit5 of the return)
// derives an 8-byte value from the phone identity and compares it to EEPROM records:
//   derived[i] = identity[1+i] ^ serial[8+i] ^ key[i]      (fw derive 0x25F130)
// where identity is the 8-byte blob at EEPROM 0x0C (the SAME identity slot the 3210 uses),
// serial is the "record 3" sub-field of 0x0C ("9019871\0" on the NokiX blob; fw 0x258798),
// and key is the 8-byte constant at flash 0x2AADB4. The result must equal:
//   rec 0x706 @ EE 0x32C (layer1 memcmp) AND rec 0x704 @ EE 0x304 (layer2 table entry),
// with rec 0x705 @ EE 0x334 != 0 (layer2 presence marker) and rec 0x707 @ EE 0x335 != 0.
// Record offsets RE'd from the static flash directory 0x2A6438. This provisions the coherent
// record set so the firmware's own FAID check passes organically (no verdict poke).
static int nse2_provision_sub14_sub15(struct Mad2* m, int template_src);
static int rom4_footer_seed(const struct Mad2* m, uint8_t seed[4]);
static int rom4_plain_digits(const uint8_t* ee, char digits[15]);
static const char* rom4_fallback_imei(const struct Mad2* m);
static int rom4_valid_imei14(const char* s);
static int simlock_provision_family(struct Mad2* m, const char* tag, int verbatim,
                                     int donor_key, unsigned flid_off,
                                     unsigned siml_off);
// NSE-1 canonical low-record homes (NSE-2 shifts FLID 0x14->0x18, SIML 0x20->0x44).
#define SIML_P1_OFF 0x20u
#define SIML_FLID_OFF 0x14u
static void record_area_cksum_family(struct Mad2* m, const char* tag);

// The baked NSE-1 repair template contains record 0x0504 from the donor handset.  ROM
// 0x2204A8 accepts it as a syntactically valid cached-network record, so the normal
// factory-fresh path compares the donor identity against the first decoded serving cell and
// takes the "previous network differs" branch.  A virgin handset has no cached network here:
// erase this one known donor value so the firmware owns the subsequent record lifecycle.
//
// This must remain an exact-value migration.  An EEPROM restored from browser/native NVRAM
// may contain a network selected by the emulated firmware; never erase that persisted state.
static void normalize_donor_network_record_5110(struct Mad2* m) {
    static const uint8_t donor_0504[8] = {
        0x1E, 0x00, 0x21, 0x63, 0x00, 0x00, 0x9C, 0x96,
    };
    uint8_t* rec = &m->i2c_eeprom[0x0234];
    if (memcmp(rec, donor_0504, sizeof donor_0504) != 0) return;
    memset(rec, 0xFF, sizeof donor_0504);
    if (getenv("I2CLOG"))
        printf("[faid] 5110 donor cached-network record 0x0504 @0x234 erased\n");
}

static int faid_provision_5110(struct Mad2* m, int template_src) {
    uint8_t* ee = m->i2c_eeprom;
    int defer = 0;
    // Serial sub-field of the identity blob (fw 0x258798 selector 3). Deterministic from 0x0C;
    // on the NokiX nse-1 blob it decodes to "9019871\0".
    static const uint8_t serial[8] = { '9','0','1','9','8','7','1','\0' };
    // FAID key: a Nokia-wide constant, NOT a per-build address. The same 8
    // bytes appear exactly once in every image measured (~70 files: NSE-1/2/3/5/6/8,
    // NSM, NSK, NSB, NHM, NAM, NPE, NPM families); only the flash offset moves
    // (v5.30: 0x2AADB4, 5110i v5.51: 0x2B2E3C, ...), and firmware loads it
    // through a literal-pool pointer into its xor-derive loop (5110 v5.30
    // FAID_IDENTITY_DERIVE @0x25F130, verified by memlog). Since the value
    // never varies, no flash search is needed — the constant IS the key.
    static const uint8_t key[8] = { 0x5d,0x09,0x16,0x58,0x05,0x0c,0x1d,0x18 };
    // identity[1+i] = the 8 identity bytes at EEPROM 0x0C (after the loaded length byte).
    const uint8_t* id = &ee[0x0C];
    uint8_t derived[8];
    for (int i = 0; i < 8; ++i) derived[i] = (uint8_t)(id[i] ^ serial[i] ^ key[i]);
    // NSE-2 (5110i) moves the FAID records: 0706@0x528, 0704@0x500, 0705@0x530,
    // 0707@0x531 (record directory 0x2AED28). NSE-1 offsets below are unread there.
    int is_nse2 = m->model && m->model->name && strcmp(m->model->name, "5110i") == 0;
    unsigned off706 = is_nse2 ? 0x528u : 0x32Cu;
    unsigned off704 = is_nse2 ? 0x500u : 0x304u;
    unsigned off705 = is_nse2 ? 0x530u : 0x334u;
    unsigned off707 = is_nse2 ? 0x531u : 0x335u;
    for (int i = 0; i < 8; ++i) { ee[off706 + i] = derived[i]; ee[off704 + i] = derived[i]; }
    ee[off705] = 0x01;   // rec 0x705 presence marker
    ee[off707] = 0x01;   // rec 0x707 marker
    if (getenv("I2CLOG")) {
        printf("[faid] 5110 FAID derived =");
        for (int i = 0; i < 8; ++i) printf(" %02X", derived[i]);
        printf("  -> rec706@0x%X rec704@0x%X rec705@0x%X=1\n", off706, off704, off705);
    }
    // NSE-2 shifts the low records (FLID 0x14->0x18, SIML 0x20->0x44). The pair
    // ships UNMASKED (raw ciphertext, 8810-style): the v5.53 upload path
    // applies no NSE-1-style unmask, so the DSP decodes the staged bytes
    // directly — a pad-masked pair decodes to noise and the handset reports
    // "SIM card not accepted". NSE-1 keeps canonical offsets + pad.
    if (is_nse2) {
        // NSE-2 sub14/sub15 rebind (seed + identity, 6110 precedent): overwrites the
        // MSID-CRC/profile-IMEI staging above with the seed-transform flash record and
        // the identity-bound IMEI record the real C54x validates. Verbatim SIML framing
        // is untouched (pad is zeros either way). Deferred when flash is unmapped.
        // Gated on the family running: under the NOSIML A/B opt-out the staging is
        // skipped, so the rebind is skipped too.
        if (simlock_provision_family(m, "5110i", 1, 0, 0x18u, 0x44u))
            defer = nse2_provision_sub14_sub15(m, template_src);
        // NSE-2 validates a 20-record march: successive {70 16} uploads read
        // 24B slots from EE@0x44 stride-24 ([2A] counts to 0x14), and each
        // decoded record must satisfy the lock gate or its record stalls in
        // silence (no wipe, no reset — just no further uploads). The
        // borrowed NSE-1 blob carries donor tune/dirt past slot 1, so an
        // open phone's all-open lock blocks must be staged here. The pair-3
        // ~sum span (0x44..0x224) covers every slot, so the existing
        // record_cksum_5110i reseal stays coherent; slot 9's tune-shaped
        // bytes are included on the same basis (genuine phones must pass
        // all 20 — revisit per-slot if RF regresses vs natural bytes).
        memcpy(&ee[0x5C], &ee[0x44], 24);                       // record #1
        memcpy(&ee[0x74], &ee[0x44], 24);                       // record #2
        for (unsigned s = 3; s <= 8; ++s) memcpy(&ee[0x44u + 24u * s], &ee[0x44], 24);
        memcpy(&ee[0x11Cu], &ee[0x44], 24);                     // record #9
        for (unsigned s = 10; s <= 19; ++s) memcpy(&ee[0x44u + 24u * s], &ee[0x44], 24);
    } else
        simlock_provision_family(m, "5110", 0, 0, SIML_FLID_OFF, SIML_P1_OFF);
    normalize_donor_network_record_5110(m);
    // Boot-proven (CS regression when skipped): NSE-2 DOES verify the @0x3E
    // area sum and the pair-2 store — the donor blob's pair-2 is incoherent,
    // so both must be resealed over the live data like NSE-1.
    record_area_cksum_family(m, is_nse2 ? "5110i" : "5110");   // must follow every record write
    if (defer) m->i2c_family_pending = 1;   // seed unmapped: finish at preload
    return defer;
}

// ---- NSE-2 (5110i) sub14/sub15 rebind — seed + identity (6110 precedent) -----------------
// The borrowed NSE-1 blob carries the donor handset's FLASH-ID (@0x18) and IMEI (@0x00)
// records, staged by simlock_provision_family from the MSID CRC and the profile IMEI14.
// The real C54x rejects both (1F11 flash-ID + IMEI-agreement bits): it decodes sub14
// against the firmware footer seed the MCU ships as MDI sub13 (2 MB image footer's last
// 4 bytes — same shape as the 6110's 0x2FFFFC word), and sub15 against the EEPROM's own
// plain identity (7 BCD bytes @0x0C). So both records are re-derived here the 6110 way:
//
//   sub14 @0x18 = calcul_encode(ppm_crc(seed), algo, FLASH, key)
//   sub15 @0x00 = calcul_imei_record(live @0x0C digits, algo, key)
//
// with the modeled COBBA key (cobba_serial.h — the key the recovered mask ROM decodes
// with), never a synthetic MSID CRC or a contradicting profile IMEI. A valid @0x0C slot
// is preserved; an erased slot is initialized from the fallback (profile imei14) on
// template loads only — never invented for a user-supplied file. The NSE-2 SIML block
// ships verbatim (pad zeros), so overwriting @0x00/@0x18 cannot disturb the staged SIML
// pair; the pair stores + area sums are resealed after us by record_cksum_5110i.
//
// Returns 1 when the seed was unavailable (flash unmapped at load) so the caller defers
// via i2c_family_pending; validation/encode failures skip without deferring (no partial
// sets, and re-running could never succeed). 0 = done or nothing to do.
static int nse2_provision_sub14_sub15(struct Mad2* m, int template_src) {
    const uint8_t* msid = m->model ? m->model->identity.msid : NULL;
    if (!msid) return 0;
    int pinned = 0;
    for (int i = 0; i < 13; ++i) if (msid[i]) { pinned = 1; break; }
    if (!pinned) return 0;
    uint8_t algo = msid[0];
    if (algo != 0x81 && algo != 0x82 && algo != 0x83) return 0;

    uint8_t seed[4];
    if (!rom4_footer_seed(m, seed)) return 1;           // flash unmapped: defer

    uint8_t* ee = m->i2c_eeprom;
    char digits[15];
    int have_digits = rom4_plain_digits(ee, digits);
    uint8_t init_bcd[7];
    if (!have_digits) {
        if (!template_src) return 0;                    // a user file keeps its genuine state
        const char* fb = rom4_fallback_imei(m);
        if (!rom4_valid_imei14(fb)) return 0;
        for (int i = 0; i < 7; ++i)
            init_bcd[i] = (uint8_t)(((fb[2 * i] - '0') << 4) | (fb[2 * i + 1] - '0'));
        memcpy(digits, fb, 14);
        digits[14] = '\0';
    }

    uint8_t key[4];
    cobba_serial_resolve_msid(model_board_cobba_msid(m->model), key);

    uint8_t plain[12], flid[12], irec[12], bcd[7];
    memcpy(plain, seed, 4);
    calcul_ppm_crc(plain);
    if (!calcul_encode(plain, algo, CALCUL_MODE_FLASH, key, flid)) return 0;
    if (!calcul_imei_record(digits, algo, key, irec, bcd)) return 0;

    memcpy(&ee[0x00], irec, 12);
    if (!have_digits) {                                 // erased slot initialized from fallback
        memcpy(&ee[0x0C], init_bcd, 7);
        ee[0x13] = 0;
    }
    memcpy(&ee[0x18], flid, 12);
    return 0;
}

// ---- NSE/NSM-1/NSE-6 SIMlock records (EE 0x20..0x37) ----------------------------------------
// MEASURED on the 5110 v5.30 ring, not guessed, then re-verified off the 6110 v5.48,
// 6150 v5.23 and 8810 v6.02 rings (same offsets, same framing; the 8810 ships the
// {70 16} block verbatim while the others XOR the IMEI-derived pad). The MCU ships the
// whole record set to the DSP at boot and the offsets fall straight out of it
// (`DSP54_COSIM=1 MDILOG=1`, m2d op=70):
//
//   {70 14} 12B = EE 0x14..0x1F   FLASH-ID record
//   {70 15} 20B = EE 0x00..0x0B   IMEI record  + EE 0x0C..0x13 identity block
//   {70 16} 24B = EE 0x20..0x37   SIMlock parts 1 and 2, XOR-masked in transit
//
// The mask is a fixed 12-byte constant applied to each half. Measured directly: stage 24 zero
// bytes at 0x20 and the {70 16} payload comes back as SIML_XOR twice, exactly.
//
// The DSP decodes each half at PROM 0x7F2D — one of six entry points into the same cipher block
// the MSID uses (0x7F22 is the matching ENCODE entry). 0x7F2D selects the LOCK table at data
// 0xB6DF and mixes the COBBA words (0x1F0C:0x1F0D) into its first four bytes via 0x8015, which
// is literally our sel_alg(algo, MODE_SIMLOCK, cobba); the round core is the same codec. Verified
// with spike/dsp54/siml_probe.c: the key the ROM builds at 0x13DC and the plaintext it produces
// are byte-identical to calcul_encode/decode.
//
// So a record set for our pinned identity is exactly:
//     EE[0x20] = calcul_encode(LOCK1_DEF, algo, MODE_SIMLOCK, cobba) ^ SIML_XOR
//     EE[0x2C] = calcul_encode(LOCK2_DEF, algo, MODE_SIMLOCK, cobba) ^ SIML_XOR
// which reproduces, byte for byte, what NokTool writes into this EEPROM over MBUS — an
// independent confirmation of the whole chain from a real service tool.
//
// LOCK1_DEF/LOCK2_DEF are the published Calcul UNLOCKED defaults, so this provisions a
// coherent no-lock pair bound to this handset's COBBA. It is ordinary factory provisioning
// through the real record format at the real offsets — not a bypass: the firmware still runs
// its own SIMlock check, it just now has a self-consistent record to check instead of the
// donor blob's, which belongs to a different COBBA and decodes to noise.
// The transport pad, DERIVED — ported from the MCU routine that builds it (5110 v5.30
// 0x25792C..0x2579A2, reached from the {70 16} assembler at 0x25792D; the final XOR loop is the
// PC that shows up if you RAMWATCH the message buffer). It is a function of the IMEI RECORD and
// of nothing else, which is why rewriting the FLASH-ID record leaves it untouched.
//
//   stage 1 (0x25792C)  the 12-byte IMEI record, laid down TWICE to fill 24 bytes, is walked in
//                       byte PAIRS and each pair replaced by the 16-bit product's halves:
//                       (a,b) -> (lo(a*b), hi(a*b)).
//   stage 2 (0x25794C)  key[j] = bitrev(~X[23-j]) — the inner loop shifts the COMPLEMENT of each
//                       source bit, LSB-first, into an accumulator it shifts left, so the byte
//                       comes out bit-reversed and inverted, and the buffer comes out reversed.
//                       (The same shape as the record codec's own rev_buf, plus the NOT.)
//   stage 3 (0x25798E)  block[i] ^= key[i] over 24 bytes.
//
// Feeding the record twice is what makes the pad repeat with period 12, so only 12 bytes are
// produced here. Verified against both measured pads:
//     3AE6978A9961875C1B7B6F1B (donor) -> 2F52CF60F3DE63607599D3C7
//     E37069457C7457265D647BC9 (ours)  -> F936DBD5CFA8E3F3C74D39F5
// Computed, not measured — so provisioning stays correct for ANY pinned identity.
static void siml_pad_from_imei(const uint8_t imei_rec[12], uint8_t pad[12]) {
    uint8_t x[24];
    for (int i = 0; i < 12; ++i) { x[i] = imei_rec[i]; x[12 + i] = imei_rec[i]; }
    for (int i = 0; i < 12; ++i) {                       // stage 1
        unsigned p = (unsigned)x[2 * i] * (unsigned)x[2 * i + 1];
        x[2 * i]     = (uint8_t)(p & 0xFF);
        x[2 * i + 1] = (uint8_t)((p >> 8) & 0xFF);
    }
    for (int j = 0; j < 12; ++j) {                       // stage 2
        uint8_t s = (uint8_t)~x[23 - j], r = 0;
        for (int b = 0; b < 8; ++b)
            if (s & (1u << b)) r |= (uint8_t)(1u << (7 - b));
        pad[j] = r;
    }
}
// The accepted open SIMlock profile (plaintexts, not records): part 1's leading
// FFs wildcard-compare any IMSI ("no operator lock"); both carry the 0x54C2
// trailer the handler verifies at PROM 0x4B8E/0x4B92. Same 24 bytes the ROM-4
// HLE hands the firmware (region_a) — the known-accepted record.
static const uint8_t SIML_P1_PLAIN[12] = {
    0xFF,0xFF,0xFF,0xFF,0xFF,0x0F,0x00,0x00,0x00,0x78,0x54,0xC2 };
static const uint8_t SIML_P2_PLAIN[12] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x7C,0x54,0xC2 };

// Shared NSE/NSM-1/NSE-6 low-record SIMlock provisioning (5110/5110i/6110/6150/8810).
// All five ship the same local-security record set at the same external-EEPROM offsets
// (measured off the boot ring: {70 15} = EE 0x00..0x13, {70 14} = EE 0x14..0x1F,
// {70 16} = EE 0x20..0x37 masked in transit) with the record-area sum at 0x3E, so one
// recipe binds the whole set to the model's pinned identity. The bodies below are the
// 5110's, generalized; per-model deltas are called out inline.
//
// `verbatim`: 8810 (NSE-6 v6.02) ships the SIMlock block UNMASKED ({70 16} ==
// EE 0x20..0x37 byte-for-byte off the ring), while 5110/5110i/6110/6150 XOR it with the
// IMEI-derived pad (siml_pad_from_imei). Provisioned records must match what the
// firmware ships, or the real C54x decodes something else.
// The records are bound to the effective COBBA key supplied by the identity edge:
// a valid persistent MSID takes precedence, otherwise the profile MSID is decoded,
// and only absent/invalid profile identities use the modeled register default
// (cobba_serial.h). Explicit DSP54_COBBA_REG overrides remain lab configuration.

static int simlock_provision_family(struct Mad2* m, const char* tag, int verbatim,
                                     int donor_key, unsigned flid_off,
                                     unsigned siml_off) {
    if (!m->model) return 0;
    const uint8_t* msid = m->model->identity.msid;
    int pinned = 0;
    for (int i = 0; i < 13; ++i) if (msid[i]) { pinned = 1; break; }
    if (!pinned) return 0;                  // no pinned identity -> nothing coherent to write

    uint8_t crc[4], hash[4];
    uint8_t cobba[4];
    if (!calcul_decode_msid(msid, crc, cobba, hash)) return 0;
    if (donor_key) cobba_serial_bytes(cobba);

    uint8_t* ee0 = m->i2c_eeprom;

    // --- the other two records, so the whole set is bound to ONE identity -------------------
    // Both of the blob's are the donor handset's, encoded against a COBBA that is not ours:
    // decoded under our key they are noise (IMEI record -> 6106AB17…, FLASH-ID -> 35E438D0…).
    // The MCU ships both to the DSP verbatim at boot ({70 15} = 0x00..0x13, {70 14} =
    // 0x14..0x1F — read straight off the ring), so leaving them donor-owned means the DSP is
    // handed an identity that contradicts the MSID we pin.
    const char* imei14 = m->model->identity.imei14;
    if (imei14) {
        uint8_t imei_rec[12], imei_bcd[7];
        if (calcul_imei_record(imei14, msid[0], cobba, imei_rec, imei_bcd))
            memcpy(&ee0[0x00], imei_rec, 12);
    }
    // FLASH-ID + SIMlock live at per-build offsets (NSE-1 0x14/0x20, NSE-2 0x18/0x44).
    {   // FLASH-ID record: the decoded MSID fields put through ppm_crc, then mode-1 encoded.
        uint8_t plain[12], flid[12];
        memcpy(plain, crc, 4); memcpy(plain + 4, cobba, 4); memcpy(plain + 8, hash, 4);
        calcul_ppm_crc(plain);
        if (calcul_encode(plain, msid[0], CALCUL_MODE_FLASH, cobba, flid))
            memcpy(&ee0[flid_off], flid, 12);
    }

    // The transport pad follows from the IMEI record we just wrote — computed, so this tracks
    // any pinned identity with no re-measurement. The 8810 ships the block verbatim, so
    // its pad is zeros (provisioned records land unmasked, exactly as its firmware ships).
    uint8_t SIML_XOR[12];
    if (verbatim) memset(SIML_XOR, 0, sizeof SIML_XOR);
    else siml_pad_from_imei(&ee0[0x00], SIML_XOR);

    // The PLAINTEXTS are NOT the published Calcul LOCK1_DEF/LOCK2_DEF. Those are the generic
    // "unlocked" defaults of the record codec; this firmware's local-security profile is a
    // different object, and feeding it LOCK1_DEF (which decodes to 0010 1000 0000 0010 0079)
    // gets the record REJECTED and the phone takes its one-shot retry reboot (reason-4
    // @0x258D2E).
    //
    // What it accepts is a WILDCARD-compare profile: part 1's leading FF FF FF FF FF match any
    // IMSI, which is what "no operator lock" means here. These 24 bytes are exactly the
    // region_a the ROM-4 HLE hands the firmware (src/mad2/dsp/dsp_rom4.c) — the known-accepted
    // record. The difference is that the HLE FABRICATES it, whereas provisioning it here makes
    // the real C54x mask ROM decode it out of the EEPROM and report it itself.
    //
    // Both carry the 0x54C2 trailer: the handler verifies each decoded part's last word against
    // data[0xB703] (= 0x54C2) at PROM 0x4B8E/0x4B92 before zeroing it, which is also why both
    // published LOCK defaults end in 54C2.
    //
    // Verified end to end with no output stub patching the report: the co-sim boots past
    // "SIM card not accepted" to standby — lcd 1d1dee9b…, the same screen the HLE reaches.
    uint8_t p1[12], p2[12];
    if (!calcul_encode(SIML_P1_PLAIN, msid[0], CALCUL_MODE_SIMLOCK, cobba, p1) ||
        !calcul_encode(SIML_P2_PLAIN, msid[0], CALCUL_MODE_SIMLOCK, cobba, p2))
        return 0;

    uint8_t* ee = m->i2c_eeprom;
    for (int i = 0; i < 12; ++i) {
        ee[siml_off + i] = (uint8_t)(p1[i] ^ SIML_XOR[i]);
        ee[siml_off + 12u + i] = (uint8_t)(p2[i] ^ SIML_XOR[i]);
    }
    if (getenv("I2CLOG")) {
        printf("[faid] %s SIMlock provisioned (COBBA %02X%02X%02X%02X) p1@0x%02X=",
               tag, cobba[0], cobba[1], cobba[2], cobba[3], siml_off);
        for (int i = 0; i < 12; ++i) printf("%02X", ee[siml_off + i]);
        printf(" p2@0x%02X=", siml_off + 12u);
        for (int i = 0; i < 12; ++i) printf("%02X", ee[siml_off + 12u + i]);
        printf("\n");
    }
    return 1;
}

// The whole record area 0x00..0x3D is covered by a 16-bit big-endian sum at 0x3E. Writing any
// record without refreshing it fails the firmware's integrity check and the phone comes up on
// CONTACT SERVICE — measured: provisioning SIMlock alone dropped the 5110 guard from
// `23a09224…` to the CONTACT SERVICE hash `b86d6d5c…`, and refreshing this restored it.
// The rule is confirmed against a real tool: recomputing it over NokTool's own bake (FLASH-ID +
// both SIMlock records rewritten) reproduces the 0x1874 NokTool stored there, and the virgin
// blob's 0x1A17 is the sum of its own untouched records. Idempotent — safe to run always.
#define REC_CKSUM_OFF 0x3Eu
static void record_area_cksum_family(struct Mad2* m, const char* tag) {
    uint8_t* ee = m->i2c_eeprom;
    unsigned s = 0;
    for (unsigned i = 0; i < REC_CKSUM_OFF; ++i) s += ee[i];
    s &= 0xFFFFu;
    ee[REC_CKSUM_OFF]     = (uint8_t)(s >> 8);
    ee[REC_CKSUM_OFF + 1] = (uint8_t)(s & 0xFF);
    if (getenv("I2CLOG"))
        printf("[faid] %s record-area checksum @0x%02X = 0x%04X (sum 0x00..0x%02X)\n",
               tag, REC_CKSUM_OFF, s, REC_CKSUM_OFF - 1);
}

// ---- External EEPROM low records (ROM4 and the ROM6 NSE-8) -------------------------
// Binds the whole shipped set (IMEI @0x00, FLASH-ID @0x14, SIMlock @0x20/0x2C,
// sum @0x3E on single-pair layouts) to three measured inputs. Keep the
// EEPROM's plain identity authoritative over a profile fallback.
//
//   seed   = the loaded firmware image's last 4 bytes — the word the MCU ships
//            as MDI sub13 (6110 v5.48 reads it from 0x2FFFFC; 5110 `054B7D89`,
//            6110 `D7BCFC5C`, both verified verbatim at their image footers).
//   digits = the EEPROM's own plain identity (7 BCD bytes at 0x0C). A valid slot
//            is preserved; an erased slot is initialized from the configured
//            fallback (descriptor imei_prefix, else profile imei14) on template
//            loads only — never invented for a user-supplied file.
//   key    = the modeled COBBA serial (cobba_serial.h: resident 1F0C/1F0D packing,
//            00160010 at defaults = the key the recovered mask ROM decodes with).
//
// All inputs are validated BEFORE anything is written: a missing/unmapped seed,
// an unpinned or bad-selector MSID, an unavailable identity, or a failed encode
// leaves the EEPROM untouched (no partial sets).
static int rom4_footer_seed(const struct Mad2* m, uint8_t seed[4]) {
    if (!m->mem || !m->model) return 0;
    uint32_t base = m->model->mem.flash_base;
    uint32_t size = m->model->mem.flash_size;
    if (size < 0x100000u || base + size < base + 4u) return 0;  // 1 MB min, no wrap
    for (int i = 0; i < 4; ++i)
        seed[i] = m->mem[(base + size - 4u + (uint32_t)i) & m->mem_mask];
    // An unmapped region reads back erased (FF) or zeroed (00) RAM — never a real
    // footer word. Refuse to provision from it.
    if ((seed[0] | seed[1] | seed[2] | seed[3]) == 0) return 0;
    if ((seed[0] & seed[1] & seed[2] & seed[3]) == 0xFF) return 0;
    return 1;
}

// 14 BCD digits at ee[0x0C..0x12]. Returns 1 for a usable slot: every nibble a
// digit, and not the all-00/all-FF erased states (no handset ships those).
static int rom4_plain_digits(const uint8_t* ee, char digits[15]) {
    int nonzero = 0, nonff = 0;
    for (int i = 0; i < 7; ++i) {
        uint8_t b = ee[0x0C + i];
        if (b != 0x00) nonzero = 1;
        if (b != 0xFF) nonff = 1;
        if ((b >> 4) > 9 || (b & 0x0F) > 9) return 0;
        digits[2 * i]     = (char)('0' + (b >> 4));
        digits[2 * i + 1] = (char)('0' + (b & 0x0F));
    }
    digits[14] = '\0';
    return nonzero && nonff;
}

static const char* rom4_fallback_imei(const struct Mad2* m) {
    const EepromFaid* f = m->model ? m->model->eeprom_faid : NULL;
    if (f && f->imei_prefix) return f->imei_prefix;
    if (m->model && m->model->identity.imei14) return m->model->identity.imei14;
    return NULL;
}

static int rom4_valid_imei14(const char* s) {
    if (!s) return 0;
    for (int i = 0; i < 14; ++i)
        if (s[i] < '0' || s[i] > '9') return 0;
    return s[14] == '\0';
}

static void provision_external_lowrec(struct Mad2* m, const EepromLowRec* lr,
                                      int template_src) {
    if (!m->model || !m->model->i2c_eeprom_size || m->model->i2c_eeprom_size < 0x40u)
        return;
    const uint8_t* msid = m->model->identity.msid;
    int pinned = 0;
    for (int i = 0; i < 13; ++i) if (msid[i]) { pinned = 1; break; }
    if (!pinned) return;                    // no pinned identity -> nothing coherent to write
    // The NSE-8 ROM6 board still stores its factory records on the
    // external 24C128. Its DSP reports a different record format.
    uint8_t algo = model_dsp_board(m->model, m->board_protocol).external_identity_format;
    if (algo != 0x81 && algo != 0x82 && algo != 0x83) return;

    uint8_t seed[4];
    if (!rom4_footer_seed(m, seed)) return;

    uint8_t* ee = m->i2c_eeprom;
    unsigned pairs = lr->simlock_pairs ? lr->simlock_pairs : 1u;
    unsigned siml_end = 0x20u + pairs * 24u;
    if (siml_end > m->model->i2c_eeprom_size) return;
    // NSB BA writes ten independent pairs. Only a factory template gets
    // repeated initial values. The final area sum belongs to legacy_nsb_finalize.
    unsigned nsb_sum = m->model->nsb_cksum2_off;
    if (nsb_sum && siml_end > nsb_sum) return;
    if (!nsb_sum && !lr->checksum_in_faid && siml_end > 0x3eu) return;
    if (nsb_sum && !template_src) pairs = 0;
    char digits[15];
    int have_digits = rom4_plain_digits(ee, digits);
    uint8_t init_bcd[7];
    if (!have_digits) {
        if (!template_src) return;          // a user file keeps its genuine state
        const char* fb = rom4_fallback_imei(m);
        if (!rom4_valid_imei14(fb)) return;
        for (int i = 0; i < 7; ++i)
            init_bcd[i] = (uint8_t)(((fb[2 * i] - '0') << 4) | (fb[2 * i + 1] - '0'));
        memcpy(digits, fb, 14);
        digits[14] = '\0';
    }

    uint8_t key[4];
    cobba_serial_bytes(key);

    // Encode the full set before touching the EEPROM.
    uint8_t plain[12], flid[12], irec[12], bcd[7], p1[12], p2[12];
    memcpy(plain, seed, 4);
    calcul_ppm_crc(plain);
    if (!calcul_encode(plain, algo, CALCUL_MODE_FLASH, key, flid)) return;
    if (!calcul_imei_record(digits, algo, key, irec, bcd)) return;
    if (!calcul_encode(SIML_P1_PLAIN, algo, CALCUL_MODE_SIMLOCK, key, p1)) return;
    if (!calcul_encode(SIML_P2_PLAIN, algo, CALCUL_MODE_SIMLOCK, key, p2)) return;

    // The transit pad follows from the IMEI record we ship — computed, so this
    // tracks any identity with no re-measurement. Verbatim builds land unmasked,
    // exactly as their firmware ships the block.
    uint8_t pad[12];
    if (lr->verbatim_simlock) memset(pad, 0, sizeof pad);
    else siml_pad_from_imei(irec, pad);

    memcpy(&ee[0x00], irec, 12);
    if (!have_digits) {                     // erased slot initialized from fallback
        memcpy(&ee[0x0C], init_bcd, 7);
        ee[0x13] = 0;
    }
    memcpy(&ee[0x14], flid, 12);
    for (unsigned pair = 0; pair < pairs; ++pair) {
        unsigned off = 0x20u + pair * 24u;
        for (int i = 0; i < 12; ++i) {
            ee[off + i] = (uint8_t)(p1[i] ^ pad[i]);
            ee[off + 12u + i] = (uint8_t)(p2[i] ^ pad[i]);
        }
    }
    if (!nsb_sum && !lr->checksum_in_faid)
        record_area_cksum_family(m, m->model->name);   // must follow every record write
    if (getenv("I2CLOG")) {
        printf("[faid] %s lowrec provisioned (seed %02X%02X%02X%02X, key %02X%02X%02X%02X%s)\n",
               m->model->name, seed[0], seed[1], seed[2], seed[3],
               key[0], key[1], key[2], key[3],
               lr->verbatim_simlock ? " verbatim" : "");
    }
}

static int faid_provision(struct Mad2* m, int template_src) {
    int defer = 0;
    if (m->model && m->model->name &&
        (strcmp(m->model->name, "5110") == 0 || strcmp(m->model->name, "5110i") == 0)) {
        // Bespoke identity path (record-derive, not the 3210 IMEI-BCD one), including
        // the legacy low-record family; the descriptor below still applies for the
        // parts that ARE shared (the security-level setting). Byte-preserving.
        defer = faid_provision_5110(m, template_src);
    } else if (m->model && m->model->eeprom_lowrec) {
        // Generic data-driven low-record family (offsets + transit framing measured
        // off each build's boot ring; see EepromLowRec). The 5110's FAID-derive +
        // donor-network fix-ups do NOT apply here (different record areas).
        provision_external_lowrec(m, m->model->eeprom_lowrec, template_src);
    }
    const EepromFaid* f = m->model ? m->model->eeprom_faid : NULL;
    if (!f) return defer;
    // A live identity = valid BCD digits plus a programmed security state. The
    // family above initializes erased BCD from the same fallback on template
    // loads, but never the security state — so "not live" here means the virgin
    // blob still needs its full security init. Re-running the deterministic init
    // over live state rewrites identical bytes (fixed point).
    if (f->imei_prefix && f->identity_off) {
        // 3210 virgin-blob init: a whole coherent identity + security state, on
        // template loads only and only when the slot was not already a live
        // firmware-owned identity. A valid slot is preserved; a user file's
        // genuine erased state is left alone (never invent identity for it).
        char entry_digits[15];
        int live = rom4_plain_digits(m->i2c_eeprom, entry_digits) &&
                   m->i2c_eeprom[f->secstate_off] != 0xFF;
        if (template_src && !live)
            faid_provision_identity(m, f);
    } else if (f->identity_off && f->secstate_off) {
        // Real factory identity already in the blob: only make the security block agree
        // with it again (the template's stored checksum belongs to another handset).
        // A fixed-point recompute — safe on saved state too.
        faid_refresh_security_cksum(m, f);
    }
    // Reset the stored security-level user setting to the erased factory default (0xFF =
    // off) — a template blob may carry the previous owner's "code at power-up" setting
    // (0x00), which prompts on every boot. Template loads only: a saved state's byte
    // is live firmware/user state. Done before the checksum finalize so the config sum
    // covers the normalized byte.
    if (f->seclevel_off && template_src) {
        m->i2c_eeprom[f->seclevel_off] = 0xFF;
        if (getenv("I2CLOG"))
            printf("[faid] security-level setting @0x%X reset to 0xFF (factory default: no "
                   "code at power-up)\n", f->seclevel_off);
    }
    faid_finalize_checksums(m, f);
    if (getenv("I2CLOG"))
        printf("[faid] EEPROM identity/security provisioned (%s)\n", m->model->name);
    return defer;
}

// ---- Per-revision checksum / latch fix-ups (moved verbatim from ext_eeprom.c) --------------

static void legacy_checksum_fixups(struct Mad2* m) {
    // The tune-checksum offsets + DSP-fault-latch record are 5110 (24C16) specific. Other
    // serial-EEPROM models (24C64/128) have a different layout, so gate to the 2K device.
    int is_24c16 = !(m->model && m->model->i2c_eeprom_size > 2048);
    if (is_24c16) {
        unsigned s = 0;
        for (int i = 0x40; i < 0x11E; i++) s += m->i2c_eeprom[i];
        s = (s - m->i2c_eeprom[0x74] - m->i2c_eeprom[0x75]) & 0xFFFF;
        m->i2c_eeprom[0x11E] = (uint8_t)(s >> 8);
        m->i2c_eeprom[0x11F] = (uint8_t)(s & 0xFF);
        if (getenv("I2CLOG")) printf("[i2c] tune checksum finalized @0x11E = 0x%04X\n", s);
        // DSP-fault latch (record 0x607, 1 byte @0x29E on the 24C16): an erased 0xFF reads as
        // "fault latched" -> deterministic reason-0x68 SWDSP reset ~283M after cold boot. A
        // factory phone ships 0x00 (no fault); provision only the virgin state.
        if (m->i2c_eeprom[0x29E] == 0xFF) {
            m->i2c_eeprom[0x29E] = 0x00;
            if (getenv("I2CLOG")) printf("[i2c] DSP-fault latch (rec 0x607) provisioned @0x29E = 0x00\n");
        }
    } else {
        // 24C64/128/256 (6110-family + 8810): same DSP-fault latch at a different record offset
        // (8810 v6.02: rec 0x607 -> {0x3F2,1}). Provision the virgin 0xFF state only.
        if (m->model->i2c_eeprom_size > 0x3F2 && m->i2c_eeprom[0x3F2] == 0xFF) {
            m->i2c_eeprom[0x3F2] = 0x00;
            if (getenv("I2CLOG")) printf("[i2c] DSP-fault latch (rec 0x607) provisioned @0x3F2 = 0x00\n");
        }
    }

    // NSB calibration-record checksums live in legacy_nsb_finalize below: the second
    // one covers [0..off), including the shipped low-record set, so it must run AFTER
    // every family write — computing it here would bake a stale sum over donor records.
}

// NSB calibration-record checksum finalize (5190/6190). Runs after faid_provision so
// both sums cover the final record state.
static void legacy_nsb_finalize(struct Mad2* m) {
    // stored[off] == (Σ EEPROM[beg..beg+len) - adj_hi - adj_lo) & 0xFFFF,
    // adj = word@nsb_cksum_adj. Requires 2-byte addressing.
    if (m->model && m->model->nsb_cksum_off) {
        uint32_t off = m->model->nsb_cksum_off;
        uint32_t beg = m->model->nsb_cksum_beg;
        uint32_t len = m->model->nsb_cksum_len;
        uint32_t adjo = m->model->nsb_cksum_adj;
        unsigned s = 0;
        for (uint32_t i = beg; i < beg + len; i++) s += m->i2c_eeprom[i & 0x7FFF];
        unsigned adj = ((unsigned)m->i2c_eeprom[adjo & 0x7FFF] << 8) | m->i2c_eeprom[(adjo + 1) & 0x7FFF];
        s = (s - (adj >> 8) - (adj & 0xFF)) & 0xFFFF;
        m->i2c_eeprom[off & 0x7FFF]       = (uint8_t)(s >> 8);
        m->i2c_eeprom[(off + 1) & 0x7FFF] = (uint8_t)(s & 0xFF);
        if (getenv("I2CLOG")) printf("[i2c] NSB calib checksum finalized @0x%X = 0x%04X\n", off, s);
    }
    // Second NSB checksum — self-test result item 18 (validator 0x26CC4C): 16-bit byte-sum over
    // EEPROM[0..off) stored as a BE u32 at [off] (outside its own sum, upper 2 bytes zeroed).
    if (m->model && m->model->nsb_cksum2_off) {
        uint32_t off = m->model->nsb_cksum2_off;
        unsigned s = 0;
        for (uint32_t i = 0; i < off; i++) s += m->i2c_eeprom[i & 0x7FFF];
        s &= 0xFFFF;
        m->i2c_eeprom[off       & 0x7FFF] = 0;
        m->i2c_eeprom[(off + 1) & 0x7FFF] = 0;
        m->i2c_eeprom[(off + 2) & 0x7FFF] = (uint8_t)(s >> 8);
        m->i2c_eeprom[(off + 3) & 0x7FFF] = (uint8_t)(s & 0xFF);
        if (getenv("I2CLOG")) printf("[i2c] NSB calib checksum#2 finalized @0x%X = 0x%04X\n", off, s);
    }
}

// ---- Service entry -------------------------------------------------------------------------

// ---- 5110i (NSE-2) record-checksum fix-up ---------------------------------------------------
// The NSE-2 self-test (v5.53 0x2333F2) verifies the EEPROM span [0x240, 0x31E):
// expected = (sum(EE[0x240..0x31D]) - EE[0x274] - EE[0x275]) & 0xFFFF is compared
// against the BE halfword stored at EE[0x31E] (reader 0x23315C; its bulk and
// single-byte paths agree on this value), then the BE halfword at EE[0x290] is
// OR-checked (fail iff both it and expected are zero). A mismatch clears verdict
// bit6 = CONTACT SERVICE. The borrowed NSE-1 virgin blob carries donor data in
// that span, so the check fails; store the coherent value. Must run AFTER every
// other provisioning write: the DSP-fault latch @0x29E and the FAID record set
// @0x304..0x30B (NSE-1; NSE-2's set lives at 0x500+ outside the span) both sit
// inside the summed span. Fixed point over saved state.
// EE[0x290] needs no write: the blob carries 0x0004 there (nonzero), so the
// OR-check passes for any nonzero expected (measured 0x200C on the template).
static void record_cksum_5110i(struct Mad2* m) {
    if (!m->model || !m->model->name || strcmp(m->model->name, "5110i") != 0) return;
    if (!m->model->i2c_eeprom_size || m->model->i2c_eeprom_size < 0x320u) return;
    uint8_t* ee = m->i2c_eeprom;
    unsigned s = 0;
    for (unsigned i = 0x240u; i < 0x31Eu; ++i) s += ee[i];
    s = (s - ee[0x274] - ee[0x275]) & 0xFFFFu;
    ee[0x31E] = (uint8_t)(s >> 8);
    ee[0x31F] = (uint8_t)(s & 0xFF);
    // NSE-2 self-test element (v5.53 0x258EDC via 0x27DC02 -> table entry 18) is a
    // chain of (data, checksum) pairs: the BE32 at EE[store] must equal
    // ~(sum16(EE[data..data+len))). The borrowed NSE-1 template carries donor
    // identity bytes in every data span, so each element fails until the store
    // is rewritten. Store all coherent checksums AFTER every identity write.
    // Pair 2 included: NSE-2 verifies it (CS when skipped), and the @0x3E area
    // sum inside its span is resealed first so the store covers final data.
    static const struct { unsigned data, len, store; } pairs[] = {
        { 0x00u,  20u, 0x14u  },   // O=0,    N=20
        { 0x18u,  12u, 0x24u  },   // O=24,   N=12
        { 0x28u, 0x18u, 0x40u  },   // O=40,   N=24 (span covers tune field)
        { 0x44u, 480u, 0x224u },   // O=68,   N=480 (covers the 0x44/0x50 SIML set)
        { 0x228u, 20u, 0x23Cu },   // O=552,  N=20
    };
    for (unsigned p = 0; p < 5u; ++p) {
        if (p == 2) continue;      // tune-field overlap: written after tune
        unsigned t = 0;
        for (unsigned i = 0; i < pairs[p].len; ++i) t += ee[pairs[p].data + i];
        t = (~t) & 0xFFFFFFFFu;
        ee[pairs[p].store + 0] = (uint8_t)(t >> 24);
        ee[pairs[p].store + 1] = (uint8_t)((t >> 16) & 0xFF);
        ee[pairs[p].store + 2] = (uint8_t)((t >> 8) & 0xFF);
        ee[pairs[p].store + 3] = (uint8_t)(t & 0xFF);
    }
    record_area_cksum_family(m, "5110i");
    {   // pair 2 last: its span just changed under it via the tune re-fix
        unsigned t = 0;
        for (unsigned i = 0; i < pairs[2].len; ++i) t += ee[pairs[2].data + i];
        t = (~t) & 0xFFFFFFFFu;
        ee[pairs[2].store + 0] = (uint8_t)(t >> 24);
        ee[pairs[2].store + 1] = (uint8_t)((t >> 16) & 0xFF);
        ee[pairs[2].store + 2] = (uint8_t)((t >> 8) & 0xFF);
        ee[pairs[2].store + 3] = (uint8_t)(t & 0xFF);
    }
    // NOTE: no tune-checksum rewrite here. The NSE-2 tune check accepts the
    // legacy value computed over the donor bytes; recomputing it over the
    // provisioned span (SIML @0x44/@0x5C, pair-2 store @0x40) BREAKS element 18
    // (verified: C4->84 verdict + CONTACT SERVICE). The firmware's tune span
    // evidently excludes the record area we rewrite, so the donor value stands.
}

void eeprom_provision(struct Mad2* m, int from_file) {
    if (getenv("EE5110_RAW")) return;   // opt out of all provisioning (checksum-fault A/B)
    legacy_checksum_fixups(m);          // per-revision tune checksums + DSP-fault latch
    // from_file: the EEPROM came from a user EE5110=<file>, i.e. possibly live saved
    // state — not the baked factory template. Identity invention (erased-slot init
    // from fallback) and the security-level reset are template-only; every record
    // rebind and checksum here is otherwise a fixed point over saved state.
    int seed_defer = faid_provision(m, !from_file); // FAID identity + identity checksums (models that opt in)
    legacy_nsb_finalize(m);             // NSB calib checksums over the final record state
    record_cksum_5110i(m);              // NSE-2 record checksum (must follow every record write)
    // Self-maintaining deferral flag for the preload completion above. The NSE-2
    // sub14/sub15 rebind defers the same way when flash is still unmapped at load.
    m->i2c_family_pending =
        ((m->model && m->model->eeprom_lowrec && !m->mem) || seed_defer) ? 1 : 0;
}
