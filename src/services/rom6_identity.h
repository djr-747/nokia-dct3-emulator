// rom6_identity — backend-neutral pre-boot identity flow for ROM6 images.
//
// A DCT3 handset binds every security record (FLASH-ID / SIMlock p1+p2 / IMEI) to
// one 4-byte COBBA serial: sel_alg() XORs the 12-byte record tables with that serial,
// so the records only decode to structured plaintext under the TRUE key. A real-handset
// dump (e.g. the 3310 "Factory Reset" image) carries its donor's records; the co-sim DSP
// decodes them with whatever COBBA registers the bridge models (00160010 at defaults).
// Under the wrong key the decode is noise and the firmware's local security rejects it.
//
// Before boot, this service recovers the image's TRUE identity and provisions the DSP
// to match. A configured original-identity mirror is completed separately.
//   CONSISTENT  records decode under a recovered key -> preserve the primary records.
//   INCONSISTENT (virgin/erased EEPROM etc.) -> bake a coherent record set bound to the
//               modeled DSP key into the EEPROM region, then provision the DSP.
//
// Pure compute: every knob arrives in Rom6IdentityConfig (resolved by the caller at
// the application edge), every status line goes to the caller-supplied emit sink,
// and the verdict lands in Rom6IdentityReport. This unit performs no environment,
// process, file, or logging-policy calls of its own.
// The caller selects whether this service is active and supplies any explicit opt-out;
// the service itself has no backend or emulator-mode dependency.
//
// Every check reuses services/dct3_calcul.* — nothing here re-derives the cipher.
#ifndef DCT3_ROM6_IDENTITY_H
#define DCT3_ROM6_IDENTITY_H

#include <stddef.h>
#include <stdint.h>

// Identity-block layout, relative to the block base (3310 v5.79 file 0x1D0026 =
// EEPROM partition + 0x26; the same relative shape as the ROM-4 low records).
enum {
    ROM6_ID_OFF_IMEI  = 0x00,   // 12B IMEI record (mode 3)
    ROM6_ID_OFF_BCD   = 0x0C,   // 7B straight-BCD IMEI14 + 1B 0xFF terminator
    ROM6_ID_OFF_FAID  = 0x14,   // 12B FLASH-ID record (mode 1)
    ROM6_ID_OFF_LOCK1 = 0x20,   // 12B SIMlock part 1 (mode 2)
    ROM6_ID_OFF_LOCK2 = 0x2C,   // 12B SIMlock part 2 (mode 2)
    ROM6_ID_BLOCK_LEN = 0x38,
};

// Default keyspace: byte 0 is 0x00 on every known-COBBA shape (reference 0013AB0F,
// measured 5110 00160010, synthesized 00<model>42), so 2^24 keys.
#define ROM6_ID_KEY_LO_DEFAULT 0x00000000u
#define ROM6_ID_KEY_HI_DEFAULT 0x00FFFFFFu

// ROM6's verified unlocked pair is distinct from the generic Calcul default:
// the Factory Reset 3310 oracle carries SIMlock-2 byte 8 = 0x08.
extern const uint8_t ROM6_ID_LOCK1_DEF[12];
extern const uint8_t ROM6_ID_LOCK2_DEF[12];

typedef struct {
    uint8_t imei[12], faid[12], lock1[12], lock2[12];
    uint8_t bcd[7];
} Rom6IdentityBlock;

// Single-key verdict (verify_key shape): strict = IMEI template match against the
// block's own BCD; faid_ok = ppm_crc structure (zero tail + complemented CRC copy,
// CRC-value-independent); lock_ok = unlocked pair (REPORTED — a real handset may
// carry a locked pair, so it never gates the verdict).
typedef struct {
    int strict, faid_ok, lock_ok;
    uint8_t imei_plain[12], faid_plain[12], lock1_plain[12], lock2_plain[12];
} Rom6VerifyOut;

// Observer port: the service formats every status line and hands it here. May be
// NULL (silent). The sink owns the destination; bytes arrive in run order.
typedef void (*Rom6IdentityEmit)(void* ctx, const char* text);

// Edge-resolved configuration IN. The caller reads the process environment (or any
// other source) and fills this; the service never consults anything but the struct.
typedef struct {
    int opt_out;                 // ROM6_IDENTITY=0/off (A/B the fault)
    const char* opt_out_value;   // raw ROM6_IDENTITY value, for the status line
    uint32_t key_lo, key_hi;     // ROM6_KEY_LO/HI keyspace bounds (inclusive)
    int have_user_regs;          // a DSP54_COBBA_REG5/6 pin is present (wins)
    uint8_t dsp_key[4];          // modeled key (honors the pin when present)
    int have_cached_key;         // manifest hit: try cached_cobba before searching
    uint8_t cached_algo;         // algo the entry was stored under (informational:
                                 //  the first-try verify runs under the flow's own
                                 //  algo, exactly like the search would)
    uint8_t cached_cobba[4];     // candidate COBBA serial from the manifest
    uint32_t origimei_slot;      // FFS mirror slot for the OrigIMEI record
                                 // (profile-driven; 0 = leave the record alone)
    int origimei_journal;        // verified Store A updates cover the mirror and checksum
    Rom6IdentityEmit emit;       // status sink, may be NULL
    void* emit_ctx;
} Rom6IdentityConfig;

// Verdict + provision data OUT. `code` is ROM6_ID_* below; `provision` tells the
// edge to publish reg5/reg6 for the DSP bridge before it lazy-inits.
typedef struct {
    int code;
    uint8_t algo;
    uint8_t cobba[4];            // winning key (CONSISTENT/BAKED only)
    uint8_t msid[13];
    uint8_t crc[4];
    int have_msid;               // mint succeeded
    uint16_t reg5, reg6;         // DSP regs for cobba (provision only)
    int provision;               // edge must publish REG5/REG6 + report them
    int locks_rewritten;         // pair bytes changed by the incoherent bake
    uint64_t tested;             // keys scanned (0 when no scan ran)
    double wall_s;               // scan wall time
} Rom6IdentityReport;

typedef void (*Rom6IdentityPublish)(void* ctx, const Rom6IdentityReport* report);

// Refresh FFS pair-file entries inside a loaded EEPROM partition image:
// runs of >=2 consecutive [60 ii 00 oo][24B pair] records with ii/oo stepping
// +0x18 at stride 28 or 36 (stride-36 entries carry an 8B per-entry trailer
// past the pair that is never touched; FuBu8850 v5.31 keeps 20 stale pair
// entries in two stride-36 files a stride-28-only walk misses).
// Every non-erased payload that differs from the default unlocked encoding
// under `key` is rewritten; headers are never touched. Returns entries
// rewritten. Read-only unless a confirmed run is found; the image is
// `const` on a miss.
int rom6_identity_ffs_refresh(uint8_t* part, size_t part_len, uint8_t algo,
                              const uint8_t key[4],
                              Rom6IdentityEmit emit, void* emit_ctx);

// FAID completeness (bake branch only): provision the stored-expected source
// field with the firmware's own computed value (16-bit block sum over the
// ASCII full-IMEI block + the image's addend byte), so a baked image passes
// the FAID check at boot. `blk_base` is the scan-located store-A payload,
// `avail` the bytes available there, `digits14` the baked 14-digit IMEI the
// block is derived from. Applies the first validated line rule (NSM record,
// 3310 field-0x701, FFS `d83b30d8` record, virgin slot NSM9DA); returns 1 when it wrote the
// expected halfword, 0 when already complete or when no rule validates
// (fail-safe: the image is then byte-identical). No reseal: every site sits
// outside the checksummed security record.
int rom6_identity_faid_complete(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                 size_t avail, const char* digits14);

// 16-byte 0x6405-block sum shared by the FAID and seccode boot gates: additive
// sum16 of the ASCII full IMEI (14 digits + Luhn check) + NUL. Returns 0
// (skip) on non-digit input.
int rom6_identity_block_sum(const char* d14, uint32_t* sum);

// Checksum-directory refresh (bake branch only): on the 4 MB NSM-5/NSM-4
// calibration store (5210/8855) the record-0x10B directory entry
// `10 b0 01 1c` covers the PMM payload window the bake rewrote, and the
// firmware's boot gate (additive sum over payload [0..283] vs the
// directory value) posts CONTACT SERVICE on mismatch. Recomputes the
// directory BE32 from the post-bake image bytes. `blk_base` is the
// scan-located store-A payload, `avail` the bytes available there.
// Returns 1 when it wrote the directory value, 0 when already complete
// or when the entry does not validate (fail-safe: the image is then
// byte-identical). The entry sits outside the checksummed security
// record, so no reseal is needed.
int rom6_identity_ckdir_refresh(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                size_t avail);

// Checksum-directory refresh, second shape (bake branch only): the 2 MB
// NSM-2 FuBu store (FuBu8850 v5.31) keeps 10-byte (tag, record, offset,
// BE32) directory entries `pp pp 10 37 01 1c` for the same boot gate
// (additive sum over the live 288-byte record vs the directory value).
// The live record is not byte-identical to the post-bake image: the
// firmware installs flash defaults over [0..19] (including a defaults-
// table BCD the FAID check's block is built from) and tiles the uploaded
// pair over [0x20..0x10F], so the update is a delta:
// newdir = olddir + NPAIR * (sum(new pair) - sum(old pair)) + tabledelta,
// with NPAIR = (PAIRSLOTS_END - OFF_LOCK1) / PAIR_LEN and tabledelta the
// first validated table's (new BCD - old BCD) sum (0 when no table needs
// it). The new pair is the bake's own unlocked encoding under (algo,
// key); the old pair is the first confirmed FFS-run payload as found;
// the tables (7 valid-BCD bytes + 0xFF terminator preceding a marker)
// are synced to digits14, which also heals the FAID block source.
// Every validated entry is updated. Returns the number of entries
// written, 0 when none validates (fail-safe apart from logged table
// syncs). Tried after CKDIR.
int rom6_identity_ckdir2_refresh(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                 size_t avail, uint8_t algo,
                                 const uint8_t key[4], const char* digits14);

// Locate the identity block inside a loaded EEPROM partition image: scan
// `part[0..part_len)` for the magic-framed PMM active block (`f0 f0 ff f8
// 00 01` + "EEPROM" at +6, the frame the firmware itself locates) and return
// its payload offset (frame + 0x26 = store-A logical 0) in `payload_off`.
// Returns 1 on a hit, 0 when no active block is present (blank/inactive
// frames carry `ff fe` + no magic and are skipped). No addresses in, no
// addresses out: the offset derives from the image bytes (verified stable:
// identical frame words in 3310 v5.79 Factory-Reset @0x1D0000, FuBu v6.39,
// 8210 v5.31 and 8850 v5.31 @0x1E0000).
int rom6_identity_locate(const uint8_t* part, size_t part_len,
                         uint32_t* payload_off);

// Read the stored 5-digit security code at store-A logical 0x110 (3 BCD bytes
// {d0d1,d2d3,d4<<4}, the layout describes for the
// 3310 and byte-verified identical in 14 populated ROM6 images). `payload_off` is the
// rom6_identity_locate payload. Returns 1 with NUL-terminated `code5` when the
// first five nibbles are BCD; `cksum_ok` (may be NULL) reports the BE32 record
// checksum at logical 0x11C over bytes [0..0x11B]. Returns 0 when unreadable
// (short image, virgin/erased slot, or a foreign layout — never guess digits).
// Read-only: the image is `const` here, never baked over.
int rom6_identity_seccode(const uint8_t* image, size_t image_len,
                          uint32_t payload_off, char code5[6], int* cksum_ok);

// Read the second half of the dual: the 8-byte encrypted code block at
// store-A logical 0x66C (field 0x701; bytes[0:4] = ciphertext over the FFS
// 0x6405 key, bytes[6:8] = FAID expected —).
// The menu verify compares THIS block, not the plaintext above, and FuBu
// images can carry a divergent pair (v5.79: plain 12345, real 62628), so the
// edge reports both halves. Returns 1 with `enc8` filled, 0 when out of
// range. Read-only; decoding the ciphertext needs the per-build digest +
// FFS + xortable and is deliberately out of scope here.
int rom6_identity_seccode_enc(const uint8_t* image, size_t image_len,
                              uint32_t payload_off, uint8_t enc8[8]);

// Decode every record under one COBBA serial. Returns 1 with `out` filled, 0 on a
// bad selector.
int rom6_identity_verify(const Rom6IdentityBlock* blk, uint8_t algo,
                         const uint8_t cobba[4], Rom6VerifyOut* out);

// Brute-force lo..hi (inclusive, first hit wins). Returns 1 with `found` set, 0 when
// nothing in range decodes. `tested` (may be NULL) reports keys scanned. Fail-fast
// per key: IMEI loose screen, then strict + FAID structure, locks decoded for the
// report only. Single-threaded and deterministic (linear key order). Progress lines
// stream to `emit` (may be NULL) as the scan runs.
int rom6_identity_search(const Rom6IdentityBlock* blk, uint8_t algo,
                         uint32_t lo, uint32_t hi, uint32_t* found,
                         uint64_t* tested,
                         Rom6IdentityEmit emit, void* emit_ctx);

// Mint the MSID matching recovered records: CRC inverted through the ppm mask
// (probed FROM calcul_ppm_crc, not re-typed), COBBA from the search, signature
// constant + free byte 0x00. `crc` (may be NULL) gets the inverted CRC.
int rom6_identity_mint_msid(uint8_t algo, const uint8_t faid_plain[12],
                            const uint8_t cobba[4], uint8_t msid[13],
                            uint8_t crc[4]);

// COBBA registers 5/6 for a serial: the inverse of the resident 1F0C/1F0D packing
// (w0 = (reg5&0xFFF)>>4, w1 = ((reg5&0xF)<<12)|(reg6&0xFFF)).
void rom6_cobba_regs(const uint8_t cobba[4], uint16_t* reg5, uint16_t* reg6);

// The pre-boot flow. `image` is the loaded flash file bytes (writable: the bake
// branch writes records), `block_off` the identity block's file offset, `msid13`
// the profile's pinned MSID (may be NULL/zero: algo falls back to 0x83, the bake
// CRC to zeros), `fb_imei14` the fallback digits for an erased BCD slot.
// `cfg` carries every knob + the status sink; `rep` (may be NULL) takes the verdict.
// Returns ROM6_ID_* below. NEVER aborts the boot: every failure degrades to "boot
// with the modeled defaults" after reporting.
enum {
    ROM6_ID_NOOP = 0,       // caller-disabled or explicitly opted out: nothing done
    ROM6_ID_CONSISTENT = 1, // decoded, primary identity preserved
    ROM6_ID_BAKED = 2,      // virgin/incoherent: records baked + DSP provisioned
    ROM6_ID_ERROR = -1,     // bad inputs: reported, boot proceeds on defaults
};
int rom6_identity_preboot(uint8_t* image, size_t image_len, uint32_t block_off,
                          const uint8_t msid13[13], const char* fb_imei14,
                          const Rom6IdentityConfig* cfg, Rom6IdentityReport* rep);

// Frontend entry point for a fully loaded image. Call after every flash/EEPROM
// overlay and before machine initialization. `eeprom_off/eeprom_len` identify
// the loaded EEPROM partition within `image`; the active identity block is
// found from its frame bytes, never from a model address. MSID byte 0 is the
// algorithm selector and must be 0x81, 0x82, or 0x83. On a successful bake,
// refreshes matching FFS pair records in that partition under the resolved key.
// The preboot service is given the absolute end of this partition as its image
// bound, so identity and adjacent-store writes cannot cross into another region.
// A consistent block may still need its original-identity mirror. Returns the
// resolved ROM6_ID_* verdict, copied to `rep` when non-NULL. This layer is
// backend-neutral; the caller publishes `rep`'s typed identity to its runtime
// after machine initialization as needed.
int rom6_identity_prepare(uint8_t* image, size_t image_len,
                          size_t eeprom_off, size_t eeprom_len,
                          const uint8_t msid13[13], const char* fb_imei14,
                          const Rom6IdentityConfig* cfg, Rom6IdentityReport* rep);

// Profile-edge convenience for backends whose ROM6 policy is the shared default:
// derive the DSP key from the profile MSID, bound the EEPROM partition to the
// loaded image, prepare it, then publish the report through the caller adapter.
int rom6_identity_prepare_partition(uint8_t* image, size_t image_len,
                                    uint32_t flash_base, uint32_t eeprom_base,
                                    size_t eeprom_size, const uint8_t msid13[13],
                                    const char* fb_imei14, uint32_t origimei_slot,
                                    int origimei_journal, int opt_out,
                                    const uint8_t cached_serial[4],
                                    Rom6IdentityEmit emit, void* emit_ctx,
                                    Rom6IdentityPublish publish, void* publish_ctx);

#endif // DCT3_ROM6_IDENTITY_H
