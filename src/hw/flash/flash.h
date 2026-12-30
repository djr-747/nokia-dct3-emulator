/* x16 NOR peripheral. The bus presents the array in CPU byte order.
 *
 * The machine holds one FlashState by value inside Mad2, seeds the geometry
 * from the model profile via flash_init, and passes the live RAM + mask on
 * every access (RAM is bound after init); this package never names Mad2 or
 * the model profile. Vpp is an external input supplied by the board owner.
 */
#ifndef HW_FLASH_FLASH_H
#define HW_FLASH_FLASH_H

#include <stdint.h>
#include "core/dct3_flash_id.h"

enum FlashCommandSet {
    FLASH_COMMAND_B3 = 1,
    FLASH_COMMAND_C3,
    FLASH_COMMAND_SHARP_LRS13A1,
    FLASH_COMMAND_ST,
    FLASH_COMMAND_INTEL_LEGACY,
    FLASH_COMMAND_ARRAY,
    FLASH_COMMAND_JEDEC,
    FLASH_COMMAND_SHARP_LRS1360C,
    FLASH_COMMAND_SHARP_LRS13071
};

enum FlashOperation {
    FLASH_OP_NONE, FLASH_OP_PROGRAM, FLASH_OP_ERASE, FLASH_OP_OTP,
    FLASH_OP_LOCK, FLASH_OP_UNLOCK_ALL, FLASH_OP_PERMANENT_LOCK, FLASH_OP_CHIP_ERASE
};

/* 8 MiB top-boot device: 127 main blocks and eight parameter blocks. */
#define FLASH_MAX_BLOCKS 135u

// Profile-fixed geometry, cached at init.
typedef struct FlashGeometry {
    uint32_t base;          // flash_base: start of the flash region
    uint32_t size;          // flash_size (0 = unknown geometry: uniform blocks)
    uint32_t eeprom_base;   // CPU start of the settings tail, zero for a separate EEPROM
    uint32_t param_base;    // parameter-block region start (0 = generic top-boot)
    uint32_t param_block;   // parameter-block size (0 = 8 KB default)
    uint16_t id_manufacturer; // JEDEC manufacturer ID (0 = shared Intel default)
    uint16_t id_device;       // JEDEC device ID (0 = Intel B3 top-boot at mapped capacity)
    Dct3FlashProtection protection; // optional C3-compatible PR image
    uint8_t direct_a21;       // 4 MiB direct wiring swaps the CPU and chip halves
    uint8_t revision;         // optional revision differentiating shared IDs
    /* Nominal WSM durations in the owning 13 MHz guest clock. Zero selects
     * the declared part's nominal 3V timing. Overrides are explicit fixtures. */
    uint32_t program_cycles;
    uint32_t param_program_cycles;
    uint32_t param_erase_cycles;
    uint32_t main_erase_cycles;
    uint32_t suspend_cycles;
    uint32_t erase_suspend_cycles;
} FlashGeometry;

typedef struct FlashSector {
    uint32_t start;          /* CPU address of first byte */
    uint32_t size;
    uint32_t offset;         /* physical offset of first byte */
    uint16_t index;          /* physical sector number for locks */
    uint8_t region;          /* physical CFI region */
    uint8_t parameter, wp;   /* small sector timing and external protection */
} FlashSector;

/* Returns zero outside the window or without an established erase map.
 * The backing array is always addressed with CPU addresses. */
/* On-board command support is independent of service writer availability.
 * The original service table remains available via dct3_flash_part(). */
const Dct3FlashPart *flash_guest_part(uint32_t id, unsigned revision);
enum Dct3NorFamily flash_geometry_family(const FlashGeometry *geo);
int flash_sector(const FlashGeometry *geo, uint32_t address, FlashSector *out);

typedef struct FlashWordBuffer {
    uint32_t addr;
    uint16_t words[16];
    uint8_t count;
} FlashWordBuffer;

typedef struct FlashSharpS3 {
    FlashWordBuffer active, input;
    uint16_t loaded;          /* word positions in the input buffer */
    uint8_t phase, queued;
    uint8_t xsr;              /* latched by each E8 command */
    uint8_t sts;              /* zero selects the ready/busy level */
    uint32_t sts_pulses;      /* completion edges on the unwired STS pin */
    uint8_t invalid[32];      /* BSR.1, retained on RP# */
} FlashSharpS3;

typedef struct FlashState {
    FlashGeometry geo;
    uint8_t command_set;    // selected by the declared JEDEC part
    uint8_t lock_setup;     // C3 60h awaits a lock/unlock/lock-down confirmation
    uint8_t wp_high;        // physical WP#: B3 boot protection / C3 lock-down
    uint8_t sharp_permanent_lock; // NV global lock configuration fuse
    uint8_t block_lock[FLASH_MAX_BLOCKS]; // C3 DQ1 lock-down, DQ0 software lock
    uint8_t  mode;          // 0 array, 1 status, 2 identifier, 3 CFI, 4 JEDEC poll, 5 XSR
    uint8_t  jedec_step;    // unlock / command / data sequence
    uint8_t  jedec_poll;    // complement of DQ7 and the DQ6 toggle phase
    uint8_t  prog;          // 1 = next flash write programs a word
    uint8_t  pr_prog;       // 1 = C0 protection-program setup consumes next write
    uint8_t  erase;         // 1 block / 2 Sharp full-chip setup awaits D0h
    uint8_t  sr;            // Intel status register (SR.7 ready, SR.3/4/5 error bits)
    uint8_t  busy;          // WSM operation active (status reads never change it)
    uint8_t  vpp;           // Vpp programming voltage enabled (IO_UIF_CTRL3 0x33 bit0)
    uint64_t programs;      // count of word programs
    uint64_t erases;        // count of accepted erase commands
    uint32_t codewrite;     // DIAG: last program/erase outside settings
    uint32_t eeprom_generation; // changes to the backing array, zero until first change
    uint64_t cmds;          // DIAG: count of all command writes to the flash region
    uint64_t eeprom_programs;  // DIAG: programs admitted in the EEPROM partition
    uint32_t last_cmd_addr;    // DIAG: last flash command/program target address
    uint64_t cycle;            // last supplied guest time
    uint64_t deadline;         // zero when WSM idle
    uint32_t pending_addr;
    uint32_t pending_value;
    uint32_t pending_size;     // program width or erase block bytes
    uint8_t pending_kind;      // enum FlashOperation
    uint8_t suspended;
    uint8_t reset_asserted;    // physical RP# low, independent of CPU reset
    uint64_t interrupted_operations;
    uint64_t completion_cycle; // completion if WSM continues running
    uint64_t suspend_cycle;    // accepted B0 request's acknowledgement time
    uint64_t remaining_cycles;
    uint64_t erase_resume_deadline; // Sharp minimum nominal resume interval
    struct {
        uint32_t addr, size;
        uint64_t remaining_cycles;
        uint8_t valid;
    } suspended_erase;         // parent while programming a different block
    /* Derived big-endian bus image: status repeats one word; identifier
     * addresses use 512 bytes. Unspecified identifier locations read ones. */
    uint32_t fetch_words[128];
    /* Mutually exclusive Sharp dies. LRS13A1 words 89h..FFFh are OTP.
     * LRS13071 has two write buffers and no OTP. */
    union {
        uint8_t sharp_otp_tail[0x2000u - 0x112u];
        FlashSharpS3 s3;
    };
} FlashState;

void     flash_init(FlashState *st, const FlashGeometry *geo);
/* Compare the fitted part and board wiring after flash_init. Array data,
 * protection bytes, lock bits, pins and pending operations are mutable. */
int      flash_same_device(const FlashState *a, const FlashState *b);
uint16_t flash_query_word(const FlashState *st, uint32_t offset);
/* The owner advances guest time independently of bus polling. Commits due
 * operations before subsequent array reads/fetches and persistence saves. */
void     flash_advance_to(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                          uint64_t cycle);
/* Physical RP# / power-loss contract. Interrupted locations are unspecified
 * by the chip: this model selects zeroes within only the affected word/block.
 * Returns -1 if an affected array cannot be materialized (owner unbound). */
int      flash_set_reset(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                         uint64_t cycle, int asserted);
/* External WP# level, independent of RP# and retained across chip reset. */
void     flash_set_wp(FlashState *st, int high);
/* Advance with the prior supply before changing the physical Vpp input.
 * SR.3 is sampled at operation admission/verification, not continuously. */
void     flash_set_vpp(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                       uint64_t cycle, int enabled);
/* Rebase the owner clock after it has advanced WSM to the old current time.
 * A CPU-only reset does not imply asserting the external chip's RP# pin. */
int      flash_rebase_time(FlashState *st, uint64_t cycle);
/* Direct instruction-fetch image, or NULL for normal array mode. */
const uint32_t* flash_fetch_words(const FlashState *st, uint32_t *mask);
// Returns the value to deliver for a flash read; ram_value is the array data.
uint32_t flash_read(FlashState *st, const uint8_t *mem, uint32_t mem_mask,
                    uint32_t addr, int size, uint32_t ram_value);
/* A bus that advances time at the read must sample the array afterwards. */
uint32_t flash_read_at(FlashState *st, uint8_t *mem, uint32_t mask, uint64_t cycle,
                       uint32_t addr, int size);
// Handles a write to the flash region (command or program data).
void     flash_write(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                     uint32_t addr, uint32_t value, int size);

#endif // HW_FLASH_FLASH_H
