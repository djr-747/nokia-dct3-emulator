/* Immutable product/assembly evidence and a per-handset hardware selection.
 * The frontend supplies image evidence and explicit choices. This layer
 * has no environment, filesystem or mutable global state. */
#ifndef DCT3_MODELS_BOARD_H
#define DCT3_MODELS_BOARD_H
#include <stddef.h>
#include "core/dct3_bus.h"
#include "models/dsp54_model_contract.h"

struct ModelProfile;

typedef enum {
    BOARD_VPP_DIRECT, BOARD_VPP_GENOUT1, BOARD_VPP_EXTERNAL,
    BOARD_VPP_RAMP54, BOARD_VPP_RAMP56_C3, BOARD_VPP_SETTLE
} BoardSupply;
typedef enum { BOARD_A21_LINEAR, BOARD_A21_DIRECT, BOARD_A21_INVERTED } BoardA21;

/* The physical chip determines addressing, page wrap and the function
 * of pin 7. A provisional family has no Nokia order number. */
typedef enum {
    SERIAL_WP_NONE, SERIAL_WP_UPPER_QUARTER, SERIAL_WP_ALL, SERIAL_WC_ALL
} Dct3SerialControl;
typedef struct {
    const char *order, *family;
    uint8_t kib, address_bytes, page_bytes;
    Dct3SerialControl control;
} Dct3SerialPart;

/* The program's transfer limit and the station's loader settings may
 * differ from the chip geometry and actual GENIO connections. */
typedef struct Dct3SerialMemory {
    const char *component;
    const Dct3SerialPart *part;
    uint8_t firmware_kib, loader_kib, write_group_bytes; /* zero for unverified software */
    uint8_t scl, loader_wc, control_bit; /* zero control means no confirmed wire */
} Dct3SerialMemory;

typedef struct {
    const char *model, *type, *assembly;
    uint32_t busc;
    uint16_t sram_kib, loader_kib;  /* zero installed size means unresolved */
    uint8_t flash_mib;
    const Dct3SerialMemory *serial;
    BoardSupply supply;
    BoardA21 a21;
    uint8_t dual_bank_risk, early_hpi;
} Dct3BoardProduct;

/* A mask is manufactured into a MAD. Its order number can appear on
 * several assemblies, and different printed versions can share an order.
 * The ASIC register byte is a separate bus observation. */
typedef struct {
    const char *order, *family, *versions, *models, *source;
    Dsp54RfProtocol protocol;
    uint8_t inferred; /* firmware compatibility, absent from parts list */
} Dct3MadPart;

typedef struct {
    const char *record, *models, *board, *order, *issue;
    const char *processor, *version, *component, *process, *package, *position;
    const char *memory_order, *evidence;
    const char *serial_position;
    const Dct3SerialPart *serial_part; /* only when listed against this assembly */
    const Dct3MadPart *mad;
    Dsp54RfProtocol drawing_mask; /* only for rows without an identified part */
    Dsp54RfTopology radio;
    uint8_t observed;
} Dct3Assembly;

typedef enum {
    BOARD_LEGACY, BOARD_ALTERNATIVE, BOARD_DOCUMENTED, BOARD_BENCH
} BoardEvidence;

/* Stored on a resolved ModelProfile while existing peripherals migrate.
 * Hardware fields in that profile are the fitted values. */
typedef struct {
    char id[32];
    const Dct3BoardProduct *product;
    const Dct3Assembly *assembly;
    const Dct3MadPart *mad;
    BoardEvidence evidence;
    const Dct3BusTiming *timing;
    ModelDspBoard fitted_dsp;
    uint8_t cosim_only, io2_sampled;
    const char *reason;
} Dct3BoardBinding;

/* Legacy receivers use the original linear service and save contract.
 * On a 4 MiB part the inverted connection gives that same array order. */
static inline BoardA21 dct3_board_a21(const Dct3BoardBinding *board)
{
    return board && board->product && board->evidence != BOARD_LEGACY
        ? board->product->a21 : BOARD_A21_LINEAR;
}

typedef struct {
    const char *id, *asic, *chip;
    const uint8_t *flash;
    size_t length;
    Dsp54RfProtocol dsp; /* verified explicit program, or UNKNOWN */
    uint8_t raw, cable;
} Dct3BoardRequest;

const Dct3BoardProduct *dct3_board_product(const char *name);
/* The effective socket includes any part identified on the assembly.
 * An absent memory returns a zero descriptor. */
Dct3SerialMemory dct3_board_serial(const struct ModelProfile *model);
const Dct3MadPart *dct3_mad_part(const char *order);
const Dct3Assembly *dct3_board_record(size_t index);
const struct ModelProfile *dct3_board_model(const char *id);
Dsp54RfProtocolMask dct3_board_uploads(const Dct3BoardProduct *product,
                                        const uint8_t *image, size_t bytes);
/* NULL on success. Invalid explicit choices leave the caller's output intact. */
const char *dct3_board_resolve(const struct ModelProfile *model,
                               const Dct3BoardRequest *request,
                               struct ModelProfile *out);
#endif
