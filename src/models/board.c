#include "models/model.h"
#include "models/mcu_id.h"
#include <string.h>

typedef struct {
    const char *type, *version, *date;
    Dsp54RfProtocolMask protocols;
} BoardUpload;

#define ROM(n) DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM##n)
#include "models/board_catalogue.h"
#undef ROM
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

/* M4. The 6110 SRAM halfword takes twice the byte interval.
 * Both NSM-3 specimens gave the same rates, including the NOR leaf.
 * These are fits to instruction sequences at one BusC per assembly. */
static const Dct3BusTiming nsm3_a1 = {
    .control = 0x590f6520, .reset_control = 0x7f0f00c3,
    .sram8 = 2, .sram16 = 2, .hpi16 = 2, .nor16 = 2,
    .io8 = 2, .nor_fetch16 = 2, .gensio25 = 12
};
static const Dct3BusTiming nse3_23 = {
    .control = 0x6a0f6120, .reset_control = 0x7f0f00c3,
    .sram8 = 3, .sram16 = 6, .hpi16 = 2, .nor16 = 3,
    .io8 = 2, .gensio25 = 12
};

/* The December MAD2 reset observations identify two different NSM-3
 * specimens. Neither the flash manufacturer nor the release alone
 * determines IO2 or a printed board issue. Remaining pairings are from
 * the station bench register. Zero leaves an unmeasured pin unspecified. */
typedef struct {
    const char *id;
    Dsp54RfProtocol protocol;
    uint32_t nor;
    uint8_t asic, held, released;
    const Dct3BusTiming *timing;
    uint8_t receiver_noise;  /* Include vacant-channel noise on this receiver. */
} BoardFitting;

static const BoardFitting fittings[] = {
    {"3310-r6-st", DSP54_RF_PROTOCOL_ROM6, 0x00200090, 0xa1, 0, 0, NULL, 0},
    {"8210-r5-sharp", DSP54_RF_PROTOCOL_ROM5, 0x00b00048, 0xa1, 0x40, 0x41, &nsm3_a1, 0},
    {"8210-r6-intel", DSP54_RF_PROTOCOL_ROM6, 0x008988c2, 0xa1, 0x50, 0x51, &nsm3_a1, 0},
    {"6110-r4-intel", DSP54_RF_PROTOCOL_ROM4, 0x00898892, 0x23, 0x00, 0x01, &nse3_23, 0},
    {"5110-r4-intel", DSP54_RF_PROTOCOL_ROM4, 0x00898892, 0x23, 0, 0, NULL, 0},
    {"6150-r4-sharp", DSP54_RF_PROTOCOL_ROM4, 0x00b00048, 0x24, 0, 0, NULL, 0},
    /* NSM-5 v5.40 ranks 69 vacant channels with an all-zero input.
     * The legacy receiver keeps the timing of its original start. */
    {"5210-r6-intel", DSP54_RF_PROTOCOL_ROM6, 0x008988c4, 0xa1, 0, 0, NULL, 1},
    {"6210-r6-intel", DSP54_RF_PROTOCOL_ROM6, 0x00898896, 0, 0, 0, NULL, 0},
};

const Dct3BoardProduct *dct3_board_product(const char *name)
{
    for (size_t i = 0; name && i < COUNT(products); ++i)
        if (!strcmp(products[i].model, name)) return &products[i];
    return NULL;
}

static Dct3SerialMemory serial_population(const Dct3BoardProduct *p, const Dct3Assembly *a)
{
    Dct3SerialMemory socket = p && p->serial ? *p->serial : (Dct3SerialMemory){0};
    if (a && a->serial_part) {
        socket.component = a->serial_position;
        socket.part = a->serial_part;
    }
    return socket;
}

Dct3SerialMemory dct3_board_serial(const ModelProfile *model)
{
    if (!model) return (Dct3SerialMemory){0};
    const Dct3BoardProduct *p = model->board.product;
    if (!p) p = dct3_board_product(model->name);
    return serial_population(p, model->board.assembly);
}

const Dct3MadPart *dct3_mad_part(const char *order)
{
    for (size_t i = 0; order && i < COUNT(processors); ++i)
        if (!strcmp(processors[i].order, order)) return &processors[i];
    return NULL;
}

const Dct3Assembly *dct3_board_record(size_t i)
{
    return i < COUNT(assemblies) ? &assemblies[i] : NULL;
}

static const char *suffix(const char *name, const char *id)
{
    size_t n = strlen(name);
    return id && !strncmp(name, id, n) && id[n] == '-' ? id + n + 1 : NULL;
}

const ModelProfile *dct3_board_model(const char *id)
{
    for (size_t i = 0; id && i < COUNT(products); ++i)
        if (suffix(products[i].model, id)) return model_by_name(products[i].model);
    return NULL;
}

static int component(const char *list, const char *name)
{
    size_t n = strlen(name);
    while (list[0]) {
        size_t k = strcspn(list, ",");
        if (n == k && !memcmp(list, name, n)) return 1;
        list += k;
        if (list[0]) ++list;
    }
    return 0;
}

/* The release and date together identify a surveyed MCU build. */
Dsp54RfProtocolMask dct3_board_uploads(const Dct3BoardProduct *product,
                                        const uint8_t *image, size_t bytes)
{
    Dct3McuId id;
    if (!product || !dct3_mcu_id(image, bytes, &id) || strcmp(product->type, id.type))
        return 0;
    for (size_t i = 0; i < COUNT(uploads); ++i) {
        const BoardUpload *u = &uploads[i];
        if (!strcmp(id.type, u->type) && !strcmp(dct3_mcu_release(&id), u->version) &&
            !strcmp(id.date, u->date))
            return u->protocols;
    }
    return 0;
}

static int parse_hex(const char *s, size_t len, uint32_t *out)
{
    if (!s || strlen(s) != len) return 0;
    uint32_t v = 0;
    for (; *s; ++s) {
        unsigned d;
        if (s[0] >= '0' && *s <= '9') d = *s - '0';
        else if (s[0] >= 'A' && *s <= 'F') d = *s - 'A' + 10;
        else if (s[0] >= 'a' && *s <= 'f') d = *s - 'a' + 10;
        else return 0;
        v = (v << 4) | d;
    }
    *out = v;
    return 1;
}

static const struct {
    const char *suffix;
    Dsp54RfProtocol protocol;
    Dsp54ImageId image;
} revisions[] = {
    {"r3", DSP54_RF_PROTOCOL_ROM3, DSP54_IMAGE_ROM3_UNSUPPORTED},
    {"r4", DSP54_RF_PROTOCOL_ROM4, DSP54_IMAGE_ROM4_PROGRAM},
    {"r5", DSP54_RF_PROTOCOL_ROM5, DSP54_IMAGE_ROM5_PROGRAM},
    {"r6", DSP54_RF_PROTOCOL_ROM6, DSP54_IMAGE_ROM6_PROGRAM}
};

static const char *choose_preset(const Dct3BoardRequest *r, Dct3BoardBinding *b,
                                 const BoardFitting **fitted, Dsp54RfProtocol *dsp)
{
    const char *model = b->product->model;
    const char *part = suffix(model, r->id);
    if (!part) return "BOARD conflicts with the selected model";
    if (!strcmp(part, "legacy")) return NULL;
    for (size_t i = 0; i < COUNT(fittings); ++i) {
        if (strcmp(r->id, fittings[i].id)) continue;
        *dsp = fittings[i].protocol;
        *fitted = &fittings[i];
        b->evidence = BOARD_BENCH;
        return NULL;
    }
    for (size_t i = 0; i < COUNT(revisions); ++i) {
        if (strcmp(revisions[i].suffix, part)) continue;
        b->evidence = BOARD_ALTERNATIVE;
        *dsp = revisions[i].protocol;
        return NULL;
    }
    if (!strncmp(part, "mad", 3)) {
        const Dct3MadPart *mad = dct3_mad_part(part + 3);
        if (!mad) return "unknown MAD order number";
        if (!component(mad->models, model)) return "MAD order is not recorded for this model";
        b->mad = mad;
        b->evidence = BOARD_DOCUMENTED;
        *dsp = mad->protocol;
        return NULL;
    }
    for (size_t i = 0; i < COUNT(assembly_names); ++i)
        if (!strcmp(assembly_names[i].name, r->id)) part = assembly_names[i].record;
    for (size_t i = 0; i < COUNT(assemblies); ++i) {
        const Dct3Assembly *a = &assemblies[i];
        if (strcmp(a->record, part) &&
            !(part[0] == 'b' && a->record[0] == 'B' && !strcmp(a->record + 1, part + 1))) continue;
        if (!component(a->models, model)) return "assembly is not assigned to this model";
        b->assembly = a;
        b->mad = a->mad;
        b->evidence = a->observed ? BOARD_BENCH : BOARD_DOCUMENTED;
        *dsp = a->mad ? a->mad->protocol : a->drawing_mask;
        if (!*dsp) return "assembly has no established DSP mask";
        return NULL;
    }
    return "unknown BOARD preset";
}

const char *dct3_board_resolve(const ModelProfile *model, const Dct3BoardRequest *request,
                               ModelProfile *out)
{
    if (!model || !out) return "missing receiving model";
    const Dct3BoardRequest empty = {0};
    const Dct3BoardRequest *r = request ? request : &empty;
    if ((unsigned)r->dsp > DSP54_RF_PROTOCOL_ROM6) return "invalid DSP mask";
    Dct3BoardBinding b = { .product = dct3_board_product(model->name) };
    if (!b.product) return "no board data for this model";
    if (model->mem.flash_size != (uint32_t)b.product->flash_mib << 20 ||
        model->i2c_eeprom_seed_size > model->i2c_eeprom_size ||
        model->i2c_eeprom_legacy_size > model->i2c_eeprom_size)
        return "model and board memory windows disagree";
    if (r->raw && r->length != model->mem.flash_size) return "raw flash does not fit receiving board";
    if (r->length > model->mem.flash_size) return "image exceeds receiving board capacity";
    /* A fixed receiver can be reprogrammed even if its current contents
     * cannot boot. With no hardware choice the initial upload evidence
     * also helps identify a raw image. Never reconsider it on reset. */
    const int fixed = (r->raw || r->cable) && (r->id || r->dsp);
    const Dsp54RfProtocolMask known = fixed ? 0 :
        dct3_board_uploads(b.product, r->flash, r->length);
    Dsp54RfProtocol preferred = DSP54_RF_PROTOCOL_UNKNOWN;
    for (size_t i = 0; i < COUNT(revisions); ++i)
        if (revisions[i].image == model->dsp_image_default) preferred = revisions[i].protocol;
    Dsp54RfProtocol dsp = preferred;
    AsicConfig pins = model->asic;
    const BoardFitting *fitted = NULL;
    b.reason = "product default";
    if (r->id) {
        const char *error = choose_preset(r, &b, &fitted, &dsp);
        if (error) return error;
        if (r->dsp && r->dsp != dsp) return "DSP54_IMAGE conflicts with BOARD";
        b.reason = "explicit board";
    } else if (r->dsp) {
        dsp = r->dsp;
        b.reason = "explicit DSP image";
    } else if (known) {
        Dsp54RfProtocolMask choices = known & model->dsp_rf_protocol_mask;
        if (!(choices & DSP54_RF_PROTOCOL_MASK(preferred))) {
            for (size_t i = 0; i < COUNT(revisions); ++i)
                if (choices & DSP54_RF_PROTOCOL_MASK(revisions[i].protocol))
                    dsp = revisions[i].protocol;
        }
        b.reason = known & (known - 1u) ? "multiple uploads, product preference" : "single known upload";
    }
    if (!dsp || !(model->dsp_rf_protocol_mask & DSP54_RF_PROTOCOL_MASK(dsp)))
        return "DSP mask unsupported on this product";
    if (known && !(known & DSP54_RF_PROTOCOL_MASK(dsp)))
        return "firmware has no upload for the selected DSP mask";
    if (dsp == DSP54_RF_PROTOCOL_ROM3 && !r->dsp)
        return "ROM3 needs an explicitly supported program and DROM";
    const char *label = "legacy";
    Dsp54ImageId image = model->dsp_image_default;
    for (size_t i = 0; i < COUNT(revisions); ++i) {
        if (revisions[i].protocol != dsp) continue;
        image = revisions[i].image;
        if (dsp != preferred) label = revisions[i].suffix;
    }
    if (r->id) {
        /* A register entry and the earlier name identify the same saved handset. */
        const char *name = r->id;
        for (size_t i = 0; b.assembly && i < COUNT(assembly_names); ++i)
            if (!strcmp(b.assembly->record, assembly_names[i].record)) name = assembly_names[i].name;
        if (strlen(name) >= sizeof b.id) return "BOARD name too long";
        strcpy(b.id, name);
        if (b.assembly && b.id[strlen(model->name) + 1] == 'B')
            b.id[strlen(model->name) + 1] = 'b';
    } else {
        if (strlen(model->name) + strlen(label) + 2 > sizeof b.id) return "model name too long";
        strcpy(b.id, model->name);
        strcat(b.id, "-");
        strcat(b.id, label);
        if (dsp != preferred) b.evidence = BOARD_ALTERNATIVE;
    }
    uint32_t nor = 0;
    if (fitted) {
        nor = fitted->nor;
        pins.asic_version = fitted->asic;
        b.timing = fitted->timing;
        if (fitted->released) {
            b.io2_sampled = 1;
            pins.dsp_reset_held = fitted->held;
            pins.dsp_reset_running = fitted->released;
        }
    }
    b.fitted_dsp = model_dsp_board(model, dsp);
    if (b.assembly && b.assembly->radio) b.fitted_dsp.rf_topology = b.assembly->radio;
    b.cosim_only = dsp == DSP54_RF_PROTOCOL_ROM5 || dsp != preferred;
    if (b.evidence != BOARD_BENCH || !pins.asic_version) pins.asic_version = b.fitted_dsp.asic_version;
    if (r->asic) {
        uint32_t value;
        if (!parse_hex(r->asic, 2, &value) || !value || value == 255)
            return "FLASHASIC needs a two-digit silicon revision";
        if (r->id && pins.asic_version && pins.asic_version != value)
            return "FLASHASIC conflicts with BOARD";
        pins.asic_version = (uint8_t)value;
    }
    if (r->cable && !pins.asic_version) pins.asic_version = 0xa1; /* virtual cable fallback */
    b.fitted_dsp.asic_version = pins.asic_version;
    if (r->id && b.evidence == BOARD_LEGACY) {
        nor = ((uint32_t)(model->flash_id.manufacturer ? model->flash_id.manufacturer :
                          DCT3_FLASH_MFR_INTEL) << 16) |
              (model->flash_id.device ? model->flash_id.device :
               dct3_flash_b3_top_device(model->mem.flash_size));
    }
    uint8_t revision = model->flash_id.revision;
    if (r->chip) {
        char word[9];
        uint32_t value;
        if (strcspn(r->chip, "@") != 8)
            return "FLASHCHIP needs eight hexadecimal digits and an optional @revision";
        memcpy(word, r->chip, 8);
        word[8] = 0;
        const Dct3FlashPart *part = parse_hex(word, 8, &value) ? dct3_flash_part(value) : NULL;
        if (!part || part->size != model->mem.flash_size)
            return "FLASHCHIP needs a supported eight-digit NOR ID matching the board window";
        if (nor && nor != value) return "FLASHCHIP conflicts with BOARD";
        if (r->chip[8]) {
            for (revision = 1; revision < NOR_REV_COUNT; ++revision)
                if (!strcmp(r->chip + 9, dct3_flash_revision_name(revision))) break;
            if (!dct3_flash_revision_matches(value, revision))
                return "FLASHCHIP revision is unknown or incompatible with the NOR ID";
        }
        nor = value;
    }
    Dct3SerialMemory socket = serial_population(b.product, b.assembly);
    const Dct3SerialPart *chip = socket.part;
    if (model->i2c_eeprom_size != (chip ? (uint32_t)chip->kib << 10 : 0))
        return "model and board memory windows disagree";
    if (chip && (socket.scl != (model->i2c_scl_bit ? model->i2c_scl_bit : 2) ||
                 chip->address_bytes != (model->i2c_two_byte_addr || chip->kib > 2 ? 2 : 1)))
        return "model and board serial wiring disagree";
    *out = *model;
    out->board = b;
    out->flash_id.revision = revision;
    out->asic = pins;
    if (fitted && fitted->receiver_noise) out->rf_offchannel_noise = 1;
    out->rf_topology = b.fitted_dsp.rf_topology;
    out->dsp_image_default = image;
    out->dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(dsp);
    if (nor && (out->flash_id.manufacturer != (nor >> 16) || out->flash_id.device != (uint16_t)nor)) {
        memset(&out->flash_id.protection, 0, sizeof out->flash_id.protection);
        out->flash_id.manufacturer = (uint16_t)(nor >> 16);
        out->flash_id.device = (uint16_t)nor;
    }
    if ((r->raw || r->cable) && !out->calib_cksum_i2c) out->calib_cksum_off = 0;
    return NULL;
}
