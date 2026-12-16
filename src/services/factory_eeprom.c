#include "services/factory_eeprom.h"
#include "models/sha1.h"
#include "services/rom6_store_a.h"

#include <string.h>

// Signatures from the previously shipped handset templates. These are
// logical EEPROM fields, independent of the physical Store A sector.
// A welcome editor, secondary startup text, bitmap and operator logo can
// change independently. Never replace the entire save on a partial match.
// For a one-byte Net Monitor display index, also match the adjacent 32
// bytes, original identity and write history. Test 00 stores a different
// index on each build. A user-selected page must keep working.
typedef struct {
    const char *model;
    size_t size, off, length;
    unsigned page_off, writes;
    const char *digest;
} DonorField;

static const DonorField fields[] = {
    {"3210", 16384, 0x07fc,  37,  0, 0, "5bdc965e2ca78a9c65c8581e947758ca52d46b7f"},
    {"3210", 16384, 0x0821,  37,  0, 0, "ad0d619a3c9f4847315cbbc22d722749587e0581"},
    {"3210", 16384, 0x0846, 506,  0, 0, "fb998bd373321706d449ab99844e52fbced3cb05"},
    {"3210", 16384, 0x0a6c, 136,  0, 0, "00d70788684679cefb6ec064f78532227044f6c5"},
    {"3310", 196608, 0x057d,   1, 72, 0, "8ed5d5c6200dff8d98f6f775d8298ef4155fea6f"},
    {"5110", 2048, 0x03b4,  37,  0, 0, "341e9eaeda2dd0bd7a8c882037a888a9d60eebce"},
    {"5110", 2048, 0x03d9,  37,  0, 0, "341e9eaeda2dd0bd7a8c882037a888a9d60eebce"},
    {"5130", 2048, 0x03d0,  37,  0, 0, "03ff2e152b3e90ace84598cca33e0b16ce1b3f96"},
    {"5130", 2048, 0x043c, 136,  0, 0, "b8381a9f2e808ce2580128e97a57e8e7286c3dfb"},
    {"5190", 4096, 0x05ec,  31,  0, 0, "0874282ff06d08d6255e3cdee00629fa7e51d086"},
    {"5190", 4096, 0x060b,  37,  0, 0, "1882c57a471d04a2028e1242433cad1a26caa461"},
    {"5190", 4096, 0x0648, 136,  0, 0, "6433a7ce4c0ee70563cdba1fdf1c0b30d0c352a3"},
    {"5210", 524288, 0x0585,   1, 65, 0, "d582d1fb81437644d482c3fe8f4bd1a7d85b6def"},
    {"5510", 720896, 0x07ac,  37,  0, 0, "a745efd6fd65d9744d71a46237702d9f3d8068a3"},
    {"5510", 720896, 0x0a1c, 136,  0, 0, "f5b88e1d876861cdad0ff35328e25d0f149c9f86"},
    {"6110", 8192, 0x04e8,  37,  0, 0, "e48c270860ce27912d7aee9a20fad38ec85553a2"},
    {"6110", 8192, 0x050d,  37,  0, 0, "df829bff0b50a6a3842bdc623b7bfb80d7af63e7"},
    {"6110", 8192, 0x0532, 506,  0, 0, "0c6db4788aed371cee4c3e1cf98e44bc27d641bf"},
    {"6110", 8192, 0x0770, 136,  0, 0, "0cb8f84138b41ee885e2ee2df34cee15631a0128"},
    {"6130", 8192, 0x04e8,  37,  0, 0, "e48c270860ce27912d7aee9a20fad38ec85553a2"},
    {"6130", 8192, 0x050d,  37,  0, 0, "df829bff0b50a6a3842bdc623b7bfb80d7af63e7"},
    {"6130", 8192, 0x0532, 506,  0, 0, "0c6db4788aed371cee4c3e1cf98e44bc27d641bf"},
    {"6130", 8192, 0x0770, 136,  0, 0, "0cb8f84138b41ee885e2ee2df34cee15631a0128"},
    {"6150", 16384, 0x0550,  37,  0, 0, "7ee0f5a25410204bc67fc55613173cc89991e283"},
    {"6150", 16384, 0x0575,  37,  0, 0, "372faf72b76e04ffd8dc718d4cd97c9dceb0fb93"},
    {"6150", 16384, 0x059a, 506,  0, 0, "2f5b53c62abadeef0927f873ea462e1561c287b6"},
    {"6150", 16384, 0x07d8, 136,  0, 0, "8ef66a9b5d1613b03d8f5cdf2d10833af107375e"},
    {"6190", 8192, 0x05ec,  31,  0, 0, "0874282ff06d08d6255e3cdee00629fa7e51d086"},
    {"6190", 8192, 0x060b,  37,  0, 0, "1882c57a471d04a2028e1242433cad1a26caa461"},
    {"6190", 8192, 0x0630, 504,  0, 0, "4bd632b280a7cf9f1bbd63b46a42d294330be244"},
    {"8210", 196608, 0x0978, 136,  0, 1, "7b0d61812b6c2936a7997802db53240e935c25de"},
    {"8250", 196608, 0x07e8,  74,  0, 0, "6143294d98ac583fc212f8343f12234fd2bc1820"},
    {"8250", 196608, 0x0832, 506,  0, 0, "81f4cd467734f3b56997a5b51a44eebe004287f3"},
    {"8290", 196608, 0x04f1,   1, 61, 4, "be0a625d48aa785fa56adfd918e79b4f366948db"},
    {"8810", 32768, 0x195c,  37,  0, 0, "8fd03afed95f9b9ead9551c9c15dfe394e5427d3"},
    {"8810", 32768, 0x1981,  37,  0, 0, "1eae43b93e235d6241b4259dd579db4ce1f8e4dd"},
    {"8810", 32768, 0x19a6, 506,  0, 0, "586a0d8d4e9d0e71038a1c3c5fe32c3f2dcb2d3a"},
    {"8855", 524288, 0x0585,   1, 65, 0, "49d39876e224229bb7ea7dca96b9a999e2acea6e"},
    {"8890", 196608, 0x07b0, 140,  0, 0, "4baf8d3f3b2991422302298797de1f56167f5a69"},
    {"5110i", 4096, 0x055c,  52,  0, 0, "dcf2439cbc97b20921d14343c145ee5ef93d7bf8"},
    {"5110i", 4096, 0x05bc, 136,  0, 0, "b5f5a071a234bcdd0e4ad7f7c4fe4e55f8e3f43a"},
};

static uint8_t *single_store(uint8_t *bytes, size_t size)
{
    uint8_t *found = NULL;
    for (size_t i = 0; i + STORE_A_HEADER <= size; i += STORE_A_ALIGN) {
        if (memcmp(bytes + i, "\xf0\xf0\xff\xf8\x00\x01" "EEPROM", 12)) continue;
        if (found) return NULL;
        found = bytes + i;
    }
    return found;
}

static int flash_field(const DonorField *f, uint8_t *block, size_t available)
{
    uint8_t view[506], context[39];
    Rom6StoreA s;
    if (f->length > sizeof view ||
        !store_a_window(&s, block, available, f->off, f->length, view, NULL, 1) ||
        s.bad_window || s.window_writes > f->writes) return 0;
    char digest[41];
    if (f->length == 1) {
        Rom6StoreA check;
        if (!store_a_window(&check, block, available, f->off - 16, 32, context, NULL, 1) ||
            check.bad_window ||
            !store_a_window(&check, block, available, 12, 7, context + 32, NULL, 1) ||
            check.bad_window) return 0;
        dct3_sha1_hex(context, sizeof context, digest);
    } else {
        dct3_sha1_hex(view, f->length, digest);
    }
    if (strcmp(digest, f->digest)) return 0;

    memset(view, 0, f->length);
    if (f->length == 1) view[0] = (uint8_t)f->page_off;
    if (s.window_writes) {
        // A newer journal payload wins over flat bytes. Only use erased
        // space and the ordinary record encoding, never discard history.
        if (!store_a_has_space(&s, store_a_span(f->length))) return 0;
        store_a_append(&s, f->off, view, f->length);
    } else {
        memcpy(s.flat + f->off, view, f->length);
    }
    return 1;
}

int factory_eeprom_upgrade_save(const char *model, uint8_t *bytes, size_t size, int external)
{
    if (!model || !bytes || !size) return 0;
    uint8_t *block = NULL;
    int changes = 0;
    for (size_t i = 0; i < sizeof fields / sizeof fields[0]; ++i) {
        const DonorField *f = &fields[i];
        if (size != f->size || strcmp(model, f->model)) continue;
        if (external) {
            if (size > 32768 || f->off > size || f->length > size - f->off) continue;
            char digest[41];
            dct3_sha1_hex(bytes + f->off, f->length, digest);
            if (strcmp(digest, f->digest)) continue;
            memset(bytes + f->off, 0, f->length);
            ++changes;
        } else {
            if (size <= 32768) continue;
            if (!block) block = single_store(bytes, size);
            if (!block) return 0;
            changes += flash_field(f, block, size - (size_t)(block - bytes));
        }
    }
    return changes;
}
