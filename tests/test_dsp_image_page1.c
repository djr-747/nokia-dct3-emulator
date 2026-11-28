/* Selected-image loader transaction with a synthetic two-page catalog entry.
 * Owns size/hash/EOF rejection and a real far call through the loaded page.
 * No captured image or production catalog identity is fabricated here. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "dsp/c54x/dsp54_image_loader.h"
#include "dsp/host/dsp54_lifecycle_trace.h"
#include "models/sha1.h"

static Dsp54ImageSpec fixture;
static unsigned passed, failed;
static uint16_t observed;
#define CHECK(label, condition) do { if (condition) ++passed; else { \
    ++failed; printf("FAIL %s\n", label); } } while (0)

const Dsp54ImageSpec *dsp54_image_spec(Dsp54ImageId id)
{
    return id == DSP54_IMAGE_ROM6_PROGRAM ? &fixture : NULL;
}
const Dsp54ImageSpec *dsp54_image_custom_spec(Dsp54RfProtocol protocol)
{
    (void)protocol; return NULL;
}
const char *dsp54_image_resolve_error_name(Dsp54ImageResolveError error)
{
    (void)error; return "fixture-rejected";
}
void dsp54_lifecycle_trace_emit(const Dsp54LifecycleTraceEvent *event)
{
    (void)event;
}
static void observe(void *opaque, uint16_t address, uint16_t old, uint16_t value)
{
    (void)opaque; (void)old;
    if (address == 0x4000) observed = value;
}
static void word(uint8_t *image, uint32_t address, uint16_t value)
{
    image[2u*address] = (uint8_t)(value >> 8);
    image[2u*address+1u] = (uint8_t)value;
}

int main(void)
{
    const size_t bytes = 0x40000;
    uint8_t *image = calloc(bytes, 1);
    char path[] = "/tmp/dct3-image-page1-XXXXXX";
    Dsp54ImageSelection selection = {0};
    Dsp54BridgeImageLoadResult result;
    Dsp54 *dsp = NULL;
    FILE *file;
    int fd = mkstemp(path);
    if (!image || fd < 0) return 2;
    close(fd);
    word(image, 0x3000, 0xFB81); word(image, 0x3001, 0xA100);
    word(image, 0x3002, 0xF495); word(image, 0x3003, 0xF495);
    word(image, 0x1A100, 0x76F8); /* ST #BEEF,*(4000) */
    word(image, 0x1A101, 0x4000); word(image, 0x1A102, 0xBEEF);
    selection.id = DSP54_IMAGE_ROM6_PROGRAM;
    selection.protocol = DSP54_RF_PROTOCOL_ROM6;
    selection.has_program_identity = 1;
    snprintf(selection.program_path, sizeof selection.program_path, "%s", path);
    dct3_sha1_hex(image, bytes, selection.program_sha1);
    fixture = (Dsp54ImageSpec){
        .id = DSP54_IMAGE_ROM6_PROGRAM,
        .protocol = DSP54_RF_PROTOCOL_ROM6,
        .status = DSP54_IMAGE_STATUS_SELECTABLE,
        .sha1_hex = selection.program_sha1,
        .geometry = { 0x40000u, 0x20000u, 0u, 0x20000u, 16u,
                      0x2000u, 1u, DSP54_IMAGE_WORD_BE16 },
    };
    file = fopen(path, "wb");
    if (!file || fwrite(image, 1, bytes, file) != bytes || fclose(file)) return 2;
    CHECK("selected loader accepts exact hash-pinned two-page image",
          dsp54_bridge_load_selected_image(&selection, 0, &dsp, &result) == 0);
    CHECK("loader reports complete bytes", dsp && result.program_bytes == bytes);
    if (dsp) {
        dsp54_set_data_write_cb(dsp, observe, NULL);
        dsp54_set_pc(dsp, 0x3000);
        dsp54_step(dsp, 4);
        CHECK("geometry enables page-one fetch in loaded core", observed == 0xBEEF);
        dsp54_destroy(dsp); dsp = NULL;
    }
    file = fopen(path, "ab");
    if (!file || fputc(0, file) == EOF || fclose(file)) return 2;
    CHECK("trailing bytes rejected, not silently truncated",
          dsp54_bridge_load_selected_image(&selection, 0, &dsp, &result) != 0 && !dsp);
    file = fopen(path, "wb");
    image[bytes-1] ^= 1;
    if (!file || fwrite(image, 1, bytes, file) != bytes || fclose(file)) return 2;
    CHECK("same-size changed bytes rejected by identity",
          dsp54_bridge_load_selected_image(&selection, 0, &dsp, &result) != 0 && !dsp);
    file = fopen(path, "wb");
    if (!file || fwrite(image, 1, bytes-2, file) != bytes-2 || fclose(file)) return 2;
    CHECK("incomplete two-page image rejected",
          dsp54_bridge_load_selected_image(&selection, 0, &dsp, &result) != 0 && !dsp);
    free(image); unlink(path);
    printf("image-page1: %u passed, %u failed\n", passed, failed);
    return failed ? 1 : 0;
}
