/* Prepare an erased MU4 NAND by executing the stock InitDisk installer. */
#include "dsp/c54x/chips/vc5416/vc5416.h"
#include "dsp/c54x/mu4/nand.h"

#include <stdio.h>
#include <stdlib.h>

enum {
    GPIOCR = 0x3c, GPIOSR = 0x3d,
    HOST_PORT = 2, HOST_RINT_BIT = 6,
    BYTE_CLOCKS = 768, FINAL_WRITE_CLOCKS = 2000000,
    MAX_INPUT_SIZE = 1024 * 1024,
};

typedef struct {
    Vc5416 *dsp;
    Mu4Nand nand;
} Mu4Installer;

static uint16_t read_port(void *opaque, uint16_t address, uint16_t pc)
{
    (void)pc;
    Mu4Installer *installer = opaque;
    const uint16_t *regs = installer->dsp->data;
    return mu4_nand_selected(address, regs[GPIOCR], regs[GPIOSR])
        ? mu4_nand_read(&installer->nand) : 0xff;
}

static void write_port(void *opaque, uint16_t address, uint16_t value, uint16_t pc)
{
    (void)pc;
    Mu4Installer *installer = opaque;
    const uint16_t *regs = installer->dsp->data;
    if (mu4_nand_selected(address, regs[GPIOCR], regs[GPIOSR]))
        mu4_nand_write(&installer->nand, regs[GPIOSR] & MU4_NAND_CLE_ALE, (uint8_t)value);
}

static bool install(Mu4Installer *installer, const uint8_t *stream, size_t size)
{
    C54 *dsp = &installer->dsp->cpu;
    dsp->bio = mu4_nand_ready(&installer->nand);
    size_t sent = 0;
    uint64_t next_byte = 0;
    const unsigned rint = 1u << HOST_RINT_BIT;
    const uint64_t limit = UINT64_C(2400000000);
    while (dsp->cycles < limit && !installer->nand.failed && !installer->dsp->dma.failed) {
        const uint64_t before = dsp->cycles;
        if (sent < size && before >= next_byte && installer->nand.dirty &&
            vc5416_rx_enabled(installer->dsp, HOST_PORT) && (dsp->imr & rint) &&
            !(dsp->ifr & rint) && !(dsp->st1 & (C54_XF | C54_INTM))) {
            /* The service replay supplies bytes at DRR1 when InitDisk accepts RINT. */
            if (!vc5416_receive_irq(installer->dsp, HOST_PORT, stream[sent++], rint))
                return false;
            next_byte = before + BYTE_CLOCKS;
        }
        if (sent == size && before >= next_byte + FINAL_WRITE_CLOCKS)
            return true;
        uint64_t due = sent == size ? next_byte + FINAL_WRITE_CLOCKS : next_byte;
        /* Formatting can run for many clocks before the receiver is
         * enabled. IMR and McBSP writes end the grant at the chip. */
        if (due <= before && (!(dsp->imr & rint) ||
                              !vc5416_rx_enabled(installer->dsp, HOST_PORT)))
            due = limit;
        if (due > limit)
            due = limit;
        C54Stop stop = due > before ? vc5416_run_until(installer->dsp, due) : c54_step(dsp);
        if (stop == C54_STOP_UNSUPPORTED || stop == C54_STOP_UNMAPPED ||
            dsp->cycles == before)
            break;
    }
    fprintf(stderr, "InitDisk stopped after %zu of %zu service bytes\n", sent, size);
    return false;
}

static uint8_t *read_input(const char *path, size_t *size)
{
    FILE *input = fopen(path, "rb");
    if (!input)
        return NULL;
    const bool seekable = fseek(input, 0, SEEK_END) == 0;
    const long length = seekable ? ftell(input) : -1;
    uint8_t *data = NULL;
    if (length > 0 && length <= MAX_INPUT_SIZE && fseek(input, 0, SEEK_SET) == 0) {
        *size = (size_t)length;
        data = malloc(*size);
        if (data && fread(data, 1, *size, input) != *size) {
            free(data);
            data = NULL;
        }
    }
    fclose(input);
    return data;
}

static bool write_image(const Mu4Nand *nand, const char *path)
{
    const size_t size = mu4_nand_image_size(nand);
    uint8_t *image = size ? malloc(size) : NULL;
    bool saved = false;
    if (image && mu4_nand_save(nand, image, size)) {
        FILE *output = fopen(path, "wb");
        if (output) {
            saved = fwrite(image, 1, size, output) == size;
            if (fclose(output) != 0)
                saved = false;
        }
    }
    free(image);
    return saved;
}

int main(int argc, char **argv)
{
    if (argc != 4) {
        fprintf(stderr, "Usage: %s INITDISK INITDATA OUTPUT\n", argv[0]);
        return 2;
    }
    size_t formatter_size, stream_size;
    uint8_t *formatter = read_input(argv[1], &formatter_size);
    uint8_t *stream = read_input(argv[2], &stream_size);
    Mu4Installer installer = { .dsp = malloc(sizeof(Vc5416)) };
    bool ok = false;
    if (formatter && stream && installer.dsp) {
        Vc5416Pins pins = { .context = &installer, .read = read_port, .write = write_port };
        ok = vc5416_boot_serial(installer.dsp, pins, NULL, formatter, formatter_size) &&
             mu4_nand_init_erased(&installer.nand) && install(&installer, stream, stream_size) &&
             write_image(&installer.nand, argv[3]);
    }
    if (!ok)
        fprintf(stderr, "Could not generate the MU4 factory NAND image\n");
    mu4_nand_destroy(&installer.nand);
    free(installer.dsp);
    free(stream);
    free(formatter);
    return ok ? 0 : 1;
}
