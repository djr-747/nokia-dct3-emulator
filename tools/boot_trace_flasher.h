/* Native development frontend. Included after BootTraceRun. */
#ifndef BOOT_TRACE_FLASHER_H
#define BOOT_TRACE_FLASHER_H
#ifndef DCT3_RELEASE
static int flasher_hex(const char *s, size_t digits, unsigned long *value)
{
    if (!s || strlen(s) != digits || strspn(s, "0123456789abcdefABCDEF") != digits)
        return 0;
    *value = strtoul(s, NULL, 16);
    return 1;
}

/* Run-specific hardware. A flat backup has no definitive JEDEC or silicon
 * revision fields. Preserve the static product profile across runs. */
static int boot_trace_board(const BootTraceConfig *cfg, BootTraceRun *run)
{
    ModelProfile *board = &run->board;
    *board = *run->prof;
    if ((run->fubu || cfg->flashport) && !board->calib_cksum_i2c)
        board->calib_cksum_off = 0;
    if (cfg->flashchip) {
        unsigned long chip;
        if (!flasher_hex(cfg->flashchip, 8, &chip) ||
            !dct3_flash_top_boot_id_matches(board->mem.flash_size, (uint32_t)chip)) {
            provenance_err("[fubu] FLASHCHIP needs a matching Intel B3/C3 or Sharp LH28F160BVE top-boot ID\n");
            return 0;
        }
        if (board->flash_id.manufacturer != (uint16_t)(chip >> 16) ||
            board->flash_id.device != (uint16_t)chip)
            memset(&board->flash_id.protection, 0, sizeof board->flash_id.protection);
        board->flash_id.manufacturer = (uint16_t)(chip >> 16);
        board->flash_id.device = (uint16_t)chip;
    }
    if (cfg->flashasic) {
        unsigned long asic;
        if (!flasher_hex(cfg->flashasic, 2, &asic) || !asic || asic == 255) {
            provenance_err("[fubu] FLASHASIC needs a two-digit silicon revision\n");
            return 0;
        }
        board->asic.asic_version = (uint8_t)asic;
        if (board->alternate_board.protocol != DSP54_RF_PROTOCOL_UNKNOWN)
            board->alternate_board.asic_version = (uint8_t)asic;
    }
    /* Several historical profiles leave silicon revision unset. A virtual
     * cable needs a nonfloating ID. Do not turn this development choice
     * into a measurement or change the ordinary model defaults. */
    int virtual_asic = cfg->flashport && !board->asic.asic_version;
    if (virtual_asic) board->asic.asic_version = 0xa1;
    if (cfg->flashwait && (!cfg->flashport || strcmp(cfg->flashwait, "1"))) {
        provenance_err("[flasher] FLASHWAIT=1 requires FLASHPORT\n");
        return 0;
    }
    if (run->fubu || cfg->flashchip || cfg->flashasic || cfg->flashport)
        provenance_err("[fubu] %s  %u bytes  ASIC %02X (%s)  NOR %04X%04X (%s)\n",
            board->name, board->mem.flash_size, board->asic.asic_version,
            cfg->flashasic ? "selected" : virtual_asic ? "virtual default" : "profile",
            board->flash_id.manufacturer ? board->flash_id.manufacturer : 0x89,
            board->flash_id.device ? board->flash_id.device :
                dct3_flash_b3_top_device(board->mem.flash_size),
            cfg->flashchip ? "selected" : "profile");
    if (!cfg->flashport) return 1;
    if (cfg->snapshot_in) {
        provenance_err("[flasher] needs a cold start\n");
        return 0;
    }
    run->flasher = flasher_port_open(cfg->flashport, board->name, board->asic.asic_version,
                                    !strcmp(board->name, "3210"), cfg->flashwait || !run->gui_on);
    if (!run->flasher) {
        provenance_err("[flasher] cannot open loopback cable. Check port and ASIC profile.\n");
        return 0;
    }
    /* The headless trace has no interactive frame pump. Serve until RUN
     * before constructing the machine, then start at the real reset ROM. */
    if (!run->gui_on) {
        FlashGeometry g = {0};
        g.base = board->mem.flash_base;
        g.size = board->mem.flash_size;
        g.eeprom_base = board->mem.eeprom_base;
        g.param_base = board->mem.param_base;
        g.param_block = board->mem.param_block_size;
        g.id_manufacturer = board->flash_id.manufacturer;
        g.id_device = board->flash_id.device;
        g.protection = board->flash_id.protection;
        FlashState device;
        flash_init(&device, &g);
        while (flasher_port_held(run->flasher)) {
            if (flasher_port_step(run->flasher, &device, run->c->ram, 0, NULL) == FLASHER_FAILED)
                return 0;
        }
        flasher_port_close(run->flasher);
        run->flasher = NULL;
    }
    return 1;
}
#endif
#endif
