/* Native development frontend. Included after BootTraceRun. */
#ifndef BOOT_TRACE_FLASHER_H
#define BOOT_TRACE_FLASHER_H
#ifndef DCT3_RELEASE
/* Board and backend have already passed preflight. */
static int boot_trace_cable(const BootTraceConfig *cfg, BootTraceRun *run)
{
    ModelProfile *board = &run->board;
    int virtual_asic = cfg->flashport && !cfg->flashasic && !run->prof->asic.asic_version &&
                       board->board.evidence != BOARD_BENCH;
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
                                    board->board.product->supply == BOARD_VPP_EXTERNAL,
                                    cfg->flashwait || !run->gui_on);
    if (!run->flasher) {
        provenance_err("[flasher] cannot open loopback cable. Check port and ASIC profile.\n");
        return 0;
    }
    /* The headless trace has no interactive frame pump. Serve until RUN
     * before constructing the machine, then start at the real reset ROM. */
    if (!run->gui_on) {
        FlashGeometry g = machine_flash_geometry(board);
        FlashState device;
        flash_init(&device, &g);
        while (flasher_port_held(run->flasher)) {
            if (flasher_port_step(run->flasher, &device, run->c->ram, 0, NULL) == FLASHER_FAILED)
                return 0;
        }
        run->watchdog_reset = flasher_port_take_watchdog(run->flasher);
        flasher_port_close(run->flasher);
        run->flasher = NULL;
    }
    return 1;
}
#endif
#endif
