/* SIMI real UART and machine snapshot tests. Run with snapshot-sections-test. */
#include "core/dct3_core.h"
#include "harness/snapshot.h"
#include "hw/mad2/mad2.h"
#include "sim_host.h"
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void same_tray(const SimState *a, const SimState *b)
{
    // Compare the entire reader, then canonical card bytes. The packed
    // directory omits padding, unused storage and expired response bytes.
    assert(!memcmp(a, b, offsetof(SimState, card)));
    uint8_t x[SIM_IMAGE_MAX], y[SIM_IMAGE_MAX];
    size_t xn = sim_snapshot_save(&a->card, x, sizeof x);
    size_t yn = sim_snapshot_save(&b->card, y, sizeof y);
    assert(xn && xn == yn && !memcmp(x, y, xn));
}

static void send_bytes(Mad2 *m, const uint8_t *p, size_t length)
{
    sim_write(m, IO_SIM_TXD_FL, 4);
    while (length--)
        sim_write(m, IO_SIM_TXD, *p++);
    sim_write(m, IO_SIM_TXD_FL, 0);
}

static uint8_t receive(Mad2 *m)
{
    if (!sim_read(m, IO_SIM_RXD_QUE)) {
        assert(m->sim.rx_stage_tail != m->sim.rx_stage_head);
        assert(m->sim.rx_release_next_cyc >= m->rtc_mono);
        m->rtc_mono = m->sim.rx_release_next_cyc;
        sim_advance_to(m, m->rtc_mono);
    }
    assert(sim_read(m, IO_SIM_RXD_QUE) == 1);
    assert(sim_read(m, IO_SIM_UART_INT) & 0x40);
    return (uint8_t)sim_read(m, IO_SIM_RXD);
}

static void activate(Mad2 *m)
{
    sim_write(m, IO_SIM_CTRL, 1);
    sim_write(m, IO_SIM_CTRL, 0x81);
    sim_advance_to(m, m->rtc_mono);
    const uint8_t atr[] = {0x3B, 0x60, 0, 0};
    for (unsigned i = 0; i < sizeof atr; ++i)
        assert(receive(m) == atr[i]);
}

static void send_partial_select(Mad2 *m)
{
    const uint8_t cmd[] = {0xA0, 0xA4, 0, 0, 2};
    send_bytes(m, cmd, sizeof cmd);
    assert(receive(m) == 0xA4);
    send_bytes(m, (const uint8_t[]){0x7F}, 1);
    sim_write(m, IO_SIM_TXD_FL, 4);
    sim_write(m, IO_SIM_TXD, 0x20);
    assert(m->sim.apdu_len == 6 && m->sim.tx_len == 1 && m->sim.t0_state);
}

static void finish_select(Mad2 *m)
{
    sim_write(m, IO_SIM_TXD_FL, 0);
    assert(!m->sim.apdu_len && !m->sim.tx_len && !m->sim.t0_state);
    assert(m->sim.card.session.df == 0x7F20 && m->sim.card.session.pending_len);
    m->rtc_mono = m->sim.rx_release_next_cyc;
    sim_advance_to(m, m->rtc_mono);
    assert(sim_read(m, IO_SIM_RXD_QUE) == 1);
    assert(m->sim.rx_stage_head != m->sim.rx_stage_tail);
}

static void get_response(Mad2 *m, uint8_t data[255])
{
    assert(receive(m) == 0x9F);
    uint8_t length = receive(m);
    assert(length == m->sim.card.session.pending_len);
    send_bytes(m, (const uint8_t[]){0xA0, 0xC0, 0, 0, length}, 5);
    assert(receive(m) == 0xC0);
    for (unsigned i = 0; i < length; ++i)
        data[i] = receive(m);
    assert(length > 6 && data[4] == 0x7F && data[5] == 0x20);
    assert(receive(m) == 0x90 && receive(m) == 0);
    assert(!m->sim.card.session.pending_len);
}

static void read_auth_tail(Mad2 *m, const uint8_t expected[12])
{
    assert(m->sim.card.session.verified & 1);
    assert(m->sim.card.session.pending_len == 12);
    assert(receive(m) == 12);  // SW2 after the saved 9F
    send_bytes(m, (const uint8_t[]){0xA0, 0xC0, 0, 0, 12}, 5);
    assert(receive(m) == 0xC0);
    for (unsigned i = 0; i < 12; ++i)
        assert(receive(m) == expected[i]);
    assert(receive(m) == 0x90 && receive(m) == 0);
    assert(!m->sim.card.session.pending_len);
}

static void snapshot_authentication(DCT3Core *core, Dct3Machine *machine, const char *image)
{
    Mad2 *m = &machine->mad2;
    const uint8_t pin[] = {'1', '2', '3', '4', 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t challenge[16], vector[12];
    for (unsigned i = 0; i < sizeof challenge; ++i)
        challenge[i] = (uint8_t)i;
    assert(sim_set_code(&m->sim.card, 0, "1234", NULL, 1));
    send_bytes(m, (const uint8_t[]){0xA0, 0x20, 0, 1, 8}, 5);
    assert(receive(m) == 0x20);
    send_bytes(m, pin, sizeof pin);
    assert(receive(m) == 0x90 && receive(m) == 0);
    sim_auth_vector(m->sim.card.media.key, challenge, vector);
    send_bytes(m, (const uint8_t[]){0xA0, 0x88, 0, 0, 16}, 5);
    assert(receive(m) == 0x88);
    send_bytes(m, challenge, 15);
    send_bytes(m, challenge + 15, 1);
    assert(receive(m) == 0x9F);
    assert(machsnap_write(image, core, machine, 46) == 0);
    read_auth_tail(m, vector);
    SimState completed = m->sim;
    uint64_t cycle = m->rtc_mono;
    uint32_t fiq = m->fiq_pending;
    sim_warm_reset(&m->sim);
    assert(!m->sim.card.session.verified && !m->sim.card.session.pending_len);
    assert(machsnap_load(image, core, machine) == 46);
    read_auth_tail(m, vector);
    same_tray(&completed, &m->sim);
    assert(cycle == m->rtc_mono && fiq == m->fiq_pending);
    assert(sim_set_code(&m->sim.card, 0, NULL, NULL, 0));
}

static void fetch_tail(Mad2 *m)
{
    const uint8_t *body = m->sim.card.session.toolkit.command;
    assert(m->sim.card.session.toolkit.fetched && m->sim.card.session.toolkit.length == 77);
    for (unsigned i = 1; i < 77; ++i)
        assert(receive(m) == body[i]);
    assert(receive(m) == 0x90 && receive(m) == 0);
    const uint8_t result[] = {0x81,3,1,0x25,0,2,2,0x82,0x81,3,1,0};
    send_bytes(m, (const uint8_t[]){0xA0,0x14,0,0,sizeof result}, 5);
    assert(receive(m) == 0x14);
    send_bytes(m, result, sizeof result);
    assert(receive(m) == 0x90 && receive(m) == 0);
    assert(m->sim.card.session.toolkit.installed && !m->sim.card.session.toolkit.length);
}

static void snapshot_menu(DCT3Core *core, Dct3Machine *machine, const char *image)
{
    Mad2 *m = &machine->mad2;
    send_bytes(m, (const uint8_t[]){0xA0,0x10,0,0,5}, 5);
    assert(receive(m) == 0x10);
    send_bytes(m, (const uint8_t[]){0x0B,0x61,0xFF,0x77,0x11}, 5);
    assert(receive(m) == 0x91 && receive(m) == 77);

    // 91xx carries successful read data before the terminal issues FETCH.
    assert(sim_set_binary(&m->sim.card, 0x7F20, 0x6FAD, (uint8_t[]){0,255,255,3}, 4));
    assert(m->sim.mnc_digits == 2);
    send_bytes(m, (const uint8_t[]){0xA0,0xA4,0,0,2,0x6F,0xAD}, 7);
    assert(receive(m) == 0x9F && receive(m) == 15);
    send_bytes(m, (const uint8_t[]){0xA0,0xB0,0,0,4}, 5);
    assert(receive(m) == 0xB0 && receive(m) == 0 && receive(m) == 255);
    assert(receive(m) == 255 && receive(m) == 3);
    assert(receive(m) == 0x91 && receive(m) == 77 && m->sim.mnc_digits == 3);

    send_bytes(m, (const uint8_t[]){0xA0,0x12,0,0,77}, 5);
    assert(receive(m) == 0x12 && receive(m) == 0xD0);
    assert(machsnap_write(image, core, machine, 45) == 0);
    fetch_tail(m);
    SimState completed = m->sim;
    uint64_t cycle = m->rtc_mono;
    assert(machsnap_load(image, core, machine) == 45);
    fetch_tail(m);
    same_tray(&completed, &m->sim);
    assert(cycle == m->rtc_mono);
}

static void finish_swap(Mad2 *m)
{
    assert(!m->sim.present && m->sim.insert_cyc > m->rtc_mono);
    assert(sim_next_wake(m) == m->sim.insert_cyc);
    m->rtc_mono = m->sim.insert_cyc - 1;
    sim_advance_to(m, m->rtc_mono);
    assert(!m->sim.present);
    ++m->rtc_mono;
    sim_advance_to(m, m->rtc_mono);
    assert(m->sim.present && !m->sim.insert_cyc);
    assert(m->fiq_pending & (1u << 7));
    activate(m);
}

/* Alter only the embedded card checksum. No second copy of machine RAM
 * is needed. A rejected load must not rewind any part of the live tray. */
static void corrupt_card_checksum(const char *image)
{
    FILE *file = fopen(image, "r+b");
    assert(file && !fseek(file, 36, SEEK_SET));
    for (;;) {
        uint8_t section[16];
        assert(fread(section, 1, sizeof section, file) == sizeof section);
        uint32_t n = section[12] | (uint32_t)section[13] << 8 |
                     (uint32_t)section[14] << 16 | (uint32_t)section[15] << 24;
        if (!memcmp(section, "SIM", 4)) {
            assert(n >= 16 && !fseek(file, 12, SEEK_CUR));
            int byte = fgetc(file);
            assert(byte != EOF && !fseek(file, -1, SEEK_CUR));
            assert(fputc(byte ^ 1, file) != EOF);
            break;
        }
        assert(!fseek(file, (long)n, SEEK_CUR));
    }
    assert(!fclose(file));
}

void test_sim_handset(void)
{
    const char *tmp = getenv("TMPDIR");
    char dir[SIM_PATH_SIZE - 16];
    int len = snprintf(dir, sizeof dir, "%s/dct3-sim-tray-XXXXXX", tmp && *tmp ? tmp : ".");
    assert(len > 0 && (size_t)len < sizeof dir && mkdtemp(dir));
    char image[SIM_PATH_SIZE], path[SIM_PATH_SIZE];
    snprintf(image, sizeof image, "%s/handset.snap", dir);
    snprintf(path, sizeof path, "%s/A.d3sim", dir);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    const ModelProfile *model = model_by_name("3310");
    assert(core && machine && model);
    setenv("DSP54_COSIM", "1", 1);
    unsetenv("SIMWWT");
    assert(machine_init(machine, model) == DSP54_IMAGE_RESOLVE_OK);
    Mad2 *m = &machine->mad2;
    m->mem = core->ram;
    m->mem_mask = DCT3_RAM_MASK;
    m->rtc_mono = 1000;
    SimHost h;
    const uint8_t optus[] = {5, 0xF5, 0x20}, telstra[] = {5, 0xF5, 0x10};
    /* The selected cold card seeds the laboratory BTS only if no separate
     * override exists. A live change must never reconfigure the cell. */
    unsetenv("BTS_PLMN");
    assert(sim_host_start(&h, machine, "optus", NULL, NULL, NULL, NULL));
    assert(!memcmp(machine->cobba_rf.bts.cfg.plmn, optus, 3));
    assert(machine_install_scan_cell(machine, "28", "505-02"));
    assert(!setenv("BTS_PLMN", "505-01", 1));
    assert(sim_host_start(&h, machine, "optus", NULL, NULL, NULL, NULL));
    assert(machine->cobba_rf.radio.ncells == 2);
    assert(machine->cobba_rf.radio.cell_arfcn[1] == 28);
    assert(!memcmp(machine->cobba_rf.bts.scan_cell.plmn, optus, 3));
    assert(!memcmp(machine->cobba_rf.bts.cfg.plmn, telstra, 3));
    assert(!strncmp(m->sim.imsi, "50502", 5));
    unsetenv("BTS_PLMN");
    assert(sim_host_start(&h, machine, "telstra", NULL, NULL, NULL, NULL));
    assert(sim_store_write(&h.store, &m->sim.card, path));
    assert(!strncmp(m->sim.imsi, "50501", 5));
#ifdef DCT3_NME3
    // A second, otherwise valid SIM must never become the subscriber
    // of this single-reader board, even when restored from a snapshot.
    assert(!machine_mount_handset_sim(machine, &m->sim.card, 0));
    m->mbus.handset.reader = (Rte2hjReader){
        .card = m->sim.card, .present = true, .selected = true,
    };
    assert(rte2hj_snapshot_valid(&m->mbus.handset));
    assert(machsnap_write(image, core, machine, 41) == 0);
    m->mbus.handset.reader = (Rte2hjReader){0};
    assert(machsnap_load(image, core, machine) == -1);
    assert(!m->mbus.handset.reader.present && !m->mbus.handset.reader.card.media.count);
#endif
    // Merely asking about a disabled waiting timer must not change the
    // UART's recorded activity, in regular or clock-only scheduling.
    assert(!m->sim.wwt_threshold_cyc);
    SimState untouched = m->sim;
    (void)sim_next_wake(m);
    same_tray(&untouched, &m->sim);
    m->sim.wwt_threshold_cyc = 125000;
    activate(m);
    send_partial_select(m);
    assert(machsnap_write(image, core, machine, 42) == 0);
    finish_select(m);
    SimState expected = m->sim;
    uint64_t cycle = m->rtc_mono;
    uint32_t fiq = m->fiq_pending;

    // The snapshot owns its subscription even when the backing file changes.
    SimCard b;
    SimStore other;
    assert(sim_store_new(&other, &b, "optus"));
    SimCard original;
    assert(sim_store_read(&other, &original, path));
    // A simultaneous writer must leave both the path and the local
    // binding intact. The retry below can safely replace the same file.
    int held = open(path, O_RDONLY);
    assert(held >= 0 && !flock(held, LOCK_EX | LOCK_NB));
    assert(!sim_store_write(&other, &b, NULL) && errno == EWOULDBLOCK);
    assert(other.stamp == h.store.stamp && !strcmp(other.path, path));
    assert(!close(held));
    assert(sim_store_write(&other, &b, NULL));
    assert(!sim_store_write(&h.store, &m->sim.card, NULL) && errno == ESTALE);
    uint32_t epoch = machine->cobba_rf.bts.epoch;
    assert(sim_host_change(&h, machine, 1, path));
    assert(epoch == machine->cobba_rf.bts.epoch);
    assert(!memcmp(machine->cobba_rf.bts.cfg.plmn, telstra, 3));
    assert(!strncmp(m->sim.imsi, "50502", 5));
    assert(!m->sim.present && !sim_read(m, IO_SIM_RXD_QUE));
    assert(machsnap_load(image, core, machine) == 42);
    finish_select(m);
    same_tray(&expected, &m->sim);
    assert(cycle == m->rtc_mono && fiq == m->fiq_pending);

    // Save with one visible status byte, one staged, and a pending FCI.
    assert(machsnap_write(image, core, machine, 43) == 0);
    uint8_t a1[255] = {0}, a2[255] = {0};
    get_response(m, a1);
    expected = m->sim;
    cycle = m->rtc_mono;
    assert(machsnap_load(image, core, machine) == 43);
    get_response(m, a2);
    assert(!memcmp(a1, a2, sizeof a1));
    same_tray(&expected, &m->sim);
    assert(m->rtc_mono == cycle);

    snapshot_authentication(core, machine, image);
    snapshot_menu(core, machine, image);

    // A pending card change cancels a half-written command. It cannot
    // deliver stale UART bytes or complete the old card's transaction.
    send_partial_select(m);
    SimCard a = m->sim.card;
    assert(machine_mount_sim(machine, &b, 1));
    assert(!m->sim.tx_len && !m->sim.apdu_len && !m->sim.t0_state);
    assert(!m->sim.wwt_next_cyc && !m->sim.uart_int);
    assert(!(m->fiq_pending & (1u << 6)));
    assert(m->sim.card.session.df == 0x3F00 && !m->sim.card.session.ef);
    mad2_ack_fiq(m, 7);
    assert(machsnap_write(image, core, machine, 44) == 0);
    finish_swap(m);
    expected = m->sim;
    cycle = m->rtc_mono;
    assert(machsnap_load(image, core, machine) == 44);
    finish_swap(m);
    same_tray(&expected, &m->sim);
    assert(cycle == m->rtc_mono && !strncmp(m->sim.imsi, "50502", 5));

    assert(sim_set_code(&m->sim.card, 0, "4321", NULL, 1));
    assert(!sim_host_change(&h, machine, 0, "telstra") && errno == EBUSY);
    assert(sim_store_write(&h.store, &m->sim.card, NULL));
    assert(machine_mount_sim(machine, &a, 1));
    finish_swap(m);
    assert(!strncmp(m->sim.imsi, "50501", 5));
    assert(!m->sim.card.media.codes[0].enabled);
    assert(sim_store_read(&other, &b, path));
    assert(b.media.codes[0].enabled && !memcmp(b.media.codes[0].pin, "4321", 4));

    // A command line requesting in-place save must never overwrite the
    // first card with a different one when SIM_EVENTS swaps the tray.
    assert(sim_host_start(&h, machine, NULL, path, path,
                          "7:remove;8:new=telstra", NULL));
    assert(!strncmp(m->sim.imsi, "50502", 5));
    assert(sim_host_event(&h, machine, 7) && !m->sim.present);
    assert(sim_host_event(&h, machine, 8) && m->sim.present);
    assert(!strncmp(m->sim.imsi, "50501", 5));
    assert(!sim_host_finish(&h, machine));
    assert(sim_store_read(&other, &b, path));
    assert(b.media.application == SIM_PROFILE_OPTUS && b.media.codes[0].enabled);
    assert(!memcmp(b.media.codes[0].pin, "4321", 4));
    // A same-card SIM_OUT remains a supported in-place save.
    assert(sim_host_start(&h, machine, NULL, path, path, NULL, NULL));
    assert(sim_set_code(&m->sim.card, 0, "8888", NULL, 1));
    assert(sim_host_finish(&h, machine));
    assert(sim_store_read(&other, &b, path));
    assert(!memcmp(b.media.codes[0].pin, "8888", 4));

    // A connected or pending physical reader excludes virtual operations.
    m->sim.reader = -1;
    assert(machsnap_load(image, core, machine) == -1);
    assert(machsnap_write(image, core, machine, 45) == -1);
    assert(!sim_host_change(&h, machine, 0, "default") && errno == ENODEV);
    m->sim.reader = 0;
    expected = m->sim;
    cycle = m->rtc_mono;
    fiq = m->fiq_pending;
    core->ram[0] = 0xB5;
    corrupt_card_checksum(image);
    assert(machsnap_load(image, core, machine) == -1);
    same_tray(&expected, &m->sim);
    assert(cycle == m->rtc_mono && fiq == m->fiq_pending && core->ram[0] == 0xB5);

    assert(!unlink(path) && !unlink(image) && !rmdir(dir));
    machine_active_dsp(machine)->destroy(m->dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
    puts("SIM handset snapshot, T=0, storage and hot swap: ok");
}
