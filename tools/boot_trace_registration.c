/* Native firmware and radio inputs to the registration observer. */
#include "boot_trace_registration.h"
#include <string.h>
#include "harness/provenance/provenance.h"

static int read_byte(void *ctx, uint32_t address, uint8_t *value)
{
    if (!ctx || !address || !value)
        return 0;
    uint32_t word = dct3_read32(ctx, address & ~3u);
    *value = (uint8_t)(word >> ((3u - (address & 3u)) * 8u));
    return 1;
}

static void emit(const char *line, void *ctx)
{
    (void)ctx;
    if (line)
        provenance_out("%s\n", line);
}

static int serving_valid(void *ctx, uint8_t *valid)
{
    const BootTraceRegistration *reg = ctx;
    const GsmBtsRegistrationLedger *ledger = &reg->ledger;
    /* A ROM6 DSP can acquire SCH without a host lock. Once LU completes,
     * teardown can clear the assignment while the same cell still serves. */
    *valid = (ledger->bts_timeline && ledger->bts_locked && ledger->bts_cfg_frozen) ||
             gsm_bts_registration_served_cell_evident(ledger) ||
             registration_run_cell_matches(&reg->run, ledger);
    return 1;
}

void boot_registration_bind(BootTraceRegistration *reg, DCT3Core *core,
                            Dct3Machine *machine, bool fresh)
{
    const uint64_t epoch = reg->run.source.source_epoch + 1u;
    if (fresh)
        registration_run_init(&reg->run, 1048576u, 1u);
    reg->radio = cobba_rf_owner_from_state(&machine->cobba_rf);
    reg->display = &machine->mad2.display;
    reg->settled = false;
    const uint8_t value = (uint8_t)machine->mad2.fw.mmi_serving_value;
    RegistrationSourceConfig cfg = {
        .backend = REGISTRATION_BACKEND_NATIVE,
        .source_epoch = epoch,
        .serving_addr = machine->mad2.fw.mmi_serving_state,
        .serving_value = value ? value : 0x80u,
        .read_byte = read_byte,
        .read_ctx = core,
        .serving_valid = serving_valid,
        .serving_ctx = reg,
    };
    registration_run_set_sink(&reg->run, emit, NULL);
    registration_run_bind_source(&reg->run, &cfg);
}

/* Seeing both clear and set pixels is sticky until a new observation
 * interval. Only a display write can turn a blank frame into content. */
static bool display_content(BootTraceRegistration *reg)
{
    const DisplayState *d = reg->display;
    if (reg->run.gui_observed ||
        (reg->run.have_sample && reg->display_writes == d->data_writes))
        return false;
    reg->display_writes = d->data_writes;
    for (size_t i = 1; i < sizeof d->fb; ++i)
        if (!!d->fb[i] != !!d->fb[0])
            return true;
    return false;
}

static bool handset_unchanged(const RegistrationRun *run)
{
    const RegistrationSourceConfig *source = &run->source;
    uint8_t value;
    return run->last_handset_known &&
           read_byte(source->read_ctx, source->serving_addr, &value) &&
           run->last_handset_registered == (value == source->serving_value);
}

static bool radio_unchanged(const BootTraceRegistration *reg)
{
    const CobbaRfOwner *radio = &reg->radio;
    if (radio->bts && radio->bts_locked &&
        registration_run_pre_cell_unchanged(&reg->run, &reg->ledger,
                                            *radio->bts_locked,
                                            radio->bts->lu_accept.seq))
        return true;
    return cobba_rf_registration_matches(radio, &reg->ledger);
}

void boot_registration_sample(BootTraceRegistration *reg, uint64_t first_step,
                              unsigned steps)
{
    RegistrationRun *run = &reg->run;
    const bool gui = display_content(reg);
    if (reg->settled && !gui && run->have_sample && !run->reset_ledger.count &&
        handset_unchanged(run) && radio_unchanged(reg))
        return;

    /* A stable input can still advance multiple BTS stages or accumulate
     * the required handset samples. Only skip repeats once an entire step
     * leaves the observer unchanged. Its step number dates transitions only.
     * The inputs stay constant within a certified idle span. */
    cobba_rf_registration_ledger(&reg->radio, &reg->ledger);
    reg->settled = false;
    for (unsigned i = 0; i < steps; ++i) {
        RegistrationRun before;
        memcpy(&before, run, sizeof before);
        registration_run_step(run, &reg->ledger, gui, first_step + i);
        if (!memcmp(&before, run, sizeof before)) {
            reg->settled = true;
            break;
        }
    }
}

/* The replay callback receives only the core. Bind the active handset's
 * resolved MMI byte once per boot. Call and SMS admission still use the
 * current cell's location update, independently of this observation. */
static struct {
    const char *model;
    uint32_t address;
    uint8_t expected;
    bool warned;
} serving;

void boot_registration_bind_serving(const char *model, uint32_t address, uint32_t value)
{
    serving.model = model && *model ? model : "?";
    serving.address = address;
    serving.expected = value && value <= UINT8_MAX ? (uint8_t)value : 0x80u;
}

uint8_t boot_registration_expected(void)
{
    return serving.expected;
}

uint8_t boot_registration_serving(DCT3Core *core)
{
    if (serving.address)
        return boot_registration_serving_at(core, serving.address);
    if (!serving.warned) {
        serving.warned = true;
        provenance_err("[gsm-p1] serving-state addr unlocated for model %s — registration gate stays closed\n",
                       serving.model);
    }
    return 0;
}

/* A call or SMS can start only after this subscriber's location update.
 * These observers run at every instruction while waiting. Reading the
 * whole diagnostic contract would also refresh the DSP-owned air cursor.
 * Sample the same serving bits as the registration census, and retain
 * the BTS clock only for the report when the adapter actually arms. */
SubscriberRegistration boot_registration_subscriber(CobbaRfState *rf)
{
    const CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    const int registered = gsm_bts_registration_known(&owner);
    SubscriberRegistration s;
    cobba_rf_contract_serving_bits(&owner, &s.bts_timeline, &s.bts_locked,
                                   &s.bts_cfg_frozen);
    /* ROM6 need not acquire a host SCH lock. Bit 8 still requires a
     * real LU accept on this cell epoch. The MMI byte is diagnostic. */
    s.wait_mask = (!s.bts_timeline ? 1 : 0) |
                  (!(s.bts_locked || registered) ? 2 : 0) |
                  (!s.bts_cfg_frozen ? 4 : 0) |
                  (!registered ? 8 : 0);
    s.master_cycle = owner.bts->clock.cycle;
    return s;
}
