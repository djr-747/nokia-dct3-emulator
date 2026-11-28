/* RACH transmit-buffer ownership. Retry timing belongs to the firmware;
 * a completed/released buffer is available for the next external script.
 * Keep active-buffer exclusion and exact request-edge binding. */
#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static const uint16_t kWords[15] = {
    0xB9FFu, 0xFA4Bu, 0x33FDu, 0x0AB3u, 0x7078u,
    0x1E27u, 0x4DE3u, 0x03C4u, 0xFFFEu, 0x1FFFu,
    0xFFFFu, 0x1FFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu,
};

static void gate_ctx_init(Dsp54BridgeCtx *c)
{
    memset(c, 0, sizeof *c);
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    c->selected_image_protocol_valid = 1u;
}

static void commit_attempt(Dsp54BridgeCtx *c, uint64_t t)
{
    unsigned i;

    dsp54_rach_tx_p0f_observe(c, 0x01F4u, t);
    dsp54_rach_tx_p0f_observe(c, 0x03E8u, t + 1u);
    dsp54_rach_tx_p0f_observe(c, 0x0612u, t + 2u);
    dsp54_rach_tx_p0f_observe(c, 0x09C4u, t + 3u);
    (void)dsp54_p27_tx_observe(c, 0x21u, 0x0A00u);
    for (i = 0u; i < 15u; ++i)
        (void)dsp54_p27_tx_observe(c, 0x27u, kWords[i]);
    (void)dsp54_p27_tx_observe(c, 0x21u, 0x0600u);
}

static int fire_attempt(Dsp54BridgeCtx *c, uint64_t t)
{
    commit_attempt(c, t);
    {
        uint64_t rc = 0u;
        int result = dsp54_p27_tx_release(c, 0x09C4u, &rc);
        if (result == 1)
            CHECK(rc == t);
        return result;
    }
}

/* The hardware must accept complete requests one frame apart, and also
 * after an idle gap, without applying a network-protocol backoff. */
static void test_completed_requests_not_throttled(void)
{
    Dsp54BridgeCtx c;
    static const uint64_t starts[] = { 600000u, 660000u, 3840000u };

    gate_ctx_init(&c);
    for (unsigned i = 0u; i < sizeof starts / sizeof starts[0]; ++i)
        CHECK(fire_attempt(&c, starts[i]) == 1);
}

/* A 01F4 re-arm while a TX is still open/committed must not restart the
 * script underneath it. */
static void test_rearm_held_while_tx_outstanding(void)
{
    Dsp54BridgeCtx c;

    gate_ctx_init(&c);
    dsp54_rach_tx_p0f_observe(&c, 0x01F4u, 600000u);
    CHECK(c.rach_tx_script_stage == 1u);
    (void)dsp54_p27_tx_observe(&c, 0x21u, 0x0A00u);
    CHECK(c.p27_tx.active == 1u);
    dsp54_rach_tx_p0f_observe(&c, 0x01F4u, 660000u);
    CHECK(c.rach_tx_script_stage == 0u);
    /* The P21 bind consumed the first script's start cycle; the held re-arm
     * must leave it consumed, not restart it. */
    CHECK(c.rach_tx_script_start_cycle == 0u);
}

static void test_committed_request_edge_retained(void)
{
    Dsp54BridgeCtx c;
    uint64_t request = 0u;

    gate_ctx_init(&c);
    commit_attempt(&c, 600000u);
    CHECK(c.p27_tx.active == 2u);
    dsp54_rach_tx_p0f_observe(&c, 0x01F4u, 660000u);
    CHECK(c.p27_tx.active == 2u);
    CHECK(dsp54_p27_tx_release(&c, 0x09C4u, &request) == 1);
    CHECK(request == 600000u);
    CHECK(fire_attempt(&c, 720000u) == 1);
}

int main(void)
{
    test_completed_requests_not_throttled();
    test_rearm_held_while_tx_outstanding();
    test_committed_request_edge_retained();
    if (!failures)
        puts("rach transmit ownership: PASS");
    return failures != 0;
}
