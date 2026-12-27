// Exercise the final MBUS exchange in isolation. No firmware, serial port or
// identity data is needed. Start after a successful readback, with its ACK queued.
#include <assert.h>
#include "services/identity_provision.c"

static struct Mad2 phone;

static void tick(void)
{
    phone.rtc_mono += MBUS_TIMER_RTC + MBUS_CHAR_9600_RTC + 1;
    identity_provision_tick(&phone);
}

static void start(void)
{
    memset(&phone, 0, sizeof phone);
    memset(&G, 0, sizeof G);
    mbus_ctrl_write(&phone.mbus, 0x40, &phone.fiq_pending);
    G.owner = &phone;
    G.seq = 11;
    set_status("Readback matched");
    send_ack(G.seq);
    begin_state(&phone, ST_RESET);
}

static void receive(const uint8_t *body, size_t len)
{
    for (size_t i = 0; i <= len; ++i) {
        tick();
        assert(mbus_rx_count(&phone.mbus) == 1);
        uint8_t b = mbus_rx_pop(&phone.mbus, &phone.fiq_pending);
        assert(b == (i < len ? body[i] : xor_of(body, len)));
    }
}

static void deliver(void)
{
    static const uint8_t ack[] = {0x1f, 0, 0x10, 0x7f, 11};
    static const uint8_t request[] = {0x1f, 0, 0x10, 0x40, 0, 5, 0, 1, 0x65, 8, 0, 11};
    start();
    receive(ack, sizeof ack);
    assert(!G.reset_sent);
    receive(request, sizeof request);
    assert(G.reset_sent && !G.reset_acked);
}

// Complete handset frames at the UART output. An outstanding handset
// byte prevents the client from sending past it during this tick.
static void reply(const uint8_t *body, size_t len)
{
    MbusState *u = &phone.mbus;
    assert(u->tx_out_head == u->tx_out_tail && len + 1 <= sizeof u->tx_out);
    memcpy(u->tx_out, body, len);
    u->tx_out[len] = xor_of(body, len);
    u->tx_out_head = 0;
    u->tx_out_tail = len + 1;
    tick();
}

static void check_result(const char *detail)
{
    for (int i = 0; i < 20; ++i) tick();
    assert(identity_provision_state() == IDPROV_DONE);
    assert(strstr(identity_provision_status(), "Readback matched"));
    assert(strstr(identity_provision_status(), detail));
    assert(mbus_rx_count(&phone.mbus) == 0);  // no retries
}

int main(void)
{
    static const uint8_t ack[] = {0x1f, 0x10, 0, 0x7f, 11};
    static const uint8_t stale[] = {0x1f, 0x10, 0, 0x7f, 10};
    static const uint8_t other[] = {0x1f, 0x20, 0, 0x40, 0, 4, 1, 1, 0x65, 0, 12};
    static const uint8_t ok[] = {0x1f, 0x10, 0, 0x40, 0, 4, 1, 1, 0x65, 0, 12};
    static const uint8_t denied[] = {0x1f, 0x10, 0, 0x40, 0, 4, 1, 1, 0xff, 0x65, 12};
    static const uint8_t final[] = {0x1f, 0, 0x10, 0x7f, 12};

    static struct Mad2 other_phone;
    start();
    mbus_ctrl_write(&other_phone.mbus, 0x40, &other_phone.fiq_pending);
    identity_provision_tick(&other_phone);
    assert(mbus_rx_count(&other_phone.mbus) == 0 && G.tx_head == 0);
    // The receiver is enabled, but the first tick is already too late.
    phone.rtc_mono = G.deadline;
    check_result("delivery unconfirmed");
    assert(!G.reset_sent);

    deliver();
    reply(stale, sizeof stale);
    assert(!G.reset_acked);
    phone.rtc_mono = G.deadline;
    check_result("sent without acknowledgement");

    deliver();
    reply(ack, sizeof ack);
    reply(other, sizeof other);
    assert(G.reset_acked && G.state == ST_RESET && G.tx_head == G.tx_tail);
    phone.rtc_mono = G.deadline;
    check_result("acknowledged without a report");

    deliver();
    reply(ack, sizeof ack);
    reply(denied, sizeof denied);
    receive(final, sizeof final);
    check_result("rejected UI reset");

    deliver();
    reply(ack, sizeof ack);
    reply(ok, sizeof ok);
    assert(identity_provision_state() == IDPROV_RUNNING);
    receive(final, sizeof final);
    check_result("reported UI reset (65/00). Persistence unverified");

    deliver();
    reply(ack, sizeof ack);
    reply(ok, sizeof ok);
    mbus_ctrl_write(&phone.mbus, 0, &phone.fiq_pending);
    phone.rtc_mono = G.deadline;
    check_result("Final MBUS acknowledgement unconfirmed");
    puts("MBUS final request, reply and delivery timeouts passed");
    return 0;
}
