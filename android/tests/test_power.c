/* Host test of the actual Android 3410 engine. The linker observes the
 * machine pointer. The one-byte input stands in for flash and the tests
 * exercise CCONT, keypad and reset with no handset firmware. */
#include "dct3_engine.h"
#include "machine/machine.h"
#include "host/power_replay.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static Dct3Machine *phone;

Dsp54ImageResolveError __real_machine_init_with_image_request(
    Dct3Machine *, const ModelProfile *, const Dsp54ImageRequest *);

Dsp54ImageResolveError __wrap_machine_init_with_image_request(
    Dct3Machine *m, const ModelProfile *model, const Dsp54ImageRequest *request)
{
    phone = m;
    return __real_machine_init_with_image_request(m, model, request);
}

static void write_ccont(uint8_t reg, uint8_t value)
{
    machine_write_ccont_serial(phone, reg << 3);
    machine_write_ccont_serial(phone, value);
}

static unsigned seconds(void)
{
    return ccont_rtc_seconds(&phone->mad2.rtc, phone->mad2.rtc_mono);
}

static void power_off(void)
{
    write_ccont(5, 0);
    assert(dct3and_is_powered_off() && !dct3and_is_faulted());
}

static void start(const char *path, const char *delay)
{
    if (delay) setenv("POWER_ON_AFTER_MS", delay, 1);
    else unsetenv("POWER_ON_AFTER_MS");
    assert(dct3and_boot(path) == 0 && phone);
    assert(!strcmp(phone->mad2.model->name, "3410"));
    assert(seconds() == 45296 && phone->mad2.rtc_mono == 0);
    assert(phone->mad2.rtc.min_next == 4ull * GSM_MCU_HZ);
}

static void check_alarm(const char *path, const char *delay)
{
    start(path, delay);
    // Keep the seeded 56 seconds while setting 07:00. A write to the
    // ADC trigger address must not delay the carry four seconds away.
    write_ccont(7, 3);
    write_ccont(0x0B, 0);
    write_ccont(0x0C, 0x87);
    write_ccont(0x0D, 0x18);
    write_ccont(0x0B, 1);
    write_ccont(0x0C, 7);
    write_ccont(0x0F, 0x57);
    write_ccont(7, 0);
    assert(seconds() == 25256 && phone->mad2.rtc.min_next == 4ull * GSM_MCU_HZ);
    power_off();
    if (!delay) {
        dct3and_run_cycles(4 * GSM_MCU_HZ - 1);
        assert(dct3and_is_powered_off() && seconds() == 25259);
    }
    dct3and_run_cycles(1);
    assert(!dct3and_is_powered_off() && !dct3and_is_faulted());
    assert(seconds() == 25260 && phone->mad2.rtc_mono == 0);
    assert(phone->mad2.ccont.int_lines & 0x80);
    assert(!phone->mad2.keypad.boot_power_hold && !phone->mad2.keypad.special_cols);
    assert(!(phone->mad2.irq_pending & 1u));
    assert(phone->mad2.pcm_sink);
    write_ccont(0x0E, 0xA0);
    power_off();
    dct3and_run_cycles(GSM_MCU_HZ);
    assert(dct3and_is_powered_off() && seconds() == 25261);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    start(argv[1], NULL);
    power_off();
    dct3and_run_cycles(0);
    assert(dct3and_key_event(KK_PWR, 0) && dct3and_key_event(KK_1, 1));
    dct3and_run_cycles(GSM_MCU_HZ / 2);
    dct3and_run_cycles(GSM_MCU_HZ / 2);
    assert(dct3and_is_powered_off() && phone->mad2.rtc_mono == 0);
    assert(seconds() == 45297 && dct3and_key_event(KK_PWR, 1));
    assert(!dct3and_is_powered_off() && seconds() == 45297);
    assert(phone->mad2.keypad.special_cols && dct3and_key_event(KK_PWR, 0));
    assert(!phone->mad2.keypad.special_cols && !phone->mad2.keypad.boot_power_hold);

    // An active cycle request resumes at the new entry. A firmware reset
    // ends its batch before either another instruction or an interrupt.
    dct3and_run_cycles(1);
    assert(phone->mad2.rtc_mono > 0 && !dct3and_is_faulted());
    phone->mad2.reset_request = 1;
    dct3and_run_cycles(1000);
    assert(!phone->mad2.reset_request && !dct3and_is_faulted());
    assert(phone->mad2.rtc_mono == 0 && seconds() == 45297);

    // Explicit app inputs override the host defaults and survive rollover.
    assert(!dct3and_boot_with_clock(argv[1], 86399, 1000));
    assert(seconds() == 86399 && phone->mad2.rtc.min_next == GSM_MCU_HZ);
    power_off();
    assert(dct3and_boot_with_clock(argv[1], 86400, 10) == -5);
    assert(dct3and_boot_with_clock(argv[1], 0, 1LL << 32) == -5);
    assert(dct3and_boot_with_clock(argv[1], -2, 0) == -5);
    assert(dct3and_boot_with_clock(argv[1], 0, -2) == -5);
    dct3and_run_cycles(1);
    assert(!dct3and_is_powered_off() && seconds() == 86400);
    assert(phone->mad2.rtc.min_next == 60ull * GSM_MCU_HZ);

    start(argv[1], "1250");
    power_off();
    setenv("POWER_ON_AFTER_MS", "bad", 1);
    assert(dct3and_boot(argv[1]) == -5 && dct3and_is_powered_off());
    dct3and_run_cycles(1);
    assert(!dct3and_is_powered_off() && seconds() == 45297);
    assert(phone->mad2.rtc.min_next == 11ull * GSM_MCU_HZ / 4);
    power_off();
    dct3and_run_cycles(3 * GSM_MCU_HZ / 4);
    assert(dct3and_is_powered_off() && seconds() == 45298);

    start(argv[1], "0");
    power_off();
    dct3and_run_cycles(0);
    assert(dct3and_is_powered_off());
    dct3and_run_cycles(1000);
    assert(!dct3and_is_powered_off() && phone->mad2.rtc_mono == 0 && seconds() == 45296);

    check_alarm(argv[1], NULL);
    check_alarm(argv[1], "4000");
    check_alarm(argv[1], "60000");
    start(argv[1], "0");
    power_off();
    machine_remove_battery(phone);
    dct3and_run_cycles(GSM_MCU_HZ);
    assert(dct3and_key_event(KK_PWR, 1));
    assert(dct3and_is_powered_off() && seconds() == 45296);
    dct3and_shutdown();
    puts("3410 Android RTC, manual power, replay, alarm and battery checks passed");
    return 0;
}
