/* The controls need no desktop session or live host readings in CI. */
#include "gui_host_inputs.h"
#include "models/battery_pack.h"
#include <assert.h>
#include <stdio.h>

static void check_level(BatterySpec spec, unsigned empty, unsigned nominal, unsigned full)
{
    unsigned previous = 0;
    for (unsigned p = 0; p <= 100; ++p) {
        uint16_t adc = model_battery_level_adc(&spec, p);
        assert(adc > previous && adc < 1024 && model_battery_percent(&spec, adc) == p);
        previous = adc;
        if (p == 0 || p == 50 || p == 100) {
            unsigned mv = model_battery_voltage_mv(&spec, adc);
            unsigned expected = p == 0 ? empty : p == 50 ? nominal : full;
            assert(mv + 4 >= expected && mv <= expected + 4);
        }
    }
    assert(model_battery_level_adc(&spec, 110) == previous);
    assert(model_battery_percent(&spec, 0) == 0 && model_battery_percent(&spec, 1023) == 100);
}

#ifdef __linux__
#include "gui_host_wifi.h"
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

static void check_station_stats(void)
{
    GuiWifi wifi = {0};
    struct {
        struct nlattr type;
        uint32_t mode;
        struct nlattr id;
        uint32_t index;
    } iface = {{8, NL80211_ATTR_IFTYPE}, NL80211_IFTYPE_AP, {8, NL80211_ATTR_IFINDEX}, 7};
    gui_wifi_observe(&wifi, NL80211_CMD_GET_INTERFACE, &iface, sizeof iface);
    assert(!wifi.count);
    iface.mode = NL80211_IFTYPE_STATION;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_INTERFACE, &iface, sizeof iface);
    assert(wifi.count == 1 && wifi.stations[0] == 7);

    struct {
        struct nlattr group;
        struct nlattr level;
        int8_t value;
        uint8_t padding[3];
    } stats = {{12, NL80211_ATTR_STA_INFO | NLA_F_NESTED}, {5, NL80211_STA_INFO_SIGNAL}, -54, {0}};
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats - 1);
    assert(!wifi.dbm);
    stats.level.nla_len = 0;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats);
    assert(!wifi.dbm);
    stats.level.nla_len = 5;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats);
    assert(wifi.dbm == -54);
    stats.level.nla_type = NL80211_STA_INFO_SIGNAL_AVG;
    stats.value = -42;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats);
    assert(wifi.dbm == -42);
    stats.value = -90;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats);
    assert(wifi.dbm == -42);
    stats.value = 0;
    gui_wifi_observe(&wifi, NL80211_CMD_GET_STATION, &stats, sizeof stats);
    assert(wifi.dbm == -42);
}

static void write_value(const char *path, const char *value)
{
    FILE *f = fopen(path, "w");
    assert(f && fprintf(f, "%s\n", value) > 0);
    assert(!fclose(f));
}

static void check_inputs(void)
{
    char start[4096];
    assert(getcwd(start, sizeof start));
    char path[] = "build/host-inputs.XXXXXX";
    assert(mkdtemp(path) && !chdir(path));
    assert(!mkdir("pack", 0700) && !mkdir("ac", 0700) && !mkdir("device", 0700));
    write_value("pack/type", "Battery");
    write_value("pack/capacity", "97");
    write_value("pack/status", "Not charging");
    write_value("ac/type", "Mains");
    write_value("ac/online", "1");
    write_value("device/type", "USB");
    write_value("device/scope", "Device");
    write_value("device/online", "1");
    write_value("wireless", " face | status\n wifi0: 0000 46. -64. -256\n wifi1: 0000 57. -53. -256");
    const unsigned all = GUI_HOST_POWER | GUI_HOST_LEVEL | GUI_HOST_WIFI;
    GuiHostInputs r = gui_host_inputs_read(all, ".", "wireless");
    assert(r.percent == 97 && r.external == 1 && r.wifi_dbm == -53);
    r = gui_host_inputs_read(GUI_HOST_WIFI, ".", "wireless");
    assert(r.percent == -1 && r.external == -1 && r.wifi_dbm == -53);
    write_value("ac/online", "0");
    r = gui_host_inputs_read(GUI_HOST_POWER, ".", "wireless");
    assert(r.external == 0 && r.percent == -1 && !r.wifi_dbm);
    write_value("pack/present", "0");
    write_value("wireless", " wifi0: 0000 0. 0. 0");
    r = gui_host_inputs_read(all, ".", "wireless");
    assert(r.percent == -1 && r.external == 0 && !r.wifi_dbm);
    assert(!unlink("ac/online") && !unlink("pack/present"));
    write_value("pack/capacity", "101");
    write_value("pack/status", "Charging");
    write_value("wireless", " wifi0: 0000 50. 196. 0");
    r = gui_host_inputs_read(all, ".", "wireless");
    assert(r.percent == -1 && r.external == 1 && r.wifi_dbm == -60);
    write_value("pack/capacity", "0");
    write_value("pack/status", "Discharging");
    r = gui_host_inputs_read(all, ".", "missing");
    assert(r.percent == 0 && r.external == 0 && !r.wifi_dbm);
    write_value("pack/status", "Full");
    r = gui_host_inputs_read(GUI_HOST_POWER, ".", "wireless");
    assert(r.external == -1);
    assert(!unlink("wireless") && !unlink("pack/type") && !unlink("pack/capacity") &&
           !unlink("pack/status") && !unlink("ac/type") && !unlink("device/type") &&
           !unlink("device/scope") && !unlink("device/online"));
    assert(!rmdir("pack") && !rmdir("ac") && !rmdir("device"));
    assert(!chdir(start) && !rmdir(path));
}
#endif

int main(void)
{
    GuiHostInputs r = gui_host_inputs_read(0, NULL, NULL);
    assert(r.percent == -1 && r.external == -1 && r.wifi_dbm == 0);
    r = gui_host_inputs_live(0);
    assert(r.percent == -1 && r.external == -1 && r.wifi_dbm == 0);
    check_level((BatterySpec){.pack = DCT3_BATTERY_PACK_BML3,
                .charger_circuit = DCT3_CHARGER_PSCC_NSE8}, 1900, 2400, 2800);
    check_level((BatterySpec){.pack = DCT3_BATTERY_PACK_BMC3,
                .charger_circuit = DCT3_CHARGER_CHAPS_NHM5}, 3000, 3600, 4200);
#ifdef __linux__
    check_station_stats();
    check_inputs();
#endif
    puts("Host sensor selection and pack voltage estimates: PASS");
    return 0;
}
