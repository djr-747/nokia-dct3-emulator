#include "gui_host_inputs.h"

#ifdef __linux__
#include "gui_host_wifi.h"
#include <dirent.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool attribute(const char *base, const char *entry, const char *key, char value[64])
{
    char path[1024];
    int n = snprintf(path, sizeof path, "%s/%s/%s", base, entry, key);
    if (n <= 0 || (size_t)n >= sizeof path)
        return false;
    FILE *file = fopen(path, "r");
    if (!file)
        return false;
    bool ok = fgets(value, 64, file) != NULL;
    fclose(file);
    if (ok)
        value[strcspn(value, "\r\n")] = 0;
    return ok;
}

static int numeric_attribute(const char *base, const char *entry, const char *key, int maximum)
{
    char value[64], *end;
    if (!attribute(base, entry, key, value))
        return -1;
    long n = strtol(value, &end, 10);
    return end != value && !*end && n >= 0 && n <= maximum ? (int)n : -1;
}

static void power_inputs(GuiHostInputs *out, unsigned enabled, const char *root)
{
    DIR *dir = opendir(root);
    if (!dir)
        return;
    int count = 0, total = 0, inferred = -1;
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        const char *name = entry->d_name;
        char type[64], value[64];
        if (name[0] == '.' || !attribute(root, name, "type", type) ||
            (attribute(root, name, "scope", value) && !strcmp(value, "Device")))
            continue;
        if (!strcmp(type, "Battery")) {
            if (numeric_attribute(root, name, "present", 1) == 0)
                continue;
            if (enabled & GUI_HOST_LEVEL) {
                int capacity = numeric_attribute(root, name, "capacity", 100);
                if (capacity >= 0) {
                    total += capacity;
                    ++count;
                }
            }
            if ((enabled & GUI_HOST_POWER) && attribute(root, name, "status", value)) {
                if (!strcmp(value, "Charging"))
                    inferred = 1;
                else if (!strcmp(value, "Discharging") && inferred < 0)
                    inferred = 0;
            }
        } else if (enabled & GUI_HOST_POWER) {
            int online = numeric_attribute(root, name, "online", 2);
            if (online > out->external)
                out->external = online > 0;
        }
    }
    closedir(dir);
    if (count)
        out->percent = (total + count / 2) / count;
    // A full battery or a charge threshold can stop charging on AC.
    if (out->external < 0)
        out->external = inferred;
}

static int wireless_level(const char *path)
{
    FILE *file = fopen(path, "r");
    if (!file)
        return 0;
    char line[512];
    int best = 0;
    while (fgets(line, sizeof line, file)) {
        const char *sep = strchr(line, ':');
        int level;
        // Linux wireless extensions report status, quality, level, noise.
        if (!sep || sscanf(sep + 1, "%*x %*s %d", &level) != 1)
            continue;
        if (level >= 136 && level <= 255)
            level -= 256;
        if (level >= -120 && level < 0 && (!best || level > best))
            best = level;
    }
    fclose(file);
    return best;
}
#endif

GuiHostInputs gui_host_inputs_read(unsigned enabled, const char *supplies, const char *wireless)
{
    GuiHostInputs out = {-1, -1, 0};
#ifdef __linux__
    if ((enabled & (GUI_HOST_LEVEL | GUI_HOST_POWER)) && supplies)
        power_inputs(&out, enabled, supplies);
    if ((enabled & GUI_HOST_WIFI) && wireless)
        out.wifi_dbm = wireless_level(wireless);
#else
    (void)enabled;
    (void)supplies;
    (void)wireless;
#endif
    return out;
}

GuiHostInputs gui_host_inputs_live(unsigned enabled)
{
    GuiHostInputs out = gui_host_inputs_read(enabled, "/sys/class/power_supply", "/proc/net/wireless");
#ifdef __linux__
    if ((enabled & GUI_HOST_WIFI) && !out.wifi_dbm)
        out.wifi_dbm = gui_wifi_connected_dbm();
#endif
    return out;
}
