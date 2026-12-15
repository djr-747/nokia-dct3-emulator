/* Linux station statistics for drivers without a /proc/net/wireless entry.
 * Read only associated client links. No scans, process launches or SSID logs. */
#ifndef DCT3_GUI_HOST_WIFI_H
#define DCT3_GUI_HOST_WIFI_H

#include <linux/genetlink.h>
#include <linux/nl80211.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

typedef struct {
    uint16_t family;
    uint32_t stations[8];
    unsigned count;
    int dbm;
} GuiWifi;

static const struct nlattr *gui_wifi_attr(const void *bytes, size_t left,
                                          unsigned type, size_t minimum)
{
    const unsigned char *p = bytes;
    while (left >= NLA_HDRLEN) {
        const struct nlattr *a = (const struct nlattr *)p;
        if (a->nla_len < NLA_HDRLEN || a->nla_len > left)
            break;
        if ((a->nla_type & NLA_TYPE_MASK) == type)
            return a->nla_len >= NLA_HDRLEN + minimum ? a : NULL;
        const size_t skip = NLA_ALIGN(a->nla_len);
        if (skip > left)
            break;
        p += skip;
        left -= skip;
    }
    return NULL;
}

static const void *gui_wifi_value(const struct nlattr *a)
{
    return (const unsigned char *)a + NLA_HDRLEN;
}

static void gui_wifi_observe(GuiWifi *wifi, unsigned request, const void *data, size_t size)
{
    if (request == CTRL_CMD_GETFAMILY) {
        const struct nlattr *id = gui_wifi_attr(data, size, CTRL_ATTR_FAMILY_ID, sizeof wifi->family);
        if (id)
            memcpy(&wifi->family, gui_wifi_value(id), sizeof wifi->family);
    } else if (request == NL80211_CMD_GET_INTERFACE) {
        const struct nlattr *kind = gui_wifi_attr(data, size, NL80211_ATTR_IFTYPE, sizeof(uint32_t));
        const struct nlattr *index = gui_wifi_attr(data, size, NL80211_ATTR_IFINDEX, sizeof(uint32_t));
        uint32_t mode = 0;
        if (kind)
            memcpy(&mode, gui_wifi_value(kind), sizeof mode);
        if (mode == NL80211_IFTYPE_STATION && index &&
            wifi->count < sizeof wifi->stations / sizeof wifi->stations[0])
            memcpy(&wifi->stations[wifi->count++], gui_wifi_value(index), sizeof(uint32_t));
    } else if (request == NL80211_CMD_GET_STATION) {
        const struct nlattr *info = gui_wifi_attr(data, size, NL80211_ATTR_STA_INFO, NLA_HDRLEN);
        if (!info)
            return;
        const void *stats = gui_wifi_value(info);
        size_t n = info->nla_len - NLA_HDRLEN;
        const struct nlattr *level = gui_wifi_attr(stats, n, NL80211_STA_INFO_SIGNAL, 1);
        if (!level)
            level = gui_wifi_attr(stats, n, NL80211_STA_INFO_SIGNAL_AVG, 1);
        if (level) {
            int dbm = *(const int8_t *)gui_wifi_value(level);
            if (dbm >= -120 && dbm < 0 && (!wifi->dbm || dbm > wifi->dbm))
                wifi->dbm = dbm;
        }
    }
}

static void gui_wifi_query(GuiWifi *wifi, int fd, unsigned cmd, uint32_t index)
{
    const int resolve = cmd == CTRL_CMD_GETFAMILY;
    struct {
        struct nlmsghdr header;
        struct genlmsghdr gen;
        struct nlattr attr;
        char value[GENL_NAMSIZ];
    } query = {
        .header = {.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN),
                   .nlmsg_type = resolve ? GENL_ID_CTRL : wifi->family,
                   .nlmsg_flags = NLM_F_REQUEST | (resolve ? 0 : NLM_F_DUMP),
                   .nlmsg_seq = index ? index + 2u : (resolve ? 1u : 2u)},
        .gen = {.cmd = cmd, .version = 1}
    };
    if (resolve || index) {
        size_t len = resolve ? sizeof NL80211_GENL_NAME : sizeof index;
        query.attr.nla_len = NLA_HDRLEN + len;
        query.attr.nla_type = resolve ? CTRL_ATTR_FAMILY_NAME : NL80211_ATTR_IFINDEX;
        memcpy(query.value, resolve ? (const void *)NL80211_GENL_NAME : (const void *)&index, len);
        query.header.nlmsg_len += NLA_ALIGN(query.attr.nla_len);
    }
    struct sockaddr_nl kernel = {.nl_family = AF_NETLINK};
    if (sendto(fd, &query, query.header.nlmsg_len, 0, (struct sockaddr *)&kernel,
               sizeof kernel) != (ssize_t)query.header.nlmsg_len)
        return;
    /* Keep teardown bounded even if the link disappears during an update. */
    for (int reads = 0; reads < 8; ++reads) {
        struct pollfd ready = {.fd = fd, .events = POLLIN};
        if (poll(&ready, 1, 25) != 1)
            return;
        uint32_t buffer[4096];
        struct sockaddr_nl from = {0};
        socklen_t addrlen = sizeof from;
        ssize_t n = recvfrom(fd, buffer, sizeof buffer, MSG_TRUNC, (struct sockaddr *)&from, &addrlen);
        if (n <= 0 || (size_t)n > sizeof buffer || from.nl_pid)
            return;
        for (struct nlmsghdr *h = (struct nlmsghdr *)buffer; NLMSG_OK(h, n); h = NLMSG_NEXT(h, n)) {
            if (h->nlmsg_seq != query.header.nlmsg_seq)
                continue;
            if (h->nlmsg_type == NLMSG_DONE || h->nlmsg_type == NLMSG_ERROR)
                return;
            if (h->nlmsg_type != query.header.nlmsg_type || h->nlmsg_len < NLMSG_LENGTH(GENL_HDRLEN))
                continue;
            const struct genlmsghdr *gen = NLMSG_DATA(h);
            gui_wifi_observe(wifi, cmd, (const char *)gen + GENL_HDRLEN, NLMSG_PAYLOAD(h, GENL_HDRLEN));
            if (!(h->nlmsg_flags & NLM_F_MULTI))
                return;
        }
    }
}

static inline int gui_wifi_connected_dbm(void)
{
    int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_GENERIC);
    if (fd < 0)
        return 0;
    GuiWifi wifi = {0};
    gui_wifi_query(&wifi, fd, CTRL_CMD_GETFAMILY, 0);
    if (wifi.family)
        gui_wifi_query(&wifi, fd, NL80211_CMD_GET_INTERFACE, 0);
    for (unsigned i = 0; i < wifi.count; ++i)
        if (wifi.stations[i])
            gui_wifi_query(&wifi, fd, NL80211_CMD_GET_STATION, wifi.stations[i]);
    close(fd);
    return wifi.dbm;
}
#endif
