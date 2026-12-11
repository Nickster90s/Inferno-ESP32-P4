// IP addressing from Dante Controller. See netcfg.h.

#include "netcfg.h"
#include "nvs.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "netcfg";

#define NVS_NS   "net"
#define NVS_KEY  "cfg"

static netcfg_t s_live;      // zeroed = dynamic
static netcfg_t s_stored;

const netcfg_t *netcfg_live(void)   { return &s_live; }
const netcfg_t *netcfg_stored(void) { return &s_stored; }

static bool same(const netcfg_t *a, const netcfg_t *b)
{
    if (a->is_static != b->is_static) return false;
    if (!a->is_static) return true;           // dynamic: the addresses do not matter
    return memcmp(a->ip, b->ip, 4) == 0 && memcmp(a->mask, b->mask, 4) == 0 &&
           memcmp(a->gw, b->gw, 4) == 0 && memcmp(a->dns, b->dns, 4) == 0;
}

bool netcfg_pending(void) { return !same(&s_live, &s_stored); }

void netcfg_apply(esp_netif_t *netif)
{
    memset(&s_stored, 0, sizeof(s_stored));
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t n = sizeof(s_stored);
        if (nvs_get_blob(h, NVS_KEY, &s_stored, &n) != ESP_OK || n != sizeof(s_stored))
            memset(&s_stored, 0, sizeof(s_stored));
        nvs_close(h);
    }
    s_live = s_stored;
    if (!s_live.is_static) {
        ESP_LOGI(TAG, "dynamic: DHCP, link-local without a server");
        return;
    }
    // DHCP stopped BEFORE Ethernet starts: esp_netif then brings the
    // interface up with these addresses and raises GOT_IP itself.
    esp_netif_dhcpc_stop(netif);
    esp_netif_ip_info_t ii = { 0 };
    memcpy(&ii.ip.addr, s_live.ip, 4);
    memcpy(&ii.netmask.addr, s_live.mask, 4);
    memcpy(&ii.gw.addr, s_live.gw, 4);
    esp_err_t e = esp_netif_set_ip_info(netif, &ii);
    if (s_live.dns[0] | s_live.dns[1] | s_live.dns[2] | s_live.dns[3]) {
        esp_netif_dns_info_t d = { 0 };
        memcpy(&d.ip.u_addr.ip4.addr, s_live.dns, 4);
        d.ip.type = ESP_IPADDR_TYPE_V4;
        esp_netif_set_dns_info(netif, ESP_NETIF_DNS_MAIN, &d);
    }
    ESP_LOGW(TAG, "static %u.%u.%u.%u mask %u.%u.%u.%u gw %u.%u.%u.%u (%s)",
             s_live.ip[0], s_live.ip[1], s_live.ip[2], s_live.ip[3],
             s_live.mask[0], s_live.mask[1], s_live.mask[2], s_live.mask[3],
             s_live.gw[0], s_live.gw[1], s_live.gw[2], s_live.gw[3], esp_err_to_name(e));
}

esp_err_t netcfg_store(const netcfg_t *c)
{
    netcfg_t v = *c;
    if (!v.is_static) memset(&v, 0, sizeof(v));
    // The controller repeats its write every ~2 s until the answer shows it,
    // and every NVS write stalls the flash: write only on a change.
    if (same(&v, &s_stored)) return ESP_OK;
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    e = v.is_static ? nvs_set_blob(h, NVS_KEY, &v, sizeof(v)) : nvs_erase_key(h, NVS_KEY);
    if (e == ESP_ERR_NVS_NOT_FOUND) e = ESP_OK;
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    if (e == ESP_OK) {
        s_stored = v;
        if (v.is_static)
            ESP_LOGW(TAG, "stored: static %u.%u.%u.%u mask %u.%u.%u.%u gw %u.%u.%u.%u -- after a restart",
                     v.ip[0], v.ip[1], v.ip[2], v.ip[3], v.mask[0], v.mask[1], v.mask[2], v.mask[3],
                     v.gw[0], v.gw[1], v.gw[2], v.gw[3]);
        else
            ESP_LOGW(TAG, "stored: dynamic -- after a restart");
    }
    return e;
}

esp_err_t netcfg_set_dynamic(void)
{
    netcfg_t d = { 0 };
    return netcfg_store(&d);
}
