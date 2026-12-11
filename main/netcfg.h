// IP addressing as Dante Controller sets it (Network Config tab).
//
// Dynamic (default): DHCP, link-local (AutoIP) when no server answers.
// Static: address, netmask, gateway, DNS from NVS ("net"/"cfg").
// A change from the controller is STORED and applied at the next boot, as on
// real Dante devices; the controller says "must be rebooted" until then.
//
// Identical file in esp32p4-aoip-usb16 and esp32p4-aoip-rx (DAC8).

#ifndef NETCFG_H
#define NETCFG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_netif.h"

typedef struct {
    bool     is_static;
    uint8_t  ip[4], mask[4], gw[4], dns[4];   // network byte order, as on the wire
} netcfg_t;

void            netcfg_apply(esp_netif_t *netif);   // after the netif exists, before Ethernet starts
const netcfg_t *netcfg_live(void);                  // what this boot runs
const netcfg_t *netcfg_stored(void);                // what the next boot runs
bool            netcfg_pending(void);               // stored != live
esp_err_t       netcfg_store(const netcfg_t *c);    // writes NVS only on a change
esp_err_t       netcfg_set_dynamic(void);           // console recovery

#endif // NETCFG_H
