#pragma once
// Subscription store: an append-only log in raw flash, so that a patch costs
// one 128-byte page program (well under a millisecond of stalled chip) and
// never an erase while audio runs. See substore.c.
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    char tx_channel[32];
    char tx_device[32];
    char friendly[32];
} substore_ch_t;

// At boot: find and scan the region, compact it if needed. ESP_FAIL = no
// region on this flash (the caller falls back to NVS).
esp_err_t substore_init(void);
bool      substore_ready(void);
// The latest record of a channel; false if there is none.
bool      substore_get(uint8_t ch, substore_ch_t *out);
// Append one record. Stalls the chip for one page program; never erases
// unless both halves are full (then once, logged).
esp_err_t substore_put(uint8_t ch, const substore_ch_t *v);
