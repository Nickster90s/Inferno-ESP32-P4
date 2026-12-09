#include "substore.h"
#include <stddef.h>
#include <string.h>
#include "esp_flash.h"
#include "esp_partition.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "app_config.h"

static const char *TAG = "substore";

// WHY NOT NVS. On the ESP32-P4 every flash operation stops BOTH cores and
// every interrupt that is not in IRAM (the cache is off; flash auto-suspend is
// not supported on the P4 in IDF 5.5). NVS rewrote the whole 1536-byte table
// on every channel the controller patched: 10-47 ms per save, measured
// 2026-12-09 -- USB, the sender and the receive path all stopped, the DAC8
// fed from us played late packets, and after one stall the Mac's playback
// endpoint stayed dead. Here a patch appends one 128-byte record per changed
// channel (one page program each), and erasing happens at boot only.
//
// LAYOUT. The last 64 KiB of the flash, outside the partition table (all
// four firmwares for these boards end at 0x620000 of 16 MB; substore_init()
// checks that no partition reaches in). Two halves of 32 KiB, 256 slots of
// 128 bytes each. Records carry a sequence number; the newest record of a
// channel wins. A half is written from its start without gaps. When the
// active half is full, a snapshot of all channels goes into the other half
// (kept erased since boot) and writing continues there; the full half is
// erased at the next boot. Only if both fill up between two boots is a half
// erased while running (once; logged).

#define REGION_SIZE  (64 * 1024)
#define HALF_SIZE    (REGION_SIZE / 2)
#define SLOT         128
#define SLOTS        (HALF_SIZE / SLOT)
#define MAGIC        0x53534231u     // "SSB1"

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint8_t  ch;
    uint8_t  rsv[3];
    substore_ch_t v;                 // 96
    uint8_t  pad[SLOT - 12 - sizeof(substore_ch_t) - 4];
    uint32_t crc;                    // over everything before it
} rec_t;
_Static_assert(sizeof(rec_t) == SLOT, "record must be one slot");

static uint32_t      s_base;         // flash address of the region; 0 = none
static int           s_active;       // half being written
static int           s_next;         // next free slot in the active half
static bool          s_other_clean;  // the other half is erased
static uint32_t      s_seq;
static substore_ch_t s_cur[AP_NCH];
static bool          s_have[AP_NCH];

static uint32_t half_addr(int h) { return s_base + (uint32_t)h * HALF_SIZE; }

static bool rec_ok(const rec_t *r)
{
    return r->magic == MAGIC && r->ch < AP_NCH &&
           r->crc == esp_rom_crc32_le(0, (const uint8_t *)r, offsetof(rec_t, crc));
}

static bool is_erased(const void *p, size_t n)
{
    const uint32_t *w = p;
    for (size_t i = 0; i < n / 4; i++) if (w[i] != 0xffffffffu) return false;
    return true;
}

typedef struct { int used; int valid; uint32_t max_seq; } half_info_t;

// Read a half; apply its records (newest wins) when apply is set.
static half_info_t scan(int h, bool apply, uint32_t *seq_of_ch)
{
    half_info_t hi = { 0 };
    rec_t r;
    for (int i = 0; i < SLOTS; i++) {
        if (esp_flash_read(NULL, &r, half_addr(h) + (uint32_t)i * SLOT, SLOT) != ESP_OK) break;
        if (is_erased(&r, SLOT)) continue;
        hi.used = i + 1;                       // append-only: everything below is taken
        if (!rec_ok(&r)) continue;             // torn or foreign: skipped, slot stays used
        hi.valid++;
        if (r.seq > hi.max_seq) hi.max_seq = r.seq;
        if (apply && (!s_have[r.ch] || r.seq >= seq_of_ch[r.ch])) {
            s_cur[r.ch] = r.v;
            s_cur[r.ch].tx_channel[31] = s_cur[r.ch].tx_device[31] = s_cur[r.ch].friendly[31] = 0;
            s_have[r.ch] = true;
            seq_of_ch[r.ch] = r.seq;
        }
    }
    return hi;
}

static esp_err_t write_slot(int h, int slot, uint8_t ch, const substore_ch_t *v)
{
    rec_t r;
    memset(&r, 0xff, sizeof r);
    r.magic = MAGIC;
    r.seq   = ++s_seq;
    r.ch    = ch;
    r.v     = *v;
    r.crc   = esp_rom_crc32_le(0, (const uint8_t *)&r, offsetof(rec_t, crc));
    return esp_flash_write(NULL, &r, half_addr(h) + (uint32_t)slot * SLOT, SLOT);
}

static esp_err_t erase_half(int h)
{
    const int64_t t0 = esp_timer_get_time();
    esp_err_t e = esp_flash_erase_region(NULL, half_addr(h), HALF_SIZE);
    ESP_LOGW(TAG, "erased half %d in %u ms", h, (unsigned)((esp_timer_get_time() - t0) / 1000));
    return e;
}

// All known channels into half h (which must be erased), from slot 0.
static esp_err_t snapshot_into(int h)
{
    int slot = 0;
    for (uint8_t c = 0; c < AP_NCH; c++) {
        if (!s_have[c]) continue;
        esp_err_t e = write_slot(h, slot++, c, &s_cur[c]);
        if (e != ESP_OK) return e;
    }
    s_active = h;
    s_next = slot;
    return ESP_OK;
}

esp_err_t substore_init(void)
{
    uint32_t size = 0;
    if (esp_flash_get_size(NULL, &size) != ESP_OK || size < 2 * REGION_SIZE) return ESP_FAIL;
    const uint32_t base = size - REGION_SIZE;
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_ANY, ESP_PARTITION_SUBTYPE_ANY, NULL);
    for (; it; it = esp_partition_next(it)) {
        const esp_partition_t *p = esp_partition_get(it);
        if (p->address + p->size > base) {
            ESP_LOGE(TAG, "partition %s reaches 0x%08x: no store", p->label, (unsigned)base);
            esp_partition_iterator_release(it);
            return ESP_FAIL;
        }
    }
    s_base = base;

    uint32_t seq_of_ch[AP_NCH] = { 0 };
    half_info_t h0 = scan(0, true, seq_of_ch), h1 = scan(1, true, seq_of_ch);
    s_seq = h0.max_seq > h1.max_seq ? h0.max_seq : h1.max_seq;
    const int newest = h1.max_seq > h0.max_seq ? 1 : 0;
    const half_info_t *hn = newest ? &h1 : &h0, *ho = newest ? &h0 : &h1;
    int n = 0;
    for (int c = 0; c < AP_NCH; c++) n += s_have[c];
    ESP_LOGI(TAG, "region 0x%08x: half 0 %d used / %d valid, half 1 %d / %d; %d channels known",
             (unsigned)base, h0.used, h0.valid, h1.used, h1.valid, n);

    // Boot is the time to erase. Keep the newest half if it has room for a
    // good while (half its slots free) and the other is erased; else compact.
    if (ho->used == 0 && hn->used <= SLOTS / 2) {
        s_active = newest; s_next = hn->used; s_other_clean = true;
        return ESP_OK;
    }
    const int dst = 1 - newest;
    if (ho->used && erase_half(dst) != ESP_OK) return ESP_FAIL;
    if (snapshot_into(dst) != ESP_OK) return ESP_FAIL;
    if (hn->used && erase_half(newest) != ESP_OK) return ESP_FAIL;
    s_other_clean = true;
    ESP_LOGI(TAG, "compacted into half %d (%d records)", s_active, s_next);
    return ESP_OK;
}

bool substore_ready(void) { return s_base != 0; }

bool substore_get(uint8_t ch, substore_ch_t *out)
{
    if (ch >= AP_NCH || !s_have[ch]) return false;
    *out = s_cur[ch];
    return true;
}

esp_err_t substore_put(uint8_t ch, const substore_ch_t *v)
{
    if (!s_base || ch >= AP_NCH) return ESP_ERR_INVALID_STATE;
    s_cur[ch] = *v;
    s_have[ch] = true;
    if (s_next >= SLOTS) {
        // Active half full: the snapshot (which already holds this channel)
        // goes into the other half.
        const int dst = 1 - s_active;
        if (!s_other_clean) {
            ESP_LOGW(TAG, "both halves full: erasing while running (audio will stall)");
            if (erase_half(dst) != ESP_OK) return ESP_FAIL;
        }
        s_other_clean = false;                 // the full half is erased at the next boot
        return snapshot_into(dst);
    }
    const int64_t t0 = esp_timer_get_time();
    esp_err_t e = write_slot(s_active, s_next++, ch, v);
    ESP_LOGI(TAG, "ch%u stored (slot %d of half %d) in %u us", ch + 1, s_next - 1, s_active,
             (unsigned)(esp_timer_get_time() - t0));
    return e;
}
