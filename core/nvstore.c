#include "nvstore.h"
#include "settings.h"
#include "hal.h"
#include <string.h>

/* Record: magic, seq, npairs, crc, then npairs * (id, value). */
#define HDR_WORDS 4u
#define SLOT_WORDS (NV_SLOT_BYTES / 4u)
#define MAX_PAIRS ((SLOT_WORDS - HDR_WORDS) / 2u)

static uint32_t s_seq;

uint32_t crc32_words(const uint32_t *w, uint32_t n, uint32_t crc)
{
    crc = ~crc;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = w[i];
        for (int b = 0; b < 4; b++) {
            crc ^= (v >> (8 * b)) & 0xFFu;
            for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static uint32_t slots_per_page(void) { return hal_nv_page_size() / NV_SLOT_BYTES; }
static uint32_t slot_count(void) { return slots_per_page() * NV_PAGES; }

static const uint32_t *slot_ptr(uint32_t slot)
{
    uint32_t spp = slots_per_page();
    return (const uint32_t *)(const void *)(hal_nv_page((int)(slot / spp)) + (slot % spp) * NV_SLOT_BYTES);
}

static uint32_t record_crc(const uint32_t *r)
{
    uint32_t c = crc32_words(r, 3, 0);
    return crc32_words(r + HDR_WORDS, r[2] * 2u, c);
}

static bool slot_valid(uint32_t slot)
{
    const uint32_t *r = slot_ptr(slot);
    if (r[0] != NV_MAGIC) return false;
    if (r[2] > MAX_PAIRS) return false;
    return record_crc(r) == r[3];
}

static bool slot_erased(uint32_t slot)
{
    const uint32_t *r = slot_ptr(slot);
    for (uint32_t i = 0; i < SLOT_WORDS; i++)
        if (r[i] != 0xFFFFFFFFu) return false;
    return true;
}

/* Newest valid slot, or -1. */
static int newest_slot(void)
{
    int best = -1;
    uint32_t best_seq = 0;
    for (uint32_t s = 0; s < slot_count(); s++) {
        if (!slot_valid(s)) continue;
        uint32_t seq = slot_ptr(s)[1];
        if (best < 0 || seq > best_seq) { best = (int)s; best_seq = seq; }
    }
    return best;
}

bool nv_load(void)
{
    settings_defaults();
    int s = newest_slot();
    if (s < 0) { s_seq = 0; return false; }
    const uint32_t *r = slot_ptr((uint32_t)s);
    s_seq = r[1];
    for (uint32_t i = 0; i < r[2]; i++) {
        int idx = settings_find((int)r[HDR_WORDS + 2 * i]);
        if (idx < 0) continue;
        int32_t v = (int32_t)r[HDR_WORDS + 2 * i + 1];
        const setting_info_t *info = &g_setting_info[idx];
        if (v >= info->min && v <= info->max) g_set[idx] = v;
    }
    return true;
}

uint32_t nv_sequence(void) { return s_seq; }

bool nv_save(void)
{
    static uint32_t rec[SLOT_WORDS];
    uint32_t n = 0;
    for (int i = 0; i < S_COUNT && n < MAX_PAIRS; i++) {
        rec[HDR_WORDS + 2 * n] = g_setting_info[i].id;
        rec[HDR_WORDS + 2 * n + 1] = (uint32_t)g_set[i];
        n++;
    }
    int newest = newest_slot();
    rec[0] = NV_MAGIC;
    rec[1] = (newest < 0 ? 0 : slot_ptr((uint32_t)newest)[1]) + 1u;
    rec[2] = n;
    rec[3] = record_crc(rec);

    uint32_t total = slot_count(), spp = slots_per_page();
    int newest_page = newest < 0 ? -1 : newest / (int)spp;
    uint32_t start = newest < 0 ? 0 : (uint32_t)newest + 1u;

    /* The next erased slot on from the newest record, erasing a page when the journal moves onto it. */
    int target = -1;
    for (uint32_t k = 0; k < total && target < 0; k++) {
        uint32_t s = (start + k) % total;
        int page = (int)(s / spp);
        if (slot_erased(s)) { target = (int)s; break; }
        if (s % spp == 0 && page != newest_page) {
            /* A page full of older records (or junk): wipe it and start there. */
            if (!hal_nv_erase(page)) return false;
            if (slot_erased(s)) target = (int)s;
        }
    }
    if (target < 0) {
        /* Everything holds data and the newest record's page is the only one left: use the other page. */
        int page = newest_page == 0 ? 1 : 0;
        if (!hal_nv_erase(page)) return false;
        target = (int)((uint32_t)page * spp);
    }

    int page = target / (int)spp;
    uint32_t off = (uint32_t)(target % (int)spp) * NV_SLOT_BYTES;
    uint32_t words = HDR_WORDS + 2 * n;
    /* Body and header first, the magic last: a record is only seen once it is complete. */
    if (!hal_nv_program(page, off + 4, rec + 1, words - 1)) return false;
    if (!hal_nv_program(page, off, rec, 1)) return false;
    if (!slot_valid((uint32_t)target)) return false;
    s_seq = rec[1];
    return true;
}
