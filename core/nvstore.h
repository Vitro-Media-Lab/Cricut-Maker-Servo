/*
 * Settings in flash, as a journal: each save appends a record (sequence
 * number, (id, value) pairs, CRC32) in the next free 1 KB slot of two flash
 * pages, and loading takes the valid record with the highest sequence. A page
 * is erased only when the journal moves onto it, and never the page holding
 * the newest record, so a power cut mid-save loses at most that save.
 *
 * Records are (id, value) pairs, not a fixed layout, so firmware that adds
 * settings still loads the ones it knows and defaults the rest.
 */
#ifndef VC_NVSTORE_H
#define VC_NVSTORE_H

#include <stdint.h>
#include <stdbool.h>

#define NV_SLOT_BYTES 1024u
#define NV_MAGIC 0x56435331u   /* "VCS1" */

/* Load the newest valid record into g_set (defaults first). True if one was found. */
bool nv_load(void);
/* Append the current g_set. True if written and verified. */
bool nv_save(void);
/* Sequence number of the newest record (0 if none). */
uint32_t nv_sequence(void);

uint32_t crc32_words(const uint32_t *w, uint32_t n, uint32_t crc);

#endif
