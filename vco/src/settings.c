/*
 * settings.c - checksum and validation of the stored settings.
 */
#include "settings.h"
#include <stddef.h>
#include <string.h>

static uint32_t crc32(const uint8_t *p, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

uint32_t settings_crc(const settings_t *s)
{
    return crc32((const uint8_t *)s, offsetof(settings_t, crc));
}

void settings_seal(settings_t *s)
{
    s->magic = SETTINGS_MAGIC;
    s->version = SETTINGS_VERSION;
    s->crc = settings_crc(s);
}

int settings_valid(const settings_t *s)
{
    return s->magic == SETTINGS_MAGIC && s->version == SETTINGS_VERSION &&
           s->crc == settings_crc(s);
}

/* Versions only ever added fields before the crc, so an old one is the first
 * `size` bytes of today's struct followed by its crc. */
static int take_over(const void *page, uint32_t version, size_t size, settings_t *s)
{
    settings_t old;
    uint32_t crc;
    memset(&old, 0, sizeof old);
    memcpy(&old, page, size);
    memcpy(&crc, (const uint8_t *)page + size, sizeof crc);
    if (old.magic != SETTINGS_MAGIC || old.version != version ||
        crc != crc32((const uint8_t *)&old, size))
        return 0;
    settings_seal(&old);
    *s = old;
    return 1;
}

int settings_from_old(const void *page, settings_t *s)
{
    return take_over(page, 1u, offsetof(settings_t, ramp), s) ||
           take_over(page, 2u, offsetof(settings_t, fm_zero), s);
}
