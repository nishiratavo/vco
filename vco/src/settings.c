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

int settings_from_v1(const void *page, settings_t *s)
{
    struct {
        uint32_t magic, version;
        pitch_cal_t cal[SETTINGS_NUM_OSC];
        uint32_t crc;
    } old;
    memcpy(&old, page, sizeof old);
    if (old.magic != SETTINGS_MAGIC || old.version != 1u ||
        old.crc != crc32((const uint8_t *)&old, sizeof old - sizeof old.crc))
        return 0;
    memset(s, 0, sizeof *s);
    memcpy(s->cal, old.cal, sizeof s->cal);
    settings_seal(s);
    return 1;
}
