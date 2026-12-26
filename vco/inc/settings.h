/*
 * settings.h - values kept in flash across power cycles (calibration).
 *
 * settings.c is pure C (host-tested); settings_flash.c reads and writes
 * the flash page at SETTINGS_FLASH_ADDR.
 */
#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdint.h>
#include "pitch.h"
#include "ramp.h"

#define SETTINGS_MAGIC   0x314F4356u   /* "VCO1" */
#define SETTINGS_VERSION 3u             /* 2: ramp tables, 3: FM zero */
#define SETTINGS_NUM_OSC 2

typedef struct {
    uint32_t magic;
    uint32_t version;
    pitch_cal_t cal[SETTINGS_NUM_OSC];   /* pitch CV calibration per oscillator */
    ramp_table_t ramp[SETTINGS_NUM_OSC]; /* ramp height calibration */
    int32_t fm_zero[SETTINGS_NUM_OSC];   /* FM reading at 0 V; 0 = not measured */
    uint32_t crc;                        /* CRC-32 of everything above */
} settings_t;

uint32_t settings_crc(const settings_t *s);
void settings_seal(settings_t *s);         /* set magic, version, crc */
int settings_valid(const settings_t *s);   /* 1 if magic, version and crc match */

/* Take over a stored version 1 (pitch calibration only) or 2 (plus the ramp
 * tables). Returns 0 and leaves *s alone if page holds neither. */
int settings_from_old(const void *page, settings_t *s);

/* settings_flash.c */
int settings_load(settings_t *s);          /* 1 if a valid copy was found */
int settings_save(const settings_t *s);    /* 1 on success (read back and checked) */
int settings_erase(void);

#endif
