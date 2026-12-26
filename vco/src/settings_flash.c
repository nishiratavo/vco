/*
 * settings_flash.c - the settings page in flash.
 *
 * Erasing a page stalls the CPU for ~20 ms (code runs from flash), so this
 * is only done on request. The timers keep running, so the oscillators do
 * not stop; only pitch updates pause.
 */
#include <string.h>
#include "config.h"
#include "settings.h"
#include "stm32f1xx_hal.h"

_Static_assert(sizeof(settings_t) % 4 == 0, "settings are written as words");

int settings_load(settings_t *s)
{
    memcpy(s, (const void *)SETTINGS_FLASH_ADDR, sizeof *s);
    if (settings_valid(s) || settings_from_old((const void *)SETTINGS_FLASH_ADDR, s))
        return 1;
    memset(s, 0, sizeof *s);
    return 0;
}

int settings_erase(void)
{
    FLASH_EraseInitTypeDef e = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .PageAddress = SETTINGS_FLASH_ADDR,
        .NbPages = 1,
    };
    uint32_t bad_page;
    HAL_FLASH_Unlock();
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&e, &bad_page);
    HAL_FLASH_Lock();
    return st == HAL_OK;
}

int settings_save(const settings_t *s)
{
    if (!settings_erase())
        return 0;

    const uint32_t *w = (const uint32_t *)s;
    HAL_StatusTypeDef st = HAL_OK;
    HAL_FLASH_Unlock();
    for (unsigned i = 0; i < sizeof *s / 4 && st == HAL_OK; i++)
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, SETTINGS_FLASH_ADDR + 4 * i, w[i]);
    HAL_FLASH_Lock();

    return st == HAL_OK && memcmp((const void *)SETTINGS_FLASH_ADDR, s, sizeof *s) == 0;
}
