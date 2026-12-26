/*
 * debounce.c - see debounce.h.
 */
#include "debounce.h"

void debounce_init(debounce_t *d, int raw, uint32_t now_ms)
{
    d->state = d->last = raw;
    d->since = now_ms;
}

int debounce_update(debounce_t *d, int raw, uint32_t now_ms, uint32_t hold_ms)
{
    if (raw != d->last) {
        d->last = raw;
        d->since = now_ms;
    }
    if (raw == d->state || now_ms - d->since < hold_ms)
        return 0;
    d->state = raw;
    return 1;
}
