/*
 * debounce.h - switch debouncing, no hardware access (host-testable).
 */
#ifndef DEBOUNCE_H
#define DEBOUNCE_H

#include <stdint.h>

typedef struct {
    int state;          /* accepted position */
    int last;           /* last raw reading */
    uint32_t since;     /* time of the last raw change */
} debounce_t;

void debounce_init(debounce_t *d, int raw, uint32_t now_ms);

/* Call often. Returns 1 when the accepted position changes: the raw reading
 * must have been the same for hold_ms. */
int debounce_update(debounce_t *d, int raw, uint32_t now_ms, uint32_t hold_ms);

#endif
