#ifndef POWER_GUARD_H
#define POWER_GUARD_H

#include <stdbool.h>

/*
 * Returns true if:
 * - Pico has not sent its first valid reading yet, or
 * - A safety fault has occurred.
 */
bool power_guard_is_tripped(void);

/* Latch a safety fault. It cannot be cleared automatically. */
void power_guard_trip(const char *reason);

#endif