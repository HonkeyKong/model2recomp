/*
 * Absolute lightguns (Sinden, GUN4IR, Aimtrak) read from the kernel, so the
 * desktop's mapping of the pointer across several monitors is left out.
 * Linux only; elsewhere gun_evdev_read() always returns false.
 */
#ifndef MODEL2RECOMP_GUN_EVDEV_H
#define MODEL2RECOMP_GUN_EVDEV_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void gun_evdev_init(void);
void gun_evdev_shutdown(void);

/* Where the gun points as fractions of its screen, 0..1 from the top left.
 * False until the gun has reported a position, or with no gun found. */
bool gun_evdev_read(float *u, float *v);

#ifdef __cplusplus
}
#endif

#endif
