/*
 * Absolute lightguns read straight from the kernel (Linux evdev).
 *
 * A Sinden, GUN4IR or Aimtrak in mouse mode is an absolute pointer: it
 * reports where on the screen it points, 0..max on each axis. The desktop
 * turns that into a pointer position, and on a desktop of several monitors
 * GNOME (Wayland) spreads it over all of them: on the middle one of three,
 * a small turn of the gun swept the pointer two or three times as far. The
 * device's own reading is where the gun points on the screen its camera or
 * sensors see, so it is read here instead and the desktop is left out of it.
 * Buttons still come through the desktop pointer.
 *
 * MODEL2_GUN_DEVICE=/dev/input/eventN picks the device; unset, the first
 * absolute pointer with a left button that is not a touchscreen or tablet;
 * 0 turns this off. Reading it needs the "input" group (or a udev rule).
 */
#include "model2recomp/gun_evdev.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef __linux__
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define BITS_LONG (sizeof(long) * 8)
#define TEST_BIT(b, a) (((a)[(b) / BITS_LONG] >> ((b) % BITS_LONG)) & 1)

static int s_fd = -1;
static bool s_seen;             /* an axis event has arrived */
static struct input_absinfo s_ax, s_ay;
static int s_x, s_y;

static bool is_gun(int fd)
{
    unsigned long ev[EV_MAX / BITS_LONG + 1] = {0};
    unsigned long ab[ABS_MAX / BITS_LONG + 1] = {0};
    unsigned long ky[KEY_MAX / BITS_LONG + 1] = {0};
    if (ioctl(fd, EVIOCGBIT(0, sizeof(ev)), ev) < 0) return false;
    if (!TEST_BIT(EV_ABS, ev) || !TEST_BIT(EV_KEY, ev)) return false;
    ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(ab)), ab);
    ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(ky)), ky);
    return TEST_BIT(ABS_X, ab) && TEST_BIT(ABS_Y, ab) &&
           TEST_BIT(BTN_LEFT, ky) &&
           !TEST_BIT(BTN_TOUCH, ky) && !TEST_BIT(BTN_TOOL_PEN, ky);
}

static bool try_open(const char *path, bool must)
{
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        if (must) perror(path);
        return false;
    }
    if (!is_gun(fd) ||
        ioctl(fd, EVIOCGABS(ABS_X), &s_ax) < 0 ||
        ioctl(fd, EVIOCGABS(ABS_Y), &s_ay) < 0 ||
        s_ax.maximum <= s_ax.minimum || s_ay.maximum <= s_ay.minimum) {
        if (must) fprintf(stderr, "[gun] %s is not an absolute pointer\n", path);
        close(fd);
        return false;
    }
    char name[128] = "?";
    ioctl(fd, EVIOCGNAME(sizeof(name)), name);
    s_fd = fd;
    s_x = s_ax.value;
    s_y = s_ay.value;
    printf("[gun] Reading %s (%s) directly: X %d-%d, Y %d-%d\n", path, name,
           s_ax.minimum, s_ax.maximum, s_ay.minimum, s_ay.maximum);
    return true;
}

void gun_evdev_init(void)
{
    const char *e = getenv("MODEL2_GUN_DEVICE");
    if (e && !strcmp(e, "0")) return;
    if (e && *e) { try_open(e, true); return; }
    for (int i = 0; i < 64 && s_fd < 0; i++) {
        char path[32];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        try_open(path, false);
    }
}

void gun_evdev_shutdown(void)
{
    if (s_fd >= 0) close(s_fd);
    s_fd = -1;
    s_seen = false;
}

bool gun_evdev_read(float *u, float *v)
{
    if (s_fd < 0) return false;
    struct input_event ev;
    ssize_t n;
    while ((n = read(s_fd, &ev, sizeof(ev))) == (ssize_t)sizeof(ev)) {
        if (ev.type != EV_ABS) continue;
        if (ev.code == ABS_X) { s_x = ev.value; s_seen = true; }
        if (ev.code == ABS_Y) { s_y = ev.value; s_seen = true; }
    }
    if (n < 0 && errno == ENODEV)   /* unplugged */ { gun_evdev_shutdown(); return false; }
    if (!s_seen) return false;
    *u = (float)(s_x - s_ax.minimum) / (float)(s_ax.maximum - s_ax.minimum);
    *v = (float)(s_y - s_ay.minimum) / (float)(s_ay.maximum - s_ay.minimum);
    return true;
}

#else

void gun_evdev_init(void) {}
void gun_evdev_shutdown(void) {}
bool gun_evdev_read(float *u, float *v) { (void)u; (void)v; return false; }

#endif
