#include "device.h"
#include <stdio.h>
/* make hardware selects this branch. All other builds have no device access. */
#ifndef PIPE_HARDWARE
int devices_probe(void) {
    fprintf(stderr, "Use the Linux hardware build (make hardware) for this check.\n");
    return -1;
}
int devices_open(void) {
    return -1;
}
bool devices_sense(Sensor *s) {
    (void)s;
    return false;
}
bool devices_servo(int channel, int dir) {
    (void)channel;
    (void)dir;
    return false;
}
bool devices_timing(WheelTiming *t) {
    (void)t;
    return false;
}
bool devices_drive(int percent, int trim) {
    (void)percent;
    (void)trim;
    return false;
}
bool devices_still(void) {
    return false;
}
bool devices_light(int percent) {
    (void)percent;
    return false;
}
void devices_close(void) {
}
#else
#include <dynamixel_sdk.h>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <stdlib.h>
#include <math.h>
#include <errno.h>
#include <string.h>
#include <limits.h>
static int port = -1, pwm = -1, id[2], direction[2], limit;
static int stop_us[4], expand_sign[4], servo_speed_us;
static WheelTiming timing;
static double distance_factor;
static const char *axes[3], *distance_file;
static const char *pca_bus;
static char serial_device[PATH_MAX];
static const char *led_dir;
static long led_period_ns = 1000000;
static bool led_ready = false;
static bool port_ready = false, mode_checked = false;
static bool number(const char *key, int low, int high, int *out) {
    const char *v = getenv(key);
    char *end;
    if (v && *v) {
        errno = 0;
        long n = strtol(v, &end, 0);
        if (!errno && !*end && n >= low && n <= high) {
            *out = (int)n;
            return true;
        }
    }
    fprintf(stderr, "Check %s in hardware.env (expected %d..%d).\n", key, low, high);
    return false;
}
static bool read_value(const char *path, double *value) {
    FILE *f = fopen(path, "r");
    if (!f)
        return false;
    int ok = fscanf(f, "%lf", value);
    fclose(f);
    return ok == 1 && isfinite(*value);
}
static bool dx_ok(void) {
    return getLastTxRxResult(port, 1) == COMM_SUCCESS && getLastRxPacketError(port, 1) == 0;
}
static bool write_reg(int reg, int val) {
    unsigned char b[2] = {(unsigned char)reg, (unsigned char)val};
    return write(pwm, b, 2) == 2;
}
static bool sysfs_write(const char *dir, const char *name, long value) {
    char path[256];
    if (snprintf(path, sizeof path, "%s/%s", dir, name) >= (int)sizeof path)
        return false;
    FILE *f = fopen(path, "w");
    if (!f)
        return false;
    bool ok = fprintf(f, "%ld", value) > 0;
    return fclose(f) == 0 && ok;
}
static const char *device_path(const char *key, int mode) {
    const char *path = getenv(key);
    if (!path || !*path) {
        fprintf(stderr, "Set %s in hardware.env.\n", key);
        return NULL;
    }
    if (access(path, mode) != 0) {
        fprintf(stderr, "%s (%s): %s\n", key, path, strerror(errno));
        return NULL;
    }
    return path;
}
static bool device_paths(void) {
    const char *serial = device_path("DXL_PORT", R_OK | W_OK);
    pca_bus = device_path("PCA_BUS", R_OK | W_OK);
    distance_file = device_path("TOF_PATH", R_OK);
    axes[0] = device_path("ACCEL_X", R_OK);
    axes[1] = device_path("ACCEL_Y", R_OK);
    axes[2] = device_path("ACCEL_Z", R_OK);
    const char *factor = getenv("TOF_MM_PER_UNIT");
    char *end;
    distance_factor = strtod(factor ? factor : "", &end);
    if (*end || !isfinite(distance_factor) || distance_factor <= 0) {
        fprintf(stderr, "Set TOF_MM_PER_UNIT to a positive mm conversion factor.\n");
        return false;
    }
    if (!serial || !pca_bus || !distance_file || !axes[0] || !axes[1] || !axes[2])
        return false;
    if (!realpath(serial, serial_device)) {
        perror(serial);
        return false;
    }
    return true;
}
int devices_probe(void) {
    Sensor sample = {0};
    if (!device_paths())
        return -1;
    printf("Serial: %s\nI2C: %s\n", serial_device, pca_bus);
    if (!devices_sense(&sample)) {
        fprintf(stderr, "Invalid ToF/IMU sample; check IIO files, units and sensor readings.\n");
        return -1;
    }
    printf("ToF: %d mm, tilt: %.2f deg, roll: %.2f deg. No actuator commands sent.\n", sample.mm,
           sample.tilt, sample.roll);
    return 0;
}
int devices_open(void) {
    int baud, addr;
    if (!device_paths())
        return -1;
    if (!number("DXL_BAUD", 9600, 1000000, &baud) || !number("PCA_ADDR", 3, 119, &addr) ||
        !number("DXL_LIMIT", 1, 1023, &limit))
        return -1;
    for (int i = 0; i < 2; i++) {
        char key[32];
        snprintf(key, sizeof key, "DXL_ID%d", i + 1);
        if (!number(key, 1, 253, id + i))
            return -1;
        snprintf(key, sizeof key, "DXL_SIGN%d", i + 1);
        if (!number(key, -1, 1, direction + i) || !direction[i])
            return -1;
    }
    if (id[0] == id[1])
        return -1;
    /* Continuous-rotation servos: pulse = speed, not position. Measure per servo:
       the stop pulse (it differs between units), which sign expands, and the times. */
    if (!number("WHEEL_SPEED_US", 50, 500, &servo_speed_us) ||
        !number("WHEEL_HOME_MS", 1000, 30000, &timing.home_ms))
        return -1;
    for (int i = 0; i < 4; i++) {
        char key[32];
        snprintf(key, sizeof key, "WHEEL_STOP_US_CH%d", i);
        if (!number(key, 1300, 1700, stop_us + i))
            return -1;
        snprintf(key, sizeof key, "WHEEL_DIR_CH%d", i);
        if (!number(key, -1, 1, expand_sign + i) || !expand_sign[i])
            return -1;
        for (int j = 0; j < 2; j++) {
            snprintf(key, sizeof key, "WHEEL_%d_MS_CH%d", j ? 250 : 200, i);
            if (!number(key, 0, 30000, &timing.expand_ms[j][i]))
                return -1;
        }
    }
    port = portHandler(serial_device);
    packetHandler();
    if (port < 0 || !openPort(port)) {
        fprintf(stderr, "Cannot open motor port %s.\n", serial_device);
        return -1;
    }
    port_ready = true;
    if (!setBaudRate(port, baud))
        return -1;
    for (int i = 0; i < 2; i++)
        for (int a = 6; a <= 8; a += 2) {
            int lim = read2ByteTxRx(port, 1, id[i], a);
            if (!dx_ok() || lim != 0) {
                fprintf(stderr, "AX wheel mode/communication check failed\n");
                return -1;
            }
        }
    mode_checked = true;
    if (!devices_drive(0, 0))
        return -1;
    pwm = open(pca_bus, O_RDWR);
    if (pwm < 0 || ioctl(pwm, I2C_SLAVE, addr) < 0) {
        fprintf(stderr, "PCA9685 %s at 0x%02x: %s\n", pca_bus, addr, strerror(errno));
        return -1;
    }
    /* 25 MHz nominal, prescaler 121 -> approximately 50 Hz. */
    if (!write_reg(0, 0x10) || !write_reg(0xfe, 121) || !write_reg(0, 0x20))
        return -1;
    sleep_ms(2);
    for (int i = 0; i < 4; i++)
        if (!write_reg(0x09 + 4 * i, 0x10))
            return -1;
    for (int i = 0; i < 2; i++) {
        write1ByteTxRx(port, 1, id[i], 24, 1);
        if (!dx_ok())
            return -1;
    }
    /* Optional LED dimming through a Linux sysfs PWM channel that was exported beforehand,
       e.g. LED_PWM=/sys/class/pwm/pwmchip0/pwm2. Not on the PCA9685: that chip runs at 50 Hz
       for the servos and 50 Hz LED dimming would flicker in the camera image. */
    led_dir = getenv("LED_PWM");
    if (led_dir && *led_dir) {
        const char *period = getenv("LED_PERIOD_NS");
        if (period && *period) {
            char *end;
            led_period_ns = strtol(period, &end, 10);
            if (*end || led_period_ns < 10000 || led_period_ns > 100000000)
                return -1;
        }
        if (!sysfs_write(led_dir, "enable", 0) || !sysfs_write(led_dir, "duty_cycle", 0) ||
            !sysfs_write(led_dir, "period", led_period_ns) || !sysfs_write(led_dir, "enable", 1))
            return -1;
        led_ready = true;
    }
    return 0;
}
static int clamp100(int v) {
    return v > 100 ? 100 : v < -100 ? -100 : v;
}
bool devices_drive(int percent, int trim) {
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        int side = clamp100(i ? percent + trim : percent - trim);
        int v = side * direction[i] * limit / 100;
        int raw = v < 0 ? 1024 - v : v;
        write2ByteTxRx(port, 1, id[i], 32, (uint16_t)raw);
        if (!dx_ok())
            ok = false;
    }
    return ok;
}
bool devices_still(void) {
    for (int i = 0; i < 2; i++) {
        int speed = read2ByteTxRx(port, 1, id[i], 38);
        if (!dx_ok() || (speed & 1023) > 2)
            return false;
    }
    return true;
}
bool devices_sense(Sensor *s) {
    double d, a[3];
    if (!read_value(distance_file, &d))
        return false;
    for (int i = 0; i < 3; i++)
        if (!read_value(axes[i], a + i))
            return false;
    d *= distance_factor;
    if (d < 1 || d > 5000 || hypot(hypot(a[0], a[1]), a[2]) < 1e-6)
        return false;
    s->mm = (int)d;
    /* Sensor X along the pipe axis, Z up when the robot is upright (adjust to mounting). */
    s->tilt = atan2(a[0], hypot(a[1], a[2])) * 57.2957795;
    s->roll = atan2(a[1], a[2]) * 57.2957795;
    return true;
}
bool devices_light(int percent) {
    if (!led_ready)
        return false;
    if (percent < 0)
        percent = 0;
    if (percent > 100)
        percent = 100;
    return sysfs_write(led_dir, "duty_cycle", led_period_ns / 100 * percent);
}
bool devices_timing(WheelTiming *t) {
    if (!timing.home_ms)
        return false;
    *t = timing;
    return true;
}
bool devices_servo(int channel, int dir) {
    if (pwm < 0 || channel < 0 || channel > 3 || dir < -1 || dir > 1)
        return false;
    if (!dir) /* LEDn_OFF_H bit 4: full off, no pulse at all (the worm holds the diameter) */
        return write_reg(0x09 + 4 * channel, 0x10);
    int us = stop_us[channel] + dir * expand_sign[channel] * servo_speed_us;
    unsigned ticks = (unsigned)lround(us * 4096.0 / 20000.0);
    unsigned char b[5] = {(unsigned char)(0x06 + 4 * channel), 0, 0, (unsigned char)ticks,
                          (unsigned char)(ticks >> 8)};
    return write(pwm, b, sizeof b) == (ssize_t)sizeof b;
}
void devices_close(void) {
    if (led_ready) {
        sysfs_write(led_dir, "duty_cycle", 0);
        sysfs_write(led_dir, "enable", 0);
    }
    if (mode_checked) {
        devices_drive(0, 0);
        for (int i = 0; i < 2; i++)
            write1ByteTxRx(port, 1, id[i], 24, 0);
    }
    if (port_ready)
        closePort(port);
    if (pwm >= 0) {
        for (int i = 0; i < 4; i++)
            write_reg(0x09 + 4 * i, 0x10);
        close(pwm);
    }
}
#endif
