/*
 * i2c_sensors.c — MPU6050 IMU(0x68) 및 VL53L1X ToF(0x29, ST ULD) I2C 초기화/종료
 * Linux I2C_RDWR ioctl 기반. 호출부(c/hw_api.c)에서 g_i2c_mtx로 보호된다.
 */
#define _POSIX_C_SOURCE 200809L
#define _XOPEN_SOURCE 700

#include "i2c_sensors.h"

#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <time.h>

enum {
    TOF_ADDR = 0x29,
    IMU_ADDR = 0x68,
};

/* ST VL53L1X ULD 기본 설정 테이블 (레지스터 0x002D ~ 0x0087, 91바이트) */
static const uint8_t VL53L1X_DEFAULT_CFG[91] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08,
    0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8,
    0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01,
    0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00,
};

static void msleep_local(int ms) {
    struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

static bool i2c_wr(int fd, int addr, const uint8_t *buf, uint16_t len) {
    if (fd < 0) return false;
    struct i2c_msg msg = {
        .addr = (uint16_t)addr,
        .flags = 0,
        .len = len,
        .buf = (uint8_t *)buf,
    };
    struct i2c_rdwr_ioctl_data data = { .msgs = &msg, .nmsgs = 1 };
    for (int i = 0; i < 4; i++) {
        if (ioctl(fd, I2C_RDWR, &data) == 1) return true;
        msleep_local(4);
    }
    return false;
}

static bool i2c_wr16_u8(int fd, int addr, uint16_t reg, uint8_t val) {
    uint8_t buf[3] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), val };
    return i2c_wr(fd, addr, buf, 3);
}

static bool imu_init(int fd) {
    uint8_t wake[2] = { 0x6B, 0x00 };      /* PWR_MGMT_1: 슬립 해제 */
    uint8_t accel_cfg[2] = { 0x1C, 0x00 }; /* ACCEL_CONFIG: +/- 2g */
    if (!i2c_wr(fd, IMU_ADDR, wake, 2)) return false;
    msleep_local(5);
    return i2c_wr(fd, IMU_ADDR, accel_cfg, 2);
}

static bool tof_init(int fd) {
    for (uint16_t i = 0; i < 91; i++) {
        if (!i2c_wr16_u8(fd, TOF_ADDR, (uint16_t)(0x002D + i), VL53L1X_DEFAULT_CFG[i])) {
            return false;
        }
    }
    /* 인터럽트 클리어 후 연속 측정(Back-to-back ranging) 시작 */
    if (!i2c_wr16_u8(fd, TOF_ADDR, 0x0086, 0x01)) return false;
    if (!i2c_wr16_u8(fd, TOF_ADDR, 0x0087, 0x40)) return false;
    msleep_local(10);
    return true;
}

bool sensors_start(int i2c_fd, bool enable_tof) {
    if (i2c_fd < 0) return false;
    if (!imu_init(i2c_fd)) return false;
    if (enable_tof && !tof_init(i2c_fd)) return false;
    return true;
}

void sensors_stop(int i2c_fd) {
    if (i2c_fd < 0) return;
    /* VL53L1X 연속 측정 중지 */
    (void)i2c_wr16_u8(i2c_fd, TOF_ADDR, 0x0087, 0x00);
}
