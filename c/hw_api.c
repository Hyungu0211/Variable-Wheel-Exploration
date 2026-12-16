/*
 * hw_api.c — 배관 탐사 로봇 v5 C11 하드웨어 제어 공유 라이브러리 (libpipehw.so)
 * 담당 하드웨어 (100% C 구현):
 *   1. Dynamixel AX-12+ (ID1=좌, ID2=우, Protocol 1.0, 1 Mbps) via DynamixelSDK C
 *   2. PCA9685 16ch PWM (I2C 0x40, 50 Hz, ch8=좌캠, ch9=우캠) via Linux I2C_RDWR
 *   3. VL53L1X ToF 거리센서 (I2C 0x29, ST ULD) via c/i2c_sensors.c + 비블로킹 폴링
 *   4. MPU6050/GY-521 IMU (I2C 0x68, atan2(-ax, -az)) via Linux I2C_RDWR
 * Python은 YOLO 추론·웹 UI만 담당하며 하드웨어 I/O에 직접 접근하지 않음.
 */
#define _POSIX_C_SOURCE 200809L
#define _XOPEN_SOURCE 700

#include "hw_api.h"
#include "i2c_sensors.h"
#include <dynamixel_sdk.h>

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

enum {
    PCA_ADDR = 0x40,
    TOF_ADDR = 0x29,
    IMU_ADDR = 0x68,
    DXL_PROTO = 1,
    DXL_ID_L = 1,
    DXL_ID_R = 2,
    ADDR_TORQUE_EN = 24,
    ADDR_MOVING_SPD = 32,
    ADDR_PRES_SPD = 38,
    ADDR_PRES_VOLT = 42,
    ADDR_PRES_TEMP = 43,
};

static pthread_mutex_t g_dxl_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_i2c_mtx = PTHREAD_MUTEX_INITIALIZER;

static int g_port = -1;
static int g_i2c = -1;
static bool g_dxl_ok = false;
static bool g_pca_ok = false;
static bool g_imu_ok = false;
static bool g_tof_ok = false;
static bool g_moving = false;

static float g_v1 = 0.0f, g_v2 = 0.0f;
static int32_t g_t1 = 0, g_t2 = 0, g_s1 = 0, g_s2 = 0;
static float g_roll = 0.0f;
static int32_t g_roll_valid = 0;
static int32_t g_tof_mm = 0, g_tof_status = -1, g_tof_valid = 0;

static void msleep(int ms) {
    struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

static bool i2c_write_bytes(int addr, const uint8_t *buf, uint16_t len) {
    if (g_i2c < 0) return false;
    struct i2c_msg msg = { .addr = (uint16_t)addr, .flags = 0, .len = len, .buf = (uint8_t *)buf };
    struct i2c_rdwr_ioctl_data data = { .msgs = &msg, .nmsgs = 1 };
    for (int i = 0; i < 4; i++) {
        if (ioctl(g_i2c, I2C_RDWR, &data) == 1) return true;
        msleep(5);
    }
    return false;
}

static bool i2c_read_reg8(int addr, uint8_t reg, uint8_t *out, uint16_t len) {
    if (g_i2c < 0) return false;
    struct i2c_msg msgs[2] = {
        { .addr = (uint16_t)addr, .flags = 0, .len = 1, .buf = &reg },
        { .addr = (uint16_t)addr, .flags = I2C_M_RD, .len = len, .buf = out },
    };
    struct i2c_rdwr_ioctl_data data = { .msgs = msgs, .nmsgs = 2 };
    for (int i = 0; i < 4; i++) {
        if (ioctl(g_i2c, I2C_RDWR, &data) == 2) return true;
        msleep(4);
    }
    return false;
}

static bool i2c_read_reg16(int addr, uint16_t reg, uint8_t *out, uint16_t len) {
    if (g_i2c < 0) return false;
    uint8_t key[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    struct i2c_msg msgs[2] = {
        { .addr = (uint16_t)addr, .flags = 0, .len = 2, .buf = key },
        { .addr = (uint16_t)addr, .flags = I2C_M_RD, .len = len, .buf = out },
    };
    struct i2c_rdwr_ioctl_data data = { .msgs = msgs, .nmsgs = 2 };
    for (int i = 0; i < 3; i++) {
        if (ioctl(g_i2c, I2C_RDWR, &data) == 2) return true;
        msleep(3);
    }
    return false;
}

static bool pca_init_50hz_locked(void) {
    uint8_t sleep_cmd[2] = { 0x00, 0x30 };
    uint8_t prescale[2]  = { 0xFE, 121 };  /* 50 Hz */
    uint8_t wake_cmd[2]  = { 0x00, 0x20 }; /* wake + auto-increment */
    if (!i2c_write_bytes(PCA_ADDR, sleep_cmd, 2)) return false;
    uint8_t off8[5] = { 0x06 + 4 * 8, 0, 0, 0, 0x10 };
    uint8_t off9[5] = { 0x06 + 4 * 9, 0, 0, 0, 0x10 };
    i2c_write_bytes(PCA_ADDR, off8, 5);
    i2c_write_bytes(PCA_ADDR, off9, 5);
    if (!i2c_write_bytes(PCA_ADDR, prescale, 2)) return false;
    if (!i2c_write_bytes(PCA_ADDR, wake_cmd, 2)) return false;
    msleep(5);
    return true;
}

static uint16_t enc_left(int spd) {
    if (spd > 1023) spd = 1023;
    if (spd < -1023) spd = -1023;
    return (uint16_t)(spd >= 0 ? spd : (1024 + (-spd)));
}

static uint16_t enc_right(int spd) {
    if (spd > 1023) spd = 1023;
    if (spd < -1023) spd = -1023;
    return (uint16_t)(spd > 0 ? (1024 + spd) : (-spd));
}

int hw_init(const char *dxl_port, int baud, const char *i2c_dev) {
    pthread_mutex_lock(&g_dxl_mtx);
    g_dxl_ok = false;
    g_moving = false;
    if (dxl_port && dxl_port[0]) {
        g_port = portHandler(dxl_port);
        if (g_port >= 0) {
            packetHandler();
            if (openPort(g_port) && setBaudRate(g_port, baud > 0 ? baud : 1000000)) {
                g_dxl_ok = true;
            } else {
                fprintf(stderr, "[libpipehw] DXL open/baud failed on %s\n", dxl_port);
            }
        }
    }
    pthread_mutex_unlock(&g_dxl_mtx);

    pthread_mutex_lock(&g_i2c_mtx);
    g_pca_ok = false;
    g_imu_ok = false;
    g_tof_ok = false;
    g_i2c = open((i2c_dev && i2c_dev[0]) ? i2c_dev : "/dev/i2c-1", O_RDWR);
    if (g_i2c >= 0) {
        g_pca_ok = pca_init_50hz_locked();
        if (sensors_start(g_i2c, true)) {
            g_imu_ok = true;
            g_tof_ok = true;
        } else {
            /* ToF가 일시 실패해도 IMU 단독 초기화 폴백 */
            if (sensors_start(g_i2c, false)) {
                g_imu_ok = true;
            }
        }
    } else {
        perror("[libpipehw] i2c open");
    }
    pthread_mutex_unlock(&g_i2c_mtx);

    printf("[libpipehw] init done: dxl=%d pca=%d imu=%d tof=%d\n",
           g_dxl_ok, g_pca_ok, g_imu_ok, g_tof_ok);
    fflush(stdout);
    return (g_dxl_ok || g_pca_ok) ? 0 : -1;
}

static void stop_dxl_locked(void) {
    g_moving = false;
    if (!g_dxl_ok || g_port < 0) return;
    write2ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_MOVING_SPD, 0);
    write2ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_MOVING_SPD, 0);
    write1ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_TORQUE_EN, 0);
    write1ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_TORQUE_EN, 0);
}

int hw_drive(int cmd_l, int cmd_r) {
    pthread_mutex_lock(&g_dxl_mtx);
    if (!g_dxl_ok || g_port < 0) {
        pthread_mutex_unlock(&g_dxl_mtx);
        return -1;
    }
    if (cmd_l == 0 && cmd_r == 0) {
        stop_dxl_locked();
    } else {
        if (!g_moving) {
            write1ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_TORQUE_EN, 1);
            write1ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_TORQUE_EN, 1);
            g_moving = true;
        }
        write2ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_MOVING_SPD, enc_left(cmd_l));
        write2ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_MOVING_SPD, enc_right(cmd_r));
    }
    pthread_mutex_unlock(&g_dxl_mtx);
    return 0;
}

int hw_stop_dxl(void) {
    pthread_mutex_lock(&g_dxl_mtx);
    stop_dxl_locked();
    pthread_mutex_unlock(&g_dxl_mtx);
    return 0;
}

int hw_pca_set_us(int ch, int us) {
    if (ch < 0 || ch > 15) return -1;
    int ticks = (int)lround((double)us * 4096.0 / 20000.0);
    if (ticks < 0) ticks = 0;
    if (ticks > 4095) ticks = 4095;
    uint8_t buf[5] = {
        (uint8_t)(0x06 + 4 * ch), 0, 0,
        (uint8_t)(ticks & 0xFF), (uint8_t)((ticks >> 8) & 0x0F)
    };
    pthread_mutex_lock(&g_i2c_mtx);
    bool ok = g_pca_ok && i2c_write_bytes(PCA_ADDR, buf, 5);
    pthread_mutex_unlock(&g_i2c_mtx);
    return ok ? 0 : -1;
}

int hw_pca_off(int ch) {
    if (ch < 0 || ch > 15) return -1;
    uint8_t buf[5] = { (uint8_t)(0x06 + 4 * ch), 0, 0, 0, 0x10 };
    pthread_mutex_lock(&g_i2c_mtx);
    bool ok = g_pca_ok && i2c_write_bytes(PCA_ADDR, buf, 5);
    pthread_mutex_unlock(&g_i2c_mtx);
    return ok ? 0 : -1;
}

int hw_pca_all_off(int ch_l, int ch_r) {
    int r1 = hw_pca_off(ch_l);
    int r2 = hw_pca_off(ch_r);
    return (r1 == 0 && r2 == 0) ? 0 : -1;
}

static bool poll_tof_locked(void) {
    if (!g_tof_ok || g_i2c < 0) return false;
    uint8_t gpio[2];
    if (!i2c_read_reg16(TOF_ADDR, 0x0030, gpio, 2)) return false;
    if (gpio[0] & 0x10) {
        /* 센서 리셋 감지 시 재초기화 */
        sensors_start(g_i2c, true);
        return false;
    }
    if (!(gpio[1] & 1)) {
        /* 아직 새 측정값 준비 전 — 비블로킹으로 직전 값 유지 */
        return g_tof_valid != 0;
    }
    uint8_t result[15];
    if (!i2c_read_reg16(TOF_ADDR, 0x0089, result, sizeof result)) return false;
    uint8_t clr[3] = { 0x00, 0x86, 0x01 };
    i2c_write_bytes(TOF_ADDR, clr, 3);

    int raw_st = result[0] & 31;
    int dist = ((int)result[13] << 8) | result[14];
    /* ST VL53L1X ULD: raw status 9 = RangeValid (0으로 정규화) */
    g_tof_status = (raw_st == 9) ? 0 : raw_st;
    g_tof_mm = dist;
    g_tof_valid = 1;
    return true;
}

int hw_poll_tof(int *mm_out, int *status_out) {
    pthread_mutex_lock(&g_i2c_mtx);
    bool ok = poll_tof_locked();
    if (mm_out) *mm_out = g_tof_mm;
    if (status_out) *status_out = g_tof_status;
    pthread_mutex_unlock(&g_i2c_mtx);
    return ok ? 0 : -1;
}

static bool read_imu_roll_locked(void) {
    if (!g_imu_ok || g_i2c < 0) return false;
    double sx = 0.0, sz = 0.0;
    int good = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t raw[6];
        if (i2c_read_reg8(IMU_ADDR, 0x3B, raw, 6)) {
            int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
            sx += ax;
            sz += az;
            good++;
        }
        msleep(4);
    }
    if (good == 0) return false;
    g_roll = (float)(atan2(-(sx / good), -(sz / good)) * (180.0 / M_PI));
    g_roll_valid = 1;
    return true;
}

int hw_read_telem(HwTelem *out, int read_dxl, int read_imu, int read_tof) {
    if (!out) return -1;

    if (read_dxl) {
        pthread_mutex_lock(&g_dxl_mtx);
        if (g_dxl_ok && g_port >= 0) {
            uint16_t vt1 = read2ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_PRES_VOLT);
            if (getLastTxRxResult(g_port, DXL_PROTO) == COMM_SUCCESS) {
                g_v1 = (vt1 & 0xFF) / 10.0f;
                g_t1 = (vt1 >> 8) & 0xFF;
            }
            uint16_t vt2 = read2ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_PRES_VOLT);
            if (getLastTxRxResult(g_port, DXL_PROTO) == COMM_SUCCESS) {
                g_v2 = (vt2 & 0xFF) / 10.0f;
                g_t2 = (vt2 >> 8) & 0xFF;
            }
            uint16_t sp1 = read2ByteTxRx(g_port, DXL_PROTO, DXL_ID_L, ADDR_PRES_SPD);
            if (getLastTxRxResult(g_port, DXL_PROTO) == COMM_SUCCESS) {
                g_s1 = sp1 & 0x3FF;
            }
            uint16_t sp2 = read2ByteTxRx(g_port, DXL_PROTO, DXL_ID_R, ADDR_PRES_SPD);
            if (getLastTxRxResult(g_port, DXL_PROTO) == COMM_SUCCESS) {
                g_s2 = sp2 & 0x3FF;
            }
        }
        pthread_mutex_unlock(&g_dxl_mtx);
    }

    if (read_imu || read_tof) {
        pthread_mutex_lock(&g_i2c_mtx);
        if (read_tof) poll_tof_locked();
        if (read_imu) read_imu_roll_locked();
        pthread_mutex_unlock(&g_i2c_mtx);
    }

    out->dxl_ok = g_dxl_ok ? 1 : 0;
    out->tof_ok = g_tof_ok ? 1 : 0;
    out->imu_ok = g_imu_ok ? 1 : 0;
    out->pca_ok = g_pca_ok ? 1 : 0;
    out->v1 = g_v1;
    out->v2 = g_v2;
    out->t1 = g_t1;
    out->t2 = g_t2;
    out->s1 = g_s1;
    out->s2 = g_s2;
    out->roll_deg = g_roll;
    out->roll_valid = g_roll_valid;
    out->tof_mm = g_tof_mm;
    out->tof_status = g_tof_status;
    out->tof_valid = g_tof_valid;
    return 0;
}

void hw_close(void) {
    pthread_mutex_lock(&g_dxl_mtx);
    stop_dxl_locked();
    if (g_port >= 0) {
        closePort(g_port);
        g_port = -1;
    }
    g_dxl_ok = false;
    pthread_mutex_unlock(&g_dxl_mtx);

    pthread_mutex_lock(&g_i2c_mtx);
    if (g_i2c >= 0) {
        if (g_pca_ok) {
            uint8_t off8[5] = { 0x06 + 4 * 8, 0, 0, 0, 0x10 };
            uint8_t off9[5] = { 0x06 + 4 * 9, 0, 0, 0, 0x10 };
            i2c_write_bytes(PCA_ADDR, off8, 5);
            i2c_write_bytes(PCA_ADDR, off9, 5);
        }
        sensors_stop(g_i2c);
        close(g_i2c);
        g_i2c = -1;
    }
    g_pca_ok = g_imu_ok = g_tof_ok = false;
    pthread_mutex_unlock(&g_i2c_mtx);
}
