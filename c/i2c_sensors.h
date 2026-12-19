#pragma once
#include <stdbool.h>

/*
 * Linux I2C(/dev/i2c-1) 센서 초기화/종료 인터페이스
 * - IMU: MPU6050 / GY-521 (0x68)
 * - ToF: ST VL53L1X (0x29, ST ULD 91바이트 기본 설정)
 */
bool sensors_start(int i2c_fd, bool enable_tof);
void sensors_stop(int i2c_fd);
