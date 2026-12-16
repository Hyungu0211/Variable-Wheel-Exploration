#pragma once
#include <stdint.h>

typedef struct {
    int32_t dxl_ok;
    int32_t tof_ok;
    int32_t imu_ok;
    int32_t pca_ok;
    float v1;
    float v2;
    int32_t t1;
    int32_t t2;
    int32_t s1;
    int32_t s2;
    float roll_deg;
    int32_t roll_valid;
    int32_t tof_mm;
    int32_t tof_status;
    int32_t tof_valid;
} HwTelem;

int hw_init(const char *dxl_port, int baud, const char *i2c_dev);
int hw_drive(int cmd_l, int cmd_r);
int hw_stop_dxl(void);
int hw_pca_set_us(int ch, int us);
int hw_pca_off(int ch);
int hw_pca_all_off(int ch_l, int ch_r);
int hw_poll_tof(int *mm_out, int *status_out);
int hw_read_telem(HwTelem *out, int read_dxl, int read_imu, int read_tof);
void hw_close(void);
