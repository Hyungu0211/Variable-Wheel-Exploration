#pragma once
#include "platform.h"
typedef struct {
    int mm;
    double tilt; /* pitch: nose up/down along the pipe, degrees */
    double roll; /* rotation about the pipe axis, degrees */
    bool valid;
    uint64_t stamp;
} Sensor;
/* Wheel diameter timing for continuous-rotation servos, all in milliseconds.
   home_ms: contract long enough to reach the mechanical end from any position.
   expand_ms[0][i] / [1][i]: expansion time of wheel i from the contracted end for the
   200 mm / 250 mm pipe, measured per wheel. */
typedef struct {
    int home_ms;
    int expand_ms[2][4];
} WheelTiming;
int devices_open(void);
int devices_probe(void);
bool devices_sense(Sensor *s);
/* Wheel servo channel 0..3: dir +1 expand, -1 contract, 0 = signal off (no pulse). */
bool devices_servo(int channel, int dir);
bool devices_timing(WheelTiming *t);
/* percent: common drive output. trim: added to motor 2 and subtracted from motor 1. */
bool devices_drive(int percent, int trim);
bool devices_still(void);
/* LED brightness 0..100. Returns false when no LED output is configured. */
bool devices_light(int percent);
void devices_close(void);
