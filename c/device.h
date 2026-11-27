#pragma once
#include "platform.h"
typedef struct {
    int mm;
    double tilt; /* pitch: nose up/down along the pipe, degrees */
    double roll; /* rotation about the pipe axis, degrees */
    bool valid;
    uint64_t stamp;
} Sensor;
int devices_open(void);
int devices_probe(void);
bool devices_sense(Sensor *s);
bool devices_wheel(int preset);
/* percent: common drive output. trim: added to motor 2 and subtracted from motor 1. */
bool devices_drive(int percent, int trim);
bool devices_still(void);
/* LED brightness 0..100. Returns false when no LED output is configured. */
bool devices_light(int percent);
void devices_close(void);
