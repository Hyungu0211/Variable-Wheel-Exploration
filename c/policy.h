#pragma once
#include "ipc.h"
#include "device.h"
typedef struct {
    int speed, wheel;
    uint64_t stamp, arm, stop;
    uint64_t pass; /* operator confirmed a stop defect: re-arm and drive past it slowly */
    int light; /* LED brightness request 0..100, independent of motion */
} Command;
typedef struct {
    int speed, wheel;
    bool armed;
    const char *reason;
    uint64_t stamp;
    int trim;  /* left/right difference from IMU roll correction, percent */
    int light; /* LED brightness 0..100 */
} Output;
typedef struct {
    bool armed;
    unsigned streak;
    int last_kind;
    uint64_t last_frame, last_capture, arm_seen, stop_seen, pass_seen;
    uint64_t pass_until; /* stop defects only slow the robot until this time */
    uint64_t pass_ms;    /* length of the PASS window; 0 = default */
    float min_conf;      /* detections below this confidence count as clear; 0 = default */
} Policy;
Output decide(Policy *p, uint64_t now, const Detection *ai, Sensor sensor, Command cmd,
              bool drive_ok, bool still, bool physical, int near_mm);
