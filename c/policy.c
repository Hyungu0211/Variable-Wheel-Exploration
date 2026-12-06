#include "policy.h"
#include <math.h>
#define PASS_MS_DEFAULT 10000
/* Default detection threshold. The first model (yolo11n, ~600 public sewer images) has its
   best F1 near 0.35; 0.60 missed most cracks. Two confirming frames still guard stops. */
#define MIN_CONF_DEFAULT 0.35f
/* Defects that stop the robot once confirmed by two frames. The others only slow it down
   and are recorded by the vision process (saved image + events.jsonl). */
static bool halts(int kind) { return kind == CRACK || kind == FOREIGN; }
static bool fresh(uint64_t now, uint64_t stamp, uint64_t age) {
    return stamp && stamp <= now && now - stamp <= age;
}
Output decide(Policy *p, uint64_t now, const Detection *ai, Sensor s, Command cmd, bool drive_ok,
              bool still, bool physical, int near_mm) {
    Output out = {.reason = "DISARMED", .stamp = now};
    bool arm_event = cmd.arm != p->arm_seen;
    bool stop_event = cmd.stop != p->stop_seen;
    bool pass_event = cmd.pass != p->pass_seen;
    p->arm_seen = cmd.arm;
    p->stop_seen = cmd.stop;
    p->pass_seen = cmd.pass;
    bool ai_ok = ai->frame && fresh(now, ai->captured_ms, 1500) && ai->kind >= CLEAR &&
                 ai->kind <= RUST && isfinite(ai->confidence) && ai->confidence >= 0 &&
                 ai->confidence <= 1 && (!physical || ai->simulated == 0);
    float min_conf = p->min_conf > 0 ? p->min_conf : MIN_CONF_DEFAULT;
    int kind = ai_ok && ai->confidence >= min_conf ? ai->kind : CLEAR;
    if (!ai_ok) {
        p->streak = 0;
        p->last_kind = CLEAR;
    } else if (ai->frame != p->last_frame || ai->captured_ms != p->last_capture) {
        bool consecutive = ai->frame == p->last_frame + 1 && ai->captured_ms >= p->last_capture &&
                           ai->captured_ms - p->last_capture <= 1500;
        p->streak =
            (kind == CLEAR) ? 0 : (consecutive && kind == p->last_kind && p->streak ? 2 : 1);
        p->last_frame = ai->frame;
        p->last_capture = ai->captured_ms;
        p->last_kind = kind;
    }
    /* PASS: accepted only while stopped, like ARM, but a stop defect may stay in view. */
    bool pass_ok = pass_event && !p->armed && !stop_event && cmd.speed == 0 && !cmd.wheel &&
                   still && ai_ok;
    if (pass_ok)
        p->pass_until = now + (p->pass_ms ? p->pass_ms : PASS_MS_DEFAULT);
    bool passing = p->pass_until && now < p->pass_until;
    if (!passing)
        p->pass_until = 0;
    const char *fault = NULL;
    if (stop_event)
        fault = "STOP";
    else if (!drive_ok)
        fault = "DRIVE_FAULT";
    else if (!fresh(now, cmd.stamp, 500))
        fault = "CMD_TIMEOUT";
    else if (!s.valid || !fresh(now, s.stamp, 300))
        fault = "SENSOR_STALE";
    else if (s.mm <= near_mm)
        fault = "OBSTACLE";
    else if (!ai_ok)
        fault = "AI_STALE";
    else if (p->streak >= 2 && halts(kind) && !passing)
        fault = kind == CRACK ? "CRACK" : "BLOCKAGE";
    if (fault) {
        p->armed = false;
        p->pass_until = 0;
        out.reason = fault;
        return out;
    }
    if ((arm_event && cmd.speed == 0 && !cmd.wheel && still && !halts(kind)) || pass_ok)
        p->armed = true;
    out.armed = p->armed;
    if (!p->armed)
        return out;
    if (cmd.wheel) {
        out.wheel = still && cmd.speed == 0 ? cmd.wheel : 0;
        out.reason = out.wheel ? "ADJUST" : "WAIT_STOP";
        return out;
    }
    out.speed = cmd.speed;
    if (kind != CLEAR) {
        out.speed = cmd.speed / 2;
        out.reason = passing && halts(kind) ? "PASS" : "SLOW";
    } else
        out.reason = cmd.speed ? "DRIVE" : "READY";
    return out;
}
