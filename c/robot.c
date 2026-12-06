#include "policy.h"
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
/* Each mutex protects an entire snapshot, including its timestamp. */
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t command_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t actuator_mutex = PTHREAD_MUTEX_INITIALIZER;
static Sensor sensor;
static Command command;
static Output target = {.reason = "BOOT"};
static Detection reported_ai;
static bool drive_ok = true, still = false, servo_ok = true;
static uint64_t settle_until, motor_feedback;
static int applied_speed, applied_trim, preset, sim_mm = 1000, near_mm = 180, settle_ms = 1800;
static double sim_roll = 0;
static int applied_light = 0;
static bool light_ok = false;
/* Continuous-rotation wheel servos: the sensor/servo thread drives a small sequence.
   HOME  : all four contract slowly long enough to reach the mechanical end (same reference)
   EXPAND: each wheel expands for its own measured time, then its signal is switched off
   SETTLE: all signals off, short pause before driving is allowed
   The servos are never left with a running pulse; any disarm (STOP or fault) aborts the
   sequence, switches all servo signals off and marks the wheel diameter as unknown (0). */
enum { WHEEL_IDLE, WHEEL_HOME, WHEEL_EXPAND, WHEEL_SETTLE };
static const char *const wheel_phase_name[] = {"IDLE", "HOME", "EXPAND", "SETTLE"};
static int wheel_phase = WHEEL_IDLE; /* guarded by actuator_mutex */
static WheelTiming wheel_time = {300, {{200, 200, 200, 200}, {200, 200, 200, 200}}};
static uint64_t loop_ms; /* last measured control period, guarded by actuator_mutex */
static bool physical = false;
/* IMU roll correction: trim = roll_gain * roll (percent per degree) outside the deadband.
   Default 0 = disabled; the sign and size must be found by driving in the test pipe. */
static double roll_gain = 0, roll_deadband = 2.0;
static int trim_max = 20;
static uint64_t pass_ms = 0; /* PIPE_PASS_MS, 0 = policy default */
static float ai_conf = 0;    /* PIPE_AI_CONF, 0 = policy default */
/* Optional CSV logs for the final measurements (PIPE_LOG_DIR). Each file has one writer thread
   and is written outside every mutex. */
static FILE *control_log, *stop_log;
static volatile sig_atomic_t interrupted = 0;
static pthread_mutex_t run_mutex = PTHREAD_MUTEX_INITIALIZER;
static bool running = true;
static socket_t udp = invalid_socket;
static char trusted_ip[INET_ADDRSTRLEN] = "127.0.0.1";
static struct in_addr trusted_addr;
static void on_signal(int sig) {
    (void)sig;
    interrupted = 1;
}
static bool active(void) {
    pthread_mutex_lock(&run_mutex);
    bool value = running;
    pthread_mutex_unlock(&run_mutex);
    return value;
}
static void stop_all(void) {
    pthread_mutex_lock(&run_mutex);
    running = false;
    pthread_mutex_unlock(&run_mutex);
}
static void next_tick(uint64_t *deadline, unsigned period) {
    *deadline += period;
    uint64_t now = now_ms();
    if (*deadline <= now) {
        *deadline = now;
        return;
    }
    sleep_ms((unsigned)(*deadline - now));
}
static bool servos_off(void) {
    bool ok = true;
    for (int i = 0; i < 4; i++)
        if (physical && !devices_servo(i, 0))
            ok = false;
    return ok;
}
THREAD_FN(sensors) {
    (void)unused;
    int phase = WHEEL_IDLE, want = 0, dir[4] = {0};
    uint64_t phase_start = 0;
    while (active()) {
        Sensor local = {0};
        local.stamp = now_ms();
        pthread_mutex_lock(&sensor_mutex);
        local.mm = sim_mm;
        local.roll = sim_roll;
        pthread_mutex_unlock(&sensor_mutex);
        local.valid = !physical || devices_sense(&local);
        pthread_mutex_lock(&sensor_mutex);
        sensor = local;
        pthread_mutex_unlock(&sensor_mutex);

        pthread_mutex_lock(&actuator_mutex);
        uint64_t now = now_ms();
        int request = target.wheel;
        bool start = phase == WHEEL_IDLE && request && request != preset && still &&
                     now - motor_feedback < 150 && now - target.stamp < 100 && !target.speed &&
                     servo_ok && drive_ok;
        bool abort = phase != WHEEL_IDLE && phase != WHEEL_SETTLE && !target.armed;
        if (start)
            settle_until = UINT64_MAX;
        int light = target.light, light_now = applied_light;
        pthread_mutex_unlock(&actuator_mutex);

        if (light != light_now) {
            bool lit = !physical || devices_light(light);
            pthread_mutex_lock(&actuator_mutex);
            applied_light = light;
            light_ok = lit;
            pthread_mutex_unlock(&actuator_mutex);
        }

        /* Servo I/O happens here, outside every mutex. */
        bool ok = true;
        int next = phase;
        if (abort) {
            ok = servos_off();
            for (int i = 0; i < 4; i++)
                dir[i] = 0;
            next = WHEEL_IDLE;
        } else if (start) {
            want = request;
            for (int i = 0; i < 4 && ok; i++) {
                dir[i] = -1;
                ok = !physical || devices_servo(i, -1);
            }
            next = WHEEL_HOME;
            phase_start = now_ms();
        } else if (phase == WHEEL_HOME && now_ms() - phase_start >= (uint64_t)wheel_time.home_ms) {
            /* Reached the contracted end on every wheel: same reference for all four. */
            ok = servos_off();
            for (int i = 0; i < 4 && ok; i++) {
                dir[i] = wheel_time.expand_ms[want == 250][i] > 0 ? 1 : 0;
                if (dir[i])
                    ok = !physical || devices_servo(i, 1);
            }
            next = WHEEL_EXPAND;
            phase_start = now_ms();
        } else if (phase == WHEEL_EXPAND) {
            bool running = false;
            uint64_t elapsed = now_ms() - phase_start;
            for (int i = 0; i < 4; i++) {
                if (dir[i] && elapsed >= (uint64_t)wheel_time.expand_ms[want == 250][i]) {
                    if (physical && !devices_servo(i, 0))
                        ok = false;
                    dir[i] = 0;
                }
                running = running || dir[i];
            }
            if (!running)
                next = WHEEL_SETTLE;
        }
        if (!ok) {
            servos_off();
            for (int i = 0; i < 4; i++)
                dir[i] = 0;
            next = WHEEL_IDLE;
        }

        pthread_mutex_lock(&actuator_mutex);
        if (!ok) {
            servo_ok = false;
            preset = 0;
            settle_until = now_ms();
        } else if (next == WHEEL_IDLE && phase != WHEEL_IDLE && phase != WHEEL_SETTLE) {
            preset = 0; /* aborted or failed: diameter unknown until the next full sequence */
            settle_until = now_ms();
        } else if (next == WHEEL_SETTLE && phase == WHEEL_EXPAND) {
            preset = want;
            settle_until = now_ms() + settle_ms;
        }
        if (next == WHEEL_SETTLE && now_ms() >= settle_until)
            next = WHEEL_IDLE;
        phase = next;
        wheel_phase = phase;
        pthread_mutex_unlock(&actuator_mutex);
        sleep_ms(phase == WHEEL_HOME || phase == WHEEL_EXPAND ? 10 : 40);
    }
    servos_off();
    return 0;
}
THREAD_FN(motors) {
    (void)unused;
    uint64_t stopped_since = 0;
    while (active()) {
        uint64_t now = now_ms();
        pthread_mutex_lock(&actuator_mutex);
        int speed = (target.armed && drive_ok && servo_ok && now >= settle_until &&
                     now >= target.stamp && now - target.stamp < 100)
                        ? target.speed
                        : 0;
        int trim = speed ? target.trim : 0;
        const char *why = target.reason;
        Detection ai = reported_ai;
        int before = applied_speed;
        if (speed)
            still = false;
        pthread_mutex_unlock(&actuator_mutex);
        bool ok = !physical || devices_drive(speed, trim);
        if (!ok && physical)
            devices_drive(0, 0);
        uint64_t sent = now_ms();
        if (stop_log && before && (!ok || !speed)) {
            /* Moving -> zero command. For CRACK/BLOCKAGE, capture_to_stop_ms is the time from
               the confirming camera frame to the zero command being written to the motors. */
            long long lag = ai.captured_ms && sent >= ai.captured_ms
                                ? (long long)(sent - ai.captured_ms)
                                : -1;
            fprintf(stop_log, "%llu,%s,%llu,%d,%llu,%lld\n", (unsigned long long)sent, why,
                    (unsigned long long)ai.frame, ai.kind, (unsigned long long)ai.captured_ms, lag);
            fflush(stop_log);
        }
        bool stopped = ok && speed == 0 && (!physical || devices_still());
        if (!stopped)
            stopped_since = 0;
        else if (!stopped_since)
            stopped_since = now;
        pthread_mutex_lock(&actuator_mutex);
        if (!ok)
            drive_ok = false;
        applied_speed = ok ? speed : 0;
        applied_trim = ok ? trim : 0;
        motor_feedback = now_ms();
        still = stopped && now - stopped_since >= 200;
        pthread_mutex_unlock(&actuator_mutex);
        sleep_ms(20);
    }
    if (physical)
        devices_drive(0, 0);
    return 0;
}
static int roll_trim(const Sensor *s, int speed) {
    if (!roll_gain || !speed || !s->valid || fabs(s->roll) < roll_deadband)
        return 0;
    /* Reversing flips which side has to run faster to turn back. */
    double t = roll_gain * s->roll * (speed > 0 ? 1 : -1);
    if (t > trim_max)
        t = trim_max;
    if (t < -trim_max)
        t = -trim_max;
    return (int)lround(t);
}
THREAD_FN(control) {
    (void)unused;
    Detection ai = {0};
    Policy state = {.pass_ms = pass_ms, .min_conf = ai_conf};
    uint64_t tick = now_ms(), previous = 0;
    unsigned rows = 0;
    while (active()) {
        uint64_t started = now_ms();
        uint64_t period = previous ? started - previous : 0;
        previous = started;
        ipc_snapshot(&ai); /* sem_trywait: retain last sample when busy. */
        pthread_mutex_lock(&sensor_mutex);
        Sensor s = sensor;
        pthread_mutex_unlock(&sensor_mutex);
        pthread_mutex_lock(&command_mutex);
        Command cmd = command;
        pthread_mutex_unlock(&command_mutex);
        pthread_mutex_lock(&actuator_mutex);
        uint64_t now = now_ms();
        bool ok = drive_ok && servo_ok && motor_feedback && now - motor_feedback < 200;
        bool stationary = still;
        pthread_mutex_unlock(&actuator_mutex);
        Output o = decide(&state, now, &ai, s, cmd, ok, stationary, physical, near_mm);
        o.light = cmd.light;
        pthread_mutex_lock(&actuator_mutex);
        if (now < settle_until && o.armed) {
            o.speed = 0;
            o.reason = "ADJUSTING";
        }
        o.trim = roll_trim(&s, o.speed);
        target = o;
        reported_ai = ai;
        loop_ms = period;
        pthread_mutex_unlock(&actuator_mutex);
        if (control_log) {
            long long age = ai.captured_ms && now >= ai.captured_ms
                                ? (long long)(now - ai.captured_ms)
                                : -1;
            fprintf(control_log, "%llu,%llu,%s,%d,%d,%llu,%d,%lld,%d,%.2f\n",
                    (unsigned long long)now, (unsigned long long)period, o.reason, o.speed,
                    o.trim, (unsigned long long)ai.frame, ai.kind, age, s.mm, s.roll);
            if (++rows % 50 == 0)
                fflush(control_log);
        }
        next_tick(&tick, 20);
    }
    return 0;
}
static void status(char *buf, size_t n, long seq) {
    pthread_mutex_lock(&sensor_mutex);
    Sensor s = sensor;
    pthread_mutex_unlock(&sensor_mutex);
    pthread_mutex_lock(&actuator_mutex);
    Output t = target;
    int speed = applied_speed, trim = applied_trim, w = preset, light = applied_light;
    const char *phase = wheel_phase_name[wheel_phase];
    bool lit = light_ok;
    uint64_t loop = loop_ms;
    Detection d = reported_ai;
    pthread_mutex_unlock(&actuator_mutex);
    uint64_t now = now_ms();
    long long age = d.captured_ms && now >= d.captured_ms ? (long long)(now - d.captured_ms) : -1;
    snprintf(buf, n,
             "{\"seq\":%ld,\"reason\":\"%s\",\"armed\":%d,\"speed\":%d,\"requested_output\":%d,"
             "\"trim\":%d,\"wheel\":%d,\"wheel_phase\":\"%s\",\"light\":%d,\"light_ok\":%d,\"mm\":%d,"
             "\"tilt_deg\":%.2f,\"roll_deg\":%.2f,\"sensor_ok\":%d,\"loop_ms\":%llu,"
             "\"ai_age_ms\":%lld,\"defect\":\"%s\",\"confidence\":%.3f,\"frame\":%llu}",
             seq, t.reason, t.armed, speed, t.speed, trim, w, phase, light, lit, s.mm, s.tilt, s.roll,
             s.valid, (unsigned long long)loop, age,
             d.kind == CRACK     ? "crack"
             : d.kind == DEPOSIT ? "deposit"
             : d.kind == FOREIGN ? "foreign"
             : d.kind == RUST    ? "rust"
                                 : "clear",
             isfinite(d.confidence) ? d.confidence : 0.0, (unsigned long long)d.frame);
}
static bool parse_int(const char *v, long low, long high, long *out) {
    if (!v || !*v)
        return false;
    errno = 0;
    char *end;
    long num = strtol(v, &end, 10);
    if (errno || *end || num < low || num > high)
        return false;
    *out = num;
    return true;
}
/* Wire command: PB1 <seq> <action> <value>. One ground station per tether. */
THREAD_FN(network) {
    (void)unused;
    unsigned short owner_port = 0;
    long last_seq = 0;
    while (active()) {
        struct sockaddr_in peer;
#ifdef _WIN32
        int len = sizeof peer;
#else
        socklen_t len = sizeof peer;
#endif
        char buf[256], reply[512];
        int n = (int)recvfrom(udp, buf, sizeof buf - 1, 0, (struct sockaddr *)&peer, &len);
        if (n < 1 || n > 200 || memchr(buf, 0, (size_t)n))
            continue;
        if (peer.sin_addr.s_addr != trusted_addr.s_addr)
            continue;
        buf[n] = 0;
        char prot[8], seqtxt[24], op[16], arg[16], extra;
        if (sscanf(buf, "%7s %23s %15s %15s %c", prot, seqtxt, op, arg, &extra) != 4 ||
            strcmp(prot, "PB1"))
            continue;
        long seq, value;
        if (!parse_int(seqtxt, 1, INT_MAX, &seq) || !parse_int(arg, -5000, 5000, &value))
            continue;
        uint64_t now = now_ms();
        pthread_mutex_lock(&command_mutex);
        bool expired = !command.stamp || now - command.stamp > 500;
        bool same = owner_port == peer.sin_port;
        if (expired && !same)
            last_seq = 0;
        bool accept = (same || expired) && seq > last_seq;
        if (accept) {
            if (!strcmp(op, "STOP") && !value) {
                command.stop++;
                command.speed = 0;
                command.wheel = 0;
            } else if (!strcmp(op, "ARM") && !value) {
                command.arm++;
                command.speed = 0;
                command.wheel = 0;
            } else if (!strcmp(op, "PASS") && !value) {
                command.pass++;
                command.speed = 0;
                command.wheel = 0;
            } else if (!strcmp(op, "DRIVE") && value >= -100 && value <= 100) {
                command.speed = (int)value;
                command.wheel = 0;
            } else if (!strcmp(op, "WHEEL") && (value == 200 || value == 250)) {
                command.speed = 0;
                command.wheel = (int)value;
            } else if (!strcmp(op, "LIGHT") && value >= 0 && value <= 100) {
                command.light = (int)value;
            } else if (!strcmp(op, "PING") && !value) {
            } else if (!physical && !strcmp(op, "SIMDIST") && value >= 0) {
                pthread_mutex_lock(&sensor_mutex);
                sim_mm = (int)value;
                pthread_mutex_unlock(&sensor_mutex);
            } else if (!physical && !strcmp(op, "SIMROLL") && value >= -180 && value <= 180) {
                pthread_mutex_lock(&sensor_mutex);
                sim_roll = (double)value;
                pthread_mutex_unlock(&sensor_mutex);
            } else
                accept = false;
        }
        if (accept) {
            if (expired) {
                command.stop++;
                command.speed = 0;
                command.wheel = 0;
            }
            owner_port = peer.sin_port;
            last_seq = seq;
            command.stamp = now;
        }
        pthread_mutex_unlock(&command_mutex);
        if (accept) {
            status(reply, sizeof reply, seq);
            sendto(udp, reply, (int)strlen(reply), 0, (struct sockaddr *)&peer, len);
        }
    }
    return 0;
}
int main(int argc, char **argv) {
    const char *bind_ip = "127.0.0.1";
    long portnum = 43771;
    if (argc == 2 && !strcmp(argv[1], "--check-hardware"))
        return devices_probe() == 0 ? 0 : 1;
    if (argc != 1 && argc != 5 && argc != 7)
        goto usage;
    if (argc >= 5) {
        physical = !strcmp(argv[1], "--hardware");
        if (!physical && strcmp(argv[1], "--sim"))
            goto usage;
        bind_ip = argv[2];
        struct in_addr a;
        if (inet_pton(AF_INET, argv[3], &a) != 1 || strlen(argv[3]) >= sizeof trusted_ip)
            goto usage;
        strcpy(trusted_ip, argv[3]);
        if (!parse_int(argv[4], 1024, 65535, &portnum))
            goto usage;
    }
    if (argc == 7) {
        long d, t;
        if (!parse_int(argv[5], 1, 5000, &d) || !parse_int(argv[6], 100, 30000, &t))
            goto usage;
        near_mm = (int)d;
        settle_ms = (int)t;
    } else if (physical)
        goto usage;
#ifdef _WIN32
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w))
        return 1;
#endif
    const char *gain = getenv("PIPE_ROLL_GAIN"), *band = getenv("PIPE_ROLL_DEADBAND"),
               *tmax = getenv("PIPE_TRIM_MAX"), *logdir = getenv("PIPE_LOG_DIR"),
               *passtxt = getenv("PIPE_PASS_MS"), *conftxt = getenv("PIPE_AI_CONF");
    if (conftxt && *conftxt) {
        char *end;
        double v = strtod(conftxt, &end);
        if (*end || !isfinite(v) || v < 0.05 || v > 0.95)
            goto usage;
        ai_conf = (float)v;
    }
    if (passtxt && *passtxt) {
        long v;
        if (!parse_int(passtxt, 1000, 60000, &v))
            goto usage;
        pass_ms = (uint64_t)v;
    }
    if (gain && *gain) {
        char *end;
        roll_gain = strtod(gain, &end);
        if (*end || !isfinite(roll_gain) || fabs(roll_gain) > 10)
            goto usage;
    }
    if (band && *band) {
        char *end;
        roll_deadband = strtod(band, &end);
        if (*end || !isfinite(roll_deadband) || roll_deadband < 0 || roll_deadband > 45)
            goto usage;
    }
    if (tmax && *tmax) {
        long v;
        if (!parse_int(tmax, 0, 50, &v))
            goto usage;
        trim_max = (int)v;
    }
    if (logdir && *logdir) {
        char path[512];
        snprintf(path, sizeof path, "%s/control.csv", logdir);
        control_log = fopen(path, "w");
        snprintf(path, sizeof path, "%s/stops.csv", logdir);
        stop_log = fopen(path, "w");
        if (!control_log || !stop_log) {
            fprintf(stderr, "Cannot open logs in %s\n", logdir);
            return 1;
        }
        fprintf(control_log, "t_ms,period_ms,reason,speed,trim,ai_frame,ai_kind,ai_age_ms,mm,roll_deg\n");
        fprintf(stop_log, "t_ms,reason,ai_frame,ai_kind,ai_captured_ms,capture_to_stop_ms\n");
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    if (inet_pton(AF_INET, trusted_ip, &trusted_addr) != 1)
        return 2;
    udp = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((unsigned short)portnum);
    if (udp == invalid_socket || inet_pton(AF_INET, bind_ip, &addr.sin_addr) != 1 ||
        bind(udp, (struct sockaddr *)&addr, sizeof addr) != 0) {
        fprintf(stderr, "UDP bind failed\n");
        return 1;
    }
#ifdef _WIN32
    DWORD timeout = 100;
#else
    struct timeval timeout = {0, 100000};
#endif
    if (setsockopt(udp, SOL_SOCKET, SO_RCVTIMEO, (const char *)&timeout, sizeof timeout) != 0)
        return 1;
    if (ipc_start() != 0) {
        fprintf(stderr, "IPC busy/unavailable\n");
        return 1;
    }
    if (physical && (devices_open() != 0 || !devices_timing(&wheel_time))) {
        fprintf(stderr, "Hardware/config check failed\n");
        devices_close();
        ipc_close();
        return 1;
    }
#ifdef _WIN32
    HANDLE th[4];
    unsigned(__stdcall * fn[])(void *) = {sensors, motors, control, network};
#else
    pthread_t th[4];
    void *(*fn[])(void *) = {sensors, motors, control, network};
#endif
    int started = 0;
    for (; started < 4; started++) {
#ifdef _WIN32
        th[started] = (HANDLE)_beginthreadex(NULL, 0, fn[started], NULL, 0, NULL);
        if (!th[started])
            break;
#else
        if (pthread_create(&th[started], NULL, fn[started], NULL) != 0)
            break;
#endif
    }
    printf("Pipe robot %s | %s:%ld\n", physical ? "HARDWARE" : "SIM", bind_ip, portnum);
    fflush(stdout);
    while (started == 4 && !interrupted)
        sleep_ms(50);
    stop_all();
    for (int i = 0; i < started; i++) {
#ifdef _WIN32
        WaitForSingleObject(th[i], INFINITE);
        CloseHandle(th[i]);
#else
        pthread_join(th[i], NULL);
#endif
    }
    if (physical)
        devices_close();
    ipc_close();
    close_socket(udp);
    if (control_log)
        fclose(control_log);
    if (stop_log)
        fclose(stop_log);
    return started == 4 ? 0 : 1;
usage:
    fprintf(stderr, "robot [--sim|--hardware bind_IP station_IP port [stop_mm settle_ms]]\n"
                    "robot-hw --check-hardware\n"
                    "settle_ms: pause after the wheel servos are switched off, before driving\n"
                    "env: PIPE_LOG_DIR, PIPE_ROLL_GAIN, PIPE_ROLL_DEADBAND, PIPE_TRIM_MAX, PIPE_PASS_MS, PIPE_AI_CONF\n");
    return 2;
}
