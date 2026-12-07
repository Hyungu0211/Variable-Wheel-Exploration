/* Bench tool: drive the wheel servos on the PCA9685 one at a time, to measure each
   continuous-rotation servo before it goes into hardware.env.

   build/servo-test [--dry-run]        uses PCA_BUS (default /dev/i2c-1), PCA_ADDR (default 0x40)

   Commands (one per line):
     us CH N            send an N microsecond pulse on channel CH (0..15) until changed
     run CH N MS        send N us for MS milliseconds, then signal off; prints the real time
     sweep CH A B STEP HOLD_MS
                        step the pulse from A to B, holding each value; watch where it stops
     off [CH]           signal off (no pulse) on CH, or on every channel
     q                  quit (all channels off)
   Every exit path, Ctrl+C included, turns all channels off. Run it with the wheel lifted or
   the servo off the robot: nothing here knows where the mechanical ends are. */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/i2c-dev.h>
#endif

static int fd = -1;
static bool dry;
static volatile sig_atomic_t stop_flag;

static bool send_bytes(const unsigned char *b, size_t n) {
    if (dry) {
        printf("  i2c write:");
        for (size_t i = 0; i < n; i++)
            printf(" %02x", b[i]);
        printf("\n");
        return true;
    }
    return write(fd, b, n) == (ssize_t)n;
}
static bool reg(unsigned char r, unsigned char v) {
    unsigned char b[2] = {r, v};
    return send_bytes(b, 2);
}
static bool off(int ch) { return reg((unsigned char)(0x09 + 4 * ch), 0x10); }
static void all_off(void) {
    for (int ch = 0; ch < 16; ch++)
        off(ch);
}
static bool pulse(int ch, int us) {
    unsigned ticks = (unsigned)lround(us * 4096.0 / 20000.0);
    unsigned char b[5] = {(unsigned char)(0x06 + 4 * ch), 0, 0, (unsigned char)ticks,
                          (unsigned char)(ticks >> 8)};
    return send_bytes(b, 5);
}
static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}
/* Sleep in small slices so Ctrl+C stops a long run or sweep quickly. */
static bool wait_ms(double ms) {
    double end = now_ms() + ms;
    while (!stop_flag) {
        double left = end - now_ms();
        if (left <= 0)
            return true;
        struct timespec t = {0, (long)((left < 5 ? left : 5) * 1e6)};
        nanosleep(&t, NULL);
    }
    return false;
}
static void on_signal(int sig) {
    (void)sig;
    stop_flag = 1;
}
static bool ch_ok(int ch) { return ch >= 0 && ch <= 15; }
static bool us_ok(int us) { return us >= 500 && us <= 2500; }

int main(int argc, char **argv) {
    dry = argc == 2 && !strcmp(argv[1], "--dry-run");
    if (argc > 1 && !dry) {
        fprintf(stderr, "usage: %s [--dry-run]  (env PCA_BUS, PCA_ADDR)\n", argv[0]);
        return 2;
    }
    const char *bus = getenv("PCA_BUS");
    const char *addr_txt = getenv("PCA_ADDR");
    if (!bus || !*bus)
        bus = "/dev/i2c-1";
    long addr = addr_txt && *addr_txt ? strtol(addr_txt, NULL, 0) : 0x40;
    if (addr < 3 || addr > 119) {
        fprintf(stderr, "PCA_ADDR out of range\n");
        return 2;
    }
    if (!dry) {
#ifdef __linux__
        fd = open(bus, O_RDWR);
        if (fd < 0 || ioctl(fd, I2C_SLAVE, addr) < 0) {
            fprintf(stderr, "PCA9685 %s at 0x%02lx: %s\n", bus, addr, strerror(errno));
            return 1;
        }
#else
        fprintf(stderr, "only --dry-run works off Linux\n");
        return 1;
#endif
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    /* Same setup as devices.c: sleep, prescaler 121 (~50 Hz from 25 MHz), wake with
       register auto-increment, then every channel off. */
    if (!reg(0, 0x10) || !reg(0xfe, 121) || !reg(0, 0x20)) {
        fprintf(stderr, "PCA9685 setup failed: %s\n", strerror(errno));
        return 1;
    }
    wait_ms(2);
    all_off();
    printf("PCA9685 %s 0x%02lx ready. 1 tick = %.2f us. Commands: us, run, sweep, off, q\n",
           dry ? "(dry run)" : bus, addr, 20000.0 / 4096);

    char line[128];
    while (!stop_flag) {
        printf("> ");
        fflush(stdout);
        if (!fgets(line, sizeof line, stdin))
            break;
        int ch, a, b, step, hold;
        char cmd[16] = "", extra;
        if (sscanf(line, "%15s", cmd) != 1)
            continue;
        if (!strcmp(cmd, "q") || !strcmp(cmd, "quit"))
            break;
        if (!strcmp(cmd, "us") && sscanf(line, " us %d %d %c", &ch, &a, &extra) == 2) {
            if (!ch_ok(ch) || !us_ok(a)) {
                printf("channel 0..15, pulse 500..2500 us\n");
                continue;
            }
            printf(pulse(ch, a) ? "ch%d = %d us\n" : "write failed\n", ch, a);
        } else if (!strcmp(cmd, "run") && sscanf(line, " run %d %d %d %c", &ch, &a, &b, &extra) == 3) {
            if (!ch_ok(ch) || !us_ok(a) || b < 1 || b > 60000) {
                printf("run CH(0..15) US(500..2500) MS(1..60000)\n");
                continue;
            }
            double t0 = now_ms();
            bool ok = pulse(ch, a);
            bool full = ok && wait_ms(b);
            off(ch);
            printf("ch%d %d us for %.0f ms%s, then off\n", ch, a, now_ms() - t0,
                   !ok ? " (write failed)" : full ? "" : " (interrupted)");
        } else if (!strcmp(cmd, "sweep") &&
                   sscanf(line, " sweep %d %d %d %d %d %c", &ch, &a, &b, &step, &hold, &extra) == 5) {
            if (!ch_ok(ch) || !us_ok(a) || !us_ok(b) || step < 1 || step > 200 || hold < 100 ||
                hold > 10000) {
                printf("sweep CH A B STEP(1..200) HOLD_MS(100..10000), A and B 500..2500\n");
                continue;
            }
            int dir = b >= a ? 1 : -1;
            for (int us = a; dir * (b - us) >= 0 && !stop_flag; us += dir * step) {
                printf("ch%d %d us\n", ch, us);
                fflush(stdout);
                if (!pulse(ch, us) || !wait_ms(hold))
                    break;
            }
            off(ch);
            printf("sweep done, ch%d off\n", ch);
        } else if (!strcmp(cmd, "off")) {
            int n = sscanf(line, " off %d %c", &ch, &extra);
            if (n == 1 && ch_ok(ch)) {
                off(ch);
                printf("ch%d off\n", ch);
            } else if (n <= 0) {
                all_off();
                printf("all off\n");
            } else {
                printf("off [CH 0..15]\n");
            }
        } else {
            printf("commands: us CH N | run CH N MS | sweep CH A B STEP HOLD_MS | off [CH] | q\n");
        }
    }
    all_off();
    printf("\nall channels off\n");
    if (fd >= 0)
        close(fd);
    return 0;
}
