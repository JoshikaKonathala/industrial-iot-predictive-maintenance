/*
 * Vibration anomaly detection - PC SIMULATION
 *
 * Runs the same algorithm planned for the ESP32 firmware (moving average of
 * vibration level + baseline calibration + threshold) on SYNTHETIC data.
 * No hardware is used. Results describe the simulation only.
 *
 * Build:  gcc -O2 -o vibration_sim vibration_sim.c -lm
 * Run:    ./vibration_sim
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define FS_HZ     1000     /* simulated sampling rate (samples/second) */
#define WINDOW    100      /* moving-average length (samples)          */
#define FACTOR    3.0f     /* anomaly if level > baseline * FACTOR     */
#define CALIB_S   5        /* seconds of healthy data for calibration  */
#define HEALTHY_S 5        /* seconds of healthy monitoring            */
#define FAULT_S   5        /* seconds with injected fault              */
#define TRIALS    20

static const double PI = 3.14159265358979323846;

typedef struct {
    float buf[WINDOW];
    int   idx;
    float sum;
} MovAvg;

static float ma_update(MovAvg *m, float x)
{
    m->sum -= m->buf[m->idx];
    m->buf[m->idx] = x;
    m->sum += x;
    m->idx = (m->idx + 1) % WINDOW;
    return m->sum / WINDOW;
}

/* Gaussian noise (Box-Muller) */
static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0);
    double u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

/* Synthetic |acceleration deviation from 1 g| in g */
static float sample_deviation(int faulty, long n)
{
    double t = (double)n / FS_HZ;
    double vib;
    if (!faulty)
        vib = 0.02 * sin(2 * PI * 50 * t) + 0.01 * gauss();
    else
        vib = 0.08 * sin(2 * PI * 50 * t) + 0.04 * sin(2 * PI * 100 * t)
            + 0.02 * gauss();
    return (float)fabs(vib);
}

int main(void)
{
    int    detected = 0, false_alarm_trials = 0;
    double latency_sum_ms = 0.0, latency_max_ms = 0.0;

    printf("Vibration anomaly detection - SIMULATION (synthetic data)\n");
    printf("fs=%d Hz, window=%d samples, factor=%.1f, trials=%d\n\n",
           FS_HZ, WINDOW, FACTOR, TRIALS);
    printf("trial  baseline(g)  false_alarm  fault_detected  latency(ms)\n");

    for (int trial = 0; trial < TRIALS; trial++) {
        srand(1000 + trial);
        MovAvg m = {{0}, 0, 0.0f};
        long   n = 0;

        /* 1) Calibrate baseline on healthy data (skip filter warm-up) */
        double acc = 0.0;
        long   cnt = 0;
        for (int i = 0; i < CALIB_S * FS_HZ; i++) {
            float level = ma_update(&m, sample_deviation(0, n++));
            if (i >= WINDOW) { acc += level; cnt++; }
        }
        float baseline  = (float)(acc / cnt);
        float threshold = baseline * FACTOR;

        /* 2) Monitor healthy machine: any flag is a false alarm */
        int false_alarm = 0;
        for (int i = 0; i < HEALTHY_S * FS_HZ; i++) {
            float level = ma_update(&m, sample_deviation(0, n++));
            if (level > threshold) false_alarm = 1;
        }

        /* 3) Inject fault: measure time to first detection */
        int    found = 0;
        double latency_ms = 0.0;
        for (int i = 0; i < FAULT_S * FS_HZ; i++) {
            float level = ma_update(&m, sample_deviation(1, n++));
            if (!found && level > threshold) {
                found = 1;
                latency_ms = 1000.0 * (i + 1) / FS_HZ;
            }
        }

        if (found) {
            detected++;
            latency_sum_ms += latency_ms;
            if (latency_ms > latency_max_ms) latency_max_ms = latency_ms;
        }
        if (false_alarm) false_alarm_trials++;

        printf("%5d  %11.5f  %11s  %14s  ", trial + 1, baseline,
               false_alarm ? "YES" : "no", found ? "YES" : "NO");
        if (found) printf("%.0f\n", latency_ms); else printf("-\n");
    }

    printf("\nSummary (simulation only)\n");
    printf("  Faults detected : %d / %d\n", detected, TRIALS);
    printf("  Trials with false alarm : %d / %d\n", false_alarm_trials, TRIALS);
    if (detected)
        printf("  Detection latency: mean %.1f ms, max %.0f ms\n",
               latency_sum_ms / detected, latency_max_ms);
    return 0;
}
