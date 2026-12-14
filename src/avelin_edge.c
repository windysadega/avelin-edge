/*
 * Avelin Edge — real-time edge sensing for QNX SDP 8.0
 *
 * A safety-oriented sensor-fusion monitor written in portable POSIX C.
 * It is designed for the QNX Neutrino RTOS (QNX SDP 8.0): fixed-priority
 * preemptive threads (SCHED_FIFO), a periodic sampling timer, a lock-free
 * single-producer/single-consumer ring buffer, EWMA sensor fusion and a
 * z-score anomaly detector with a watchdog that reports missed deadlines.
 *
 * The same source builds and runs on a Linux host for development and CI
 * (host simulation of the sensor feed). On QNX (__QNX__) it additionally
 * creates a Neutrino channel and uses a QNX pulse timer for sampling.
 *
 * Category: Robotics & Medical — timing, safety and reliability critical.
 */
#define _POSIX_C_SOURCE 200809L
#define _USE_MATH_DEFINES
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <unistd.h>

#ifdef __QNX__
#include <sys/neutrino.h>   /* ChannelCreate, MsgReceivePulse */
#include <sys/siginfo.h>    /* struct sigevent, SIGEV_PULSE_INIT */
#endif

#define SAMPLE_PERIOD_MS   10      /* 100 Hz sampling loop          */
#define RING_SIZE          256     /* power of two                  */
#define RUN_SECONDS_DEFAULT 8
#define Z_THRESHOLD        3.5     /* anomaly z-score threshold     */
#define EWMA_ALPHA         0.15

typedef struct {
    uint64_t seq;
    int64_t  t_ns;        /* monotonic timestamp of the sample   */
    double   accel;       /* m/s^2  (simulated IMU)              */
    double   gyro;        /* deg/s  (simulated IMU)              */
    double   temp;        /* deg C  (simulated thermal sensor)   */
} sample_t;

/* ---- lock-free SPSC ring buffer ------------------------------------ */
typedef struct {
    sample_t        buf[RING_SIZE];
    atomic_uint     head;   /* producer index */
    atomic_uint     tail;   /* consumer index */
    atomic_uint     dropped;
} ring_t;

static int ring_push(ring_t *r, const sample_t *s)
{
    unsigned h = atomic_load_explicit(&r->head, memory_order_relaxed);
    unsigned t = atomic_load_explicit(&r->tail, memory_order_acquire);
    if (h - t >= RING_SIZE) { atomic_fetch_add(&r->dropped, 1); return -1; }
    r->buf[h & (RING_SIZE - 1)] = *s;
    atomic_store_explicit(&r->head, h + 1, memory_order_release);
    return 0;
}

static int ring_pop(ring_t *r, sample_t *out)
{
    unsigned t = atomic_load_explicit(&r->tail, memory_order_relaxed);
    unsigned h = atomic_load_explicit(&r->head, memory_order_acquire);
    if (h == t) return -1;
    *out = r->buf[t & (RING_SIZE - 1)];
    atomic_store_explicit(&r->tail, t + 1, memory_order_release);
    return 0;
}

/* ---- shared state --------------------------------------------------- */
static ring_t        g_ring;
static atomic_int    g_running = 1;
static atomic_ullong g_produced = 0, g_consumed = 0;
static atomic_ullong g_anomalies = 0, g_deadline_misses = 0;
static atomic_llong  g_max_jitter_ns = 0;

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void sleep_until_ns(int64_t target)
{
    struct timespec ts = { target / 1000000000LL, target % 1000000000LL };
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) != 0)
        ;
}

/* Simulated sensor feed: smooth motion + noise + injected faults.
 * On real hardware this is replaced by the IMU/thermal driver reads;
 * the timing, fusion and detection pipeline stays identical.        */
static void read_sensors(uint64_t seq, sample_t *s)
{
    double t = (double)seq * SAMPLE_PERIOD_MS / 1000.0;
    s->seq   = seq;
    s->accel = 9.81 + 0.40 * sin(2.0 * M_PI * 0.5 * t)
                    + 0.05 * sin(2.0 * M_PI * 7.0 * t);
    s->gyro  = 12.0 * sin(2.0 * M_PI * 0.25 * t)
                    + 0.8 * sin(2.0 * M_PI * 3.0 * t);
    s->temp  = 36.5 + 0.02 * t;
    /* Injected faults so the detector has something real to catch: */
    if (seq == 300) s->accel += 6.0;          /* impact spike        */
    if (seq >= 520 && seq < 545) s->gyro += 45.0; /* gyro runaway    */
    if (seq == 650) s->temp += 8.0;           /* thermal spike       */
}

/* ---- sampler thread: highest priority, periodic -------------------- */
static void *sampler_thread(void *arg)
{
    (void)arg;
#ifdef __QNX__
    /* QNX-native periodic pulse timer on a Neutrino channel. */
    int chid = ChannelCreate(0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, chid, SIGEV_PULSE_PRIO_INHERIT, 1, 0);
    timer_t timer;
    timer_create(CLOCK_MONOTONIC, &ev, &timer);
    struct itimerspec its = { {0, SAMPLE_PERIOD_MS * 1000000L},
                              {0, SAMPLE_PERIOD_MS * 1000000L} };
    timer_settime(timer, 0, &its, NULL);
    printf("[avelin] QNX pulse timer armed: %d ms period (chid=%d)\n",
           SAMPLE_PERIOD_MS, chid);
#endif
    int64_t period = (int64_t)SAMPLE_PERIOD_MS * 1000000LL;
    int64_t next = now_ns() + period;
    uint64_t seq = 0;
    while (atomic_load(&g_running)) {
#ifdef __QNX__
        struct _pulse pulse;
        MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL);
#else
        sleep_until_ns(next);
#endif
        int64_t woke = now_ns();
        int64_t jitter = woke - next; if (jitter < 0) jitter = -jitter;
        long long prev = atomic_load(&g_max_jitter_ns);
        if (jitter > prev) atomic_store(&g_max_jitter_ns, jitter);
        if (jitter > period) atomic_fetch_add(&g_deadline_misses, 1);

        sample_t s; read_sensors(seq, &s); s.t_ns = woke;
        ring_push(&g_ring, &s);
        atomic_fetch_add(&g_produced, 1);
        seq++;
        next += period;
        if (next < woke) next = woke + period;  /* resync after a stall */
    }
    return NULL;
}

/* ---- fusion + anomaly thread: medium priority ---------------------- */
typedef struct { double mean, var; uint64_t n; } ewma_t;
static double ewma_update(ewma_t *e, double x)
{
    if (e->n == 0) { e->mean = x; e->var = 0.0; e->n = 1; return 0.0; }
    double d = x - e->mean;
    double sd = sqrt(e->var);
    double z = sd > 1e-9 ? fabs(d) / sd : 0.0;   /* score before absorbing x */
    e->mean += EWMA_ALPHA * d;
    e->var = (1.0 - EWMA_ALPHA) * (e->var + EWMA_ALPHA * d * d);
    e->n++;
    return z;
}

static void *fusion_thread(void *arg)
{
    (void)arg;
    ewma_t ea = {0}, eg = {0}, et = {0};
    sample_t s;
    while (1) {
        if (ring_pop(&g_ring, &s) != 0) {
            if (!atomic_load(&g_running)) break;
            struct timespec ts={0,200000}; nanosleep(&ts,NULL); continue;
        }
        double za = ewma_update(&ea, s.accel);
        double zg = ewma_update(&eg, s.gyro);
        double zt = ewma_update(&et, s.temp);
        atomic_fetch_add(&g_consumed, 1);
        if (s.seq > 50 && (za > Z_THRESHOLD || zg > Z_THRESHOLD || zt > Z_THRESHOLD)) {
            atomic_fetch_add(&g_anomalies, 1);
            printf("[ALERT] seq=%llu t=%.2fs accel=%.2f (z=%.1f) gyro=%.1f (z=%.1f) temp=%.1f (z=%.1f)\n",
                   (unsigned long long)s.seq, s.seq * SAMPLE_PERIOD_MS / 1000.0,
                   s.accel, za, s.gyro, zg, s.temp, zt);
            fflush(stdout);
        }
        if (s.seq % 100 == 0)
            printf("[avelin] seq=%llu fused accel=%.3f gyro=%.2f temp=%.2f anomalies=%llu\n",
                   (unsigned long long)s.seq, ea.mean, eg.mean, et.mean,
                   (unsigned long long)atomic_load(&g_anomalies)), fflush(stdout);
    }
    return NULL;
}

static void set_priority(pthread_t th, int prio, const char *name)
{
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(th, SCHED_FIFO, &sp);
    printf("[avelin] thread %-8s SCHED_FIFO prio=%d -> %s\n", name, prio,
           rc == 0 ? "ok" : "not permitted on this host (normal on unprivileged Linux; granted on QNX)");
}

int main(int argc, char **argv)
{
    int seconds = argc > 1 ? atoi(argv[1]) : RUN_SECONDS_DEFAULT;
    if (seconds < 1) seconds = RUN_SECONDS_DEFAULT;
#ifdef __QNX__
    printf("Avelin Edge — QNX SDP 8.0 target build (__QNX__)\n");
#else
    printf("Avelin Edge — host simulation build (same source, qcc for QNX SDP 8.0)\n");
#endif
    printf("[avelin] sampling %d Hz for %d s, ring=%d, z-threshold=%.1f\n",
           1000 / SAMPLE_PERIOD_MS, seconds, RING_SIZE, Z_THRESHOLD);

    pthread_t sampler, fusion;
    pthread_create(&fusion,  NULL, fusion_thread,  NULL);
    pthread_create(&sampler, NULL, sampler_thread, NULL);
    set_priority(sampler, 30, "sampler");   /* QNX prio range 1..255 */
    set_priority(fusion,  20, "fusion");

    struct timespec run = { seconds, 0 };
    nanosleep(&run, NULL);
    atomic_store(&g_running, 0);
    pthread_join(sampler, NULL);
    pthread_join(fusion, NULL);

    printf("\n=== Avelin Edge run summary ===\n");
    printf("produced        : %llu samples\n", (unsigned long long)atomic_load(&g_produced));
    printf("consumed        : %llu samples\n", (unsigned long long)atomic_load(&g_consumed));
    printf("dropped (ring)  : %u\n", atomic_load(&g_ring.dropped));
    printf("anomalies caught: %llu\n", (unsigned long long)atomic_load(&g_anomalies));
    printf("deadline misses : %llu\n", (unsigned long long)atomic_load(&g_deadline_misses));
    printf("max jitter      : %.3f ms (period %d ms)\n",
           atomic_load(&g_max_jitter_ns) / 1e6, SAMPLE_PERIOD_MS);
    printf("result          : %s\n",
           atomic_load(&g_anomalies) > 0 && atomic_load(&g_ring.dropped) == 0
               ? "PASS — faults detected, no samples lost" : "CHECK");
    return 0;
}
