/*
 * IR through the Linux LIRC interface (/dev/lirc*), harmony-ng-linux's IR backend (build.sh passes
 * it to core's compile_all.sh host as IR_SRC) in place of the Hub's ir_i2s.c: the same API
 * (core's payload/source/ir_i2s.h), for a Raspberry Pi or any Linux host whose kernel drives the IR
 * hardware, e.g. an IR LED through pwm-ir-tx or gpio-ir-tx and a demodulating receiver
 * (TSOP/VS1838) through gpio-ir.
 *
 * Devices: HARMONY_LIRC_TX names the transmitters, comma separated, in the order of the port mask
 * bits (bit 0 the first, the "blaster"); HARMONY_LIRC_RX names the receiver. Without them every
 * /dev/lirc0../dev/lirc15 is asked for its features (LIRC_GET_FEATURES): those that can send pulses
 * transmit, in name order, and the first one that can record mode2 receives.
 *
 * Transmit: a blob part becomes pulse/space durations in microseconds, written with one write() per
 * device (LIRC_MODE_PULSE). The kernel returns from write() once the pulses are on air, so a queued
 * part is sent at once, then its trailing space is slept: ir_i2s_tx_queue() returns when the part
 * (with its own timing) is over and ir_i2s_tx_drain() has nothing left to wait for. A port mask that
 * selects no existing device sends on the first one (a code learned for jack 2 still goes out on a
 * host with one emitter). Carrier and duty cycle are set with LIRC_SET_SEND_CARRIER and
 * LIRC_SET_SEND_DUTY_CYCLE where the driver has them.
 *
 * Receive: the receiver gives mode2 values (pulse and space durations; a demodulating receiver
 * reports no carrier, so learned codes say 38 kHz unless the driver reports LIRC_MODE2_FREQUENCY).
 * The receiver thread, the learn (ir_i2s_capture) and the capture mode behave as in ir_i2s.c: a press
 * ends after IR_RX_QUIET_US without light (IR_RX_LEARN_QUIET_US for a learn), what is read during
 * a send and IR_RX_TX_GUARD_MS after it is dropped (the receiver sees our own emitter), and the
 * same frames are kept and written as the same raw string (F<carrier>P<us>S<us>...).
 *
 * LIRC ioctls a device does not have (ENOTTY: a FIFO in the tests, or a driver without a duty
 * cycle) are skipped, so the tests drive this file through FIFOs (tests/test_ir_lirc.c).
 */
#include "ir_i2s.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/lirc.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include "mono_cond.h"

#define LIRC_LOCK_FILE "/tmp/harmony_lirc.lock"
#define LIRC_MAX_TX 3              /* the three port mask bits */
#define LIRC_SCAN_MAX 16           /* /dev/lirc0 .. /dev/lirc15 */
#define LIRC_PATH_LEN 128
/* Values per write(): the kernel takes up to 1024 (LIRCBUF_SIZE); an odd count ends on a pulse */
#define LIRC_WRITE_MAX 511
/* The kernel refuses a single duration over 500 ms (IR_MAX_DURATION): a longer space is slept */
#define LIRC_MAX_DURATION_US 500000u
/* As ir_i2s.c: a send stays below 9.5 s of air time */
#define IR_MAX_AIR_US 9500000ULL

/* Receive, as ir_i2s.c */
#define IR_RX_FRAME_GAP_US   20000u   /* a space this long ends a frame */
#define IR_RX_DEFAULT_GAP_US 40000u   /* trailing space when the next frame was not seen */
#define IR_RX_MAX_GAP_US     100000u
#define IR_RX_RECORD_US      400000u  /* recorded after the first light */
#define IR_RX_QUIET_US       150000u  /* a press ends after this long without light */
#define IR_RX_MAX_TIMINGS    600u
#define IR_RX_LEARN_QUIET_US    200000u
#define IR_RX_LEARN_RECORD_US   2000000u
#define IR_RX_LEARN_MAX_TIMINGS 2046u
#define IR_RX_TX_GUARD_MS    100
#define IR_RX_POLL_MS        20
#define IR_RX_REOPEN_MS      5000
#ifndef IR_LEARN_GRACE_MS
#define IR_LEARN_GRACE_MS 5000
#endif
#define IR_LEARN_BUF_LEN 16384

static long long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static long long now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

/* Sleeps until the CLOCK_MONOTONIC time t_us */
static void sleep_until_us(long long t_us) {
    struct timespec ts = { (time_t)(t_us / 1000000LL), (long)(t_us % 1000000LL) * 1000L };
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {}
}

/* ---- Devices ---- */

static pthread_mutex_t s_dev_lock = PTHREAD_MUTEX_INITIALIZER;
static char s_tx_paths[LIRC_MAX_TX][LIRC_PATH_LEN];
static int s_tx_count_dev = 0;
static char s_rx_path[LIRC_PATH_LEN];
static int s_scanned = 0;

/* Splits HARMONY_LIRC_TX, or asks /dev/lirc* for their features. s_dev_lock held. A scan that found
 * no transmitter is done again at the next send (the driver may load after the daemon starts). */
static void lirc_scan_locked(void) {
    if (s_scanned && s_tx_count_dev > 0) return;
    s_tx_count_dev = 0;
    s_rx_path[0] = '\0';
    const char *tx_env = getenv("HARMONY_LIRC_TX");
    const char *rx_env = getenv("HARMONY_LIRC_RX");
    if (tx_env && tx_env[0]) {
        const char *p = tx_env;
        while (*p && s_tx_count_dev < LIRC_MAX_TX) {
            size_t len = strcspn(p, ",");
            if (len > 0 && len < LIRC_PATH_LEN) {
                memcpy(s_tx_paths[s_tx_count_dev], p, len);
                s_tx_paths[s_tx_count_dev][len] = '\0';
                s_tx_count_dev++;
            }
            p += len;
            if (*p == ',') p++;
        }
    }
    if (rx_env && rx_env[0]) snprintf(s_rx_path, sizeof(s_rx_path), "%s", rx_env);
    if (!(tx_env && tx_env[0]) || !(rx_env && rx_env[0])) {
        for (int i = 0; i < LIRC_SCAN_MAX; i++) {
            char path[32];
            snprintf(path, sizeof(path), "/dev/lirc%d", i);
            int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) continue;
            uint32_t features = 0;
            if (ioctl(fd, LIRC_GET_FEATURES, &features) == 0) {
                if (!(tx_env && tx_env[0]) && (features & LIRC_CAN_SEND_PULSE) &&
                    s_tx_count_dev < LIRC_MAX_TX) {
                    snprintf(s_tx_paths[s_tx_count_dev++], LIRC_PATH_LEN, "%s", path);
                }
                if (!(rx_env && rx_env[0]) && !s_rx_path[0] && (features & LIRC_CAN_REC_MODE2)) {
                    snprintf(s_rx_path, sizeof(s_rx_path), "%s", path);
                }
            }
            close(fd);
        }
    }
    s_scanned = 1;
}

/* The receiver's path into buf; 0, or -1 when there is none */
static int lirc_rx_path(char *buf, size_t len) {
    pthread_mutex_lock(&s_dev_lock);
    lirc_scan_locked();
    int rc = s_rx_path[0] ? 0 : -1;
    if (rc == 0) snprintf(buf, len, "%s", s_rx_path);
    pthread_mutex_unlock(&s_dev_lock);
    return rc;
}

/* ---- Transmit ---- */

struct ir_i2s_part {
    uint32_t carrier_hz;
    uint8_t duty;
    uint32_t lead_us;     /* space before the first pulse */
    uint32_t trail_us;    /* space after the last pulse */
    uint32_t *v;          /* pulse, space, ..., pulse (odd count) */
    size_t n;
};

struct ir_i2s_tx {
    int lock_fd;
    int fds[LIRC_MAX_TX];
    int nfds;
    uint32_t cur_carrier;
    uint8_t cur_duty;
    int set_valid;
};

static int s_tx_init_done = 0;

int ir_i2s_init(void) {
    pthread_mutex_lock(&s_dev_lock);
    s_scanned = 0;
    lirc_scan_locked();
    int n = s_tx_count_dev;
    if (!s_tx_init_done) {
        if (n > 0) {
            fprintf(stderr, "[+] IR (LIRC): %d transmitter%s (%s%s%s%s%s), receiver %s\n", n, n == 1 ? "" : "s",
                    s_tx_paths[0], n > 1 ? ", " : "", n > 1 ? s_tx_paths[1] : "",
                    n > 2 ? ", " : "", n > 2 ? s_tx_paths[2] : "", s_rx_path[0] ? s_rx_path : "none");
        } else {
            fprintf(stderr, "[!] IR (LIRC): no transmitter found (no /dev/lirc device that can send; "
                            "set HARMONY_LIRC_TX), receiver %s\n", s_rx_path[0] ? s_rx_path : "none");
        }
        s_tx_init_done = 1;
    }
    pthread_mutex_unlock(&s_dev_lock);
    return n > 0 ? 0 : -1;
}

void ir_i2s_shutdown(void) {
    /* nothing stays open between sends */
}

static int lirc_lock_acquire(void) {
    int lfd = open(LIRC_LOCK_FILE, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (lfd < 0) return -1;
    for (int i = 0; i < 50; i++) {
        if (flock(lfd, LOCK_EX | LOCK_NB) == 0) return lfd;
        usleep(100000);
    }
    close(lfd);
    return -1;
}

static void lirc_lock_release(int lfd) {
    if (lfd >= 0) {
        flock(lfd, LOCK_UN);
        close(lfd);
    }
}

/* Builds a part from BE16-style duration words (bit 15 a mark, bits 0..14 microseconds): spaces
 * before the first mark and after the last become lead_us and trail_us, words of one kind in a row
 * are joined. Returns 0, -1 (no mark), -2 (memory), -E2BIG (over IR_MAX_AIR_US). */
static int lirc_build_words(uint32_t carrier_hz, uint8_t duty, const uint16_t *words, size_t num_words,
                            ir_i2s_part_t **out) {
    if (!words || num_words == 0 || !out) return -1;
    *out = NULL;
    if (carrier_hz == 0) carrier_hz = 38000;
    if (duty < 1) duty = 1;
    if (duty > 50) duty = 50;
    ir_i2s_part_t *p = (ir_i2s_part_t *)calloc(1, sizeof(*p));
    if (!p) return -2;
    p->v = (uint32_t *)malloc(num_words * sizeof(uint32_t));
    if (!p->v) {
        free(p);
        return -2;
    }
    p->carrier_hz = carrier_hz;
    p->duty = duty;
    unsigned long long air = 0;
    uint32_t pending_space = 0;
    int last_mark = -1;   /* the kind of p->v[p->n - 1]: 1 mark, 0 space */
    for (size_t i = 0; i < num_words; i++) {
        uint32_t us = words[i] & 0x7FFF;
        int mark = (words[i] & 0x8000) != 0;
        air += us;
        if (us == 0) continue;
        if (!mark) {
            if (p->n == 0) p->lead_us += us;
            else pending_space += us;
            continue;
        }
        if (pending_space) {
            p->v[p->n++] = pending_space;
            pending_space = 0;
            last_mark = 0;
        }
        if (last_mark == 1) p->v[p->n - 1] += us;
        else {
            p->v[p->n++] = us;
            last_mark = 1;
        }
    }
    p->trail_us = pending_space;
    if (p->n == 0) {
        ir_i2s_part_free(p);
        return -1;
    }
    if (air > IR_MAX_AIR_US) {
        ir_i2s_part_free(p);
        return -E2BIG;
    }
    *out = p;
    return 0;
}

void ir_i2s_part_free(ir_i2s_part_t *p) {
    if (!p) return;
    free(p->v);
    free(p);
}

/* As ir_i2s.c: one timing sequence of a blob (the word count at loc, then the words), with the
 * header's lead-in. Not chained (a single send): a sequence that ends on a mark gets 45 ms of
 * silence. Chained (a frame of a held key): the lead-in is taken out of the last space, so the frame
 * lasts as long as the sequence itself. */
static int lirc_build_blob_sequence(const uint8_t *blob, size_t blob_len, uint16_t loc, int chained,
                                    ir_i2s_part_t **out) {
    uint32_t period_ns = ((uint32_t)blob[1] << 24) | ((uint32_t)blob[2] << 16) |
                         ((uint32_t)blob[3] << 8) | (uint32_t)blob[4];
    uint8_t duty = blob[5];
    uint16_t pre_silence_us = ((uint16_t)blob[6] << 8) | (uint16_t)blob[7];
    if ((size_t)loc + 2 > blob_len) return -2;
    uint16_t word_count = ((uint16_t)blob[loc] << 8) | (uint16_t)blob[loc + 1];
    size_t words_offset = loc + 2;
    if (words_offset >= blob_len) return -2;
    size_t actual_words = (blob_len - words_offset) / 2;
    if (word_count > 0 && word_count < actual_words) actual_words = word_count;
    if (actual_words == 0) return -2;

    uint32_t carrier_hz = period_ns ? (1000000000U / period_ns) : 38000;
    if (duty < 1 || duty > 50) duty = 50;

    uint16_t *words = (uint16_t *)malloc((actual_words + 3) * sizeof(uint16_t));
    if (!words) return -3;
    size_t w_idx = 0;
    if (pre_silence_us > 0) words[w_idx++] = (pre_silence_us & 0x7FFF);
    for (size_t i = 0; i < actual_words; i++) {
        size_t off = words_offset + (i * 2);
        words[w_idx++] = ((uint16_t)blob[off] << 8) | (uint16_t)blob[off + 1];
    }
    if (!chained && w_idx > 0 && (words[w_idx - 1] & 0x8000)) {
        words[w_idx++] = (45000 & 0x7FFF);
    }
    if (chained) {
        uint32_t cut_us = pre_silence_us;
        while (cut_us > 0 && w_idx > 1 && !(words[w_idx - 1] & 0x8000)) {
            uint16_t us = words[w_idx - 1] & 0x7FFF;
            if (us > cut_us) {
                words[w_idx - 1] = (uint16_t)(us - cut_us);
                cut_us = 0;
            } else {
                cut_us -= us;
                w_idx--;
            }
        }
    }
    int rc = lirc_build_words(carrier_hz, duty, words, w_idx, out);
    free(words);
    return rc == -1 ? -2 : rc;   /* no mark: no sequence to send */
}

static uint16_t ir_blob_start_loc(const uint8_t *blob, size_t blob_len) {
    uint16_t start_loc = ((uint16_t)blob[10] << 8) | (uint16_t)blob[11];
    if (start_loc < 16 || (size_t)start_loc + 2 > blob_len) start_loc = 16;
    return start_loc;
}

static int ir_blob_part_loc(const uint8_t *blob, size_t blob_len, int part, uint16_t *loc_out) {
    if (!blob || blob_len < 16 || !loc_out) return -1;
    uint16_t loc = ir_blob_start_loc(blob, blob_len);
    if (part == IR_BLOB_REPEAT) {
        uint16_t repeat_loc = ((uint16_t)blob[12] << 8) | (uint16_t)blob[13];
        if (repeat_loc >= 16 && (size_t)repeat_loc + 4 <= blob_len &&
            (blob[repeat_loc] || blob[repeat_loc + 1])) {
            loc = repeat_loc;
        }
    } else if (part == IR_BLOB_FINISH) {
        uint16_t finish_loc = ((uint16_t)blob[14] << 8) | (uint16_t)blob[15];
        if (finish_loc < 16 || (size_t)finish_loc + 4 > blob_len ||
            (!blob[finish_loc] && !blob[finish_loc + 1])) return -ENOENT;
        loc = finish_loc;
    } else if (part != IR_BLOB_START) {
        return -1;
    }
    *loc_out = loc;
    return 0;
}

int ir_i2s_part_encode(const uint8_t *blob, size_t blob_len, int part, ir_i2s_part_t **out) {
    if (!out) return -1;
    *out = NULL;
    uint16_t loc = 0;
    int rc = ir_blob_part_loc(blob, blob_len, part, &loc);
    if (rc != 0) return rc;
    return lirc_build_blob_sequence(blob, blob_len, loc, 1, out);
}

/* the receiver drops what it reads during a send (defined with the receive code) */
static void ir_rx_tx_begin(void);
static void ir_rx_tx_end(void);

int ir_i2s_tx_begin(ir_i2s_tx_t **out, uint8_t port_mask) {
    if (!out) return -1;
    *out = NULL;
    char paths[LIRC_MAX_TX][LIRC_PATH_LEN];
    int n;
    pthread_mutex_lock(&s_dev_lock);
    lirc_scan_locked();
    n = s_tx_count_dev;
    memcpy(paths, s_tx_paths, sizeof(paths));
    pthread_mutex_unlock(&s_dev_lock);
    if (n == 0) return -3;

    int lock_fd = lirc_lock_acquire();
    if (lock_fd < 0) return -EBUSY;
    ir_i2s_tx_t *tx = (ir_i2s_tx_t *)calloc(1, sizeof(*tx));
    if (!tx) {
        lirc_lock_release(lock_fd);
        return -2;
    }
    tx->lock_fd = lock_fd;
    uint8_t sel = port_mask & 0x07;
    for (int i = 0; i < n; i++) {
        if (sel && !(sel & (1u << i))) continue;
        int fd = open(paths[i], O_WRONLY | O_CLOEXEC);
        if (fd < 0) {
            fprintf(stderr, "[!] IR (LIRC): cannot open %s: %s\n", paths[i], strerror(errno));
            continue;
        }
        tx->fds[tx->nfds++] = fd;
    }
    if (tx->nfds == 0 && sel) {
        /* the mask names no device this host has: the first one sends */
        int fd = open(paths[0], O_WRONLY | O_CLOEXEC);
        if (fd >= 0) tx->fds[tx->nfds++] = fd;
        else fprintf(stderr, "[!] IR (LIRC): cannot open %s: %s\n", paths[0], strerror(errno));
    }
    if (tx->nfds == 0) {
        lirc_lock_release(lock_fd);
        free(tx);
        return -3;
    }
    ir_rx_tx_begin();
    *out = tx;
    return 0;
}

/* LIRC_SET_SEND_* on every device; a device without them (ENOTTY, EINVAL) sends anyway */
static void lirc_tx_set(ir_i2s_tx_t *tx, uint32_t carrier, uint8_t duty) {
    if (tx->set_valid && tx->cur_carrier == carrier && tx->cur_duty == duty) return;
    for (int i = 0; i < tx->nfds; i++) {
        uint32_t c = carrier, d = duty;
        if (ioctl(tx->fds[i], LIRC_SET_SEND_CARRIER, &c) < 0 && errno != ENOTTY) {
            fprintf(stderr, "[!] IR (LIRC): carrier %u Hz not set: %s\n", carrier, strerror(errno));
        }
        if (ioctl(tx->fds[i], LIRC_SET_SEND_DUTY_CYCLE, &d) < 0 && errno != ENOTTY && errno != EINVAL) {
            fprintf(stderr, "[!] IR (LIRC): duty cycle %u%% not set: %s\n", duty, strerror(errno));
        }
    }
    tx->cur_carrier = carrier;
    tx->cur_duty = duty;
    tx->set_valid = 1;
}

/* Writes pulse..pulse runs of at most LIRC_WRITE_MAX values; a space between two runs, and a space
 * over LIRC_MAX_DURATION_US, is slept. Returns 0 or -errno. */
static int lirc_write_values(int fd, const uint32_t *v, size_t n) {
    uint32_t chunk[LIRC_WRITE_MAX];
    size_t i = 0;
    while (i < n) {
        size_t c = 0;
        /* v[i] is a pulse; take values while they fit, end on a pulse */
        while (i + c < n && c < LIRC_WRITE_MAX) {
            uint32_t d = v[i + c];
            int is_space = (c % 2) == 1;
            if (is_space && d > LIRC_MAX_DURATION_US) break;
            chunk[c] = d > LIRC_MAX_DURATION_US ? LIRC_MAX_DURATION_US : d;
            c++;
        }
        if (c % 2 == 0) c--;   /* end on a pulse */
        size_t bytes = c * sizeof(uint32_t);
        ssize_t w;
        do {
            w = write(fd, chunk, bytes);
        } while (w < 0 && errno == EINTR);
        if (w < 0) return -errno;
        if ((size_t)w != bytes) return -EIO;
        i += c;
        if (i < n) {   /* the space before the next run */
            sleep_until_us(now_us() + v[i]);
            i++;
        }
    }
    return 0;
}

typedef struct {
    int fd;
    const ir_i2s_part_t *p;
    int rc;
} lirc_send_job_t;

static void *lirc_send_thread(void *arg) {
    lirc_send_job_t *j = (lirc_send_job_t *)arg;
    j->rc = lirc_write_values(j->fd, j->p->v, j->p->n);
    return NULL;
}

uint32_t ir_i2s_part_air_us(const ir_i2s_part_t *p) {
    if (!p) return 0;
    uint64_t us = (uint64_t)p->lead_us + p->trail_us;
    for (size_t i = 0; i < p->n; i++) us += p->v[i];
    return us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
}

/* When this thread's last part started on air (its first pulse written), for GET /api/latency */
static _Thread_local uint64_t s_last_start_ms;

uint64_t ir_i2s_last_start_ms(void) {
    return s_last_start_ms;
}

/* The Hub Pro 2400's IR port controller: a Linux system has none, its LIRC emitters send directly */
void ir_i2s_set_port_controller(int required) {
    (void)required;
}

int ir_i2s_tx_queue(ir_i2s_tx_t *tx, const ir_i2s_part_t *p) {
    if (!tx || !p) return -1;
    lirc_tx_set(tx, p->carrier_hz, p->duty);
    if (p->lead_us) sleep_until_us(now_us() + p->lead_us);
    s_last_start_ms = now_us() / 1000u;

    int rc = 0;
    if (tx->nfds == 1) {
        rc = lirc_write_values(tx->fds[0], p->v, p->n);
    } else {
        /* every emitter at the same time */
        lirc_send_job_t jobs[LIRC_MAX_TX];
        pthread_t th[LIRC_MAX_TX];
        int started[LIRC_MAX_TX] = {0};
        for (int i = 0; i < tx->nfds; i++) {
            jobs[i].fd = tx->fds[i];
            jobs[i].p = p;
            jobs[i].rc = 0;
            started[i] = pthread_create(&th[i], NULL, lirc_send_thread, &jobs[i]) == 0;
            if (!started[i]) lirc_send_thread(&jobs[i]);
        }
        for (int i = 0; i < tx->nfds; i++) {
            if (started[i]) pthread_join(th[i], NULL);
            if (jobs[i].rc != 0 && rc == 0) rc = jobs[i].rc;
        }
    }
    if (rc != 0) {
        fprintf(stderr, "[!] IR (LIRC): send failed: %s\n", strerror(-rc));
        return -5;
    }
    if (p->trail_us) sleep_until_us(now_us() + p->trail_us);
    return 0;
}

int ir_i2s_tx_drain(ir_i2s_tx_t *tx) {
    (void)tx;   /* ir_i2s_tx_queue() returns once the part is over */
    return 0;
}

void ir_i2s_tx_end(ir_i2s_tx_t *tx) {
    if (!tx) return;
    for (int i = 0; i < tx->nfds; i++) close(tx->fds[i]);
    ir_rx_tx_end();
    lirc_lock_release(tx->lock_fd);
    free(tx);
}

static int lirc_blast_part(const ir_i2s_part_t *p, uint8_t port_mask) {
    ir_i2s_tx_t *tx = NULL;
    int rc = ir_i2s_tx_begin(&tx, port_mask);
    if (rc != 0) return rc;
    rc = ir_i2s_tx_queue(tx, p);
    ir_i2s_tx_end(tx);
    return rc;
}

int ir_i2s_blast_words(uint32_t carrier_hz, uint8_t duty, const uint16_t *words, size_t num_words,
                       uint8_t port_mask) {
    ir_i2s_part_t *p = NULL;
    int rc = lirc_build_words(carrier_hz, duty, words, num_words, &p);
    if (rc != 0) return rc;
    rc = lirc_blast_part(p, port_mask);
    ir_i2s_part_free(p);
    return rc;
}

int ir_i2s_blast_blob(const uint8_t *blob, size_t blob_len, uint8_t port_mask) {
    if (!blob || blob_len < 16) return -1;
    ir_i2s_part_t *p = NULL;
    int rc = lirc_build_blob_sequence(blob, blob_len, ir_blob_start_loc(blob, blob_len), 0, &p);
    if (rc != 0) return rc;
    rc = lirc_blast_part(p, port_mask);
    ir_i2s_part_free(p);
    return rc;
}

int ir_i2s_blast_blob_part(const uint8_t *blob, size_t blob_len, int part, uint8_t port_mask) {
    uint16_t loc = 0;
    int rc = ir_blob_part_loc(blob, blob_len, part, &loc);
    if (rc != 0) return rc;
    ir_i2s_part_t *p = NULL;
    rc = lirc_build_blob_sequence(blob, blob_len, loc, 1, &p);
    if (rc != 0) return rc;
    rc = lirc_blast_part(p, port_mask);
    ir_i2s_part_free(p);
    return rc;
}

/* ---- Receive: decoding a recorded press ---- */

/* The raw /dev/i2s decoders are the Hub's: a LIRC receiver gives durations, not samples */
int ir_i2s_decode_capture(const uint8_t *raw_buf, size_t raw_len, char *out, size_t outlen) {
    return ir_i2s_decode_capture_ex(raw_buf, raw_len, out, outlen, NULL);
}

int ir_i2s_decode_capture_ex(const uint8_t *raw_buf, size_t raw_len, char *out, size_t outlen,
                             uint32_t *measured_hz) {
    (void)raw_buf;
    (void)raw_len;
    if (measured_hz) *measured_hz = 0;
    if (out && outlen) snprintf(out, outlen, "Raw I2S captures are not decoded by the LIRC backend");
    return -1;
}

int ir_i2s_decode_capture_press(const uint8_t *raw_buf, size_t raw_len, char *out, size_t outlen,
                                uint32_t *measured_hz) {
    return ir_i2s_decode_capture_ex(raw_buf, raw_len, out, outlen, measured_hz);
}

/* t: n durations in microseconds, mark, space, ..., starting with a mark. limit_cut: the recording
 * ended at a limit, not after quiet (its last frame may be cut). whole 0: one frame (the capture
 * mode's events), whole 1: every frame of the press (the learn). The frames kept and the string
 * are those of ir_i2s.c's ir_rx_decode(). Returns 0, -5 (no mark), -6 (too few marks), -1 (out too
 * small). */
static int lirc_decode(const uint32_t *t, size_t n, int limit_cut, uint32_t carrier_hz, char *out,
                       size_t outlen, int whole) {
    if (!out || outlen < 32) return -1;
    out[0] = '\0';
    if (n % 2 == 0 && n > 0) n--;   /* a space whose mark never ended */
    if (n == 0) {
        snprintf(out, outlen, "No IR signal received: timeout waiting for remote button press");
        return -5;
    }
    const uint32_t frame_us = IR_RX_FRAME_GAP_US;
    size_t f_start = 0, f_end = n;
    size_t first_gap = n;
    for (size_t k = 1; k < n; k += 2) {
        if (t[k] >= frame_us) { first_gap = k; break; }
    }
    size_t second_gap = n;
    if (first_gap < n) {
        for (size_t k = first_gap + 2; k < n; k += 2) {
            if (t[k] >= frame_us) { second_gap = k; break; }
        }
    }
    uint32_t gap_us = IR_RX_DEFAULT_GAP_US;
    if (whole) {
        if (first_gap < n && first_gap < (second_gap < n ? second_gap : n) - (first_gap + 1))
            f_start = first_gap + 1;
        size_t last_gap = n;
        for (size_t k = f_start + 1; k < n; k += 2) {
            if (t[k] >= frame_us) last_gap = k;
        }
        if (limit_cut && last_gap < n) f_end = last_gap;
        if (f_end < n) {
            gap_us = t[f_end];
        } else {
            for (size_t k = f_start + 1; k < f_end; k += 2) {
                if (t[k] >= frame_us) gap_us = t[k];
            }
        }
    } else {
        if (first_gap < n) {
            if (second_gap < n || !limit_cut) {
                f_start = first_gap + 1;
                f_end = second_gap;
            } else {
                f_end = first_gap;
            }
        }
        if (f_end < n) gap_us = t[f_end];
        else if (first_gap < n) gap_us = t[first_gap];
    }
    if (gap_us > IR_RX_MAX_GAP_US) gap_us = IR_RX_MAX_GAP_US;
    if (gap_us < IR_RX_FRAME_GAP_US) gap_us = IR_RX_FRAME_GAP_US;

    size_t pulses = f_end - f_start;
    if (pulses < 3) {
        snprintf(out, outlen, "No valid IR signal detected (only %zu marks); hold the button closer to the receiver",
                 (pulses + 1) / 2);
        return -6;
    }
    char *p = out;
    size_t rem = outlen;
    int w = snprintf(p, rem, "F%X", carrier_hz ? carrier_hz : 38000);
    if (w < 0 || (size_t)w >= rem) return -1;
    p += w;
    rem -= (size_t)w;
    for (size_t k = f_start; k <= f_end && k < n + 1; k++) {
        uint32_t us = (k == f_end) ? gap_us : t[k];
        w = snprintf(p, rem, "%c%X", ((k - f_start) % 2 == 0) ? 'P' : 'S', us);
        if (w < 0 || (size_t)w >= rem) {
            snprintf(out, outlen, "Captured signal too long for the output buffer");
            return -1;
        }
        p += w;
        rem -= (size_t)w;
    }
    return 0;
}

/* ---- Receive: the press recorder ---- */

typedef struct {
    uint32_t t[IR_RX_LEARN_MAX_TIMINGS];
    size_t n;
    size_t max;
    long long first_ms;   /* the first mark */
    long long last_ms;    /* the last value read */
    unsigned long long total_us;
    uint32_t carrier_hz;  /* LIRC_MODE2_FREQUENCY, 0 when the driver did not report one */
    int ended;            /* 1 quiet or timeout, 2 a limit */
    unsigned tx_seen;     /* s_tx_count at the first mark */
} lirc_rec_t;

static void rec_reset(lirc_rec_t *r, int learn) {
    r->n = 0;
    r->max = learn ? IR_RX_LEARN_MAX_TIMINGS : IR_RX_MAX_TIMINGS;
    r->total_us = 0;
    r->carrier_hz = 0;
    r->ended = 0;
}

static atomic_uint s_tx_count = 0;   /* changes with every send */

/* One mode2 value into the recording */
static void rec_add(lirc_rec_t *r, uint32_t value, long long now, int learn) {
    uint32_t kind = value & LIRC_MODE2_MASK;
    uint32_t us = value & LIRC_VALUE_MASK;
    r->last_ms = now;
    if (r->ended) return;
    if (kind == LIRC_MODE2_FREQUENCY) {
        if (us >= 20000 && us <= 60000) r->carrier_hz = (us + 50) / 100 * 100;
        return;
    }
    if (kind == LIRC_MODE2_TIMEOUT || kind == LIRC_MODE2_OVERFLOW) {
        if (r->n > 0) r->ended = kind == LIRC_MODE2_OVERFLOW ? 2 : 1;
        return;
    }
    int mark = kind == LIRC_MODE2_PULSE;
    if (kind != LIRC_MODE2_PULSE && kind != LIRC_MODE2_SPACE) return;
    if (r->n == 0) {
        if (!mark) return;   /* the quiet before a press */
        r->first_ms = now;
        r->tx_seen = s_tx_count;
    } else if (!mark && us >= (learn ? IR_RX_LEARN_QUIET_US : IR_RX_QUIET_US)) {
        r->ended = 1;   /* the press is over; this space belongs to the next one */
        return;
    }
    int last_mark = (r->n % 2) == 1;   /* t[] alternates, starting with a mark */
    if (r->n > 0 && last_mark == mark) {
        r->t[r->n - 1] += us;
    } else if (r->n < r->max) {
        r->t[r->n++] = us;
    } else {
        r->ended = 2;
        return;
    }
    r->total_us += us;
    if (r->total_us >= (learn ? IR_RX_LEARN_RECORD_US : IR_RX_RECORD_US)) r->ended = 2;
}

/* The press is over once nothing came for the quiet time */
static int rec_done(lirc_rec_t *r, long long now, int learn) {
    if (r->n == 0) return 0;
    if (r->ended) return 1;
    if (now - r->last_ms >= (learn ? IR_RX_LEARN_QUIET_US : IR_RX_QUIET_US) / 1000) {
        r->ended = 1;
        return 1;
    }
    return 0;
}

/* ---- Receive: the thread, the learn and the capture mode ---- */

static pthread_mutex_t s_rx_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_rx_cond;          /* CLOCK_MONOTONIC, any change below */
static pthread_once_t s_rx_once = PTHREAD_ONCE_INIT;
static pthread_mutex_t s_mode_set_lock = PTHREAD_MUTEX_INITIALIZER;   /* start/stop one at a time */
static pthread_t s_thread;
static int s_thread_on = 0;
static atomic_int s_stop = 0;
static int s_open_rc = 1;                 /* 1 = the thread has not reported its first open yet */
static char s_open_err[160];
static int s_events_on = 0;
static ir_rx_signal_cb s_mode_cb = NULL;
static void *s_mode_user = NULL;
static char s_error[160];
static int s_down_rc = 0;                 /* the receiver is closed, reopening (its code) */
static int s_shutdown = 0;
static ir_capture_state_cb s_state_cb = NULL;
static void *s_state_user = NULL;

enum { IR_LEARN_IDLE, IR_LEARN_PENDING, IR_LEARN_ARMED, IR_LEARN_DONE };
static struct {
    int state;
    unsigned gen;
    unsigned timeout_ms;
    long long deadline_ms;
    int drain;
    char *out;
    size_t outlen;
    int rc;
} s_learn;
static int s_learn_busy = 0;
static unsigned s_learn_gen = 0;
static char s_learn_buf[IR_LEARN_BUF_LEN];

/* Sends while the receiver listens */
static pthread_mutex_t s_tx_mark_lock = PTHREAD_MUTEX_INITIALIZER;
static int s_tx_depth = 0;
static atomic_int s_tx_active = 0;
static atomic_llong s_rx_discard_until_ms = 0;

static void rx_once(void) {
    mono_cond_init(&s_rx_cond);
}

static void ir_rx_tx_begin(void) {
    pthread_mutex_lock(&s_tx_mark_lock);
    s_tx_depth++;
    s_tx_count++;
    s_tx_active = 1;
    pthread_mutex_unlock(&s_tx_mark_lock);
}

static void ir_rx_tx_end(void) {
    pthread_mutex_lock(&s_tx_mark_lock);
    if (s_tx_depth > 0 && --s_tx_depth == 0) {
        s_rx_discard_until_ms = now_ms() + IR_RX_TX_GUARD_MS;
        s_tx_active = 0;
    }
    pthread_mutex_unlock(&s_tx_mark_lock);
}

void ir_i2s_tx_hold(int on) {
    if (on) ir_rx_tx_begin();
    else ir_rx_tx_end();
}

void ir_i2s_set_capture_state_listener(ir_capture_state_cb cb, void *user) {
    pthread_mutex_lock(&s_rx_lock);
    s_state_cb = cb;
    s_state_user = user;
    pthread_mutex_unlock(&s_rx_lock);
}

/* s_rx_lock not held */
static void ir_mode_notify(void) {
    pthread_mutex_lock(&s_rx_lock);
    ir_capture_state_cb cb = s_state_cb;
    void *user = s_state_user;
    pthread_mutex_unlock(&s_rx_lock);
    if (cb) cb(user);
}

/* s_rx_lock not held; a change is reported while the capture mode is on */
static void ir_mode_set_error(const char *msg, int down_rc) {
    pthread_mutex_lock(&s_rx_lock);
    int changed = strncmp(s_error, msg, sizeof(s_error) - 1) != 0;
    snprintf(s_error, sizeof(s_error), "%s", msg);
    s_down_rc = down_rc;
    int on = s_events_on;
    pthread_mutex_unlock(&s_rx_lock);
    if (changed && on) ir_mode_notify();
}

/* Thread, s_rx_lock held: the learn being served gets rc and s_learn_buf, if its waiter still waits */
static void learn_finish_locked(unsigned gen, int rc) {
    if (s_learn.state != IR_LEARN_ARMED || s_learn.gen != gen) return;
    size_t n = strlen(s_learn_buf);
    if (n < s_learn.outlen) {
        memcpy(s_learn.out, s_learn_buf, n + 1);
        s_learn.rc = rc;
    } else {
        snprintf(s_learn.out, s_learn.outlen, "Captured signal too long for the output buffer");
        s_learn.rc = -1;
    }
    s_learn.state = IR_LEARN_DONE;
    pthread_cond_broadcast(&s_rx_cond);
    fprintf(stderr, "[*] IR receiver: learn done (rc %d)\n", rc);
}

/* Thread, s_rx_lock held: a learn asked while the receiver is down fails at once */
static void learn_fail_pending_locked(void) {
    if (s_learn.state != IR_LEARN_PENDING) return;
    snprintf(s_learn.out, s_learn.outlen, "%s", s_error[0] ? s_error : "IR receiver not available");
    s_learn.rc = s_down_rc ? s_down_rc : -7;
    s_learn.state = IR_LEARN_DONE;
    pthread_cond_broadcast(&s_rx_cond);
}

static int rx_open(char *err, size_t errlen) {
    char path[LIRC_PATH_LEN];
    if (lirc_rx_path(path, sizeof(path)) != 0) {
        snprintf(err, errlen, "No IR receiver (no /dev/lirc device that can receive; set HARMONY_LIRC_RX)");
        return -2;
    }
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        snprintf(err, errlen, "Failed to open %s: %s", path, strerror(errno));
        return -2;
    }
    uint32_t mode = LIRC_MODE_MODE2;
    if (ioctl(fd, LIRC_SET_REC_MODE, &mode) < 0 && errno != ENOTTY) {
        snprintf(err, errlen, "%s does not record mode2: %s", path, strerror(errno));
        close(fd);
        return -3;
    }
    uint32_t on = 1;
    ioctl(fd, LIRC_SET_REC_TIMEOUT_REPORTS, &on);   /* optional: a timeout value ends a press sooner */
    return fd;
}

/* Reads what is there; returns the number of values, 0 for none, -1 on an error (or the end of a
 * FIFO without writers: nothing more will come) */
static int rx_read(int fd, uint32_t *buf, size_t max, int timeout_ms) {
    struct pollfd pfd = { fd, POLLIN, 0 };
    int pr = poll(&pfd, 1, timeout_ms);
    if (pr < 0) return errno == EINTR ? 0 : -1;
    if (pr == 0) return 0;
    if (!(pfd.revents & POLLIN)) {
        if (pfd.revents & POLLHUP) {   /* a FIFO whose writer closed: wait for the next one */
            usleep((useconds_t)timeout_ms * 1000);
            return 0;
        }
        return (pfd.revents & (POLLERR | POLLNVAL)) ? -1 : 0;
    }
    ssize_t n = read(fd, buf, max * sizeof(uint32_t));
    if (n < 0) return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
    return (int)(n / (ssize_t)sizeof(uint32_t));
}

/* The receiver thread's own state */
typedef struct {
    lirc_rec_t rec;
    int rec_learn;          /* the recording is for the learn (set at its first mark) */
    unsigned cur_gen;       /* the learn being served, 0 for none */
    long long cur_deadline;
    int need_quiet;         /* drain: the line must be quiet before a press counts */
    long long quiet_since;  /* drain: the last value seen */
    int tx_lost;            /* learn: a press overlapped a send and was not kept */
    char out[8192];
} rx_state_t;

static void rx_drain(rx_state_t *st, long long now) {
    st->need_quiet = 1;
    st->quiet_since = now;
}

/* A recording that ended: the learn's result or a capture event, then drain the rest of a held key */
static void rx_press(rx_state_t *st, long long now) {
    lirc_rec_t *r = &st->rec;
    int learn = st->cur_gen != 0;
    if (r->tx_seen != s_tx_count) {
        /* the press overlapped a send: not kept */
        if (learn) st->tx_lost = 1;
    } else if (st->rec_learn && learn) {
        int rc = lirc_decode(r->t, r->n, r->ended == 2, r->carrier_hz, s_learn_buf, sizeof(s_learn_buf), 1);
        pthread_mutex_lock(&s_rx_lock);
        learn_finish_locked(st->cur_gen, rc);
        pthread_mutex_unlock(&s_rx_lock);
        st->cur_gen = 0;
    } else if (!st->rec_learn && !learn) {
        int rc = lirc_decode(r->t, r->n, r->ended == 2, r->carrier_hz, st->out, sizeof(st->out), 0);
        if (rc == 0) {
            pthread_mutex_lock(&s_rx_lock);
            ir_rx_signal_cb cb = s_events_on ? s_mode_cb : NULL;
            void *user = s_mode_user;
            pthread_mutex_unlock(&s_rx_lock);
            if (cb) cb(st->out, r->carrier_hz, user);
        }
    }
    /* a recording cut by a limit: the rest of the held key is not another press */
    if (r->ended == 2) rx_drain(st, now);
    rec_reset(r, st->cur_gen != 0);
}

/* Sleeps IR_RX_REOPEN_MS before the receiver is opened again, failing learns asked meanwhile */
static void rx_down_sleep(void) {
    long long until = now_ms() + IR_RX_REOPEN_MS;
    while (!s_stop && now_ms() < until) {
        pthread_mutex_lock(&s_rx_lock);
        learn_fail_pending_locked();
        pthread_mutex_unlock(&s_rx_lock);
        usleep(100000);
    }
}

static void rx_run(void) {
    static rx_state_t st;
    uint32_t buf[256];
    int fd = -1, first = 1;
    memset(&st, 0, sizeof(st));
    rec_reset(&st.rec, 0);

    while (!s_stop) {
        if (fd < 0) {
            char err[160] = {0};
            int rc = rx_open(err, sizeof(err));
            if (first) {
                pthread_mutex_lock(&s_rx_lock);
                s_open_rc = rc < 0 ? rc : 0;
                snprintf(s_open_err, sizeof(s_open_err), "%s", err);
                pthread_cond_broadcast(&s_rx_cond);
                pthread_mutex_unlock(&s_rx_lock);
                first = 0;
                if (rc < 0) return;
            }
            if (rc < 0) {
                ir_mode_set_error(err, rc);
                fprintf(stderr, "[!] IR receiver: down (%s), reopening in 5 s\n", err);
                rx_down_sleep();
                continue;
            }
            fd = rc;
            ir_mode_set_error("", 0);
            fprintf(stderr, "[*] IR receiver: listening\n");
            rec_reset(&st.rec, st.cur_gen != 0);
        }

        long long now = now_ms();
        /* arm a waiting learn; let go of one its waiter gave up; end one past its deadline */
        pthread_mutex_lock(&s_rx_lock);
        if (st.cur_gen == 0 && s_learn.state == IR_LEARN_PENDING) {
            s_learn.state = IR_LEARN_ARMED;
            s_learn.deadline_ms = now + s_learn.timeout_ms;
            st.cur_gen = s_learn.gen;
            st.cur_deadline = s_learn.deadline_ms;
            st.tx_lost = 0;
            rec_reset(&st.rec, 1);   /* a capture press being recorded is not an event */
            if (s_learn.drain) rx_drain(&st, now);
            else st.need_quiet = 0;
            pthread_cond_broadcast(&s_rx_cond);
            fprintf(stderr, "[*] IR receiver: learn armed (%u ms%s)\n", s_learn.timeout_ms,
                    s_learn.drain ? ", draining first" : "");
        }
        if (st.cur_gen != 0 && (s_learn.state != IR_LEARN_ARMED || s_learn.gen != st.cur_gen)) {
            fprintf(stderr, "[*] IR receiver: learn given up by the waiter\n");
            st.cur_gen = 0;
            rec_reset(&st.rec, 0);
        }
        if (st.cur_gen != 0 && st.rec.n == 0 && now >= st.cur_deadline) {
            snprintf(s_learn_buf, sizeof(s_learn_buf), "%s", st.tx_lost
                     ? "No IR signal received: a press made while IR was being sent was not kept; press the button again"
                     : "No IR signal received: timeout waiting for remote button press");
            learn_finish_locked(st.cur_gen, -5);
            st.cur_gen = 0;
        }
        pthread_mutex_unlock(&s_rx_lock);
        int learn = st.cur_gen != 0;

        int n = rx_read(fd, buf, sizeof(buf) / sizeof(buf[0]), IR_RX_POLL_MS);
        if (n < 0) {
            close(fd);
            fd = -1;
            const char *msg = "IR receiver read failed";
            if (st.cur_gen != 0) {
                pthread_mutex_lock(&s_rx_lock);
                snprintf(s_learn_buf, sizeof(s_learn_buf), "%s", msg);
                learn_finish_locked(st.cur_gen, -1);
                pthread_mutex_unlock(&s_rx_lock);
                st.cur_gen = 0;
            }
            ir_mode_set_error(msg, -1);
            fprintf(stderr, "[!] IR receiver: down (%s), reopening in 5 s\n", msg);
            rx_down_sleep();
            continue;
        }
        now = now_ms();

        /* our own sends, and the guard after them: dropped */
        if (s_tx_active || now < s_rx_discard_until_ms) {
            if (learn && (st.rec.n > 0 || n > 0)) st.tx_lost = 1;   /* light during the send */
            rec_reset(&st.rec, learn);
            if (learn) rx_drain(&st, now);   /* a press that overlapped the send is drained too */
            continue;
        }
        for (int i = 0; i < n; i++) {
            if (st.need_quiet) {
                st.quiet_since = now;   /* still busy */
                continue;
            }
            if (st.rec.n == 0) st.rec_learn = st.cur_gen != 0;
            rec_add(&st.rec, buf[i], now, st.rec_learn);
            if (st.rec.ended) rx_press(&st, now);
        }
        if (st.need_quiet) {
            if (now - st.quiet_since >= IR_RX_QUIET_US / 1000) {
                st.need_quiet = 0;
                if (st.cur_gen != 0) fprintf(stderr, "[*] IR receiver: learn listening\n");
            }
            continue;
        }
        if (rec_done(&st.rec, now, st.rec_learn)) rx_press(&st, now);
    }
    if (fd >= 0) close(fd);
    if (st.cur_gen != 0) {
        pthread_mutex_lock(&s_rx_lock);
        snprintf(s_learn_buf, sizeof(s_learn_buf), "IR capture stopped");
        learn_finish_locked(st.cur_gen, -9);
        pthread_mutex_unlock(&s_rx_lock);
    }
    fprintf(stderr, "[*] IR receiver: stopped\n");
}

static void *rx_thread(void *arg) {
    (void)arg;
    rx_run();
    return NULL;
}

/* s_mode_set_lock and s_rx_lock held, no thread. Starts it and waits for its first open. */
static int thread_start_locked(char *err, size_t errlen) {
    pthread_once(&s_rx_once, rx_once);
    s_stop = 0;
    s_open_rc = 1;
    s_error[0] = '\0';
    s_down_rc = 0;
    if (pthread_create(&s_thread, NULL, rx_thread, NULL) != 0) {
        if (err) snprintf(err, errlen, "Could not start the capture thread");
        return -4;
    }
    while (s_open_rc == 1) pthread_cond_wait(&s_rx_cond, &s_rx_lock);
    if (s_open_rc != 0) {
        if (err) snprintf(err, errlen, "%s", s_open_err);
        pthread_mutex_unlock(&s_rx_lock);
        pthread_join(s_thread, NULL);
        pthread_mutex_lock(&s_rx_lock);
        return s_open_rc;
    }
    s_thread_on = 1;
    return 0;
}

/* s_mode_set_lock and s_rx_lock held. Stops the thread (a poll returns within IR_RX_POLL_MS). */
static void thread_stop_locked(void) {
    if (!s_thread_on) return;
    s_stop = 1;
    pthread_mutex_unlock(&s_rx_lock);
    pthread_join(s_thread, NULL);
    pthread_mutex_lock(&s_rx_lock);
    s_thread_on = 0;
    s_error[0] = '\0';
    s_down_rc = 0;
}

int ir_i2s_capture_mode_set(int enable, ir_rx_signal_cb cb, void *user, char *err, size_t errlen) {
    if (err && errlen) err[0] = '\0';
    pthread_mutex_lock(&s_mode_set_lock);
    pthread_mutex_lock(&s_rx_lock);
    if (!enable) {
        if (!s_events_on) {
            pthread_mutex_unlock(&s_rx_lock);
            pthread_mutex_unlock(&s_mode_set_lock);
            return 0;
        }
        s_events_on = 0;
        if (!s_learn_busy) thread_stop_locked();   /* during a learn, its end stops the thread */
        pthread_mutex_unlock(&s_rx_lock);
        pthread_mutex_unlock(&s_mode_set_lock);
        ir_mode_notify();
        return 0;
    }
    s_mode_cb = cb;
    s_mode_user = user;
    if (s_events_on) {
        pthread_mutex_unlock(&s_rx_lock);
        pthread_mutex_unlock(&s_mode_set_lock);
        return 0;
    }
    if (!s_thread_on) {
        int rc = thread_start_locked(err, errlen);
        if (rc != 0) {
            pthread_mutex_unlock(&s_rx_lock);
            pthread_mutex_unlock(&s_mode_set_lock);
            return rc;
        }
    }
    s_events_on = 1;
    pthread_mutex_unlock(&s_rx_lock);
    pthread_mutex_unlock(&s_mode_set_lock);
    ir_mode_notify();
    return 0;
}

int ir_i2s_capture_mode_enabled(void) {
    pthread_mutex_lock(&s_rx_lock);
    int on = s_events_on;
    pthread_mutex_unlock(&s_rx_lock);
    return on;
}

int ir_i2s_capture_mode_error(char *buf, size_t len) {
    pthread_mutex_lock(&s_rx_lock);
    int has = s_events_on && s_error[0];
    if (buf && len) snprintf(buf, len, "%s", has ? s_error : "");
    pthread_mutex_unlock(&s_rx_lock);
    return has;
}

void ir_i2s_capture_shutdown(void) {
    pthread_once(&s_rx_once, rx_once);
    pthread_mutex_lock(&s_mode_set_lock);
    pthread_mutex_lock(&s_rx_lock);
    s_shutdown = 1;
    if (s_learn.state == IR_LEARN_PENDING || s_learn.state == IR_LEARN_ARMED) {
        snprintf(s_learn.out, s_learn.outlen, "The Hub is shutting down");
        s_learn.rc = -9;
        s_learn.state = IR_LEARN_DONE;
        pthread_cond_broadcast(&s_rx_cond);
    }
    int was_on = s_events_on;
    s_events_on = 0;
    thread_stop_locked();
    pthread_mutex_unlock(&s_rx_lock);
    pthread_mutex_unlock(&s_mode_set_lock);
    if (was_on) ir_mode_notify();
}

int ir_i2s_capture_ms(char *out, size_t outlen, unsigned int timeout_ms) {
    if (!out || outlen < 32) return -1;
    out[0] = '\0';
    if (timeout_ms == 0) timeout_ms = 5000;
    pthread_once(&s_rx_once, rx_once);

    pthread_mutex_lock(&s_mode_set_lock);
    pthread_mutex_lock(&s_rx_lock);
    int rc = 0;
    if (s_shutdown) {
        snprintf(out, outlen, "The Hub is shutting down");
        rc = -9;
    } else if (s_learn_busy) {
        snprintf(out, outlen, "An IR capture is already running");
        rc = -EBUSY;
    } else if (s_thread_on && s_down_rc) {
        snprintf(out, outlen, "%s", s_error[0] ? s_error : "IR receiver not available");
        rc = s_down_rc;
    }
    if (rc != 0) {
        pthread_mutex_unlock(&s_rx_lock);
        pthread_mutex_unlock(&s_mode_set_lock);
        return rc;
    }
    if (++s_learn_gen == 0) s_learn_gen = 1;
    s_learn.state = IR_LEARN_PENDING;
    s_learn.gen = s_learn_gen;
    s_learn.timeout_ms = timeout_ms;
    s_learn.deadline_ms = 0;
    s_learn.drain = s_thread_on;   /* a fresh receiver has seen nothing from before the request */
    s_learn.out = out;
    s_learn.outlen = outlen;
    s_learn.rc = 0;
    s_learn_busy = 1;
    if (!s_thread_on) {
        rc = thread_start_locked(out, outlen);
        if (rc != 0) {
            s_learn.state = IR_LEARN_IDLE;
            s_learn_busy = 0;
            pthread_mutex_unlock(&s_rx_lock);
            pthread_mutex_unlock(&s_mode_set_lock);
            return rc;
        }
    }
    pthread_mutex_unlock(&s_mode_set_lock);

    /* armed within a second (the thread polls every IR_RX_POLL_MS), a result by the deadline */
    long long arm_by = now_ms() + 1000;
    while (1) {
        if (s_learn.state == IR_LEARN_DONE) {
            rc = s_learn.rc;
            break;
        }
        int armed = s_learn.state == IR_LEARN_ARMED;
        long long limit = armed ? s_learn.deadline_ms + IR_LEARN_GRACE_MS : arm_by;
        long long now = now_ms();
        if (now >= limit) {
            snprintf(out, outlen, armed ? "IR receiver did not finish the capture"
                                        : "IR receiver did not take the capture");
            fprintf(stderr, "[!] IR receiver: learn %s\n", armed ? "result overdue" : "not armed");
            rc = -7;
            break;
        }
        struct timespec until = mono_deadline((long)(limit - now > 1000 ? 1000 : limit - now));
        pthread_cond_timedwait(&s_rx_cond, &s_rx_lock, &until);
    }
    s_learn.state = IR_LEARN_IDLE;   /* from here on the thread leaves out alone */
    pthread_mutex_unlock(&s_rx_lock);

    /* the end of the learn: a thread the capture mode does not need stops */
    pthread_mutex_lock(&s_mode_set_lock);
    pthread_mutex_lock(&s_rx_lock);
    s_learn_busy = 0;
    if (!s_events_on) thread_stop_locked();
    pthread_mutex_unlock(&s_rx_lock);
    pthread_mutex_unlock(&s_mode_set_lock);
    return rc;
}

int ir_i2s_capture(char *out, size_t outlen, unsigned int timeout_sec) {
    if (timeout_sec == 0) timeout_sec = 5;
    return ir_i2s_capture_ms(out, outlen, timeout_sec * 1000u);
}
