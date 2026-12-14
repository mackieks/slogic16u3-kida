/* SPDX-License-Identifier: BSD-2-Clause
 *
 * slogic16u3_sync_record: synchronized capture of a leader and a follower SLogic16U3 (--sync leader/follower
 * builds) to one raw file per unit, as streamed, plus a JSON sidecar (alignment, per-unit status, metadata).
 *
 *   slogic16u3_sync_record -o captures/run1                 # 200 MS/s x 16 ch, until Enter/Ctrl-C.
 *   slogic16u3_sync_record -o captures/run1 -t 5 --meta setup.json --set capture=power-up
 *
 * Files: <prefix>-leader.raw, <prefix>-follower.raw (16 channels: uint16 little-endian per sample, bit n =
 * CHn), <prefix>.json.
 *
 * Wiring: leader CLK0 -> follower CLK0 (reference), leader CLK1 -> follower CLK1 (strobe), GND. The
 * follower samples on the leader's reference; each unit timestamps its capture start and the strobe (the
 * leader raises CLK1 two sample clock cycles after its start), so the two captures line up to the base
 * sample:
 *
 *   P      = (strobe_cycle - start_cycle)*8 + strobe_bit      (strobe position, base samples)
 *   offset = P_follower - P_leader - latency, rounded to the cycle (8 base samples)
 *   leader sample i  <->  follower sample i + offset/divider
 *
 * The units' cycle counters run at the same rate (one clock): the strobe fixes the whole cycles between them,
 * the latency the rest. The follower's strobe bit dithers by one when the edge sits on a base sample boundary
 * (the channels don't), hence the rounding; the residual (0 or +-1) is recorded, a larger one means the latency
 * no longer fits the wiring.
 *
 * latency: the leader's strobe output against the channels, a constant of the gateware and wiring (50 base
 * samples measured with slogic16u3_sync.py capture --compare).
 *
 * Data path: per unit, one thread reads the USB stream (the library keeps ~10 ms of transfers queued at
 * 400 MB/s) into a RAM ring buffer and one thread writes the ring to the file. A gateware overflow, a full
 * ring, a stream or write error, a lost follower lock or a missing strobe marks the capture invalid (exit
 * code 2): never stitched over.
 *
 * Linux/POSIX.
 *
 * This file is part of SLogic16U3.
 *
 * Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
 *
 */

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdatomic.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <libgen.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>

#include "slogic.h"
#include "slogic_regs.h"

/* Constants */
/*-----------*/

#define DEFAULT_RATE     200000000ULL
#define DEFAULT_LATENCY  50              /* Base samples (measured, 2026-12-10). */
#define DEFAULT_BUFFER   (2ULL << 30)    /* RAM ring per unit. */
#define WRITE_CHUNK      (8u << 20)
#define LOCK_POLL_S      0.05
#define LOCK_WAIT_S      2.0
#define DISK_MARGIN      (1ULL << 30)
#define MAX_SETS         64
#define MAX_UNITS_LISTED 16

enum { LEADER, FOLLOWER, NUNITS };
static const char *role_name[NUNITS] = { "leader", "follower" };

/* Ring buffer (one producer: the USB thread, one consumer: the writer thread) */
/*----------------------------------------------------------------------------*/

struct ring {
    uint8_t          *buf;
    size_t            size;
    int               mapped;
    _Atomic uint64_t  head;   /* Bytes pushed. */
    _Atomic uint64_t  tail;   /* Bytes written out. */
    uint64_t          max_fill;
};

static int ring_alloc(struct ring *r, size_t size)
{
    r->size = size;
#ifdef MAP_POPULATE
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_POPULATE, -1, 0);
    if (p != MAP_FAILED) {
        r->buf    = p;
        r->mapped = 1;
        return 0;
    }
#endif
    if (!(r->buf = malloc(size)))
        return -1;
    memset(r->buf, 0, size); /* Pages faulted in before the capture. */
    return 0;
}

static void ring_free(struct ring *r)
{
    if (r->buf && r->mapped)
        munmap(r->buf, r->size);
    else
        free(r->buf);
    r->buf = NULL;
}

static int ring_push(struct ring *r, const uint8_t *data, size_t n)
{
    uint64_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    uint64_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
    if (head - tail + n > r->size)
        return -1;
    size_t off   = (size_t)(head % r->size);
    size_t first = n < r->size - off ? n : r->size - off;
    memcpy(r->buf + off, data, first);
    memcpy(r->buf, data + first, n - first);
    atomic_store_explicit(&r->head, head + n, memory_order_release);
    if (head + n - tail > r->max_fill)
        r->max_fill = head + n - tail;
    return 0;
}

/* Units */
/*-------*/

struct unit {
    int                 idx;
    char                uri[128];
    struct slogic_dev  *dev;
    struct slogic_info  info;
    /* File. */
    char                path[1024];
    char                name[256];
    int                 fd;
    int                 preallocated;
    struct ring         ring;
    /* Threads. */
    pthread_t           usb_thread, writer_thread;
    int                 usb_running, writer_running;
    _Atomic uint64_t    bytes;
    _Atomic int         usb_done;
    /* Outcome. */
    int                 host_overflow;
    int                 read_error;
    int                 lock_lost;
    int                 ended;          /* The stream ended by itself (limit reached, or overflow). */
    struct slogic_status final;
    int                 final_ok;
    int                 write_errno;
    uint64_t            written;
    double              write_busy;
    /* Sync. */
    uint32_t            status_before, status_after;
    uint64_t            start_cycle, strobe_cycle;
    int64_t             strobe_pos;     /* P, base samples. */
    /* Verify. */
    int                 verified;
    uint64_t            verify_samples, verify_errors, verify_first;
};

static struct unit            units[NUNITS];
static struct slogic_config   cfg;
static unsigned               divider;
static int                    defer_write;
static _Atomic int            stop_flag;
static volatile sig_atomic_t  sig_stop;

static void on_signal(int sig)
{
    (void)sig;
    sig_stop = 1;
}

static void sleep_ms(unsigned ms)
{
    struct timespec ts = { ms/1000, (long)(ms % 1000)*1000000L };
    nanosleep(&ts, NULL);
}

/* USB thread: stream -> ring. */
static void *usb_main(void *arg)
{
    struct unit *u = arg;
    double last_poll = slogic_time();

    while (!atomic_load(&stop_flag)) {
        const uint8_t *data;
        size_t size;
        int r = slogic_capture_read(u->dev, &data, &size, 100);
        if (r == SLOGIC_ERR_END) {
            u->ended = 1;
            break;
        }
        if (r && r != SLOGIC_ERR_TIMEOUT) {
            u->read_error = r;
            break;
        }
        if (!r && size) {
            if (ring_push(&u->ring, data, size)) {
                u->host_overflow = 1;
                break;
            }
            atomic_fetch_add(&u->bytes, size);
        }
        /* The follower's sample PLL must stay locked on the leader's reference. */
        if (u->idx == FOLLOWER && slogic_time() - last_poll >= LOCK_POLL_S) {
            uint32_t st;
            if (!slogic_read32(u->dev, SLOGIC_SYNC_STATUS, &st) && !(st & SLOGIC_SYNC_STATUS_LOCKED)) {
                u->lock_lost = 1;
                break;
            }
            last_poll = slogic_time();
        }
    }
    u->final_ok = !slogic_capture_stop(u->dev, &u->final);
    if (u->host_overflow || u->read_error || u->lock_lost || !u->final_ok || u->final.overflow ||
        (u->ended && !cfg.limit))
        atomic_store(&stop_flag, 1); /* Invalid: the other unit stops too. */
    atomic_store(&u->usb_done, 1);
    return NULL;
}

static int write_all(int fd, const uint8_t *p, size_t n)
{
    while (n) {
        ssize_t w = write(fd, p, n);
        if (w < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += w;
        n -= (size_t)w;
    }
    return 0;
}

/* Writer thread: ring -> file (deferred: once the capture is over). */
static void *writer_main(void *arg)
{
    struct unit *u = arg;
    struct ring *r = &u->ring;
    uint64_t tail = 0;

    for (;;) {
        int done      = atomic_load(&u->usb_done); /* Before head: done means head is final. */
        uint64_t head = atomic_load_explicit(&r->head, memory_order_acquire);
        if (head == tail || (defer_write && !done)) {
            if (done)
                break;
            sleep_ms(defer_write ? 10 : 1);
            continue;
        }
        size_t off = (size_t)(tail % r->size);
        size_t n   = (size_t)(head - tail);
        if (n > r->size - off)
            n = r->size - off;
        if (n > WRITE_CHUNK)
            n = WRITE_CHUNK;
        double t0 = slogic_time();
        if (write_all(u->fd, r->buf + off, n)) {
            u->write_errno = errno;
            atomic_store(&stop_flag, 1);
            break;
        }
        u->write_busy += slogic_time() - t0;
        tail += n;
        atomic_store_explicit(&r->tail, tail, memory_order_release);
    }
    u->written = tail;
    if (!u->write_errno) {
        double t0 = slogic_time();
        if (u->preallocated && ftruncate(u->fd, (off_t)tail))
            u->write_errno = errno;
        if (!u->write_errno && fsync(u->fd))
            u->write_errno = errno;
        u->write_busy += slogic_time() - t0;
    }
    return NULL;
}

/* Counter pattern check of a written file: sample k is (k*divider) & mask. */
static void verify_counter(struct unit *u)
{
    const size_t chunk = 64u << 20;
    unsigned ch   = cfg.channels;
    uint32_t mask = (1u << ch) - 1;
    uint8_t *buf  = malloc(chunk);
    FILE *f       = fopen(u->path, "rb");
    uint64_t k    = 0;
    size_t n;

    u->verified = 1;
    if (!buf || !f) {
        u->verify_errors = 1;
        free(buf);
        if (f)
            fclose(f);
        return;
    }
    while ((n = fread(buf, 1, chunk, f)) > 0) {
        for (size_t i = 0; i < n; ) {
            uint32_t v[2];
            int m = 0;
            if (ch == 16 && i + 1 < n) {
                v[m++] = buf[i] | buf[i + 1] << 8;
                i += 2;
            } else if (ch == 8) {
                v[m++] = buf[i++];
            } else if (ch == 4) {
                v[m++] = buf[i] & 0xf;
                v[m++] = buf[i] >> 4;
                i++;
            } else {
                i++;
            }
            for (int j = 0; j < m; j++, k++) {
                if (v[j] != (uint32_t)((k*divider) & mask)) {
                    if (!u->verify_errors)
                        u->verify_first = k;
                    u->verify_errors++;
                }
            }
        }
    }
    u->verify_samples = k;
    fclose(f);
    free(buf);
}

/* JSON */
/*------*/

static void json_str(FILE *f, const char *s)
{
    fputc('"', f);
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\')
            fprintf(f, "\\%c", c);
        else if (c == '\n')
            fputs("\\n", f);
        else if (c == '\r')
            fputs("\\r", f);
        else if (c == '\t')
            fputs("\\t", f);
        else if (c < 0x20)
            fprintf(f, "\\u%04x", c);
        else
            fputc(c, f);
    }
    fputc('"', f);
}

/* Minimal JSON validation (the --meta file is embedded as is). */
static const char *jv_value(const char *p, int depth);

static const char *jv_ws(const char *p)
{
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')
        p++;
    return p;
}

static const char *jv_string(const char *p)
{
    if (*p != '"')
        return NULL;
    for (p++; *p != '"'; p++) {
        if ((unsigned char)*p < 0x20)
            return NULL;
        if (*p == '\\') {
            p++;
            if (*p == 'u') {
                for (int i = 1; i <= 4; i++)
                    if (!isxdigit((unsigned char)p[i]))
                        return NULL;
                p += 4;
            } else if (!*p || !strchr("\"\\/bfnrt", *p)) {
                return NULL;
            }
        }
    }
    return p + 1;
}

static const char *jv_number(const char *p)
{
    if (*p == '-')
        p++;
    if (*p == '0')
        p++;
    else if (isdigit((unsigned char)*p))
        while (isdigit((unsigned char)*p))
            p++;
    else
        return NULL;
    if (*p == '.') {
        if (!isdigit((unsigned char)*++p))
            return NULL;
        while (isdigit((unsigned char)*p))
            p++;
    }
    if (*p == 'e' || *p == 'E') {
        p++;
        if (*p == '+' || *p == '-')
            p++;
        if (!isdigit((unsigned char)*p))
            return NULL;
        while (isdigit((unsigned char)*p))
            p++;
    }
    return p;
}

static const char *jv_value(const char *p, int depth)
{
    if (depth > 64)
        return NULL;
    p = jv_ws(p);
    switch (*p) {
    case '{':
        p = jv_ws(p + 1);
        if (*p == '}')
            return p + 1;
        for (;;) {
            if (!(p = jv_string(jv_ws(p))))
                return NULL;
            p = jv_ws(p);
            if (*p != ':' || !(p = jv_value(p + 1, depth + 1)))
                return NULL;
            p = jv_ws(p);
            if (*p == '}')
                return p + 1;
            if (*p != ',')
                return NULL;
            p++;
        }
    case '[':
        p = jv_ws(p + 1);
        if (*p == ']')
            return p + 1;
        for (;;) {
            if (!(p = jv_value(p, depth + 1)))
                return NULL;
            p = jv_ws(p);
            if (*p == ']')
                return p + 1;
            if (*p != ',')
                return NULL;
            p++;
        }
    case '"': return jv_string(p);
    case 't': return strncmp(p, "true", 4)  ? NULL : p + 4;
    case 'f': return strncmp(p, "false", 5) ? NULL : p + 5;
    case 'n': return strncmp(p, "null", 4)  ? NULL : p + 4;
    default:  return jv_number(p);
    }
}

static char *load_meta(const char *path)
{
    FILE *f = fopen(path, "rb");
    char *text = NULL;
    long n;

    if (!f || fseek(f, 0, SEEK_END) || (n = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) ||
        !(text = malloc((size_t)n + 1)) || fread(text, 1, (size_t)n, f) != (size_t)n) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno ? errno : EIO));
        free(text);
        if (f)
            fclose(f);
        return NULL;
    }
    fclose(f);
    text[n] = '\0';
    const char *p = jv_ws(text);
    const char *e = *p == '{' ? jv_value(p, 0) : NULL;
    if (!e || *jv_ws(e)) {
        fprintf(stderr, "%s: not a JSON object.\n", path);
        free(text);
        return NULL;
    }
    /* Trailing whitespace dropped (embedded in the sidecar). */
    size_t len = strlen(text);
    while (len && strchr(" \t\r\n", text[len - 1]))
        text[--len] = '\0';
    return text;
}

/* Helpers */
/*---------*/

static uint64_t parse_rate(const char *s)
{
    char *end;
    double v = strtod(s, &end);
    if (*end == 'k' || *end == 'K') v *= 1e3;
    if (*end == 'M')                v *= 1e6;
    if (*end == 'G')                v *= 1e9;
    return (uint64_t)(v + 0.5);
}

static uint64_t parse_bytes(const char *s)
{
    char *end;
    double v = strtod(s, &end);
    if (*end == 'K' || *end == 'k') v *= 1 << 10;
    if (*end == 'M' || *end == 'm') v *= 1 << 20;
    if (*end == 'G' || *end == 'g') v *= 1 << 30;
    return (uint64_t)v;
}

static int ident_role(const char *ident)
{
    if (strstr(ident, "(SYNC leader)"))
        return LEADER;
    if (strstr(ident, "(SYNC follower)"))
        return FOLLOWER;
    return -1;
}

static void unit_uri(char *uri, size_t size, const char *arg)
{
    if (strchr(arg, ':') || !strcmp(arg, "usb") || !strcmp(arg, "sim"))
        snprintf(uri, size, "%s", arg);
    else
        snprintf(uri, size, "usb:serial=%s", arg); /* A serial number. */
}

static int open_unit(struct unit *u)
{
    int r = slogic_open(u->uri, &u->dev);
    if (r) {
        fprintf(stderr, "%s: %s\n", u->uri, slogic_strerror(r));
        return -1;
    }
    slogic_get_info(u->dev, &u->info);
    if (ident_role(u->info.ident) != u->idx) {
        fprintf(stderr, "%s (%s): not a sync %s build (%s).\n", u->uri, u->info.serial, role_name[u->idx],
                u->info.ident);
        return -1;
    }
    return 0;
}

/* Units not given: the sync leader and follower among the USB units present. */
static int discover(int need[NUNITS])
{
    char serials[MAX_UNITS_LISTED][64];
    int n = slogic_list(serials, MAX_UNITS_LISTED);

    if (n < 0) {
        fprintf(stderr, "USB: %s\n", slogic_strerror(n));
        return -1;
    }
    for (int i = 0; i < n && i < MAX_UNITS_LISTED; i++) {
        char uri[128];
        struct slogic_dev *dev;
        struct slogic_info info;
        snprintf(uri, sizeof(uri), "usb:serial=%.63s", serials[i]);
        if (!slogic_open(uri, &dev)) {
            slogic_get_info(dev, &info);
            slogic_close(dev);
            int role = ident_role(info.ident);
            if (role >= 0 && need[role]) {
                if (units[role].uri[0]) {
                    fprintf(stderr, "Two sync %ss (%s, %s): pick one with --%s.\n", role_name[role],
                            units[role].uri + 11, serials[i], role_name[role]);
                    return -1;
                }
                snprintf(units[role].uri, sizeof(units[role].uri), "%s", uri);
            }
        }
    }
    for (int k = 0; k < NUNITS; k++) {
        if (need[k] && !units[k].uri[0]) {
            fprintf(stderr, "No sync %s unit found (%d unit(s) present).\n", role_name[k], n);
            return -1;
        }
    }
    return 0;
}

/* Available RAM (Linux: MemAvailable, the page cache included), 0: unknown. */
static uint64_t mem_available(void)
{
    FILE *f = fopen("/proc/meminfo", "r");
    char line[128];
    unsigned long long kb = 0;
    if (f) {
        while (fgets(line, sizeof(line), f))
            if (sscanf(line, "MemAvailable: %llu kB", &kb) == 1)
                break;
        fclose(f);
    }
    if (!kb) {
        long pages = sysconf(_SC_AVPHYS_PAGES), page = sysconf(_SC_PAGESIZE);
        return pages > 0 && page > 0 ? (uint64_t)pages*(uint64_t)page : 0;
    }
    return (uint64_t)kb*1024;
}

static const char *sample_format(unsigned channels)
{
    switch (channels) {
    case 16: return "uint16 little-endian per sample, bit n = CHn";
    case 8:  return "uint8 per sample, bit n = CHn";
    default: return "4 bits per sample, two samples per byte, first sample in the low nibble, bit n = CHn";
    }
}

static void help(void)
{
    printf("slogic16u3_sync_record " SLOGIC_VERSION_STRING ": synchronized capture of a leader and a follower "
           "SLogic16U3 (--sync builds).\n"
           "usage: slogic16u3_sync_record -o <prefix> [options]\n"
           "  -o, --output PREFIX   <prefix>-leader.raw, <prefix>-follower.raw (as streamed), <prefix>.json.\n"
           "      --leader UNIT     Leader: serial or device URI (default: the sync leader found).\n"
           "      --follower UNIT   Follower: serial or device URI (default: the sync follower found).\n"
           "  -r, --rate RATE       Samplerate (default 200M).\n"
           "  -c, --channels N      4, 8 or 16 (default 16).\n"
           "  -t, --time SECONDS    Capture length (exact: samplerate x seconds), default: until Enter/Ctrl-C.\n"
           "  -n, --samples N       Capture length in samples (k, M, G: 10^3, 10^6, 10^9).\n"
           "      --latency L       Leader strobe output to channels, base samples (default %d).\n"
           "      --buffer SIZE     RAM ring per unit (default 2G).\n"
           "      --defer-write     Files written after the capture (RAM only meanwhile: the ring must hold it).\n"
           "      --pattern P       inputs (default) or counter (test pattern).\n"
           "      --verify          Counter pattern: every sample of the written files checked.\n"
           "      --meta FILE       JSON object embedded in the sidecar (setup, channel map...).\n"
           "      --set KEY=VALUE   String in the sidecar's \"info\" (repeatable: capture, notes...).\n"
           "  -f, --force           Overwrite existing files.\n"
           "Exit code: 0 valid capture, 2 capture invalid (data lost, sync), 1 error.\n", DEFAULT_LATENCY);
}

static int64_t floor_div(int64_t a, int64_t b)
{
    int64_t q = a/b;
    if ((a % b) && ((a < 0) != (b < 0)))
        q--;
    return q;
}

/* Main */
/*------*/

int main(int argc, char **argv)
{
    static const struct option opts[] = {
        { "output",      required_argument, NULL, 'o' },
        { "leader",      required_argument, NULL, 'l' },
        { "follower",    required_argument, NULL, 'F' },
        { "rate",        required_argument, NULL, 'r' },
        { "channels",    required_argument, NULL, 'c' },
        { "time",        required_argument, NULL, 't' },
        { "samples",     required_argument, NULL, 'n' },
        { "latency",     required_argument, NULL, 'L' },
        { "buffer",      required_argument, NULL, 'b' },
        { "defer-write", no_argument,       NULL, 'D' },
        { "pattern",     required_argument, NULL, 'p' },
        { "verify",      no_argument,       NULL, 'V' },
        { "meta",        required_argument, NULL, 'M' },
        { "set",         required_argument, NULL, 'S' },
        { "force",       no_argument,       NULL, 'f' },
        { "help",        no_argument,       NULL, 'h' },
        { NULL, 0, NULL, 0 },
    };
    const char *prefix = NULL, *meta_path = NULL, *sets[MAX_SETS];
    int nsets = 0, latency = DEFAULT_LATENCY, verify = 0, force = 0, c;
    double seconds = 0;
    uint64_t buffer = DEFAULT_BUFFER;
    char *meta = NULL, json_path[1024], tmp_path[1100], msg[160];
    int need[NUNITS] = { 1, 1 };
    int exit_code = 1;
    const char *stopped_by = "limit";
    double t_start = 0, t_capture = 0;
    time_t wall = 0;
    int tty = isatty(0);

    cfg.samplerate = DEFAULT_RATE;
    cfg.channels   = 16;
    cfg.pattern    = SLOGIC_PATTERN_INPUTS;
    for (int k = 0; k < NUNITS; k++) {
        units[k].idx = k;
        units[k].fd  = -1;
    }
    while ((c = getopt_long(argc, argv, "o:r:c:t:n:fh", opts, NULL)) != -1) {
        switch (c) {
        case 'o': prefix = optarg; break;
        case 'l': unit_uri(units[LEADER].uri,   sizeof(units[LEADER].uri),   optarg); need[LEADER]   = 0; break;
        case 'F': unit_uri(units[FOLLOWER].uri, sizeof(units[FOLLOWER].uri), optarg); need[FOLLOWER] = 0; break;
        case 'r': cfg.samplerate = parse_rate(optarg); break;
        case 'c': cfg.channels = (unsigned)atoi(optarg); break;
        case 't': seconds = atof(optarg); break;
        case 'n': cfg.limit = parse_rate(optarg); break;
        case 'L': latency = atoi(optarg); break;
        case 'b': buffer = parse_bytes(optarg); break;
        case 'D': defer_write = 1; break;
        case 'p':
            if (!strcmp(optarg, "counter"))
                cfg.pattern = SLOGIC_PATTERN_COUNTER;
            else if (strcmp(optarg, "inputs")) {
                fprintf(stderr, "--pattern: inputs or counter.\n");
                return 1;
            }
            break;
        case 'V': verify = 1; break;
        case 'M': meta_path = optarg; break;
        case 'S':
            if (nsets >= MAX_SETS || !strchr(optarg, '=') || optarg[0] == '=') {
                fprintf(stderr, "--set KEY=VALUE (up to %d).\n", MAX_SETS);
                return 1;
            }
            sets[nsets++] = optarg;
            break;
        case 'f': force = 1; break;
        default:  help(); return c == 'h' ? 0 : 1;
        }
    }
    if (!prefix || optind < argc) {
        help();
        return 1;
    }
    if (seconds > 0 && cfg.limit) {
        fprintf(stderr, "-t or -n, not both.\n");
        return 1;
    }
    if (seconds > 0)
        cfg.limit = (uint64_t)(seconds*cfg.samplerate + 0.5);
    if (verify && cfg.pattern != SLOGIC_PATTERN_COUNTER) {
        fprintf(stderr, "--verify needs --pattern counter.\n");
        return 1;
    }
    if (buffer < (16u << 20)) {
        fprintf(stderr, "--buffer: 16M at least.\n");
        return 1;
    }
    if (meta_path && !(meta = load_meta(meta_path)))
        return 1;

    /* Files. */
    snprintf(json_path, sizeof(json_path), "%s.json", prefix);
    snprintf(tmp_path, sizeof(tmp_path), "%s.json.tmp", prefix);
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        snprintf(u->path, sizeof(u->path), "%s-%s.raw", prefix, role_name[k]);
        char tmp[1024];
        snprintf(tmp, sizeof(tmp), "%s", u->path);
        snprintf(u->name, sizeof(u->name), "%s", basename(tmp));
    }
    if (!force) {
        const char *paths[3] = { units[LEADER].path, units[FOLLOWER].path, json_path };
        for (int i = 0; i < 3; i++) {
            if (!access(paths[i], F_OK)) {
                fprintf(stderr, "%s exists (-f to overwrite).\n", paths[i]);
                return 1;
            }
        }
    }

    /* Units. */
    if ((need[LEADER] || need[FOLLOWER]) && discover(need))
        goto out;
    for (int k = 0; k < NUNITS; k++)
        if (open_unit(&units[k]))
            goto out;
    if (!strcmp(units[LEADER].info.serial, units[FOLLOWER].info.serial) &&
        strcmp(units[LEADER].info.transport, "sim")) {
        fprintf(stderr, "Leader and follower are the same unit.\n");
        goto out;
    }
    for (int k = 0; k < NUNITS; k++) {
        if (slogic_config_check(&units[k].info, &cfg, msg, sizeof(msg))) {
            fprintf(stderr, "%s: invalid configuration: %s\n", role_name[k], msg);
            goto out;
        }
        if (units[k].info.usb_speed < 5000)
            fprintf(stderr, "%s: not at USB 3 SuperSpeed (%d Mb/s).\n", role_name[k], units[k].info.usb_speed);
    }
    divider = (unsigned)(units[LEADER].info.base_rate/cfg.samplerate);

    /* Space: disk and RAM. */
    uint64_t unit_bytes = cfg.limit ? slogic_packed_bytes(cfg.channels, cfg.limit) : 0;
    uint64_t disk_free;
    {
        char tmp[1024];
        struct statvfs vfs;
        snprintf(tmp, sizeof(tmp), "%s", units[LEADER].path);
        if (statvfs(dirname(tmp), &vfs)) {
            perror("statvfs");
            goto out;
        }
        disk_free = (uint64_t)vfs.f_bavail*vfs.f_frsize;
    }
    if (unit_bytes && 2*unit_bytes + DISK_MARGIN > disk_free) {
        fprintf(stderr, "Not enough disk space: %.1f GB needed, %.1f GB free.\n", 2*unit_bytes/1e9, disk_free/1e9);
        goto out;
    }
    if (unit_bytes && unit_bytes + (16u << 20) < buffer)
        buffer = (unit_bytes + (16u << 20)) & ~((uint64_t)(1u << 20) - 1);
    if (defer_write && (!unit_bytes || unit_bytes > buffer)) {
        fprintf(stderr, "--defer-write: the capture must fit in the RAM ring (-t/-n, --buffer).\n");
        goto out;
    }
    uint64_t ram = mem_available();
    if (ram && 2*buffer + (512u << 20) > ram) {
        fprintf(stderr, "RAM: 2 x %.1f GB of ring buffers, %.1f GB available (--buffer).\n", buffer/1e9, ram/1e9);
        goto out;
    }

    /* Sync: leader outputs on, follower locked on the leader's reference. */
    {
        uint32_t ctl;
        if (slogic_read32(units[LEADER].dev, SLOGIC_SYNC_CONTROL, &ctl) ||
            slogic_write32(units[LEADER].dev, SLOGIC_SYNC_CONTROL,
                           (ctl | SLOGIC_SYNC_CONTROL_ENABLE) & ~SLOGIC_SYNC_CONTROL_WAVE)) {
            fprintf(stderr, "leader: sync control write failed.\n");
            goto out;
        }
        double t0 = slogic_time();
        for (;;) {
            if (slogic_read32(units[FOLLOWER].dev, SLOGIC_SYNC_STATUS, &units[FOLLOWER].status_before))
                units[FOLLOWER].status_before = 0;
            if (units[FOLLOWER].status_before & SLOGIC_SYNC_STATUS_LOCKED)
                break;
            if (slogic_time() - t0 > LOCK_WAIT_S) {
                fprintf(stderr, "follower: sample PLL not locked on the leader's reference (CLK0 and GND wired?).\n");
                goto out;
            }
            sleep_ms(10);
        }
        slogic_read32(units[LEADER].dev, SLOGIC_SYNC_STATUS, &units[LEADER].status_before);
    }

    /* Files and rings. */
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        u->fd = open(u->path, O_WRONLY | O_CREAT | O_TRUNC | (force ? 0 : O_EXCL), 0644);
        if (u->fd < 0) {
            perror(u->path);
            goto out;
        }
        if (unit_bytes && !fallocate(u->fd, 0, 0, (off_t)unit_bytes))
            u->preallocated = 1;
        if (ring_alloc(&u->ring, buffer)) {
            fprintf(stderr, "%s: no memory for a %.1f GB ring.\n", role_name[k], buffer/1e9);
            goto out;
        }
    }

    /* Capture: writers, then the follower (armed: it latches the first strobe edge), then the leader. */
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    for (int k = 0; k < NUNITS; k++) {
        if (pthread_create(&units[k].writer_thread, NULL, writer_main, &units[k]))
            goto stop;
        units[k].writer_running = 1;
    }
    wall = time(NULL);
    int order[NUNITS] = { FOLLOWER, LEADER }, r;
    for (int i = 0; i < NUNITS; i++) {
        struct unit *u = &units[order[i]];
        if ((r = slogic_capture_start(u->dev, &cfg))) {
            fprintf(stderr, "%s: capture start: %s\n", role_name[u->idx], slogic_strerror(r));
            atomic_store(&stop_flag, 1);
            goto stop;
        }
        if (pthread_create(&u->usb_thread, NULL, usb_main, u)) {
            atomic_store(&stop_flag, 1);
            slogic_capture_stop(u->dev, NULL);
            goto stop;
        }
        u->usb_running = 1;
    }
    t_start = slogic_time();
    fprintf(stderr, "Recording %s and %s: %g MS/s x %u channels%s. %s\n", units[LEADER].info.serial,
            units[FOLLOWER].info.serial, cfg.samplerate/1e6, cfg.channels,
            cfg.limit ? "" : ", continuous", cfg.limit ? "" : tty ? "Enter or Ctrl-C to stop." : "Ctrl-C to stop.");
    {
        double last = t_start;
        uint64_t last_bytes[NUNITS] = { 0, 0 };
        while (!(atomic_load(&units[LEADER].usb_done) && atomic_load(&units[FOLLOWER].usb_done))) {
            if (sig_stop && !atomic_load(&stop_flag)) {
                stopped_by = "user";
                atomic_store(&stop_flag, 1);
            }
            if (tty) {
                struct pollfd p = { 0, POLLIN, 0 };
                if (poll(&p, 1, 100) > 0) {
                    char line[256];
                    if (!fgets(line, sizeof(line), stdin))
                        tty = 0;
                    if (!atomic_load(&stop_flag)) {
                        stopped_by = "user";
                        atomic_store(&stop_flag, 1);
                    }
                }
            } else {
                sleep_ms(100);
            }
            uint64_t total = atomic_load(&units[LEADER].bytes) + atomic_load(&units[FOLLOWER].bytes);
            if (!cfg.limit && total + DISK_MARGIN > disk_free && !atomic_load(&stop_flag)) {
                stopped_by = "disk-space";
                atomic_store(&stop_flag, 1);
            }
            double now = slogic_time();
            if (now - last >= 1.0) {
                fprintf(stderr, "%s%6.1fs", tty ? "\r" : "", now - t_start);
                for (int k = 0; k < NUNITS; k++) {
                    struct unit *u = &units[k];
                    uint64_t b = atomic_load(&u->bytes);
                    uint64_t fill = atomic_load(&u->ring.head) - atomic_load(&u->ring.tail);
                    fprintf(stderr, "  %s %6.1f MB/s (buffer %3.0f%%)", role_name[k], (b - last_bytes[k])/(now - last)/1e6,
                            100.0*fill/u->ring.size);
                    last_bytes[k] = b;
                }
                fprintf(stderr, "%s", tty ? "  " : "\n");
                last = now;
            }
        }
        if (tty)
            fprintf(stderr, "\n");
    }
    t_capture = slogic_time() - t_start;

stop:
    atomic_store(&stop_flag, 1);
    for (int k = 0; k < NUNITS; k++)
        if (units[k].usb_running)
            pthread_join(units[k].usb_thread, NULL);
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        atomic_store(&u->usb_done, 1);
        if (u->writer_running)
            pthread_join(u->writer_thread, NULL);
        if (u->fd >= 0)
            close(u->fd);
        u->fd = -1;
    }
    if (!units[LEADER].usb_running || !units[FOLLOWER].usb_running)
        goto out; /* Never started: no capture. */

    /* Sync timestamps, alignment. */
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        slogic_read32(u->dev, SLOGIC_SYNC_STATUS, &u->status_after);
        slogic_read64(u->dev, SLOGIC_SYNC_START_CYCLE, &u->start_cycle);
        slogic_read64(u->dev, SLOGIC_SYNC_STROBE_CYCLE, &u->strobe_cycle);
        u->strobe_pos = (int64_t)(u->strobe_cycle - u->start_cycle)*(int64_t)units[k].info.ratio +
                        SLOGIC_SYNC_STATUS_BIT(u->status_after);
    }
    int strobes = (units[LEADER].status_after & SLOGIC_SYNC_STATUS_SEEN) &&
                  (units[FOLLOWER].status_after & SLOGIC_SYNC_STATUS_SEEN);
    int64_t ratio    = units[LEADER].info.ratio ? units[LEADER].info.ratio : 8;
    int64_t raw      = units[FOLLOWER].strobe_pos - units[LEADER].strobe_pos - latency;
    int64_t offset   = ratio*floor_div(raw + ratio/2, ratio);
    int64_t residual = raw - offset;
    if (verify)
        for (int k = 0; k < NUNITS; k++)
            verify_counter(&units[k]);

    /* Validity. */
    char reasons[16][200];
    int nreasons = 0;
#define REASON(...) do { if (nreasons < 16) snprintf(reasons[nreasons++], sizeof(reasons[0]), __VA_ARGS__); } while (0)
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        const char *n = role_name[k];
        uint64_t bytes = atomic_load(&u->bytes);
        if (u->final.overflow || u->read_error == SLOGIC_ERR_OVERFLOW)
            REASON("%s: capture overflow (data lost in the unit)", n);
        if (u->host_overflow)
            REASON("%s: RAM ring full (data dropped: disk too slow or --buffer too small)", n);
        if (u->read_error && u->read_error != SLOGIC_ERR_OVERFLOW)
            REASON("%s: stream error: %s", n, slogic_strerror(u->read_error));
        if (!u->final_ok)
            REASON("%s: capture status unreadable at the end", n);
        if (cfg.limit && bytes != unit_bytes && strcmp(stopped_by, "user"))
            REASON("%s: %llu bytes of %llu", n, (unsigned long long)bytes, (unsigned long long)unit_bytes);
        if (!cfg.limit && u->ended)
            REASON("%s: the stream ended by itself", n);
        if (u->write_errno)
            REASON("%s: write error: %s", n, strerror(u->write_errno));
        else if (u->written != bytes)
            REASON("%s: %llu bytes written of %llu", n, (unsigned long long)u->written, (unsigned long long)bytes);
        if (!(u->status_after & SLOGIC_SYNC_STATUS_SEEN))
            REASON("%s: strobe not seen%s", n, k == FOLLOWER ? " (CLK1 wired?)" : "");
        if (u->verified && (u->verify_errors || u->verify_samples*cfg.channels/8 != u->written))
            REASON("%s: counter check: %llu errors in %llu samples (first at %llu)", n,
                   (unsigned long long)u->verify_errors, (unsigned long long)u->verify_samples,
                   (unsigned long long)u->verify_first);
    }
    if (units[FOLLOWER].lock_lost || !(units[FOLLOWER].status_after & SLOGIC_SYNC_STATUS_LOCKED))
        REASON("follower: sample PLL lost its lock on the leader's reference");
    if (nreasons && !strcmp(stopped_by, "limit"))
        stopped_by = "error";
    char warnings[4][200];
    int nwarnings = 0;
    if (strobes && (residual > 1 || residual < -1) && nwarnings < 4)
        snprintf(warnings[nwarnings++], sizeof(warnings[0]), "strobe residual %+lld base samples: measure the "
                 "latency again (wiring changed?)", (long long)residual);
    int valid = !nreasons;

    /* Sidecar. */
    FILE *f = fopen(tmp_path, "w");
    if (!f) {
        perror(tmp_path);
        goto out;
    }
    char created[32], host[256] = "";
    strftime(created, sizeof(created), "%Y-%m-%dT%H:%M:%SZ", gmtime(&wall));
    gethostname(host, sizeof(host) - 1);
    fprintf(f, "{\n  \"format\": \"slogic16u3-sync-capture\",\n  \"format_version\": 1,\n");
    fprintf(f, "  \"tool\": \"slogic16u3_sync_record " SLOGIC_VERSION_STRING "\",\n");
    fprintf(f, "  \"valid\": %s,\n  \"invalid_reasons\": [", valid ? "true" : "false");
    for (int i = 0; i < nreasons; i++) {
        fprintf(f, "%s\n    ", i ? "," : "");
        json_str(f, reasons[i]);
    }
    fprintf(f, "%s],\n  \"warnings\": [", nreasons ? "\n  " : "");
    for (int i = 0; i < nwarnings; i++) {
        fprintf(f, "%s\n    ", i ? "," : "");
        json_str(f, warnings[i]);
    }
    fprintf(f, "%s],\n", nwarnings ? "\n  " : "");
    fprintf(f, "  \"created_utc\": \"%s\",\n  \"host\": ", created);
    json_str(f, host);
    fprintf(f, ",\n  \"samplerate\": %llu,\n  \"channels\": %u,\n  \"sample_format\": \"%s\",\n",
            (unsigned long long)cfg.samplerate, cfg.channels, sample_format(cfg.channels));
    fprintf(f, "  \"pattern\": \"%s\",\n  \"base_rate\": %llu,\n  \"divider\": %u,\n",
            cfg.pattern == SLOGIC_PATTERN_COUNTER ? "counter" : "inputs",
            (unsigned long long)units[LEADER].info.base_rate, divider);
    if (cfg.limit)
        fprintf(f, "  \"requested_samples\": %llu,\n", (unsigned long long)cfg.limit);
    else
        fprintf(f, "  \"requested_samples\": null,\n");
    fprintf(f, "  \"stopped_by\": \"%s\",\n  \"duration_s\": %.3f,\n", stopped_by, t_capture);
    fprintf(f, "  \"sync\": {\n    \"latency_base_samples\": %d,\n", latency);
    if (strobes)
        fprintf(f, "    \"offset_base_samples\": %lld,\n    \"offset_samples\": %.4f,\n"
                   "    \"raw_offset_base_samples\": %lld,\n    \"strobe_residual_base_samples\": %lld,\n",
                (long long)offset, (double)offset/divider, (long long)raw, (long long)residual);
    else
        fprintf(f, "    \"offset_base_samples\": null,\n    \"offset_samples\": null,\n"
                   "    \"raw_offset_base_samples\": null,\n    \"strobe_residual_base_samples\": null,\n");
    fprintf(f, "    \"mapping\": \"leader sample i <-> follower sample i + offset_samples\",\n"
               "    \"strobe_position\": \"(strobe_cycle - start_cycle)*8 + strobe_bit, base samples\"\n  },\n");
    fprintf(f, "  \"units\": {\n");
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        fprintf(f, "    \"%s\": {\n      \"serial\": ", role_name[k]);
        json_str(f, u->info.serial);
        fprintf(f, ",\n      \"ident\": ");
        json_str(f, u->info.ident);
        fprintf(f, ",\n      \"gateware_version\": \"%u.%u\",\n      \"usb_speed_mbps\": %d,\n",
                u->info.version >> 16, u->info.version & 0xffff, u->info.usb_speed);
        fprintf(f, "      \"file\": ");
        json_str(f, u->name);
        fprintf(f, ",\n      \"bytes\": %llu,\n      \"samples\": %llu,\n      \"unit_samples\": %llu,\n",
                (unsigned long long)u->written, (unsigned long long)(u->written*8/cfg.channels),
                (unsigned long long)u->final.samples);
        fprintf(f, "      \"overflow\": %s,\n      \"ram_overflow\": %s,\n      \"stream_error\": ",
                u->final.overflow || u->read_error == SLOGIC_ERR_OVERFLOW ? "true" : "false",
                u->host_overflow ? "true" : "false");
        if (u->read_error && u->read_error != SLOGIC_ERR_OVERFLOW)
            json_str(f, slogic_strerror(u->read_error));
        else
            fprintf(f, "null");
        fprintf(f, ",\n      \"write_error\": ");
        if (u->write_errno)
            json_str(f, strerror(u->write_errno));
        else
            fprintf(f, "null");
        fprintf(f, ",\n      \"ring_max_fill\": %.4f,\n", (double)u->ring.max_fill/u->ring.size);
        fprintf(f, "      \"start_cycle\": %llu,\n      \"strobe_cycle\": %llu,\n      \"strobe_bit\": %u,\n",
                (unsigned long long)u->start_cycle, (unsigned long long)u->strobe_cycle,
                SLOGIC_SYNC_STATUS_BIT(u->status_after));
        fprintf(f, "      \"strobe_seen\": %s,\n      \"strobe_base_samples\": %lld,\n      \"strobe_sample\": %.4f,\n",
                u->status_after & SLOGIC_SYNC_STATUS_SEEN ? "true" : "false", (long long)u->strobe_pos,
                (double)u->strobe_pos/divider);
        fprintf(f, "      \"locked_before\": %s,\n      \"locked_after\": %s,\n      \"lock_lost\": %s,\n",
                u->status_before & SLOGIC_SYNC_STATUS_LOCKED ? "true" : "false",
                u->status_after & SLOGIC_SYNC_STATUS_LOCKED ? "true" : "false", u->lock_lost ? "true" : "false");
        if (u->verified)
            fprintf(f, "      \"verify\": { \"samples\": %llu, \"errors\": %llu, \"first_error\": %llu }\n",
                    (unsigned long long)u->verify_samples, (unsigned long long)u->verify_errors,
                    (unsigned long long)u->verify_first);
        else
            fprintf(f, "      \"verify\": null\n");
        fprintf(f, "    }%s\n", k + 1 < NUNITS ? "," : "");
    }
    fprintf(f, "  },\n  \"meta\": %s,\n  \"info\": {", meta ? meta : "null");
    for (int i = 0; i < nsets; i++) {
        char key[256];
        const char *eq = strchr(sets[i], '=');
        snprintf(key, sizeof(key), "%.*s", (int)(eq - sets[i]), sets[i]);
        fprintf(f, "%s\n    ", i ? "," : "");
        json_str(f, key);
        fprintf(f, ": ");
        json_str(f, eq + 1);
    }
    fprintf(f, "%s}\n}\n", nsets ? "\n  " : "");
    if (fflush(f) || fsync(fileno(f)) || fclose(f) || rename(tmp_path, json_path)) {
        perror(json_path);
        goto out;
    }

    /* Summary. */
    for (int k = 0; k < NUNITS; k++) {
        struct unit *u = &units[k];
        fprintf(stderr, "%-6s %-12s %8.3f GB  %6.1f MB/s  buffer max %3.0f%%  file %s\n", role_name[k],
                u->info.serial, u->written/1e9, t_capture > 0 ? atomic_load(&u->bytes)/t_capture/1e6 : 0.0,
                100.0*u->ring.max_fill/u->ring.size, u->path);
    }
    if (strobes)
        fprintf(stderr, "alignment: leader sample i <-> follower sample i + %g (%lld base samples, latency %d, "
                "strobe residual %+lld)\n", (double)offset/divider, (long long)offset, latency, (long long)residual);
    for (int i = 0; i < nwarnings; i++)
        fprintf(stderr, "WARNING: %s\n", warnings[i]);
    for (int i = 0; i < nreasons; i++)
        fprintf(stderr, "INVALID: %s\n", reasons[i]);
    fprintf(stderr, "%s: %s\n", valid ? "Capture valid" : "Capture INVALID", json_path);
    exit_code = valid ? 0 : 2;

out:
    for (int k = 0; k < NUNITS; k++) {
        if (units[k].fd >= 0)
            close(units[k].fd);
        ring_free(&units[k].ring);
        if (units[k].dev)
            slogic_close(units[k].dev);
    }
    free(meta);
    return exit_code;
}
