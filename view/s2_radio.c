/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_radio.c — Async Linux usbfs USB 3.0 SuperSpeed client for standalone Sparrow2 ap_ofdm.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "s2_radio.h"
#include "radio.h"
#include "tg_contract.h"
#include "../hook/s2/s2_l1c_amt_lite.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#define S2_DSP_BOOT_ADDR  0x73340000u
#define S2_DSP_STAGE_ADDR 0x73350000u
#define S2_RING_SLOTS     128u /* 128 x 32 syms = 4096 syms (~160 ms @ 27 MS/s) */
#define S2_NURBS          8

typedef struct {
    int             fd;
    unsigned int    iface;
    int             amt_lite;
    int             streaming;
    volatile int    stop_req;
    int             thread_started;
    pthread_t       th;

    uint8_t        *ring;      /* S2_RING_SLOTS * S2_DEMOD_CHUNK_SZ */
    uint32_t        head;      /* producer slot */
    uint32_t        tail;      /* consumer slot */
    pthread_mutex_t mu;
    pthread_cond_t  cv;

    s2_radio_stats_t st;
    struct s2_ofdm_telem telem;
    int             have_telem;
} s2_state_t;

static s2_state_t g_s2 = { .fd = -1 };

static int usb_find_s2(char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    path[0] = '\0';
    for (struct dirent *e; d && !path[0] && (e = readdir(d));) {
        long v[4];
        static const char *const F[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        for (int i = 0; i < 4; i++) {
            char p[300], b[16] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, F[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            v[i] = n > 0 ? strtol(b, NULL, i < 2 ? 16 : 10) : -1;
        }
        if (v[0] == S2_USB_PROTO_VID && v[1] == S2_USB_PROTO_PID)
            snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", v[2], v[3]);
    }
    if (d) closedir(d);
    return path[0] != '\0';
}

int s2_radio_present(void) {
    char path[64];
    return usb_find_s2(path);
}

static int bulk_xfer(int fd, unsigned int ep, void *buf, unsigned int len, unsigned int timeout_ms) {
    struct usbdevfs_bulktransfer b = {
        .ep = ep,
        .len = len,
        .timeout = timeout_ms,
        .data = buf,
    };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static int s2_rpc(int fd, uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                  struct s2_usb_rsp *rsp, void *extra_buf, uint32_t extra_cap) {
    struct s2_usb_cmd cmd = {
        .magic = S2_USB_PROTO_MAGIC,
        .op    = op,
        .a0    = a0,
        .a1    = a1,
        .a2    = a2,
        .a3    = a3,
    };
    if (bulk_xfer(fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 2000u) != (int)sizeof cmd) return -1;
    struct s2_usb_rsp tmp;
    memset(&tmp, 0, sizeof tmp);
    int n = bulk_xfer(fd, S2_USB_EP_IN, &tmp, sizeof tmp, 5000u);
    if (n != (int)sizeof tmp || tmp.magic != S2_USB_PROTO_MAGIC || tmp.op != op) return -2;
    if (rsp) *rsp = tmp;
    if (tmp.extra_len > 0u) {
        uint32_t want = tmp.extra_len;
        uint8_t *dst = (uint8_t *)extra_buf;
        uint32_t got = 0u;
        uint8_t sink[1024];
        while (got < want) {
            uint32_t rem = want - got;
            uint32_t chunk = (dst && got < extra_cap)
                           ? ((rem > extra_cap - got) ? (extra_cap - got) : rem)
                           : ((rem > sizeof sink) ? (uint32_t)sizeof sink : rem);
            if (chunk > 16384u) chunk = 16384u;
            void *p = (dst && got < extra_cap) ? (void *)(dst + got) : (void *)sink;
            int r = bulk_xfer(fd, S2_USB_EP_IN, p, chunk, 5000u);
            if (r <= 0) return -3;
            got += (uint32_t)r;
        }
    }
    return 0;
}

static int s2_mem_write(int fd, uint32_t dst_addr, const void *src, uint32_t len) {
    uint32_t aligned = (len + 3u) & ~3u;
    if (aligned == 0u || aligned > 0x00040000u) return -1;
    uint8_t *buf = (uint8_t *)calloc(1u, aligned);
    if (!buf) return -1;
    memcpy(buf, src, len);

    struct s2_usb_rsp rsp;
    int rc = s2_rpc(fd, S2_USB_OP_MEM_WRITE, dst_addr, aligned, 0u, 0u, &rsp, NULL, 0u);
    if (rc != 0 || rsp.status != 0u) { free(buf); return -2; }

    uint32_t off = 0u;
    while (off < aligned) {
        uint32_t chunk = (aligned - off > 16384u) ? 16384u : (aligned - off);
        if (bulk_xfer(fd, S2_USB_EP_OUT, buf + off, chunk, 5000u) != (int)chunk) {
            free(buf);
            return -3;
        }
        off += chunk;
    }
    free(buf);

    memset(&rsp, 0, sizeof rsp);
    int n = bulk_xfer(fd, S2_USB_EP_IN, &rsp, sizeof rsp, 5000u);
    if (n != (int)sizeof rsp || rsp.magic != S2_USB_PROTO_MAGIC ||
        rsp.op != S2_USB_OP_MEM_WRITE || rsp.status != 0u) {
        return -4;
    }
    return 0;
}

static uint8_t *read_file_all(const char *path, size_t max_bytes, size_t *out_len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size <= 0 || (size_t)st.st_size > max_bytes) {
        close(fd);
        return NULL;
    }
    size_t sz = (size_t)st.st_size;
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) { close(fd); return NULL; }
    size_t got = 0u;
    while (got < sz) {
        ssize_t n = read(fd, buf + got, sz - got);
        if (n <= 0) { free(buf); close(fd); return NULL; }
        got += (size_t)n;
    }
    close(fd);
    *out_len = sz;
    return buf;
}

int s2_radio_open(const char *dsp_boot_path, const char *dsp_rpc_path) {
    if (g_s2.fd >= 0) s2_radio_close();
    char path[64];
    if (!usb_find_s2(path)) {
        fprintf(stderr, "s2_radio: device 1209:5332 not found\n");
        return -1;
    }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "s2_radio: open(%s): %s\n", path, strerror(errno));
        return -1;
    }
    unsigned int iface = 0u;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) != 0) {
        fprintf(stderr, "s2_radio: claim interface 0 failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }

    memset(&g_s2, 0, sizeof g_s2);
    g_s2.fd = fd;
    g_s2.iface = iface;
    pthread_mutex_init(&g_s2.mu, NULL);
    pthread_cond_init(&g_s2.cv, NULL);

    /* Detect standalone L1C AMT Lite mailbox at 0x71200000 before checking CP <-> stock L1C IPC. */
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    if (s2_rpc(fd, S2_USB_OP_READ32, S2_AMT_LITE_MAILBOX_GLOBAL, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 &&
        rsp.status == 0u && rsp.v0 == S2_AMT_LITE_MAGIC) {
        g_s2.amt_lite = 1;
        if (s2_rpc(fd, S2_USB_OP_PING, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
            g_s2.st.usb_speed = rsp.v2 >> 16;
        }
        if (s2_rpc(fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_QUERY, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: L1C AMT Lite QUERY failed (st=0x%08x)\n", rsp.status);
            s2_radio_close();
            return -1;
        }
        fprintf(stderr, "s2_radio: L1C AMT Lite detected (speed=%u state=%u lo=%u kHz rc=%d)\n",
                g_s2.st.usb_speed, rsp.v0, rsp.v1, (int32_t)rsp.v3);
    } else {
        /* Wait up to 3 s for CP <-> stock L1C IPC handshake to report ready. */
        int ipc_ok = 0;
        for (int i = 0; i < 60; i++) {
            if (s2_rpc(fd, S2_USB_OP_PING, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
                g_s2.st.usb_speed = rsp.v2 >> 16;
                if ((rsp.v2 & 0xffffu) != 0u) { ipc_ok = 1; break; }
            }
            usleep(50000);
        }
        if (!ipc_ok) {
            fprintf(stderr, "s2_radio: CP <-> L1C IPC not ready (v2=0x%08x v3=0x%08x)\n", rsp.v2, rsp.v3);
            s2_radio_close();
            return -1;
        }
        fprintf(stderr, "s2_radio: PING ok (speed=%u, cp_hb=%u)\n", g_s2.st.usb_speed, rsp.v3);
    }

    /* Upload clean-room dsp_boot.bin -> 0x73340000 and dsp_rpc.bin -> 0x73350000. */
    size_t boot_sz = 0u, rpc_sz = 0u;
    uint8_t *boot_buf = read_file_all(dsp_boot_path, 4096u, &boot_sz);
    uint8_t *rpc_buf  = boot_buf ? read_file_all(dsp_rpc_path, 0x40000u, &rpc_sz) : NULL;
    if (!boot_buf || !rpc_buf) {
        fprintf(stderr, "s2_radio: cannot read DSP assets (%s, %s)\n", dsp_boot_path, dsp_rpc_path);
        free(boot_buf); free(rpc_buf);
        s2_radio_close();
        return -1;
    }
    int w_ok = (s2_mem_write(fd, S2_DSP_BOOT_ADDR, boot_buf, (uint32_t)boot_sz) == 0) &&
               (s2_mem_write(fd, S2_DSP_STAGE_ADDR, rpc_buf, (uint32_t)rpc_sz) == 0);
    free(boot_buf);
    free(rpc_buf);
    if (!w_ok) {
        fprintf(stderr, "s2_radio: DSP asset upload failed\n");
        s2_radio_close();
        return -1;
    }

    if (s2_rpc(fd, S2_USB_OP_DSP_BOOT, 1u, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: DSP_BOOT failed (st=0x%08x magic=0x%08x)\n", rsp.status, rsp.v0);
        s2_radio_close();
        return -1;
    }
    fprintf(stderr, "s2_radio: CEVA-XC DSP booted in %.1f us (magic=0x%08x)\n",
            (double)rsp.v1 / 416.0, rsp.v0);

    if (!g_s2.amt_lite) {
        if (s2_rpc(fd, S2_USB_OP_AMT_MODE, 1u, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT_MODE(1) failed (st=0x%08x)\n", rsp.status);
            s2_radio_close();
            return -1;
        }
    }

    g_s2.ring = (uint8_t *)malloc((size_t)S2_RING_SLOTS * S2_DEMOD_CHUNK_SZ);
    if (!g_s2.ring) {
        s2_radio_close();
        return -1;
    }
    return 0;
}

int s2_radio_tune(int freq_mhz, int band_narrow, int two_ant, int gain_db, int use_nco, int do_iqmc) {
    if (g_s2.fd < 0 || g_s2.streaming) return -1;
    struct s2_usb_rsp rsp;

    if (g_s2.amt_lite) {
        const uint32_t ant_mask = two_ant ? 0x0cu : 0x04u;
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_QUERY, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite QUERY failed st=0x%08x\n", rsp.status);
            return -1;
        }
        if (rsp.v0 == S2_AMT_LITE_RUNNING) {
            (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_STOP, 0u, 0u, 0u, &rsp, NULL, 0u);
        }
        if (rsp.v3 == 0xffffffffu) {
            if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_SET_CALIBRATION, 0u, 16u, 0u, &rsp, NULL, 0u) != 0 ||
                rsp.status != 0u) {
                fprintf(stderr, "s2_radio: AMT Lite SET_CALIBRATION failed st=0x%08x\n", rsp.status);
                return -1;
            }
        }
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_CONFIGURE,
                   (uint32_t)freq_mhz * 1000u, ant_mask, (uint32_t)(int32_t)gain_db, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite CONFIGURE(%d MHz) failed st=0x%08x\n", freq_mhz, rsp.status);
            return -1;
        }
        if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_START, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            fprintf(stderr, "s2_radio: AMT Lite START failed st=0x%08x\n", rsp.status);
            return -1;
        }
        if (!use_nco) {
            (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_SET_NCO, 0u, 0u, 0u, &rsp, NULL, 0u);
        }
        usleep(5000);
        fprintf(stderr, "s2_radio: AMT Lite tuned %d MHz (lo=%u kHz, nco_step=0x%08x, 27.0 MS/s, %d-ant, gain=%d dB, nco=%d)\n",
                freq_mhz, rsp.v1, rsp.v2, two_ant ? 2 : 1, gain_db, use_nco);
        return 0;
    }

    int nf_i = (int)llround((double)freq_mhz - 5470.5) + 0x08ec;
    if (nf_i < 0x08ec || nf_i > 0x0adf) {
        fprintf(stderr, "s2_radio: freq %d MHz out of Band 4 range\n", freq_mhz);
        return -1;
    }
    const uint32_t nf = (uint32_t)nf_i;
    const double actual_mhz = 5470.5 + (double)(nf - 0x08ecu);
    const double nco_hz = use_nco ? ((actual_mhz - (double)freq_mhz) * 1e6) : 0.0;
    const uint32_t nco_step = (use_nco && fabs(nco_hz) > 10.0)
                            ? (uint32_t)(int64_t)llround((nco_hz / 247000000.0) * 4294967296.0)
                            : 0u;
    const uint32_t fs_hz = band_narrow ? 17000000u : 27000000u;
    const uint32_t filt_flags = two_ant ? 7u : 3u; /* ChFIR bypass + HW DCOC [+ BW5_2ANT] */

    (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    if (do_iqmc) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_SET_IQMC, 0u, 0x08000000u, 0x000401ffu, 0u, &rsp, NULL, 0u);
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_RESAMP_WRITE, fs_hz, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: RXDFE_RESAMP_WRITE(%u) failed st=0x%08x\n", fs_hz, rsp.status);
        return -1;
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_SET_RX_FILTER, 0x00014000u, filt_flags, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: SET_RX_FILTER failed st=0x%08x\n", rsp.status);
        return -1;
    }
    if (s2_rpc(g_s2.fd, S2_USB_OP_AMT_TUNE, nf, 0x0c05u, 0x0cu, (uint32_t)gain_db, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        fprintf(stderr, "s2_radio: AMT_TUNE(%d MHz, nf=0x%x) failed st=0x%08x\n", freq_mhz, nf, rsp.status);
        return -1;
    }
    if (do_iqmc) {
        if (s2_rpc(g_s2.fd, S2_USB_OP_AUTO_IQMC, 0x0cu, 16384u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
            fprintf(stderr, "s2_radio: HW AUTO_IQMC ok A2(w5=%+d w6=0x%04x) A3(w5=%+d w6=0x%04x)\n",
                    (int)(int16_t)(rsp.v0 & 0xffffu), (unsigned)(rsp.v0 >> 16),
                    (int)(int16_t)(rsp.v1 & 0xffffu), (unsigned)(rsp.v1 >> 16));
        }
    }
    if (nco_step != 0u) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, nco_step, 1u, 0u, 0u, &rsp, NULL, 0u);
    }
    usleep(5000); /* let L1C latch live IQMC + atomic NCO */
    fprintf(stderr, "s2_radio: tuned %d MHz (LO=%.1f MHz, NCO=%+.0f Hz, fs=%.1f MS/s, %d-ant, gain=%d dB)\n",
            freq_mhz, actual_mhz, nco_hz, (double)fs_hz / 1e6, two_ant ? 2 : 1, gain_db);
    return 0;
}

static void send_midstream_stop(int fd) {
    struct s2_usb_cmd cmd = {
        .magic = S2_USB_PROTO_MAGIC,
        .op    = S2_USB_OP_DSP_HALT,
    };
    (void)bulk_xfer(fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 250u);
}

int s2_radio_gain(int gain_db, int two_ant) {
    if (g_s2.fd < 0) return -1;
    uint32_t ant_mask = two_ant ? 0x0cu : 0x04u;
    if (g_s2.streaming) {
        struct s2_usb_cmd cmd = {
            .magic = S2_USB_PROTO_MAGIC,
            .op    = S2_USB_OP_SET_GAIN,
            .a0    = ant_mask,
            .a1    = (uint32_t)(int32_t)gain_db,
            .a2    = 0u, /* hardware one-shot 0x000100ac latch */
            .a3    = 0u,
        };
        return bulk_xfer(g_s2.fd, S2_USB_EP_OUT, &cmd, sizeof cmd, 250u) == (int)sizeof cmd ? 0 : -1;
    }
    struct s2_usb_rsp rsp;
    return (s2_rpc(g_s2.fd, S2_USB_OP_SET_GAIN, ant_mask, (uint32_t)(int32_t)gain_db, 0u, 0u, &rsp, NULL, 0u) == 0 &&
            rsp.status == 0u) ? 0 : -1;
}

static void *s2_reader_fn(void *arg) {
    (void)arg;
    const struct sched_param sp = { .sched_priority = 10 };
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    uint8_t *urb_mem = (uint8_t *)malloc((size_t)S2_NURBS * S2_DEMOD_CHUNK_SZ);
    if (!urb_mem) {
        pthread_mutex_lock(&g_s2.mu);
        g_s2.st.failed = 1;
        pthread_cond_broadcast(&g_s2.cv);
        pthread_mutex_unlock(&g_s2.mu);
        return NULL;
    }

    struct usbdevfs_urb urbs[S2_NURBS];
    int active[S2_NURBS];
    memset(active, 0, sizeof active);
    int inflight = 0, fail = 0, stop_sent = 0;
    uint64_t stop_deadline = 0u, last_rx = now_us();

    for (int i = 0; i < S2_NURBS; i++) {
        memset(&urbs[i], 0, sizeof urbs[i]);
        urbs[i].type          = USBDEVFS_URB_TYPE_BULK;
        urbs[i].endpoint      = S2_USB_EP_IN;
        urbs[i].buffer        = urb_mem + (size_t)i * S2_DEMOD_CHUNK_SZ;
        urbs[i].buffer_length = (int)S2_DEMOD_CHUNK_SZ;
        urbs[i].usercontext   = (void *)(uintptr_t)i;
        if (ioctl(g_s2.fd, USBDEVFS_SUBMITURB, &urbs[i]) != 0) { fail = 1; break; }
        active[i] = 1;
        inflight++;
    }

    while (!fail && inflight > 0) {
        if (!stop_sent && g_s2.stop_req) {
            send_midstream_stop(g_s2.fd);
            stop_sent = 1;
            stop_deadline = now_us() + 150000u;
        }
        int poll_ms = 50;
        if (stop_sent) {
            uint64_t now = now_us();
            if (now >= stop_deadline) break;
            poll_ms = (int)((stop_deadline - now) / 1000u) + 1;
        } else if (now_us() > last_rx + 3000000u) {
            fprintf(stderr, "s2_radio: stream timeout\n");
            fail = 1;
            break;
        }

        struct pollfd pfd = { .fd = g_s2.fd, .events = POLLOUT };
        int prc = poll(&pfd, 1, poll_ms);
        if (prc < 0) { if (errno == EINTR) continue; fail = 1; break; }
        if (prc == 0) continue;

        struct usbdevfs_urb *reaped = NULL;
        if (ioctl(g_s2.fd, USBDEVFS_REAPURBNDELAY, &reaped) != 0) {
            if (errno == EAGAIN) continue;
            fail = 1;
            break;
        }
        int idx = (int)(uintptr_t)reaped->usercontext;
        if (idx >= 0 && idx < S2_NURBS) active[idx] = 0;
        inflight--;

        if (reaped->status != 0) {
            if (stop_sent) continue;
            fprintf(stderr, "s2_radio: URB error %d\n", reaped->status);
            fail = 1;
            break;
        }
        last_rx = now_us();

        if ((size_t)reaped->actual_length == S2_DEMOD_CHUNK_SZ) {
            pthread_mutex_lock(&g_s2.mu);
            uint32_t used = g_s2.head - g_s2.tail;
            if (used < S2_RING_SLOTS) {
                uint32_t slot = g_s2.head & (S2_RING_SLOTS - 1u);
                memcpy(g_s2.ring + (size_t)slot * S2_DEMOD_CHUNK_SZ, reaped->buffer, S2_DEMOD_CHUNK_SZ);
                g_s2.head++;
                g_s2.st.chunks++;
                g_s2.st.syms += S2_DEMOD_CHUNK_SYMS;
                pthread_cond_signal(&g_s2.cv);
            } else {
                g_s2.st.ring_drops++;
            }
            pthread_mutex_unlock(&g_s2.mu);
        }

        if (!stop_sent && !g_s2.stop_req) {
            reaped->buffer_length = (int)S2_DEMOD_CHUNK_SZ;
            reaped->actual_length = 0;
            reaped->status = 0;
            if (ioctl(g_s2.fd, USBDEVFS_SUBMITURB, reaped) != 0) { fail = 1; break; }
            if (idx >= 0 && idx < S2_NURBS) active[idx] = 1;
            inflight++;
        }
    }

    for (int i = 0; i < S2_NURBS; i++) {
        if (active[i]) (void)ioctl(g_s2.fd, USBDEVFS_DISCARDURB, &urbs[i]);
    }
    uint64_t disc_dl = now_us() + 120000u;
    while (inflight > 0 && now_us() < disc_dl) {
        struct usbdevfs_urb *reaped = NULL;
        if (ioctl(g_s2.fd, USBDEVFS_REAPURBNDELAY, &reaped) == 0) inflight--;
        else usleep(1000);
    }

    free(urb_mem);
    pthread_mutex_lock(&g_s2.mu);
    if (fail) g_s2.st.failed = 1;
    pthread_cond_broadcast(&g_s2.cv);
    pthread_mutex_unlock(&g_s2.mu);
    return NULL;
}

int s2_radio_start(int two_ant, int auto_fe) {
    if (g_s2.fd < 0 || g_s2.streaming) return -1;
    uint32_t a0 = (two_ant ? 0x0cu : 0x04u)
                | S2_FFT_FLAG_SHL3
                | (auto_fe ? S2_FFT_FLAG_AUTO_FE : 0u);
    struct s2_usb_rsp rsp;
    if (s2_rpc(g_s2.fd, S2_USB_OP_DEMOD_STREAM, a0, 1u, 0xfffffffeu, (24u << 16) | 1056u, &rsp, NULL, 0u) != 0 ||
        rsp.status != 0u) {
        fprintf(stderr, "s2_radio: DEMOD_STREAM start failed st=0x%08x\n", rsp.status);
        return -1;
    }

    pthread_mutex_lock(&g_s2.mu);
    g_s2.head = g_s2.tail = 0u;
    g_s2.stop_req = 0;
    g_s2.st.failed = 0;
    g_s2.st.chunks = 0u;
    g_s2.st.syms = 0u;
    g_s2.st.ring_drops = 0u;
    g_s2.streaming = 1;
    pthread_mutex_unlock(&g_s2.mu);

    if (pthread_create(&g_s2.th, NULL, s2_reader_fn, NULL) != 0) {
        g_s2.streaming = 0;
        send_midstream_stop(g_s2.fd);
        return -1;
    }
    g_s2.thread_started = 1;
    return 0;
}

const struct s2_ofdm_sym_pkt *s2_radio_next(int timeout_ms, size_t *out_count) {
    pthread_mutex_lock(&g_s2.mu);
    if (g_s2.tail == g_s2.head && g_s2.streaming && !g_s2.st.failed) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec  += timeout_ms / 1000;
        ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&g_s2.cv, &g_s2.mu, &ts);
    }
    if (g_s2.tail == g_s2.head) {
        pthread_mutex_unlock(&g_s2.mu);
        if (out_count) *out_count = 0u;
        return NULL;
    }
    uint32_t slot = g_s2.tail & (S2_RING_SLOTS - 1u);
    const struct s2_ofdm_sym_pkt *p =
        (const struct s2_ofdm_sym_pkt *)(g_s2.ring + (size_t)slot * S2_DEMOD_CHUNK_SZ);
    pthread_mutex_unlock(&g_s2.mu);
    if (out_count) *out_count = S2_DEMOD_CHUNK_SYMS;
    return p;
}

void s2_radio_done(void) {
    pthread_mutex_lock(&g_s2.mu);
    if (g_s2.tail != g_s2.head) g_s2.tail++;
    pthread_mutex_unlock(&g_s2.mu);
}

void s2_radio_stats(s2_radio_stats_t *out) {
    if (!out) return;
    pthread_mutex_lock(&g_s2.mu);
    *out = g_s2.st;
    pthread_mutex_unlock(&g_s2.mu);
}

int s2_radio_telem(struct s2_ofdm_telem *out) {
    if (!out || g_s2.fd < 0) return -1;
    if (!g_s2.streaming) {
        struct s2_usb_rsp rsp;
        struct s2_ofdm_telem tm;
        if (s2_rpc(g_s2.fd, S2_USB_OP_TELEM, 0u, 0u, 0u, 0u, &rsp, &tm, sizeof tm) == 0 &&
            rsp.status == 0u && tm.magic == S2_OFDM_TELEM_MAGIC) {
            g_s2.telem = tm;
            g_s2.have_telem = 1;
        }
    }
    if (!g_s2.have_telem) return -1;
    *out = g_s2.telem;
    return 0;
}

void s2_radio_stop(void) {
    if (!g_s2.streaming) return;
    g_s2.stop_req = 1;
    if (g_s2.thread_started) {
        pthread_join(g_s2.th, NULL);
        g_s2.thread_started = 0;
    }
    g_s2.streaming = 0;

    if (g_s2.fd >= 0) {
        struct s2_usb_rsp rsp;
        if (s2_rpc(g_s2.fd, S2_USB_OP_DEMOD_STREAM, 0u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0) {
            pthread_mutex_lock(&g_s2.mu);
            g_s2.st.ap_avg_proc_us = rsp.v1;
            g_s2.st.ap_overruns    = rsp.v2 >> 16;
            g_s2.st.ap_max_proc_us = rsp.v2 & 0xffffu;
            g_s2.st.ap_avg_ap_us   = rsp.v3 >> 16;
            g_s2.st.ap_avg_dsp_us  = rsp.v3 & 0xffffu;
            pthread_mutex_unlock(&g_s2.mu);
        }
        struct s2_ofdm_telem tm;
        if (s2_rpc(g_s2.fd, S2_USB_OP_TELEM, 0u, 0u, 0u, 0u, &rsp, &tm, sizeof tm) == 0 &&
            rsp.status == 0u && tm.magic == S2_OFDM_TELEM_MAGIC) {
            g_s2.telem = tm;
            g_s2.have_telem = 1;
        }
    }
}

void s2_radio_close(void) {
    if (g_s2.fd < 0) return;
    s2_radio_stop();
    struct s2_usb_rsp rsp;
    if (g_s2.amt_lite) {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_LITE, S2_AMT_LITE_STOP, 0u, 0u, 0u, &rsp, NULL, 0u);
    } else {
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_NCO_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_RXDFE_RESAMP_WRITE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_SET_RX_FILTER, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
        (void)s2_rpc(g_s2.fd, S2_USB_OP_AMT_MODE, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    }
    (void)s2_rpc(g_s2.fd, S2_USB_OP_DSP_HALT, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    (void)ioctl(g_s2.fd, USBDEVFS_RELEASEINTERFACE, &g_s2.iface);
    close(g_s2.fd);
    g_s2.fd = -1;
    free(g_s2.ring);
    g_s2.ring = NULL;
    pthread_mutex_destroy(&g_s2.mu);
    pthread_cond_destroy(&g_s2.cv);
}
