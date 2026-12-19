/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * entry.c — tinkerglass preload module for OpenOFDM.
 * Runs inside dji_glasses: wires background-clip poll caching, hides O4 UI clutter
 * and keeps the goggles awake while open_ofdm_view holds its run lock.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

#include "tg.h"
#include "tg_open_ofdm_contract.h"
#include "clip_poll.h"
#include "stock_ui.h"
#include "aircraft.h"
#include "record.h"

TG_MOD("open_ofdm");

static const tg_host *g_host;
static char g_lock[256], g_status[256], g_opened[256];

static int view_running(void) {
    if (!g_lock[0]) return 0;
    int fd = open(g_lock, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* The battery the overlay shows; *record: the pilot's switch, -1 not known */
static int read_hud_battery(int *record) {
    *record = -1;
    if (!g_status[0]) return 0;
    int fd = open(g_status, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char buf[512];
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = 0;
    const char *p = strstr(buf, "\nrecord=");
    if (p) *record = atoi(p + 8);
    p = strstr(buf, "hud_battery=");
    return p ? atoi(p + 12) : 0;
}

/* Once each power-on, not once each start of the UI: a pilot who left OpenOFDM stays in DJI's menus */
static int first_of_boot(void) {
    char id[64] = "", was[64] = "";
    int fd = open("/proc/sys/kernel/random/boot_id", O_RDONLY | O_CLOEXEC);
    if (fd < 0 || !g_opened[0]) { if (fd >= 0) close(fd); return 0; }
    ssize_t n = read(fd, id, sizeof id - 1);
    close(fd);
    if (n <= 0) return 0;
    if ((fd = open(g_opened, O_RDONLY | O_CLOEXEC)) >= 0) {
        if (read(fd, was, sizeof was - 1) < 0) was[0] = 0;
        close(fd);
    }
    if (!strcmp(id, was)) return 0;
    if ((fd = open(g_opened, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644)) < 0) return 0;
    const int ok = write(fd, id, (size_t)n) == n;
    close(fd);
    return ok;      /* not noted: rather not at all than again and again */
}

#define OPEN_ROUNDS 40      /* 10 s after the UI is up: DJI's own start-up is through with the radio */
static void open_at_power_on(int on) {
    static int rounds;
    if (rounds > OPEN_ROUNDS || ++rounds <= OPEN_ROUNDS) return;
    char v[8] = "";
    g_host->cfg_get(NULL, "at_start", v, sizeof v);
    if (v[0] != '1' || on || !first_of_boot()) return;
    const int r = ofdm_open_last();
    TG_LOG(g_host, r < 0 ? TG_WARN : TG_INFO, "power-on: %s", r > 0 ? "opening the last channel" :
           r == 0 ? "not opened, analog has the radio" : "the launch request cannot be written");
}

static void *worker(void *arg) {
    (void)arg;
    for (int i = 0; i < 160; i++) {
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            ofdm_record_start(g_host);
            ofdm_stock_ui_start(g_host);
            break;
        }
        usleep(250 * 1000);
    }
    for (;;) {
        const int on = view_running();
        int sw = -1;
        const int batt = on ? read_hud_battery(&sw) : 0;
        ofdm_stock_ui_set(on, batt);
        ofdm_record_step(on, sw);
        open_at_power_on(on);
        usleep(250 * 1000);
    }
    return NULL;
}

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *h) {
    g_host = h;
    char run[200] = "";
    if (h->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0) {
        snprintf(g_lock, sizeof g_lock, "%s/view.lock", run);
        snprintf(g_status, sizeof g_status, "%s/status", run);
    }
    char data[200] = "";
    if (h->path(TG_PATH_KIND_DATA, NULL, data, sizeof data) > 0)
        snprintf(g_opened, sizeof g_opened, "%s/opened-at-boot", data);
    ofdm_clip_poll_start(h);
    ofdm_aircraft_start(h);

    char band[32] = "", gain[16] = "";
    h->cfg_get(NULL, "band", band, sizeof band);
    h->cfg_get(NULL, "gain", gain, sizeof gain);
    TG_LOG(h, TG_INFO, "ready (band=%s, gain=%s dB)", band, gain);

    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    (void)r;
    return 0;
}

__attribute__((visibility("default")))
void tg_mod_changed(int what) {
    if (!g_host || !(what & TG_CHANGED_CONFIG)) return;
    char band[32] = "", gain[16] = "";
    g_host->cfg_get(NULL, "band", band, sizeof band);
    g_host->cfg_get(NULL, "gain", gain, sizeof gain);
    TG_LOG(g_host, TG_INFO, "config updated (band=%s, gain=%s dB)", band, gain);
}
