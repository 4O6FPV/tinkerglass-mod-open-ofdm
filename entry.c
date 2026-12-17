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

TG_MOD("open_ofdm");

static const tg_host *g_host;
static char g_lock[256], g_status[256];

static int view_running(void) {
    if (!g_lock[0]) return 0;
    int fd = open(g_lock, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static int read_hud_battery(void) {
    if (!g_status[0]) return 0;
    int fd = open(g_status, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char buf[512];
    ssize_t n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = 0;
    const char *p = strstr(buf, "hud_battery=");
    return p ? atoi(p + 12) : 0;
}

static void *worker(void *arg) {
    (void)arg;
    for (int i = 0; i < 160; i++) {
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            ofdm_stock_ui_start(g_host);
            break;
        }
        usleep(250 * 1000);
    }
    for (;;) {
        const int on = view_running();
        const int batt = on ? read_hud_battery() : 0;
        ofdm_stock_ui_set(on, batt);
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
