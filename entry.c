/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * entry.c — tinkerglass preload module for HDZero FPV.
 * Runs inside dji_glasses: logs initialization and reacts to live config changes.
 */
#include <stdio.h>
#include "tg.h"
#include "aircraft.h"
#include "tg_hdzero_contract.h"

TG_MOD("hdzero");

static const tg_host *g_host;

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *h) {
    g_host = h;
    char band[32] = "", gain[16] = "";
    h->cfg_get(NULL, "band", band, sizeof band);
    h->cfg_get(NULL, "gain", gain, sizeof gain);
    TG_LOG(h, TG_INFO, "ready (band=%s, gain=%s dB)", band, gain);
    hdz_aircraft_start(h);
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
