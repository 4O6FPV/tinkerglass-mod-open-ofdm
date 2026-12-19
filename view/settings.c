// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include <stdio.h>
#include <string.h>

static int on_flag(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
}

static int choice(const char *v, const char *const *labels, int dflt) {
    for (int i = 0; labels[i]; i++) {
        if (!strcmp(v, labels[i])) return i;
    }
    return dflt;
}

static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };
static const char *const ASPECT[] = { "16:9 Fullscreen", "Native (1:1)", NULL };

void ofdm_settings_read(const char *path, ofdm_settings_t *s) {
    s->osd = 1;
    s->hud_side = 3;    /* Center */
    s->hud_vpos = 2;    /* Top */
    s->hud_size = 1;    /* Medium */
    s->diversity = 1;   /* Quad (4 antennas) */
    s->aspect = 0;      /* 16:9 Fullscreen */
    s->early = 1;
    s->hide = 0;
    s->rec_switch = 0;
    if (!path || !*path) return;
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (!v) continue;
        *v++ = 0;
        if (!strcmp(line, "osd")) s->osd = on_flag(v, 1);
        else if (!strcmp(line, "hud_side")) s->hud_side = choice(v, HUD_SIDE, 3);
        else if (!strcmp(line, "hud_vpos")) s->hud_vpos = choice(v, HUD_VPOS, 2);
        else if (!strcmp(line, "hud_size")) s->hud_size = choice(v, HUD_SIZE, 1);
        else if (!strcmp(line, "diversity")) s->diversity = !strncmp(v, "Single", 6) ? 0 : 1;
        else if (!strcmp(line, "early")) s->early = on_flag(v, 1);
        else if (!strcmp(line, "hide")) s->hide = on_flag(v, 0);
        else if (!strcmp(line, "rec_switch")) s->rec_switch = on_flag(v, s->rec_switch);
        else if (!strcmp(line, "aspect")) s->aspect = choice(v, ASPECT, 0);
    }
    fclose(f);
}
