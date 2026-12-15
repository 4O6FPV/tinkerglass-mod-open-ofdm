// SPDX-License-Identifier: AGPL-3.0-or-later
/* Live HDZero settings from mod.json's config (TG_PATH_CONFIG/hdzero.conf). */
#ifndef HDZ_SETTINGS_H
#define HDZ_SETTINGS_H

#define HDZ_SETTINGS_FILE "hdzero.conf"

typedef struct {
    int osd;        /* 1 = show Betaflight MSP DisplayPort OSD */
    int hud_side;   /* G3H_SIDE_*: 0=Off, 1=Left, 2=Right, 3=Center */
    int hud_vpos;   /* G3H_VPOS_*: 0=Bottom, 1=Middle, 2=Top */
    int hud_size;   /* G3H_SIZE_*: 0=Small, 1=Medium, 2=Large, 3=Extra large */
    int diversity;  /* 1 = Quad (4 antennas), 0 = Single (strongest) */
} hdz_settings_t;

void hdz_settings_read(const char *path, hdz_settings_t *s);

#endif /* HDZ_SETTINGS_H */
