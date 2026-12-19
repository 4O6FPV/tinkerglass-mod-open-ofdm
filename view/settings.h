// SPDX-License-Identifier: AGPL-3.0-or-later
/* Live OpenOFDM settings from mod.json's config (TG_PATH_CONFIG/open_ofdm.conf). */
#ifndef OFDM_SETTINGS_H
#define OFDM_SETTINGS_H

#define OFDM_SETTINGS_FILE "open_ofdm.conf"

typedef struct {
    int osd;        /* 1 = show Betaflight MSP DisplayPort OSD */
    int hud_side;   /* G3H_SIDE_*: 0=Off, 1=Left, 2=Right, 3=Center */
    int hud_vpos;   /* G3H_VPOS_*: 0=Bottom, 1=Middle, 2=Top */
    int hud_size;   /* G3H_SIZE_*: 0=Small, 1=Medium, 2=Large, 3=Extra large */
    int diversity;  /* 1 = Quad (4 antennas), 0 = Single (strongest) */
    int aspect;     /* 0 = 16:9 fullscreen (stretched to 1920x1080), 1 = native 1:1 */
    int early;      /* 1 = pictures go to the display while their last rows are still being written */
    int rec_switch; /* 1 = the OSD's "&0".."&9" is the pilot's record switch */
    int hide;       /* 1 = badly received blocks are shown as in the picture before */
} ofdm_settings_t;

void ofdm_settings_read(const char *path, ofdm_settings_t *s);

#endif /* OFDM_SETTINGS_H */
