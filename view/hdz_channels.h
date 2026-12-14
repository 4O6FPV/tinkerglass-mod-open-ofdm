/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* HDZero channels the Sparrow2 can tune (5470..5969 MHz): Raceband, its E/F extras, and the Lowband from L4 up.
 * Frequencies as HDZero goggles and fpvDROID (native/dsp/spectrum.h) use them; a channel 4 MHz off is ~240 OFDM bins
 * away and never locks. L1-L3 (5362..5436 MHz) are below the radio's range. */
#ifndef HDZ_CHANNELS_H
#define HDZ_CHANNELS_H

typedef struct { const char *label; int freq_mhz; const char *band; } hdz_ch_t;

static const hdz_ch_t HDZ_CH[] = {
    { "R1", 5658, "Raceband" }, { "R2", 5695, "Raceband" }, { "R3", 5732, "Raceband" }, { "R4", 5769, "Raceband" },
    { "R5", 5806, "Raceband" }, { "R6", 5843, "Raceband" }, { "R7", 5880, "Raceband" }, { "R8", 5917, "Raceband" },
    { "E1", 5705, "Extra" },    { "F1", 5740, "Extra" },    { "F2", 5760, "Extra" },    { "F4", 5800, "Extra" },
    { "L4", 5473, "Lowband" },  { "L5", 5510, "Lowband" },  { "L6", 5547, "Lowband" },  { "L7", 5584, "Lowband" },
    { "L8", 5621, "Lowband" },
};
#define HDZ_NUM_CH ((int)(sizeof(HDZ_CH) / sizeof(HDZ_CH[0])))

static inline int hdz_ch_index(int freq_mhz) {
    for (int i = 0; i < HDZ_NUM_CH; i++)
        if (HDZ_CH[i].freq_mhz == freq_mhz) return i;
    return -1;
}

static inline const char *hdz_ch_label(int freq_mhz) {
    int i = hdz_ch_index(freq_mhz);
    return i < 0 ? "CH" : HDZ_CH[i].label;
}

#endif /* HDZ_CHANNELS_H */
