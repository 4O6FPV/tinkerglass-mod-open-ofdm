// SPDX-License-Identifier: AGPL-3.0-or-later
/* load.c: our receive hook into the radio.
 *
 * The radio (Sparrow2) has no memory of its own: at every start the goggles send it its firmware over
 * USB. load.c does the same with the goggles' files (the O4 Air Unit Pro's images, whichever aircraft
 * DJI's service set up last), stops the radio's boot loader before the last step, adds the hook in RAM
 * the firmware leaves free, and lets it start. Nothing is written to the goggles' storage, and the next
 * stock start of the radio is without the hook. */
#ifndef ANALOG_LOAD_H
#define ANALOG_LOAD_H

/* Restarts the radio with the hook (several seconds). 0, or -1 (also when *stop becomes nonzero): then
 * the radio is to be restarted stock. */
int radio_load(const char *hook, const volatile int *stop);
/* Restarts the radio with standalone Sparrow2 Phase C firmware (ap_ofdm.bin + cp_ofdm.bin + stock l1c.img).
 * Exposes USB 3.0 SuperSpeed 1209:5332 with zero stock AP/CP/DSP code running. */
int radio_load_s2(const char *ap_path, const char *cp_path, const volatile int *stop);
/* WIP: Restarts the radio with standalone ap_ofdm.bin + standalone l1c_ofdm.bin (no stock l1c.img or cp.img). */
int radio_load_s2_lite(const char *ap_path, const char *l1c_path, const volatile int *stop);
/* Standalone Phase C LO offset above channel in kHz (0..500; default 500 = 5470.5 MHz base). */
#define S2_LO_KHZ_DEFAULT 500
int radio_set_s2_lo_khz(int khz);
int radio_s2_lo_khz(void);
/* Restarts the radio as the goggles do it themselves; wait: until it is back. */
int radio_stock(int wait);
#endif
