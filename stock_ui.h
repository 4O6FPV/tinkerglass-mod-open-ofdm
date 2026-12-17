/* stock_ui — DJI O4 UI clutter suppression & keep-awake while OpenOFDM is active. */
#ifndef OFDM_STOCK_UI_H
#define OFDM_STOCK_UI_H

#include "tg.h"

__attribute__((visibility("hidden"))) void ofdm_stock_ui_start(const tg_host *host);
__attribute__((visibility("hidden"))) void ofdm_stock_ui_set(int active, int hud_battery);
__attribute__((visibility("hidden"))) int  ofdm_stock_ui_active(void);

#endif
