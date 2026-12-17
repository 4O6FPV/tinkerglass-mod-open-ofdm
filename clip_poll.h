/* clip_poll — DJI's question for the last background clip, answered once while OpenOFDM runs. */
#ifndef OFDM_CLIP_POLL_H
#define OFDM_CLIP_POLL_H

#include "tg.h"

__attribute__((visibility("hidden")))
void ofdm_clip_poll_start(const tg_host *host);

#endif
