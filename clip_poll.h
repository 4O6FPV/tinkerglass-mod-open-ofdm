/* clip_poll — DJI's question for the last background clip, answered once while HDZero runs. */
#ifndef HDZ_CLIP_POLL_H
#define HDZ_CLIP_POLL_H

#include "tg.h"

__attribute__((visibility("hidden")))
void hdz_clip_poll_start(const tg_host *host);

#endif
