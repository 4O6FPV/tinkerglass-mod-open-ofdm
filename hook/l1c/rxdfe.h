/* SPDX-License-Identifier: MIT */
#ifndef S2_AMT_LITE_RXDFE_H
#define S2_AMT_LITE_RXDFE_H

#include <stdint.h>
#include "../s2/s2_l1c_amt_lite.h"

enum s2_amt_lite_status s2_amt_lite_rxdfe_start(uint32_t ant_mask, uint32_t nco_step,
                                                uint32_t resampler_step);
void s2_amt_lite_rxdfe_poll(uint32_t *done_ant2, uint32_t *done_ant3, uint32_t *dma_cursor);
void s2_amt_lite_rxdfe_set_nco(uint32_t nco_step);
void s2_amt_lite_rxdfe_stop(void);

#endif

