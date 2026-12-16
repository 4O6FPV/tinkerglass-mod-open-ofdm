/* SPDX-License-Identifier: MIT */
/*
 * s2_uart.h — Polled Sparrow2 console UART driver (UART0 @ 0x48020000 -> E3T /dev/ttyS1).
 *
 * Verified statically from Sparrow2 LK:
 *   - Descriptor table @ 0x61114bb0: uart[0] base=0x48020000, clk=52 MHz, reg_shift=2
 *   - uart_putc @ 0x6110364a: polls reg 5 (LSR @ +0x14) bit 6 (TEMT 0x40), writes reg 0 (+0x00)
 *   - uart_getc @ 0x61103678: tests reg 5 (LSR @ +0x14) bit 0 (DR 0x01), reads reg 0 (+0x00)
 *
 * Because LK already configures UART0 at 921600 8N1 before chaining into AP, standalone
 * AP firmware can emit console output immediately without re-initializing baud dividers.
 */
#ifndef S2_UART_H
#define S2_UART_H

#include <stdint.h>
#include "s2_hw.h"

#define S2_UART_RBR_THR   0x00u  /* Receive Buffer / Transmit Holding Register */
#define S2_UART_LSR       0x14u  /* Line Status Register (reg 5 << 2) */

#define S2_UART_LSR_DR    0x01u  /* Data Ready */
#define S2_UART_LSR_THRE  0x20u  /* Transmitter Holding Register Empty */
#define S2_UART_LSR_TEMT  0x40u  /* Transmitter Empty */

static inline void s2_uart_putc_raw(uint32_t base, char c)
{
    uint32_t spins = 0x0fffffffu;
    while (((S2_REG8(base + S2_UART_LSR) & S2_UART_LSR_TEMT) == 0u) && --spins) {
        /* wait */
    }
    S2_REG8(base + S2_UART_RBR_THR) = (uint8_t)c;
}

static inline void s2_uart_putc(char c)
{
    if (c == '\n') {
        s2_uart_putc_raw(S2_UART0_BASE, '\r');
    }
    s2_uart_putc_raw(S2_UART0_BASE, c);
}

static inline void s2_uart_puts(const char *s)
{
    while (*s) {
        s2_uart_putc(*s++);
    }
}

static inline void s2_uart_puthex32(uint32_t v)
{
    static const char hex[] = "0123456789abcdef";
    s2_uart_puts("0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        s2_uart_putc(hex[(v >> shift) & 0xfu]);
    }
}

static inline int s2_uart_getc_nonblock(uint8_t *out)
{
    if ((S2_REG8(S2_UART0_BASE + S2_UART_LSR) & S2_UART_LSR_DR) == 0u) {
        return 0;
    }
    *out = S2_REG8(S2_UART0_BASE + S2_UART_RBR_THR);
    return 1;
}

#endif /* S2_UART_H */
