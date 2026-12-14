/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/s2_ap_hook.ld)
 *
 * Code and constants: free instruction RAM after the firmware. Data: RAM that only the boot loader
 * used, readable and writable in the firmware's memory map. */
ENTRY(odji_omc_hook)

MEMORY
{
    HOOK_ITCM (rx) : ORIGIN = 0x00051000, LENGTH = 24K
    HOOK_RAM  (rw) : ORIGIN = 0x61180000, LENGTH = 256K
}

SECTIONS
{
    .text : {
        KEEP(*(.text.entry))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > HOOK_ITCM

    .bss (NOLOAD) : {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        __bss_end = .;
    } > HOOK_RAM

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
