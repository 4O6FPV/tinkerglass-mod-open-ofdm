/*
 * ap_standalone.ld — Standalone Sparrow2 AP (Cortex-M7) firmware linker script.
 *
 * Verified Goggles 3 load addresses:
 *   - ITCM entry: 0x00000400 (LK arch_chain_load / `chain 0x400` loads SP=[0x400], PC=[0x404])
 *   - ITCM upper bound before BLFA: 0x00057000 (347 KiB available)
 *   - DTCM: 0x20000000..0x2006e500 (stock stock AP firmware SP = 0x2006e500; 441 KiB)
 */
ENTRY(Reset_Handler)

MEMORY
{
    ITCM (rx)  : ORIGIN = 0x00000400, LENGTH = 0x00056c00
    DTCM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x0006e500
}

__stack_top = ORIGIN(DTCM) + LENGTH(DTCM);

SECTIONS
{
    .text : ALIGN(128)
    {
        KEEP(*(.isr_vector))
        *(.text.Reset_Handler)
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > ITCM

    .bss (NOLOAD) : ALIGN(4)
    {
        __data_load = .;
        __data_start = .;
        __data_end = .;
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > DTCM

    .data : ALIGN(4)
    {
        *(.data .data.*)
    } > DTCM AT > ITCM
    ASSERT(SIZEOF(.data) == 0, "ap_ofdm must not have non-zero .data; initialize in main()")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
