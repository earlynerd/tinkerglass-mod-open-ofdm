/*
 * cp_standalone.ld — Standalone Sparrow2 CP (Cortex-M7) firmware linker script.
 *
 * Verified Goggles 3 load addresses:
 *   - Local ITCM: 0x00000000 (loaded by LK/AP at global bus address 0x70000000; stock stock CP firmware = 451,728 B)
 *   - Local DTCM: 0x20000000 (visible from LK/AP at global bus address 0x70200000; stock SP = 0x2006de50)
 *   - First 256 B of DTCM (0x20000000..0x200000ff) reserved for .mailbox (struct s2_cp_mailbox)
 *     so AP/LK can read heartbeat and issue commands at fixed global address 0x70200000.
 */
ENTRY(Reset_Handler)

MEMORY
{
    ITCM     (rx)  : ORIGIN = 0x00000000, LENGTH = 0x0006e000
    MAILBOX  (rw)  : ORIGIN = 0x20000000, LENGTH = 0x00000100
    MRC_CTRL (rw)  : ORIGIN = 0x20000100, LENGTH = 0x00000f00
    CSI_SNAP (rw)  : ORIGIN = 0x20001000, LENGTH = 0x00001000
    DTCM     (rwx) : ORIGIN = 0x20002000, LENGTH = 0x0006be50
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

    .mailbox (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.mailbox))
    } > MAILBOX

    .mrc_ctrl (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.mrc_ctrl))
    } > MRC_CTRL

    .csi_snap (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.csi_snap))
    } > CSI_SNAP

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
    ASSERT(SIZEOF(.data) == 0, "cp_ofdm must not have non-zero .data; initialize in main()")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
