/* Clean-room linker script for NXP LPC824M201JHI33 (32 KB Flash, 8 KB SRAM)
 * Sector 31 (0x00007C00 - 0x00007FFF, 1 KB) is reserved for persistent fault/config log.
 * CRP word is fixed at 0x000002FC (0xFFFFFFFF = unlocked).
 */

MEMORY
{
    FLASH_VECT (rx)  : ORIGIN = 0x00000000, LENGTH = 0x000002FC
    FLASH_CRP  (r)   : ORIGIN = 0x000002FC, LENGTH = 0x00000004
    FLASH_TEXT (rx)  : ORIGIN = 0x00000300, LENGTH = 0x00007900 /* ends at 0x7C00 */
    FLASH_LOG  (r)   : ORIGIN = 0x00007C00, LENGTH = 0x00000400 /* Sector 31: 1 KB */
    RAM        (rwx) : ORIGIN = 0x10000000, LENGTH = 0x00002000 /* 8 KB SRAM */
}

ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH_VECT

    .crp :
    {
        KEEP(*(.crp))
    } > FLASH_CRP

    .text :
    {
        . = ALIGN(4);
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH_TEXT

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH_TEXT

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
