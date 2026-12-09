/* Linker script for Circuit Tracks 4486 Dual Synth Engine (MONO2K + 16-Pad LXR-02) */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x0805E000, LENGTH = 0x21E00   /* up to 0x0807FE00 */
    RAM   (rwx) : ORIGIN = 0x20046200, LENGTH = 0x07E00   /* 0x20046200..0x2004E000 (31.5 KB) */
}

SECTIONS
{
    .text 0x0805E000 : ALIGN(4)
    {
        KEEP(*(.entry))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    .data : ALIGN(4)
    {
        __data_start = .;
        *(.data*)
        . = ALIGN(4);
        __data_end = .;
    } > RAM AT > FLASH

    ASSERT(__data_end == __data_start, "ERROR: non-empty .data section; make all mutable globals zero-init (.bss)!")

    .bss (NOLOAD) : ALIGN(4)
    {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM

    /* Keep the bulk pack I/O scratch buffers out of engine BSS and the stock
       application's lower RAM objects. These addresses are reserved by this
       engine image and mirror the Circuit Hacks high-RAM scratch area. */
    .packbank 0x2004C000 (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.packbank))
    } > RAM

    .packkeep 0x2004D000 (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.packkeep))
    } > RAM

    ASSERT(SIZEOF(.packbank) == 4096, "ERROR: pack-bank buffer must be 4096 bytes")
    ASSERT(SIZEOF(.packkeep) == 1376, "ERROR: pack-padding buffer must be 1376 bytes")
    ASSERT(ADDR(.packkeep) + SIZEOF(.packkeep) <= 0x2004E000, "ERROR: pack scratch buffers exceed reserved RAM")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment*)
        *(.note*)
    }
}
