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

    /* Keep the bulk pack I/O scratch buffers below USB Audio state (0x2004E700)
       leaving ~12.6 KB of MSP ISR stack headroom. */
    ASSERT(__bss_end <= 0x2004A000, "ERROR: engine .bss overlaps .packbank!")

    .packbank 0x2004A000 (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.packbank))
    } > RAM

    .packkeep 0x2004B000 (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.packkeep))
    } > RAM

    ASSERT(SIZEOF(.packbank) == 4096, "ERROR: pack-bank buffer must be 4096 bytes")
    ASSERT(SIZEOF(.packkeep) == 1376, "ERROR: pack-padding buffer must be 1376 bytes")
    ASSERT(ADDR(.packkeep) + SIZEOF(.packkeep) <= 0x2004C000, "ERROR: pack scratch buffers exceed reserved RAM")

    /* On-device Master Audio Resampler ring (8 KB, 4096 samples) + Drum pad meta (64 B)
       + Drum pad params (1792 B) + shared RsmpTap control block (32 B) + per-drum/pad pool (728 B, 52x14).
       Kept strictly < 0x2004E000 and safely below USB Audio (0x2004E700). */
    .rsmpbuf 0x2004B580 (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.rsmpbuf))
    } > RAM

    ASSERT(ADDR(.rsmpbuf) + SIZEOF(.rsmpbuf) <= 0x2004E000, "ERROR: resampler buffer exceeds reserved RAM")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment*)
        *(.note*)
    }
}
