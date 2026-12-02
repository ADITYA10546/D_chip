/* D_chip firmware memory layout: code runs in place from QSPI flash,
 * data and stack live in the QSPI PSRAM ("RAM A"). */
ENTRY(_boot)

MEMORY
{
    rom (rx) : ORIGIN = 0x0000000, LENGTH = 0x100000    /* 1 MB of the 16 MB flash */
    ram (rw) : ORIGIN = 0x1000000, LENGTH = 0x002000    /* 8 kB is plenty */
}

SECTIONS
{
    .text : {
        KEEP(*(.boot))
        *(.text*)
        *(.rodata*)
        *(.srodata*)
        . = ALIGN(4);
    } > rom

    .data : {
        . = ALIGN(4);
        __data_start = .;
        *(.sdata*)
        *(.data*)
        . = ALIGN(4);
        __data_end = .;
    } > ram AT> rom
    __data_lma = LOADADDR(.data);

    .bss (NOLOAD) : {
        . = ALIGN(4);
        __bss_start = .;
        *(.sbss*)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > ram

    __stack_top = ORIGIN(ram) + LENGTH(ram);
    ASSERT(__bss_end + 0x800 <= __stack_top, "less than 2 kB left for the stack")

    /DISCARD/ : { *(.comment) *(.riscv.attributes) *(.note*) *(.eh_frame*) }
}
