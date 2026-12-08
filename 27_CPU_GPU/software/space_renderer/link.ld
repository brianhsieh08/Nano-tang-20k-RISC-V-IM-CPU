/* Where everything goes in the FPGA CPU's memory.
 *
 * The program loader writes the image at 0x0008_0000 and the boot stub jumps
 * there, so _start (start.S) must be the very first word. Code, constants and
 * initialised variables all go in one block (.text) because the loader only
 * sends that block. .bss (variables that start at zero) is not sent; start.S
 * zeroes it. .init_array lists C++ global constructors; start.S calls them.
 */
OUTPUT_ARCH(riscv)
ENTRY(_start)

SECTIONS
{
    . = 0x00080000;

    .text :
    {
        KEEP(*(.text.start))
        *(.text*)
        *(.rodata*)
        *(.srodata*)
        . = ALIGN(4);
        __init_array_start = .;
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*)))
        KEEP(*(.init_array))
        __init_array_end = .;
        *(.data*)
        *(.sdata*)
        . = ALIGN(4);
    }

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss*) *(.sbss*) *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    }

    /DISCARD/ : { *(.eh_frame*) *(.comment) *(.riscv.attributes) *(.fini_array*) }
}
