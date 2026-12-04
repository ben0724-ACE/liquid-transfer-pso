ENTRY(reset_entry)
MEMORY
{
    RAM (rwx) : ORIGIN = 0x20008000, LENGTH = 80K
}

__image_start = ORIGIN(RAM);
__stack_top = 0x20020000;

PHDRS
{
    code PT_LOAD FLAGS(5);
    state PT_LOAD FLAGS(6);
}

SECTIONS
{
    .vectors : { KEEP(*(.vectors)) } > RAM :code
    .text : { *(.text.reset_entry) *(.text*) *(.rodata*) } > RAM :code
    .ARM.extab : { *(.ARM.extab*) } > RAM :code
    .ARM.exidx : { *(.ARM.exidx*) } > RAM :code
    .data : { *(.data*) . = ALIGN(4); } > RAM :state
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM :state
}
