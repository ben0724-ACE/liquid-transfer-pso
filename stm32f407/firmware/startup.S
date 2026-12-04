.syntax unified
.cpu cortex-m4
.thumb

.section .vectors,"a",%progbits
.word __stack_top
.word reset_entry
.rept 126
.word fault_handler
.endr

.section .text.reset_entry,"ax",%progbits
.global reset_entry
.thumb_func
reset_entry:
    cpsid i
    ldr r0, =__stack_top
    mov sp, r0
    ldr r0, =0xE000ED08
    ldr r1, =__image_start
    str r1, [r0]
    ldr r0, =0xE000ED88
    ldr r1, [r0]
    orr r1, r1, #0x00F00000
    str r1, [r0]
    dsb
    isb

    ldr r0, =__bss_start
    ldr r1, =__bss_end
    movs r2, #0
zero_bss:
    cmp r0, r1
    bhs enter_main
    str r2, [r0], #4
    b zero_bss

enter_main:
    bl board_main

.thumb_func
fault_handler:
    b fault_handler
