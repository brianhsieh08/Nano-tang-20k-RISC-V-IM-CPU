/* The first code the FPGA CPU runs. There is no operating system, so this does
 * what one normally would before main():
 *   1. set up the stack (top of the CPU's memory, below the GPU registers)
 *   2. zero .bss (global variables without an initial value)
 *   3. run C++ global constructors (.init_array)
 *   4. call main()
 */
    .section .text.start,"ax",@progbits
    .option nopic
    .globl _start
    .type _start,@function
_start:
    li   sp, 0x7FFFF0

    la   t0, __bss_start
    la   t1, __bss_end
.Lclear_bss:
    bgeu t0, t1, .Lctors
    sw   zero, 0(t0)
    addi t0, t0, 4
    j    .Lclear_bss

.Lctors:
    la   s0, __init_array_start
    la   s1, __init_array_end
.Lctor_loop:
    bgeu s0, s1, .Lrun_main
    lw   t0, 0(s0)
    jalr ra, 0(t0)
    addi s0, s0, 4
    j    .Lctor_loop

.Lrun_main:
    jal  ra, main

    /* main() should loop forever; if it returns, park here. */
    li   a0, 0x5A5A5A5A
.Lhalt:
    j    .Lhalt
    .size _start, . - _start
