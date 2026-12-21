/* Project reset program for the emulated MAD ARM7TDMI.
 * Assemble as big-endian ARMv4T. All storage is in registers until the
 * first complete serial word arrives. No vectors or stack in SRAM yet.
 */
.syntax unified
.cpu arm7tdmi
.arm
.text
.global mad_reset

.equ PUP,        0x20000
.equ CONTROL,    0x18
.equ STATUS,     0x19
.equ DATA,       0x1a
.equ CLOCK,      0x40
.equ BYTE_READY, 0x20
.equ API,        0x10000

mad_reset:
        b       start

/* A single countdown spans all clock transitions or both bytes of a
 * word. Compare the selected input bit with the low level in r3. */
sample:
        subs    r6, r6, #1
        beq     flash
        ldrb    r1, [r7, #STATUS]
        and     r1, r1, r2
        cmp     r1, r3
        bx      lr

start:
        mov     r7, #PUP
        mov     r3, #0
retry:
        mov     r2, #CLOCK
        mov     r6, #4096
        add     r6, r6, #1
        mov     r0, #3
        bl      sample
        bne     flash

/* Low on the first read invites a programmer. Wait for high, low,
 * high before acknowledging. A short pulse cannot select the loader. */
        strb    r0, [r7, #CONTROL]
first_high:
        bl      sample
        beq     first_high
low:
        bl      sample
        bne     low
last_high:
        bl      sample
        beq     last_high
        mov     r8, #2048
        strb    r2, [r7, #STATUS]

/* The length pair has one eighth of the payload polling budget.
 * Transfer complete words only, then hand off in Thumb state. */
        lsr     r6, r8, #3
        mov     r0, #0x80
        bl      read_pair
        lsrs    r4, r1, #1
        beq     flash
        mov     r5, #API
        strb    r0, [r7, #STATUS]
        mov     r0, r5
receive:
        mov     r6, r8
        bl      read_pair
        strh    r1, [r5]
        add     r5, r5, #2
        subs    r4, r4, #1
        bne     receive
        strb    r4, [r7, #STATUS]
        orr     r12, r0, #1
        bx      r12

/* Both bytes must arrive before API RAM changes. */
read_pair:
        mov     r12, lr
        mov     r2, #BYTE_READY
high_byte:
        bl      sample
        beq     high_byte
        ldrb    r9, [r7, #DATA]
        lsl     r9, r9, #8
low_byte:
        bl      sample
        beq     low_byte
        ldrb    r1, [r7, #DATA]
        orr     r1, r1, r9
        bx      r12

/* The normal path samples PUP on step 11 and probes flash on step 20.
 * Only the two instructions already in the pipeline can execute
 * from this page after the store. */
bus_addresses:
        mov     r0, #0x200000
        mov     r2, #0x40000
        bx      lr
flash:
        bl      bus_addresses
        ldrb    r1, [r0, #1]
        cmp     r1, #255
        beq     retry
        mov     r6, #0
        strb    r1, [r2, #2]
        adds    r0, r0, #64
        bx      r0

.org 256, 0xff
