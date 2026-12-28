! A disc extension for the extension test (extension.py), linked where the firmware's loader decodes a
! disc's extension, 0x09075800. The loader sets VBR from +0x00 of its header, then calls the entry
! named at +0x3c. A nonzero word at +4 * ID replaces where task ID resumes when it wakes with a
! message. The test fills these in a copy of the code for each case, then encodes it.
!
! What the probe keeps lies past its code, in the rest of the disc extension area:
! 0x09077000 what the entry found, then the counts of its calls and of the IRQ6 through the table
! 0x09077100 the count of task 6's messages, then the first 64 of them
! 0x09077800 the vector table, 256 vectors, which the entry fills when VBR points there

    .equ    probe_context, 0x09077000
    .equ    probe_log, 0x09077100
    .equ    probe_vectors, 0x09077800
    .equ    log_capacity, 64
    .global probe_context

    .text
    .global probe_start
probe_start:
! The loader's header, 0x48 bytes.
    .long   0                       ! +0x00 VBR
    .fill   14,4,0                  ! +0x04..+0x38 where tasks 1..14 resume
    .long   0                       ! +0x3c entry
    .long   0                       ! +0x40 callback of a card extension's load
    .byte   0                       ! +0x44 CD block revision, nonzero to install
    .byte   0                       ! +0x45 compared with a card extension's byte +1
    .word   0

! The addresses the test reads from the code. The firmware does not use them.
    .long   probe_entry             ! +0x48
    .long   probe_task6             ! +0x4c
    .long   probe_irq6              ! +0x50
    .long   probe_vectors           ! +0x54
    .long   probe_context           ! +0x58
    .long   probe_log               ! +0x5c
    .long   probe_end               ! +0x60

! The entry, called once by the loader in task 7 with interrupts masked, r0 the entry's address and r1
! the address of the word that names it. Every register but r14 and r15 is free. It keeps what it
! found and counts the call. With VBR nonzero it copies the ROM's 256 vectors to the table before
! anything reads one from there, with IRQ6 through probe_irq6.
    .balign 4
probe_entry:
    mov.l   entry_context,r2
    stc     sr,r3
    mov.l   r3,@r2                  ! +0 SR
    mov.l   r15,@(4,r2)             ! +4 SP
    sts     pr,r3
    mov.l   r3,@(8,r2)              ! +8 PR
    stc     vbr,r3
    mov.l   r3,@(12,r2)             ! +12 VBR
    stc     gbr,r3
    mov.l   r3,@(16,r2)             ! +16 GBR
    mov.l   entry_current,r3
    mov.l   @r3,r3
    mov.l   r3,@(20,r2)             ! +20 the current task's record
    mov.l   r0,@(24,r2)             ! +24 r0
    mov.l   r1,@(28,r2)             ! +28 r1
    mov.l   @(32,r2),r3
    add     #1,r3
    mov.l   r3,@(32,r2)             ! +32 the entry's calls
    mov     #0,r3
    mov.l   r3,@(36,r2)             ! +36 the IRQ6 through the table
    mov.l   entry_log,r5
    mov.l   r3,@r5
    stc     vbr,r5
    tst     r5,r5
    bt      entry_return
    mov     #0,r6
    mov.w   entry_table_size,r7

entry_copy:
    mov.l   @r6+,r3
    mov.l   r3,@r5
    add     #4,r5
    cmp/hs  r7,r6
    bf      entry_copy
    stc     vbr,r5
    mov.w   entry_irq6_offset,r0
    mov.l   entry_irq6,r3
    mov.l   r3,@(r0,r5)

entry_return:
    rts
    nop

    .balign 4
entry_context:
    .long   probe_context
entry_current:
    .long   0x0f0001d4
entry_log:
    .long   probe_log
entry_irq6:
    .long   probe_irq6
entry_table_size:
    .word   0x0400
entry_irq6_offset:
    .word   0x0118

! Task 6 wakes here instead of at 0x2798, with its message in r11. The probe counts the message and
! keeps it, then goes on where the task wakes. The task reads only r11 there, so r1 to r3 are free.
    .balign 4
probe_task6:
    mov.l   task6_log,r1
    mov.l   @r1,r2
    mov     #log_capacity,r3
    cmp/hs  r3,r2
    bt      task6_counted
    mov     r2,r3
    shll2   r3
    add     r1,r3
    mov.l   r11,@(4,r3)

task6_counted:
    add     #1,r2
    mov.l   r2,@r1
    mov.l   task6_wake,r1
    jmp     @r1
    nop

    .balign 4
task6_log:
    .long   probe_log
task6_wake:
    .long   0x00002798

! IRQ6 through the probe's vector table: counted, then on to the handler the ROM's vector names, with
! the registers and the stack as the interrupt left them. The jump has read r0 before its delay slot
! puts back the interrupted one.
    .balign 4
probe_irq6:
    mov.l   r0,@-r15
    mov.l   r1,@-r15
    mov.l   irq6_context,r0
    mov.l   @(36,r0),r1
    add     #1,r1
    mov.l   r1,@(36,r0)
    mov.l   @r15+,r1
    mov.l   irq6_rom_vector,r0
    mov.l   @r0,r0
    jmp     @r0
    mov.l   @r15+,r0

    .balign 4
irq6_context:
    .long   probe_context
irq6_rom_vector:
    .long   0x00000118

    .global probe_end
probe_end:
