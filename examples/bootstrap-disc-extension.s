! A disc extension for the CD-block SH-1, CDB105 (SHA-1 eb8393058f324e922c11b43709b64fc6ca94ab86),
! that installs lifecycle-extension.s with no MPEG card in the slot, as the firmware documentation's
! disc bootstrap describes:
! https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/mechanisms.md#disc-bootstrap
! The firmware decodes it to 0x09075800 once it has accepted a disc whose header names it: the
! extension's frame address at +0xf8 and its encoded length at +0xfc. README.md in this folder says
! what it has run on.
!
! With no card in the slot the entry copies the lifecycle extension's image, carried after this
! code, to the expansion area at 0x0907b000, where the expansion loader would decode it from a card.
! It calls the image's entry as that loader does, which fills the table's empty entries from the ROM
! table. Then it sets bit 1 of the hardware flag 0x0f00027d, MPEG card present, which startup sets
! only when its card test passes and which the MPEG commands need. 93 then turns the extension on
! as it would a card's, and AB, AC and AD reach it.
!
! - Every accepted disc clears the expansion area before its extension is read, so each check of
!   this disc installs a fresh image: the job and the activations 0.
! - The MPEG version stays 0, as no expansion load ran, so E2 stays rejected.
! - With bit 1 set, E0 subcode 1 runs the card checks against the empty slot. They fail and clear
!   the expansion area, and the next check of this disc installs the image again.
! - Bit 1 stays set until a CD-block reset, whose startup works it out again and clears the disc
!   extension.
! - VBR stays 0, the ROM's vector table, and no resume word is set: the code runs only where the ROM
!   calls into the expansion area, as a card's would.
!
! With a card in the slot the entry installs nothing: the card's own code loads through E0 subcode
! 1. That load calls the callback here before the card's entry, since byte +0x45 is above the
! lifecycle extension's +1. The callback counts its calls in the byte at +0x46.

    .equ    expansion, 0x0907b000
    .equ    hardware_flag, 0x0f00027d
    .equ    card_present, 2                 ! bit 1 of the hardware flag

    .section .boot,"ax"
    .global boot_start
boot_start:
! Loader header, 0x48 bytes.
    .long   0                       ! +0x00 VBR, the ROM's vector table
    .fill   14,4,0                  ! +0x04..+0x38 task 1..14 resume addresses, none
    .long   boot_entry              ! +0x3c entry
    .long   boot_callback           ! +0x40 callback, called by a card's load
    .byte   0xb0                    ! +0x44 CD block revision, nonzero to install, 01 reports it
    .byte   2                       ! +0x45 compared with a card extension's byte +1
    .global boot_calls
boot_calls:
    .byte   0                       ! +0x46 the callback's calls
    .byte   0

! Entry, called once by the disc extension loader in task 7 with interrupts masked. Every register
! but r14 and r15 is free, PR and the stack must come back as they were.
    .balign 4
    .global boot_entry
boot_entry:
    mov.l   entry_flag,r1
    mov.b   @r1,r0
    tst     #card_present,r0
    bf      boot_done               ! a card in the slot loads its own code
    sts.l   pr,@-r15
    mov.l   entry_image,r1
    mov.l   entry_expansion,r2
    mov.l   entry_image_end,r3

boot_copy:
    mov.l   @r1+,r0
    mov.l   r0,@r2
    add     #4,r2
    cmp/hs  r3,r1
    bf      boot_copy
! The image's entry at +4, called as the expansion loader calls it: r0 its address, r1 the header.
    mov.l   entry_expansion,r1
    mov.l   @(4,r1),r0
    jsr     @r0
    nop
    mov.l   entry_flag,r1
    mov.b   @r1,r0
    or      #card_present,r0
    mov.b   r0,@r1
    lds.l   @r15+,pr
boot_done:
    rts
    nop

! Callback, called by the expansion loader in task 9 before the card's entry. r0 holds its own
! address and r1 0x0907b000, which the loader reads the card's entry through afterwards, so r1 must
! come back as it was.
    .balign 4
    .global boot_callback
boot_callback:
    mov.l   callback_calls,r2
    mov.b   @r2,r0
    add     #1,r0
    rts
    mov.b   r0,@r2

    .balign 4
entry_image:
    .long   boot_image
entry_image_end:
    .long   boot_image_end
entry_expansion:
    .long   expansion
entry_flag:
    .long   hardware_flag
callback_calls:
    .long   boot_calls

! The lifecycle extension, assembled into .text. The linker script links it at 0x0907b000, where it
! runs, and stores it after the code above, where the entry copies it from.
    .include "lifecycle-extension.s"
