/* bootstrap-disc-extension.s at the start of the disc extension area, where the disc extension
   loader decodes it. The lifecycle extension it carries is linked at the expansion area, where it
   runs, and stored after the bootstrap's own code, in whole longwords for the entry's copy.

   The loader collects the encoded payload 0x48 bytes into the area, the code and its eight-byte
   check value, and the area ends at 0x09077bff: the code ends by 0x09077bb0. */
ENTRY(boot_start)
SECTIONS
{
    .boot 0x09075800 : { *(.boot) . = ALIGN(4); }
    .text 0x0907b000 : AT(ADDR(.boot) + SIZEOF(.boot)) { *(.text) . = ALIGN(4); }
    boot_image = LOADADDR(.text);
    boot_image_end = LOADADDR(.text) + SIZEOF(.text);
    /DISCARD/ : { *(.data) *(.bss) *(.comment) }
}
ASSERT(boot_entry == 0x09075848, "the entry must follow the 0x48-byte loader header")
ASSERT(boot_image_end <= 0x09077bb0, "the payload is collected past the disc extension area")
