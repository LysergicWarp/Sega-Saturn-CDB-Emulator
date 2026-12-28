/* probe.s at the start of the disc extension area, where the disc extension loader decodes it. What it
   keeps lies above its code. */
ENTRY(probe_start)
SECTIONS
{
    .text 0x09075800 : { *(.text) }
    /DISCARD/ : { *(.data) *(.bss) *(.comment) }
}
ASSERT(probe_end <= probe_context, "the probe's code reaches what it keeps")
