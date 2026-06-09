/* ─────────────────────────────────────────────────────────────────────────────
 * STM32F030C8Tx — 8Encoder STANDALONE application linker script.
 *
 * The original M5 firmware ran behind a 4 KB I2C bootloader at 0x08000000 and
 * lived at 0x08001000. That bootloader has been overwritten, so this image boots
 * DIRECTLY from the flash base: the vector table sits at 0x08000000 and the core
 * fetches it natively at reset — no IAP_Set / SRAM vector remap needed.
 *
 * Flash layout (64 KB total, 1 KB pages):
 *   0x08000000 .. 0x0800FBFF  page 0-62  application (this image)  63 KB
 *   0x0800FC00 .. 0x0800FFFF  page 63    NVS (stored I2C address)  (preserve)
 *
 * RAM layout (8 KB total): full SRAM available; no vector region reserved.
 *
 * Flash the ELF over SWD with `program <elf> verify reset` — it writes section
 * CONTENT at the load addresses (vector table -> 0x08000000). Do NOT write the
 * raw .elf file to flash, and do not mass-erase (keeps the NVS page).
 * ──────────────────────────────────────────────────────────────────────────── */

ENTRY(Reset_Handler)

_estack         = 0x20002000;   /* top of 8 KB SRAM */
_Min_Heap_Size  = 0x200;        /* 512 B  (ws2812 color_buf calloc lives here) */
_Min_Stack_Size = 0x400;        /* 1 KB */

MEMORY
{
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 0x2000   /* full 8 KB */
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 0xFC00   /* 63 KB; page 63 (0x0800FC00) NVS reserved */
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))    /* must sit first @ 0x08000000 — the reset vectors */
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP (*(.init))
    KEEP (*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array :
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } >FLASH
  .init_array :
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } >FLASH
  .fini_array :
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /DISCARD/ : { libc.a ( * ) libm.a ( * ) libgcc.a ( * ) }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
