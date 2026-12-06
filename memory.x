/* nRF52840 MDK USB Dongle (UF2 bootloader 0.2.13, no SoftDevice).
 *
 * Flash map (from the bootloader's dfu_types.h and the factory image):
 *   0x00000000 MBR (4 KB)                       — never touch
 *   0x00001000 application (DFU_BANK_0_REGION_START = MBR_SIZE, since
 *              SD_MAGIC_OK() is false in the factory image)
 *   0x000F4000 UF2 bootloader + s140 lib (40 KB)
 *   0x000FE000 MBR params page (4 KB)
 *   0x000FF000 bootloader settings (4 KB)
 * App must end before 0xF2000: the last two pages (0xF2000..0xF4000)
 * are the rolling-counter append log (store.rs), kept out of the
 * linker's reach so app growth can never eat it.
 *   0x000F4000 UF2 bootloader + s140 lib (40 KB)
 *   0x000FE000 MBR params page (4 KB)
 *   0x000FF000 bootloader settings (4 KB)
 *
 * RAM: 256 KB, top of stack at 0x20040000 (factory image initial SP). */
MEMORY
{
  FLASH : ORIGIN = 0x00001000, LENGTH = 0xF2000 - 0x1000
  RAM   : ORIGIN = 0x20000000, LENGTH = 256K
}
