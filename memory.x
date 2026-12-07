/* STM32F411CE (Black Pill), 512K flash / 128K RAM.
 *
 * Flash sectors: 0-3 16K, 4 64K, 5-7 128K. The firmware gets sectors 0-5
 * (256K); the last two sectors are data and must not be linked into:
 *   0x08040000  sector 6  config store (see src/store.rs)
 *   0x08060000  sector 7  "pkg" partition (nodem package uploads)
 */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 256K
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
