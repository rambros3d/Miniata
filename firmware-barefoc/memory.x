MEMORY
{
  /* Katapult (2.6 KB canboot) is flashed at 0x08000000 and owns bank-1 sector 0.
     The app links at 0x08002000 (56 KB ceiling), keeping it inside bank 1 so the
     Phase E1 config sector (bank 2, 0x0801E000) is untouched. */
  /* Katapult (2.6 KB canboot) is flashed at 0x08000000 and owns bank-1 sector 0 (8 KB).
     The app links at 0x08002000 with a 56 KB ceiling (sectors 1..7, Bank 1 only), ensuring the
     Phase E1 config sector (bank 2 sector 15, 0x0801E000..0x08020000) is never touched. */
  FLASH : ORIGIN = 0x08002000, LENGTH = 56K
  RAM : ORIGIN = 0x20000000, LENGTH = 32K
}

/* reserve top 8 bytes for Katapult cookie */
__stack_end = ORIGIN(RAM) + LENGTH(RAM);
