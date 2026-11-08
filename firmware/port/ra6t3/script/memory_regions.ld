/*
  Memory regions for the R7FA6T3BB3CFM (RA6T3, 256 KB code flash, 40 KB SRAM, 4 KB data flash), in the form the
  FSP static linker script (fsp.ld, FSP 5.4 layout) expects. Values follow the RA6T3 Hardware User's Manual
  memory map and the FSP MCU pack (.mcu/.devices/pg/memoryr7fa6t3bb3cfm.xmi: ROM 0x0..0x40000, RAM
  0x20000000..0x2000A000). The option-setting memory holds OFS0/OFS1/BPS/PBPS and the ID code (OSIS); the
  BSP places those registers through the OPTION_SETTING regions (see bsp_mcu_ofs_cfg.h).
*/
FLASH_START = 0x00000000;
FLASH_LENGTH = 0x40000;
RAM_START = 0x20000000;
RAM_LENGTH = 0xA000;
DATA_FLASH_START = 0x08000000;
DATA_FLASH_LENGTH = 0x1000;
OPTION_SETTING_START = 0x0100A100;
OPTION_SETTING_LENGTH = 0x100;
OPTION_SETTING_S_START = 0x0100A200;
OPTION_SETTING_S_LENGTH = 0x100;
ID_CODE_START = 0x0100A120;   /* OSIS (16 bytes) inside the option-setting memory */
ID_CODE_LENGTH = 0x10;
SDRAM_START = 0x90000000;
SDRAM_LENGTH = 0x0;
QSPI_FLASH_START = 0x60000000;
QSPI_FLASH_LENGTH = 0x0;
OSPI_DEVICE_0_START = 0x68000000;
OSPI_DEVICE_0_LENGTH = 0x0;
OSPI_DEVICE_1_START = 0x70000000;
OSPI_DEVICE_1_LENGTH = 0x0;
ITCM_START = 0x00000000;
ITCM_LENGTH = 0x0;
DTCM_START = 0x20000000;
DTCM_LENGTH = 0x0;
NS_OFFSET_START = 0x10000000;
