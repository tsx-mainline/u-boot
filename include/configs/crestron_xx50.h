/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Crestron xx50 panels (i.MX53). Based on include/configs/mx53loco.h.
 */

#ifndef __CRESTRON_XX50_H
#define __CRESTRON_XX50_H

#include <asm/arch/imx-regs.h>

#define CFG_MXC_UART_BASE		UART1_BASE

/* MMC: eSDHC1, the card slot */
#define CFG_SYS_FSL_ESDHC_ADDR		0

/* Two chip selects of 512 MiB (arch/arm/mach-imx/mx5/mx53_dram.c) */
#define PHYS_SDRAM_1			CSD0_BASE_ADDR
#define PHYS_SDRAM_1_SIZE		(gd->bd->bi_dram[0].size)
#define PHYS_SDRAM_2			CSD1_BASE_ADDR
#define PHYS_SDRAM_2_SIZE		(gd->bd->bi_dram[1].size)
#define PHYS_SDRAM_SIZE			(gd->ram_size)

#define CFG_SYS_SDRAM_BASE		(PHYS_SDRAM_1)
#define CFG_SYS_INIT_RAM_ADDR		(IRAM_BASE_ADDR)
#define CFG_SYS_INIT_RAM_SIZE		(IRAM_SIZE)

#endif
