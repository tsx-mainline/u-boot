// SPDX-License-Identifier: GPL-2.0+
/*
 * Crestron xx50 panels (i.MX53): TSW-1050 and TSS-752.
 *
 * Based on board/nxp/mx53loco/mx53loco.c (same DA9053 PMIC on I2C1 0x48).
 *
 * The panels have no serial console that a user can reach. So the board
 * code turns on the backlight as early as it can: a lit, empty screen
 * shows that U-Boot runs. The kernel shows its own text on the LCD.
 *
 * One binary runs one DDR setup (the DCD of CONFIG_IMX_CONFIG). The model
 * comes from the product straps at run time (GPIO6_7..12). The table below
 * holds what U-Boot itself must do on each known model. For an unknown
 * model, U-Boot does only the SoC setup that both Crestron boot loaders
 * do, drives no board GPIO and boots the device tree of that model if the
 * card has one.
 *
 * Tags in the comments:
 *   EBOOT    decoded from the boot loader of the TSW-1050 (Windows CE)
 *   UBOOT752 decoded from the stock U-Boot of the TSS-752 (Android)
 *   VENDOR   decoded from the vendor Linux kernel 3.0.15 of the family
 *   DTS      from the Linux device trees imx53-crestron-<model>.dts
 *   MX53LOCO as on the Freescale i.MX53 QSB (mx53loco)
 */

#include <config.h>
#include <dialog_pmic.h>
#include <env.h>
#include <errno.h>
#include <i2c.h>
#include <init.h>
#include <net.h>
#include <asm/global_data.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <asm/arch/clock.h>
#include <asm/arch/imx-regs.h>
#include <asm/arch/iomux-mx53.h>
#include <asm/arch/sys_proto.h>
#include <asm/mach-imx/iomux-v3.h>
#include <asm/unaligned.h>
#include <linux/delay.h>
#include <linux/string.h>

DECLARE_GLOBAL_DATA_PTR;

#define IOMUXC_GPR1		(IOMUXC_BASE_ADDR + 0x004)
#define AIPS_OPACR(base, n)	((base) + 0x40 + 4 * (n))
#define WDOG_WMCR(base)		((base) + 0x08)
#define GPIO_GDIR(base)		((base) + 0x04)
#define GPIO_PSR(base)		((base) + 0x08)

#define PWM_CR			0x00
#define PWM_SAR			0x0c
#define PWM_PR			0x10
#define PWM_CR_EN		BIT(0)
#define PWM_CR_CLKSRC_IPG	BIT(16)

#define DA9053_I2C_BUS		0	/* I2C1 (alias i2c0) */
#define DA9053_I2C_ADDR		0x48
#define DA9053_VBCORE(mv)	(((mv) - 500) / 25)

/*
 * One GPIO write and the wait after it. The pad keeps its pad control
 * value unless the pad definition sets one.
 */
struct xx50_step {
	iomux_v3_cfg_t pad;
	unsigned int gpio;
	int value;
	unsigned int wait_ms;
};

struct xx50_model {
	unsigned int id;		/* the product straps */
	const char *name;		/* tsx_model */
	const char *product;		/* product_name of a new environment */
	u32 m4if_48_clear;		/* bits of M4IF 0x48 to clear */
	/* FEC power, in order. The PHY reset follows. */
	const struct xx50_step *fec_pwr;
	int n_fec_pwr;
	/* PHY reset: active low pulse */
	iomux_v3_cfg_t phy_rst_pad;
	unsigned int phy_rst_gpio;
	unsigned int phy_rst_us;
	unsigned int phy_rst_post_ms;
	/* Backlight supplies and enables, in order. PWM2 runs at 50 %. */
	const struct xx50_step *backlight;
	int n_backlight;
	iomux_v3_cfg_t pwm_pad;
};

/* TSS-752 (vendor board path TSM750) */
static const struct xx50_step tss752_fec_pwr[] = {
	/* GPIO1_2 low for 100 ms, then high for 100 ms (UBOOT752) */
	{ MX53_PAD_GPIO_2__GPIO1_2, IMX_GPIO_NR(1, 2), 0, 100 },
	{ MX53_PAD_GPIO_2__GPIO1_2, IMX_GPIO_NR(1, 2), 1, 100 },
};

/* TSW-1050 */
static const struct xx50_step tsw1050_fec_pwr[] = {
	/* "fec_pwr_on" GPIO1_2 high, pad 0xe4 (EBOOT), wait 100 ms (DTS) */
	{ NEW_PAD_CTRL(MX53_PAD_GPIO_2__GPIO1_2, 0xe4), IMX_GPIO_NR(1, 2), 1, 100 },
};

static const struct xx50_step tsw1050_backlight[] = {
	/* "disp1-bklt_en_3v3" GPIO1_13 high, wait 20 ms (DTS) */
	{ MX53_PAD_SD2_DATA2__GPIO1_13, IMX_GPIO_NR(1, 13), 1, 20 },
	/* "vled_en_3v3" GPIO2_12 high, wait 200 ms (DTS) */
	{ MX53_PAD_PATA_DATA12__GPIO2_12, IMX_GPIO_NR(2, 12), 1, 200 },
	/* "vled_sig_en" GPIO7_10 low = on (DTS). EBOOT drives it high first. */
	{ MX53_PAD_PATA_CS_1__GPIO7_10, IMX_GPIO_NR(7, 10), 0, 0 },
};

/*
 * The TSS-752 gets no early backlight: U-Boot does not power its LCD, and
 * a lit LCD with no power shows white. The ramdisk of the card shows the
 * boot splash about 1.5 s after the kernel starts.
 */
static const struct xx50_model xx50_models[] = {
	{
		.id = 0x26,
		.name = "tss752",
		.product = "TSS-752",
		.m4if_48_clear = BIT(9) | BIT(8),		/* UBOOT752 */
		.fec_pwr = tss752_fec_pwr,
		.n_fec_pwr = ARRAY_SIZE(tss752_fec_pwr),
		/* "fec-rst" GPIO7_6, 1 ms low (DTS) */
		.phy_rst_pad = MX53_PAD_PATA_DA_0__GPIO7_6,
		.phy_rst_gpio = IMX_GPIO_NR(7, 6),
		.phy_rst_us = 1000,
		.phy_rst_post_ms = 10,
	},
	{
		.id = 0x2f,
		.name = "tsw1050",
		.product = "TSW-1050",
		.m4if_48_clear = BIT(23),			/* EBOOT */
		.fec_pwr = tsw1050_fec_pwr,
		.n_fec_pwr = ARRAY_SIZE(tsw1050_fec_pwr),
		.phy_rst_pad = MX53_PAD_PATA_DA_0__GPIO7_6,
		.phy_rst_gpio = IMX_GPIO_NR(7, 6),
		.phy_rst_us = 1000,
		.phy_rst_post_ms = 10,
		.backlight = tsw1050_backlight,
		.n_backlight = ARRAY_SIZE(tsw1050_backlight),
		.pwm_pad = MX53_PAD_GPIO_1__PWM2_PWMO,
	},
};

/* The other product IDs of the vendor kernel (VENDOR getProductID) */
static const struct {
	unsigned int id;
	const char *name;
} xx50_vendor_ids[] = {
	{ 0x32, "TSC731" }, { 0x33, "TSC730" }, { 0x37, "TSW550" },
	{ 0x3a, "TSW731" }, { 0x3b, "TSW730" }, { 0x3c, "TST900" },
	{ 0x3d, "TST600" }, { 0x3e, "TSW750" }, { 0x3f, "TSR300" },
};

static unsigned int xx50_product_id, xx50_product_rev;
static const struct xx50_model *xx50_model;

/*
 * The product straps (VENDOR mx53_loco_io_init, getProductID): the ID
 * on GPIO6_7..12 (bit 0 first), the revision on GPIO6_13..16. The pads
 * keep their reset pad control (100 kOhm pull-up), as in the vendor
 * kernel. Read from Linux: TSS-752 0x26, TSW-1050 0x2f, revision 0 on
 * both, with the reset mux (GPIO) and the reset pad control.
 */
static const iomux_v3_cfg_t xx50_strap_pads[] = {
	MX53_PAD_NANDF_CLE__GPIO6_7,
	MX53_PAD_NANDF_ALE__GPIO6_8,
	MX53_PAD_NANDF_WP_B__GPIO6_9,
	MX53_PAD_NANDF_RB0__GPIO6_10,
	MX53_PAD_NANDF_CS0__GPIO6_11,
	MX53_PAD_NANDF_WE_B__GPIO6_12,
	MX53_PAD_NANDF_RE_B__GPIO6_13,
	MX53_PAD_NANDF_CS1__GPIO6_14,
	MX53_PAD_NANDF_CS2__GPIO6_15,
	MX53_PAD_NANDF_CS3__GPIO6_16,
};

static void xx50_read_straps(void)
{
	u32 psr;
	int i;

	imx_iomux_v3_setup_multiple_pads(xx50_strap_pads,
					 ARRAY_SIZE(xx50_strap_pads));
	clrbits_le32(GPIO_GDIR(GPIO6_BASE_ADDR), GENMASK(16, 7));
	udelay(10);
	psr = readl(GPIO_PSR(GPIO6_BASE_ADDR));
	xx50_product_id = (psr >> 7) & 0x3f;
	xx50_product_rev = (psr >> 13) & 0xf;

	xx50_model = NULL;
	for (i = 0; i < ARRAY_SIZE(xx50_models); i++)
		if (xx50_models[i].id == xx50_product_id)
			xx50_model = &xx50_models[i];
}

static const char *xx50_vendor_name(unsigned int id)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(xx50_vendor_ids); i++)
		if (xx50_vendor_ids[i].id == id)
			return xx50_vendor_ids[i].name;
	return "not known";
}

/*
 * The MAC is in the board EEPROM (M24M01 on I2C2 0x54, 16-bit offsets),
 * TESTED on a TSW-1050 from Linux: offset 0x00 holds the magic 0xdeadbabe
 * (little endian), offset 0x10 the MAC. The meaning of the other bytes is
 * not known.
 */
#define XX50_EEPROM_BUS		1	/* I2C2 (alias i2c1) */
#define XX50_EEPROM_ADDR	0x54
#define XX50_EEPROM_MAGIC	0xdeadbabe
#define XX50_EEPROM_MAC		0x10

static int xx50_eeprom_mac(u8 *mac)
{
	struct udevice *dev;
	u8 buf[XX50_EEPROM_MAC + 6];
	int ret;

	ret = i2c_get_chip_for_busnum(XX50_EEPROM_BUS, XX50_EEPROM_ADDR, 2, &dev);
	if (ret)
		return ret;
	ret = dm_i2c_read(dev, 0, buf, sizeof(buf));
	if (ret)
		return ret;
	if (get_unaligned_le32(buf) != XX50_EEPROM_MAGIC)
		return -ENOENT;
	memcpy(mac, buf + XX50_EEPROM_MAC, 6);
	return is_valid_ethaddr(mac) ? 0 : -EINVAL;
}

/*
 * SoC setup that the Crestron boot loaders do and mainline U-Boot does
 * not. lowlevel_init.S sets AIPS MPROT and, with MX5_KEEP_ROM_CLOCKS, keeps
 * the clocks of the boot ROM and turns on all CCGR gates (EBOOT and
 * UBOOT752 also end with all gates on). The M4IF 0x48 bits depend on the
 * model: board_init() sets them.
 */
static void xx50_soc_init(void)
{
	int i;

	/* AIPS OPACR0-4 = 0: no supervisor-only peripherals (EBOOT) */
	for (i = 0; i < 5; i++) {
		writel(0, AIPS_OPACR(AIPS1_BASE_ADDR, i));
		writel(0, AIPS_OPACR(AIPS2_BASE_ADDR, i));
	}
	/* M4IF 0x40 bits 15-0 = 0x2222, 0x44 |= 0x77 (EBOOT, UBOOT752) */
	clrsetbits_le32(M4IF_BASE_ADDR + 0x40, 0xffff, 0x2222);
	setbits_le32(M4IF_BASE_ADDR + 0x44, 0x77);
	/* IOMUXC GPR1 bits 16-12 = 0b10100 (EBOOT, UBOOT752) */
	clrsetbits_le32(IOMUXC_GPR1, 0x1f << 12, 0x14 << 12);
	/*
	 * The power-down counter of the watchdogs asserts WDOG_B 16 s after
	 * reset. Turn it off, as Linux imx2_wdt does at probe.
	 */
	writew(0, WDOG_WMCR(WDOG1_BASE_ADDR));
	writew(0, WDOG_WMCR(WDOG2_BASE_ADDR));
}

static void xx50_steps(const struct xx50_step *s, int n, const char *label)
{
	int i;

	for (i = 0; i < n; i++, s++) {
		imx_iomux_v3_setup_pad(s->pad);
		gpio_request(s->gpio, label);
		gpio_direction_output(s->gpio, s->value);
		if (s->wait_ms)
			mdelay(s->wait_ms);
	}
}

/* PWM2 at 20 kHz and 50 %: the backlight is on with either PWM polarity. */
static void xx50_pwm2_half(void)
{
	void __iomem *pwm = (void __iomem *)PWM2_BASE_ADDR;
	u32 period = mxc_get_clock(MXC_IPG_CLK) / 20000;

	writel(0, pwm + PWM_CR);
	writel(period / 2, pwm + PWM_SAR);
	writel(period - 2, pwm + PWM_PR);
	writel(PWM_CR_CLKSRC_IPG | PWM_CR_EN, pwm + PWM_CR);
}

static void xx50_backlight_on(const struct xx50_model *m)
{
	if (!m->n_backlight)
		return;
	imx_iomux_v3_setup_pad(m->pwm_pad);
	xx50_pwm2_half();
	xx50_steps(m->backlight, m->n_backlight, "backlight");
}

static void xx50_fec_power(const struct xx50_model *m)
{
	xx50_steps(m->fec_pwr, m->n_fec_pwr, "fec-pwr");
	imx_iomux_v3_setup_pad(m->phy_rst_pad);
	gpio_request(m->phy_rst_gpio, "phy-reset");
	gpio_direction_output(m->phy_rst_gpio, 0);
	udelay(m->phy_rst_us);
	gpio_set_value(m->phy_rst_gpio, 1);
	mdelay(m->phy_rst_post_ms);
}

/*
 * DA9053: read the core rails. Raise VDDGP (BUCKCORE) only when it is
 * below 1.05 V, the minimum for 800 MHz, to 1.1 V (the 800 MHz point of
 * the Linux device tree). U-Boot keeps the CPU clock of the boot ROM
 * (MX5_KEEP_ROM_CLOCKS). Linux sets the CPU clock and VDDGP later.
 */
static void xx50_pmic(void)
{
	struct udevice *dev;
	int core, pro, supply;
	char buf[64];

	if (i2c_get_chip_for_busnum(DA9053_I2C_BUS, DA9053_I2C_ADDR, 1, &dev)) {
		env_set("tsx_pmic", "no answer at I2C1 0x48");
		return;
	}
	core = dm_i2c_reg_read(dev, DA9053_BUCKCORE_REG);
	pro = dm_i2c_reg_read(dev, DA9053_BUCKPRO_REG);
	supply = dm_i2c_reg_read(dev, DA9053_SUPPLY_REG);
	snprintf(buf, sizeof(buf), "buckcore=0x%02x buckpro=0x%02x supply=0x%02x",
		 core & 0xff, pro & 0xff, supply & 0xff);
	env_set("tsx_pmic", buf);
	if (core < 0 || supply < 0)
		return;
	if ((core & DA9052_BUCKCORE_VBCORE) < DA9053_VBCORE(1050)) {
		dm_i2c_reg_write(dev, DA9053_BUCKCORE_REG,
				 (core & ~DA9052_BUCKCORE_VBCORE) | DA9052_BUCKCORE_BCOREEN |
				 DA9053_VBCORE(1100));
		dm_i2c_reg_write(dev, DA9053_SUPPLY_REG, supply | DA9052_SUPPLY_VBCOREGO);
		env_set("tsx_pmic_set", "vddgp 1.1 V");
	}
}

/*
 * The FEC driver takes the MAC of the IIM fuses when they hold a valid
 * one. The MAC fuses of the tested TSW-1050 are blank: its MAC is in the
 * board EEPROM. So when the fuses hold no valid MAC and the env has no
 * ethaddr, set ethaddr from the EEPROM.
 */
static void xx50_mac(void)
{
	u8 mac[6];
	int ret;

	imx_get_mac_from_fuse(0, mac);
	if (is_valid_ethaddr(mac)) {
		env_set("tsx_mac_src", "fuse");
		return;
	}
	if (eth_env_get_enetaddr("ethaddr", mac)) {
		env_set("tsx_mac_src", "env");
		return;
	}
	ret = xx50_eeprom_mac(mac);
	if (!ret) {
		eth_env_set_enetaddr("ethaddr", mac);
		env_set("tsx_mac_src", "eeprom");
	} else {
		env_set("tsx_mac_src", ret == -ENOENT ? "none (no EEPROM magic)" :
			"none (EEPROM read failed)");
	}
}

int board_early_init_f(void)
{
	xx50_soc_init();
	return 0;
}

int board_init(void)
{
	gd->bd->bi_boot_params = PHYS_SDRAM_1 + 0x100;
	xx50_read_straps();
	if (xx50_model && xx50_model->m4if_48_clear)
		clrbits_le32(M4IF_BASE_ADDR + 0x48, xx50_model->m4if_48_clear);
	return 0;
}

/* After the env, before the network (initr_net). */
int board_late_init(void)
{
	const struct xx50_model *m = xx50_model;
	char buf[64];

	env_set("tsx_model", m ? m->name : "unknown");
	snprintf(buf, sizeof(buf), "0x%02x rev %u (%s)", xx50_product_id,
		 xx50_product_rev, m ? m->product : xx50_vendor_name(xx50_product_id));
	env_set("tsx_product_id", buf);
	if (m && !env_get("fdtfile")) {
		snprintf(buf, sizeof(buf), "imx53-crestron-%s.dtb", m->name);
		env_set("fdtfile", buf);
	}
	if (m) {
		xx50_backlight_on(m);
		xx50_fec_power(m);
	}
	xx50_pmic();
	xx50_mac();
	return 0;
}

int checkboard(void)
{
	puts("Board: Crestron xx50\n");
	return 0;
}
