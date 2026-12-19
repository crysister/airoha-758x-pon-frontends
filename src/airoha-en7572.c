// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room host-driven optical frontend driver for Airoha EN7572 BOSA/LDD+LA.
 *
 * Operates EN7572 purely from the host over I2C runtime window 0x51 with the
 * internal MD32 microcontroller permanently disabled (EN7572_MD32_ENABLE = 0)
 * and zero binary firmware assets.
 *
 * Hardware blocks controlled directly via 0x51 CSRs:
 *   - Hardware Dual-Closed-Loop (DCL: APC + ERC) laser bias/modulation engine
 *     with automatic Open-Loop fallback and IAV/IMOD safety current clamps
 *   - TX eye-shaping (TX_CROSSING, TXOUTP_R, TR_BOOST) and PON MAC BEN gate
 *   - RX TIA / PGA analog gain/bandwidth and hardware RX LOS/SD comparators
 *   - 1 Hz host thermal loop: piecewise-linear APD boost DAC interpolation
 *     across the 4-point factory V(dac) curve, optional 32-point (-40..+115 C)
 *     APC/ERC LUT compensation, high-temperature optical power reduction, and
 *     SFF-8472 linear DDMI synthesis from hardware sigma-delta ADC accumulators
 */

#include <airoha-pon-frontend.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define EN7572_PROGRAM_ADDR		0x50
#define EN7572_RUNTIME_ADDR		0x51
#define EN7572_BOB_SIZE			512U

/* Identification and MD32 MCU gate (kept permanently at 0). */
#define EN7572_CHIP_ID_REG		0x0408
#define EN7572_CHIP_REV_REG		0x040a
#define EN7572_CHIP_ID			0x1388
#define EN7572_MD32_ENABLE		0x3018
#define EN7572_MD32_EN_BIT		BIT(0)

/* Analog TX / RX / APD / protection CSRs in 0x51 window (LE 32-bit). */
#define EN7572_BEN_CTRL			0x0100
#define   EN7572_BEN_MODE_MASK		GENMASK(3, 2)
#define   EN7572_BEN_MODE_NORMAL	FIELD_PREP(EN7572_BEN_MODE_MASK, 0)
#define   EN7572_BEN_MODE_OFF		FIELD_PREP(EN7572_BEN_MODE_MASK, 2)
#define   EN7572_TX_CROSSING_MASK	GENMASK(18, 12)

#define EN7572_TX_DRV_CTRL		0x0104
#define   EN7572_TR_BOOST_MASK		GENMASK(7, 4)
#define   EN7572_TXOUTP_R_MASK		GENMASK(29, 24)

#define EN7572_APC_ANA_VMON_SEL		0x0124
#define   EN7572_RG_APC_DAC_MASK	GENMASK(15, 8)

#define EN7572_IMPD_SINK		0x0128
#define   EN7572_ERC_CDAC_MASK		GENMASK(15, 8)
#define   EN7572_ERC_DAC_MASK		GENMASK(27, 16)

#define EN7572_RESERVE_TIA		0x0130
#define   EN7572_TIA_CUR_BIT		BIT(0)
#define   EN7572_TIA_GAIN_BW_MASK	GENMASK(13, 8)

#define EN7572_REP_PH_CAP_SEL		0x013c
#define   EN7572_PGA_CAP_MASK		GENMASK(6, 5)
#define   EN7572_PGA_GAIN_MASK		GENMASK(18, 16)

#define EN7572_TX_SD_CTRL		0x0154
#define   EN7572_TX_SD_DAC_MASK		GENMASK(20, 12)

#define EN7572_APD_CTRL			0x015c
#define   EN7572_APD_DAC_MASK		GENMASK(7, 0)
#define   EN7572_APD_EN_BIT		BIT(8)

#define EN7572_OCP_CTRL			0x0160
#define   EN7572_OCP_EN_BIT		BIT(30)

/* Digital reset & Dual-Closed-Loop (DCL: APC + ERC) engine CSRs. */
#define EN7572_RESET_CTRL		0x0200
#define   EN7572_RESET_RELEASE_MASK	GENMASK(31, 30)

#define EN7572_LOOP_CTRL		0x0208
#define   EN7572_LOOP_EN_BIT		BIT(0)
#define   EN7572_LOOP_SEL_MASK		GENMASK(6, 4)
#define   EN7572_LOOP_SEL_OPEN		0U
#define   EN7572_LOOP_SEL_DCL		2U

#define EN7572_DCL_CTRL_2		0x0210
#define   EN7572_DCL_IAV_MASK		GENMASK(12, 0)
#define   EN7572_DCL_IMOD_MASK		GENMASK(27, 16)

#define EN7572_DCL_SAFETY_IAV		0x0214
#define   EN7572_DCL_IAV_MAX_MASK	GENMASK(28, 16)

#define EN7572_ERC_LOOP_CNT		0x023c
#define   EN7572_ERC_CNT_MASK		GENMASK(3, 0)

#define EN7572_DCL_SAFETY_IMOD		0x0248
#define   EN7572_DCL_IMOD_MAX_MASK	GENMASK(11, 0)

#define EN7572_APC_LOOP_CNT		0x0304
#define   EN7572_APC_CNT_MASK		GENMASK(31, 16)

/* Hardware sigma-delta ADC accumulators & live laser current readouts. */
#define EN7572_CSR_VOLT_SUM		0x039c
#define EN7572_CSR_TEMP_SUM		0x03a0
#define EN7572_CSR_MPD_SUM		0x03a4
#define EN7572_CSR_RSSI_SUM		0x03a8
#define EN7572_CSR_IAV			0x03c4
#define   EN7572_CSR_IAV_CODE_MASK	GENMASK(12, 0)
#define EN7572_CSR_IBIAS_IMOD		0x03c8
#define   EN7572_CSR_IBIAS_MASK		GENMASK(11, 0)
#define   EN7572_CSR_IMOD_MASK		GENMASK(27, 16)

#define EN7572_TX_DISABLE_STATUS_REG	0x03e0
#define   EN7572_TX_DIS_PIN_BIT		BIT(8)
#define   EN7572_TX_DIS_SOFT_BIT	BIT(9)
#define EN7572_OCP_STATUS_REG		0x03e4
#define   EN7572_OCP_DETECTED_BIT	BIT(8)

#define EN7572_RX_LOS_COMP_REG		0x0424
#define   EN7572_RX_LOS_ACTIVE_BIT	BIT(24)

#define EN7572_LOS_CTRL_1		0x043c
#define   EN7572_RX_SD_DAC_MASK		GENMASK(23, 16)
#define   EN7572_RX_LOS_DAC_MASK	GENMASK(31, 24)

#define EN7572_SYSTEM_STATUS_REG	0x0488
#define   EN7572_SYS_TX_READY		BIT(0)

/* Electrical link settings between EN7572 and Airoha PON PHY / PCS. */
#define EN7572_GEPON_XPON_SETTING	0x0000014f
#define EN7572_XGPON_SFP_VALID_LEVEL	0x00000009
#define EN7572_XEPON_SFP_STATUS		0xdf800000
#define EN7572_PMA_XPON_SETTING0	0x00010001
#define EN7572_PMA_XPON_SETTING1	0x01010100

/*
 * 512-byte NVMEM BOB factory calibration offsets.
 *   A0 (0x000..0x0ff): 10G-EPON profile + 32-entry ERC/APC LUTs at 0xc0..0xff
 *   A2 (0x100..0x1ff): GPON / XG(S)-PON / 1G-EPON profile + shared BOSA APD/RX
 */
#define EN7572_BOB_A0_BASE		0
#define EN7572_BOB_A2_BASE		256
#define EN7572_BOB_CAL_FIRST		0x80U
#define EN7572_BOB_CAL_LAST		0xd7U

#define EN7572_BOB_IBIAS_CAL		0x84U
#define EN7572_BOB_IMOD_CAL		0x86U
#define EN7572_BOB_IAV_CAL		0x88U
#define EN7572_BOB_APC_CAL		0x8aU
#define EN7572_BOB_TIA_CUR		0x8cU
#define EN7572_BOB_ERC_CDAC		0x8dU
#define EN7572_BOB_ERC_DAC		0x8eU
#define EN7572_BOB_TIA_GAIN		0x90U
#define EN7572_BOB_TIA_BW		0x91U
#define EN7572_BOB_PGA_GAIN		0x92U
#define EN7572_BOB_PGA_CAP		0x93U
#define EN7572_BOB_TXOUTP_R		0x98U
#define EN7572_BOB_TX_CROSSING		0x99U
#define EN7572_BOB_TR_BOOST		0x9dU

/* Shared BOSA APD, thermal, RX DDMI and protection fields in A2. */
#define EN7572_BOB_SLOPE_DN		0xa0U
#define EN7572_BOB_SLOPE_UP		0xa1U
#define EN7572_BOB_VOLT_NT		0xa2U
#define EN7572_BOB_VOLT_0X00		0xa4U
#define EN7572_BOB_VOLT_0X40		0xa6U
#define EN7572_BOB_VOLT_0X80		0xa8U
#define EN7572_BOB_VOLT_0XC0		0xaaU
#define EN7572_BOB_TEMP_OFFSET		0xacU
#define EN7572_BOB_TSSI_CAL_1		0xb4U
#define EN7572_BOB_TXPWR_CAL_1		0xb6U
#define EN7572_BOB_TSSI_CAL_2		0xb8U
#define EN7572_BOB_TXPWR_CAL_2		0xbaU
#define EN7572_BOB_RSSI_CAL_1		0xbcU
#define EN7572_BOB_RXPWR_CAL_1		0xbeU
#define EN7572_BOB_RSSI_CAL_2		0xc0U
#define EN7572_BOB_RXPWR_CAL_2		0xc2U
#define EN7572_BOB_RSSI_CAL_3		0xc4U
#define EN7572_BOB_RXPWR_CAL_3		0xc6U
#define EN7572_BOB_RSSI_OFFSET		0xcaU
#define EN7572_BOB_APC_LUT_EN		0xceU
#define EN7572_BOB_ERC_LUT_EN		0xcfU
#define EN7572_BOB_TX_SD_DAC		0xd4U
#define EN7572_BOB_RX_OCP		0xdcU
#define EN7572_BOB_RX_LOS_DAC		0xdeU
#define EN7572_BOB_RX_SD_DAC		0xdfU
#define EN7572_BOB_IAV_MAX_LIMIT	0xe4U
#define EN7572_BOB_IMOD_MAX_LIMIT	0xe5U
#define EN7572_BOB_APC_RED_LMT		0xe7U
#define EN7572_BOB_CUSTOM_FUNC		0xe8U

/* Signed 32-entry (-40..+115 C, 5 C step) delta tables stored in BOB A0. */
#define EN7572_BOB_A0_ERC_LUT		0xc0U
#define EN7572_BOB_A0_APC_LUT		0xe0U
#define EN7572_LUT_ENTRIES		32U

#define EN7572_READY_POLL_MS		20U
#define EN7572_READY_POLL_WINDOW_MS	8000U
#define EN7572_READY_POLL_IDLE_MS	1000U
#define EN7572_READY_CONFIRM		8U
#define EN7572_CTRL_POLL_MS		1000U

static bool force_open_loop;
module_param(force_open_loop, bool, 0644);
MODULE_PARM_DESC(force_open_loop, "Force Open-Loop Ibias/Imod drive instead of hardware DCL");

static unsigned int adc_temp_shift = 8;
module_param(adc_temp_shift, uint, 0644);
MODULE_PARM_DESC(adc_temp_shift, "Right-shift applied to CSR_TEMP_SUM (0x03a0) for Q8.8 Celsius");

static int adc_temp_base_c = 25;
module_param(adc_temp_base_c, int, 0644);
MODULE_PARM_DESC(adc_temp_base_c, "Fallback die temperature (Celsius) when CSR_TEMP_SUM is uncalibrated");

static unsigned int adc_volt_shift = 8;
module_param(adc_volt_shift, uint, 0644);
MODULE_PARM_DESC(adc_volt_shift, "Right-shift applied to CSR_VOLT_SUM (0x039c) for 100 uV units");

static unsigned int adc_mpd_shift = 8;
module_param(adc_mpd_shift, uint, 0644);
MODULE_PARM_DESC(adc_mpd_shift, "Right-shift applied to CSR_MPD_SUM (0x03a4) for 16-bit TSSI code");

static unsigned int adc_rssi_shift = 8;
module_param(adc_rssi_shift, uint, 0644);
MODULE_PARM_DESC(adc_rssi_shift, "Right-shift applied to CSR_RSSI_SUM (0x03a8) for 16-bit RSSI code");

struct en7572_telemetry_cache {
	s16 temp_q8;
	u16 vcc_100uv;
	u16 tx_bias_2ua;
	u16 tx_power_01uw;
	u16 rx_power_01uw;
	u8 apd_dac;
	bool dcl_active;
	bool ocp_tripped;
	u32 raw_volt_sum;
	u32 raw_temp_sum;
	u32 raw_mpd_sum;
	u32 raw_rssi_sum;
	u32 raw_iav;
	u32 raw_ibias_imod;
};

struct en7572 {
	struct airoha_pon_frontend frontend;
	struct i2c_client *program;
	struct i2c_client *runtime;
	struct gpio_desc *tx_disable;
	struct mutex lock;
	u8 *bob;
	u16 chip_id;
	u16 chip_rev;
	bool bob_a0_valid;
	bool bob_a2_valid;
	bool prepared;
	enum airoha_pon_frontend_mode prepared_mode;
	int active_bob_base;
	bool tx_gate_enabled;

	struct delayed_work ctrl_work;
	struct delayed_work ready_work;
	unsigned long gate_opened;
	unsigned int tx_ready_confirm;
	bool tx_ready_state;
	struct en7572_telemetry_cache diag;
};

static u8 en7572_bob_u8(const struct en7572 *en, unsigned int base,
			unsigned int offset)
{
	return en->bob[base + offset];
}

static s8 en7572_bob_s8(const struct en7572 *en, unsigned int base,
			unsigned int offset)
{
	return (s8)en->bob[base + offset];
}

static u16 en7572_bob_u16(const struct en7572 *en, unsigned int base,
			  unsigned int offset)
{
	return get_unaligned_le16(en->bob + base + offset);
}

static bool en7572_bob_table_valid(const u8 *table)
{
	bool has_nonzero = false;
	bool has_non_ff = false;
	unsigned int offset;

	for (offset = EN7572_BOB_CAL_FIRST; offset <= EN7572_BOB_CAL_LAST;
	     offset++) {
		has_nonzero |= table[offset] != 0;
		has_non_ff |= table[offset] != 0xff;
	}

	return has_nonzero && has_non_ff;
}

static void en7572_apply_tx_ddmi_fallback(struct device *dev, struct en7572 *en)
{
	u8 *a0 = en->bob + EN7572_BOB_A0_BASE;
	const u8 *a2 = en->bob + EN7572_BOB_A2_BASE;
	u32 a0_tssi = get_unaligned_le32(a0 + EN7572_BOB_TSSI_CAL_1);
	u32 a2_tssi = get_unaligned_le32(a2 + EN7572_BOB_TSSI_CAL_1);

	if (a0_tssi != U32_MAX)
		return;

	memcpy(a0 + EN7572_BOB_TSSI_CAL_1, a2 + EN7572_BOB_TSSI_CAL_1, 8);
	dev_warn(dev, "BOB A0 TX DDMI is erased; copied 8 bytes from A2%s\n",
		 a2_tssi == U32_MAX ? " (A2 source is also erased)" : "");
}

/* EN7572 CSR transactions use a 16-bit big-endian subaddress and LE payload. */
static int en7572_read(struct i2c_client *client, u16 reg, void *data,
		       size_t len)
{
	u8 address[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg messages[] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(address),
			.buf = address,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = data,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, messages, ARRAY_SIZE(messages));
	if (ret == ARRAY_SIZE(messages))
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int en7572_write(struct i2c_client *client, u16 reg, const void *data,
			size_t len)
{
	u8 buffer[2 + sizeof(u32)];
	struct i2c_msg message = {
		.addr = client->addr,
		.flags = 0,
		.buf = buffer,
	};
	int ret;

	if (len > sizeof(u32))
		return -EINVAL;

	buffer[0] = reg >> 8;
	buffer[1] = reg & 0xff;
	memcpy(buffer + 2, data, len);
	message.len = 2 + len;

	ret = i2c_transfer(client->adapter, &message, 1);
	if (ret == 1)
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int en7572_read_u16(struct i2c_client *client, u16 reg, u16 *value)
{
	u8 data[2];
	int ret;

	ret = en7572_read(client, reg, data, sizeof(data));
	if (!ret)
		*value = get_unaligned_le16(data);

	return ret;
}

static int en7572_read_u32(struct i2c_client *client, u16 reg, u32 *value)
{
	u8 data[4];
	int ret;

	ret = en7572_read(client, reg, data, sizeof(data));
	if (!ret)
		*value = get_unaligned_le32(data);

	return ret;
}

static int en7572_update_bits(struct en7572 *en, u16 reg, u32 mask, u32 value)
{
	u8 data[4];
	u32 old, new;
	int ret;

	ret = en7572_read(en->runtime, reg, data, sizeof(data));
	if (ret)
		return ret;

	old = get_unaligned_le32(data);
	new = (old & ~mask) | (value & mask);
	if (new == old)
		return 0;

	put_unaligned_le32(new, data);
	return en7572_write(en->runtime, reg, data, sizeof(data));
}

static int en7572_load_bob(struct device *dev, struct en7572 *en)
{
	struct nvmem_cell *cell;
	void *data;
	size_t size;
	int ret;
	bool loaded = false;

	memset(en->bob, 0xff, EN7572_BOB_SIZE);

	cell = devm_nvmem_cell_get(dev, "calibration");
	if (IS_ERR(cell)) {
		ret = PTR_ERR(cell);
		if (ret == -EPROBE_DEFER)
			return ret;

		dev_warn(dev, "PON calibration NVMEM unavailable (%d); TX gated until calibrated\n",
			 ret);
		goto validate;
	}

	data = nvmem_cell_read(cell, &size);
	if (IS_ERR(data)) {
		ret = PTR_ERR(data);
		if (ret == -EPROBE_DEFER)
			return ret;

		dev_warn(dev, "failed to read EN7572 NVMEM calibration (%d)\n",
			 ret);
		goto validate;
	}

	if (size != EN7572_BOB_SIZE) {
		dev_warn(dev, "EN7572 calibration cell is %zu bytes (expected %u)\n",
			 size, EN7572_BOB_SIZE);
		kfree(data);
		goto validate;
	}

	memcpy(en->bob, data, EN7572_BOB_SIZE);
	kfree(data);
	loaded = true;

validate:
	en->bob_a0_valid = en7572_bob_table_valid(en->bob + EN7572_BOB_A0_BASE);
	en->bob_a2_valid = en7572_bob_table_valid(en->bob + EN7572_BOB_A2_BASE);

	if (!en->bob_a0_valid)
		dev_warn(dev, "BOB A0 calibration area is empty; %s\n",
			 en->bob_a2_valid ?
				 "XE/XES will fall back to A2 calibration (1270/1577 nm)" :
				 "XE/XES TX remains blocked");
	if (!en->bob_a2_valid)
		dev_warn(dev, "BOB A2 calibration area is empty; XG/XGS TX remains blocked\n");

	en7572_apply_tx_ddmi_fallback(dev, en);

	dev_info(dev, "BOB %s (zero-firmware host mode): A0=%s A2=%s\n",
		 loaded ? "loaded from NVMEM" : "unpopulated",
		 en->bob_a0_valid ? "valid" : "empty",
		 en->bob_a2_valid ? "valid" : "empty");

	return 0;
}

static int en7572_bob_base(enum airoha_pon_frontend_mode mode)
{
	switch (mode) {
	case AIROHA_PON_FRONTEND_MODE_GPON:
	case AIROHA_PON_FRONTEND_MODE_XGPON:
	case AIROHA_PON_FRONTEND_MODE_XGSPON:
	case AIROHA_PON_FRONTEND_MODE_EPON_1G:
		return EN7572_BOB_A2_BASE;
	case AIROHA_PON_FRONTEND_MODE_EPON_10G_1G:
	case AIROHA_PON_FRONTEND_MODE_EPON_10G_10G:
		return EN7572_BOB_A0_BASE;
	default:
		return -EOPNOTSUPP;
	}
}

static int en7572_resolve_bob_base(const struct en7572 *en,
				   enum airoha_pon_frontend_mode mode,
				   bool *used_a2_fallback)
{
	int base = en7572_bob_base(mode);

	if (used_a2_fallback)
		*used_a2_fallback = false;
	if (base < 0)
		return base;

	if (base == EN7572_BOB_A0_BASE) {
		if (en->bob_a0_valid)
			return EN7572_BOB_A0_BASE;
		if (en->bob_a2_valid) {
			if (used_a2_fallback)
				*used_a2_fallback = true;
			return EN7572_BOB_A2_BASE;
		}
		return -EAGAIN;
	}

	return en->bob_a2_valid ? EN7572_BOB_A2_BASE : -EAGAIN;
}

static const char *en7572_mode_name(enum airoha_pon_frontend_mode mode)
{
	switch (mode) {
	case AIROHA_PON_FRONTEND_MODE_GPON:
		return "gpon-a2";
	case AIROHA_PON_FRONTEND_MODE_XGPON:
		return "xgpon-a2";
	case AIROHA_PON_FRONTEND_MODE_XGSPON:
		return "xgspon-a2";
	case AIROHA_PON_FRONTEND_MODE_EPON_1G:
		return "epon-1g-a2";
	case AIROHA_PON_FRONTEND_MODE_EPON_10G_1G:
		return "epon-10g-1g-a0";
	case AIROHA_PON_FRONTEND_MODE_EPON_10G_10G:
		return "epon-10g-10g-a0";
	default:
		return "unsupported";
	}
}

/*
 * Inverse piecewise-linear interpolation of APD boost DAC code (0x00..0xF8)
 * from target Vapd (in 1/8 V units) across the 4 factory calibration knots
 * VOLT_0x00, VOLT_0x40, VOLT_0x80, VOLT_0xC0 stored in BOB A2.
 */
static bool en7572_compute_apd_dac(const struct en7572 *en, int temp_c,
				   u8 *dac_out)
{
	static const int dac_knots[4] = { 0x00, 0x40, 0x80, 0xc0 };
	int v_knots[4];
	int volt_nt, slope, target_q3;
	int i, seg = 2;
	int dv, ddac, dac;

	if (!en->bob_a2_valid)
		return false;

	volt_nt = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_VOLT_NT);
	if (volt_nt == 0 || volt_nt == 0xffff)
		return false;

	v_knots[0] = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_VOLT_0X00);
	v_knots[1] = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_VOLT_0X40);
	v_knots[2] = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_VOLT_0X80);
	v_knots[3] = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_VOLT_0XC0);

	for (i = 0; i < 4; i++) {
		if (v_knots[i] == 0 || v_knots[i] == 0xffff)
			return false;
		if (i > 0 && v_knots[i] <= v_knots[i - 1])
			return false;
	}

	/*
	 * Factory slopes are stored in V/1024 per C = (1/8 V)/128 per C.
	 * VOLT_NT is stored in 1/8 V units at 25 C.
	 */
	if (temp_c >= 25) {
		slope = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
				      EN7572_BOB_SLOPE_UP);
		if (slope == 0xff)
			slope = 0;
		target_q3 = volt_nt + ((temp_c - 25) * slope) / 128;
	} else {
		slope = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
				      EN7572_BOB_SLOPE_DN);
		if (slope == 0xff)
			slope = 0;
		target_q3 = volt_nt - ((25 - temp_c) * slope) / 128;
	}

	if (target_q3 <= v_knots[0]) {
		*dac_out = 0x00;
		return true;
	}
	for (i = 0; i < 3; i++) {
		if (target_q3 <= v_knots[i + 1]) {
			seg = i;
			break;
		}
	}

	dv = v_knots[seg + 1] - v_knots[seg];
	ddac = dac_knots[seg + 1] - dac_knots[seg];
	dac = dac_knots[seg] +
	      DIV_ROUND_CLOSEST((target_q3 - v_knots[seg]) * ddac, dv);
	*dac_out = (u8)clamp(dac, 0x00, 0xf8);
	return true;
}

static u16 en7572_interp_linear_u16(int x, int x1, int y1, int x2, int y2)
{
	s64 num;
	int dx = x2 - x1;
	int y;

	if (dx == 0)
		return (u16)clamp(y1, 0, 0xffff);

	num = (s64)(x - x1) * (y2 - y1);
	y = y1 + (int)div_s64(num, dx);
	return (u16)clamp(y, 0, 0xffff);
}

static u16 en7572_compute_tx_power_01uw(const struct en7572 *en, int base,
					u16 tssi_code)
{
	u16 t1, p1, t2, p2;

	if (!en->tx_gate_enabled || base < 0)
		return 0;

	t1 = en7572_bob_u16(en, base, EN7572_BOB_TSSI_CAL_1);
	p1 = en7572_bob_u16(en, base, EN7572_BOB_TXPWR_CAL_1);
	t2 = en7572_bob_u16(en, base, EN7572_BOB_TSSI_CAL_2);
	p2 = en7572_bob_u16(en, base, EN7572_BOB_TXPWR_CAL_2);

	if (t1 == 0xffff || p1 == 0xffff)
		return 0;
	if (t2 == 0xffff || p2 == 0xffff || t1 == t2)
		t2 = 0, p2 = 0;

	return en7572_interp_linear_u16(tssi_code, t2, p2, t1, p1);
}

static u16 en7572_compute_rx_power_01uw(const struct en7572 *en, u16 rssi_raw)
{
	u16 r1, p1, r2, p2, r3, p3, roff;
	int rssi;

	if (!en->bob_a2_valid)
		return 0;

	r1 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RSSI_CAL_1);
	p1 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RXPWR_CAL_1);
	r2 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RSSI_CAL_2);
	p2 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RXPWR_CAL_2);
	r3 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RSSI_CAL_3);
	p3 = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RXPWR_CAL_3);
	roff = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_RSSI_OFFSET);

	if (r1 == 0xffff || p1 == 0xffff)
		return 0;

	rssi = (int)rssi_raw - ((roff != 0xffff) ? (int)roff : 0);
	if (rssi <= 0)
		return 0;

	if (r2 != 0xffff && p2 != 0xffff && r2 != r1) {
		if (r3 != 0xffff && p3 != 0xffff && r3 != r2) {
			/* Sort dynamic range across (0,0) -> (r3,p3) -> (r2,p2) -> (r1,p1) or ascending. */
			if (r1 < r2 && r2 < r3) {
				if (rssi <= r1)
					return en7572_interp_linear_u16(rssi, 0, 0, r1, p1);
				if (rssi <= r2)
					return en7572_interp_linear_u16(rssi, r1, p1, r2, p2);
				return en7572_interp_linear_u16(rssi, r2, p2, r3, p3);
			}
			if (r3 < r2 && r2 < r1) {
				if (rssi <= r3)
					return en7572_interp_linear_u16(rssi, 0, 0, r3, p3);
				if (rssi <= r2)
					return en7572_interp_linear_u16(rssi, r3, p3, r2, p2);
				return en7572_interp_linear_u16(rssi, r2, p2, r1, p1);
			}
		}
		return en7572_interp_linear_u16(rssi, r2, p2, r1, p1);
	}

	return en7572_interp_linear_u16(rssi, 0, 0, r1, p1);
}

static unsigned int en7572_temp_lut_index(int temp_c)
{
	int clamped = clamp(temp_c, -40, 115);

	return (unsigned int)((clamped + 40) / 5);
}

/*
 * Reset EN7572 digital/analog blocks while keeping the internal MD32 MCU
 * permanently disabled (0x3018 = 0) and external optical burst gated off.
 */
static int en7572_hw_init_host_mode_locked(struct en7572 *en)
{
	u8 rx_ocp, los_dac, sd_dac;
	u16 tx_sd_dac;
	int ret;

	if (en->tx_disable)
		gpiod_set_value_cansleep(en->tx_disable, 1);

	/* 1. Close PON burst-enable gate and assert soft TX_DIS during reset. */
	ret = en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
				 EN7572_BEN_MODE_OFF);
	if (ret)
		return ret;

	/* 2. Permanently halt MD32 MCU: zero binary firmware will ever run. */
	ret = en7572_update_bits(en, EN7572_MD32_ENABLE, EN7572_MD32_EN_BIT, 0);
	if (ret)
		return ret;

	/* 3. Disable OCP and APD boost converter across digital reset pulse. */
	ret = en7572_update_bits(en, EN7572_OCP_CTRL, EN7572_OCP_EN_BIT, 0);
	if (ret)
		return ret;

	ret = en7572_update_bits(en, EN7572_APD_CTRL, EN7572_APD_EN_BIT, 0);
	if (ret)
		return ret;

	usleep_range(5000, 8000);

	/* 4. Pulse RESET_CTRL[31:30] 0 -> 3 to initialize analog/CSR state. */
	ret = en7572_update_bits(en, EN7572_RESET_CTRL,
				 EN7572_RESET_RELEASE_MASK, 0);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	ret = en7572_update_bits(en, EN7572_RESET_CTRL,
				 EN7572_RESET_RELEASE_MASK,
				 EN7572_RESET_RELEASE_MASK);
	if (ret)
		return ret;

	/* Re-assert MD32_ENABLE = 0 and BEN = OFF post-reset. */
	ret = en7572_update_bits(en, EN7572_MD32_ENABLE, EN7572_MD32_EN_BIT, 0);
	if (ret)
		return ret;

	ret = en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
				 EN7572_BEN_MODE_OFF);
	if (ret)
		return ret;

	if (!en->bob_a2_valid)
		return 0;

	/* 5. Program calibrated RX LOS / SD comparator thresholds & OCP. */
	los_dac = en7572_bob_u8(en, EN7572_BOB_A2_BASE, EN7572_BOB_RX_LOS_DAC);
	sd_dac = en7572_bob_u8(en, EN7572_BOB_A2_BASE, EN7572_BOB_RX_SD_DAC);
	if (los_dac != 0xff && los_dac != 0) {
		ret = en7572_update_bits(en, EN7572_LOS_CTRL_1,
					 EN7572_RX_LOS_DAC_MASK,
					 FIELD_PREP(EN7572_RX_LOS_DAC_MASK,
						    los_dac));
		if (ret)
			return ret;
	}
	if (sd_dac != 0xff && sd_dac != 0) {
		ret = en7572_update_bits(en, EN7572_LOS_CTRL_1,
					 EN7572_RX_SD_DAC_MASK,
					 FIELD_PREP(EN7572_RX_SD_DAC_MASK,
						    sd_dac));
		if (ret)
			return ret;
	}

	tx_sd_dac = en7572_bob_u16(en, EN7572_BOB_A2_BASE, EN7572_BOB_TX_SD_DAC);
	if (tx_sd_dac != 0xffff && tx_sd_dac != 0) {
		ret = en7572_update_bits(en, EN7572_TX_SD_CTRL,
					 EN7572_TX_SD_DAC_MASK,
					 FIELD_PREP(EN7572_TX_SD_DAC_MASK,
						    tx_sd_dac & 0x1ffU));
		if (ret)
			return ret;
	}

	rx_ocp = en7572_bob_u8(en, EN7572_BOB_A2_BASE, EN7572_BOB_RX_OCP);
	if (rx_ocp == 1) {
		ret = en7572_update_bits(en, EN7572_OCP_CTRL,
					 EN7572_OCP_EN_BIT, EN7572_OCP_EN_BIT);
		if (ret)
			return ret;
	}

	/* 6. Seed initial 25 C APD bias voltage if calibrated in BOB A2. */
	if (en7572_compute_apd_dac(en, 25, &en->diag.apd_dac)) {
		ret = en7572_update_bits(en, EN7572_APD_CTRL,
					 EN7572_APD_DAC_MASK | EN7572_APD_EN_BIT,
					 FIELD_PREP(EN7572_APD_DAC_MASK,
						    en->diag.apd_dac) |
					 EN7572_APD_EN_BIT);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Sample hardware ADC accumulators, update thermal APD boost DAC and optional
 * APC/ERC temperature compensation LUTs, and refresh cached SFF-8472 telemetry.
 * Caller holds en->lock.
 */
static void en7572_refresh_loop_and_telemetry_locked(struct en7572 *en)
{
	u32 volt_sum = 0, temp_sum = 0, mpd_sum = 0, rssi_sum = 0;
	u32 iav_reg = 0, ibias_imod_reg = 0, ocp_reg = 0;
	u16 ibias_code, tssi_code, rssi_code;
	int temp_c;
	s16 temp_q8;
	s8 temp_off = 0;
	u8 apd_dac;

	if (en7572_read_u32(en->runtime, EN7572_CSR_VOLT_SUM, &volt_sum) ||
	    en7572_read_u32(en->runtime, EN7572_CSR_TEMP_SUM, &temp_sum) ||
	    en7572_read_u32(en->runtime, EN7572_CSR_MPD_SUM, &mpd_sum) ||
	    en7572_read_u32(en->runtime, EN7572_CSR_RSSI_SUM, &rssi_sum) ||
	    en7572_read_u32(en->runtime, EN7572_CSR_IAV, &iav_reg) ||
	    en7572_read_u32(en->runtime, EN7572_CSR_IBIAS_IMOD,
			    &ibias_imod_reg) ||
	    en7572_read_u32(en->runtime, EN7572_OCP_STATUS_REG, &ocp_reg))
		return;

	en->diag.raw_volt_sum = volt_sum;
	en->diag.raw_temp_sum = temp_sum;
	en->diag.raw_mpd_sum = mpd_sum;
	en->diag.raw_rssi_sum = rssi_sum;
	en->diag.raw_iav = iav_reg;
	en->diag.raw_ibias_imod = ibias_imod_reg;
	en->diag.ocp_tripped = !!(ocp_reg & EN7572_OCP_DETECTED_BIT);

	if (en->bob_a2_valid) {
		u8 raw_off = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
					   EN7572_BOB_TEMP_OFFSET);

		if (raw_off != 0xff)
			temp_off = (s8)raw_off;
	}

	if (temp_sum != 0 && temp_sum != U32_MAX) {
		u32 scaled = temp_sum >> min(adc_temp_shift, 24U);
		int q8 = (int)scaled + ((int)temp_off * 256);

		temp_q8 = (s16)clamp(q8, -40 * 256, 125 * 256);
	} else {
		temp_q8 = (s16)(clamp(adc_temp_base_c + (int)temp_off,
				      -40, 125) * 256);
	}
	temp_c = temp_q8 / 256;
	en->diag.temp_q8 = temp_q8;

	if (volt_sum != 0 && volt_sum != U32_MAX) {
		u32 v = volt_sum >> min(adc_volt_shift, 24U);

		en->diag.vcc_100uv = (u16)clamp_val(v, 25000U, 40000U);
	} else {
		en->diag.vcc_100uv = 33000U;
	}

	/* CSR_IBIAS_IMOD[11:0]: 4095 full-scale = 100.0 mA = 50000 * (2 uA). */
	ibias_code = FIELD_GET(EN7572_CSR_IBIAS_MASK, ibias_imod_reg);
	en->diag.tx_bias_2ua = en->tx_gate_enabled ?
		(u16)DIV_ROUND_CLOSEST((u32)ibias_code * 50000U, 4095U) : 0;

	tssi_code = (u16)min_t(u32, mpd_sum >> min(adc_mpd_shift, 24U), 0xffffU);
	rssi_code = (u16)min_t(u32, rssi_sum >> min(adc_rssi_shift, 24U), 0xffffU);

	en->diag.tx_power_01uw = en7572_compute_tx_power_01uw(
		en, en->prepared ? en->active_bob_base : -1, tssi_code);
	en->diag.rx_power_01uw = en7572_compute_rx_power_01uw(en, rssi_code);

	/* Closed-loop APD boost voltage tracking across temperature. */
	if (en7572_compute_apd_dac(en, temp_c, &apd_dac) &&
	    apd_dac != en->diag.apd_dac) {
		if (!en7572_update_bits(en, EN7572_APD_CTRL,
					EN7572_APD_DAC_MASK | EN7572_APD_EN_BIT,
					FIELD_PREP(EN7572_APD_DAC_MASK, apd_dac) |
					EN7572_APD_EN_BIT))
			en->diag.apd_dac = apd_dac;
	}

	/* Optional APC / ERC thermal LUT delta & high-temperature protection. */
	if (en->prepared && en->active_bob_base >= 0 && en->diag.dcl_active &&
	    en->bob_a2_valid) {
		unsigned int idx = en7572_temp_lut_index(temp_c);
		int base = en->active_bob_base;
		u8 apc_lut_en = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
					      EN7572_BOB_APC_LUT_EN);
		u8 erc_lut_en = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
					      EN7572_BOB_ERC_LUT_EN);
		u8 red_lmt = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
					   EN7572_BOB_APC_RED_LMT);
		u8 custom = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
					  EN7572_BOB_CUSTOM_FUNC);
		int apc_dac = en7572_bob_u8(en, base, EN7572_BOB_APC_CAL);
		int erc_dac = en7572_bob_u16(en, base, EN7572_BOB_ERC_DAC) & 0xfff;

		if (apc_lut_en == 1 && en->bob_a0_valid &&
		    idx < EN7572_LUT_ENTRIES) {
			s8 d_apc = en7572_bob_s8(en, EN7572_BOB_A0_BASE,
						 EN7572_BOB_A0_APC_LUT + idx);

			if (d_apc != -1)
				apc_dac += d_apc;
		}
		/* High-temp adaptive optical power reduction (bit 1 == 0 active). */
		if (red_lmt != 0xff && red_lmt >= 60 && temp_c > (int)red_lmt &&
		    !(custom & BIT(1))) {
			apc_dac -= (temp_c - (int)red_lmt);
		}
		apc_dac = clamp(apc_dac, 1, 0xfe);
		en7572_update_bits(en, EN7572_APC_ANA_VMON_SEL,
				   EN7572_RG_APC_DAC_MASK,
				   FIELD_PREP(EN7572_RG_APC_DAC_MASK,
					      (u32)apc_dac));

		if (erc_lut_en == 1 && en->bob_a0_valid &&
		    idx < EN7572_LUT_ENTRIES) {
			s8 d_erc = en7572_bob_s8(en, EN7572_BOB_A0_BASE,
						 EN7572_BOB_A0_ERC_LUT + idx);

			if (d_erc != -1) {
				erc_dac = clamp(erc_dac + ((int)d_erc * 16),
						0, 0xfff);
				en7572_update_bits(en, EN7572_IMPD_SINK,
						   EN7572_ERC_DAC_MASK,
						   FIELD_PREP(EN7572_ERC_DAC_MASK,
							      (u32)erc_dac));
			}
		}
	}
}

static void en7572_ctrl_work(struct work_struct *work)
{
	struct en7572 *en = container_of(to_delayed_work(work), struct en7572,
					 ctrl_work);

	mutex_lock(&en->lock);
	en7572_refresh_loop_and_telemetry_locked(en);
	mutex_unlock(&en->lock);

	schedule_delayed_work(&en->ctrl_work,
			      msecs_to_jiffies(EN7572_CTRL_POLL_MS));
}

static bool en7572_tx_ready_cached(struct airoha_pon_frontend *frontend)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);

	return READ_ONCE(en->tx_ready_state);
}

static void en7572_ready_work(struct work_struct *work)
{
	struct en7572 *en = container_of(to_delayed_work(work), struct en7572,
					 ready_work);
	bool ready;
	unsigned int delay;
	u32 sys = 0;

	if (!READ_ONCE(en->tx_gate_enabled))
		return;

	if (en7572_read_u32(en->runtime, EN7572_SYSTEM_STATUS_REG, &sys)) {
		schedule_delayed_work(&en->ready_work,
				      msecs_to_jiffies(EN7572_READY_POLL_MS));
		return;
	}

	if (!READ_ONCE(en->tx_gate_enabled))
		return;

	ready = !!(sys & EN7572_SYS_TX_READY);
	if (ready) {
		unsigned int confirm = READ_ONCE(en->tx_ready_confirm);

		if (confirm < EN7572_READY_CONFIRM) {
			confirm++;
			WRITE_ONCE(en->tx_ready_confirm, confirm);
		}
		ready = (confirm >= EN7572_READY_CONFIRM);
	} else {
		WRITE_ONCE(en->tx_ready_confirm, 0);
	}

	if (ready != READ_ONCE(en->tx_ready_state)) {
		WRITE_ONCE(en->tx_ready_state, ready);
		if (ready)
			dev_info(&en->program->dev,
				 "host-driven TX path ready %u ms after gate opened\n",
				 jiffies_to_msecs(jiffies - en->gate_opened));
	}

	if (ready ||
	    time_after(jiffies,
		       en->gate_opened +
			       msecs_to_jiffies(EN7572_READY_POLL_WINDOW_MS)))
		delay = EN7572_READY_POLL_IDLE_MS;
	else
		delay = EN7572_READY_POLL_MS;

	schedule_delayed_work(&en->ready_work, msecs_to_jiffies(delay));
}

static int en7572_program_safety_limits_locked(struct en7572 *en)
{
	u8 iav_max, imod_max;
	int ret;

	if (!en->bob_a2_valid)
		return 0;

	iav_max = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
				EN7572_BOB_IAV_MAX_LIMIT);
	if (iav_max != 0 && iav_max != 0xff) {
		u32 limit = (((u32)iav_max << 5) | 0x1eU) & 0x1fffU;

		ret = en7572_update_bits(en, EN7572_DCL_SAFETY_IAV,
					 EN7572_DCL_IAV_MAX_MASK,
					 FIELD_PREP(EN7572_DCL_IAV_MAX_MASK,
						    limit));
		if (ret)
			return ret;
	}

	imod_max = en7572_bob_u8(en, EN7572_BOB_A2_BASE,
				 EN7572_BOB_IMOD_MAX_LIMIT);
	if (imod_max != 0 && imod_max != 0xff) {
		u32 limit = (((u32)imod_max << 4) | 0x0fU) & 0xfffU;

		ret = en7572_update_bits(en, EN7572_DCL_SAFETY_IMOD,
					 EN7572_DCL_IMOD_MAX_MASK,
					 FIELD_PREP(EN7572_DCL_IMOD_MAX_MASK,
						    limit));
		if (ret)
			return ret;
	}

	return 0;
}

static int en7572_prepare(struct airoha_pon_frontend *frontend,
			  enum airoha_pon_frontend_mode mode)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	bool used_a2_fallback = false;
	u16 ibias, imod, iav, erc_dac;
	u8 apc_cal, erc_cdac, tia_cur, tia_gain, tia_bw, pga_gain, pga_cap;
	u8 tx_cross, txout_r, tr_boost;
	u32 loop_sel, tia;
	int base, ret;

	base = en7572_resolve_bob_base(en, mode, &used_a2_fallback);
	if (base == -EOPNOTSUPP)
		return base;

	if (base < 0) {
		mutex_lock(&en->lock);
		en->prepared = false;
		en->active_bob_base = -1;
		WRITE_ONCE(en->tx_gate_enabled, false);
		WRITE_ONCE(en->tx_ready_confirm, 0);
		WRITE_ONCE(en->tx_ready_state, false);
		cancel_delayed_work(&en->ready_work);
		if (en->tx_disable)
			gpiod_set_value_cansleep(en->tx_disable, 1);
		en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
				   EN7572_BEN_MODE_OFF);
		mutex_unlock(&en->lock);
		dev_warn(&en->program->dev,
			 "refusing %s prepare: BOB calibration table is empty\n",
			 en7572_mode_name(mode));
		return -EAGAIN;
	}

	if (used_a2_fallback)
		dev_warn(&en->program->dev,
			 "%s: BOB A0 is empty; falling back to A2 calibration (1270/1577 nm)\n",
			 en7572_mode_name(mode));

	mutex_lock(&en->lock);
	en->prepared = false;
	en->active_bob_base = -1;
	WRITE_ONCE(en->tx_gate_enabled, false);
	WRITE_ONCE(en->tx_ready_confirm, 0);
	WRITE_ONCE(en->tx_ready_state, false);
	cancel_delayed_work(&en->ready_work);

	/* Keep MD32 disabled and BEN closed while updating analog parameters. */
	ret = en7572_update_bits(en, EN7572_MD32_ENABLE, EN7572_MD32_EN_BIT, 0);
	if (ret)
		goto out_unlock;

	ret = en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
				 EN7572_BEN_MODE_OFF);
	if (ret)
		goto out_unlock;

	/* Eye-shaping parameters (TX_CROSSING, TXOUTP_R, TR_BOOST). */
	tx_cross = en7572_bob_u8(en, base, EN7572_BOB_TX_CROSSING);
	if (tx_cross < 0x7f) {
		ret = en7572_update_bits(en, EN7572_BEN_CTRL,
					 EN7572_TX_CROSSING_MASK,
					 FIELD_PREP(EN7572_TX_CROSSING_MASK,
						    tx_cross));
		if (ret)
			goto out_unlock;
	}

	txout_r = en7572_bob_u8(en, base, EN7572_BOB_TXOUTP_R);
	if (txout_r < 0x3f) {
		ret = en7572_update_bits(en, EN7572_TX_DRV_CTRL,
					 EN7572_TXOUTP_R_MASK,
					 FIELD_PREP(EN7572_TXOUTP_R_MASK,
						    txout_r));
		if (ret)
			goto out_unlock;
	}

	tr_boost = en7572_bob_u8(en, base, EN7572_BOB_TR_BOOST);
	if (tr_boost < 0x10) {
		ret = en7572_update_bits(en, EN7572_TX_DRV_CTRL,
					 EN7572_TR_BOOST_MASK,
					 FIELD_PREP(EN7572_TR_BOOST_MASK,
						    tr_boost));
		if (ret)
			goto out_unlock;
	}

	/* Safety current clamps before engaging DCL / Open-Loop engine. */
	ret = en7572_program_safety_limits_locked(en);
	if (ret)
		goto out_unlock;

	ibias = en7572_bob_u16(en, base, EN7572_BOB_IBIAS_CAL) & 0xfffU;
	imod = en7572_bob_u16(en, base, EN7572_BOB_IMOD_CAL) & 0xfffU;
	iav = en7572_bob_u16(en, base, EN7572_BOB_IAV_CAL) & 0x1fffU;
	apc_cal = en7572_bob_u8(en, base, EN7572_BOB_APC_CAL);
	erc_cdac = en7572_bob_u8(en, base, EN7572_BOB_ERC_CDAC);
	erc_dac = en7572_bob_u16(en, base, EN7572_BOB_ERC_DAC) & 0xfffU;

	if (!force_open_loop && apc_cal != 0 && apc_cal != 0xff &&
	    iav != 0 && iav != 0x1fffU) {
		loop_sel = EN7572_LOOP_SEL_DCL;
		en->diag.dcl_active = true;
	} else {
		loop_sel = EN7572_LOOP_SEL_OPEN;
		en->diag.dcl_active = false;
		iav = min_t(u16, ibias + (imod >> 1), 0x1fffU);
	}

	ret = en7572_update_bits(en, EN7572_DCL_CTRL_2,
				 EN7572_DCL_IMOD_MASK | EN7572_DCL_IAV_MASK,
				 FIELD_PREP(EN7572_DCL_IMOD_MASK, imod) |
				 FIELD_PREP(EN7572_DCL_IAV_MASK, iav));
	if (ret)
		goto out_unlock;

	if (apc_cal != 0xff) {
		ret = en7572_update_bits(en, EN7572_APC_ANA_VMON_SEL,
					 EN7572_RG_APC_DAC_MASK,
					 FIELD_PREP(EN7572_RG_APC_DAC_MASK,
						    apc_cal));
		if (ret)
			goto out_unlock;
	}

	ret = en7572_update_bits(en, EN7572_IMPD_SINK,
				 EN7572_ERC_CDAC_MASK | EN7572_ERC_DAC_MASK,
				 FIELD_PREP(EN7572_ERC_CDAC_MASK, erc_cdac) |
				 FIELD_PREP(EN7572_ERC_DAC_MASK, erc_dac));
	if (ret)
		goto out_unlock;

	ret = en7572_update_bits(en, EN7572_ERC_LOOP_CNT,
				 EN7572_ERC_CNT_MASK,
				 FIELD_PREP(EN7572_ERC_CNT_MASK, 5U));
	if (ret)
		goto out_unlock;

	ret = en7572_update_bits(en, EN7572_APC_LOOP_CNT,
				 EN7572_APC_CNT_MASK,
				 FIELD_PREP(EN7572_APC_CNT_MASK, 256U));
	if (ret)
		goto out_unlock;

	/* RX TIA / PGA gain & bandwidth. */
	tia_cur = en7572_bob_u8(en, base, EN7572_BOB_TIA_CUR);
	tia_gain = en7572_bob_u8(en, base, EN7572_BOB_TIA_GAIN) & 0x7U;
	tia_bw = en7572_bob_u8(en, base, EN7572_BOB_TIA_BW) & 0x7U;
	tia = ((u32)tia_bw << 3) | tia_gain;

	ret = en7572_update_bits(en, EN7572_RESERVE_TIA,
				 EN7572_TIA_CUR_BIT | EN7572_TIA_GAIN_BW_MASK,
				 (tia_cur ? EN7572_TIA_CUR_BIT : 0) |
				 FIELD_PREP(EN7572_TIA_GAIN_BW_MASK, tia));
	if (ret)
		goto out_unlock;

	pga_gain = en7572_bob_u8(en, base, EN7572_BOB_PGA_GAIN) & 0x7U;
	pga_cap = en7572_bob_u8(en, base, EN7572_BOB_PGA_CAP) & 0x3U;
	ret = en7572_update_bits(en, EN7572_REP_PH_CAP_SEL,
				 EN7572_PGA_GAIN_MASK | EN7572_PGA_CAP_MASK,
				 FIELD_PREP(EN7572_PGA_GAIN_MASK, pga_gain) |
				 FIELD_PREP(EN7572_PGA_CAP_MASK, pga_cap));
	if (ret)
		goto out_unlock;

	/* Select DCL or Open-Loop and pulse rg_loop_en 0 -> 1 to latch. */
	ret = en7572_update_bits(en, EN7572_LOOP_CTRL,
				 EN7572_LOOP_SEL_MASK | EN7572_LOOP_EN_BIT,
				 FIELD_PREP(EN7572_LOOP_SEL_MASK, loop_sel));
	if (!ret)
		ret = en7572_update_bits(en, EN7572_LOOP_CTRL,
					 EN7572_LOOP_EN_BIT,
					 EN7572_LOOP_EN_BIT);
	if (!ret) {
		en->prepared_mode = mode;
		en->active_bob_base = base;
		en->prepared = true;
		en7572_refresh_loop_and_telemetry_locked(en);
		dev_info(&en->program->dev,
			 "prepared %s via host %s (iav=%u imod=%u apc=0x%02x apd=0x%02x)\n",
			 en7572_mode_name(mode),
			 en->diag.dcl_active ? "DCL" : "Open-Loop",
			 iav, imod, apc_cal, en->diag.apd_dac);
	}

out_unlock:
	mutex_unlock(&en->lock);
	return ret;
}

static int
en7572_get_signal_status(struct airoha_pon_frontend *frontend,
			 struct airoha_pon_frontend_signal_status *status)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	u32 comp_raw = 0;
	int ret;

	/* Hardware RX LOS comparator output lives directly at 0x0424 bit 24. */
	mutex_lock(&en->lock);
	ret = en7572_read_u32(en->runtime, EN7572_RX_LOS_COMP_REG, &comp_raw);
	mutex_unlock(&en->lock);
	if (ret)
		return ret;

	status->los_raw = comp_raw;
	status->signal_present = !(comp_raw & EN7572_RX_LOS_ACTIVE_BIT);
	status->signal_valid = true;
	return 0;
}

static int
en7572_get_diagnostics(struct airoha_pon_frontend *frontend,
		       struct airoha_pon_frontend_diagnostics *diagnostics)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	int bob_base;

	mutex_lock(&en->lock);
	en7572_refresh_loop_and_telemetry_locked(en);

	diagnostics->temperature = en->diag.temp_q8;
	diagnostics->voltage = en->diag.vcc_100uv;
	diagnostics->tx_bias = en->diag.tx_bias_2ua;
	diagnostics->tx_power = en->diag.tx_power_01uw;
	diagnostics->rx_power = en->diag.rx_power_01uw;
	diagnostics->valid = AIROHA_PON_FRONTEND_DIAG_TEMPERATURE |
			     AIROHA_PON_FRONTEND_DIAG_VOLTAGE |
			     AIROHA_PON_FRONTEND_DIAG_TX_BIAS |
			     AIROHA_PON_FRONTEND_DIAG_TX_POWER |
			     AIROHA_PON_FRONTEND_DIAG_RX_POWER;
	diagnostics->tx_gate_enabled = en->tx_gate_enabled;

	if (en->prepared) {
		bob_base = en7572_resolve_bob_base(en, en->prepared_mode, NULL);
		diagnostics->calibration =
			bob_base >= 0 ?
				AIROHA_PON_FRONTEND_CALIBRATION_READY :
				AIROHA_PON_FRONTEND_CALIBRATION_MISSING;
	} else if (en->bob_a0_valid || en->bob_a2_valid) {
		diagnostics->calibration =
			AIROHA_PON_FRONTEND_CALIBRATION_READY;
	} else {
		diagnostics->calibration =
			AIROHA_PON_FRONTEND_CALIBRATION_MISSING;
	}
	mutex_unlock(&en->lock);

	return 0;
}

static int
en7572_get_link_config(struct airoha_pon_frontend *frontend,
		       enum airoha_pon_frontend_mode mode,
		       struct airoha_pon_frontend_link_config *config)
{
	(void)frontend;
	(void)mode;

	config->gepon_xpon_setting = EN7572_GEPON_XPON_SETTING;
	config->xgpon_sfp_valid_level = EN7572_XGPON_SFP_VALID_LEVEL;
	config->xepon_sfp_status = EN7572_XEPON_SFP_STATUS;
	config->pma_xpon_setting0 = EN7572_PMA_XPON_SETTING0;
	config->pma_xpon_setting1 = EN7572_PMA_XPON_SETTING1;

	return 0;
}

static int en7572_set_tx_enable(struct airoha_pon_frontend *frontend,
				bool enable)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	int ret;

	mutex_lock(&en->lock);
	if (enable) {
		if (!en->prepared ||
		    en7572_resolve_bob_base(en, en->prepared_mode, NULL) < 0) {
			mutex_unlock(&en->lock);
			return -EAGAIN;
		}
		/* Clear soft TX_DIS bit 9 and connect BEN to PON MAC burst control. */
		en7572_update_bits(en, EN7572_TX_DISABLE_STATUS_REG,
				   EN7572_TX_DIS_SOFT_BIT, 0);
		ret = en7572_update_bits(en, EN7572_BEN_CTRL,
					 EN7572_BEN_MODE_MASK,
					 EN7572_BEN_MODE_NORMAL);
		if (!ret) {
			if (en->tx_disable)
				gpiod_set_value_cansleep(en->tx_disable, 0);
			en->gate_opened = jiffies;
			WRITE_ONCE(en->tx_ready_confirm, 0);
			WRITE_ONCE(en->tx_ready_state, false);
			WRITE_ONCE(en->tx_gate_enabled, true);
			mod_delayed_work(system_wq, &en->ready_work, 0);
		}
	} else {
		if (en->tx_disable)
			gpiod_set_value_cansleep(en->tx_disable, 1);
		WRITE_ONCE(en->tx_gate_enabled, false);
		WRITE_ONCE(en->tx_ready_confirm, 0);
		WRITE_ONCE(en->tx_ready_state, false);
		cancel_delayed_work(&en->ready_work);
		ret = en7572_update_bits(en, EN7572_BEN_CTRL,
					 EN7572_BEN_MODE_MASK,
					 EN7572_BEN_MODE_OFF);
	}
	mutex_unlock(&en->lock);

	return ret;
}

static int en7572_unprepare(struct airoha_pon_frontend *frontend)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	int ret;

	mutex_lock(&en->lock);
	if (en->tx_disable)
		gpiod_set_value_cansleep(en->tx_disable, 1);
	WRITE_ONCE(en->tx_gate_enabled, false);
	en->prepared = false;
	en->active_bob_base = -1;
	WRITE_ONCE(en->tx_ready_confirm, 0);
	WRITE_ONCE(en->tx_ready_state, false);
	cancel_delayed_work(&en->ready_work);
	ret = en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
				 EN7572_BEN_MODE_OFF);
	mutex_unlock(&en->lock);

	return ret;
}

static int en7572_reset(struct airoha_pon_frontend *frontend)
{
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	int ret;

	mutex_lock(&en->lock);
	en->prepared = false;
	en->active_bob_base = -1;
	WRITE_ONCE(en->tx_gate_enabled, false);
	WRITE_ONCE(en->tx_ready_confirm, 0);
	WRITE_ONCE(en->tx_ready_state, false);
	cancel_delayed_work(&en->ready_work);
	ret = en7572_hw_init_host_mode_locked(en);
	mutex_unlock(&en->lock);

	if (!ret)
		dev_info(&en->program->dev,
			 "EN7572 CSRs reset in zero-firmware host mode (MD32=off)\n");

	return ret;
}

static const struct airoha_pon_frontend_ops en7572_frontend_ops = {
	.prepare = en7572_prepare,
	.unprepare = en7572_unprepare,
	.reset = en7572_reset,
	.get_signal_status = en7572_get_signal_status,
	.get_diagnostics = en7572_get_diagnostics,
	.get_link_config = en7572_get_link_config,
	.set_tx_enable = en7572_set_tx_enable,
	.tx_ready = en7572_tx_ready_cached,
};

static ssize_t csr_dump_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	(void)attr;
	static const u16 regs[] = {
		EN7572_BEN_CTRL, EN7572_TX_DRV_CTRL, EN7572_APC_ANA_VMON_SEL,
		EN7572_IMPD_SINK, EN7572_RESERVE_TIA, EN7572_REP_PH_CAP_SEL,
		EN7572_TX_SD_CTRL, EN7572_APD_CTRL, EN7572_OCP_CTRL,
		EN7572_RESET_CTRL, EN7572_LOOP_CTRL, EN7572_DCL_CTRL_2,
		EN7572_DCL_SAFETY_IAV, EN7572_ERC_LOOP_CNT,
		EN7572_DCL_SAFETY_IMOD, EN7572_APC_LOOP_CNT,
		EN7572_CSR_VOLT_SUM, EN7572_CSR_TEMP_SUM, EN7572_CSR_MPD_SUM,
		EN7572_CSR_RSSI_SUM, EN7572_CSR_IAV, EN7572_CSR_IBIAS_IMOD,
		EN7572_TX_DISABLE_STATUS_REG, EN7572_OCP_STATUS_REG,
		EN7572_RX_LOS_COMP_REG, EN7572_LOS_CTRL_1,
		EN7572_SYSTEM_STATUS_REG, EN7572_MD32_ENABLE,
	};
	struct i2c_client *client = to_i2c_client(dev);
	struct airoha_pon_frontend *frontend = i2c_get_clientdata(client);
	struct en7572 *en = airoha_pon_frontend_priv(frontend);
	ssize_t len = 0;
	unsigned int i;

	mutex_lock(&en->lock);
	len += sysfs_emit_at(buf, len,
			     "chip=0x%04x rev=0x%04x md32=disabled mode=%s dcl=%u gate=%u apd_dac=0x%02x ocp=%u\n",
			     en->chip_id, en->chip_rev,
			     en->prepared ? en7572_mode_name(en->prepared_mode) : "idle",
			     en->diag.dcl_active, en->tx_gate_enabled,
			     en->diag.apd_dac, en->diag.ocp_tripped);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 val = 0;
		int ret = en7572_read_u32(en->runtime, regs[i], &val);

		if (ret)
			len += sysfs_emit_at(buf, len, "0x%04x: err(%d)\n",
					     regs[i], ret);
		else
			len += sysfs_emit_at(buf, len, "0x%04x: 0x%08x\n",
					     regs[i], val);
	}
	mutex_unlock(&en->lock);

	return len;
}
static DEVICE_ATTR_RO(csr_dump);

static struct attribute *en7572_attrs[] = {
	&dev_attr_csr_dump.attr,
	NULL,
};
ATTRIBUTE_GROUPS(en7572);

static int en7572_parse_supported_modes(struct device *dev,
					u32 default_modes, u32 *out)
{
	int count, i;
	u32 mask = 0;

	if (!of_find_property(dev->of_node, "airoha,supported-modes", NULL)) {
		*out = default_modes;
		return 0;
	}

	count = of_property_count_strings(dev->of_node, "airoha,supported-modes");
	if (count <= 0)
		return dev_err_probe(dev, count < 0 ? count : -EINVAL,
				     "invalid or empty airoha,supported-modes\n");

	for (i = 0; i < count; i++) {
		const char *name;
		int ret;

		ret = of_property_read_string_index(dev->of_node,
						    "airoha,supported-modes",
						    i, &name);
		if (ret)
			return ret;

		if (!strcmp(name, "gpon"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_GPON);
		else if (!strcmp(name, "xgpon"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_XGPON);
		else if (!strcmp(name, "xgspon"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_XGSPON);
		else if (!strcmp(name, "epon-1g"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_EPON_1G);
		else if (!strcmp(name, "epon-10g-1g"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_EPON_10G_1G);
		else if (!strcmp(name, "epon-10g-10g"))
			mask |= AIROHA_PON_FRONTEND_MODE_BIT(
				AIROHA_PON_FRONTEND_MODE_EPON_10G_10G);
		else
			return dev_err_probe(dev, -EINVAL,
					     "unknown mode '%s' in airoha,supported-modes\n",
					     name);
	}

	*out = mask & default_modes;
	if (!*out)
		return dev_err_probe(dev, -EINVAL,
				     "airoha,supported-modes enables no valid EN7572 mode\n");
	return 0;
}

static int en7572_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct en7572 *en;
	u32 supported_modes =
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_GPON) |
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_XGPON) |
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_XGSPON) |
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_EPON_1G) |
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_EPON_10G_1G) |
		AIROHA_PON_FRONTEND_MODE_BIT(AIROHA_PON_FRONTEND_MODE_EPON_10G_10G);
	u32 los_comp = 0;
	int ret;

	if (client->addr != EN7572_PROGRAM_ADDR)
		return dev_err_probe(dev, -EINVAL,
				     "device tree must bind EN7572 at I2C address 0x50\n");

	en = devm_kzalloc(dev, sizeof(*en), GFP_KERNEL);
	if (!en)
		return -ENOMEM;

	en->program = client;
	en->active_bob_base = -1;
	mutex_init(&en->lock);
	INIT_DELAYED_WORK(&en->ctrl_work, en7572_ctrl_work);
	INIT_DELAYED_WORK(&en->ready_work, en7572_ready_work);

	en->tx_disable =
		devm_gpiod_get_optional(dev, "tx-disable", GPIOD_OUT_HIGH);
	if (IS_ERR(en->tx_disable))
		return dev_err_probe(dev, PTR_ERR(en->tx_disable),
				     "failed to acquire TX_DISABLE GPIO\n");

	en->runtime = devm_i2c_new_dummy_device(dev, client->adapter,
						EN7572_RUNTIME_ADDR);
	if (IS_ERR(en->runtime))
		return dev_err_probe(dev, PTR_ERR(en->runtime),
				     "failed to claim EN7572 runtime I2C address 0x51\n");

	ret = en7572_read_u16(en->runtime, EN7572_CHIP_ID_REG, &en->chip_id);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read EN7572 chip ID\n");

	ret = en7572_read_u16(en->runtime, EN7572_CHIP_REV_REG, &en->chip_rev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read EN7572 chip revision\n");

	if (en->chip_id != EN7572_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "chip ID 0x%04x at I2C 0x51 is not EN7572\n",
				     en->chip_id);

	en->bob = devm_kzalloc(dev, EN7572_BOB_SIZE, GFP_KERNEL);
	if (!en->bob)
		return -ENOMEM;

	ret = en7572_load_bob(dev, en);
	if (ret)
		return ret;

	mutex_lock(&en->lock);
	ret = en7572_hw_init_host_mode_locked(en);
	if (!ret) {
		en7572_refresh_loop_and_telemetry_locked(en);
		ret = en7572_read_u32(en->runtime, EN7572_RX_LOS_COMP_REG,
				      &los_comp);
	}
	mutex_unlock(&en->lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "EN7572 host-mode CSR initialization failed\n");

	ret = en7572_parse_supported_modes(dev, supported_modes,
					   &supported_modes);
	if (ret)
		return ret;

	airoha_pon_frontend_init(&en->frontend, dev, THIS_MODULE,
				 &en7572_frontend_ops, en, supported_modes);
	i2c_set_clientdata(client, &en->frontend);

	ret = airoha_pon_frontend_register(&en->frontend);
	if (ret) {
		i2c_set_clientdata(client, NULL);
		return dev_err_probe(dev, ret,
				     "failed to register EN7572 frontend\n");
	}

	schedule_delayed_work(&en->ctrl_work,
			      msecs_to_jiffies(EN7572_CTRL_POLL_MS));

	dev_info(dev,
		 "EN7572 pure-host driver ready (MD32=off, zero firmware): chip=0x%04x rev=0x%04x los=%u modes=0x%02x%s\n",
		 en->chip_id, en->chip_rev,
		 !!(los_comp & EN7572_RX_LOS_ACTIVE_BIT), supported_modes,
		 en->tx_disable ? ", board TX_DISABLE asserted" : "");

	return 0;
}

static void en7572_remove(struct i2c_client *client)
{
	struct airoha_pon_frontend *frontend = i2c_get_clientdata(client);
	struct en7572 *en = airoha_pon_frontend_priv(frontend);

	airoha_pon_frontend_unregister(frontend);
	cancel_delayed_work_sync(&en->ctrl_work);
	cancel_delayed_work_sync(&en->ready_work);

	mutex_lock(&en->lock);
	if (en->tx_disable)
		gpiod_set_value_cansleep(en->tx_disable, 1);
	en7572_update_bits(en, EN7572_BEN_CTRL, EN7572_BEN_MODE_MASK,
			   EN7572_BEN_MODE_OFF);
	en7572_update_bits(en, EN7572_APD_CTRL, EN7572_APD_EN_BIT, 0);
	en7572_update_bits(en, EN7572_MD32_ENABLE, EN7572_MD32_EN_BIT, 0);
	en->tx_gate_enabled = false;
	mutex_unlock(&en->lock);

	i2c_set_clientdata(client, NULL);
}

static const struct of_device_id en7572_of_match[] = {
	{ .compatible = "airoha,en7572" },
	{}
};
MODULE_DEVICE_TABLE(of, en7572_of_match);

static const struct i2c_device_id en7572_ids[] = {
	{ "en7572" },
	{}
};
MODULE_DEVICE_TABLE(i2c, en7572_ids);

static struct i2c_driver en7572_driver = {
	.probe = en7572_probe,
	.remove = en7572_remove,
	.id_table = en7572_ids,
	.driver = {
		.name = "airoha-en7572",
		.of_match_table = en7572_of_match,
		.dev_groups = en7572_groups,
	},
};
module_i2c_driver(en7572_driver);

MODULE_AUTHOR("Airoha Open SoC Enablement contributors");
MODULE_DESCRIPTION("Airoha EN7572 zero-firmware host-driven optical frontend driver");
MODULE_LICENSE("GPL");
