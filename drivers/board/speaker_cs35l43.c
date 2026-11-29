/*
 * Dual Cirrus Logic CS35L43 smart speaker amplifiers for Xiaomi 17 (pudding / SM8850).
 *
 * Wiring verified from Xiaomi 17 live device tree (phone.dts) and live Android regmap dumps
 * (cs35l43_0x40_regmap.txt, cs35l43_0x42_regmap.txt):
 *   - Control bus: qupv3_se13_i2c@1980000 on TLMM GPIO 64 (SDA) and GPIO 65 (SCL), driven
 *     via open-drain bit-banged I2C (board/i2c_gpio.h) so no QUPv3/GPI-DMA setup is needed
 *     and emergency panic quiesce always works.
 *   - Wire protocol: 32-bit big-endian register address + 32-bit big-endian register value.
 *   - Bottom speaker ("B"): 7-bit I2C 0x40, reset TLMM GPIO 10 (active-high, 16 mA),
 *     IRQ TLMM GPIO 11 (active-low), ASP_FRAME_CONTROL1 = 0x1, ASP_FRAME_CONTROL5 = 0x00020401.
 *   - Top / earpiece speaker ("T"): 7-bit I2C 0x42, reset TLMM GPIO 54 (active-high, 16 mA),
 *     IRQ TLMM GPIO 47 (active-low), RCV switch TLMM GPIO 174 (kept LOW for speaker mode),
 *     ASP_FRAME_CONTROL1 = 0x0, ASP_FRAME_CONTROL5 = 0x00020200.
 *   - Audio bus: LPASS Primary TDM (i2s0: TLMM GPIO 122 BCLK, 125 WS, 123 SD0, 124 SD1),
 *     48 kHz, 2 slots x 32-bit = 3.072 MHz BCLK.
 *
 * Safety invariants:
 *   - Default software/hardware ceiling starts muted and fades at most to -30 dB
 *     (below = 240 eighths of a dB), stepped by at most 6 dB (48 eighths) per write.
 *   - Digital volume encoding NEVER permits positive gain (> 0 dB).
 *   - Hardware VPBR brownout protection (VPBR_CFG = 0x02005604, VPBR_EN = 1) and boost peak
 *     current cap (4000 mA, BSTCVRT_PEAK_CUR = 0x40) are always programmed BEFORE GLOBAL_EN.
 *   - Every register write is read back and verified. Any NACK, readback mismatch, or fault
 *     bit in IRQ1_STATUS1 immediately forces GLOBAL_EN = 0, digital mute, and pulls reset
 *     GPIOs 10 & 54 LOW on BOTH amplifiers.
 *   - hakios_speaker_cs35l43_quiesce() runs lockless/non-sleeping on panic/loader-return,
 *     unwedging a stuck SDA line if needed, clearing GLOBAL_EN, and pulling resets LOW.
 *
 * Boot-args:
 *   speaker_probe=1        read-only pin check + CS35L43 DEVID/REVID probe (no writes, no reset)
 *   speaker_probe=2        release reset GPIOs 10/54, verify DEVID == 0x00035a43, read back
 *                          status/VPBR/ASP registers vs Android live regmap, then cleanly re-mute
 *                          and pull resets LOW
 *   speaker_probe_return=1 return to loader after probe completes
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/board/audio.h>
#include <sys/board/spf_gpr.h>

#include "kernel.h"
#include "board.h"
#include "log.h"
#include "mmio.h"
#include "time.h"

/* ---- Xiaomi 17 (pudding) default wiring (overridden by board->speaker if populated) -------- */

#define PUDDING_I2C_SDA                 64u
#define PUDDING_I2C_SCL                 65u
#define PUDDING_AMP_B_ADDR              0x40u
#define PUDDING_AMP_T_ADDR              0x42u
#define PUDDING_AMP_B_RESET             10u
#define PUDDING_AMP_T_RESET             54u
#define PUDDING_AMP_B_IRQ               11u
#define PUDDING_AMP_T_IRQ               47u
#define PUDDING_RCV_SWITCH_GPIO         174u
#define PUDDING_TDM_BCLK                122u
#define PUDDING_TDM_WS                  125u
#define PUDDING_TDM_SD0                 123u
#define PUDDING_TDM_SD1                 124u

/* ---- CS35L43 Verified Register Map (Xiaomi 17 Android live regmap dumps) ------------------- */

#define CS35L43_DEVID                   0x00000000u
#define CS35L43_REVID                   0x00000004u
#define CS35L43_FABID                   0x00000008u
#define CS35L43_SFT_RESET               0x00000020u
#define CS35L43_TEST_KEY_CTRL           0x00000040u

#define CS35L43_PWR_CTRL1               0x00002014u
#define CS35L43_PWR_CTRL2               0x00002018u
#define CS35L43_PWR_CTRL3               0x0000201cu
#define CS35L43_PWR_TEST_REG            0x00002084u
#define CS35L43_PWR_KEY_UP              0x000f1aa0u
#define CS35L43_PWR_KEY_DOWN            0x000f1aa3u
#define CS35L43_DRV_CFG_242C            0x0000242cu

#define CS35L43_PLL_CLK_CTRL            0x00002c04u
#define CS35L43_REFCLK_INPUT            0x00002c08u
#define CS35L43_GLOBAL_SAMPLE_RATE      0x00002c0cu
#define CS35L43_PLL_CLK_STATUS          0x00002c14u
#define CS35L43_FS_MON                  0x00002d10u

#define CS35L43_BSTCVRT_VCTRL1          0x00003800u
#define CS35L43_BSTCVRT_PEAK_CUR        0x00003808u
#define CS35L43_ERRATA_3850             0x00003850u

#define CS35L43_ASP_ENABLES1            0x00004800u
#define CS35L43_ASP_CONTROL1            0x00004804u
#define CS35L43_ASP_CONTROL2            0x00004808u
#define CS35L43_ASP_CONTROL3            0x0000480cu
#define CS35L43_ASP_FRAME_CONTROL1      0x00004810u
#define CS35L43_ASP_FRAME_CONTROL5      0x00004820u
#define CS35L43_ASP_DATA_CONTROL1       0x00004830u
#define CS35L43_ASP_DATA_CONTROL5       0x00004840u

#define CS35L43_DACPCM1_INPUT           0x00004c00u
#define CS35L43_ASPTX1_INPUT            0x00004c20u
#define CS35L43_ASPTX2_INPUT            0x00004c24u
#define CS35L43_DSP_RX1_INPUT           0x00004c44u

#define CS35L43_AMP_DIG_VOL_CTRL        0x00006000u
#define CS35L43_AMP_GAIN_CTRL           0x00006c04u

#define CS35L43_VPBR_CFG                0x00006404u
#define CS35L43_VPBR_EN                 0x00006414u
#define CS35L43_AMP_CTRL_6800           0x00006800u
#define CS35L43_NG_CONFIG               0x00006808u
#define CS35L43_ERRATA_7404             0x00007404u
#define CS35L43_DRV_CFG_7424            0x00007424u

#define CS35L43_IRQ1_STATUS1            0x00010010u
#define CS35L43_IRQ1_STATUS2            0x00010014u
#define CS35L43_IRQ1_STATUS3            0x00010018u
#define CS35L43_IRQ1_STATUS4            0x0001001cu
#define CS35L43_IRQ1_STATUS5            0x00010020u
#define CS35L43_IRQ1_MASK1              0x00010110u
#define CS35L43_IRQ1_MASK2              0x00010114u
#define CS35L43_IRQ1_MASK3              0x00010118u

#define CS35L43_HALO_CORE_RST           0x02b80010u
#define CS35L43_HALO_CORE_CTRL          0x02bc1000u
#define CS35L43_HALO_MPU                0x02bc3000u
#define CS35L43_HALO_MPU_LOCK           (CS35L43_HALO_MPU + 0x140u)
#define CS35L43_HALO_WDT_CTRL           0x02bc7000u
#define CS35L43_PWRMGT_CTL              0x00002900u
#define CS35L43_MBOX_BASE               0x00013000u
#define CS35L43_MBOX_CMD                0x00013020u
#define CS35L43_DSP_RX2_INPUT           0x00004c48u
#define CS35L43_DSP_RX3_INPUT           0x00004c4cu
#define CS35L43_DSP_RX4_INPUT           0x00004c50u
#define CS35L43_DSP_RX5_INPUT           0x00004c54u

#define CS35L43_DAC_SRC_DSP1TX1         0x00000036u     /* HaloDSP speaker protection path */
#define CS35L43_PWR_CTRL2_DSP_PREP      0x00003720u     /* VMON/IMON/DSP + Class-H, AMP off */
#define CS35L43_PWR_CTRL2_DSP_ACTIVE    0x00003721u     /* VMON/IMON/DSP + Class-H + AMP_EN */
#define CS35L43_NG_CONFIG_PLAY          0x00003f75u     /* Android playback noise gate */

#include "cs35l43_fw_pudding.h"

/* Expected hardware IDs & live Android reference values */
#define CS35L43_DEVID_EXPECTED          0x00035a43u
#define CS35L43_REVID_B1                0x000000b1u
#define CS35L43_FABID_EXPECTED          0x00000069u

#define CS35L43_GLOBAL_EN               (1u << 0)
#define CS35L43_PWR_CTRL2_IDLE          0x00000020u     /* Class-H auto boost, AMP off */
#define CS35L43_PWR_CTRL2_ACTIVE        0x00000021u     /* Class-H auto boost + AMP_EN */
#define CS35L43_PWR_CTRL3_LIVE          0x01001010u     /* VMON/IMON config from live dump */

#define CS35L43_PLL_3072KHZ             0x00000430u     /* SCLK = 3.072 MHz (48kHz x 2ch x 32b) */
#define CS35L43_REFCLK_LIVE             0x00000009u
#define CS35L43_GSR_48KHZ               0x00000003u     /* 48 kHz global sample rate */
#define CS35L43_FS_MON_LIVE             0x0003c024u

#define CS35L43_BST_VCTRL1_LIVE         0x000000aau
#define CS35L43_BST_IPK_4000MA          0x00000040u     /* cirrus,bst-ipk-ma = 4000 */

#define CS35L43_ASP_RX1_TX1_EN          0x00010001u     /* ASP_RX1 + ASP_TX1 (Android live) */
#define CS35L43_ASP_CTRL1_LIVE          0x00000028u
#define CS35L43_ASP_CTRL2_32B_TDM       0x20200000u     /* 32-bit RX/TX slot width */
#define CS35L43_ASP_CTRL3_HIZ           0x00000003u     /* cirrus,asp-sdout-hiz = 3 */
#define CS35L43_ASP_DATA_32B            0x00000020u
#define CS35L43_ASP_B_FRAME_CTRL1       0x00000001u     /* Bottom 0x40 live dump */
#define CS35L43_ASP_T_FRAME_CTRL1       0x00000000u     /* Top    0x42 live dump */
#define CS35L43_ASP_B_FRAME_CTRL5       0x00020401u     /* Bottom 0x40 live dump */
#define CS35L43_ASP_T_FRAME_CTRL5       0x00020200u     /* Top    0x42 live dump */

#define CS35L43_DAC_SRC_NONE            0x00000000u
#define CS35L43_DAC_SRC_ASPRX1          0x00000008u     /* bypass HaloDSP -> direct ASP_RX1 */

/*
 * AMP_DIG_VOL_CTRL (0x00006000): live dump idle 0 dB = 0x00008004.
 *   bits [13:3]  11-bit signed two's complement volume in 0.125 dB (1/8 dB) steps
 *                0x000 = 0 dB, 0x710 = -30 dB (-240 eighths), 0x400 = hardware mute
 *   bit  15      0x8000 zero-cross / soft ramp enable
 *   bits [2:0]   0x4 ramp rate
 */
#define CS35L43_VOL_FLAGS               0x00008004u
#define CS35L43_VOL_PCM_SHIFT           3u
#define CS35L43_VOL_PCM_MASK            0x00003ff8u
#define CS35L43_VOL_MUTE_CODE           0x400u
#define CS35L43_VOL_MUTE_REG            (CS35L43_VOL_FLAGS | (CS35L43_VOL_MUTE_CODE << CS35L43_VOL_PCM_SHIFT))
#define CS35L43_VOL_LOWEST_BELOW        816u            /* -102.0 dB -> mute */
#define CS35L43_VOL_DEFAULT_BELOW       240u            /* -30.0 dB safe ceiling */
#define CS35L43_VOL_MAX_STEP            48u             /* 6.0 dB max step per write */

#define CS35L43_AMP_GAIN_SPEAKER        0x00000240u     /* 0x6c04: Android speaker gain 18 (19 dB) */

/* VPBR hardware brownout protection (exact match to phone.dts + live dump) */
#define CS35L43_VPBR_CFG_LIVE           0x02005604u     /* thld=4, max_att=6, atk_vol=5 */
#define CS35L43_VPBR_EN_ON              0x00000001u

/* IRQ1_STATUS1 (0x00010010) critical fault bits & power-down done */
#define CS35L43_IRQ1_PDN_DONE           (1u << 16)
#define CS35L43_IRQ1_AMP_SHORT_ERR      (1u << 0)
#define CS35L43_IRQ1_TEMP_WARN          (1u << 1)
#define CS35L43_IRQ1_TEMP_ERR           (1u << 2)
#define CS35L43_IRQ1_BST_SHORT_ERR      (1u << 6)
#define CS35L43_IRQ1_BST_DCM_UVP        (1u << 7)
#define CS35L43_IRQ1_BST_OVP_ERR        (1u << 8)
#define CS35L43_IRQ1_PLL_UNLOCK         (1u << 14)
#define CS35L43_IRQ1_FAULTS             (CS35L43_IRQ1_AMP_SHORT_ERR | CS35L43_IRQ1_TEMP_WARN | \
                                         CS35L43_IRQ1_TEMP_ERR | CS35L43_IRQ1_BST_SHORT_ERR | \
                                         CS35L43_IRQ1_BST_DCM_UVP | CS35L43_IRQ1_BST_OVP_ERR | \
                                         CS35L43_IRQ1_PLL_UNLOCK)

/* ---- State & MMIO / TLMM / I2C helpers ----------------------------------------------------- */

static vm_offset_t tlmm;
static bool leaving;                    /* panic / loader return: no sleep, loader log only */
static bool powering_down;              /* emergency power-down: allow I2C bus unwedge */
static bool broken;                     /* fault/mismatch seen: amps forced off until reset */

HAKIOS_DEFINE_SAY(!leaving)

#define wait_ms(ms)                     hakios_wait_ms((ms), leaving)

#define HAKIOS_TLMM                     tlmm
#include "tlmm.h"
#include "i2c_gpio.h"

static struct i2c_gpio cs_bus;

struct cs35l43_amp {
	const char *label;              /* "B" (bottom) or "T" (top) */
	uint8_t address;                /* 7-bit I2C address: 0x40 or 0x42 */
	unsigned reset_gpio;            /* TLMM GPIO 10 (B) or 54 (T) */
	unsigned irq_gpio;              /* TLMM GPIO 11 (B) or 47 (T) */
	uint32_t frame_ctrl1;           /* 0x00004810 expected value */
	uint32_t frame_ctrl5;           /* 0x00004820 expected value */
	uint32_t saved_rst_cfg;
	uint32_t saved_rst_io;
	bool reset_saved;
	bool prepared;
	bool started;
	bool down_pending;
	bool dsp_awake;
	bool scene_loaded;
	uint32_t volume_below;          /* current attenuation in eighths of a dB */
};

static struct cs35l43_amp cs_amps[2] = {
	{
		.label = "B",
		.address = PUDDING_AMP_B_ADDR,
		.reset_gpio = PUDDING_AMP_B_RESET,
		.irq_gpio = PUDDING_AMP_B_IRQ,
		.frame_ctrl1 = CS35L43_ASP_B_FRAME_CTRL1,
		.frame_ctrl5 = CS35L43_ASP_B_FRAME_CTRL5,
		.volume_below = CS35L43_VOL_LOWEST_BELOW,
	},
	{
		.label = "T",
		.address = PUDDING_AMP_T_ADDR,
		.reset_gpio = PUDDING_AMP_T_RESET,
		.irq_gpio = PUDDING_AMP_T_IRQ,
		.frame_ctrl1 = CS35L43_ASP_T_FRAME_CTRL1,
		.frame_ctrl5 = CS35L43_ASP_T_FRAME_CTRL5,
		.volume_below = CS35L43_VOL_LOWEST_BELOW,
	},
};

static unsigned rcv_switch_gpio = PUDDING_RCV_SWITCH_GPIO;
static uint32_t saved_rcv_cfg, saved_rcv_io;
static bool rcv_saved;
static unsigned tdm_pins[4] = { PUDDING_TDM_BCLK, PUDDING_TDM_WS, PUDDING_TDM_SD0, PUDDING_TDM_SD1 };

/* Pure helper (unit-tested): encode attenuation in eighths of a dB into AMP_DIG_VOL_CTRL. */
static uint32_t
cs35l43_encode_dig_vol(uint32_t below_eighths_db)
{
	int32_t signed_eighths;

	if (below_eighths_db >= CS35L43_VOL_LOWEST_BELOW) {
		return CS35L43_VOL_MUTE_REG;
	}
	signed_eighths = -(int32_t)below_eighths_db;
	return CS35L43_VOL_FLAGS | (((uint32_t)signed_eighths & 0x7ffu) << CS35L43_VOL_PCM_SHIFT);
}

static bool
cs35l43_map_board(void)
{
	const struct hakios_board *b = hakios_board();

	if (b == NULL || b->pins.tlmm == 0) {
		return false;
	}
	if (tlmm == 0) {
		tlmm = ml_io_map(b->pins.tlmm, TLMM_SIZE);
		if (tlmm == 0) {
			return false;
		}
	}
	if (b->speaker.sda != b->speaker.scl) {
		cs_bus.sda = b->speaker.sda;
		cs_bus.scl = b->speaker.scl;
		cs_amps[0].address = b->speaker.address[0];
		cs_amps[1].address = b->speaker.address[1];
		cs_amps[0].irq_gpio = b->speaker.interrupt[0];
		cs_amps[1].irq_gpio = b->speaker.interrupt[1];
		for (unsigned i = 0; i < 4; i++) {
			tdm_pins[i] = b->speaker.sound_pin[i];
		}
	} else {
		cs_bus.sda = PUDDING_I2C_SDA;
		cs_bus.scl = PUDDING_I2C_SCL;
	}
	return true;
}

static bool
cs35l43_bus_take(void)
{
	unsigned clocks = 0;

	if (i2c_gpio_take(&cs_bus)) {
		return true;
	}
	if (powering_down && i2c_gpio_unwedge(&cs_bus, &clocks)) {
		say("cs35l43: I2C bus was held low; unwedged after %u SCL clocks\n", clocks);
		return true;
	}
	say("cs35l43: I2C bus (gpio%u/gpio%u) not at rest (sda=%u scl=%u)\n",
	    cs_bus.sda, cs_bus.scl, i2c_gpio_level(cs_bus.sda), i2c_gpio_level(cs_bus.scl));
	return false;
}

/* 32-bit big-endian register address + 32-bit big-endian value read over bit-banged I2C. */
static bool
cs35l43_reg_read(uint8_t addr, uint32_t reg, uint32_t *val)
{
	bool ok;
	uint32_t v = 0;

	if (!cs35l43_bus_take()) {
		return false;
	}
	i2c_gpio_start(&cs_bus);
	ok = i2c_gpio_write(&cs_bus, (uint8_t)(addr << 1)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 24)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 16)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 8)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)reg);
	if (ok) {
		i2c_gpio_start(&cs_bus);
		ok = i2c_gpio_write(&cs_bus, (uint8_t)((addr << 1) | 1u));
	}
	if (ok) {
		v |= (uint32_t)i2c_gpio_read(&cs_bus, true) << 24;
		v |= (uint32_t)i2c_gpio_read(&cs_bus, true) << 16;
		v |= (uint32_t)i2c_gpio_read(&cs_bus, true) << 8;
		v |= (uint32_t)i2c_gpio_read(&cs_bus, false);
		*val = v;
	}
	i2c_gpio_stop(&cs_bus);
	i2c_gpio_give_back(&cs_bus);
	return ok;
}

/* 32-bit big-endian register address + 32-bit big-endian value write over bit-banged I2C. */
static bool
cs35l43_reg_write(uint8_t addr, uint32_t reg, uint32_t val)
{
	bool ok;

	if (!cs35l43_bus_take()) {
		return false;
	}
	i2c_gpio_start(&cs_bus);
	ok = i2c_gpio_write(&cs_bus, (uint8_t)(addr << 1)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 24)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 16)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(reg >> 8)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)reg) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(val >> 24)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(val >> 16)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)(val >> 8)) &&
	     i2c_gpio_write(&cs_bus, (uint8_t)val);
	i2c_gpio_stop(&cs_bus);
	i2c_gpio_give_back(&cs_bus);
	return ok;
}

/* Block write of big-endian 32-bit registers (data already big-endian, as in .wmfw/.bin). */
static bool
cs35l43_reg_write_block(uint8_t addr, uint32_t reg, const uint8_t *data, uint32_t bytes)
{
	/* Chunk at 240 B (multiple of 20 B PM packed, 12 B XM/YM packed, and 4 B register) to yield cleanly. */
	const uint32_t chunk_max = 240u;

	for (uint32_t at = 0; at < bytes; at += chunk_max) {
		uint32_t n = (bytes - at > chunk_max) ? chunk_max : (bytes - at);
		uint32_t cur = reg + at;
		bool ok;

		if (!cs35l43_bus_take()) {
			return false;
		}
		i2c_gpio_start(&cs_bus);
		ok = i2c_gpio_write(&cs_bus, (uint8_t)(addr << 1)) &&
		     i2c_gpio_write(&cs_bus, (uint8_t)(cur >> 24)) &&
		     i2c_gpio_write(&cs_bus, (uint8_t)(cur >> 16)) &&
		     i2c_gpio_write(&cs_bus, (uint8_t)(cur >> 8)) &&
		     i2c_gpio_write(&cs_bus, (uint8_t)cur);
		for (uint32_t i = 0; i < n && ok; i++) {
			ok = i2c_gpio_write(&cs_bus, data[at + i]);
		}
		i2c_gpio_stop(&cs_bus);
		i2c_gpio_give_back(&cs_bus);
		if (!ok) {
			return false;
		}
		if (!leaving && (at % 2400u) == 0 && at > 0) {
			wait_ms(1);
		}
	}
	return true;
}

/* ---- Reset & Receiver Switch GPIO Control -------------------------------------------------- */

static void
cs35l43_assert_resets_low(void)
{
	if (tlmm == 0) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		gpio_output(cs_amps[i].reset_gpio, false, PULL_NONE, 16);
	}
}

static void
cs35l43_release_resets(void)
{
	if (!rcv_saved) {
		saved_rcv_cfg = rd(GPIO_CFG(rcv_switch_gpio));
		saved_rcv_io = rd(GPIO_IO(rcv_switch_gpio));
		rcv_saved = true;
	}
	/* Keep earpiece/receiver switch HIGH (pull-up, 2 mA) for dual-speaker mode (pandora_amp.c:1094). */
	gpio_output(rcv_switch_gpio, true, PULL_UP, 2);

	for (unsigned i = 0; i < 2; i++) {
		if (!cs_amps[i].reset_saved) {
			cs_amps[i].saved_rst_cfg = rd(GPIO_CFG(cs_amps[i].reset_gpio));
			cs_amps[i].saved_rst_io = rd(GPIO_IO(cs_amps[i].reset_gpio));
			cs_amps[i].reset_saved = true;
		}
		gpio_output(cs_amps[i].reset_gpio, false, PULL_NONE, 16);
	}
	wait_ms(3);
	for (unsigned i = 0; i < 2; i++) {
		gpio_set(cs_amps[i].reset_gpio, true);
	}
	/* CS35L43 OTP boot time after reset release: >= 5 ms */
	wait_ms(5);
}

static void
cs35l43_restore_gpios(void)
{
	if (tlmm == 0) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (cs_amps[i].reset_saved) {
			gpio_set(cs_amps[i].reset_gpio, false);
			wr(GPIO_IO(cs_amps[i].reset_gpio), cs_amps[i].saved_rst_io & 2u);
			wr(GPIO_CFG(cs_amps[i].reset_gpio), cs_amps[i].saved_rst_cfg);
			cs_amps[i].reset_saved = false;
		}
	}
	if (rcv_saved) {
		wr(GPIO_IO(rcv_switch_gpio), saved_rcv_io & 2u);
		wr(GPIO_CFG(rcv_switch_gpio), saved_rcv_cfg);
		rcv_saved = false;
	}
}

/* ---- Emergency Shutdown & Verified Write Helper -------------------------------------------- */

static void
cs35l43_emergency_shutdown(const char *reason)
{
	bool was_down = powering_down;

	broken = true;
	powering_down = true;
	say("cs35l43: EMERGENCY SHUTDOWN (%s): forcing GLOBAL_EN=0, mute, and reset LOW on both amps\n", reason);
	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];
		uint32_t back = ~0u;

		(void)cs35l43_reg_write(a->address, CS35L43_AMP_DIG_VOL_CTRL, CS35L43_VOL_MUTE_REG);
		(void)cs35l43_reg_write(a->address, CS35L43_PWR_CTRL1, 0);
		(void)cs35l43_reg_write(a->address, CS35L43_ASP_ENABLES1, 0);
		(void)cs35l43_reg_write(a->address, CS35L43_PWR_CTRL2, CS35L43_PWR_CTRL2_IDLE);
		a->down_pending = !(cs35l43_reg_read(a->address, CS35L43_PWR_CTRL1, &back) && (back & CS35L43_GLOBAL_EN) == 0);
		a->started = false;
		a->prepared = false;
		a->volume_below = CS35L43_VOL_LOWEST_BELOW;
	}
	/* Unconditional hardware mute via reset GPIOs 10 & 54 LOW even if I2C failed. */
	cs35l43_assert_resets_low();
	powering_down = was_down;
}

static bool
cs35l43_write_verify(struct cs35l43_amp *a, const char *name, uint32_t reg, uint32_t val, uint32_t check_mask)
{
	uint32_t back = 0;

	if (broken) {
		return false;
	}
	if (!cs35l43_reg_write(a->address, reg, val)) {
		say("cs35l43: %s (%#x) write %s (%#x) <- %#x NACK\n", a->label, a->address, name, reg, val);
		cs35l43_emergency_shutdown("I2C write NACK");
		return false;
	}
	if (check_mask == 0) {
		return true;
	}
	if (!cs35l43_reg_read(a->address, reg, &back) || (back & check_mask) != (val & check_mask)) {
		say("cs35l43: %s (%#x) %s (%#x) wrote %#x, read back %#x (mask %#x)\n",
		    a->label, a->address, name, reg, val, back, check_mask);
		cs35l43_emergency_shutdown("register readback mismatch");
		return false;
	}
	return true;
}

/* ---- Diagnostics & Probe (speaker_probe=1 / speaker_probe=2) ------------------------------- */

static void
cs35l43_show_pin(unsigned pin, const char *what)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

	say("cs35l43: gpio%u (%s): func=%u pull=%u %umA %s in=%u\n",
	    pin, what, (cfg >> 2) & 15u, cfg & 3u, (((cfg >> 6) & 7u) + 1u) * 2u,
	    (cfg & CFG_OUTPUT) ? ((io & 2u) ? "out-high" : "out-low") : "input", io & 1u);
}

static void
cs35l43_dump_pins(void)
{
	static const char *const tdm_names[4] = { "TDM BCLK", "TDM WS", "TDM SD0", "TDM SD1" };

	cs35l43_show_pin(cs_bus.sda, "I2C SDA");
	cs35l43_show_pin(cs_bus.scl, "I2C SCL");
	cs35l43_show_pin(cs_amps[0].reset_gpio, "amp B 0x40 reset");
	cs35l43_show_pin(cs_amps[0].irq_gpio, "amp B 0x40 IRQ");
	cs35l43_show_pin(cs_amps[1].reset_gpio, "amp T 0x42 reset");
	cs35l43_show_pin(cs_amps[1].irq_gpio, "amp T 0x42 IRQ");
	cs35l43_show_pin(rcv_switch_gpio, "RCV switch");
	for (unsigned i = 0; i < 4; i++) {
		cs35l43_show_pin(tdm_pins[i], tdm_names[i]);
	}
}

static bool
cs35l43_probe_one(const struct cs35l43_amp *a, bool full_dump)
{
	static const struct {
		const char *name;
		uint32_t reg;
		uint32_t live_ref;
	} regs[] = {
		{ "PWR_CTRL1",          CS35L43_PWR_CTRL1,          0x00000000u },
		{ "PWR_CTRL2",          CS35L43_PWR_CTRL2,          CS35L43_PWR_CTRL2_IDLE },
		{ "PWR_CTRL3",          CS35L43_PWR_CTRL3,          CS35L43_PWR_CTRL3_LIVE },
		{ "PLL_CLK_CTRL",       CS35L43_PLL_CLK_CTRL,       CS35L43_PLL_3072KHZ },
		{ "GLOBAL_SAMPLE_RATE", CS35L43_GLOBAL_SAMPLE_RATE, CS35L43_GSR_48KHZ },
		{ "BSTCVRT_VCTRL1",     CS35L43_BSTCVRT_VCTRL1,     CS35L43_BST_VCTRL1_LIVE },
		{ "BSTCVRT_PEAK_CUR",   CS35L43_BSTCVRT_PEAK_CUR,   CS35L43_BST_IPK_4000MA },
		{ "ASP_ENABLES1",       CS35L43_ASP_ENABLES1,       0x00000000u },
		{ "ASP_CONTROL1",       CS35L43_ASP_CONTROL1,       CS35L43_ASP_CTRL1_LIVE },
		{ "ASP_CONTROL2",       CS35L43_ASP_CONTROL2,       CS35L43_ASP_CTRL2_32B_TDM },
		{ "ASP_CONTROL3",       CS35L43_ASP_CONTROL3,       CS35L43_ASP_CTRL3_HIZ },
		{ "DACPCM1_INPUT",      CS35L43_DACPCM1_INPUT,      CS35L43_DAC_SRC_NONE },
		{ "AMP_DIG_VOL_CTRL",   CS35L43_AMP_DIG_VOL_CTRL,   CS35L43_VOL_FLAGS },
		{ "AMP_GAIN_CTRL",      CS35L43_AMP_GAIN_CTRL,      CS35L43_AMP_GAIN_SPEAKER },
		{ "VPBR_CFG",           CS35L43_VPBR_CFG,           CS35L43_VPBR_CFG_LIVE },
		{ "VPBR_EN",            CS35L43_VPBR_EN,            CS35L43_VPBR_EN_ON },
		{ "IRQ1_STATUS1",       CS35L43_IRQ1_STATUS1,       0x40008000u },
	};
	uint32_t devid = 0, revid = 0, fabid = 0;

	if (!cs35l43_reg_read(a->address, CS35L43_DEVID, &devid) ||
	    !cs35l43_reg_read(a->address, CS35L43_REVID, &revid) ||
	    !cs35l43_reg_read(a->address, CS35L43_FABID, &fabid)) {
		say("cs35l43: amp %s (%#x): NO ANSWER on I2C (reset gpio%u in=%u)\n",
		    a->label, a->address, a->reset_gpio, gpio_get(a->reset_gpio));
		return false;
	}
	say("cs35l43: amp %s (%#x): DEVID=%#010x (%s) REVID=%#x FABID=%#x\n",
	    a->label, a->address, devid,
	    devid == CS35L43_DEVID_EXPECTED ? "CS35L43 OK" : "UNEXPECTED", revid, fabid);
	if (!full_dump) {
		return devid == CS35L43_DEVID_EXPECTED;
	}
	for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint32_t v = 0;

		if (cs35l43_reg_read(a->address, regs[i].reg, &v)) {
			say("cs35l43:   %s (%#06x) = %#010x (android_live=%#010x)\n",
			    regs[i].name, regs[i].reg, v, regs[i].live_ref);
		}
	}
	{
		uint32_t f1 = 0, f5 = 0;

		if (cs35l43_reg_read(a->address, CS35L43_ASP_FRAME_CONTROL1, &f1) &&
		    cs35l43_reg_read(a->address, CS35L43_ASP_FRAME_CONTROL5, &f5)) {
			say("cs35l43:   ASP_FRAME_CONTROL1=%#010x (live=%#010x) FRAME_CONTROL5=%#010x (live=%#010x)\n",
			    f1, a->frame_ctrl1, f5, a->frame_ctrl5);
		}
	}
	return devid == CS35L43_DEVID_EXPECTED;
}

static uint32_t cs_probe_level;

static void
cs35l43_probe_thread(__unused void *param, __unused wait_result_t result)
{
	uint32_t ret_loader = 0;
	bool ok0, ok1;

	PE_parse_boot_argn("speaker_probe_return", &ret_loader, sizeof(ret_loader));
	say("cs35l43: speaker_probe=%u on I2C gpio%u/%u (amps 0x%02x B / 0x%02x T)\n",
	    cs_probe_level, cs_bus.sda, cs_bus.scl, cs_amps[0].address, cs_amps[1].address);
	cs35l43_dump_pins();

	if (cs_probe_level == 1) {
		ok0 = cs35l43_probe_one(&cs_amps[0], false);
		ok1 = cs35l43_probe_one(&cs_amps[1], false);
		say("cs35l43: probe=1 (read-only) complete: B=%s T=%s\n", ok0 ? "ok" : "nack", ok1 ? "ok" : "nack");
	} else {
		cs35l43_release_resets();
		ok0 = cs35l43_probe_one(&cs_amps[0], true);
		ok1 = cs35l43_probe_one(&cs_amps[1], true);
		/* Ensure output stages remain muted/disabled before restoring reset pins. */
		for (unsigned i = 0; i < 2; i++) {
			(void)cs35l43_reg_write(cs_amps[i].address, CS35L43_PWR_CTRL1, 0);
			(void)cs35l43_reg_write(cs_amps[i].address, CS35L43_AMP_DIG_VOL_CTRL, CS35L43_VOL_MUTE_REG);
		}
		cs35l43_assert_resets_low();
		cs35l43_restore_gpios();
		say("cs35l43: probe=2 complete: B=%s T=%s; amps re-muted and reset restored\n",
		    ok0 ? "CS35L43" : "FAIL", ok1 ? "CS35L43" : "FAIL");
	}
	if (ret_loader) {
		say("cs35l43: speaker_probe_return=1: returning to loader\n");
		loader_return();
	}
	thread_terminate(current_thread());
}

void
hakios_speaker_cs35l43_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("speaker_probe", &cs_probe_level, sizeof(cs_probe_level)) || cs_probe_level == 0) {
		return;
	}
	if (!cs35l43_map_board()) {
		say("cs35l43: disabled: board TLMM base unavailable\n");
		return;
	}
	if (kernel_thread_start(cs35l43_probe_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* ---- Runtime Playback Lifecycle (called by drivers/board/sound_spf.c) ---------------------- */

/* CS35L43 test-key unlock -> 0x2084 <- key -> test-key lock (exact pandora_amp.c pa_key()). */
static bool
cs35l43_test_key(struct cs35l43_amp *a, uint32_t key)
{
	if (broken) {
		return false;
	}
	if (!cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0x55u) ||
	    !cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0xaau) ||
	    !cs35l43_reg_write(a->address, CS35L43_PWR_TEST_REG, key) ||
	    !cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0xccu) ||
	    !cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0x33u)) {
		say("cs35l43: %s (%#x) test-key %#x I2C write failed\n", a->label, a->address, key);
		cs35l43_emergency_shutdown("test-key write NACK");
		return false;
	}
	return true;
}

static bool
cs35l43_reg_bits(struct cs35l43_amp *a, uint32_t reg, uint32_t mask, uint32_t val)
{
	uint32_t cur = 0;

	if (broken) {
		return false;
	}
	if (!cs35l43_reg_read(a->address, reg, &cur) ||
	    !cs35l43_reg_write(a->address, reg, (cur & ~mask) | (val & mask))) {
		say("cs35l43: %s (%#x) RMW %#x failed\n", a->label, a->address, reg);
		cs35l43_emergency_shutdown("RMW I2C failure");
		return false;
	}
	return true;
}

/* Stop the HaloDSP ROM program right after reset (exact pandora_amp.c pa_rom_stop()). */
static bool
cs35l43_rom_stop(struct cs35l43_amp *a)
{
	return cs35l43_reg_bits(a, CS35L43_HALO_WDT_CTRL, 1u, 0u) &&
	       cs35l43_reg_bits(a, CS35L43_HALO_CORE_CTRL, 1u, 0u) &&
	       cs35l43_reg_bits(a, CS35L43_HALO_CORE_RST, 1u, 1u);
}

/* Exact cs35l43_component_set_sysclk() PLL sequence for 3.072 MHz BCLK / 48 kHz (pandora_amp.c pa_sysclk()). */
static bool
cs35l43_sysclk(struct cs35l43_amp *a)
{
	return cs35l43_reg_bits(a, CS35L43_GLOBAL_SAMPLE_RATE, 0x1fu, CS35L43_GSR_48KHZ) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x800u, 0x800u) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x7e0u, 0x21u << 5) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x10u, 0u) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x7u, 0u) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x800u, 0u) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x10u, 0x10u) &&
	       cs35l43_write_verify(a, "FS_MON", CS35L43_FS_MON, CS35L43_FS_MON_LIVE, 0xffffffffu) &&
	       cs35l43_reg_bits(a, CS35L43_PLL_CLK_CTRL, 0x10000u, 0u);
}

/* Clean power-stage shutdown (exact pandora_amp.c pa_stage_down()): AMP_EN off, key 0xF1AA3, GLOBAL_EN=0, wait PDN_DONE. */
static void
cs35l43_stage_down(struct cs35l43_amp *a)
{
	uint32_t irq = 0, back = ~0u;

	(void)cs35l43_reg_write(a->address, CS35L43_AMP_DIG_VOL_CTRL, CS35L43_VOL_MUTE_REG);
	(void)cs35l43_reg_write(a->address, CS35L43_PWR_CTRL2, CS35L43_PWR_CTRL2_IDLE);
	(void)cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0x55u);
	(void)cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0xaau);
	(void)cs35l43_reg_write(a->address, CS35L43_PWR_TEST_REG, CS35L43_PWR_KEY_DOWN);
	(void)cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0xccu);
	(void)cs35l43_reg_write(a->address, CS35L43_TEST_KEY_CTRL, 0x33u);
	wait_ms(1);
	(void)cs35l43_reg_write(a->address, CS35L43_PWR_CTRL1, 0u);
	(void)cs35l43_reg_write(a->address, CS35L43_ASP_ENABLES1, 0u);
	wait_ms(1);
	for (unsigned t = 0; t < 50 && !(irq & CS35L43_IRQ1_PDN_DONE); t++) {
		if (!cs35l43_reg_read(a->address, CS35L43_IRQ1_STATUS1, &irq)) {
			break;
		}
		if (!(irq & CS35L43_IRQ1_PDN_DONE)) {
			wait_ms(1);
		}
	}
	(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_STATUS1, CS35L43_IRQ1_PDN_DONE);
	a->down_pending = !(cs35l43_reg_read(a->address, CS35L43_PWR_CTRL1, &back) && (back & CS35L43_GLOBAL_EN) == 0);
	a->started = false;
	a->volume_below = CS35L43_VOL_LOWEST_BELOW;
}

/* ---- HaloDSP Firmware Loading & Mailbox Control (exact pandora_amp.c Xiaomi 17 sequence) --- */

static CsfwInfo cs_fw_info;
static bool cs_fw_parsed;
static uint32_t cs_bypass_mode;         /* boot-arg speaker_bypass=1: skip HaloDSP */
static uint32_t cs_r_state, cs_r_beat, cs_r_audio, cs_r_actboot;
static const struct {
	uint32_t alg;
	const char *name;
} cs_mon_ctl[8] = {
	{ 0x5f212, "AUDIO_EN_STATUS" }, { 0x5f212, "CLOCK_OK" },
	{ 0x5f212, "SAMPLING_RATE" },   { 0x5f212, "ERROR" },
	{ 0x5f21f, "ABNORMAL_MUTE" },   { 0x5f210, "AUDIO_IN_MAX" },
	{ 0x5f210, "VOLTAGE_MAX" },     { 0x5f210, "CURRENT_MAX" },
};
static uint32_t cs_r_mon[8];

static uint32_t
cs35l43_ctl_reg(uint32_t alg, const char *name)
{
	CsfwCtl c;

	if (csfw_find_ctl(cs35l43_fw_wmfw, sizeof(cs35l43_fw_wmfw), &cs_fw_info, alg, name, &c) != CsfwOk) {
		return 0;
	}
	return c.reg;
}

static bool
cs35l43_write_csfw(struct cs35l43_amp *a, const char *what, const uint8_t *file, uint32_t size, bool is_coeff)
{
	CsfwIter it;
	CsfwWrite w;
	int e = is_coeff ? csfw_coeff_begin(&it, file, size) : csfw_wmfw_begin(&it, file, size);
	unsigned blocks = 0, bytes = 0;

	while (e == CsfwOk && (e = csfw_next(&it, &cs_fw_info, &w)) == CsfwOk) {
		if (!cs35l43_reg_write_block(a->address, w.reg, w.data, w.bytes)) {
			say("cs35l43: %s (%#x) %s block write failed at %#x (%u B)\n",
			    a->label, a->address, what, w.reg, w.bytes);
			cs35l43_emergency_shutdown("HaloDSP firmware I2C write failed");
			return false;
		}
		blocks++;
		bytes += w.bytes;
	}
	if (e != CsfwEnd) {
		say("cs35l43: %s (%#x) %s parse error %d\n", a->label, a->address, what, e);
		return false;
	}
	say("cs35l43: %s (%#x) loaded %s: %u blocks, %u bytes\n", a->label, a->address, what, blocks, bytes);
	return true;
}

/* Open Halo MPU & start core (exact pandora_amp.c pa_core_run + pa_mbox_after_start). */
static bool
cs35l43_halo_start(struct cs35l43_amp *a)
{
	static const uint16_t group[5] = { 0x0, 0x4, 0x8, 0xc, 0x14 };
	uint32_t irq = 0, core = 0, lock = 0, state = 0, beat0 = 0, beat1 = 0, audio = 0;

	if (!cs35l43_reg_write(a->address, CS35L43_PWRMGT_CTL, 2u) ||
	    !cs35l43_reg_write(a->address, CS35L43_HALO_MPU_LOCK, 0x5555u) ||
	    !cs35l43_reg_write(a->address, CS35L43_HALO_MPU_LOCK, 0xaaaau)) {
		return false;
	}
	for (unsigned g = 0; g < 4; g++) {
		for (unsigned k = 0; k < 5; k++) {
			if (!cs35l43_reg_write(a->address, CS35L43_HALO_MPU + 0x18u * g + group[k], 0xffffffffu)) {
				return false;
			}
		}
	}
	/* Bit 7 (0x80) MUST be kept on CS35L43 Halo core start (pandora_amp.c:500) to avoid MPU violations! */
	if (!cs35l43_reg_write(a->address, CS35L43_HALO_MPU_LOCK, 0u) ||
	    !cs35l43_reg_write(a->address, CS35L43_HALO_CORE_CTRL, 0x281u) ||
	    !cs35l43_reg_write(a->address, CS35L43_HALO_CORE_CTRL, 0x081u)) {
		return false;
	}
	wait_ms(6);
	(void)cs35l43_reg_read(a->address, CS35L43_IRQ1_STATUS1, &irq);
	a->dsp_awake = (irq & 0x80000000u) != 0;
	(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_STATUS1, 0x80000000u);
	(void)cs35l43_reg_write(a->address, CS35L43_MBOX_CMD, 0x02000003u);
	wait_ms(20);
	(void)cs35l43_reg_read(a->address, CS35L43_HALO_CORE_CTRL, &core);
	(void)cs35l43_reg_read(a->address, CS35L43_HALO_MPU_LOCK, &lock);
	if (cs_r_state) {
		(void)cs35l43_reg_read(a->address, cs_r_state, &state);
	}
	if (cs_r_beat) {
		(void)cs35l43_reg_read(a->address, cs_r_beat, &beat0);
		wait_ms(50);
		(void)cs35l43_reg_read(a->address, cs_r_beat, &beat1);
	}
	if (cs_r_audio) {
		(void)cs35l43_reg_read(a->address, cs_r_audio, &audio);
	}
	if (beat1 != beat0) {
		a->dsp_awake = true;
	}
	say("cs35l43: %s (%#x) HaloDSP started: mbox_irq=%#x core=%#x lock=%#x state=%#x beat=%#x->%#x audio=%#x (%s)\n",
	    a->label, a->address, irq, core, lock, state, beat0, beat1, audio, a->dsp_awake ? "AWAKE" : "not awake");
	return true;
}

static void
cs35l43_log_amp_state(struct cs35l43_amp *a, const char *when)
{
	uint32_t p1 = 0, p2 = 0, pll = 0, csts = 0, r2038 = 0, r2040 = 0, r4300 = 0, irq1 = 0, raw1 = 0;

	(void)cs35l43_reg_read(a->address, CS35L43_PWR_CTRL1, &p1);
	(void)cs35l43_reg_read(a->address, CS35L43_PWR_CTRL2, &p2);
	(void)cs35l43_reg_read(a->address, CS35L43_PLL_CLK_CTRL, &pll);
	(void)cs35l43_reg_read(a->address, CS35L43_PLL_CLK_STATUS, &csts);
	(void)cs35l43_reg_read(a->address, 0x2038u, &r2038);
	(void)cs35l43_reg_read(a->address, 0x2040u, &r2040);
	(void)cs35l43_reg_read(a->address, 0x4300u, &r4300);
	(void)cs35l43_reg_read(a->address, CS35L43_IRQ1_STATUS1, &irq1);
	(void)cs35l43_reg_read(a->address, 0x10090u, &raw1);
	say("cs35l43: %s (%#x) %s: 2014=%#x 2018=%#x 2c04=%#x 2c14=%#x 2038=%#x 2040=%#x 4300=%#x irq1=%#x raw1=%#x\n",
	    a->label, a->address, when, p1, p2, pll, csts, r2038, r2040, r4300, irq1, raw1);
}

void
hakios_speaker_cs35l43_log_levels(const char *when)
{
	if (broken) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];

		if (!a->started) {
			continue;
		}
		cs35l43_log_amp_state(a, when);
		if (a->dsp_awake) {
			uint32_t v[8] = { 0 };

			for (unsigned k = 0; k < 8; k++) {
				if (cs_r_mon[k]) {
					(void)cs35l43_reg_read(a->address, cs_r_mon[k], &v[k]);
				}
			}
			say("cs35l43: %s (%#x) %s DSP: en=%#x clk_ok=%#x rate=%u err=%#x mute=%#x in_max=%#x V_max=%#x I_max=%#x\n",
			    a->label, a->address, when, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
		}
	}
}

bool
hakios_speaker_cs35l43_prepare(void)
{
	if (!cs35l43_map_board()) {
		say("cs35l43: prepare failed: TLMM unavailable\n");
		return false;
	}
	PE_parse_boot_argn("speaker_bypass", &cs_bypass_mode, sizeof(cs_bypass_mode));
	if (!cs_fw_parsed && !cs_bypass_mode) {
		if (csfw_wmfw_info(cs35l43_fw_wmfw, sizeof(cs35l43_fw_wmfw), &cs_fw_info) == CsfwOk) {
			cs_fw_parsed = true;
			cs_r_state = cs35l43_ctl_reg(cs_fw_info.fw_id, "HALO_STATE");
			cs_r_beat = cs35l43_ctl_reg(cs_fw_info.fw_id, "HALO_HEARTBEAT");
			cs_r_audio = cs35l43_ctl_reg(0x5f212, "AUDIO_STATE");
			cs_r_actboot = cs35l43_ctl_reg(0x5f224, "ALLOW_ACT_BOOT");
			for (unsigned k = 0; k < 8; k++) {
				cs_r_mon[k] = cs35l43_ctl_reg(cs_mon_ctl[k].alg, cs_mon_ctl[k].name);
			}
			say("cs35l43: HaloDSP fw %#x v%u.%u.%u (%u algs, AUDIO_STATE=%#x V_MAX=%#x I_MAX=%#x)\n",
			    cs_fw_info.fw_id, cs_fw_info.fw_ver >> 16, (cs_fw_info.fw_ver >> 8) & 0xff,
			    cs_fw_info.fw_ver & 0xff, cs_fw_info.n_algs, cs_r_audio, cs_r_mon[6], cs_r_mon[7]);
		}
	}
	broken = false;
	cs35l43_release_resets();

	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];
		uint32_t devid = 0, revid = 0;

		a->dsp_awake = false;
		a->scene_loaded = false;
		if (!cs35l43_reg_read(a->address, CS35L43_DEVID, &devid) ||
		    !cs35l43_reg_read(a->address, CS35L43_REVID, &revid)) {
			say("cs35l43: %s (%#x) did not answer DEVID after reset release\n", a->label, a->address);
			cs35l43_emergency_shutdown("DEVID read failed");
			return false;
		}
		if (devid != CS35L43_DEVID_EXPECTED) {
			say("cs35l43: %s (%#x) unexpected DEVID=%#010x (want %#010x)\n",
			    a->label, a->address, devid, CS35L43_DEVID_EXPECTED);
			cs35l43_emergency_shutdown("unexpected DEVID");
			return false;
		}
		say("cs35l43: preparing amp %s (%#x, REVID=%#x, mode=%s)\n",
		    a->label, a->address, revid, (!cs_bypass_mode && cs_fw_parsed) ? "HaloDSP" : "bypass");

		/* 0. Post-reset errata patch, stop Halo ROM core, mask & clear IRQs (pandora_amp.c pa_reset()). */
		if (!cs35l43_reg_write(a->address, CS35L43_ERRATA_7404, 0x11330000u) ||
		    !cs35l43_reg_write(a->address, CS35L43_ERRATA_3850, 0x50000802u) ||
		    !cs35l43_rom_stop(a)) {
			return false;
		}
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_MASK1, 0xffffffffu);
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_MASK2, 0xffffffffu);
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_MASK3, 0xffffffffu);
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_STATUS1, 0xffffffffu);
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_STATUS2, 0xffffffffu);

		/* 1. Load Xiaomi 17 HaloDSP firmware + coefficients & start core (exact pandora_amp.c pa_load). */
		if (!cs_bypass_mode && cs_fw_parsed) {
			const uint8_t *coeff = (i == 0) ? cs35l43_coeff_b : cs35l43_coeff_t;
			uint32_t coeff_sz = (i == 0) ? (uint32_t)sizeof(cs35l43_coeff_b) : (uint32_t)sizeof(cs35l43_coeff_t);
			const uint8_t *sc = (i == 0) ? cs35l43_music_b : cs35l43_music_t;
			uint32_t sc_sz = (i == 0) ? (uint32_t)sizeof(cs35l43_music_b) : (uint32_t)sizeof(cs35l43_music_t);

			if (!cs35l43_reg_write(a->address, CS35L43_DSP_RX2_INPUT, 0x29u) ||
			    !cs35l43_reg_write(a->address, CS35L43_DSP_RX3_INPUT, 0x19u) ||
			    !cs35l43_reg_write(a->address, CS35L43_DSP_RX4_INPUT, 0x18u) ||
			    !cs35l43_reg_write(a->address, CS35L43_DSP_RX5_INPUT, 0x28u) ||
			    !cs35l43_write_csfw(a, "wmfw", cs35l43_fw_wmfw, sizeof(cs35l43_fw_wmfw), false) ||
			    !cs35l43_write_csfw(a, "coeff", coeff, coeff_sz, true) ||
			    !cs35l43_halo_start(a)) {
				return false;
			}
			/* Preload music scene delta now while DSP is awake so first audio wake takes <10 ms. */
			if (a->dsp_awake && cs35l43_write_csfw(a, "music-scene", sc, sc_sz, true)) {
				a->scene_loaded = true;
			}
		}

		/* 2. Keep GLOBAL_EN = 0, digital volume muted, speaker gain 18 (0x6c04 = 0x240), VPBR on. */
		if (!cs35l43_write_verify(a, "PWR_CTRL1 (off)", CS35L43_PWR_CTRL1, 0, CS35L43_GLOBAL_EN) ||
		    !cs35l43_write_verify(a, "AMP_DIG_VOL_CTRL (mute)", CS35L43_AMP_DIG_VOL_CTRL,
		        CS35L43_VOL_MUTE_REG, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "AMP_GAIN_CTRL (0x6c04)", CS35L43_AMP_GAIN_CTRL,
		        CS35L43_AMP_GAIN_SPEAKER, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "BSTCVRT_VCTRL1", CS35L43_BSTCVRT_VCTRL1,
		        CS35L43_BST_VCTRL1_LIVE, 0xffu) ||
		    !cs35l43_write_verify(a, "BSTCVRT_PEAK_CUR (4000mA)", CS35L43_BSTCVRT_PEAK_CUR,
		        CS35L43_BST_IPK_4000MA, 0x7fu) ||
		    !cs35l43_write_verify(a, "VPBR_CFG", CS35L43_VPBR_CFG,
		        CS35L43_VPBR_CFG_LIVE, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "VPBR_EN", CS35L43_VPBR_EN,
		        CS35L43_VPBR_EN_ON, 0x1u)) {
			return false;
		}
		a->volume_below = CS35L43_VOL_LOWEST_BELOW;

		/* 3. Exact pandora_amp.c pa_cfg[] registers + 48 kHz Primary TDM PLL (leave 0x2C08/0x4804 at HW defaults). */
		if (!cs35l43_write_verify(a, "PWR_CTRL3", CS35L43_PWR_CTRL3,
		        CS35L43_PWR_CTRL3_LIVE, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "DRV_CFG_242C", CS35L43_DRV_CFG_242C,
		        0x64000000u, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "ASP_CONTROL2", CS35L43_ASP_CONTROL2,
		        CS35L43_ASP_CTRL2_32B_TDM, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "ASP_CONTROL3 (HiZ)", CS35L43_ASP_CONTROL3,
		        CS35L43_ASP_CTRL3_HIZ, 0x3u) ||
		    !cs35l43_write_verify(a, "ASP_DATA_CONTROL1", CS35L43_ASP_DATA_CONTROL1,
		        CS35L43_ASP_DATA_32B, 0xffu) ||
		    !cs35l43_write_verify(a, "ASP_DATA_CONTROL5", CS35L43_ASP_DATA_CONTROL5,
		        CS35L43_ASP_DATA_32B, 0xffu) ||
		    !cs35l43_write_verify(a, "ASP_FRAME_CONTROL1", CS35L43_ASP_FRAME_CONTROL1,
		        a->frame_ctrl1, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "ASP_FRAME_CONTROL5", CS35L43_ASP_FRAME_CONTROL5,
		        a->frame_ctrl5, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "ASPTX1_INPUT", CS35L43_ASPTX1_INPUT,
		        a->dsp_awake ? CS35L43_DAC_SRC_DSP1TX1 : CS35L43_DAC_SRC_ASPRX1, 0x7fu) ||
		    !cs35l43_write_verify(a, "ASPTX2_INPUT", CS35L43_ASPTX2_INPUT, 0u, 0x7fu) ||
		    !cs35l43_write_verify(a, "DSP_RX1_INPUT", CS35L43_DSP_RX1_INPUT, 8u, 0x7fu) ||
		    !cs35l43_write_verify(a, "AMP_CTRL_6800", CS35L43_AMP_CTRL_6800, 0x00040405u, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "NG_CONFIG (off)", CS35L43_NG_CONFIG, 0x33u, 0xffffu) ||
		    !cs35l43_write_verify(a, "DRV_CFG_7424", CS35L43_DRV_CFG_7424, 3u, 0xffu) ||
		    !cs35l43_write_verify(a, "PWR_CTRL2 (idle)", CS35L43_PWR_CTRL2,
		        CS35L43_PWR_CTRL2_IDLE, 0xffu) ||
		    !cs35l43_sysclk(a)) {
			return false;
		}
		a->prepared = true;
		a->started = false;
	}
	return true;
}

bool
hakios_speaker_cs35l43_start(void)
{
	if (broken || !cs_amps[0].prepared || !cs_amps[1].prepared) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];
		bool dsp = a->dsp_awake && !cs_bypass_mode;

		if (!cs35l43_write_verify(a, "AMP_DIG_VOL_CTRL (mute)", CS35L43_AMP_DIG_VOL_CTRL,
		        CS35L43_VOL_MUTE_REG, 0xffffffffu) ||
		    !cs35l43_write_verify(a, "DACPCM1_INPUT", CS35L43_DACPCM1_INPUT,
		        dsp ? CS35L43_DAC_SRC_DSP1TX1 : CS35L43_DAC_SRC_ASPRX1, 0x7fu) ||
		    !cs35l43_write_verify(a, "NG_CONFIG", CS35L43_NG_CONFIG,
		        dsp ? CS35L43_NG_CONFIG_PLAY : 0x33u, 0xffffu) ||
		    !cs35l43_write_verify(a, "ASP_ENABLES1 (RX1+TX1)", CS35L43_ASP_ENABLES1,
		        CS35L43_ASP_RX1_TX1_EN, CS35L43_ASP_RX1_TX1_EN) ||
		    !cs35l43_sysclk(a)) {
			return false;
		}
		a->volume_below = CS35L43_VOL_LOWEST_BELOW;
		if (dsp) {
			/* Load music scene delta once while DSP runs (exact pandora_amp.c:1134). */
			if (!a->scene_loaded) {
				const uint8_t *sc = (i == 0) ? cs35l43_music_b : cs35l43_music_t;
				uint32_t sc_sz = (i == 0) ? (uint32_t)sizeof(cs35l43_music_b) : (uint32_t)sizeof(cs35l43_music_t);

				if (!cs35l43_write_csfw(a, "music-scene", sc, sc_sz, true)) {
					return false;
				}
				a->scene_loaded = true;
			}
			if (!cs35l43_write_verify(a, "PWR_CTRL2 (dsp-prep)", CS35L43_PWR_CTRL2,
			        CS35L43_PWR_CTRL2_DSP_PREP, 0xffffu)) {
				return false;
			}
		}
		(void)cs35l43_reg_write(a->address, CS35L43_IRQ1_STATUS1, CS35L43_IRQ1_FAULTS);
		if (!cs35l43_test_key(a, CS35L43_PWR_KEY_UP) ||
		    !cs35l43_write_verify(a, "PWR_CTRL1 (GLOBAL_EN)", CS35L43_PWR_CTRL1,
		        CS35L43_GLOBAL_EN, CS35L43_GLOBAL_EN) ||
		    !cs35l43_write_verify(a, "PWR_CTRL2 (active)", CS35L43_PWR_CTRL2,
		        dsp ? CS35L43_PWR_CTRL2_DSP_ACTIVE : CS35L43_PWR_CTRL2_ACTIVE, 0xffffu)) {
			return false;
		}
		if (dsp) {
			uint32_t ast = 0;

			(void)cs35l43_reg_bits(a, CS35L43_IRQ1_MASK1, 0x80000000u, 0u);
			if (cs_r_actboot) {
				(void)cs35l43_reg_write(a->address, cs_r_actboot, 1u);
			}
			(void)cs35l43_reg_write(a->address, CS35L43_MBOX_CMD, 0x0b000001u); /* PLAY */
			wait_ms(4);
			if (cs_r_audio) {
				(void)cs35l43_reg_read(a->address, cs_r_audio, &ast);
			}
			say("cs35l43: %s (%#x) HaloDSP PLAY -> AUDIO_STATE=%#x (%s)\n", a->label, a->address, ast,
			    (ast == 1 || ast == 2 || ast == 6 || ast == 7) ? "PLAYING" : "not-playing");
		}
		a->started = true;
	}
	wait_ms(20);
	hakios_speaker_cs35l43_log_levels("start");
	return hakios_speaker_cs35l43_healthy();
}

bool
hakios_speaker_cs35l43_volume(uint32_t below_eighths_db, uint32_t step_ms)
{
	uint32_t target = below_eighths_db > CS35L43_VOL_LOWEST_BELOW ? CS35L43_VOL_LOWEST_BELOW : below_eighths_db;

	if (broken || !cs_amps[0].started || !cs_amps[1].started) {
		return false;
	}
	while (cs_amps[0].volume_below != target || cs_amps[1].volume_below != target) {
		for (unsigned i = 0; i < 2; i++) {
			struct cs35l43_amp *a = &cs_amps[i];
			uint32_t next = a->volume_below;

			if (next > target) {
				next = (next - target > CS35L43_VOL_MAX_STEP) ? (next - CS35L43_VOL_MAX_STEP) : target;
			} else if (next < target) {
				next = (target - next > CS35L43_VOL_MAX_STEP) ? (next + CS35L43_VOL_MAX_STEP) : target;
			}
			if (!cs35l43_write_verify(a, "AMP_DIG_VOL_CTRL", CS35L43_AMP_DIG_VOL_CTRL,
			        cs35l43_encode_dig_vol(next), 0xffffffffu)) {
				return false;
			}
			a->volume_below = next;
		}
		if (step_ms > 0 && (cs_amps[0].volume_below != target || cs_amps[1].volume_below != target)) {
			wait_ms(step_ms);
		}
	}
	return hakios_speaker_cs35l43_healthy();
}

bool
hakios_speaker_cs35l43_healthy(void)
{
	if (broken) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];
		uint32_t irq1 = 0, pwr1 = 0;

		if (!a->started) {
			continue;
		}
		if (!cs35l43_reg_read(a->address, CS35L43_IRQ1_STATUS1, &irq1) ||
		    !cs35l43_reg_read(a->address, CS35L43_PWR_CTRL1, &pwr1)) {
			say("cs35l43: %s (%#x) health poll I2C read failed\n", a->label, a->address);
			cs35l43_emergency_shutdown("health poll I2C failure");
			return false;
		}
		if ((irq1 & CS35L43_IRQ1_FAULTS) != 0) {
			say("cs35l43: %s (%#x) FAULT in IRQ1_STATUS1=%#010x (faults=%#x)\n",
			    a->label, a->address, irq1, irq1 & CS35L43_IRQ1_FAULTS);
			cs35l43_emergency_shutdown("hardware fault interrupt");
			return false;
		}
		if ((pwr1 & CS35L43_GLOBAL_EN) == 0) {
			say("cs35l43: %s (%#x) GLOBAL_EN dropped unexpectedly (PWR_CTRL1=%#x)\n",
			    a->label, a->address, pwr1);
			cs35l43_emergency_shutdown("unexpected GLOBAL_EN drop");
			return false;
		}
	}
	return true;
}

/* Power-stage standby (keeps amps configured/out-of-reset so next start() takes ~5 ms). */
void
hakios_speaker_cs35l43_standby(void)
{
	if (tlmm == 0) {
		return;
	}
	if (!broken && cs_amps[0].started && cs_amps[1].started) {
		(void)hakios_speaker_cs35l43_volume(CS35L43_VOL_LOWEST_BELOW, 1);
	}
	powering_down = true;
	for (unsigned i = 0; i < 2; i++) {
		struct cs35l43_amp *a = &cs_amps[i];

		if (a->started || a->down_pending) {
			if (a->dsp_awake && !cs_bypass_mode) {
				(void)cs35l43_reg_write(a->address, CS35L43_PWR_CTRL2, CS35L43_PWR_CTRL2_ACTIVE);
				(void)cs35l43_reg_write(a->address, CS35L43_MBOX_CMD, 0x0b000002u); /* PAUSE */
				wait_ms(3);
			}
			cs35l43_stage_down(a);
			if (a->dsp_awake && !cs_bypass_mode) {
				(void)cs35l43_reg_write(a->address, CS35L43_NG_CONFIG, 0x33u);
				(void)cs35l43_reg_write(a->address, CS35L43_DACPCM1_INPUT, CS35L43_DAC_SRC_NONE);
			}
		}
	}
	powering_down = false;
}

void
hakios_speaker_cs35l43_stop(void)
{
	if (tlmm == 0) {
		return;
	}
	hakios_speaker_cs35l43_standby();
	wait_ms(2);
	cs35l43_assert_resets_low();
	cs35l43_restore_gpios();
	cs_amps[0].prepared = false;
	cs_amps[1].prepared = false;
}

void
hakios_speaker_cs35l43_quiesce(void)
{
	if (tlmm == 0) {
		return;
	}
	leaving = true;
	if (cs_amps[0].started || cs_amps[1].started || cs_amps[0].prepared || cs_amps[1].prepared ||
	    cs_amps[0].down_pending || cs_amps[1].down_pending) {
		cs35l43_emergency_shutdown("quiesce/panic");
	} else {
		cs35l43_assert_resets_low();
	}
}
