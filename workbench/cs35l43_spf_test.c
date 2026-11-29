/*
 * Host unit tests for Phase P3 Audio:
 *   - Dual Cirrus Logic CS35L43 driver (drivers/board/speaker_cs35l43.c) against a
 *     32-bit big-endian I2C dual-amp hardware model (0x40 Bottom, 0x42 Top) on TLMM
 *     GPIO 64/65 with reset GPIOs 10/54 and receiver switch GPIO 174.
 *   - AudioReach SPF / GPR protocol header (include/board/spf_gpr.h) and TLV graph
 *     packet builders (drivers/board/sound_spf.c).
 *
 *   cs35l43_spf_test [SCENARIO]    (no arg: list scenarios; or "all" / single scenario)
 */
#include <unistd.h>

#include "fakekernel.h"
#include "tlmm_model.h"

extern char log_text[];

/* ---- Fake kernel stubs required by sound_spf.c & speaker_cs35l43.c ------------------------- */

lck_mtx_t hakios_smmu_lock = { PTHREAD_MUTEX_INITIALIZER };

vm_offset_t
ml_io_map(vm_offset_t phys, vm_size_t size __unused)
{
	return phys;
}

uint64_t
kvtophys(vm_offset_t va)
{
	return (uint64_t)va;
}

void
FlushPoC_DcacheRegion(vm_offset_t va __unused, size_t length __unused)
{
}

static unsigned loader_return_calls;
void
loader_return(void)
{
	loader_return_calls++;
}

#define KERNEL 1
#define HAKIOS_MMIO_TEST 1

#include <sys/board/audio.h>
#include <sys/board/spf_gpr.h>

void hakios_audio_set_sink(const char *name __unused, hakios_audio_sink_t sink __unused) {}
bool hakios_audio_volume(uint32_t *below, bool *muted, uint32_t *gen) { *below = 0; *muted = false; *gen = 0; return false; }
bool hakios_audio_recording_fed(void) { return false; }
void hakios_audio_record_fed(const int16_t *frames __unused, uint32_t count __unused) {}
void hakios_guard_configure(bool hpf __unused, uint32_t gain __unused) {}
void hakios_guard_attenuation(uint32_t below __unused) {}
void hakios_guard_process(int16_t *frames __unused, uint32_t count __unused) {}

bool hakios_adsp_gpr_ready(void) { return false; }
int hakios_adsp_gpr_send(uint32_t sp __unused, uint32_t dp __unused, uint32_t tok __unused,
    uint32_t op __unused, const void *p __unused, uint32_t len __unused) { return -1; }
int hakios_adsp_gpr_send_raw(const void *pkt __unused, uint32_t len __unused) { return -1; }
int hakios_adsp_gpr_register(uint32_t sp __unused, hakios_gpr_rx_t cb __unused, void *ctx __unused) { return 0; }
void hakios_adsp_gpr_unregister(uint32_t sp __unused) {}
static int mock_gpr_call_rc = -1;
static struct hakios_gpr_reply mock_gpr_reply;

int hakios_adsp_gpr_call(uint32_t sp __unused, uint32_t dp __unused, uint32_t tok __unused,
    uint32_t op __unused, const void *p __unused, uint32_t len __unused, uint32_t tmo __unused,
    struct hakios_gpr_reply *rep)
{
	if (mock_gpr_call_rc == 0 && rep != NULL) {
		*rep = mock_gpr_reply;
	}
	return mock_gpr_call_rc;
}

/* ---- Dual CS35L43 32-bit Big-Endian Bit-Banged I2C Hardware Model -------------------------- */

#define CS_PIN_SDA              64u
#define CS_PIN_SCL              65u
#define CS_PIN_RST_B            10u
#define CS_PIN_RST_T            54u
#define CS_PIN_RCV              174u
#define CS_AS_FOUND             ((1u << 2) | 3u)

#define CS_REG_SLOTS            64u

struct cs_reg_entry {
	uint32_t addr;
	uint32_t val;
	bool used;
};

struct cs_chip_model {
	uint8_t i2c_addr;
	unsigned reset_pin;
	struct cs_reg_entry regs[CS_REG_SLOTS];
	unsigned writes;
	unsigned global_en_writes;
	bool vpbr_seen_before_en;
	int32_t last_vol_eighths;       /* <= 0; +1 means unset */
	int32_t max_vol_step;
	bool saw_positive_gain;
	uint32_t deaf_reg;              /* non-zero: writes to this reg are ignored */
	bool hold_in_reset_initially;
};

enum i2c_phase {
	I2C_IDLE = 0,
	I2C_ADDR,
	I2C_REG_ADDR,
	I2C_WR_DATA,
	I2C_RD_DATA,
	I2C_WAIT_STOP,
};

static struct {
	struct cs_chip_model chips[2];
	enum i2c_phase phase;
	enum i2c_phase next_phase;
	bool prev_sda, prev_scl;
	bool slave_sda_low;
	bool wedged_sda;
	unsigned wedge_clocks_left;
	unsigned driven_high;
	unsigned bit_idx;
	uint8_t cur_byte;
	int active_chip;
	uint32_t reg_addr;
	unsigned addr_bytes;
	uint32_t data_word;
	unsigned data_bytes;
	bool ack_cycle;
	bool tx_ack_bit;
} cs_i2c;

static uint32_t *
chip_reg_slot(struct cs_chip_model *c, uint32_t addr, bool create)
{
	for (unsigned i = 0; i < CS_REG_SLOTS; i++) {
		if (c->regs[i].used && c->regs[i].addr == addr) {
			return &c->regs[i].val;
		}
	}
	if (!create) {
		return NULL;
	}
	for (unsigned i = 0; i < CS_REG_SLOTS; i++) {
		if (!c->regs[i].used) {
			c->regs[i].used = true;
			c->regs[i].addr = addr;
			c->regs[i].val = 0;
			return &c->regs[i].val;
		}
	}
	return NULL;
}

static uint32_t
chip_read_reg(struct cs_chip_model *c, uint32_t addr)
{
	uint32_t *p = chip_reg_slot(c, addr, false);

	return p != NULL ? *p : 0;
}

static void
chip_set_reg(struct cs_chip_model *c, uint32_t addr, uint32_t val)
{
	uint32_t *p = chip_reg_slot(c, addr, true);

	if (p != NULL) {
		*p = val;
	}
}

static bool
chip_out_of_reset(const struct cs_chip_model *c)
{
	bool is_out = (model.cfg[c->reset_pin] & (1u << 9)) != 0;
	bool high = is_out ? ((model.io[c->reset_pin] & 2u) != 0) : model.input[c->reset_pin];

	return high;
}

static void
chip_handle_write(struct cs_chip_model *c, uint32_t addr, uint32_t val)
{
	c->writes++;
	if (c->deaf_reg != 0 && addr == c->deaf_reg) {
		return;
	}
	/* W1C on IRQ1_STATUS1 (0x10010) */
	if (addr == 0x00010010u) {
		uint32_t cur = chip_read_reg(c, addr);

		chip_set_reg(c, addr, cur & ~val);
		return;
	}
	if (addr == 0x00002014u && (val & 1u)) {
		c->global_en_writes++;
		if (chip_read_reg(c, 0x00006404u) == 0x02005604u &&
		    chip_read_reg(c, 0x00006414u) == 0x00000001u) {
			c->vpbr_seen_before_en = true;
		}
	}
	if (addr == 0x00006000u) {
		uint32_t raw11 = (val >> 3) & 0x7ffu;

		if (raw11 != 0x400u) {
			int32_t s = (raw11 & 0x400u) ? (int32_t)(raw11 | 0xfffff800u) : (int32_t)raw11;

			if (s > 0) {
				c->saw_positive_gain = true;
			}
			if (c->last_vol_eighths <= 0) {
				int32_t diff = s - c->last_vol_eighths;

				if (diff < 0) {
					diff = -diff;
				}
				if (diff > c->max_vol_step) {
					c->max_vol_step = diff;
				}
			}
			c->last_vol_eighths = s;
		} else {
			c->last_vol_eighths = -816;
		}
	}
	chip_set_reg(c, addr, val);
}

static void
i2c_update_lines(void)
{
	bool sda_out = (model.cfg[CS_PIN_SDA] & (1u << 9)) != 0;
	bool scl_out = (model.cfg[CS_PIN_SCL] & (1u << 9)) != 0;
	bool sda_drv_hi = sda_out && ((model.io[CS_PIN_SDA] & 2u) != 0);
	bool scl_drv_hi = scl_out && ((model.io[CS_PIN_SCL] & 2u) != 0);

	if (sda_drv_hi || scl_drv_hi) {
		cs_i2c.driven_high++;
	}
	bool master_sda_low = sda_out && ((model.io[CS_PIN_SDA] & 2u) == 0);
	bool master_scl_low = scl_out && ((model.io[CS_PIN_SCL] & 2u) == 0);
	bool sda = !(master_sda_low || cs_i2c.slave_sda_low || cs_i2c.wedged_sda);
	bool scl = !master_scl_low;

	model.input[CS_PIN_SDA] = sda;
	model.input[CS_PIN_SCL] = scl;
}

static void
i2c_pins_changed(void)
{
	/* Keep reset pin input mirror matching driven output for gpio_get() */
	for (unsigned i = 0; i < 2; i++) {
		unsigned rp = cs_i2c.chips[i].reset_pin;

		if (model.cfg[rp] & (1u << 9)) {
			model.input[rp] = (model.io[rp] & 2u) != 0;
		}
	}
	if (model.cfg[CS_PIN_RCV] & (1u << 9)) {
		model.input[CS_PIN_RCV] = (model.io[CS_PIN_RCV] & 2u) != 0;
	}

	bool sda_out = (model.cfg[CS_PIN_SDA] & (1u << 9)) != 0;
	bool scl_out = (model.cfg[CS_PIN_SCL] & (1u << 9)) != 0;
	bool master_sda = !(sda_out && ((model.io[CS_PIN_SDA] & 2u) == 0));
	bool master_scl = !(scl_out && ((model.io[CS_PIN_SCL] & 2u) == 0));

	/* Unwedge emulation: clock SCL while SDA wedged */
	if (cs_i2c.wedged_sda) {
		if (!cs_i2c.prev_scl && master_scl) {
			if (cs_i2c.wedge_clocks_left > 0 && --cs_i2c.wedge_clocks_left == 0) {
				cs_i2c.wedged_sda = false;
				cs_i2c.phase = I2C_IDLE;
			}
		}
		cs_i2c.prev_sda = master_sda;
		cs_i2c.prev_scl = master_scl;
		i2c_update_lines();
		return;
	}

	/* Detect START / RESTART (SDA falling while SCL high) */
	if (cs_i2c.prev_scl && master_scl && cs_i2c.prev_sda && !master_sda) {
		cs_i2c.phase = I2C_ADDR;
		cs_i2c.bit_idx = 0;
		cs_i2c.cur_byte = 0;
		cs_i2c.ack_cycle = false;
		cs_i2c.slave_sda_low = false;
		cs_i2c.prev_sda = master_sda;
		cs_i2c.prev_scl = master_scl;
		i2c_update_lines();
		return;
	}
	/* Detect STOP (SDA rising while SCL high) */
	if (cs_i2c.prev_scl && master_scl && !cs_i2c.prev_sda && master_sda) {
		cs_i2c.phase = I2C_IDLE;
		cs_i2c.slave_sda_low = false;
		cs_i2c.ack_cycle = false;
		cs_i2c.prev_sda = master_sda;
		cs_i2c.prev_scl = master_scl;
		i2c_update_lines();
		return;
	}

	/* Rising SCL edge: sample incoming bit or master's ACK */
	if (!cs_i2c.prev_scl && master_scl && cs_i2c.phase != I2C_IDLE && cs_i2c.phase != I2C_WAIT_STOP) {
		if (cs_i2c.phase == I2C_RD_DATA) {
			if (cs_i2c.ack_cycle) {
				/* Master ACK (SDA low) = send next byte; NACK = stop */
				if (!master_sda && cs_i2c.data_bytes < 4) {
					cs_i2c.bit_idx = 0;
				} else {
					cs_i2c.phase = I2C_WAIT_STOP;
				}
			} else {
				cs_i2c.bit_idx++;
			}
		} else if (!cs_i2c.ack_cycle) {
			cs_i2c.cur_byte = (uint8_t)((cs_i2c.cur_byte << 1) | (master_sda ? 1u : 0u));
			cs_i2c.bit_idx++;
		}
	}

	/* Falling SCL edge: drive ACK or next read bit */
	if (cs_i2c.prev_scl && !master_scl && cs_i2c.phase != I2C_IDLE && cs_i2c.phase != I2C_WAIT_STOP) {
		if (cs_i2c.phase == I2C_RD_DATA) {
			if (cs_i2c.ack_cycle) {
				cs_i2c.ack_cycle = false;
				if (cs_i2c.phase == I2C_RD_DATA && cs_i2c.data_bytes < 4) {
					uint8_t b = (uint8_t)(cs_i2c.data_word >> (24u - 8u * cs_i2c.data_bytes));

					cs_i2c.slave_sda_low = ((b >> 7) & 1u) == 0;
				} else {
					cs_i2c.slave_sda_low = false;
				}
			} else if (cs_i2c.bit_idx == 8) {
				cs_i2c.data_bytes++;
				cs_i2c.ack_cycle = true;
				cs_i2c.slave_sda_low = false;   /* release SDA for master ACK/NACK */
			} else {
				uint8_t b = (uint8_t)(cs_i2c.data_word >> (24u - 8u * cs_i2c.data_bytes));

				cs_i2c.slave_sda_low = ((b >> (7u - cs_i2c.bit_idx)) & 1u) == 0;
			}
		} else if (cs_i2c.ack_cycle) {
			cs_i2c.ack_cycle = false;
			cs_i2c.slave_sda_low = false;
			cs_i2c.bit_idx = 0;
			cs_i2c.cur_byte = 0;
			if (!cs_i2c.tx_ack_bit) {
				cs_i2c.phase = I2C_WAIT_STOP;
			} else {
				cs_i2c.phase = cs_i2c.next_phase;
				if (cs_i2c.phase == I2C_RD_DATA) {
					uint8_t b = (uint8_t)(cs_i2c.data_word >> 24);

					cs_i2c.slave_sda_low = ((b >> 7) & 1u) == 0;
				}
			}
		} else if (cs_i2c.bit_idx == 8) {
			cs_i2c.tx_ack_bit = false;
			cs_i2c.next_phase = I2C_WAIT_STOP;
			if (cs_i2c.phase == I2C_ADDR) {
				uint8_t a7 = cs_i2c.cur_byte >> 1;
				bool is_rd = (cs_i2c.cur_byte & 1u) != 0;

				cs_i2c.active_chip = -1;
				for (int i = 0; i < 2; i++) {
					if (cs_i2c.chips[i].i2c_addr == a7 && chip_out_of_reset(&cs_i2c.chips[i])) {
						cs_i2c.active_chip = i;
						break;
					}
				}
				if (cs_i2c.active_chip >= 0) {
					cs_i2c.tx_ack_bit = true;
					if (is_rd) {
						cs_i2c.next_phase = I2C_RD_DATA;
						cs_i2c.data_word = chip_read_reg(&cs_i2c.chips[cs_i2c.active_chip], cs_i2c.reg_addr);
						cs_i2c.data_bytes = 0;
					} else {
						cs_i2c.next_phase = I2C_REG_ADDR;
						cs_i2c.reg_addr = 0;
						cs_i2c.addr_bytes = 0;
					}
				}
			} else if (cs_i2c.phase == I2C_REG_ADDR) {
				cs_i2c.reg_addr = (cs_i2c.reg_addr << 8) | cs_i2c.cur_byte;
				cs_i2c.addr_bytes++;
				cs_i2c.tx_ack_bit = true;
				cs_i2c.next_phase = (cs_i2c.addr_bytes == 4) ? I2C_WR_DATA : I2C_REG_ADDR;
				if (cs_i2c.addr_bytes == 4) {
					cs_i2c.data_word = 0;
					cs_i2c.data_bytes = 0;
				}
			} else if (cs_i2c.phase == I2C_WR_DATA) {
				cs_i2c.data_word = (cs_i2c.data_word << 8) | cs_i2c.cur_byte;
				cs_i2c.data_bytes++;
				cs_i2c.tx_ack_bit = true;
				cs_i2c.next_phase = (cs_i2c.data_bytes == 4) ? I2C_WAIT_STOP : I2C_WR_DATA;
				if (cs_i2c.data_bytes == 4) {
					chip_handle_write(&cs_i2c.chips[cs_i2c.active_chip], cs_i2c.reg_addr, cs_i2c.data_word);
				}
			}
			cs_i2c.ack_cycle = true;
			cs_i2c.slave_sda_low = cs_i2c.tx_ack_bit;
		}
	}

	cs_i2c.prev_sda = master_sda;
	cs_i2c.prev_scl = master_scl;
	i2c_update_lines();
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	i2c_update_lines();
	return tlmm_model_rd(address);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	tlmm_model_wr(address, value);
}

/* ---- Include real driver modules under test ------------------------------------------------ */

#pragma GCC diagnostic ignored "-Wformat"
#include "board/board.c"
#include "board/speaker_cs35l43.c"

#define say spf_driver_say
#include "board/sound_spf.c"
#undef say

static int failures;
#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		fprintf(stderr, __VA_ARGS__); \
		fprintf(stderr, "\n"); \
	} \
} while (0)

static void
init_chip_live_defaults(struct cs_chip_model *c, uint8_t addr, unsigned rst_pin,
    uint32_t frame1, uint32_t frame5)
{
	memset(c, 0, sizeof(*c));
	c->i2c_addr = addr;
	c->reset_pin = rst_pin;
	c->last_vol_eighths = 1;
	chip_set_reg(c, CS35L43_DEVID, CS35L43_DEVID_EXPECTED);
	chip_set_reg(c, CS35L43_REVID, CS35L43_REVID_B1);
	chip_set_reg(c, CS35L43_FABID, CS35L43_FABID_EXPECTED);
	chip_set_reg(c, CS35L43_PWR_CTRL1, 0x00000000u);
	chip_set_reg(c, CS35L43_PWR_CTRL2, CS35L43_PWR_CTRL2_IDLE);
	chip_set_reg(c, CS35L43_PWR_CTRL3, CS35L43_PWR_CTRL3_LIVE);
	chip_set_reg(c, CS35L43_PLL_CLK_CTRL, CS35L43_PLL_3072KHZ);
	chip_set_reg(c, CS35L43_REFCLK_INPUT, CS35L43_REFCLK_LIVE);
	chip_set_reg(c, CS35L43_GLOBAL_SAMPLE_RATE, CS35L43_GSR_48KHZ);
	chip_set_reg(c, CS35L43_BSTCVRT_VCTRL1, CS35L43_BST_VCTRL1_LIVE);
	chip_set_reg(c, CS35L43_BSTCVRT_PEAK_CUR, CS35L43_BST_IPK_4000MA);
	chip_set_reg(c, CS35L43_ASP_ENABLES1, 0x00000000u);
	chip_set_reg(c, CS35L43_ASP_CONTROL1, CS35L43_ASP_CTRL1_LIVE);
	chip_set_reg(c, CS35L43_ASP_CONTROL2, CS35L43_ASP_CTRL2_32B_TDM);
	chip_set_reg(c, CS35L43_ASP_CONTROL3, CS35L43_ASP_CTRL3_HIZ);
	chip_set_reg(c, CS35L43_ASP_FRAME_CONTROL1, frame1);
	chip_set_reg(c, CS35L43_ASP_FRAME_CONTROL5, frame5);
	chip_set_reg(c, CS35L43_ASP_DATA_CONTROL1, CS35L43_ASP_DATA_32B);
	chip_set_reg(c, CS35L43_ASP_DATA_CONTROL5, CS35L43_ASP_DATA_32B);
	chip_set_reg(c, CS35L43_DACPCM1_INPUT, CS35L43_DAC_SRC_NONE);
	chip_set_reg(c, CS35L43_AMP_DIG_VOL_CTRL, CS35L43_VOL_FLAGS);
	chip_set_reg(c, CS35L43_AMP_GAIN_CTRL, CS35L43_AMP_GAIN_LIVE);
	chip_set_reg(c, CS35L43_VPBR_CFG, CS35L43_VPBR_CFG_LIVE);
	chip_set_reg(c, CS35L43_VPBR_EN, CS35L43_VPBR_EN_ON);
	chip_set_reg(c, CS35L43_IRQ1_STATUS1, 0x40008000u);
}

static void
setup_pudding_phone(bool amps_awake)
{
	board = "pudding";
	fake_delay_divisor = 50;
	memset(&model, 0, sizeof(model));
	memset(&cs_i2c, 0, sizeof(cs_i2c));
	tlmm = 0;
	leaving = false;
	powering_down = false;
	broken = false;
	rcv_saved = false;
	cs_amps[0].reset_saved = cs_amps[1].reset_saved = false;
	cs_amps[0].prepared = cs_amps[1].prepared = false;
	cs_amps[0].started = cs_amps[1].started = false;
	cs_amps[0].down_pending = cs_amps[1].down_pending = false;

	tlmm_model_at(hakios_board()->pins.tlmm);
	model.after_write = i2c_pins_changed;
	model.cfg[CS_PIN_SDA] = CS_AS_FOUND;
	model.cfg[CS_PIN_SCL] = CS_AS_FOUND;
	model.input[CS_PIN_SDA] = true;
	model.input[CS_PIN_SCL] = true;
	model.input[CS_PIN_RST_B] = amps_awake;
	model.input[CS_PIN_RST_T] = amps_awake;
	cs_i2c.prev_sda = true;
	cs_i2c.prev_scl = true;

	init_chip_live_defaults(&cs_i2c.chips[0], 0x40u, CS_PIN_RST_B,
	    CS35L43_ASP_B_FRAME_CTRL1, CS35L43_ASP_B_FRAME_CTRL5);
	init_chip_live_defaults(&cs_i2c.chips[1], 0x42u, CS_PIN_RST_T,
	    CS35L43_ASP_T_FRAME_CTRL1, CS35L43_ASP_T_FRAME_CTRL5);
}

/* ---- Scenarios ----------------------------------------------------------------------------- */

static void
sc_probe1_ro(void)
{
	setup_pudding_phone(true);
	boot_args = "speaker_probe=1";
	hakios_speaker_cs35l43_init();
	for (int i = 0; i < 400 && strstr(log_text, "probe=1 (read-only) complete") == NULL; i++) {
		usleep(5000);
	}
	CHECK(strstr(log_text, "probe=1 (read-only) complete: B=ok T=ok") != NULL, "log: %s", log_text);
	CHECK(cs_i2c.chips[0].writes == 0 && cs_i2c.chips[1].writes == 0,
	    "probe=1 must not write amps (%u, %u)", cs_i2c.chips[0].writes, cs_i2c.chips[1].writes);
	CHECK(cs_i2c.driven_high == 0, "I2C lines must stay open-drain (driven_high=%u)", cs_i2c.driven_high);
	CHECK(model.cfg[CS_PIN_SDA] == CS_AS_FOUND && model.cfg[CS_PIN_SCL] == CS_AS_FOUND, "I2C pins restored");
	CHECK(model.cfg[CS_PIN_RST_B] == 0 && model.cfg[CS_PIN_RST_T] == 0, "probe=1 must not touch reset GPIOs");
}

static void
sc_probe2_reset_dump(void)
{
	setup_pudding_phone(false);
	boot_args = "speaker_probe=2";
	hakios_speaker_cs35l43_init();
	for (int i = 0; i < 200 && strstr(log_text, "probe=2 complete") == NULL; i++) {
		usleep(5000);
	}
	CHECK(strstr(log_text, "probe=2 complete: B=CS35L43 T=CS35L43") != NULL, "log: %s", log_text);
	CHECK(cs_i2c.chips[0].global_en_writes == 0 && cs_i2c.chips[1].global_en_writes == 0,
	    "probe=2 must never set GLOBAL_EN");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_AMP_DIG_VOL_CTRL) == CS35L43_VOL_MUTE_REG, "B muted after probe=2");
	CHECK(chip_read_reg(&cs_i2c.chips[1], CS35L43_AMP_DIG_VOL_CTRL) == CS35L43_VOL_MUTE_REG, "T muted after probe=2");
	CHECK(model.cfg[CS_PIN_RST_B] == 0 && model.cfg[CS_PIN_RST_T] == 0, "reset GPIOs restored after probe=2");
	CHECK(cs_i2c.driven_high == 0, "open-drain I2C invariant violated");
}

static void
sc_playback_lifecycle_safety(void)
{
	setup_pudding_phone(false);

	/* Digital volume encoder unit checks: never positive gain */
	CHECK(cs35l43_encode_dig_vol(0) == 0x00008004u, "0 dB = %#x", cs35l43_encode_dig_vol(0));
	CHECK(cs35l43_encode_dig_vol(240) == 0x0000b884u, "-30 dB = %#x", cs35l43_encode_dig_vol(240));
	CHECK(cs35l43_encode_dig_vol(816) == 0x0000a004u, "mute = %#x", cs35l43_encode_dig_vol(816));
	CHECK(cs35l43_encode_dig_vol(9999) == 0x0000a004u, "clamp mute = %#x", cs35l43_encode_dig_vol(9999));

	CHECK(hakios_speaker_cs35l43_prepare(), "prepare failed");
	CHECK((model.cfg[CS_PIN_RCV] & (1u << 9)) != 0 && (model.io[CS_PIN_RCV] & 2u) == 0,
	    "RCV switch GPIO 174 must be driven LOW for speaker mode");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_PWR_CTRL1) == 0 &&
	      chip_read_reg(&cs_i2c.chips[1], CS35L43_PWR_CTRL1) == 0, "GLOBAL_EN must stay 0 after prepare");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_ASP_FRAME_CONTROL1) == 1u &&
	      chip_read_reg(&cs_i2c.chips[1], CS35L43_ASP_FRAME_CONTROL1) == 0u, "B/T TDM slots match live dump");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_VPBR_EN) == 1u &&
	      chip_read_reg(&cs_i2c.chips[1], CS35L43_VPBR_EN) == 1u, "VPBR enabled on both amps");

	CHECK(hakios_speaker_cs35l43_start(), "start failed");
	CHECK(cs_i2c.chips[0].vpbr_seen_before_en && cs_i2c.chips[1].vpbr_seen_before_en,
	    "VPBR must be programmed BEFORE GLOBAL_EN");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_AMP_DIG_VOL_CTRL) == CS35L43_VOL_MUTE_REG,
	    "amp must start muted before fade");

	/* Fade up smoothly to default -30 dB (240 eighths) */
	CHECK(hakios_speaker_cs35l43_volume(CS35L43_VOL_DEFAULT_BELOW, 0), "volume(-30 dB) failed");
	CHECK(chip_read_reg(&cs_i2c.chips[0], CS35L43_AMP_DIG_VOL_CTRL) == cs35l43_encode_dig_vol(240), "B at -30 dB");
	CHECK(chip_read_reg(&cs_i2c.chips[1], CS35L43_AMP_DIG_VOL_CTRL) == cs35l43_encode_dig_vol(240), "T at -30 dB");
	CHECK(cs_i2c.chips[0].max_vol_step <= 48 && cs_i2c.chips[1].max_vol_step <= 48,
	    "volume step exceeded 6 dB (%d, %d)", cs_i2c.chips[0].max_vol_step, cs_i2c.chips[1].max_vol_step);
	CHECK(!cs_i2c.chips[0].saw_positive_gain && !cs_i2c.chips[1].saw_positive_gain, "positive gain forbidden");
	CHECK(hakios_speaker_cs35l43_healthy(), "healthy check failed");

	hakios_speaker_cs35l43_stop();
	CHECK((chip_read_reg(&cs_i2c.chips[0], CS35L43_PWR_CTRL1) & 1u) == 0 &&
	      (chip_read_reg(&cs_i2c.chips[1], CS35L43_PWR_CTRL1) & 1u) == 0, "GLOBAL_EN cleared on stop");
	CHECK(cs_i2c.driven_high == 0, "open-drain I2C invariant violated");
}

static void
sc_fault_emergency_shutdown(void)
{
	setup_pudding_phone(false);
	CHECK(hakios_speaker_cs35l43_prepare() && hakios_speaker_cs35l43_start(), "bringup failed");
	CHECK(hakios_speaker_cs35l43_volume(240, 0), "fade failed");

	/* Inject AMP_SHORT_ERR fault into Top amp (0x42) */
	chip_set_reg(&cs_i2c.chips[1], CS35L43_IRQ1_STATUS1, 0x40008000u | CS35L43_IRQ1_AMP_SHORT_ERR);
	CHECK(!hakios_speaker_cs35l43_healthy(), "healthy() must detect AMP_SHORT_ERR");
	CHECK((chip_read_reg(&cs_i2c.chips[0], CS35L43_PWR_CTRL1) & 1u) == 0 &&
	      (chip_read_reg(&cs_i2c.chips[1], CS35L43_PWR_CTRL1) & 1u) == 0, "both amps forced GLOBAL_EN=0");
	CHECK((model.io[CS_PIN_RST_B] & 2u) == 0 && (model.io[CS_PIN_RST_T] & 2u) == 0,
	    "both reset GPIOs forced LOW on fault");
	CHECK(!hakios_speaker_cs35l43_volume(240, 0), "volume change must fail while broken");
}

static void
sc_readback_mismatch_shutdown(void)
{
	setup_pudding_phone(false);
	cs_i2c.chips[0].deaf_reg = CS35L43_VPBR_EN;
	chip_set_reg(&cs_i2c.chips[0], CS35L43_VPBR_EN, 0);

	CHECK(!hakios_speaker_cs35l43_prepare(), "prepare must fail on VPBR_EN readback mismatch");
	CHECK(cs_i2c.chips[0].global_en_writes == 0 && cs_i2c.chips[1].global_en_writes == 0,
	    "GLOBAL_EN must never be written after mismatch");
	CHECK((model.io[CS_PIN_RST_B] & 2u) == 0 && (model.io[CS_PIN_RST_T] & 2u) == 0,
	    "resets forced LOW on mismatch");
}

static void
sc_quiesce_unwedge(void)
{
	setup_pudding_phone(false);
	CHECK(hakios_speaker_cs35l43_prepare() && hakios_speaker_cs35l43_start(), "bringup failed");
	CHECK(hakios_speaker_cs35l43_volume(240, 0), "fade failed");

	/* Simulate amp holding SDA low mid-byte when panic hits */
	cs_i2c.wedged_sda = true;
	cs_i2c.wedge_clocks_left = 5;
	hakios_speaker_cs35l43_quiesce();

	CHECK(!cs_i2c.wedged_sda, "quiesce must unwedge stuck SDA line");
	CHECK((chip_read_reg(&cs_i2c.chips[0], CS35L43_PWR_CTRL1) & 1u) == 0 &&
	      (chip_read_reg(&cs_i2c.chips[1], CS35L43_PWR_CTRL1) & 1u) == 0, "GLOBAL_EN=0 after quiesce");
	CHECK((model.io[CS_PIN_RST_B] & 2u) == 0 && (model.io[CS_PIN_RST_T] & 2u) == 0,
	    "reset GPIOs 10 & 54 driven LOW on quiesce");
}

static void
sc_gpr_packet_encoding(void)
{
	/* 1. Verify 24-byte GPR wire header bitfield layout word-for-word */
	struct hakios_gpr_hdr hdr;
	uint32_t words[6];

	hakios_gpr_hdr_init(&hdr, HAKIOS_GPR_PORT_PB_CTRL, GPR_APM_MODULE_IID, 0x12345678u,
	    APM_CMD_GRAPH_OPEN, 400u);
	memcpy(words, &hdr, sizeof(words));
	CHECK(sizeof(hdr) == 24u, "hdr size %zu", sizeof(hdr));
	CHECK((words[0] & 0xfu) == 0u, "version != 0");
	CHECK(((words[0] >> 4) & 0xfu) == 6u, "hdr_size words != 6");
	CHECK(((words[0] >> 8) & 0xffffffu) == 424u, "pkt_size %u != 424", (words[0] >> 8) & 0xffffffu);
	CHECK((words[1] & 0xffu) == GPR_DOMAIN_ID_ADSP, "dest_domain != ADSP(2)");
	CHECK(((words[1] >> 8) & 0xffu) == GPR_DOMAIN_ID_APPS, "src_domain != APPS(3)");
	CHECK((words[1] >> 16) == 0u, "reserved != 0");
	CHECK(words[2] == HAKIOS_GPR_PORT_PB_CTRL, "src_port mismatch");
	CHECK(words[3] == GPR_APM_MODULE_IID, "dest_port mismatch");
	CHECK(words[4] == 0x12345678u, "token mismatch");
	CHECK(words[5] == APM_CMD_GRAPH_OPEN, "opcode mismatch");
	CHECK(strcmp(hakios_ar_status_name(0), "AR_EOK") == 0, "status 0 name");

	/* 2. Verify SM8850 SMMU audio IOVA avoids CNSS reserved region [0x0, 0x18000000) */
	CHECK(SPF_AUDIO_IOVA_BASE >= 0x18000000ull, "IOVA collides with audio_cnss_resv_region");
	{
		uint64_t sid_bits = (uint64_t)(0x1001u & 0xfu) << 32;
		uint64_t dsp_addr = SPF_AUDIO_IOVA_BASE | sid_bits;

		CHECK(dsp_addr == 0x0000000120000000ull, "DSP addr %#llx", (unsigned long long)dsp_addr);
	}

	/* 3. Walk APM_CMD_GRAPH_OPEN TLV built by sound_spf.c */
	uint8_t pkt[1024];
	uint32_t len = spf_build_playback_graph_open(pkt, sizeof(pkt), MODULE_ID_MFC, MODULE_ID_TDM_SINK);

	CHECK(len > sizeof(struct apm_cmd_header) && len <= HAKIOS_GPR_MAX_PAYLOAD, "graph open len=%u", len);
	struct apm_cmd_header cmd;

	memcpy(&cmd, pkt, sizeof(cmd));
	CHECK(cmd.payload_address_lsw == 0 && cmd.payload_address_msw == 0 && cmd.mem_map_handle == 0, "in-band cmd hdr");
	CHECK(cmd.payload_size == len - sizeof(cmd), "payload_size %u vs %zu", cmd.payload_size, len - sizeof(cmd));

	uint32_t off = (uint32_t)sizeof(cmd);
	uint32_t seen_params[5] = { 0 };
	unsigned param_count = 0;

	while (off < len) {
		struct apm_module_param_data mp;

		CHECK(off + sizeof(mp) <= len, "truncated param at %u", off);
		memcpy(&mp, pkt + off, sizeof(mp));
		CHECK(mp.module_instance_id == GPR_APM_MODULE_IID, "param miid %#x", mp.module_instance_id);
		if (param_count < 5) {
			seen_params[param_count] = mp.param_id;
		}
		param_count++;
		off += (uint32_t)sizeof(mp) + spf_align8(mp.param_size);
		CHECK((off & 7u) == 0, "param end %u not 8-byte aligned", off);
	}
	CHECK(off == len && param_count == 5, "walked %u/%u bytes, %u params", off, len, param_count);
	CHECK(seen_params[0] == APM_PARAM_ID_SUB_GRAPH_CONFIG &&
	      seen_params[1] == APM_PARAM_ID_CONTAINER_CONFIG &&
	      seen_params[2] == APM_PARAM_ID_MODULE_LIST &&
	      seen_params[3] == APM_PARAM_ID_MODULE_PROP &&
	      seen_params[4] == APM_PARAM_ID_MODULE_CONN, "unexpected APM param order");

	/* Overflow protection check */
	CHECK(spf_build_playback_graph_open(pkt, 64, MODULE_ID_MFC, MODULE_ID_TDM_SINK) == 0,
	    "tiny buffer must fail cleanly with 0");

	/* 4. Verify APM_CMD_GRAPH_PREPARE/START subgraph list encoding */
	uint32_t sgs[2] = { SPF_SG_PB_STREAM, SPF_SG_PB_DEV };
	uint32_t sg_len = spf_build_sg_list_cmd(pkt, sizeof(pkt), sgs, 2);

	CHECK(sg_len == 16u + 16u + 16u, "sg_list len=%u (expect 48)", sg_len);

	/* 5. Verify PRM (with 16B apm_cmd_header), ACDB module/param IDs, and Data buffer struct wire sizes */
	CHECK(sizeof(struct prm_cmd_hw_core_req) == 36u, "prm_cmd_hw_core_req size %zu", sizeof(struct prm_cmd_hw_core_req));
	CHECK(sizeof(struct prm_cmd_hw_clk_req) == 52u, "prm_cmd_hw_clk_req size %zu", sizeof(struct prm_cmd_hw_clk_req));
	CHECK(sizeof(struct prm_cmd_hw_clk_rel_req) == 40u, "prm_cmd_hw_clk_rel_req size %zu", sizeof(struct prm_cmd_hw_clk_rel_req));
	CHECK(offsetof(struct prm_cmd_hw_core_req, param_data) == 16u, "prm core param_data offset");
	CHECK(offsetof(struct prm_cmd_hw_clk_req, param_data) == 16u, "prm clk param_data offset");
	CHECK(offsetof(struct prm_cmd_hw_clk_rel_req, param_data) == 16u, "prm clk_rel param_data offset");
	CHECK(PARAM_ID_RSC_HW_CORE == 0x08001032u, "PARAM_ID_RSC_HW_CORE");
	CHECK(MODULE_ID_TDM_SINK == 0x0700100Eu, "MODULE_ID_TDM_SINK");
	CHECK(PARAM_ID_TDM_INTF_CFG == 0x0800101Bu, "PARAM_ID_TDM_INTF_CFG");
	CHECK(PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT == 0x08001024u, "PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT");
	CHECK(APM_SUB_GRAPH_SID_AUDIO_RECORD == 2u, "AUDIO_RECORD SID");
	CHECK(sizeof(struct param_id_mfc_media_format_2ch) == 12u, "mfc_media_format_2ch size");
	CHECK(sizeof(struct payload_pcm_output_format_cfg) == 20u, "pcm_output_format_cfg size");
	CHECK(sizeof(struct data_cmd_wr_sh_mem_ep_data_buffer_v2) == 44u, "wr_v2 size");
	CHECK(sizeof(struct data_cmd_rd_sh_mem_ep_data_buffer_v2) == 32u, "rd_v2 size");

	/* 6. Verify live Xiaomi 17 PRM_CMD_RSP_REQUEST_HW_RSC { param_id=0x08001032, status=0 } parsing */
	{
		uint32_t ok_words[2] = { PARAM_ID_RSC_HW_CORE, 0u };
		uint32_t err_words[2] = { PARAM_ID_RSC_HW_CORE, 2u };

		memset(&mock_gpr_reply, 0, sizeof(mock_gpr_reply));
		mock_gpr_reply.hdr.opcode = PRM_CMD_RSP_REQUEST_HW_RSC;
		mock_gpr_reply.payload_len = 8u;
		memcpy(mock_gpr_reply.payload, ok_words, sizeof(ok_words));
		mock_gpr_call_rc = 0;
		CHECK(spf_prm_core(true), "PRM_CMD_RSP {0x08001032, 0} must succeed");

		memcpy(mock_gpr_reply.payload, err_words, sizeof(err_words));
		CHECK(!spf_prm_core(true), "PRM_CMD_RSP {0x08001032, 2} must fail");
		mock_gpr_call_rc = -1;
	}
}

static const struct {
	const char *name;
	void (*fn)(void);
} scenarios[] = {
	{ "probe1_ro",                 sc_probe1_ro },
	{ "probe2_reset_dump",         sc_probe2_reset_dump },
	{ "playback_lifecycle_safety", sc_playback_lifecycle_safety },
	{ "fault_emergency_shutdown",  sc_fault_emergency_shutdown },
	{ "readback_mismatch_shutdown", sc_readback_mismatch_shutdown },
	{ "quiesce_unwedge",           sc_quiesce_unwedge },
	{ "gpr_packet_encoding",       sc_gpr_packet_encoding },
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].fn();
			if (failures == 0) {
				printf("cs35l43_spf_test %s: ok\n", scenarios[i].name);
			}
			return failures == 0 ? 0 : 1;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
