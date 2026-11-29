/*
 * Qualcomm Bluetooth on a QUP GENI UART: power, the UART, H4 identification and, a level further, the controller
 * handed to Darwin (board/bt_host.c: bluetoothd's service, nodes, Skywalk channel and kernel control), H4
 * packets either way through the UART. Before it is handed over it is given the firmware bluetooth { } names, the
 * phone's own patch and configuration (board/bt_qca.h); without them it runs what its ROM has.
 * Wiring and resource names come from bluetooth { } and the SoC file. Register layouts and HCI
 * framing: Linux drivers/tty/serial/qcom_geni_serial.c, drivers/soc/qcom/qcom-geni-se.c,
 * drivers/pinctrl/qcom/pinctrl-spmi-gpio.c and drivers/bluetooth/btqca.{c,h}.
 * Inspect before powering; refuse a non-UART SE, a busy engine, or an unsupported PMIC arbiter.
 */
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/board/bt.h>
#include <sys/board/input.h>
#include <sys/errno.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "time.h"
#include "log.h"
#include "cmd_db.h"
#include "spmi.h"
#include "ipc.h"
#include "bt_hci.h"
#include "bt_qca.h"

extern lck_mtx_t hakios_aop_mailbox_lock;

static vm_offset_t se, gcc, tlmm, wrapper, db, rsc_base, enable_read, enable_write, aoss_base, ipcc_base;
static bool returning, enable_changed, uart_changed, pins_changed, rcg_changed;
static uint32_t added_votes, rail[8], rf_clock, saved_rcg[5], saved_pins[5];
static uint32_t se_clk_hz = 7372800, aoss_our_box;
static unsigned rails_added, dfs_level;
static uint8_t enable_vin, enable_pull, active_qca_baud;
static uint16_t bt_board_id;
static bool rf_added;
#define W (&hakios_board()->bluetooth)
#define HAKIOS_TLMM tlmm
#include "tlmm.h"

/* RPMh's shared polling helper must spin, never sleep, when the other cores have been stopped. */
static void
bt_wait_us(uint32_t us)
{
	if (returning) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}
#define sleep_us bt_wait_us
#include "rpmh.h"
#undef sleep_us

#define SE(r) (se + (r))
#define RCG(r) (gcc + W->clock_source + (r))
#define VOTE (gcc + W->vote_register)
#define START (1u << 27)
#define M_DONE 1u
#define M_ERRORS 0x3300002eu  /* command failure, overrun, illegal command, command abort */
#define M_CANCELLED (1u << 4)
#define M_ABORTED (1u << 5)
#define S_ERRORS 0x3300002eu

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const char *problem;

	if (!returning) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc_base, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (!returning) {
		hakios_rpmh_unlock();
	}
	if (problem) {
		hakios_say("bt-uart: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static bool
pmic_write(uint8_t reg, uint8_t value)
{
	const char *problem;

	if (!returning) {
		hakios_spmi_lock();
	}
	problem = hakios_spmi_write(enable_write, reg, value);
	if (!returning) {
		hakios_spmi_unlock();
	}
	if (problem) {
		hakios_say("bt-uart: enable GPIO write %#x: %s\n", reg, problem);
	}
	return problem == NULL;
}

/* Every resource is resolved and type-checked before the first regulator vote. */
static bool
resources(void)
{
	const struct cmd_db_header *header = (const struct cmd_db_header *)db;

	if (!hakios_cmd_db_valid(header)) {
		hakios_say("bt-uart: invalid command database\n");
		return false;
	}
	for (unsigned i = 0; i <= W->supply_count; i++) {
		const char *name = i == W->supply_count ? W->rf_clock : W->supplies[i];
		uint32_t address = hakios_cmd_db_address(header, hakios_board()->rpmh.cmd_db_size, name);

		hakios_say("bt-uart: resource %s at %#x\n", name, address);
		if (!address || ((address >> 16) & 15) != 4) {
			hakios_say("bt-uart: resource is not VRM; stopping\n");
			return false;
		}
		if (i == W->supply_count) {
			rf_clock = address;
		} else {
			rail[i] = address;
		}
	}
	return true;
}

/* The engine's three clocks running (the halt registers bluetooth { } names: bit 31 is set while a clock is off) */
static bool
engine_clocked(void)
{
	for (unsigned i = 0; i < 3; i++) {
		if (rd(gcc + W->clocks[i]) & (1u << 31)) {
			return false;
		}
	}
	return true;
}

static bool engine_looked_at;

/* The engine's own registers, read only while it is clocked (a read of a block whose clock is off can hang the bus):
 * a UART's, at rest */
static bool
engine_ready(void)
{
	uint32_t revision = rd(SE(0x68));

	engine_looked_at = true;
	hakios_say("bt-uart: GENI_FW_REVISION_RO %#x (protocol %u), QUP HW version %#x\n",
	    revision, (revision >> 8) & 0xff, rd(wrapper + 4));
	if (W->enable_spmi_bus != 0) {
		hakios_say("bt-uart: initial SE_UART_IO_MACRO_CTRL %#x, GPLL0 %#x %#x %#x %#x vote %#x\n",
		    rd(SE(0x240)), rd(gcc + 0x00), rd(gcc + 0x04), rd(gcc + 0x08), rd(gcc + 0x10), rd(gcc + 0x52020));
	}
	if (((revision >> 8) & 0xff) != 2) {
		hakios_say("bt-uart: SE protocol is not UART (2); stopping\n");
		return false;
	}
	if ((rd(SE(0x40)) & 0x1001) || (rd(SE(0x64)) & 1) || (rd(SE(0x800)) & 0xfffffff)) {
		hakios_say("bt-uart: SE busy, TX FIFO not empty or FIFO interface disabled; stopping\n");
		return false;
	}
	return true;
}

static bool
inspect(void)
{
	struct hakios_spmi arb = { 0 };         /* (all of it set by hakios_spmi_map; a compiler that cannot see so is told) */
	bool mapped = W->enable_spmi_bus != 0 ? hakios_spmi_map_bus(&arb, W->enable_spmi_bus) : hakios_spmi_map(&arb);
	static const uint8_t regs[] = { 0x05, 0x40, 0x41, 0x42, 0x44, 0x45, 0x46 };
	uint32_t dfsr = rd(RCG(0x14));

	hakios_say("bt-uart: GCC votes %#x, halt %#x %#x %#x; RCG cmd %#x cfg %#x dfsr %#x\n", rd(VOTE),
	    rd(gcc + W->clocks[0]), rd(gcc + W->clocks[1]), rd(gcc + W->clocks[2]), rd(RCG(0)), rd(RCG(4)), dfsr);
	if (dfsr & 1u) {
		for (unsigned lvl = 0; lvl < 8; lvl++) {
			hakios_say("bt-uart: DFS[%u]: cfg %#x m %#x ~n_m %#x\n", lvl,
			    rd(RCG(0x1c + 4 * lvl)), rd(RCG(0x3c + 4 * lvl)) & 0xffffu, rd(RCG(0x5c + 4 * lvl)) & 0xffffu);
		}
	}
	for (unsigned i = 0; i < 5; i++) {
		unsigned pin = i == 4 ? W->sw_ctrl : W->uart_pins[i];

		saved_pins[i] = rd(GPIO_CFG(pin));
		hakios_say("bt-uart: gpio%u cfg %#x level %u\n", pin, saved_pins[i], gpio_get(pin));
	}
	if (!engine_clocked()) {
		hakios_say("bt-uart: the serial engine's clocks are off: its registers are read once they are on, not before\n");
	} else if (!engine_ready()) {
		return false;
	}
	if (!mapped) {
		hakios_say("bt-uart: unsupported SPMI arbiter version %#x (bus %u); stopping\n", arb.version, W->enable_spmi_bus);
		return false;
	}
	for (unsigned n = 0; n < arb.channels; n++) {
		if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, n)) == W->enable_ppid &&
		    hakios_spmi_channel_owner(&arb, n) == arb.system) {
			enable_read = hakios_spmi_observer(&arb, n);
			enable_write = hakios_spmi_map_write(&arb, n);
			break;
		}
	}
	if (!enable_read || !enable_write) {
		hakios_say("bt-uart: no owned enable GPIO channel for PPID %#x (bus %u)\n", W->enable_ppid, W->enable_spmi_bus);
		return false;
	}
	for (unsigned i = 0; i < sizeof(regs); i++) {
		uint8_t value = 0;
		const char *problem;

		hakios_spmi_lock();
		problem = hakios_spmi_read(enable_read, regs[i], &value, 1);
		hakios_spmi_unlock();
		if (problem) {
			hakios_say("bt-uart: enable GPIO read: %s\n", problem);
			return false;
		}
		hakios_say("bt-uart: enable GPIO reg %#x = %#x\n", regs[i], value);
		if (regs[i] == 0x41) {
			enable_vin = value;
		} else if (regs[i] == 0x42) {
			enable_pull = value;
		}
		/* Linux pinctrl-spmi-gpio: LV/MV GPIO subtypes 0x10..0x13. */
		if (i == 0 && (value < 0x10 || value > 0x13)) {
			hakios_say("bt-uart: enable GPIO is not LV/MV; stopping\n");
			return false;
		}
	}
	return resources();
}

/*
 * Send WCN786x/Ganges qcom,pdc_init_table (S2J1 wlan_pdc) messages to AOP over QMP before BT_EN,
 * matching Android btpower.ko (phone.dts wcn786x qcom,pdc_init_table). Optional and non-fatal.
 */
static bool
qmp_wait(uint32_t offset, uint32_t value, unsigned ms)
{
	uint64_t end = now_us() + ms * 1000ull;

	while (now_us() < end) {
		if (rd(aoss_base + offset) == value) {
			return true;
		}
		sleep_us(100);
	}
	return rd(aoss_base + offset) == value;
}

static bool
qmp_open_locked(void)
{
	uint32_t box, size;

	if (rd(aoss_base + QMP_MAGIC) != QMP_MAGIC_VALUE || rd(aoss_base + QMP_VERSION) != 1) {
		hakios_say("bt-uart: AOP QMP magic/version mismatch (%#x, %#x)\n",
		    rd(aoss_base + QMP_MAGIC), rd(aoss_base + QMP_VERSION));
		return false;
	}
	box = rd(aoss_base + QMP_OUR_BOX);
	size = rd(aoss_base + QMP_OUR_BOX_SIZE);
	if (!qmp_box_usable(box, size, 0x400)) {
		hakios_say("bt-uart: AOP QMP box unusable (%#x, %#x)\n", box, size);
		return false;
	}
	if (rd(aoss_base + QMP_OUR_LINK) == QMP_UP && rd(aoss_base + QMP_OUR_LINK_ACK) == QMP_UP &&
	    rd(aoss_base + QMP_OUR_CHANNEL) == QMP_UP && rd(aoss_base + QMP_THEIR_CHANNEL) == QMP_UP &&
	    rd(aoss_base + QMP_OUR_CHANNEL_ACK) == QMP_UP) {
		aoss_our_box = box;
		return true;
	}
	wr(aoss_base + QMP_THEIR_LINK_ACK, rd(aoss_base + QMP_THEIR_LINK));
	wr(aoss_base + QMP_OUR_LINK, QMP_UP);
	wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
	if (!qmp_wait(QMP_OUR_LINK_ACK, QMP_UP, 500)) {
		wr(aoss_base + QMP_OUR_LINK, QMP_DOWN);
		wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
		hakios_say("bt-uart: AOP QMP link ack timed out\n");
		return false;
	}
	wr(aoss_base + QMP_OUR_CHANNEL, QMP_UP);
	wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
	if (!qmp_wait(QMP_THEIR_CHANNEL, QMP_UP, 500)) {
		wr(aoss_base + QMP_OUR_CHANNEL, QMP_DOWN);
		wr(aoss_base + QMP_OUR_LINK, QMP_DOWN);
		wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
		hakios_say("bt-uart: AOP QMP peer channel timed out\n");
		return false;
	}
	wr(aoss_base + QMP_THEIR_CHANNEL_ACK, QMP_UP);
	wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
	if (!qmp_wait(QMP_OUR_CHANNEL_ACK, QMP_UP, 500)) {
		wr(aoss_base + QMP_OUR_CHANNEL, QMP_DOWN);
		wr(aoss_base + QMP_OUR_LINK, QMP_DOWN);
		wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
		hakios_say("bt-uart: AOP QMP channel ack timed out\n");
		return false;
	}
	aoss_our_box = box;
	return true;
}

static bool
qmp_send_msg(const char *text)
{
	uint32_t words[QMP_MESSAGE / 4] = { 0 };
	bool ok = false;

	lck_mtx_lock(&hakios_aop_mailbox_lock);
	if (aoss_our_box == 0 && !qmp_open_locked()) {
		goto out;
	}
	if (rd(aoss_base + aoss_our_box) != 0) {
		hakios_say("bt-uart: AOP QMP mailbox busy (%u)\n", rd(aoss_base + aoss_our_box));
		goto out;
	}
	strlcpy((char *)words, text, sizeof(words));
	for (unsigned i = 0; i < QMP_MESSAGE / 4; i++) {
		wr(aoss_base + aoss_our_box + 4 + 4 * i, words[i]);
	}
	wr(aoss_base + aoss_our_box, QMP_MESSAGE);
	(void)rd(aoss_base + aoss_our_box);
	wr(ipcc_base + IPCC_SEND, IPCC_AOP << 16 | 0);
	if (!qmp_wait(aoss_our_box, 0, 500)) {
		wr(aoss_base + aoss_our_box, 0);
		hakios_say("bt-uart: AOP QMP timed out on \"%s\"\n", text);
		goto out;
	}
	ok = true;
out:
	lck_mtx_unlock(&hakios_aop_mailbox_lock);
	return ok;
}

static void
bt_pdc_qmp_init(void)
{
	static const char *const pdc_msgs[] = {
		"{class: wlan_pdc, ss: rf, res: S2J1.m, enable: 1}",
		"{class: wlan_pdc, ss: rf, res: S2J1.v, enable: 1}",
		"{class: wlan_pdc, ss: rf, res: S2J1.v, upval: 876}",
		"{class: wlan_pdc, ss: rf, res: S2J1.v, dwnval: 876}",
	};
	unsigned sent = 0;

	if (!aoss_base || !ipcc_base) {
		return;
	}
	for (unsigned i = 0; i < sizeof(pdc_msgs) / sizeof(pdc_msgs[0]); i++) {
		if (!qmp_send_msg(pdc_msgs[i])) {
			break;
		}
		sent++;
	}
	hakios_say("bt-uart: AOP QMP wlan_pdc init: %u/%u messages taken\n", sent,
	    (unsigned)(sizeof(pdc_msgs) / sizeof(pdc_msgs[0])));
}

static uint8_t
pmic_read_reg(uint8_t reg)
{
	uint8_t value = 0xff;
	const char *problem;

	if (!returning) {
		hakios_spmi_lock();
	}
	problem = hakios_spmi_read(enable_read, reg, &value, 1);
	if (!returning) {
		hakios_spmi_unlock();
	}
	if (problem) {
		hakios_say("bt-uart: enable GPIO read %#x: %s\n", reg, problem);
	}
	return value;
}

static bool clocks_on(void);
static bool uart_init(unsigned sampling, bool flow);
static void uart_loopback(void);
static void uart_state(const char *when);
static bool receive_byte(uint8_t *byte, uint64_t deadline);

static bool
power_on(bool *uart_preinit)
{
	*uart_preinit = false;
	for (unsigned i = 0; i < W->supply_count; i++) {
		uint32_t address[] = { rail[i], rail[i] + 4, rail[i] + 8 };
		uint32_t value[] = { W->supply_mv[i], 1, 7 };

		hakios_say("bt-uart: supply %s %u mV on\n", W->supplies[i], W->supply_mv[i]);
		/* Remember even an unacknowledged request: it may have reached the resource. */
		rails_added = i + 1;
		if (!rpmh_write(address, value, W->supplies[i][0] == 'L' ? 3 : 2)) {
			return false;
		}
	}
	uint32_t address = rf_clock + 4, value = 1;

	rf_added = true;
	hakios_say("bt-uart: RF clock %s on\n", W->rf_clock);
	if (!rpmh_write(&address, &value, 1)) {
		return false;
	}
	if (W->enable_spmi_bus != 0) {
		bt_pdc_qmp_init();
		/*
		 * Bring up GCC clocks and GENI UART BEFORE pulsing BT_EN so Host TX (WCN RX) is held cleanly
		 * idle HIGH (not pulled LOW = UART break/strap!) and Host RFR is ready LOW throughout WCN786x
		 * power-on reset, matching Android where msm_geni_serial initializes the UART before btpower.
		 */
		if (!clocks_on() || (!engine_looked_at && !engine_ready()) || !uart_init(16, true)) {
			return false;
		}
		/* Run engine internal loopback while WCN786x is still in reset so it never disturbs live boot ROM. */
		uart_loopback();
		*uart_preinit = true;
	}
	/* Controller power/reset timing from the vendor Bluetooth power sequence. */
	sleep_ms(5);
	enable_changed = true;
	pins_changed = true;
	gpio_configure(W->sw_ctrl, 0, PULL_NONE, 2, false);
	unsigned low_ms = W->enable_spmi_bus != 0 ? 50 : 10;

	if (W->enable_spmi_bus != 0) {
		hakios_say("bt-uart: pre-BT_EN: reg44=%#x sw-ctrl=%u lines CTS %u RFR %u TX %u RX %u IOS %#x\n",
		    pmic_read_reg(0x44), gpio_get(W->sw_ctrl), gpio_get(W->uart_pins[0]), gpio_get(W->uart_pins[1]),
		    gpio_get(W->uart_pins[2]), gpio_get(W->uart_pins[3]), rd(SE(0x908)));
	}
	hakios_say("bt-uart: BT_EN low for %u ms\n", low_ms);
	if (W->enable_spmi_bus != 0) {
		/* pmh0104@9 bt_en: power-source = <1> (VIN_1), bias-disable (5) */
		if ((enable_vin != 1 && !pmic_write(0x41, 1)) || (enable_pull != 5 && !pmic_write(0x42, 5))) {
			return false;
		}
	}
	if (!pmic_write(0x44, 0) || !pmic_write(0x40, 1) || !pmic_write(0x46, 0x80)) {
		return false;
	}
	sleep_ms(low_ms);
	if (W->enable_spmi_bus != 0) {
		hakios_say("bt-uart: BT_EN-low(%ums): reg44=%#x sw-ctrl=%u lines CTS %u RFR %u TX %u RX %u IOS %#x\n",
		    low_ms, pmic_read_reg(0x44), gpio_get(W->sw_ctrl), gpio_get(W->uart_pins[0]),
		    gpio_get(W->uart_pins[1]), gpio_get(W->uart_pins[2]), gpio_get(W->uart_pins[3]), rd(SE(0x908)));
	}
	if (!pmic_write(0x44, 0x80)) {
		return false;
	}
	hakios_say("bt-uart: BT_EN high\n");
	unsigned sw_ms = 0;

	for (; sw_ms < 200 && !gpio_get(W->sw_ctrl); sw_ms++) {
		sleep_ms(1);
	}
	hakios_say("bt-uart: sw-ctrl %s after %u ms (200 ms maximum)\n", gpio_get(W->sw_ctrl) ? "high" : "low", sw_ms);
	sleep_ms(W->enable_spmi_bus != 0 ? 150 : 100);
	if (W->enable_spmi_bus != 0) {
		hakios_say("bt-uart: post-BT_EN: reg44=%#x sw-ctrl=%u lines CTS %u RFR %u TX %u RX %u IOS %#x RX_FIFO %#x\n",
		    pmic_read_reg(0x44), gpio_get(W->sw_ctrl), gpio_get(W->uart_pins[0]), gpio_get(W->uart_pins[1]),
		    gpio_get(W->uart_pins[2]), gpio_get(W->uart_pins[3]), rd(SE(0x908)), rd(SE(0x804)));
	}
	return true;
}

static bool
wait_clear(vm_offset_t address, uint32_t mask, unsigned tries)
{
	for (unsigned i = 0; i < tries; i++) {
		if (!(rd(address) & mask)) {
			return true;
		}
		bt_wait_us(10);
	}
	return false;
}

static bool
clocks_on(void)
{
	uint32_t mask = 0;

	for (unsigned i = 0; i < 5; i++) {
		mask |= 1u << W->votes[i];
	}
	added_votes = mask & ~rd(VOTE);
	wr(VOTE, rd(VOTE) | mask);
	for (unsigned i = 0; i < 3; i++) {
		if (!wait_clear(gcc + W->clocks[i], 1u << 31, 1000)) {
			hakios_say("bt-uart: GCC clock %u stays off\n", i);
			return false;
		}
	}
	if (rd(RCG(0x14)) & 1u) {
		/*
		 * QUPv3 DFS active (e.g. SM8850 gcc_qupv3_wrap3_s5_clk_src): manual CFG/M/N/D/CMD_RCGR writes are
		 * ignored. Inspect the 8 firmware-programmed DFS rows and select the lowest exact 115200*32 (or *16)
		 * multiple via GENI_CLK_SEL (SE + 0x7c), leaving RCG untouched (rcg_changed stays false).
		 */
		uint32_t best32_hz = 0, best16_hz = 0;
		unsigned best32_lvl = 0, best16_lvl = 0;

		for (unsigned lvl = 0; lvl < 8; lvl++) {
			uint32_t cfg = rd(RCG(0x1c + 4 * lvl));
			uint32_t src = (cfg >> 8) & 7u;
			uint32_t hid = cfg & 0x1fu;
			uint32_t mode = (cfg >> 12) & 3u;
			uint64_t parent = src == 0 ? 19200000ull : src == 1 ? 600000000ull : src == 6 ? 300000000ull : 0;

			if (!parent) {
				continue;
			}
			uint64_t hz = hid > 1 ? (parent * 2ull) / (hid + 1u) : parent;

			if (mode == 2) {
				uint32_t m = rd(RCG(0x3c + 4 * lvl)) & 0xffffu;
				uint32_t not_n_m = rd(RCG(0x5c + 4 * lvl)) & 0xffffu;
				uint32_t n = m + ((~not_n_m) & 0xffffu);

				if (!m || !n) {
					continue;
				}
				hz = (hz * m) / n;
			}
			hakios_say("bt-uart: DFS[%u]: cfg %#x -> %llu Hz\n", lvl, cfg, (unsigned long long)hz);
			if (hz >= 115200ull * 32ull && (hz % (115200ull * 32ull)) == 0 &&
			    hz / (115200ull * 16ull) <= 0xfffu && (!best32_hz || hz < best32_hz)) {
				best32_hz = (uint32_t)hz;
				best32_lvl = lvl;
			}
			if (hz >= 115200ull * 16ull && (hz % (115200ull * 16ull)) == 0 &&
			    hz / (115200ull * 16ull) <= 0xfffu && (!best16_hz || hz < best16_hz)) {
				best16_hz = (uint32_t)hz;
				best16_lvl = lvl;
			}
		}
		if (!best32_hz && !best16_hz) {
			hakios_say("bt-uart: DFS active but no clean 115200*16 level found\n");
			return false;
		}
		se_clk_hz = best32_hz ? best32_hz : best16_hz;
		dfs_level = best32_hz ? best32_lvl : best16_lvl;
		hakios_say("bt-uart: GCC clocks on (DFS level %u, SE source %u Hz)\n", dfs_level, se_clk_hz);
		return true;
	}
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG already busy\n");
		return false;
	}
	for (unsigned i = 0; i < 5; i++) {
		saved_rcg[i] = rd(RCG(4 * i));
	}
	rcg_changed = true;
	/* 300 MHz * 384/15625 = 7,372,800 Hz, HID=1 (undivided), dual-edge MND. */
	wr(RCG(8), 384);
	wr(RCG(12), (~(15625u - 384)) & 0xffff);
	wr(RCG(16), (~15625u) & 0xffff);
	wr(RCG(4), 1 | (6 << 8) | (2 << 12));
	wr(RCG(0), rd(RCG(0)) | 1);
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG update timed out\n");
		return false;
	}
	se_clk_hz = 7372800;
	dfs_level = 0;
	hakios_say("bt-uart: GCC clocks on, SE source 7372800 Hz\n");
	return true;
}

static bool
rcg_program(uint32_t src, uint32_t m, uint32_t n, uint32_t hz)
{
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG busy before %u Hz\n", hz);
		return false;
	}
	wr(RCG(8), m);
	wr(RCG(12), (~(n - m)) & 0xffffu);
	wr(RCG(16), (~n) & 0xffffu);
	wr(RCG(4), 1u | (src << 8) | (2u << 12));
	wr(RCG(0), rd(RCG(0)) | 1u);
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG update timed out (%u Hz)\n", hz);
		return false;
	}
	se_clk_hz = hz;
	dfs_level = 0;
	return true;
}

static void uart_stop_rx(void);

static bool
uart_init_baud(unsigned baud, unsigned sampling, bool flow)
{
	uint32_t depth = (rd(SE(0xe24)) >> 16) & 0x3f;
	unsigned div = se_clk_hz / (baud * sampling);

	if (div == 0 || div > 0xfffu) {
		hakios_say("bt-uart: unsupported UART divider %u (SE clock %u Hz, baud %u, sampling %u)\n",
		    div, se_clk_hz, baud, sampling);
		return false;
	}

	if (depth < 4 || ((rd(SE(0xe24)) >> 24) & 0x3f) != 32) {
		hakios_say("bt-uart: unsupported TX FIFO geometry %#x\n", rd(SE(0xe24)));
		return false;
	}
	uint32_t rx_depth = (rd(SE(0xe28)) >> 16) & 0x3f;

	if (rx_depth < 4) {
		hakios_say("bt-uart: unsupported RX FIFO geometry\n");
		return false;
	}
	static const unsigned pulls[4] = { PULL_NONE, PULL_DOWN, PULL_UP, PULL_NONE };
	unsigned drive = baud > 115200 ? 8 : 2;

	for (unsigned i = 0; i < 4; i++) {
		gpio_configure(W->uart_pins[i], W->uart_function, W->enable_spmi_bus != 0 ? pulls[i] : PULL_NONE, drive, false);
	}
	uart_changed = true;
	if (rd(SE(0x40)) & 0x1000) {
		uart_stop_rx();
	}
	wr(SE(0xe18), 0);                 /* GSI events off, FIFO mode */
	wr(SE(0x618), 0xffffffff);
	wr(SE(0x648), 0xffffffff);
	wr(SE(0xc44), 0xffffffff);
	wr(SE(0xd44), 0xffffffff);
	wr(SE(0x28), rd(SE(0x28)) | 0x7f);
	wr(SE(0xe30), rd(SE(0xe30)) | 0xf);
	wr(SE(0x24), 0x7f);
	bt_wait_us(10);                   /* msm_geni_serial_resources_on: 10 us settle after SE_GENI_OUTPUT_CTRL */
	wr(SE(0x20), 1);
	wr(SE(0x258), rd(SE(0x258)) & ~1u);
	wr(SE(0x810), rx_depth - 3);
	wr(SE(0x814), rx_depth - 2);
	wr(SE(0x80c), 0);                 /* TX watermark */
	wr(SE(0xe1c), 0xf);
	wr(SE(0x614), 0x7fc0007f);
	wr(SE(0x644), 0x7fc0007f);
	wr(SE(0x22c), 0);
	wr(SE(0x25c), flow ? 0 : 2);      /* UART_CTS_MASK clear: hardware flow control; set: CTS ignored */
	wr(SE(0x268), 8);
	wr(SE(0x26c), 0);
	wr(SE(0x280), 0);
	wr(SE(0x28c), 8);
	wr(SE(0x294), 160);
	wr(SE(0x2a4), 0);
	wr(SE(0x2a8), 0);
	wr(SE(0x2ac), 0);
	/* Linux geni_se_config_packing(8, 4, msb_to_lsb=false): start bits 0,8,16,24; direction=0 (LSB->MSB), len=7, stop on entry 3. */
	wr(SE(0x260), 0x0004380e);
	wr(SE(0x264), 0x000c3e0e);
	wr(SE(0x284), 0x0004380e);
	wr(SE(0x288), 0x000c3e0e);
	if (W->enable_spmi_bus != 0) {
		/* Phone msm_geni_serial.ko (msm_geni_serial_port_setup): SE_UART_IO_MACRO_CTRL = 0x431c */
		wr(SE(0x240), 0x431c);
	}
	wr(SE(0x254), 0);
	wr(SE(0x7c), dfs_level);
	wr(SE(0x48), (div << 4) | 1);
	wr(SE(0x4c), (div << 4) | 1);
	wr(SE(0x648), 0xffffffff);
	wr(SE(0x630), START);             /* UART_START_READ, once for both commands */
	hakios_say("bt-uart: UART %u 8N1, %s, sampling %u divider %u, RX started\n", baud,
	    flow ? "CTS/RTS" : "no flow control", sampling, div);
	return true;
}

static bool
uart_init(unsigned sampling, bool flow)
{
	return uart_init_baud(115200, sampling, flow);
}

/*
 * A transmit that went wrong part way (the FIFO stayed full, an error, no done): the engine's command cancelled, or
 * aborted when it will not cancel, and its interrupts taken, so that the next command starts on an engine at rest --
 * not on one still busy with this one, whose words would go out as the rest of it. false.
 */
static bool
transmit_failed(void)
{
	wr(SE(0x604), 1u << 2);                 /* M_GENI_CMD_CTRL: cancel */
	for (unsigned i = 0; i < 100 && !(rd(SE(0x610)) & M_CANCELLED); i++) {
		sleep_us(10);
	}
	if (!(rd(SE(0x610)) & M_CANCELLED)) {
		wr(SE(0x604), 1u << 1);         /* abort */
		for (unsigned i = 0; i < 100 && !(rd(SE(0x610)) & M_ABORTED); i++) {
			sleep_us(10);
		}
	}
	wr(SE(0x618), 0xffffffff);
	return false;
}

static bool
transmit(const uint8_t *bytes, unsigned length)
{
	uint32_t depth = (rd(SE(0xe24)) >> 16) & 0x3f;  /* (at least four words: uart_init() refused fewer) */

	wr(SE(0x618), 0xffffffff);
	wr(SE(0x270), length);
	wr(SE(0x600), START);
	/* A word at a time, each once the FIFO has room for it: a packet of Darwin's is longer than the FIFO. */
	for (unsigned i = 0; i < length; i += 4) {
		uint32_t word = 0;

		for (unsigned j = 0; j < 4 && i + j < length; j++) {
			word |= (uint32_t)bytes[i + j] << (8 * j);
		}
		unsigned full_limit = W->enable_spmi_bus != 0 ? 20000u : 1000u;

		for (unsigned tries = 0; (rd(SE(0x800)) & 0xfffffff) >= depth; tries++) {
			if (tries >= full_limit) {
				hakios_say("bt-uart: TX FIFO stays full\n");
				if (W->enable_spmi_bus != 0) {
					uart_state("tx-full");
					uint8_t b0;
					uint64_t dl = now_us() + 5000;
					char line[32 * 3 + 1];
					unsigned at = 0, got = 0;

					while (got < 32 && receive_byte(&b0, dl)) {
						at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", b0);
						got++;
					}
					if (got > 0) {
						hakios_say("bt-uart: tx-full rx (%u B): %s\n", got, line);
					}
				}
				return transmit_failed();
			}
			sleep_us(100);
		}
		wr(SE(0x700), word);
	}
	/* (at 115200 baud a byte takes 87 us: the longest packet's last word leaves in about 90 ms) */
	for (unsigned i = 0; i < 1000 + length; i++) {
		uint32_t status = rd(SE(0x610));

		if (status & M_ERRORS) {
			hakios_say("bt-uart: TX error %#x\n", status);
			return transmit_failed();
		}
		if (status & M_DONE) {
			wr(SE(0x618), status);
			return true;
		}
		sleep_us(100);
	}
	hakios_say("bt-uart: TX timed out\n");
	return transmit_failed();
}

/* Keep unused bytes of a FIFO word, including when two H4 events share that word. */
static uint32_t rx_word;
static unsigned rx_left;

/*
 * A byte from the controller: one the FIFO's last word still holds whatever the time, else one that comes before
 * DEADLINE. (The deadline is the wait's measure: a count of tries was, and gave up after half a second whatever the
 * deadline said. The tries left are a backstop for a clock that does not move.)
 */
static bool
receive_byte(uint8_t *byte, uint64_t deadline)
{
	static unsigned said;

	for (unsigned tries = 0; tries < 1000000; tries++) {
		uint32_t irq;

		if (returning) {
			return false;
		}
		if (rx_left) {
			*byte = (uint8_t)rx_word;
			rx_word >>= 8;
			rx_left--;
			return true;
		}
		irq = rd(SE(0x640));

		if (irq) {
			wr(SE(0x648), irq);
			if (irq & S_ERRORS) {
				hakios_say("bt-uart: RX error %#x\n", irq);
				return false;
			}
		}
		if (!rx_left) {
			uint32_t status = rd(SE(0x804)), words = status & 0x1ffffff;

			if (words) {
				rx_left = 4;
				if (words == 1 && (status & (1u << 31))) {
					unsigned valid = (status >> 28) & 7;

					if (valid > 4) {
						/* (taken out all the same: left in the FIFO, it would stop every read after it) */
						(void)rd(SE(0x780));
						rx_left = 0;
						if (said++ < 4) {
							hakios_say("bt-uart: the RX FIFO's last word said to hold %u bytes of 4: thrown away\n",
							    valid);
						}
						continue;
					}
					rx_left = valid ? valid : 4;
				}
				rx_word = rd(SE(0x780));
				continue;
			}
		}
		if (now_us() >= deadline) {
			return false;
		}
		sleep_us(100);
	}
	return false;
}

/* What the engine and its lines say, for a log read afterwards. */
static void
uart_state(const char *when)
{
	hakios_say("bt-uart: %s: M_IRQ %#x S_IRQ %#x TX FIFO %#x RX FIFO %#x status %#x IOS %#x OUT %#x IOM %#x; RCG cmd %#x cfg %#x m %#x n %#x d %#x; "
	    "lines CTS %u RFR %u TX %u RX %u\n", when, rd(SE(0x610)), rd(SE(0x640)), rd(SE(0x800)), rd(SE(0x804)),
	    rd(SE(0x40)), rd(SE(0x908)), rd(SE(0x24)), rd(SE(0x240)), rd(RCG(0)), rd(RCG(4)), rd(RCG(8)), rd(RCG(12)), rd(RCG(16)),
	    gpio_get(W->uart_pins[0]), gpio_get(W->uart_pins[1]), gpio_get(W->uart_pins[2]), gpio_get(W->uart_pins[3]));
}

/* Stop the read command and empty the receive FIFO, so the next configuration starts clean. */
static void
uart_stop_rx(void)
{
	wr(SE(0x634), 1u << 2);         /* S_CMD_CTRL: cancel */
	for (unsigned i = 0; i < 200; i++) {
		if ((rd(SE(0x640)) & M_CANCELLED) || !(rd(SE(0x40)) & 0x1000)) {
			break;
		}
		bt_wait_us(10);
	}
	if ((rd(SE(0x40)) & 0x1000) && !(rd(SE(0x640)) & M_CANCELLED)) {
		wr(SE(0x634), 1u << 1); /* S_CMD_CTRL: abort */
		for (unsigned i = 0; i < 200; i++) {
			if ((rd(SE(0x640)) & M_ABORTED) || !(rd(SE(0x40)) & 0x1000)) {
				break;
			}
			bt_wait_us(10);
		}
	}
	for (unsigned i = 0; i < 64 && (rd(SE(0x804)) & 0x1ffffff); i++) {
		(void)rd(SE(0x780));
	}
	wr(SE(0x648), 0xffffffff);
	rx_word = 0;
	rx_left = 0;
}

static bool receive_byte(uint8_t *byte, uint64_t deadline);

/* The engine's own loopback (TX to RX, RFR to CTS): whether sending and receiving work at all. */
static void
uart_loopback(void)
{
	static const uint8_t probe[] = { 0x55, 0xa5, 0x0f, 0xf0, 0x3c };
	uint8_t back[sizeof(probe)];
	uint64_t deadline;
	unsigned got = 0;

	wr(SE(0x22c), 3);
	bt_wait_us(1000);
	if (transmit(probe, sizeof(probe))) {
		deadline = now_us() + 100000;
		while (got < sizeof(probe) && receive_byte(&back[got], deadline)) {
			got++;
		}
	}
	wr(SE(0x22c), 0);
	bool same = got == sizeof(probe) && !memcmp(back, probe, sizeof(probe));

	/* (said, and nothing more: the controller may answer whatever the engine's own loop gave back) */
	hakios_say("bt-uart: loopback: %u of %u bytes back%s\n", got, (unsigned)sizeof(probe), same ? ", the same" : "");
	if (got > 0 && !same) {
		char line[sizeof(probe) * 3 + 1];
		unsigned at = 0;

		for (unsigned j = 0; j < got; j++) {
			at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", back[j]);
		}
		hakios_say("bt-uart: loopback got: %s\n", line);
	}
	uart_stop_rx();
	wr(SE(0x630), START);
}

/* Pure-spin internal loopback burst (zero sleep_us jitter) for sub-percent wire baud measurement (len <= 48). */
static uint64_t
loopback_burst_spin(unsigned len, unsigned *got_out, bool *same_out)
{
	uint8_t probe[48], back[48];
	unsigned got = 0;

	for (unsigned i = 0; i < len; i++) {
		probe[i] = (uint8_t)(0x55u ^ (i * 13u));
	}
	wr(SE(0x22c), 3);
	bt_wait_us(1000);
	wr(SE(0x618), 0xffffffff);
	wr(SE(0x270), len);
	uint64_t t0 = now_us();

	wr(SE(0x600), START);
	for (unsigned i = 0; i < len; i += 4) {
		uint32_t word = 0;

		for (unsigned j = 0; j < 4 && i + j < len; j++) {
			word |= (uint32_t)probe[i + j] << (8 * j);
		}
		wr(SE(0x700), word);
	}
	uint64_t dl = t0 + 100000;
	bool tx_done = false;

	while (now_us() < dl && (!tx_done || got < len)) {
		if (!tx_done) {
			uint32_t st = rd(SE(0x610));

			if (st & M_ERRORS) {
				(void)transmit_failed();
				break;
			}
			if (st & M_DONE) {
				wr(SE(0x618), st);
				tx_done = true;
			}
		}
		uint32_t rs = rd(SE(0x804)), words = rs & 0x1ffffffu;

		while (words > 0 && got < len) {
			unsigned valid = 4;

			if (words == 1 && (rs & (1u << 31))) {
				unsigned v = (rs >> 28) & 7u;

				valid = (v > 0 && v <= 4) ? v : 4;
			}
			uint32_t w = rd(SE(0x780));

			for (unsigned j = 0; j < valid && got < len; j++) {
				back[got++] = (uint8_t)(w >> (8 * j));
			}
			rs = rd(SE(0x804));
			words = rs & 0x1ffffffu;
		}
	}
	uint64_t t1 = now_us();

	if (!tx_done) {
		(void)transmit_failed();
	}
	wr(SE(0x22c), 0);
	uart_stop_rx();
	wr(SE(0x630), START);
	*got_out = got;
	*same_out = (got == len && !memcmp(back, probe, len));
	return t1 > t0 ? t1 - t0 : 1;
}

/* Measure real serial wire bit rate via differential pure-spin 48B - 16B internal loopback (eliminates fixed overhead). */
static void
uart_loopback_rate(const char *tag)
{
	unsigned g16 = 0, g48 = 0;
	bool ok16 = false, ok48 = false;
	uint64_t dt16 = loopback_burst_spin(16, &g16, &ok16);
	uint64_t dt48 = loopback_burst_spin(48, &g48, &ok48);
	uint64_t diff = dt48 > dt16 ? dt48 - dt16 : 1;
	uint64_t baud = (32ull * 10ull * 1000000ull) / diff;

	hakios_say("bt-uart: loopback-spin(%s): 16B=%u/16(%s,%lluus) 48B=%u/48(%s,%lluus) diff32B=%lluus (~%llu baud)\n",
	    tag, g16, ok16 ? "ok" : "bad", (unsigned long long)dt16, g48, ok48 ? "ok" : "bad",
	    (unsigned long long)dt48, (unsigned long long)diff, (unsigned long long)baud);
}

/* Verify that SE TX physically drives the external TX pad low during a 16-byte all-zeros burst (loopback off). */
static void
uart_tx_pin_probe(void)
{
	uint32_t low = 0, high = 0;

	wr(SE(0x22c), 0);
	wr(SE(0x618), 0xffffffff);
	wr(SE(0x270), 16);
	uint64_t t0 = now_us();

	wr(SE(0x600), START);
	for (unsigned i = 0; i < 4; i++) {
		wr(SE(0x700), 0);
	}
	uint64_t dl = t0 + 50000;

	while (now_us() < dl) {
		if (gpio_get(W->uart_pins[2])) {
			high++;
		} else {
			low++;
		}
		if (rd(SE(0x610)) & (M_DONE | M_ERRORS)) {
			break;
		}
	}
	uint64_t dt = now_us() - t0;
	uint32_t m_irq = rd(SE(0x610));

	if (m_irq & M_DONE) {
		wr(SE(0x618), m_irq);
	} else {
		(void)transmit_failed();
	}
	hakios_say("bt-uart: tx-pin-probe(gpio%u): low=%u high=%u dt=%lluus M_IRQ=%#x IOS=%#x RX_FIFO=%#x\n",
	    W->uart_pins[2], low, high, (unsigned long long)dt, m_irq, rd(SE(0x908)), rd(SE(0x804)));
}

static uint32_t
little32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static bool
version_event(const uint8_t *event, unsigned length)
{
	unsigned offset;

	/* btqca EDL response: command response 0, patch/app version response 0x19/2. */
	if (length >= 5 && event[1] == 0xff && event[3] == 0 && (event[4] == 2 || event[4] == 0x19)) {
		offset = 5;
	} else if (length >= 7 && event[1] == 0x0e && event[4] == 0 && event[5] == 0xfc && event[6] == 0) {
		/*
		 * Modern QCA (WCN3991+/WCN6750/WCN7850/WCN786x/Ganges) 21-byte CC layout:
		 * [6]=cresp(0), [7]=rtype(0x19), [8]=status(0), [9..20]=qca_btsoc_version[12].
		 * Keep offset 7 for 19-byte synthetic CC responses without [7..8].
		 */
		offset = (length >= 21 && event[7] == 0x19) ? 9 : 7;
	} else {
		return false;
	}
	if (length < offset + 12) {
		hakios_say("bt-uart: version response too short (%u bytes)\n", length);
		return false;
	}
	const uint8_t *p = event + offset;
	uint16_t rom = (uint16_t)(p[6] | p[7] << 8);
	uint8_t rom_ver = (uint8_t)(((rom & 0x0f00u) >> 4) | (rom & 0x000fu));

	hakios_say("bt-uart: product id %#x, patch version %#x, ROM version %#x, SoC id %#x (rom_ver %02x)\n",
	    little32(p), p[4] | p[5] << 8, rom, little32(p + 8), rom_ver);
	return true;
}

/* One H4 event from the controller by DEADLINE, into EVENT (258 bytes), logged when SAID: its length; 0 when none
 * came in time; -1 when what came is not an event. */
static int
receive_event(uint8_t *event, uint64_t deadline, bool said)
{
	unsigned length = 3;

	for (unsigned i = 0; i < length; i++) {
		if (!receive_byte(&event[i], deadline)) {
			return 0;
		}
		if (i == 0 && event[0] != 4) {
			hakios_say("bt-uart: unexpected H4 packet type %#x\n", event[0]);
			return -1;
		}
		if (i == 2) {
			length += event[2];
		}
	}
	/* Log bounded chunks so neither log's line buffer can truncate an event. */
	for (unsigned i = 0; said && i < length; i += 16) {
		char line[16 * 3 + 1];
		unsigned at = 0;

		for (unsigned j = i; j < length && j < i + 16; j++) {
			at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", event[j]);
		}
		hakios_say("bt-uart: H4 event +%u: %s\n", i, line);
	}
	return (int)length;
}

static bool
wait_event_ms(bool version, unsigned timeout_ms)
{
	uint8_t event[258];
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ull;
	static const uint8_t reset[] = { 4, 0x0e, 4, 1, 3, 0x0c, 0 };

	/* A peer flooding unrelated events cannot extend the deadline or the event budget. */
	for (unsigned n = 0; n < 32; n++) {
		int length = receive_event(event, deadline, true);

		if (length < 0) {
			return false;
		}
		if (length == 0) {
			break;
		}
		if (version ? version_event(event, (unsigned)length) : ((unsigned)length == sizeof(reset) && !memcmp(event, reset, sizeof(reset)))) {
			return true;
		}
	}
	hakios_say("bt-uart: %s response timed out (%u ms/event budget)\n", version ? "getver" : "reset", timeout_ms);
	return false;
}

static bool
wait_event(bool version)
{
	return wait_event_ms(version, 500);
}

/* ---- the firmware: the patch to the controller's ROM and its configuration (board/bt_qca.h) ------------------- */

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);     /* board/image.c */

/* The controller's answer to segment NUMBER: true when it took it. Other events before it are passed over (at most
 * 16, within 2 s: a segment of the patch is written into the controller's RAM before it answers). */
static bool
wait_segment(uint32_t number)
{
	uint8_t event[258];
	uint64_t deadline = now_us() + 2000000;

	for (unsigned n = 0; n < 16; n++) {
		int length = receive_event(event, deadline, false), answer;

		if (length <= 0) {
			break;
		}
		if ((answer = bt_qca_segment_answer(event, (unsigned)length)) != 0) {
			if (answer < 0) {
				hakios_say("bt-uart: segment %u refused (status %#x)\n", number,
				    event[1] == 0xff ? event[5] : (length >= 9 && event[2] >= 6 && event[6] == 0 ? event[8] : event[6]));
			}
			return answer > 0;
		}
	}
	hakios_say("bt-uart: segment %u: no answer within 2 s\n", number);
	return false;
}

/* Drain unsolicited RX events during NO_EITHER streaming so RX FIFO never hits RFR watermark and stalls controller CTS. */
static bool
drain_unsolicited_rx(uint32_t seg, unsigned *logged_events)
{
	uint8_t event[258];

	for (unsigned n = 0; n < 8 && (rx_left > 0 || (rd(SE(0x804)) & 0x1ffffffu)); n++) {
		bool show = (*logged_events) < 4;
		int length = receive_event(event, now_us() + 5000, show);

		if (length <= 0) {
			break;
		}
		if (show) {
			(*logged_events)++;
		}
		if (bt_qca_segment_answer(event, (unsigned)length) < 0) {
			hakios_say("bt-uart: segment %u refused asynchronously (status %#x)\n", seg,
			    event[1] == 0xff ? event[5] : (length >= 9 && event[2] >= 6 && event[6] == 0 ? event[8] : event[6]));
			return false;
		}
	}
	return true;
}

/* The file NAME of the board's firmware directory sent to the controller, in segments: true when all were taken */
static bool
download(const char *name)
{
	const char *directory = W->firmware != NULL ? W->firmware : "fw";
	uint64_t size = 0;
	const uint8_t *data = hakios_image_file(directory, name, &size, NULL);
	const uint8_t *send_data = data;
	static uint8_t command[BT_QCA_COMMAND_MOST];
	static uint8_t nvm_buf[65536];
	struct bt_qca_file f;
	uint32_t count;
	unsigned unsolicited_logged = 0;

	if (data == NULL) {
		hakios_say("bt-uart: no /%s/%s in the RAM disks: the controller's firmware is taken from the phone's own "
		    "vendor/firmware (bluetooth { } names it)\n", directory, name);
		return false;
	}
	f = bt_qca_identify(data, size > 0xffffffffu ? 0 : (uint32_t)size);
	if (f.kind == BT_QCA_NOT_ONE) {
		hakios_say("bt-uart: /%s/%s (%llu bytes) is neither a TLV file nor an ELF one\n", directory, name, (unsigned long long)size);
		return false;
	}
	if (f.kind == BT_QCA_NVM) {
		if (size <= sizeof(nvm_buf)) {
			unsigned sanitized;

			memcpy(nvm_buf, data, (size_t)size);
			sanitized = bt_qca_sanitize_nvm_baud(nvm_buf, (uint32_t)size, active_qca_baud);
			send_data = nvm_buf;
			if (sanitized > 0) {
				hakios_say("bt-uart: /%s/%s: sanitized %u NVM tag(s) for %s baud (IBS/deep-sleep off)\n",
				    directory, name, sanitized, active_qca_baud == 0x0e ? "3000000" : "115200");
			}
		} else {
			hakios_say("bt-uart: /%s/%s (%llu bytes) exceeds NVM scratch buffer; sending raw\n",
			    directory, name, (unsigned long long)size);
		}
	}
	count = bt_qca_segments((uint32_t)size);
	hakios_say("bt-uart: sending /%s/%s: %s, %llu bytes in %u segments (download mode %u, product %#x, ROM build %#x, "
	    "patch %#x)\n", directory, name, f.kind == BT_QCA_PATCH ? "a TLV patch" : f.kind == BT_QCA_NVM ? "a TLV configuration" :
	    "an ELF patch", (unsigned long long)size, count, f.mode, f.product, f.rom_build, f.patch_version);
	for (uint32_t i = 0; i < count; i++) {
		unsigned n = bt_qca_segment(command, sizeof(command), send_data, (uint32_t)size, i);

		if (n == 0 || !transmit(command, n)) {
			hakios_say("bt-uart: segment %u of /%s/%s not sent\n", i, directory, name);
			return false;
		}
		if (bt_qca_answered(f.mode, (uint32_t)size, i)) {
			if (!wait_segment(i)) {
				return false;
			}
		} else if (W->enable_spmi_bus != 0) {
			if (!drain_unsolicited_rx(i, &unsolicited_logged)) {
				return false;
			}
			if (((i + 1) & 255u) == 0) {
				hakios_say("bt-uart: /%s/%s: %u/%u segments sent\n", directory, name, i + 1, count);
			}
		}
	}
	hakios_say("bt-uart: /%s/%s taken\n", directory, name);
	return true;
}

static bool
bt_retoggle_ganges(bool use_tcxo)
{
	static const uint8_t getver[] = { 1, 0, 0xfc, 1, 0x19 };
	uint8_t b0;
	uint64_t dl;
	unsigned drained = 0, sw_ms = 0;

	uart_stop_rx();
	if (rcg_changed) {
		bool clk_ok = use_tcxo ? rcg_program(0, 12, 25, 9216000) : rcg_program(6, 384, 15625, 7372800);

		if (!clk_ok) {
			return false;
		}
	}
	if (!uart_init_baud(115200, 16, true)) {
		return false;
	}
	active_qca_baud = 0;
	if (!pmic_write(0x44, 0)) {
		return false;
	}
	sleep_ms(50);
	if (!pmic_write(0x44, 0x80)) {
		return false;
	}
	for (; sw_ms < 200 && !gpio_get(W->sw_ctrl); sw_ms++) {
		sleep_ms(1);
	}
	sleep_ms(200);
	dl = now_us() + 10000;
	while (drained < 16 && receive_byte(&b0, dl)) {
		hakios_say("bt-uart: retoggle-rx[%u]=%#x\n", drained++, b0);
	}
	hakios_say("bt-uart: clean BT_EN retoggle (sw-ctrl=%u after %ums), sending direct EDL_PATCH_GETVER (%s 115200)\n",
	    gpio_get(W->sw_ctrl), sw_ms, use_tcxo ? "BI_TCXO" : "7.3728M");
	return transmit(getver, sizeof(getver)) && wait_event(true);
}

static void __attribute__((unused))
bt_try_high_baud(void)
{
	static const uint8_t set_3m[] = { 1, 0x48, 0xfc, 1, 0x0e }; /* QCA_BAUDRATE_3000000 */
	static const uint8_t getver[] = { 1, 0, 0xfc, 1, 0x19 };
	uint8_t stray;
	uint64_t dl;

	if (!rcg_changed) {
		return;
	}
	hakios_say("bt-uart: switching controller to 3000000 baud (HCI_VS_SET_BAUDRATE 0x0e)\n");
	if (!transmit(set_3m, sizeof(set_3m))) {
		return;
	}
	/* Let TX shift register finish at 115200 (~500 us), then switch host UART BEFORE the 300 ms settle
	 * (Linux hci_qca.c qca_set_speed: host switches immediately, then QCA_BAUDRATE_CHANGE_DELAY). */
	sleep_ms(10);
	uart_stop_rx();
	if (rcg_program(6, 4, 25, 48000000) && uart_init_baud(3000000, 16, true)) {
		sleep_ms(300);
		dl = now_us() + 10000;
		while (receive_byte(&stray, dl)) {
		}
		if (transmit(getver, sizeof(getver)) && wait_event(true)) {
			active_qca_baud = 0x0e;
			hakios_say("bt-uart: controller verified at 3000000 baud\n");
			return;
		}
	}
	hakios_say("bt-uart: 3000000 baud switch did not answer; restoring 115200 baud\n");
	(void)bt_retoggle_ganges(false);
}

static void
bt_query_ganges_bid_and_cfg(void)
{
	static const uint8_t get_bid[] = { 1, 0, 0xfc, 1, 0x23 };
	static const uint8_t patch_cfg[] = { 1, 0, 0xfc, 5, 0x28, 1, 0, 0, 0 };
	uint8_t ev[258];

	bt_board_id = 0;
	if (transmit(get_bid, sizeof(get_bid))) {
		int len = receive_event(ev, now_us() + 200000, true);

		if (len >= 11 && ev[1] == 0x0e && ev[4] == 0 && ev[5] == 0xfc && ev[6] == 0 && ev[7] == 0x23) {
			bt_board_id = (uint16_t)((uint16_t)ev[9] << 8 | ev[10]);
			hakios_say("bt-uart: controller board_id %#x\n", bt_board_id);
		}
	}
	if (transmit(patch_cfg, sizeof(patch_cfg))) {
		int len = receive_event(ev, now_us() + 200000, true);

		hakios_say("bt-uart: EDL_PATCH_CONFIG_CMD reply %d byte(s)\n", len);
	}
}

/* The patch, then the configuration, then HCI_Reset, after which the controller runs what it was given */
static bool
firmware(void)
{
	static const uint8_t reset[] = { 1, 3, 0x0c, 0 };
	const char *directory = W->firmware != NULL ? W->firmware : "fw";
	const char *patch_name = W->rampatch;
	char alt_patch[64], alt_nvm[64];
	bool tried_mbn = false;

	if (W->enable_spmi_bus != 0) {
		bt_query_ganges_bid_and_cfg();
		size_t plen = strlen(W->rampatch);

		if (plen > 4 && plen < sizeof(alt_patch) && !strcmp(W->rampatch + plen - 4, ".tlv")) {
			memcpy(alt_patch, W->rampatch, plen - 4);
			memcpy(alt_patch + plen - 4, ".mbn", 5);
			uint64_t msz = 0;

			if (hakios_image_file(directory, alt_patch, &msz, NULL) != NULL) {
				patch_name = alt_patch;
				tried_mbn = true;
			}
		}
	}
	if (!download(patch_name)) {
		if (!tried_mbn || !bt_retoggle_ganges(false)) {
			return false;
		}
		bt_query_ganges_bid_and_cfg();
		if (!download(W->rampatch)) {
			return false;
		}
	}
	if (W->nvm != NULL) {
		const char *nvm_name = W->nvm;

		if (W->enable_spmi_bus != 0 && bt_board_id != 0 && bt_board_id != 0xffff) {
			size_t nlen = strlen(W->nvm);

			if (nlen > 4 && nlen + 4 < sizeof(alt_nvm) && !strcmp(W->nvm + nlen - 4, ".bin")) {
				snprintf(alt_nvm, sizeof(alt_nvm), "%.*s.b%02x", (int)(nlen - 4), W->nvm, bt_board_id);
				uint64_t bsz = 0;

				if (hakios_image_file(directory, alt_nvm, &bsz, NULL) != NULL) {
					nvm_name = alt_nvm;
				}
			}
		}
		sleep_ms(10);   /* Linux btqca.c: settle between rampatch and NVM download */
		if (!download(nvm_name)) {
			return false;
		}
	}
	if (W->enable_spmi_bus != 0) {
		uint8_t b = 0;
		uint64_t dl;
		unsigned skipped = 0;

		/* Let Ganges apply patch+NVM and drain any unsolicited vendor/diag bytes before HCI_Reset. */
		sleep_ms(50);
		dl = now_us() + 20000;
		while (skipped < 64 && receive_byte(&b, dl)) {
			if (skipped < 16) {
				hakios_say("bt-uart: post-nvm drain[%u]=%#x\n", skipped, b);
			}
			skipped++;
		}
		hakios_say("bt-uart: sending HCI_Reset after the firmware (drained %u)\n", skipped);
		if (!transmit(reset, sizeof(reset))) {
			return false;
		}
		/* Resync to H4 Event (0x04) in case Ganges emits leading diag/0x00/0x02/0xdc bytes during reset. */
		dl = now_us() + 1500000;
		for (unsigned tries = 0; tries < 64; tries++) {
			uint8_t ev[258];

			if (!receive_byte(&ev[0], dl)) {
				hakios_say("bt-uart: post-fw HCI_Reset timed out\n");
				return false;
			}
			if (ev[0] != 4) {
				if (tries < 16) {
					hakios_say("bt-uart: post-fw skip byte %#x\n", ev[0]);
				}
				continue;
			}
			if (!receive_byte(&ev[1], dl) || !receive_byte(&ev[2], dl)) {
				return false;
			}
			unsigned len = 3u + ev[2];

			for (unsigned i = 3; i < len; i++) {
				if (!receive_byte(&ev[i], dl)) {
					return false;
				}
			}
			hakios_say("bt-uart: post-fw H4 event 0x%02x len %u (b3=%#x b4=%#x b5=%#x b6=%#x)\n",
			    ev[1], len, len > 3 ? ev[3] : 0, len > 4 ? ev[4] : 0, len > 5 ? ev[5] : 0, len > 6 ? ev[6] : 0);
			if (ev[1] == 0x0e && len >= 7 && ev[4] == 0x03 && ev[5] == 0x0c) {
				return ev[6] == 0;
			}
		}
		return false;
	}
	hakios_say("bt-uart: sending HCI_Reset after the firmware\n");
	return transmit(reset, sizeof(reset)) && wait_event_ms(false, 500u);
}

/* Shared rollback: locks and sleeping are bypassed only at loader return. */
static void
bt_cleanup(void)
{
	if (enable_changed) {
		(void)pmic_write(0x44, 0);
		enable_changed = false;
		hakios_say("bt-uart: BT_EN low at quiesce\n");
	}
	if (uart_changed) {
		wr(SE(0x604), 2);            /* abort M and S commands; bounded acknowledgement wait */
		wr(SE(0x634), 2);
		if (!wait_clear(SE(0x40), 0x1001, 1000)) {
			hakios_say("bt-uart: UART abort timed out at cleanup\n");
		}
		wr(SE(0x614), 0);
		wr(SE(0x644), 0);
		wr(SE(0xe1c), 0);
		wr(SE(0x48), 0);
		wr(SE(0x4c), 0);
		uart_changed = false;
	}
	if (rcg_changed) {
		for (unsigned i = 1; i < 5; i++) {
			wr(RCG(4 * i), saved_rcg[i]);
		}
		wr(RCG(0), saved_rcg[0] | 1);
		if (!wait_clear(RCG(0), 1, 500)) {
			hakios_say("bt-uart: RCG restore timed out at cleanup\n");
		}
		rcg_changed = false;
	}
	if (pins_changed) {
		for (unsigned i = 0; i < 5; i++) {
			wr(GPIO_CFG(i == 4 ? W->sw_ctrl : W->uart_pins[i]), saved_pins[i]);
		}
		pins_changed = false;
	}
	if (added_votes) {
		hakios_say("bt-uart: dropping GCC votes %#x\n", added_votes);
		wr(VOTE, rd(VOTE) & ~added_votes);
		added_votes = 0;
	}
	if (rf_added) {
		uint32_t address = rf_clock + 4, zero = 0;

		hakios_say("bt-uart: RF clock vote off\n");
		(void)rpmh_write(&address, &zero, 1);
		rf_added = false;
	}
	while (rails_added) {
		uint32_t address = rail[--rails_added] + 4, zero = 0;

		hakios_say("bt-uart: supply %s enable vote off\n", W->supplies[rails_added]);
		(void)rpmh_write(&address, &zero, 1);
	}
}

/* ---- bt=2: the controller, once it has answered, Darwin's (board/bt_host.c carries the packets) ------------- */

/*
 * Once a packet has gone out in part, the controller takes what comes next for the rest of it: its framing is lost, and
 * nothing more is sent to it (Bluetooth stops until a restart) rather than commands it would read wrong.
 */
static bool tx_lost;

static int
controller_send(const uint8_t *h4, unsigned length)
{
	if (tx_lost) {
		return EIO;
	}
	if (!transmit(h4, length)) {
		tx_lost = true;
		hakios_say("bt-uart: a packet of %u bytes went out in part, or not at all: the controller is out of step with "
		    "what would follow, and is sent nothing more\n", length);
		return EIO;
	}
	return 0;
}

/*
 * Out of step with the controller: what is left of the FIFO's word and what comes until the line has been quiet for
 * 5 ms is thrown away, so that the next byte read is, as like as not, the start of a packet -- for 50 ms at most: a
 * controller that does not pause (a scan's reports back to back) would otherwise keep bluetoothd's packets waiting for
 * seconds, and the next look tries again. -1.
 */
static int
out_of_step(void)
{
	unsigned dropped = rx_left;
	uint64_t until = now_us() + 50000;
	uint8_t byte;

	rx_left = 0;
	while (dropped < 65536 && now_us() < until && receive_byte(&byte, now_us() + 5000 < until ? now_us() + 5000 : until)) {
		dropped++;
	}
	hakios_say("bt-uart: %u more bytes thrown away to be in step again\n", dropped);
	return -1;
}

/* A whole H4 packet from the controller: its type within WAIT_MS, the rest within 200 ms of it; -1: out of step */
static int
controller_receive(uint8_t *h4, unsigned room, unsigned wait_ms)
{
	uint64_t deadline = now_us() + wait_ms * 1000ull;
	unsigned have = 0, length = 0, header;

	if (room < 5 || !receive_byte(&h4[0], deadline)) {
		return 0;
	}
	have = 1;
	/* (what a controller sends: ACL 2, SCO 3, an event 4, ISO 5; its header has the length) */
	header = h4[0] == BT_H4_EVENT ? 3 : h4[0] == BT_H4_SCO ? 4 : h4[0] == BT_H4_ACL || h4[0] == BT_H4_ISO ? 5 : 0;
	if (header == 0) {
		hakios_say("bt-uart: a byte %#x from the controller where a packet was to begin: out of step\n", h4[0]);
		return out_of_step();
	}
	deadline = now_us() + 200000;
	while (have < header || have < (length = bt_h4_length(h4, have))) {
		if (length > room) {
			hakios_say("bt-uart: a packet of %u bytes from the controller, room for %u: out of step\n", length, room);
			return out_of_step();
		}
		if (!receive_byte(&h4[have], deadline)) {
			hakios_say("bt-uart: a packet from the controller cut short after %u bytes\n", have);
			return out_of_step();
		}
		have++;
	}
	return (int)have;
}

static const struct board_bt_controller qualcomm_uart = {
	.name = "the Qualcomm controller on the UART", .send = controller_send, .receive = controller_receive,
};

void
hakios_bt_uart_quiesce(void)
{
	returning = true;
	bt_cleanup();
	returning = false;
}

static void
bt_thread(__unused void *arg, __unused wait_result_t result)
{
	const struct hakios_board *b = hakios_board();
	int mode = 0, fw = 1, return_after = 0;
	static const uint8_t reset[] = { 1, 3, 0x0c, 0 };
	static const uint8_t getver[] = { 1, 0, 0xfc, 1, 0x19 };

	PE_parse_boot_argn("bt", &mode, sizeof(mode));
	/* bt_fw=0: at bt=2, the controller handed over as its ROM runs, without the firmware bluetooth { } names */
	PE_parse_boot_argn("bt_fw", &fw, sizeof(fw));
	/* bt_return=1: after a one-shot run (bt=-1 or bt=1), return cleanly to the loader via loader_return(). */
	PE_parse_boot_argn("bt_return", &return_after, sizeof(return_after));
	se = ml_io_map(W->serial_engine, 0x4000);
	wrapper = ml_io_map(W->wrapper, 0x1000);
	gcc = ml_io_map(b->clocks.gcc, 0x1f5000);       /* SM8850 GCC reg size is 0x1f4200 (wrap3_s5 at 0xa8630/0xa8640) */
	tlmm = ml_io_map(b->pins.tlmm, TLMM_SIZE);
	db = ml_io_map_wcomb(b->rpmh.cmd_db, b->rpmh.cmd_db_size);
	rsc_base = ml_io_map(b->rpmh.rsc, 0x10000);
	if (!se || !wrapper || !gcc || !tlmm || !db || !rsc_base) {
		hakios_say("bt-uart: mapping failed\n");
		goto done;
	}
	if (W->enable_spmi_bus != 0 && b->ipc.aoss != 0 && b->ipc.ipcc != 0) {
		aoss_base = ml_io_map(b->ipc.aoss, 0x400);
		ipcc_base = ml_io_map(b->ipc.ipcc, 0x1000);
	}
	if (!inspect() || mode == -1) {
		goto done;
	}
	bool uart_preinit = false;

	if (!power_on(&uart_preinit) || (!uart_preinit && (!clocks_on() || (!engine_looked_at && !engine_ready())))) {
		goto failed;
	}
	/* The engine's oversampling (16 from QUP 2.5, 32 before) and the controller's CTS are what the first
	 * answer depends on; each way is tried in turn, the engine's own loopback first. */
	bool got_version = false;
	{
		static const struct { unsigned sampling; bool flow; } ways[] = { { 16, true }, { 16, false }, { 32, true }, { 32, false } };
		bool answered = false;

		hakios_say("bt-uart: QUP HW version %#x\n", rd(wrapper + 4));
		if (uart_preinit) {
			/* Log any unsolicited bytes emitted by WCN786x during power-on boot before first EDL command. */
			uint8_t byte;
			unsigned boot_bytes = 0;
			uint64_t dl = now_us() + 10000;

			while (boot_bytes < 64 && receive_byte(&byte, dl)) {
				hakios_say("bt-uart: boot-rx[%u] = %#x\n", boot_bytes++, byte);
			}
			if (boot_bytes > 0) {
				hakios_say("bt-uart: captured %u unsolicited boot byte(s)\n", boot_bytes);
			}
		}
		if (W->enable_spmi_bus != 0) {
			/*
			 * WCN786x ("Ganges") ROM expects EDL_PATCH_GETVER FIRST (sending HCI_Reset first wedges its
			 * EDL parser). UART + SE+0x240=0x431c + loopback were already set up before BT_EN rose.
			 */
			active_qca_baud = 0;
			uart_state("after setup");
			hakios_say("bt-uart: sending direct Qualcomm EDL_PATCH_GETVER\n");
			if (transmit(getver, sizeof(getver)) && wait_event(true)) {
				answered = true;
				got_version = true;
				uart_state("getver answered");
			} else if (bt_retoggle_ganges(rcg_changed)) {
				answered = true;
				got_version = true;
				uart_state("retoggle getver answered");
			} else {
				uart_loopback_rate("ganges-diag");
				uart_tx_pin_probe();
			}
		}
		for (unsigned w = 0; W->enable_spmi_bus == 0 && w < sizeof(ways) / sizeof(ways[0]) && !answered; w++) {
			if (w > 0) {
				uart_stop_rx();
			}
			if (!uart_init(ways[w].sampling, ways[w].flow)) {
				goto failed;
			}
			uart_state("after setup");
			uart_loopback();
			hakios_say("bt-uart: sending HCI_Reset\n");
			answered = transmit(reset, sizeof(reset)) && wait_event(false);
			uart_state(answered ? "answered" : "no answer");
		}
		if (!answered) {
			goto failed;
		}
	}
	if (!got_version) {
		hakios_say("bt-uart: sending Qualcomm EDL_PATCH_GETVER\n");
		if (!transmit(getver, sizeof(getver)) || !wait_event(true)) {
			goto failed;
		}
	}
	if (mode == 2 && W->rampatch != NULL && fw) {
		if (!firmware()) {
			hakios_say("bt-uart: the firmware was not taken\n");
			goto failed;
		}
		hakios_say("bt-uart: identification complete; the firmware taken\n");
	} else {
		hakios_say("bt-uart: identification complete; no firmware downloaded%s\n", mode != 2 ? "" : W->rampatch == NULL ?
		    " (bluetooth { } names none: the controller runs its ROM)" : " (bt_fw=0)");
	}
	if (mode == 2) {
		int error = board_bt_start(&qualcomm_uart);

		if (error != 0) {
			hakios_say("bt-uart: not handed to Darwin (%d)\n", error);
			goto failed;
		}
		hakios_say("bt-uart: the controller is Darwin's from here on\n");
	}
	goto done;
 failed:
	hakios_say("bt-uart: bring-up stopped; powering down\n");
	bt_cleanup();
 done:
	hakios_say("bt-uart: done\n");
	if (return_after != 0 && mode != 2) {
		hakios_say("bt-uart: bt_return=1: returning to loader\n");
		loader_return();
	}
	thread_terminate(current_thread());
}

void
hakios_bt_uart_init(void)
{
	int mode = 0;
	thread_t thread;

	/* boot-arg bt=-1: read and log only; bt=1: power, UART and HCI identification; bt=2: then the controller
	 * Darwin's (bluetoothd's); bt=0/absent: off. */
	if (!PE_parse_boot_argn("bt", &mode, sizeof(mode)) || (mode != -1 && mode != 1 && mode != 2)) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_BLUETOOTH_WCN_UART)) {
		hakios_say("bt-uart: board.dts lists no \"bluetooth-wcn-uart\" feature\n");
		return;
	}
	const struct hakios_board *b = hakios_board();

	if (!W->serial_engine || !W->wrapper || !W->supply_count || W->supply_count > 8 || !W->rf_clock ||
	    !b->clocks.gcc || !b->pins.tlmm || !b->rpmh.rsc || !b->rpmh.cmd_db || !b->spmi.channels ||
	    (W->enable_spmi_bus == 1 && b->spmi.channel_map != 0 && !b->spmi.cnfg1)) {
		hakios_say("bt-uart: incomplete bluetooth { }, clocks { }, pins { }, rpmh { } or spmi { }\n");
		return;
	}
	if (kernel_thread_start(bt_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
