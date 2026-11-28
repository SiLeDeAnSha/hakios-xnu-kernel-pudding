/*
 * Host unit tests for Qualcomm PMIH010x HV-Haptics driver (drivers/board/haptic_qcom.c)
 * against the SPMI v8 dual-bus arbiter model (workbench/spmi_model.h).
 *
 *   haptic_qcom_test SCENARIO
 */
#include <pthread.h>
#include <unistd.h>

#include "fakekernel.h"
#include "spmi_model.h"

extern char log_text[];

static pthread_mutex_t spmi_bus_lck = PTHREAD_MUTEX_INITIALIZER;
void hakios_spmi_lock(void) { pthread_mutex_lock(&spmi_bus_lck); }
void hakios_spmi_unlock(void) { pthread_mutex_unlock(&spmi_bus_lck); }

uint32_t hakios_test_rd(vm_offset_t address) { return spmi_model_rd(address); }
void hakios_test_wr(vm_offset_t address, uint32_t value) { spmi_model_wr(address, value); }
vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }

static unsigned ready_calls, gone_calls, return_calls;
void HakiosHapticsReady(void) { ready_calls++; }
void HakiosHapticsGone(void) { gone_calls++; }
void loader_return(void) { return_calls++; }

#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/haptic_qcom.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static struct spmi_peripheral hap_cfg = { .id = 0x7f0, .bus = 1 };
static struct spmi_peripheral hap_ptn = { .id = 0x7f1, .bus = 1 };
static struct spmi_peripheral hap_bst = { .id = 0x7f2, .bus = 1 };
static struct spmi_peripheral bus0_pon = { .id = 0x013, .bus = 0 };

static uint8_t fifo_seen[64];
static unsigned fifo_count;
static uint8_t max_vmax_written;
static bool en_seen_high, play_seen_high;
static bool inject_fault_on_play;

static void
cfg_written(struct spmi_peripheral *p, uint8_t reg, uint8_t value)
{
	p->reg[reg] = value;
	if (reg == HAP_CFG_VMAX && value > max_vmax_written) {
		max_vmax_written = value;
	}
	if (reg == HAP_CFG_EN_CTL && (value & HAPTICS_EN_BIT)) {
		en_seen_high = true;
	}
	if (reg == HAP_CFG_SPMI_PLAY) {
		if (value & PLAY_EN_BIT) {
			play_seen_high = true;
			p->reg[HAP_CFG_HPWR_INTF] = HPWR_READY;
			if (inject_fault_on_play) {
				p->reg[HAP_CFG_FAULT_STATUS] = FAULT_SC_BIT;
			}
		} else {
			p->reg[HAP_CFG_HPWR_INTF] = HPWR_DISABLED;
		}
	}
	if (reg == HAP_CFG_FAULT_CLR) {
		p->reg[HAP_CFG_FAULT_STATUS] = 0;
	}
}

static void
ptn_written(struct spmi_peripheral *p, uint8_t reg, uint8_t value)
{
	p->reg[reg] = value;
	if ((reg >= HAP_PTN_FIFO_DIN_0 && reg < HAP_PTN_FIFO_DIN_0 + 4) || reg == HAP_PTN_FIFO_DIN_1B) {
		if (fifo_count < sizeof(fifo_seen)) {
			fifo_seen[fifo_count++] = value;
		}
	}
}

static void
setup_pudding(void)
{
	const struct hakios_board *b;

	board = "pudding";
	b = hakios_board();
	spmi.core = b->spmi.core;
	spmi.channel_map = b->spmi.channel_map;
	spmi.cnfg = b->spmi.cnfg;
	spmi.cnfg1 = b->spmi.cnfg1;
	spmi.observer = b->spmi.observer;
	spmi.channels = b->spmi.channels;
	spmi.ee = b->spmi.ee;
	spmi.version = 0x80000000;
	spmi.bus_channels[0] = 24;
	spmi.bus_channels[1] = 20;

	/* Bus 0 PON peripheral */
	bus0_pon.reg[0x04] = 0x01;
	spmi_channel(5, &bus0_pon, 0);

	/* Bus 1 PMIH010x HAP530_HV (0xf000, 0xf100, 0xf200) */
	hap_cfg.reg[HAP_CFG_REVISION1] = 0x00;
	hap_cfg.reg[HAP_CFG_REVISION2] = HAP_REV_HAP530_HV;
	hap_cfg.reg[HAP_CFG_TYPE] = 0x21;
	hap_cfg.reg[HAP_CFG_SUBTYPE] = 0x0a;
	hap_cfg.reg[HAP_CFG_HW_CONFIG] = HW_CONFIG_HV_BIT;
	hap_cfg.reg[HAP_CFG_HPWR_INTF] = HPWR_DISABLED;
	hap_cfg.reg[HAP_CFG_TLRA_OL_HIGH] = 0x04;
	hap_cfg.reg[HAP_CFG_TLRA_OL_LOW] = 0x76;
	hap_cfg.written = cfg_written;

	hap_ptn.reg[HAP_PTN_REVISION1] = 0x00;
	hap_ptn.reg[HAP_PTN_REVISION2] = HAP_REV_HAP530_HV;
	hap_ptn.reg[HAP_PTN_TYPE] = 0x21;
	hap_ptn.reg[HAP_PTN_SUBTYPE] = 0x0b;
	hap_ptn.reg[HAP_PTN_FIFO_READY_STS] = FIFO_READY_BIT;
	hap_ptn.written = ptn_written;

	hap_bst.reg[HAP_BOOST_REVISION1] = 0x02;
	hap_bst.reg[HAP_BOOST_REVISION2] = 0x00;
	hap_bst.reg[HAP_BOOST_TYPE] = 0x21;
	hap_bst.reg[HAP_BOOST_SUBTYPE] = 0x0c;

	spmi_channel(24 + 4, &hap_cfg, 0);
	spmi_channel(24 + 5, &hap_ptn, 0);
	spmi_channel(24 + 6, &hap_bst, 0);
}

static void
wait_done(void)
{
	for (unsigned i = 0; i < 400 && !logged("haptic_qcom: done"); i++) {
		usleep(2000);
	}
}

static void
probe_readonly_and_return(void)
{
	setup_pudding();
	boot_args = "haptic=1 haptic_return=1";
	hakios_haptic_qcom_init();
	wait_done();
	CHECK(logged("HAP530_HV/PMIH010x"), "identified PMIH010x: %s", log_text);
	CHECK(logged("bus1 ch=4 (apid=28)"), "dumped bus1 chnl_map: %s", log_text);
	CHECK(spmi.writes == 0 && hap_cfg.writes == 0 && hap_ptn.writes == 0, "zero PMIC writes in haptic=1 (%u)", spmi.writes);
	CHECK(return_calls == 1, "haptic_return=1 called loader_return (%u)", return_calls);
	CHECK(spmi.elsewhere == 0 && spmi.past_the_table == 0, "clean arbiter accesses");
}

static void
calibration_check(void)
{
	setup_pudding();
	boot_args = "haptic=2";
	hakios_haptic_qcom_init();
	wait_done();
	CHECK(logged("cal check: tlra_ol=5710 us"), "read TLRA_OL: %s", log_text);
	CHECK(logged("write ownership HAP_CFG=ours HAP_PTN=ours"), "verified ownership: %s", log_text);
	CHECK(spmi.writes == 0, "zero PMIC writes in haptic=2 (%u)", spmi.writes);
}

static void
safe_pulse_test(void)
{
	setup_pudding();
	boot_args = "haptic=3";
	hakios_haptic_qcom_init();
	wait_done();
	CHECK(en_seen_high && play_seen_high, "enabled and played pulse");
	CHECK(max_vmax_written == 1250 / 50, "vmax strictly 1250 mV (0x%02x)", max_vmax_written);
	CHECK(fifo_count == 4 && fifo_seen[0] == 0x7f && fifo_seen[3] == 0x7f, "4-sample FIFO pulse written (%u)", fifo_count);
	CHECK((spmi_get(&hap_cfg, HAP_CFG_EN_CTL) & HAPTICS_EN_BIT) == 0, "EN_CTL disabled after pulse");
	CHECK((spmi_get(&hap_cfg, HAP_CFG_SPMI_PLAY) & PLAY_EN_BIT) == 0, "SPMI_PLAY cleared after pulse");
	CHECK(bus0_pon.writes == 0, "bus 0 untouched");
	CHECK(spmi.elsewhere == 0 && spmi.past_the_table == 0, "clean arbiter accesses");
}

static void
fault_triggers_emergency_stop(void)
{
	setup_pudding();
	inject_fault_on_play = true;
	boot_args = "haptic=3";
	hakios_haptic_qcom_init();
	wait_done();
	CHECK(broken, "driver marked broken on SC fault");
	CHECK(logged("SHORT-CIRCUIT"), "logged SC fault: %s", log_text);
	CHECK((spmi_get(&hap_cfg, HAP_CFG_EN_CTL) & HAPTICS_EN_BIT) == 0, "EN_CTL forced off on fault");
	CHECK((spmi_get(&hap_cfg, HAP_CFG_SPMI_PLAY) & PLAY_EN_BIT) == 0, "SPMI_PLAY forced off on fault");
}

static void
darwin_service_and_quiesce(void)
{
	setup_pudding();
	boot_args = "haptic=5 haptic_tap_gain=0x50";
	hakios_haptic_qcom_init();
	for (unsigned i = 0; i < 400 && ready_calls == 0; i++) {
		usleep(2000);
	}
	CHECK(ready_calls == 1, "HakiosHapticsReady() called");
	hakios_haptic_qcom_pretend(20000);
	for (unsigned i = 0; i < 200 && taps == 0; i++) {
		usleep(2000);
	}
	CHECK(taps >= 1 && fifo_count >= 2, "Darwin tap triggered 2-cycle FIFO click (taps=%u fifo=%u)", taps, fifo_count);
	CHECK(max_vmax_written <= 1250 / 50, "vmax capped <= 1250 mV");
	hakios_haptic_qcom_quiesce();
	CHECK((spmi_get(&hap_cfg, HAP_CFG_EN_CTL) & HAPTICS_EN_BIT) == 0, "quiesce forced EN_CTL=0");
	CHECK((spmi_get(&hap_cfg, HAP_CFG_SPMI_PLAY) & PLAY_EN_BIT) == 0, "quiesce forced SPMI_PLAY=0");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "probe_readonly_and_return", probe_readonly_and_return },
		{ "calibration_check", calibration_check },
		{ "safe_pulse_test", safe_pulse_test },
		{ "fault_triggers_emergency_stop", fault_triggers_emergency_stop },
		{ "darwin_service_and_quiesce", darwin_service_and_quiesce },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-30s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
