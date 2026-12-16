/*
 * SM8845 / SM8850 CPU performance over SCMI.
 * Transport adapted from hakios-sm8845 (805567b), macan power driver; dynamic governor & TSENS v2
 * thermal protection modeled on proven Xiaomi 17 SM8850 measurements (pandora_cpu.c).
 *
 *   scmi_perf=1   the levels and limits are logged, nothing changed (thermal=2 is given no domain)
 *   scmi_perf=2   each domain is pinned to its highest level
 *   scmi_perf=3   dynamic 16 ms schedutil-like governor over SCMI Fast Channels + SM8850 TSENS v2
 *                 die-temperature throttling (caps overdrive, drops idle cores to 384/768 MHz,
 *                 and smoothly caps frequencies when die temperature exceeds 78 C)
 *
 * board/thermal.c uses hakios_scmi_perf_domain() and hakios_scmi_perf_set() when the SoC has no EPSS.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include <sys/systm.h>

extern bool ml_cpu_idle_time(int cpu_id, uint64_t *idle);
extern void sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores);

#define SCMI_SHMEM_SIZE 0x80UL
#define SCMI_MAILBOX_SIZE 0x1000UL
#define SCMI_WORDS        ((SCMI_SHMEM_SIZE - 0x1c) / 4)
#define SCMI_PERF               0x13
#define SCMI_VERSION            0x0
#define SCMI_ATTRIBUTES         0x1
#define SCMI_PERF_DOMAIN_ATTRIBUTES 0x3
#define SCMI_PERF_LIMITS_GET    0x6
#define SCMI_PERF_LEVEL_SET     0x7
#define SCMI_PERF_LEVEL_GET     0x8
#define SCMI_PERF_DESCRIBE_FC   0xb
#define SCMI_DOMAINS_MAX  4

static vm_offset_t scmi_shmem, scmi_mailbox;
static uint32_t scmi_token, scmi_doorbell;
static unsigned scmi_domains;                   /* domains with their level, limits and level indexing known */
static unsigned scmi_handed;                    /* of those, the ones thermal=2 may set: scmi_perf=2's, once raised */
static uint32_t scmi_found[SCMI_DOMAINS_MAX], scmi_top[SCMI_DOMAINS_MAX], scmi_now[SCMI_DOMAINS_MAX];
static uint32_t scmi_sustained[SCMI_DOMAINS_MAX]; /* sustained_perf_level from PERFORMANCE_DOMAIN_ATTRIBUTES */
static uint32_t scmi_floor[SCMI_DOMAINS_MAX];   /* the level found, or the firmware's lowest if that is higher */
static struct {
	bool        valid;
	vm_offset_t reg;
	bool        has_db;
	vm_offset_t db_reg;
	uint32_t    db_set;
	uint32_t    db_preserve;
} scmi_fc_set[SCMI_DOMAINS_MAX];
static volatile bool scmi_leaving;
static bool scmi_gov_active;
static LCK_GRP_DECLARE(scmi_lock_group, "hakios-scmi-perf");
static LCK_MTX_DECLARE(scmi_lock, &scmi_lock_group);   /* one message on the channel at a time */
static int scmi_query(uint32_t message, const uint32_t *in, unsigned nin, uint32_t *out, unsigned nout, unsigned *nanswer);

/* ---- SM8850 (pudding) frequency tables & TSENS v2 thermal monitors (scmi_perf=3) --------------- */

static const uint32_t sm8850_khz0[28] = {
	384000, 537600, 691200, 787200, 883200, 998400, 1113600, 1228800, 1324800, 1440000,
	1555200, 1670400, 1785600, 1900800, 1996800, 2112000, 2227200, 2361600, 2496000, 2611200,
	2745600, 2899200, 3033600, 3187200, 3302400, 3398400, 3513600, 3628800,
};
static const uint32_t sm8850_khz1[27] = {
	768000, 883200, 1017600, 1132800, 1267200, 1382400, 1497600, 1632000, 1747200, 1862400,
	1977600, 2112000, 2227200, 2438400, 2668800, 2880000, 3129600, 3398400, 3648000, 3763200,
	3859200, 3974400, 4070400, 4185600, 4262400, 4339200, 4396800,
};

static const struct {
	uint64_t    tm_phys;
	uint32_t    first;
	uint32_t    count;
	const char *name;
} sm8850_tsens[4] = {
	{ 0x0c22a000ull, 0,  12, "little" },
	{ 0x0c22c000ull, 0,  4,  "big" },
	{ 0x0c22e000ull, 0,  11, "gpu" },
	{ 0x0c22e000ull, 11, 1,  "ddr" },
};
static vm_offset_t sm8850_tsens_va[4];

#define SCMI_GOV_MS             16u     /* 16 ms load sampling window */
#define SCMI_T_STEP_START       720     /* 72.0 C: smoothly step down max level (1 step/sec) */
#define SCMI_T_STEP_CLEAR       660     /* 66.0 C: recover max level */
#define SCMI_T_HEAVY            800     /* 80.0 C: heavy cool clamp (1.56 GHz / 1.38 GHz) */
#define SCMI_T_EMERG            880     /* 88.0 C: strong clamp + shed hot non-0 cores */
#define SCMI_T_EMERG_CLEAR      780     /* 78.0 C: restore shed cores */

/* ---- SM8850 PSCI Core Retention (CPU_SUSPEND 0x4, modeled on pandora_cpu_idle.c) ------------ */

#define HAKIOS_PSCI_STATE_RET   0x4u
static uint64_t psci_ret_res[2];        /* min-residency in mach time: [0] little, [1] big */
static volatile int psci_idle_mode;     /* 0 = WFI only, 1 = PSCI core retention */
static uint64_t psci_ret_cnt[8], psci_wfi_cnt[8], psci_fail_cnt[8];
static volatile int32_t psci_last_err;

static int32_t
psci_smc_call(uint64_t fn, uint64_t arg1)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = arg1;
	register uint64_t x2 __asm__("x2") = 0;
	register uint64_t x3 __asm__("x3") = 0;

	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : :
	    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
	    "x14", "x15", "x16", "x17", "cc", "memory");
	return (int32_t)x0;
}

void hakios_psci_idle_wfi(unsigned cpu, uint64_t pop);
void
hakios_psci_idle_wfi(unsigned cpu, uint64_t pop)
{
	if (cpu < 8u && __atomic_load_n(&psci_idle_mode, __ATOMIC_ACQUIRE) == 1) {
		uint64_t now = mach_absolute_time();
		unsigned big = ((__builtin_arm_rsr64("MPIDR_EL1") >> 16) & 0xffu) != 0 ? 1u : 0u;

		if (pop > now && pop - now >= psci_ret_res[big]) {
			int32_t r = psci_smc_call(0xC4000001ULL, HAKIOS_PSCI_STATE_RET);

			if (r == 0) {
				psci_ret_cnt[cpu]++;
				return;
			}
			psci_last_err = r;
			if (++psci_fail_cnt[cpu] >= 8) {
				__atomic_store_n(&psci_idle_mode, 0, __ATOMIC_RELAXED);
			}
		}
	}
	if (cpu < 8u) {
		psci_wfi_cnt[cpu]++;
	}
	__builtin_arm_wfi();
}

static void
psci_idle_enable(void)
{
	uint32_t want = 1;
	uint32_t ver = (uint32_t)psci_smc_call(0x84000000ULL, 0);
	int32_t feat = psci_smc_call(0x8400000AULL, 0xC4000001ULL);

	(void)PE_parse_boot_argn("psci_idle", &want, sizeof(want));
	nanoseconds_to_absolutetime(560000ull, &psci_ret_res[0]);
	nanoseconds_to_absolutetime(686000ull, &psci_ret_res[1]);
	if (want != 0 && feat >= 0) {
		__atomic_store_n(&psci_idle_mode, 1, __ATOMIC_RELEASE);
	}
	hakios_say("scmi-perf: PSCI %u.%u CPU_SUSPEND feat=%#x -> core retention %s (state %#x)\n",
	    ver >> 16, ver & 0xffffu, (uint32_t)feat,
	    psci_idle_mode ? "ON" : "off (WFI only)", HAKIOS_PSCI_STATE_RET);
}

static int32_t
tsens_max_of(uint32_t grp, uint32_t first, uint32_t count)
{
	int32_t best = INT32_MIN;

	if (grp >= 4 || sm8850_tsens_va[grp] == 0) {
		return best;
	}
	for (uint32_t s = first; s < first + count; s++) {
		uint32_t v = *(volatile uint32_t *)(sm8850_tsens_va[grp] + 0xa0u + s * 4u);

		if ((v & (1u << 21)) == 0) {
			continue;
		}
		int32_t t = (int32_t)(v << 20) >> 20;

		if (t > best) {
			best = t;
		}
	}
	return best;
}

static bool
scmi_probe_fc(uint32_t domain)
{
	uint32_t fc_in[2] = { domain, SCMI_PERF_LEVEL_SET }, fc_out[12] = { 0 };
	unsigned words = 0;
	int fc_st;

	if (domain >= SCMI_DOMAINS_MAX) {
		return false;
	}
	if (scmi_fc_set[domain].valid) {
		return true;
	}
	lck_mtx_lock(&scmi_lock);
	fc_st = scmi_query(SCMI_PERF_DESCRIBE_FC, fc_in, 2, fc_out, 12, &words);
	lck_mtx_unlock(&scmi_lock);
	if (fc_st != 0 || words < 5) {
		return false;
	}
	uint64_t fc_addr = (uint64_t)fc_out[2] | ((uint64_t)fc_out[3] << 32);
	uint64_t db_addr = words >= 7 ? ((uint64_t)fc_out[5] | ((uint64_t)fc_out[6] << 32)) : 0;
	uint32_t db_set = words >= 8 ? fc_out[7] : 0;
	uint32_t db_pres = words >= 10 ? fc_out[9] : 0;
	bool has_db = (fc_out[0] & 1u) != 0 && db_addr != 0;

	hakios_say("scmi-perf: domain %u fastchannel SET: attr %#x addr %#llx db %#llx set %#x pres %#x\n",
	    domain, fc_out[0], fc_addr, db_addr, db_set, db_pres);
	if (fc_addr == 0 || fc_out[4] != 4) {
		return false;
	}
	vm_offset_t reg = ml_io_map(fc_addr, 4);
	vm_offset_t db_reg = has_db ? ml_io_map(db_addr, 4) : 0;

	if (reg == 0 || (has_db && db_reg == 0)) {
		return false;
	}
	scmi_fc_set[domain].valid = true;
	scmi_fc_set[domain].reg = reg;
	scmi_fc_set[domain].has_db = has_db;
	scmi_fc_set[domain].db_reg = db_reg;
	scmi_fc_set[domain].db_set = db_set;
	scmi_fc_set[domain].db_preserve = db_pres;
	return true;
}

static void
scmi_fc_write(uint32_t domain, uint32_t level)
{
	*(volatile uint32_t *)scmi_fc_set[domain].reg = level;
	hakios_barrier();
	if (scmi_fc_set[domain].has_db) {
		uint32_t v = *(volatile uint32_t *)scmi_fc_set[domain].db_reg;

		*(volatile uint32_t *)scmi_fc_set[domain].db_reg =
		    (v & scmi_fc_set[domain].db_preserve) | scmi_fc_set[domain].db_set;
		hakios_barrier();
	}
}

static int
scmi_set_any(uint32_t domain, uint32_t level)
{
	if (domain >= scmi_domains) {
		return -1;
	}
	if (scmi_fc_set[domain].valid) {
		scmi_fc_write(domain, level);
		scmi_now[domain] = level;
		return 0;
	}
	uint32_t in[2] = { domain, level };
	unsigned words = 0;
	int status;

	lck_mtx_lock(&scmi_lock);
	status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
	if (status == 0) {
		scmi_now[domain] = level;
	}
	lck_mtx_unlock(&scmi_lock);
	return status;
}

static void
scmi_gov_thread(__unused void *param, __unused wait_result_t wr)
{
	const ml_topology_info_t *topo = ml_get_topology_info();
	uint32_t ncpus = topo != NULL ? MIN(topo->num_cpus, 8u) : 8u;
	uint64_t idle_prev[8] = { 0 }, stamp, last_log, log_interval;
	uint32_t dom_first[2] = { 0, 6 }, dom_cnt[2] = { 6, 2 };
	const uint32_t *dom_khz[2] = { sm8850_khz0, sm8850_khz1 };
	uint32_t dom_n[2] = { 28, 27 };
	uint32_t dom_active_floor[2] = { 5, 3 }; /* 998 MHz / 1.13 GHz active floor, drops to 0 when quiet */
	uint32_t dom_default_cap[2] = { 23, 18 }; /* 3.11 GHz / 3.19 GHz cool ceiling (override via scmi_cap0=/scmi_cap1=) */
	uint32_t dom_top[2], dom_lvl[2], dom_tcap[2] = { UINT32_MAX, UINT32_MAX };
	uint32_t dom_quiet[2] = { 0, 0 }, dom_down[2] = { 0, 0 }, dom_want_down[2] = { 0, 0 };
	uint32_t dom_changes[2] = { 0, 0 };
	uint64_t dom_busy_sum[2] = { 0, 0 }, dom_khz_sum[2] = { 0, 0 }, dom_wins[2] = { 0, 0 };
	uint64_t cpu_busy_sum[8] = { 0 }, cpu_wins = 0, last_ret_total = 0, last_wfi_total = 0;
	uint32_t shed_mask = 0;

	(void)PE_parse_boot_argn("scmi_cap0", &dom_default_cap[0], sizeof(dom_default_cap[0]));
	(void)PE_parse_boot_argn("scmi_cap1", &dom_default_cap[1], sizeof(dom_default_cap[1]));
	psci_idle_enable();

	/* Map SM8850 TSENS v2 TM blocks for live die temperature monitoring. */
	for (unsigned g = 0; g < 4; g++) {
		sm8850_tsens_va[g] = ml_io_map(sm8850_tsens[g].tm_phys, 0x1000);
	}
	for (uint32_t d = 0; d < 2 && d < scmi_domains; d++) {
		uint32_t max_idx = dom_n[d] - 1;
		uint32_t sus = scmi_sustained[d];
		uint32_t hw_cap = (sus > 0 && sus <= max_idx) ? sus : MIN(scmi_top[d], max_idx);

		dom_top[d] = MIN(dom_default_cap[d], hw_cap);
		dom_lvl[d] = MIN(dom_active_floor[d], dom_top[d]);
		(void)scmi_set_any(d, dom_lvl[d]);
		hakios_say("scmi-perf: gov domain %u (cpus %u..%u, %s): %u..%u MHz, active_floor=%u (%u MHz), cap=%u (%u MHz)\n",
		    d, dom_first[d], dom_first[d] + dom_cnt[d] - 1,
		    scmi_fc_set[d].valid ? "fastchannel" : "mailbox",
		    dom_khz[d][0] / 1000u, dom_khz[d][dom_top[d]] / 1000u,
		    dom_active_floor[d], dom_khz[d][dom_active_floor[d]] / 1000u,
		    dom_top[d], dom_khz[d][dom_top[d]] / 1000u);
	}
	for (uint32_t c = 0; c < ncpus; c++) {
		(void)ml_cpu_idle_time((int)c, &idle_prev[c]);
	}
	stamp = last_log = mach_absolute_time();
	nanoseconds_to_absolutetime(5ull * NSEC_PER_SEC, &log_interval);

	for (uint64_t round = 0; !__atomic_load_n(&scmi_leaving, __ATOMIC_RELAXED); round++) {
		delay_for_interval(SCMI_GOV_MS, NSEC_PER_MSEC);
		if (__atomic_load_n(&scmi_leaving, __ATOMIC_RELAXED)) {
			break;
		}
		uint64_t now = mach_absolute_time();
		uint64_t span = now > stamp ? (now - stamp) : 1;
		uint32_t busy_pm[8] = { 0 };

		stamp = now;
		for (uint32_t c = 0; c < ncpus; c++) {
			uint64_t idle = 0, di;

			if (!ml_cpu_idle_time((int)c, &idle)) {
				continue;
			}
			di = idle >= idle_prev[c] ? (idle - idle_prev[c]) : 0;
			idle_prev[c] = idle;
			busy_pm[c] = di >= span ? 0u : (uint32_t)(1000ull - di * 1000ull / span);
			cpu_busy_sum[c] += busy_pm[c];
		}
		cpu_wins++;

		/* Every ~1000 ms (62 * 16 ms): read SM8850 TSENS v2 junction temps and update thermal level caps. */
		if ((round % 62u) == 0) {
			int32_t hot[2] = { INT32_MIN, INT32_MIN };
			uint32_t next_shed = shed_mask;

			for (uint32_t c = 0; c < ncpus; c++) {
				int32_t t = c < 6 ? tsens_max_of(0, 2u * c, 2u) : tsens_max_of(1, 2u * (c - 6u), 2u);
				uint32_t d = c < 6 ? 0u : 1u;

				if (t == INT32_MIN) {
					continue;
				}
				if (t > hot[d]) {
					hot[d] = t;
				}
				if (c != 0 && t >= SCMI_T_EMERG) {
					next_shed |= (1u << c);
				} else if (t < SCMI_T_EMERG_CLEAR) {
					next_shed &= ~(1u << c);
				}
			}
			for (uint32_t d = 0; d < 2 && d < scmi_domains; d++) {
				uint32_t cap = dom_tcap[d];

				if (hot[d] == INT32_MIN) {
					continue;
				}
				if (hot[d] >= SCMI_T_EMERG) {
					cap = d == 0 ? 6u : 1u; /* 1.11 GHz / 883 MHz strong cool clamp */
				} else if (hot[d] >= SCMI_T_HEAVY) {
					uint32_t cool_lvl = d == 0 ? 10u : 5u; /* 1.56 GHz / 1.38 GHz */
					uint32_t from = MIN(cap, dom_lvl[d]);
					cap = from > 0 ? MIN(from - 1u, cool_lvl) : 0u;
				} else if (hot[d] >= SCMI_T_STEP_START) {
					uint32_t gentle_floor = d == 0 ? 12u : 8u; /* ~1.80 GHz / ~1.84 GHz */
					uint32_t from = MIN(cap, dom_lvl[d]);
					cap = from > gentle_floor ? (from - 1u) : gentle_floor;
				} else if (hot[d] < SCMI_T_STEP_CLEAR && cap != UINT32_MAX) {
					cap = (cap + 1u >= dom_top[d]) ? UINT32_MAX : (cap + 1u);
				}
				dom_tcap[d] = cap;
			}
			if (next_shed != shed_mask) {
				uint32_t all_mask = (1u << ncpus) - 1u;

				shed_mask = next_shed;
				sched_perfcontrol_update_recommended_cores((all_mask & ~shed_mask) | 1u);
				hakios_say("scmi-perf: thermal core-shed mask=%#x (little=%d.%dC big=%d.%dC)\n",
				    shed_mask, hot[0] / 10, (hot[0] < 0 ? -hot[0] : hot[0]) % 10,
				    hot[1] / 10, (hot[1] < 0 ? -hot[1] : hot[1]) % 10);
			}
		}

		/* Per-domain schedutil frequency scaling (1.25x busiest core, immediate up, 4-window down). */
		for (uint32_t d = 0; d < 2 && d < scmi_domains; d++) {
			uint32_t busiest = 0;

			for (uint32_t c = dom_first[d]; c < dom_first[d] + dom_cnt[d] && c < ncpus; c++) {
				if (busy_pm[c] > busiest) {
					busiest = busy_pm[c];
				}
			}
			dom_busy_sum[d] += busiest;
			dom_khz_sum[d] += dom_khz[d][dom_lvl[d]];
			dom_wins[d]++;

			uint64_t need = (uint64_t)dom_khz[d][dom_lvl[d]] * busiest * 5ull / 4000ull;
			if (busiest >= 900u && need < 2ull * dom_khz[d][dom_lvl[d]]) {
				need = 2ull * dom_khz[d][dom_lvl[d]];
			}
			dom_quiet[d] = busiest < 100u ? (dom_quiet[d] + 1u) : 0u;
			uint32_t top = MIN(dom_top[d], dom_tcap[d]);
			uint32_t flr = dom_quiet[d] >= 12u ? 0u : MIN(dom_active_floor[d], top);
			uint32_t want = flr;

			while (want < top && dom_khz[d][want] < need) {
				want++;
			}
			if (dom_lvl[d] > top) {
				dom_down[d] = 0;
			} else if (want > dom_lvl[d]) {
				dom_down[d] = 0;
			} else if (want < dom_lvl[d]) {
				dom_want_down[d] = dom_down[d] != 0 ? MAX(want, dom_want_down[d]) : want;
				if (++dom_down[d] < 4u) {
					continue;
				}
				want = MIN(dom_want_down[d], top);
				dom_down[d] = 0;
			} else {
				dom_down[d] = 0;
				continue;
			}
			if (want != dom_lvl[d] && scmi_set_any(d, want) == 0) {
				dom_lvl[d] = want;
				dom_changes[d]++;
			}
		}

		if (now - last_log >= log_interval) {
			int32_t t0 = tsens_max_of(0, 0, 12), t1 = tsens_max_of(1, 0, 4);
			int32_t tg = tsens_max_of(2, 0, 11), td = tsens_max_of(3, 11, 1);
			uint64_t ret_tot = 0, wfi_tot = 0;

			for (unsigned c = 0; c < 8; c++) {
				ret_tot += psci_ret_cnt[c];
				wfi_tot += psci_wfi_cnt[c];
			}
			last_log = now;
			hakios_say("scmi-perf: gov d0=%uMHz(lvl%u,busy%u%%,cap%d) d1=%uMHz(lvl%u,busy%u%%,cap%d) "
			    "temp little=%d.%dC big=%d.%dC gpu=%d.%dC ddr=%d.%dC ret=%llu wfi=%llu "
			    "cpu%%=%u,%u,%u,%u,%u,%u|%u,%u\n",
			    dom_wins[0] ? (uint32_t)(dom_khz_sum[0] / dom_wins[0] / 1000u) : 0u, dom_lvl[0],
			    dom_wins[0] ? (uint32_t)(dom_busy_sum[0] / dom_wins[0] / 10u) : 0u,
			    dom_tcap[0] == UINT32_MAX ? -1 : (int)dom_tcap[0],
			    dom_wins[1] ? (uint32_t)(dom_khz_sum[1] / dom_wins[1] / 1000u) : 0u, dom_lvl[1],
			    dom_wins[1] ? (uint32_t)(dom_busy_sum[1] / dom_wins[1] / 10u) : 0u,
			    dom_tcap[1] == UINT32_MAX ? -1 : (int)dom_tcap[1],
			    t0 == INT32_MIN ? 0 : t0 / 10, t0 == INT32_MIN ? 0 : (t0 < 0 ? -t0 : t0) % 10,
			    t1 == INT32_MIN ? 0 : t1 / 10, t1 == INT32_MIN ? 0 : (t1 < 0 ? -t1 : t1) % 10,
			    tg == INT32_MIN ? 0 : tg / 10, tg == INT32_MIN ? 0 : (tg < 0 ? -tg : tg) % 10,
			    td == INT32_MIN ? 0 : td / 10, td == INT32_MIN ? 0 : (td < 0 ? -td : td) % 10,
			    ret_tot - last_ret_total, wfi_tot - last_wfi_total,
			    cpu_wins ? (unsigned)(cpu_busy_sum[0] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[1] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[2] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[3] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[4] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[5] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[6] / cpu_wins / 10u) : 0u,
			    cpu_wins ? (unsigned)(cpu_busy_sum[7] / cpu_wins / 10u) : 0u);
			last_ret_total = ret_tot;
			last_wfi_total = wfi_tot;
			cpu_wins = 0;
			for (unsigned c = 0; c < 8; c++) {
				cpu_busy_sum[c] = 0;
			}
			for (uint32_t d = 0; d < 2; d++) {
				dom_busy_sum[d] = dom_khz_sum[d] = dom_wins[d] = 0;
				dom_changes[d] = 0;
			}
		}
	}
	scmi_gov_active = false;
	thread_terminate(current_thread());
}

static volatile uint32_t *
scmi_word(unsigned offset)
{
	return (volatile uint32_t *)(scmi_shmem + offset);
}

static void
scmi_ring(void)
{
	hakios_barrier();
	*(volatile uint32_t *)(scmi_mailbox + scmi_doorbell) = 1;
	hakios_barrier();
}

/*
 * One SCMI message of the performance protocol. Returns the SCMI status (0: success), or -100 and
 * below when the channel did not answer; `out` gets the answer's words after the status. -100: nothing
 * was sent (the channel was not free); -101 and below: sent, and the answer not there or not readable.
 */
static int
scmi_query(uint32_t message, const uint32_t *in, unsigned nin, uint32_t *out, unsigned nout, unsigned *nanswer)
{
	uint32_t header, length;
	unsigned i, words;

	for (i = 0; i < 1000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (nin > SCMI_WORDS || !(*scmi_word(0x4) & 1)) {
		return -100;
	}
	header = ((++scmi_token & 0x3ff) << 18) | (SCMI_PERF << 10) | message;
	*scmi_word(0x10) = 0;
	*scmi_word(0x14) = 4 + 4 * nin;
	*scmi_word(0x18) = header;
	for (i = 0; i < nin; i++) {
		*scmi_word(0x1c + 4 * i) = in[i];
	}
	hakios_barrier();
	*scmi_word(0x4) = 0;
	scmi_ring();
	for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (!(*scmi_word(0x4) & 1)) {
		return -101;
	}
	if (*scmi_word(0x4) & 2) {
		return -102;
	}
	if (*scmi_word(0x18) != header) {
		return -103;
	}
	length = *scmi_word(0x14);
	if (length < 8 || length > SCMI_SHMEM_SIZE - 0x18 || (length & 3)) {
		return -104;
	}
	words = (length - 8) / 4;
	for (i = 0; i < nout && i < words; i++) {
		out[i] = *scmi_word(0x20 + 4 * i);
	}
	if (nanswer != NULL) {
		*nanswer = words;
	}
	return (int)*scmi_word(0x1c);
}

void hakios_scmi_perf_init(void);
int hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top);
int hakios_scmi_perf_set(unsigned domain, uint32_t level);
static int scmi_set(unsigned domain, uint32_t level);

void
hakios_scmi_perf_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t version, attributes, enabled = 0;
	unsigned words;

	if (!hakios_board_has(HAKIOS_HAS_CPUFREQ_SCMI) ||
	    !PE_parse_boot_argn("scmi_perf", &enabled, sizeof(enabled)) || enabled < 1 || enabled > 3) {
		return;
	}
	scmi_doorbell = board->scmi_perf.doorbell;
	PE_parse_boot_argn("scmi_doorbell", &scmi_doorbell, sizeof(scmi_doorbell));
	if (!board->scmi_perf.shmem || !board->scmi_perf.mailbox ||
	    scmi_doorbell > SCMI_MAILBOX_SIZE - sizeof(uint32_t) || (scmi_doorbell & 3)) {
		hakios_say("scmi-perf: invalid channel description\n");
		return;
	}
	scmi_shmem = ml_io_map(board->scmi_perf.shmem, SCMI_SHMEM_SIZE);
	scmi_mailbox = ml_io_map(board->scmi_perf.mailbox, SCMI_MAILBOX_SIZE);
	if (!scmi_shmem || !scmi_mailbox) {
		hakios_say("scmi-perf: cannot map SCMI channel\n");
		return;
	}
	if (scmi_query(SCMI_VERSION, NULL, 0, &version, 1, &words) != 0 || words < 1 ||
	    scmi_query(SCMI_ATTRIBUTES, NULL, 0, &attributes, 1, &words) != 0 || words < 1) {
		hakios_say("scmi-perf: SCMI performance protocol unavailable\n");
		return;
	}

	uint32_t domains = MIN(attributes & 0xffff, SCMI_DOMAINS_MAX);
	hakios_say("scmi-perf: SCMI performance %u.%u, %u domains\n",
	    version >> 16, version & 0xffff, domains);
	for (uint32_t domain = 0; domain < domains; domain++) {
		uint32_t level = 0, limits[2] = { 0, 0 }, attr[4];
		uint32_t sustained = 0;
		bool have_level, have_limits, indexed = false;

		/* what this agent may do with the domain, as the firmware says (PERFORMANCE_DOMAIN_ATTRIBUTES) */
		if (scmi_query(SCMI_PERF_DOMAIN_ATTRIBUTES, &domain, 1, attr, 4, &words) == 0 && words >= 1) {
			sustained = words >= 4 ? attr[3] : 0;
			hakios_say("scmi-perf: domain %u attributes %#x: set limits %u, set level %u, fast channels %u, "
			    "level indexing %u, sustained %u kHz at level %u\n", domain, attr[0], attr[0] >> 31, (attr[0] >> 30) & 1,
			    (attr[0] >> 27) & 1, (attr[0] >> 25) & 1, words >= 4 ? attr[2] : 0, sustained);
			indexed = (attr[0] >> 25) & 1;
		}

		have_level = scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) == 0 && words >= 1;
		if (have_level) {
			hakios_say("scmi-perf: domain %u current level %u\n", domain, level);
		}
		have_limits = scmi_query(SCMI_PERF_LIMITS_GET, &domain, 1, limits, 2, &words) == 0 && words >= 2;
		if (have_limits) {
			hakios_say("scmi-perf: domain %u limits %u..%u\n", domain, limits[1], limits[0]);
		}
		/* only a prefix of domains that answered both is handed on: a gap would shift the numbering */
		if (!have_level || !have_limits || domain != scmi_domains || limits[0] < level) {
			continue;
		}
		/*
		 * Without level indexing a level is one of the values the firmware lists (PERFORMANCE_DESCRIBE_LEVELS), not
		 * a step: the top less one, the first that thermal=2 would ask for, is none of them. Such a domain is neither
		 * raised nor handed on, and with it the prefix ends.
		 */
		if (!indexed) {
			hakios_say("scmi-perf: domain %u: its levels are not known to be steps (no level indexing): left as found, "
			    "and not held back by thermal\n", domain);
			continue;
		}
		scmi_found[domain] = scmi_now[domain] = level;
		scmi_top[domain] = limits[0];
		scmi_sustained[domain] = sustained;
		scmi_floor[domain] = MAX(level, limits[1]);
		scmi_domains++;
	}
	if (enabled == 3) {
		thread_t gov_th;

		for (unsigned domain = 0; domain < scmi_domains; domain++) {
			if (scmi_probe_fc(domain)) {
				uint32_t test_lvl = domain == 0 ? 5u : 12u;
				uint32_t got = UINT32_MAX;

				scmi_fc_write(domain, test_lvl);
				delay_for_interval(2, NSEC_PER_MSEC);
				lck_mtx_lock(&scmi_lock);
				if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &got, 1, &words) != 0 || words < 1) {
					got = UINT32_MAX;
				}
				lck_mtx_unlock(&scmi_lock);
				hakios_say("scmi-perf: domain %u fastchannel probe lvl %u -> fw=%d (reg=%u)\n",
				    domain, test_lvl, (int)got, *(volatile uint32_t *)scmi_fc_set[domain].reg);
				if (got == test_lvl) {
					scmi_now[domain] = test_lvl;
				} else {
					scmi_fc_set[domain].valid = false;
				}
			}
		}
		scmi_handed = scmi_domains;
		scmi_gov_active = true;
		if (kernel_thread_start(scmi_gov_thread, NULL, &gov_th) == KERN_SUCCESS) {
			thread_deallocate(gov_th);
		} else {
			scmi_gov_active = false;
		}
	} else if (enabled == 2) {
		for (unsigned domain = 0; domain < scmi_domains; domain++) {
			int status = scmi_set(domain, scmi_top[domain]);
			uint32_t level = 0;

			delay_for_interval(2, NSEC_PER_MSEC);
			lck_mtx_lock(&scmi_lock);
			if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
				level = UINT32_MAX;
			}
			lck_mtx_unlock(&scmi_lock);
			hakios_say("scmi-perf: domain %u asked for level %u: status %d, now %d\n", domain,
			    scmi_top[domain], status, (int)level);
			if (status == 0 && level == scmi_found[domain] &&
			    scmi_sustained[domain] > scmi_found[domain] && scmi_sustained[domain] < scmi_top[domain]) {
				status = scmi_set(domain, scmi_sustained[domain]);
				delay_for_interval(2, NSEC_PER_MSEC);
				lck_mtx_lock(&scmi_lock);
				if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
					level = UINT32_MAX;
				}
				lck_mtx_unlock(&scmi_lock);
				hakios_say("scmi-perf: domain %u fallback sustained level %u: status %d, now %d\n", domain,
				    scmi_sustained[domain], status, (int)level);
				if (status == 0 && level > scmi_found[domain]) {
					scmi_top[domain] = scmi_sustained[domain];
				}
			}
			if (level == scmi_found[domain]) {
				uint32_t fc_in[2] = { domain, SCMI_PERF_LEVEL_SET }, fc_out[12] = { 0 };
				int fc_st;

				lck_mtx_lock(&scmi_lock);
				fc_st = scmi_query(SCMI_PERF_DESCRIBE_FC, fc_in, 2, fc_out, 12, &words);
				lck_mtx_unlock(&scmi_lock);
				if (fc_st == 0 && words >= 5) {
					uint64_t fc_addr = (uint64_t)fc_out[2] | ((uint64_t)fc_out[3] << 32);
					uint64_t db_addr = words >= 7 ? ((uint64_t)fc_out[5] | ((uint64_t)fc_out[6] << 32)) : 0;
					uint32_t db_set = words >= 8 ? fc_out[7] : 0;
					uint32_t db_pres = words >= 10 ? fc_out[9] : 0;
					bool has_db = (fc_out[0] & 1u) != 0 && db_addr != 0;

					hakios_say("scmi-perf: domain %u fastchannel SET: attr %#x addr %#llx db %#llx set %#x pres %#x\n",
					    domain, fc_out[0], fc_addr, db_addr, db_set, db_pres);
					if (fc_addr != 0 && fc_out[4] == 4) {
						vm_offset_t reg = ml_io_map(fc_addr, 4);
						vm_offset_t db_reg = has_db ? ml_io_map(db_addr, 4) : 0;

						if (reg != 0 && (!has_db || db_reg != 0)) {
							scmi_fc_set[domain].valid = true;
							scmi_fc_set[domain].reg = reg;
							scmi_fc_set[domain].has_db = has_db;
							scmi_fc_set[domain].db_reg = db_reg;
							scmi_fc_set[domain].db_set = db_set;
							scmi_fc_set[domain].db_preserve = db_pres;

							*(volatile uint32_t *)reg = scmi_top[domain];
							hakios_barrier();
							if (has_db) {
								uint32_t v = *(volatile uint32_t *)db_reg;
								*(volatile uint32_t *)db_reg = (v & db_pres) | db_set;
								hakios_barrier();
							}
							delay_for_interval(2, NSEC_PER_MSEC);
							lck_mtx_lock(&scmi_lock);
							if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
								level = UINT32_MAX;
							}
							lck_mtx_unlock(&scmi_lock);
							hakios_say("scmi-perf: domain %u fastchannel level %u -> now %d (reg=%u)\n",
							    domain, scmi_top[domain], (int)level, *(volatile uint32_t *)reg);
							if (level > scmi_found[domain] && level != UINT32_MAX) {
								scmi_now[domain] = scmi_top[domain];
							}
						}
					}
				}
			}
			/*
			 * Not raised (or not known to be): thermal=2 starts from the top, and its first step down would ask for
			 * the top less one -- above where the domain is, while the phone is hot. Its top is the level found, so
			 * it is never moved; one the firmware took without an answer is put back at the run's end.
			 */
			if (status != 0) {
				scmi_top[domain] = scmi_found[domain];
			}
		}
		scmi_handed = scmi_domains;
	}
}

/*
 * At the run's end (osfmk/arm64/loader_return.c; the other processors stopped, interrupts off): each domain asked back to
 * the level it was found at. The loader runs a next kernel without a reset: one left at the top finds it there, takes it for
 * where the firmware left it, and thermal=2 has nothing to hold back from it. No lock is taken -- nobody else runs -- and the
 * channel's waits are bounded (scmi_query()).
 */
void
hakios_scmi_perf_quiesce(void)
{
	unsigned domain, i;

	__atomic_store_n(&scmi_leaving, true, __ATOMIC_SEQ_CST);
	__atomic_store_n(&psci_idle_mode, 0, __ATOMIC_SEQ_CST);
	for (domain = 0; domain < scmi_domains && scmi_now[domain] == scmi_found[domain]; domain++) {
	}
	if (domain == scmi_domains) {
		return;
	}
	/*
	 * A core stopped in scmi_query() after the channel's free bit was cleared and before the doorbell was rung leaves a
	 * message the firmware was never told of, and the channel busy for good: every level below would be given up on.
	 * The lock held by nobody who will run again says a message is under way; once the firmware has had as long as it
	 * is given to answer one, the doorbell is rung for it, once, and the answer waited for as long again.
	 */
	if (!(*scmi_word(0x4) & 1)) {
		bool held = !lck_mtx_try_lock(&scmi_lock);

		if (!held) {
			lck_mtx_unlock(&scmi_lock);
		}
		for (i = 0; held && i < 5000 && !(*scmi_word(0x4) & 1); i++) {
			delay_for_interval(10, NSEC_PER_USEC);
		}
		if (held && !(*scmi_word(0x4) & 1)) {
			hakios_say("scmi-perf: at the run's end: the channel busy with a message never rung for: rung\n");
			scmi_ring();
			for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
				delay_for_interval(10, NSEC_PER_USEC);
			}
		}
	}
	for (domain = 0; domain < scmi_domains; domain++) {
		uint32_t in[2] = { domain, scmi_found[domain] };
		unsigned words;
		int status;

		if (scmi_now[domain] == scmi_found[domain]) {
			continue;
		}
		if (scmi_fc_set[domain].valid) {
			*(volatile uint32_t *)scmi_fc_set[domain].reg = scmi_found[domain];
			hakios_barrier();
			if (scmi_fc_set[domain].has_db) {
				uint32_t v = *(volatile uint32_t *)scmi_fc_set[domain].db_reg;
				*(volatile uint32_t *)scmi_fc_set[domain].db_reg =
				    (v & scmi_fc_set[domain].db_preserve) | scmi_fc_set[domain].db_set;
				hakios_barrier();
			}
		}
		status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
		if (status == 0) {
			scmi_now[domain] = scmi_found[domain];
		}
		hakios_say("scmi-perf: at the run's end: domain %u back at level %u: status %d\n", domain, scmi_found[domain], status);
	}
}

/* A domain's levels for the thermal limiter: 0 when there is no such domain, or none it may set (scmi_perf=1). */
int
hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top)
{
	if (domain >= scmi_handed) {
		return 0;
	}
	*found = scmi_found[domain];
	*top = scmi_top[domain];
	return 1;
}

/* Ask for a level of a domain handed on to thermal (clamped to its floor and its top); the SCMI status, 0: done. */
int
hakios_scmi_perf_set(unsigned domain, uint32_t level)
{
	if (domain >= scmi_handed) {
		return -1;
	}
	return scmi_set(domain, level);
}

static int
scmi_set(unsigned domain, uint32_t level)
{
	uint32_t in[2], was;
	unsigned words;
	int status;

	/* (the top wins over a floor above it: a domain not raised has the level found for its top) */
	level = MIN(MAX(level, scmi_floor[domain]), scmi_top[domain]);
	in[0] = domain;
	in[1] = level;
	lck_mtx_lock(&scmi_lock);
	was = scmi_now[domain];
	/*
	 * (not known from before the doorbell is rung until the answer is read: a core stopped in between -- the way back to
	 * the loader -- leaves the quiesce to put the domain back whatever it is, not take it for the level it was)
	 */
	scmi_now[domain] = UINT32_MAX;
	status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
	if (status == 0) {
		scmi_now[domain] = level;
	} else if (status >= -100) {
		/* (nothing sent, or refused by the firmware: where it was) */
		scmi_now[domain] = was;
	}
	/* (-101 and below: the doorbell was rung and no answer can be read: the firmware may have taken the level, unknown) */
	lck_mtx_unlock(&scmi_lock);
	return status;
}
