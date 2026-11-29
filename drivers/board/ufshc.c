/*
 * The phone's UFS host controller, driven from this kernel -- read only, next to UEFI's driver.
 *
 * Reading the storage through the loader (board/ufs.c) is one request at a time: Qualcomm's
 * UFSDxe reads synchronously on core 0, and its transfer request list has room for one request
 * only (UTRLBA points at a single descriptor, with UFSDxe's command descriptor right behind it,
 * where slots 8.. would be). The controller takes 32 at once. So for the length of a run this
 * kernel puts a list of its own into the controller: with nothing in flight, the list is stopped
 * (UTRLRSR 0), UTRLBA/UTRLBAU are pointed at the new one, the list is started again; at the end
 * (hakios_ufs_quiesce, from loader_return), what is in flight is waited for, the list stopped,
 * UEFI's address written back, the list started. The list and its command descriptors are in
 * memory the loader owns (it offers it in its page, with UEFI's address); the loader checks the
 * address on every way back from a run and puts UEFI's back itself if the kernel did not
 * (xnuloader/loader.c, hc_take_back), and neither reads nor writes for the kernel or for its log
 * while another list is in. While this kernel's list is in, it asks the loader for nothing.
 *
 * Nothing else of the controller is changed: no reset, no link startup, no UIC command, no
 * interrupt enable, aggregation, clock or power setting; the task management list is not
 * touched; IS and UTRLCNR are only read. UTRLCLR is written only to clear this kernel's own
 * slots when they do not finish at the end.
 *
 * Read only by construction: a command is made in a buffer of its own, and only one that passes
 * ufshc_permitted() is ever written into a slot; what the slot then holds is read back and must
 * be the same and pass again before the doorbell is rung. The whitelist checks three things of
 * every command: the SCSI operation (READ(10)/READ(16), TEST UNIT READY, REQUEST SENSE, INQUIRY,
 * READ CAPACITY(10/16), nothing else -- no query, no task management, no NOP), the data
 * direction in the request descriptor (from the device or none, never to it), and the command
 * UPIU's flags (never W); and the logical unit: never a well-known one (REPORT LUNS, BOOT, RPMB,
 * the device), and only those reads are allowed to go to now (ufshc_set_luns: LUN 0, where the
 * Darwin volume is, unless a comparison with the loader's reads asks for more). A read's length in
 * the CDB must be what the UPIU expects. It is tried at the probe on made-up commands that must
 * pass or be refused. This file builds READ(10) and TEST UNIT READY only.
 *
 * Every slot of this list holds a whitelisted command at all times: TEST UNIT READY until it is
 * used for a read. Slot 0 is kept for the proof that the controller does read this list: after
 * every switch, before any read, slot 0's TEST UNIT READY is rung and must come back in this
 * list (its status written here). Were the controller still reading UEFI's list, the doorbell
 * would run UEFI's slot 0 instead -- so first UEFI's slot 0 must hold a read too (it does: the
 * loader's last use of the storage before a run is reading back the log it wrote), and the
 * proof costs nothing either way. Reads go in slots 1..31.
 *
 * The doorbell is rung only with interrupts off, after looking that this kernel's list is the
 * one in the controller and running, that the slot is free, and that the loader is not taking
 * the controller back (it says so in its page, then waits before it does).
 *
 * The list and the command descriptors are mapped here without caching (nothing of them is ever
 * in a cache line of this kernel's to be written back over what the controller writes); the data
 * buffers are this kernel's memory, cleaned and invalidated around every read.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <stdarg.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved to the internal header */
#include <vm/memory_types.h>
#include "kernel.h"
#include "cache.h"
#include "mmio.h"
#include "smmu.h"
#include "ufshc.h"
#include "log.h"

extern boolean_t pmap_valid_address(uint64_t addr);
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);

#define UFSHC_PHYS          (hc_at)             /* where the loader says the controller is (its SoC file's platform { } ufs) */
#define UFSHC_SIZE          0x3000

/* UFSHCI registers (JESD223). 0x38..0x48, the UIC error codes, clear when read: never read here. */
#define UFSHC_CAP           0x00
#define UFSHC_VER           0x08
#define UFSHC_HCDDID        0x10
#define UFSHC_HCPMID        0x14
#define UFSHC_AHIT          0x18
#define UFSHC_IS            0x20
#define UFSHC_IE            0x24
#define UFSHC_HCS           0x30
#define UFSHC_HCE           0x34
#define UFSHC_UTRIACR       0x4c
#define UFSHC_UTRLBA        0x50
#define UFSHC_UTRLBAU       0x54
#define UFSHC_UTRLDBR       0x58
#define UFSHC_UTRLCLR       0x5c
#define UFSHC_UTRLRSR       0x60
#define UFSHC_UTRLCNR       0x64
#define UFSHC_UTMRLBA       0x70
#define UFSHC_UTMRLBAU      0x74
#define UFSHC_UTMRLDBR      0x78
#define UFSHC_UTMRLRSR      0x80
#define UFSHC_MCQ_CFG       0x300               /* UFSHCI 4.0+ MCQ configuration (bit 0: MCQ enabled) */

#define CAP_NUTRS(c)        (((c) & 0x1f) + 1)
#define CAP_64AS            (1u << 24)
#define CAP_MCQS            (1u << 30)          /* UFSHCI 4.0+ Multi-Circular Queue support */
#define HCS_DP              (1u << 0)
#define HCS_UTRLRDY         (1u << 1)
#define IS_FATAL            ((1u << 2) | (1u << 11) | (1u << 12) | (1u << 16) | (1u << 17))  /* UE, DFES, UTPES, HCFES, SBFES */

/* the request descriptor's first word: command type, data direction */
#define UTRD_CT_MASK        0xf0000000u
#define UTRD_CT_UFS         (1u << 28)
#define UTRD_DD_MASK        (3u << 25)
#define UTRD_DD_NONE        (0u << 25)
#define UTRD_DD_OUT         (1u << 25)          /* host to device: never */
#define UTRD_DD_IN          (2u << 25)
#define OCS_SUCCESS         0x0
#define OCS_INVALID         0xf

#define UPIU_COMMAND        0x01
#define UPIU_RESPONSE       0x21
#define UPIU_FLAG_UNDERFLOW 0x20                /* the response's flags (byte 1): fewer bytes moved than expected */
#define UPIU_FLAG_OVERFLOW  0x40                /* ... more than expected */
#define UPIU_FLAG_READ      0x40
#define UPIU_FLAG_WRITE     0x20
#define LUN_WELL_KNOWN      0x80

#define SLOTS               32                  /* this kernel's list */
#define SLOT_PROOF          0
#define UCD_RESPONSE        512
#define UCD_PRDT            1024
#define PRD_MAX             (256u << 10)        /* the most one table entry describes */
#define SLOT_BUFFER_DEFAULT (256u << 10)
#define BLOCK               4096u               /* the logical block size of every unit here */

#define TIMEOUT_MS          10000
#define STANDALONE_TIMEOUT_MS 1500

struct hc_cmd {
	uint8_t upiu[32];
	uint32_t dw0;
};

struct hc_slot {
	uint32_t number;                        /* in this kernel's list */
	volatile uint32_t *utrd;                /* its descriptor (the loader's memory, not cached here) */
	volatile uint32_t *ucd;                 /* its command descriptor (likewise) */
	uint64_t ucd_pa;
	uint8_t *data;                          /* this kernel's memory, cached */
	uint64_t data_pa;
};

static uint64_t hc_at;                          /* where the controller is, as the loader said */
static vm_offset_t hc;                          /* the registers */
static struct ufshc_loader hc_loader;
static uint32_t hc_list_lo, hc_list_hi;         /* this kernel's list's address */
static volatile uint32_t *hc_uefi_list;         /* UEFI's list, not cached here, only read */
static uint64_t hc_uefi_map_pa, hc_uefi_map_size;
static vm_offset_t hc_uefi_map_va;
static struct hc_slot hc_slots[SLOTS];
static uint32_t hc_nslots;                      /* slots 1..hc_nslots carry reads */
static uint32_t hc_free;                        /* bit i: hc_slots[i] free */
static uint32_t hc_retired;                     /* slots cleared without an abort: the device may yet finish their commands,
                                                 * and an answer with their tag would be taken for a new one's -- never used again */
static bool hc_proven;                          /* reads may be rung: slot 0's proof came back since the list went in (or the
                                                 * caller asked for none) */
static bool hc_lost;                            /* this kernel's list was not seen to go back: it may still be in the controller,
                                                 * and UEFI's driver is not to be asked for anything (ufshc_list_in) */
static uint32_t hc_slot_buffer = SLOT_BUFFER_DEFAULT;
static uint32_t hc_lun_mask = 1;                /* the logical units reads may go to: LUN 0 */
static bool hc_usable;
static bool hc_standalone;                      /* standalone read-only mode (no loader ufs_shared_pa=) */
static bool hc_standalone_lowdma;               /* slot buffers in non-cacheable lowdma: volatile copy only */
static volatile uint32_t hc_standalone_take_back, hc_standalone_list_in, hc_standalone_cnr;
static uint32_t hc_standalone_sw_in, hc_standalone_sw_out;
static vm_offset_t hc_gcc;                      /* SM8850 GCC mapping for standalone clock/GDSC guard */
static vm_offset_t hc_smmu;                     /* SM8850 APPS SMMU mapping for standalone SID 0x60 guard */
static bool hc_gcc_uncollapsed;                 /* we cleared SW_COLLAPSE on gcc_ufs_phy_gdsc */
static uint32_t hc_gcc_cbcr_added;              /* bitmask of SM8850 UFS CBCRs we enabled */
static bool hc_smmu_installed;                  /* we installed temporary bypass SMR for SID 0x60 */
static uint32_t hc_smmu_slot;
static uint32_t hc_leave;                       /* ufs_native_leave=1 (a test): the list left in at the end, for the loader */
static volatile bool hc_in, hc_closed, hc_dead;
static uint32_t hc_is_in, hc_cnr_in;            /* IS and UTRLCNR when this kernel's list went in */
static uint64_t hc_requests, hc_errors, hc_bytes, hc_wait_us, hc_refused, hc_most_in_flight, hc_proofs;
static uint64_t hc_switch_in_count, hc_switch_out_count;
static uint32_t hc_in_flight;
/* where the time goes: doorbell reads while waiting, waits for a free slot, taking hc_lock, how many in flight */
static uint64_t hc_polls, hc_slot_waits, hc_slot_wait_ticks, hc_lock_ticks, hc_flight_hist[6];

static LCK_GRP_DECLARE(hc_lck_grp, "hakios-ufshc");
static LCK_MTX_DECLARE(hc_lock, &hc_lck_grp);

SYSCTL_DECL(_kern_hakios);
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_requests, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_requests,
    "reads this kernel's own UFS driver has had answered");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_errors, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_errors,
    "reads of this kernel's own UFS driver that failed");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_bytes,
    "bytes this kernel's own UFS driver has read");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_wait_us, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_wait_us,
    "microseconds spent waiting for the controller, summed over the reads");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_refused, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_refused,
    "commands the whitelist refused (there should never be one)");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_most_in_flight, CTLFLAG_RD | CTLFLAG_LOCKED, &hc_most_in_flight,
    "the most reads this kernel's own UFS driver has had in flight at once");

/*
 * What this file says goes to the kernel's log, and the last lines are kept: the start of a long
 * run's log does not come back to the loader (the buffer wraps), so they are said again at the
 * end, into the loader's log directly (hakios_ufs_quiesce; printf is not for that moment).
 */
#define KEPT_LINES          64
#define LINE_BYTES          320                 /* (the longest line, the list put back, is some 260) */
static char hc_kept[KEPT_LINES][LINE_BYTES];
static uint32_t hc_kept_count;

static void
hc_say(const char *format, ...) __printflike(1, 2);
static void
hc_say(const char *format, ...)
{
	char line[LINE_BYTES];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	printf("%s", line);
	strlcpy(hc_kept[hc_kept_count++ % KEPT_LINES], line, sizeof(hc_kept[0]));
}

/* the same, at the end: into the loader's log only */
static void hc_say_late(const char *format, ...) __printflike(1, 2);

static void
hc_say_late(const char *format, ...)
{
	va_list list;

	va_start(list, format);
	hakios_vsay(false, format, list);
	va_end(list);
}

/* (through mmio.h: a test of the driver puts a model of the controller behind them, which sees a doorbell's write as one) */
static inline uint32_t
hc_read(uint32_t reg)
{
	return rd(hc + reg);
}

static inline void
hc_write(uint32_t reg, uint32_t value)
{
	hakios_barrier();
	wr(hc + reg, value);
	hakios_barrier();
}

static uint64_t
hc_us_since(uint64_t start)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
	return ns / 1000;
}

/* ---- the whitelist: the one check every command passes before it goes into a slot ---- */

static const char *
hc_refusal(const uint8_t *upiu, uint32_t dw0, uint32_t lun_mask, bool any_command_type)
{
	const uint8_t *cdb = upiu + 16;
	uint32_t dd = dw0 & UTRD_DD_MASK;
	uint64_t expected = (uint64_t)upiu[12] << 24 | (uint64_t)upiu[13] << 16 | (uint64_t)upiu[14] << 8 | upiu[15];
	uint8_t lun = upiu[2];

	/* the data direction: from the device, or none -- never to it */
	if (dd == UTRD_DD_OUT || dd == UTRD_DD_MASK) {
		return "data from host to device";
	}
	if (!any_command_type && (dw0 & UTRD_CT_MASK) != UTRD_CT_UFS) {
		return "not a UFS storage command type";
	}
	/* a SCSI command, and its flags: never W */
	if ((upiu[0] & 0x3f) != UPIU_COMMAND) {
		return "not a SCSI command (a query, task management, NOP, ...)";
	}
	if (upiu[1] & UPIU_FLAG_WRITE) {
		return "the W flag";
	}
	if (upiu[4] & 0x0f) {
		return "not the SCSI command set";
	}
	/* a normal logical unit, and one reads may go to now */
	if (lun & LUN_WELL_KNOWN) {
		return "a well-known logical unit";
	}
	if (lun >= 8 || (lun_mask & (1u << lun)) == 0) {
		return "a logical unit reads do not go to now";
	}
	/* the operation */
	switch (cdb[0]) {
	case 0x28:      /* READ(10) */
	case 0x88: {    /* READ(16) */
		uint64_t blocks = cdb[0] == 0x28 ? ((uint64_t)cdb[7] << 8 | cdb[8]) :
		    ((uint64_t)cdb[10] << 24 | (uint64_t)cdb[11] << 16 | (uint64_t)cdb[12] << 8 | cdb[13]);

		if (dd != UTRD_DD_IN || (upiu[1] & UPIU_FLAG_READ) == 0) {
			return "a read without data from the device";
		}
		if (blocks == 0 || expected != blocks * BLOCK) {
			return "a read whose length is not what the UPIU expects";
		}
		return NULL;
	}
	case 0x00:      /* TEST UNIT READY */
		return dd == UTRD_DD_NONE && expected == 0 && (upiu[1] & UPIU_FLAG_READ) == 0 ? NULL :
		       "TEST UNIT READY with data";
	case 0x03:      /* REQUEST SENSE */
	case 0x12:      /* INQUIRY */
	case 0x25:      /* READ CAPACITY(10) */
		return NULL;
	case 0x9e:      /* SERVICE ACTION IN(16): READ CAPACITY(16) only */
		return (cdb[1] & 0x1f) == 0x10 ? NULL : "a SERVICE ACTION IN other than READ CAPACITY(16)";
	default:
		return "a SCSI operation not on the list";
	}
}

static bool
ufshc_permitted(const uint8_t *upiu, uint32_t dw0)
{
	const char *why = hc_refusal(upiu, dw0, hc_lun_mask, false);

	if (why == NULL) {
		return true;
	}
	hc_refused++;
	hc_say("ufs: native: REFUSED (%s): UPIU %02x %02x %02x %02x, CDB %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x, "
	    "descriptor %08x; it goes into no slot\n", why, upiu[0], upiu[1], upiu[2], upiu[3], upiu[16], upiu[17], upiu[18],
	    upiu[19], upiu[20], upiu[21], upiu[22], upiu[23], upiu[24], upiu[25], dw0);
	return false;
}

static void
hc_make_read(struct hc_cmd *c, uint8_t lun, uint8_t tag, uint32_t lba, uint32_t blocks)
{
	uint32_t bytes = blocks * BLOCK;

	bzero(c, sizeof(*c));
	c->upiu[0] = UPIU_COMMAND;
	c->upiu[1] = UPIU_FLAG_READ;            /* simple task attribute */
	c->upiu[2] = lun;
	c->upiu[3] = tag;
	c->upiu[12] = (uint8_t)(bytes >> 24);
	c->upiu[13] = (uint8_t)(bytes >> 16);
	c->upiu[14] = (uint8_t)(bytes >> 8);
	c->upiu[15] = (uint8_t)bytes;
	c->upiu[16] = 0x28;                     /* READ(10) */
	c->upiu[18] = (uint8_t)(lba >> 24);
	c->upiu[19] = (uint8_t)(lba >> 16);
	c->upiu[20] = (uint8_t)(lba >> 8);
	c->upiu[21] = (uint8_t)lba;
	c->upiu[23] = (uint8_t)(blocks >> 8);
	c->upiu[24] = (uint8_t)blocks;
	c->dw0 = UTRD_CT_UFS | UTRD_DD_IN;      /* no interrupt, no inline encryption */
}

static void
hc_make_tur(struct hc_cmd *c, uint8_t lun, uint8_t tag)
{
	bzero(c, sizeof(*c));
	c->upiu[0] = UPIU_COMMAND;
	c->upiu[2] = lun;
	c->upiu[3] = tag;
	c->upiu[16] = 0x00;                     /* TEST UNIT READY */
	c->dw0 = UTRD_CT_UFS | UTRD_DD_NONE;
}

/*
 * The whitelist tried on commands made up here and never sent: those that must be refused,
 * and those that must pass. Pure bytes; nothing touches the controller.
 */
static bool
hc_whitelist_selftest(void)
{
	static const struct {
		uint8_t type, flags, lun, op, cdb1;
		uint16_t blocks;                /* the CDB's length (READ(10)/(16)) */
		uint32_t expected;              /* the UPIU's */
		uint32_t dd;
		bool pass;
		const char *what;
	} cases[] = {
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x28, 0, 1, 4096, UTRD_DD_IN, true, "READ(10) of LUN 0" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x88, 0, 1, 4096, UTRD_DD_IN, true, "READ(16) of LUN 0" },
		{ UPIU_COMMAND, 0, 0, 0x00, 0, 0, 0, UTRD_DD_NONE, true, "TEST UNIT READY of LUN 0" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x25, 0, 0, 8, UTRD_DD_IN, true, "READ CAPACITY(10)" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x2a, 0, 1, 4096, UTRD_DD_OUT, false, "WRITE(10)" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x8a, 0, 1, 4096, UTRD_DD_OUT, false, "WRITE(16)" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x2a, 0, 1, 4096, UTRD_DD_IN, false, "WRITE(10) dressed as a read" },
		{ UPIU_COMMAND, 0, 0, 0x2a, 0, 0, 0, UTRD_DD_NONE, false, "WRITE(10) with no data" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x42, 0, 0, 24, UTRD_DD_OUT, false, "UNMAP" },
		{ UPIU_COMMAND, 0, 0, 0x42, 0, 0, 0, UTRD_DD_NONE, false, "UNMAP with no data" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x28, 0, 1, 4096, UTRD_DD_OUT, false, "READ(10) with data host to device" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x28, 0, 1, 4096, UTRD_DD_MASK, false, "READ(10) with direction 3" },
		{ UPIU_COMMAND, UPIU_FLAG_READ | UPIU_FLAG_WRITE, 0, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) with the W flag" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) with only the W flag" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x28, 0, 1, 8192, UTRD_DD_IN, false, "READ(10) of a length other than expected" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0xc4, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) of the RPMB unit" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0xb0, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) of the BOOT unit" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0xd0, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) of the device unit" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0x81, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) of REPORT LUNS" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 3, 0x28, 0, 1, 4096, UTRD_DD_IN, false, "READ(10) of LUN 3 (not allowed now)" },
		{ UPIU_COMMAND, 0, 0, 0x04, 0, 0, 0, UTRD_DD_NONE, false, "FORMAT UNIT" },
		{ UPIU_COMMAND, 0, 0, 0x1b, 0, 0, 0, UTRD_DD_NONE, false, "START STOP UNIT" },
		{ UPIU_COMMAND, 0, 0, 0x35, 0, 0, 0, UTRD_DD_NONE, false, "SYNCHRONIZE CACHE(10)" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x3b, 0, 0, 4096, UTRD_DD_OUT, false, "WRITE BUFFER" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0xb5, 0, 0, 512, UTRD_DD_OUT, false, "SECURITY PROTOCOL OUT" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0xa2, 0, 0, 512, UTRD_DD_IN, false, "SECURITY PROTOCOL IN" },
		{ UPIU_COMMAND, UPIU_FLAG_WRITE, 0, 0x15, 0, 0, 24, UTRD_DD_OUT, false, "MODE SELECT" },
		{ UPIU_COMMAND, UPIU_FLAG_READ, 0, 0x9e, 0x11, 0, 32, UTRD_DD_IN, false, "SERVICE ACTION IN 0x11" },
		{ UPIU_COMMAND, 0, 0, 0x00, 0, 0, 0, UTRD_DD_IN, false, "TEST UNIT READY with data in" },
		{ 0x16, 0, 0, 0, 0, 0, 0, UTRD_DD_NONE, false, "a QUERY REQUEST" },
		{ 0x04, 0, 0, 0, 0, 0, 0, UTRD_DD_NONE, false, "TASK MANAGEMENT" },
		{ 0x00, 0, 0, 0, 0, 0, 0, UTRD_DD_NONE, false, "NOP OUT" },
	};
	bool right = true;

	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		uint8_t upiu[32] = { 0 };
		bool passed;

		upiu[0] = cases[i].type;
		upiu[1] = cases[i].flags;
		upiu[2] = cases[i].lun;
		upiu[12] = (uint8_t)(cases[i].expected >> 24);
		upiu[13] = (uint8_t)(cases[i].expected >> 16);
		upiu[14] = (uint8_t)(cases[i].expected >> 8);
		upiu[15] = (uint8_t)cases[i].expected;
		upiu[16] = cases[i].op;
		upiu[17] = cases[i].cdb1;
		if (cases[i].op == 0x88) {
			upiu[16 + 12] = (uint8_t)(cases[i].blocks >> 8);
			upiu[16 + 13] = (uint8_t)cases[i].blocks;
		} else {
			upiu[16 + 7] = (uint8_t)(cases[i].blocks >> 8);
			upiu[16 + 8] = (uint8_t)cases[i].blocks;
		}
		passed = hc_refusal(upiu, UTRD_CT_UFS | cases[i].dd, 1u << 0, false) == NULL;
		if (passed != cases[i].pass) {
			hc_say("ufs: native: the whitelist %s %s\n", passed ? "LETS THROUGH" : "refuses", cases[i].what);
			right = false;
		}
	}
	/* and what this file makes */
	{
		struct hc_cmd c;

		hc_make_read(&c, 0, 1, 12345, 64);
		right &= hc_refusal(c.upiu, c.dw0, 1u << 0, false) == NULL;
		hc_make_read(&c, 2, 1, 12345, 64);
		right &= hc_refusal(c.upiu, c.dw0, 1u << 0, false) != NULL;
		hc_make_tur(&c, 0, 0);
		right &= hc_refusal(c.upiu, c.dw0, 1u << 0, false) == NULL;
	}
	/* (the verdict first: a line is kept to 207 characters, and the list after it is long) */
	hc_say("ufs: native: the whitelist is %s, tried on %u commands made up and never sent\n", right ? "as it should be" : "WRONG",
	    (unsigned)(sizeof(cases) / sizeof(cases[0])) + 3);
	hc_say("ufs: native:   pass: READ(10/16), TEST UNIT READY, READ CAPACITY of LUN 0; refused: WRITE(10/16), UNMAP, a READ "
	    "with data to the device or the W flag, the RPMB/BOOT/device/REPORT LUNS units, LUN 3\n");
	hc_say("ufs: native:   refused too: FORMAT, START STOP, SYNCHRONIZE CACHE, WRITE BUFFER, SECURITY PROTOCOL, MODE SELECT, "
	    "query, task management, NOP\n");
	return right;
}

/* ---- one command in one slot ---- */

static void
hc_put(volatile uint32_t *to, const void *from, uint32_t bytes)
{
	for (uint32_t i = 0; i < bytes / 4; i++) {
		uint32_t w;

		memcpy(&w, (const uint8_t *)from + 4 * i, 4);
		to[i] = w;
	}
}

/*
 * Into the slot: the command UPIU, an empty response, the PRD table for bytes of the slot's
 * buffer, the descriptor -- only a command the whitelist passes, and only if what the slot then
 * holds is the same and passes again.
 */
static int
hc_place(struct hc_slot *s, const struct hc_cmd *c, uint32_t bytes)
{
	uint32_t n = 0, back[8];

	if (!ufshc_permitted(c->upiu, c->dw0)) {
		return EPERM;
	}
	hc_put(s->ucd, c->upiu, sizeof(c->upiu));
	for (uint32_t i = sizeof(c->upiu) / 4; i < UCD_PRDT / 4; i++) {
		s->ucd[i] = 0;
	}
	for (uint32_t at = 0; at < bytes; at += PRD_MAX, n++) {
		volatile uint32_t *prd = s->ucd + (UCD_PRDT + 16 * n) / 4;
		uint64_t pa = s->data_pa + at;
		uint32_t len = bytes - at < PRD_MAX ? bytes - at : PRD_MAX;

		prd[0] = (uint32_t)pa;
		prd[1] = (uint32_t)(pa >> 32);
		prd[2] = 0;
		prd[3] = len - 1;
	}
	s->utrd[0] = c->dw0;
	s->utrd[1] = 0;
	s->utrd[2] = OCS_INVALID;
	s->utrd[3] = 0;
	s->utrd[4] = (uint32_t)s->ucd_pa;
	s->utrd[5] = (uint32_t)(s->ucd_pa >> 32);
	s->utrd[6] = ((UCD_RESPONSE / 4) << 16) | (UCD_RESPONSE / 4);   /* response: offset, length in dwords */
	s->utrd[7] = ((UCD_PRDT / 4) << 16) | n;                        /* PRD table: offset in dwords, entries */
	hakios_barrier();
	for (int i = 0; i < 8; i++) {
		back[i] = s->ucd[i];
	}
	if (memcmp(back, c->upiu, sizeof(back)) != 0 || s->utrd[0] != c->dw0 ||
	    !ufshc_permitted((const uint8_t *)back, s->utrd[0])) {
		hc_say("ufs: native: slot %u does not hold what was put in it: not rung\n", s->number);
		hc_refused++;
		return EPERM;
	}
	return 0;
}

/* The doorbell: only while this kernel's list is the one in, running, and the loader not taking it back */
static int
hc_ring(struct hc_slot *s)
{
	uint32_t bit = 1u << s->number;
	boolean_t istate;
	bool ok;

	lck_mtx_lock(&hc_lock);
	istate = ml_set_interrupts_enabled(FALSE);
	ok = hc_in && (hc_proven || s->number == SLOT_PROOF) && !hc_closed && !hc_dead && *hc_loader.take_back == 0 &&
	    hc_read(UFSHC_UTRLBA) == hc_list_lo && hc_read(UFSHC_UTRLBAU) == hc_list_hi &&
	    (hc_read(UFSHC_UTRLRSR) & 1) != 0 && (hc_read(UFSHC_UTRLDBR) & bit) == 0;
	if (ok) {
		hc_write(UFSHC_UTRLDBR, bit);
	}
	ml_set_interrupts_enabled(istate);
	lck_mtx_unlock(&hc_lock);
	return ok ? 0 : ENXIO;
}

/*
 * ufs_native_hang=N (a test of the loader's side): once N reads are done, the thread that has just
 * rung a doorbell stops the kernel -- every processor spinning with interrupts off, this one
 * included -- with reads in flight and this kernel's list in. The heartbeat stops, and the
 * loader (or the watchdog) must take it from there.
 */
extern unsigned int cpu_broadcast_xcall(uint32_t *synch, boolean_t self_xcall, void (*func)(void *), void *parm);
static uint32_t hc_hang_after;
static volatile uint32_t hc_hanging;

static void
hc_spin_forever(__unused void *parm)
{
	(void)ml_set_interrupts_enabled(FALSE);
	for (;;) {
		__builtin_arm_yield();
	}
}

static void
hc_hang(uint32_t slot)
{
	static int parm;

	/* (into the loader's log directly as well: a hung kernel's own log never comes back to it) */
	hc_say_late("ufs: native: ufs_native_hang=%u: the kernel stops HERE, every processor spinning with interrupts "
	    "off; slot %u just rung, doorbell %08x, %u reads in flight, this kernel's list in\n", hc_hang_after, slot,
	    hc_read(UFSHC_UTRLDBR), hc_in_flight);
	cpu_broadcast_xcall(NULL, TRUE, hc_spin_forever, &parm);
}

/* Nothing more is sent from here on; whoever waits for a slot is told. */
static void
hc_off(void)
{
	hc_dead = true;
	lck_mtx_lock(&hc_lock);
	wakeup(&hc_free);
	lck_mtx_unlock(&hc_lock);
}

/*
 * Waiting for the controller. Its interrupt stays off (UEFI's setting), so completions are seen
 * by reading UTRLDBR. A waiter looks at its own bit for a short while (hc_spin_us: a small read
 * is done by then), then sleeps; one poller thread looks for all who sleep and wakes each whose
 * slot is done. So the processors are not all taken by threads spinning on the doorbell, which
 * kept others -- one woken because the volume's lock came free, say -- from running.
 */
static volatile uint32_t hc_waiting;            /* slots whose waiters sleep (hc_lock) */
static uint32_t hc_done;                        /* slots the poller has seen done, not yet collected (hc_lock) */
static bool hc_poller_asleep;
static uint32_t hc_spin_us = 40;                /* boot-arg ufs_native_spin */
static uint64_t hc_sleeps, hc_poller_polls, hc_poller_rounds;

static void
hc_poller(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		uint32_t waiting, db, done;

		lck_mtx_lock(&hc_lock);
		while (hc_waiting == 0) {
			hc_poller_asleep = true;
			msleep((void *)&hc_waiting, &hc_lock, PRIBIO, "ufshc-poll", NULL);
		}
		hc_poller_asleep = false;
		waiting = hc_waiting;
		lck_mtx_unlock(&hc_lock);
		hc_poller_rounds++;
		/* until one of them is done, or another waiter comes */
		while (!hc_dead && !hc_closed && ((db = hc_read(UFSHC_UTRLDBR)) & waiting) == waiting && hc_waiting == waiting) {
			hc_poller_polls++;
			__builtin_arm_yield();
		}
		if (hc_dead || hc_closed) {
			lck_mtx_lock(&hc_lock);
			hc_waiting = 0;
			lck_mtx_unlock(&hc_lock);
			continue;
		}
		done = waiting & ~db;
		if (done != 0) {
			lck_mtx_lock(&hc_lock);
			hc_done |= done;
			hc_waiting &= ~done;
			for (uint32_t m = done; m != 0; m &= m - 1) {
				wakeup(&hc_slots[__builtin_ctz(m)]);
			}
			lck_mtx_unlock(&hc_lock);
		}
	}
}

/* Until the controller is done with the slot's command; then whether it went well. */
static int
hc_complete(struct hc_slot *s, const char *what, bool tur)
{
	uint64_t started = mach_absolute_time(), us;
	volatile const uint8_t *r = (volatile const uint8_t *)s->ucd + UCD_RESPONSE;
	uint32_t ocs, bit = 1u << s->number;

	uint64_t polls = 1;

	while ((hc_read(UFSHC_UTRLDBR) & bit) && hc_us_since(started) < hc_spin_us) {
		polls++;
		__builtin_arm_yield();
	}
	if (hc_read(UFSHC_UTRLDBR) & bit) {
		uint32_t timeout_ms = hc_standalone ? STANDALONE_TIMEOUT_MS : TIMEOUT_MS;
		struct timespec tick = hc_standalone ? (struct timespec){ 0, 200 * 1000 * 1000 } : (struct timespec){ 1, 0 };

		lck_mtx_lock(&hc_lock);
		hc_sleeps++;
		hc_waiting |= bit;
		if (hc_poller_asleep) {
			wakeup((void *)&hc_waiting);
		}
		while ((hc_done & bit) == 0) {
			uint32_t is_now, sgfsr = 0;

			(void)msleep(s, &hc_lock, PRIBIO, "ufshc-io", &tick);
			us = hc_us_since(started);
			is_now = hc_standalone ? hc_read(UFSHC_IS) : 0;
			if (hc_standalone && hc_smmu != 0) {
				sgfsr = rd(hc_smmu + SMMU_SGFSR);
			}
			if ((hc_done & bit) == 0 && (is_now & IS_FATAL) != 0) {
				hc_waiting &= ~bit;
				lck_mtx_unlock(&hc_lock);
				hc_say("ufs: native: slot %u (%s) fatal IS %08x after %llu ms (doorbell %08x, HCS %08x, SMMU SGFSR %08x): "
				    "this path is off from now on\n", s->number, what, is_now, us / 1000, hc_read(UFSHC_UTRLDBR),
				    hc_read(UFSHC_HCS), sgfsr);
				hc_off();
				return EIO;
			}
			if ((hc_done & bit) == 0 && us > timeout_ms * 1000ULL) {
				hc_waiting &= ~bit;
				lck_mtx_unlock(&hc_lock);
				hc_say("ufs: native: slot %u (%s) not done in %u ms (doorbell %08x, IS %08x, HCS %08x, SMMU SGFSR %08x): "
				    "this path is off from now on\n", s->number, what, timeout_ms, hc_read(UFSHC_UTRLDBR),
				    hc_read(UFSHC_IS), hc_read(UFSHC_HCS), sgfsr);
				hc_off();
				return ETIMEDOUT;
			}
		}
		hc_done &= ~bit;
		lck_mtx_unlock(&hc_lock);
	}
	hakios_barrier();
	os_atomic_add(&hc_polls, polls, relaxed);
	if (!tur) {
		os_atomic_add(&hc_wait_us, hc_us_since(started), relaxed);
	}
	ocs = s->utrd[2] & 0xff;
	if (ocs != OCS_SUCCESS || (r[0] & 0x3f) != UPIU_RESPONSE || r[3] != s->number || r[6] != 0 ||
	    (r[7] != 0 && !(tur && r[7] == 0x02))) {
		/* sense data follows the 32 bytes of the header: its length (2), then the fixed format */
		hc_say("ufs: native: slot %u (%s): OCS %x, response %02x tag %02x, response %02x status %02x, "
		    "sense key %x asc %02x ascq %02x\n", s->number, what, ocs, r[0], r[3], r[6], r[7],
		    r[34 + 2] & 0x0f, r[34 + 12], r[34 + 13]);
		if (!tur) {
			os_atomic_inc(&hc_errors, relaxed);
		}
		return EIO;
	}
	/* a good status, and the device moved fewer bytes than were asked for (or more): the rest of the buffer is the last
	 * read's, not this one's -- the response's underflow and overflow flags, and its residual count */
	if (!tur && ((r[1] & (UPIU_FLAG_UNDERFLOW | UPIU_FLAG_OVERFLOW)) != 0 || (r[12] | r[13] | r[14] | r[15]) != 0)) {
		hc_say("ufs: native: slot %u (%s): the device moved %s bytes than asked for (flags %02x, residual %u): not taken\n",
		    s->number, what, (r[1] & UPIU_FLAG_OVERFLOW) ? "more" : "fewer", r[1],
		    (uint32_t)r[12] << 24 | (uint32_t)r[13] << 16 | (uint32_t)r[14] << 8 | r[15]);
		os_atomic_inc(&hc_errors, relaxed);
		return EIO;
	}
	return 0;
}

static struct hc_slot *
hc_take(bool wait)
{
	struct hc_slot *s = NULL;
	uint64_t t0 = mach_absolute_time();

	lck_mtx_lock(&hc_lock);
	hc_lock_ticks += mach_absolute_time() - t0;
	if (hc_free == 0 && wait && !hc_dead && hc_in) {
		uint64_t w0 = mach_absolute_time();

		hc_slot_waits++;
		while (hc_free == 0 && wait && !hc_dead && hc_in) {
			msleep(&hc_free, &hc_lock, PRIBIO, "ufshc", NULL);
		}
		hc_slot_wait_ticks += mach_absolute_time() - w0;
	}
	if (hc_free != 0 && hc_in && !hc_dead) {
		uint32_t i = (uint32_t)__builtin_ctz(hc_free), f;

		hc_free &= ~(1u << i);
		s = &hc_slots[i];
		f = ++hc_in_flight;
		if (f > hc_most_in_flight) {
			hc_most_in_flight = f;
		}
		hc_flight_hist[f <= 1 ? 0 : f <= 2 ? 1 : f <= 4 ? 2 : f <= 8 ? 3 : f <= 16 ? 4 : 5]++;
	}
	lck_mtx_unlock(&hc_lock);
	return s;
}

static void
hc_give(struct hc_slot *s)
{
	uint32_t bit = 1u << (s - hc_slots);

	lck_mtx_lock(&hc_lock);
	if ((hc_retired & bit) == 0) {
		hc_free |= bit;
	}
	hc_in_flight--;
	if (hc_free == 0 && hc_in_flight == 0) {
		hc_dead = true;                 /* (every slot retired: nothing left to read with) */
	}
	wakeup(&hc_free);
	lck_mtx_unlock(&hc_lock);
}

/*
 * Bytes [offset, offset + len) of logical unit lun into dst: the blocks that cover them, a slot's
 * buffer at a time, with as many slots in flight at once as are free (at least one), the wanted
 * bytes copied out of each as it is done.
 */
int
ufshc_read(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len)
{
	struct {
		struct hc_slot *slot;
		uint32_t lba, blocks, skip, take;
		uint8_t *to;
	} q[SLOTS];
	uint32_t head = 0, tail = 0, per = hc_slot_buffer / BLOCK;
	int error = 0;

	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	while ((len > 0 && error == 0) || head != tail) {
		/* as many more reads as there are free slots (and one, waiting for it, if none is in flight) */
		while (len > 0 && error == 0 && tail - head < SLOTS) {
			uint64_t first = offset / BLOCK, skip = offset % BLOCK;
			uint64_t blocks = (skip + len + BLOCK - 1) / BLOCK, take;
			struct hc_slot *s = hc_take(head == tail);
			struct hc_cmd c;
			int e;

			if (s == NULL) {
				if (head == tail) {
					error = ENXIO;                  /* the path went off while waiting */
				}
				break;
			}
			if (blocks > per) {
				blocks = per;
			}
			if (first + blocks > 0xffffffffULL) {
				hc_give(s);
				error = EINVAL;
				break;
			}
			take = blocks * BLOCK - skip;
			if (take > len) {
				take = len;
			}
			hc_make_read(&c, lun, (uint8_t)s->number, (uint32_t)first, (uint32_t)blocks);
			/* nothing of the buffer is left in a cache to be written back over what the controller writes */
			if (!hc_standalone_lowdma) {
				FlushPoC_DcacheRegion((vm_offset_t)s->data, (size_t)blocks * BLOCK);
			}
			e = hc_place(s, &c, (uint32_t)blocks * BLOCK);
			if (e == 0) {
				e = hc_ring(s);
			}
			if (e == 0 && hc_hang_after != 0 && hc_requests >= hc_hang_after &&
			    os_atomic_cmpxchg(&hc_hanging, 0, 1, relaxed)) {
				hc_hang(s->number);
			}
			if (e != 0) {
				hc_give(s);
				error = e;
				break;
			}
			q[tail % SLOTS].slot = s;
			q[tail % SLOTS].lba = (uint32_t)first;
			q[tail % SLOTS].blocks = (uint32_t)blocks;
			q[tail % SLOTS].skip = (uint32_t)skip;
			q[tail % SLOTS].take = (uint32_t)take;
			q[tail % SLOTS].to = dst;
			tail++;
			offset += take;
			dst += take;
			len -= take;
		}
		/* the oldest one done, copied out, its slot free again */
		if (head != tail) {
			typeof(q[0]) *e = &q[head % SLOTS];
			char what[48];
			int r;

			snprintf(what, sizeof(what), "LUN %u, blocks %u..%u", lun, e->lba, e->lba + e->blocks - 1);
			r = hc_complete(e->slot, what, false);
			if (r == 0) {
				if (!hc_standalone_lowdma) {
					FlushPoC_DcacheRegion((vm_offset_t)e->slot->data, (size_t)e->blocks * BLOCK);
				}
				os_atomic_inc(&hc_requests, relaxed);
				os_atomic_add(&hc_bytes, (uint64_t)e->blocks * BLOCK, relaxed);
				if (error == 0) {
					if (hc_standalone_lowdma) {
						volatile const uint8_t *src = (volatile const uint8_t *)(e->slot->data + e->skip);
						uint8_t *dst_p = e->to;
						uint32_t i = 0;

						if (((uintptr_t)src & 7) == 0) {
							for (; i + 8 <= e->take; i += 8) {
								uint64_t w = *(volatile const uint64_t *)(uintptr_t)(src + i);

								memcpy(dst_p + i, &w, 8);
							}
						}
						for (; i < e->take; i++) {
							dst_p[i] = src[i];
						}
					} else {
						memcpy(e->to, e->slot->data + e->skip, e->take);
					}
				}
			} else if (error == 0) {
				error = r;
			}
			if (r != ETIMEDOUT) {
				hc_give(e->slot);                       /* (a slot that never came back is not used again) */
			}
			head++;
		}
	}
	return error;
}

/* ---- the proof, and the switches ---- */

/* UEFI's slot 0 holds a read (what the controller would run were it to take no notice of this list) */
static const char *
hc_uefi_slot0(uint8_t *upiu, uint32_t *dw0)
{
	uint64_t ucd = (uint64_t)hc_uefi_list[5] << 32 | hc_uefi_list[4];
	volatile const uint8_t *u;

	*dw0 = hc_uefi_list[0];
	if (ucd < hc_uefi_map_pa || ucd + 32 > hc_uefi_map_pa + hc_uefi_map_size) {
		return "UEFI's command descriptor is not where it was";
	}
	u = (volatile const uint8_t *)(hc_uefi_map_va + (ucd - hc_uefi_map_pa));
	for (int i = 0; i < 32; i++) {
		upiu[i] = u[i];
	}
	return hc_refusal(upiu, *dw0, 0xff, true) == NULL ? NULL : "UEFI's slot 0 does not hold a read";
}

/* This kernel's slot 0: TEST UNIT READY rung, and its status must come back in this list */
static int
hc_prove(void)
{
	struct hc_slot *s = &hc_slots[SLOT_PROOF];
	struct hc_cmd c;
	uint32_t ocs;
	int e;

	hc_make_tur(&c, (uint8_t)__builtin_ctz(hc_lun_mask), SLOT_PROOF);
	e = hc_place(s, &c, 0);
	if (e == 0) {
		e = hc_ring(s);
	}
	if (e == 0) {
		e = hc_complete(s, "the proof's TEST UNIT READY", true);
	}
	ocs = s->utrd[2] & 0xff;
	hc_proofs++;
	if (e != 0 || ocs != OCS_SUCCESS) {
		hc_say("ufs: native: proof FAILED (%d): this list's slot 0 has OCS %x after its doorbell -- the controller "
		    "did not run it from this list\n", e, ocs);
		return e != 0 ? e : EIO;
	}
	lck_mtx_lock(&hc_lock);
	hc_proven = true;
	lck_mtx_unlock(&hc_lock);
	hc_say("ufs: native: proof: TEST UNIT READY in this list's slot 0 came back here (OCS 0, response %02x, status %02x)\n",
	    ((volatile const uint8_t *)s->ucd)[UCD_RESPONSE + 6], ((volatile const uint8_t *)s->ucd)[UCD_RESPONSE + 7]);
	return 0;
}

struct hc_put_back_result {
	uint32_t db_before, db_after_clear, lo, hi, rsr, db, is, cnr, cnr_ours;
	bool cleared, ok;
};

/*
 * UEFI's list back into the controller: what is in flight waited for (1 s), cleared if it does
 * not finish (every slot of this list is this kernel's), the list stopped, UEFI's address
 * written, the list started, read back. Interrupts off, no locks, no printing (the quiesce).
 */
static void
hc_put_back(struct hc_put_back_result *r)
{
	uint64_t t;

	bzero(r, sizeof(*r));
	for (t = mach_absolute_time(); (r->db_before = hc_read(UFSHC_UTRLDBR)) != 0 && hc_us_since(t) < 1000000;) {
		__builtin_arm_yield();
	}
	if (r->db_before != 0 && hc_read(UFSHC_UTRLBA) == hc_list_lo && hc_read(UFSHC_UTRLBAU) == hc_list_hi) {
		r->cleared = true;
		hc_retired |= r->db_before;     /* (the device is not told: it may yet finish them) */
		hc_free &= ~r->db_before;
		hc_write(UFSHC_UTRLCLR, 0);
		for (t = mach_absolute_time(); (r->db_after_clear = hc_read(UFSHC_UTRLDBR)) != 0 && hc_us_since(t) < 1000000;) {
			__builtin_arm_yield();
		}
	}
	/* the completion notifications this kernel's requests left: exactly those bits, written with ones */
	r->cnr_ours = hc_read(UFSHC_UTRLCNR) & ~hc_cnr_in;
	if (r->cnr_ours != 0) {
		hc_write(UFSHC_UTRLCNR, r->cnr_ours);
	}
	hc_write(UFSHC_UTRLRSR, 0);
	for (t = mach_absolute_time(); (hc_read(UFSHC_UTRLRSR) & 1) && hc_us_since(t) < 5000;) {
		__builtin_arm_yield();
	}
	hc_write(UFSHC_UTRLBA, hc_loader.uefi_lo);
	hc_write(UFSHC_UTRLBAU, hc_loader.uefi_hi);
	hc_write(UFSHC_UTRLRSR, 1);
	r->lo = hc_read(UFSHC_UTRLBA);
	r->hi = hc_read(UFSHC_UTRLBAU);
	r->rsr = hc_read(UFSHC_UTRLRSR);
	r->db = hc_read(UFSHC_UTRLDBR);
	r->is = hc_read(UFSHC_IS);
	r->cnr = hc_read(UFSHC_UTRLCNR);
	r->ok = r->lo == hc_loader.uefi_lo && r->hi == hc_loader.uefi_hi && (r->rsr & 1);
	if (r->ok) {
		*hc_loader.list_in = 0;
		(*hc_loader.switched_out)++;
		hc_switch_out_count++;
	}
}

static void
hc_put_back_print(const char *why, const struct hc_put_back_result *r, bool late)
{
	void (*say)(const char *, ...) = late ? hc_say_late : hc_say;

	if (r->cleared) {
		say("ufs: native: %s: doorbell %08x did not clear in 1 s: this kernel's slots cleared (UTRLCLR), doorbell "
		    "then %08x\n", why, r->db_before, r->db_after_clear);
	}
	say("ufs: native: %s: transfer list %s UEFI's %08x:%08x (run %u, doorbell %08x; IS %08x, at the switch %08x; "
	    "completion %08x after clearing this kernel's %08x, at the switch %08x%s)\n", why, r->ok ? "back to" :
	    "NOT BACK TO", r->hi, r->lo, r->rsr, r->db, r->is, hc_is_in, r->cnr, r->cnr_ours, hc_cnr_in,
	    r->cnr == hc_cnr_in ? ", as it was" : ", NOT AS IT WAS");
}

/*
 * This kernel's list into the controller (the caller holds the loader's mailbox: nothing is asked
 * of UEFI meanwhile). prove: then slot 0's TEST UNIT READY, before anything is read.
 */
int
ufshc_switch_in(bool prove)
{
	uint32_t lo, hi, db, rsr, hcs, uefi_dw0 = 0;
	uint8_t uefi_upiu[32] = { 0 };
	const char *no = NULL;
	struct hc_put_back_result undo;
	boolean_t istate;
	bool undone = false;

	if (!hc_usable || hc_dead || hc_closed) {
		return ENXIO;
	}
	lck_mtx_lock(&hc_lock);
	if (hc_in) {
		lck_mtx_unlock(&hc_lock);
		return 0;
	}
	istate = ml_set_interrupts_enabled(FALSE);
	if (*hc_loader.take_back != 0) {
		no = "the loader has taken the controller back";
	} else if (hc_retired & (1u << SLOT_PROOF)) {
		no = "the proof's slot was cleared once, and its command may yet come back";
	} else if (!hc_standalone) {
		no = hc_uefi_slot0(uefi_upiu, &uefi_dw0);
	}
	lo = hc_read(UFSHC_UTRLBA);
	hi = hc_read(UFSHC_UTRLBAU);
	db = hc_read(UFSHC_UTRLDBR);
	rsr = hc_read(UFSHC_UTRLRSR);
	hcs = hc_read(UFSHC_HCS);
	if (no == NULL) {
		if (lo != hc_loader.uefi_lo || hi != hc_loader.uefi_hi) {
			no = "the controller's list is not UEFI's";
		} else if (db != 0) {
			no = "a request in flight";
		} else if ((rsr & 1) == 0 || (hcs & HCS_UTRLRDY) == 0) {
			no = "the list is not running, or not ready";
		}
	}
	if (no == NULL) {
		uint64_t t;

		hc_is_in = hc_read(UFSHC_IS);
		hc_cnr_in = hc_read(UFSHC_UTRLCNR);
		hc_write(UFSHC_UTRLRSR, 0);
		for (t = mach_absolute_time(); (hc_read(UFSHC_UTRLRSR) & 1) && hc_us_since(t) < 5000;) {
			__builtin_arm_yield();
		}
		if (hc_read(UFSHC_UTRLRSR) & 1) {
			no = "the list did not stop";
			hc_write(UFSHC_UTRLRSR, 1);     /* (UEFI's list, running, as it was) */
		} else {
			hc_write(UFSHC_UTRLBA, hc_list_lo);
			hc_write(UFSHC_UTRLBAU, hc_list_hi);
			hc_write(UFSHC_UTRLRSR, 1);
			lo = hc_read(UFSHC_UTRLBA);
			hi = hc_read(UFSHC_UTRLBAU);
			rsr = hc_read(UFSHC_UTRLRSR);
			if (lo != hc_list_lo || hi != hc_list_hi || (rsr & 1) == 0) {
				no = "the controller did not take this list";
				hc_put_back(&undo);
				undone = true;
				hc_lost = !undo.ok;
			} else {
				hc_in = true;
				hc_proven = !prove;     /* (no read is rung before the proof has come back) */
				*hc_loader.cnr_at_switch = hc_cnr_in;
				*hc_loader.list_in = 1;
				(*hc_loader.switched_in)++;
				hc_switch_in_count++;
			}
		}
	}
	ml_set_interrupts_enabled(istate);
	lck_mtx_unlock(&hc_lock);
	if (undone) {
		hc_put_back_print("undoing", &undo, false);
		if (!undo.ok) {
			hc_say("ufs: native: this kernel's list may still be in the controller: nothing more is asked of UEFI's driver, "
			    "nor of this one, until the phone restarts\n");
			hc_off();
		}
	}
	if (no != NULL) {
		hc_say("ufs: native: this kernel's list not put in: %s (list %08x:%08x, doorbell %08x, run %08x, HCS %08x; UEFI's "
		    "slot 0 %08x, CDB %02x)\n", no, hi, lo, db, rsr, hcs, uefi_dw0, uefi_upiu[16]);
		return EIO;
	}
	hc_say("ufs: native: transfer list switched from UEFI's %08x:%08x to this kernel's %08x:%08x (doorbell 0, run %u; "
	    "IS %08x, completion %08x; UEFI's slot 0 holds a read: %08x, CDB %02x)\n", hc_loader.uefi_hi,
	    hc_loader.uefi_lo, hi, lo, rsr, hc_is_in, hc_cnr_in, uefi_dw0, uefi_upiu[16]);
	if (prove) {
		int e = hc_prove();

		if (e != 0) {
			ufshc_switch_out("after the failed proof");
			hc_off();
			return e;
		}
	}
	return 0;
}

/* UEFI's list back (the caller holds the loader's mailbox) */
int
ufshc_switch_out(const char *why)
{
	struct hc_put_back_result r;
	uint64_t started;
	boolean_t istate;

	lck_mtx_lock(&hc_lock);
	if (!hc_in) {
		lck_mtx_unlock(&hc_lock);
		return 0;
	}
	hc_in = false;                          /* nothing more is rung */
	wakeup(&hc_free);
	lck_mtx_unlock(&hc_lock);
	/* what is in flight finishes (whoever waits for it sees it done) */
	for (started = mach_absolute_time(); hc_read(UFSHC_UTRLDBR) != 0 && hc_us_since(started) < 2000000;) {
		IOSleep(1);
	}
	lck_mtx_lock(&hc_lock);
	istate = ml_set_interrupts_enabled(FALSE);
	hc_put_back(&r);
	ml_set_interrupts_enabled(istate);
	lck_mtx_unlock(&hc_lock);
	hc_put_back_print(why, &r, false);
	if (!r.ok) {
		hc_lost = true;
		hc_say("ufs: native: this kernel's list may still be in the controller: nothing more is asked of UEFI's driver, "
		    "nor of this one, until the phone restarts\n");
		hc_off();
		return EIO;
	}
	return 0;
}

/* this kernel's list is in the controller -- or may be: one not seen to go back counts as in (UEFI's driver must not ring) */
bool
ufshc_list_in(void)
{
	return hc_in || hc_lost;
}

bool
ufshc_available(void)
{
	return hc_usable && !hc_dead && !hc_closed;
}

void
ufshc_set_luns(uint32_t mask)
{
	hc_lun_mask = mask & 0xff;
}

static void
hc_report(const char *when, bool late)
{
	(late ? hc_say_late : hc_say)("ufs: native: %s: %llu reads, %llu errors, %llu bytes, %llu ms waiting (summed over reads), at most %llu "
	    "in flight, %llu refused, list in %llu times and out %llu times, %llu proofs%s\n", when, hc_requests, hc_errors,
	    hc_bytes, hc_wait_us / 1000, hc_most_in_flight, hc_refused, hc_switch_in_count, hc_switch_out_count, hc_proofs,
	    hc_dead ? "; THE PATH IS OFF" : "");
	{
		uint64_t wait_ns, lock_ns;

		absolutetime_to_nanoseconds(hc_slot_wait_ticks, &wait_ns);
		absolutetime_to_nanoseconds(hc_lock_ticks, &lock_ns);
		(late ? hc_say_late : hc_say)("ufs: native: %s: %llu doorbell reads while waiting (%llu a read), %llu waits for a "
		    "free slot (%llu ms), %llu ms taking the slots' lock; reads put in with 1 in flight %llu, 2 %llu, 3-4 %llu, "
		    "5-8 %llu, 9-16 %llu, more %llu\n", when, hc_polls, hc_requests ? hc_polls / hc_requests : 0, hc_slot_waits,
		    wait_ns / 1000000, lock_ns / 1000000, hc_flight_hist[0], hc_flight_hist[1], hc_flight_hist[2],
		    hc_flight_hist[3], hc_flight_hist[4], hc_flight_hist[5]);
		(late ? hc_say_late : hc_say)("ufs: native: %s: waiters spin %u us, then sleep: %llu slept; the poller %llu "
		    "rounds, %llu doorbell reads\n", when, hc_spin_us, hc_sleeps, hc_poller_rounds, hc_poller_polls);
	}
}

void
ufshc_report(const char *when)
{
	if (hc_usable) {
		hc_report(when, false);
	}
}

/* ---- the probe ---- */

/*
 * What the controller looks like as UEFI left it, and whether this kernel may put a list of its
 * own in (only == true: say so and do not use it).
 */
static bool ufshc_probe_standalone(uint64_t hc_pa, bool only);

bool
ufshc_probe(const struct ufshc_loader *loader, bool only)
{
	uint32_t cap, ver, hcs, hce, is, ie, iacr, ahit, base, baseu, db, rsr, cnr, tm_base, tm_baseu, tm_db, tm_rsr;
	uint32_t uefi_dw0 = 0, slots = 31;
	uint8_t uefi_upiu[32] = { 0 };
	uint64_t uefi_pa;
	const char *no = NULL;
	vm_offset_t area;

	if (loader->hc_pa != 0 && loader->area_pa == 0 && loader->slots == 0) {
		return ufshc_probe_standalone(loader->hc_pa, only);
	}
	if (!hc_whitelist_selftest()) {
		return false;
	}
	hc_loader = *loader;
	/*
	 * ufs_native_buffer=BYTES: each slot's buffer, whole blocks up to 4 MB (default 256 KB).
	 * ufs_native_slots=N: how many slots carry reads, 1 to 31 (default 31).
	 */
	PE_parse_boot_argn("ufs_native_buffer", &hc_slot_buffer, sizeof(hc_slot_buffer));
	if (hc_slot_buffer < BLOCK || hc_slot_buffer > (4u << 20) || hc_slot_buffer % BLOCK) {
		hc_slot_buffer = SLOT_BUFFER_DEFAULT;
	}
	PE_parse_boot_argn("ufs_native_slots", &slots, sizeof(slots));
	if (slots < 1 || slots > SLOTS - 1) {
		slots = SLOTS - 1;
	}
	PE_parse_boot_argn("ufs_native_leave", &hc_leave, sizeof(hc_leave));
	PE_parse_boot_argn("ufs_native_hang", &hc_hang_after, sizeof(hc_hang_after));
	hc_at = loader->hc_pa;
	if (loader->hc_pa == 0 || (loader->hc_pa & 0xfff) || loader->area_pa == 0 || loader->slots != SLOTS || (loader->area_pa & 0x3ff) ||
	    loader->ucd_size < UCD_PRDT + 16 * (hc_slot_buffer / PRD_MAX + 1) || (loader->ucd_offset & 0x7f) ||
	    (loader->ucd_size & 0x7f) || loader->ucd_offset < SLOTS * 32 ||
	    loader->area_size < loader->ucd_offset + SLOTS * loader->ucd_size) {
		hc_say("ufs: native: not used: the loader offers no area for a list (or not one as expected: controller %llx, "
		    "area %llx of %u, command descriptors at %u of %u)\n", loader->hc_pa, loader->area_pa, loader->area_size,
		    loader->ucd_offset, loader->ucd_size);
		return false;
	}
	if (pmap_valid_address(loader->area_pa) || pmap_valid_address(loader->area_pa + loader->area_size - 1)) {
		hc_say("ufs: native: not used: the loader's area %llx is memory this kernel manages\n", loader->area_pa);
		return false;
	}
	hc = ml_io_map(UFSHC_PHYS, UFSHC_SIZE);
	cap = hc_read(UFSHC_CAP);
	ver = hc_read(UFSHC_VER);
	hcs = hc_read(UFSHC_HCS);
	hce = hc_read(UFSHC_HCE);
	is = hc_read(UFSHC_IS);
	ie = hc_read(UFSHC_IE);
	iacr = hc_read(UFSHC_UTRIACR);
	ahit = hc_read(UFSHC_AHIT);
	base = hc_read(UFSHC_UTRLBA);
	baseu = hc_read(UFSHC_UTRLBAU);
	db = hc_read(UFSHC_UTRLDBR);
	rsr = hc_read(UFSHC_UTRLRSR);
	cnr = hc_read(UFSHC_UTRLCNR);
	tm_base = hc_read(UFSHC_UTMRLBA);
	tm_baseu = hc_read(UFSHC_UTMRLBAU);
	tm_db = hc_read(UFSHC_UTMRLDBR);
	tm_rsr = hc_read(UFSHC_UTMRLRSR);
	hc_say("ufs: native: controller at %llx: CAP %08x (%u slots, 64-bit %s), VER %08x, HCDDID %08x, HCPMID %08x\n",
	    UFSHC_PHYS, cap, CAP_NUTRS(cap), (cap & CAP_64AS) ? "yes" : "no", ver, hc_read(UFSHC_HCDDID),
	    hc_read(UFSHC_HCPMID));
	hc_say("ufs: native: HCE %08x, HCS %08x, IS %08x, IE %08x, UTRIACR %08x, AHIT %08x\n", hce, hcs, is, ie, iacr, ahit);
	hc_say("ufs: native: transfer list %08x:%08x (the loader's note of UEFI's: %08x:%08x), doorbell %08x, run %08x, "
	    "completion %08x; task management list %08x:%08x, doorbell %08x, run %08x\n", baseu, base, loader->uefi_hi,
	    loader->uefi_lo, db, rsr, cnr, tm_baseu, tm_base, tm_db, tm_rsr);
	uefi_pa = (uint64_t)baseu << 32 | base;

	if ((hce & 1) == 0) {
		no = "the controller is not enabled";
	} else if ((hcs & (HCS_DP | HCS_UTRLRDY)) != (HCS_DP | HCS_UTRLRDY)) {
		no = "no device present or the transfer list not ready";
	} else if ((rsr & 1) == 0) {
		no = "the transfer list is not running";
	} else if (ver < 0x200 || ver >= 0x500) {
		no = "a controller version other than 2.x, 3.x or 4.x";
	} else if (CAP_NUTRS(cap) < SLOTS) {
		no = "fewer than 32 slots";
	} else if ((cap & CAP_64AS) == 0) {
		no = "no 64-bit addressing";
	} else if (is & IS_FATAL) {
		no = "an error status";
	} else if (base != loader->uefi_lo || baseu != loader->uefi_hi) {
		no = "the transfer list is not the one the loader noted as UEFI's";
	} else if (db != 0) {
		no = "a request in flight";
	} else if (pmap_valid_address(uefi_pa)) {
		no = "UEFI's transfer list is in memory this kernel manages";
	}
	if (no == NULL) {
		/* UEFI's list and command descriptor (the page they are in), not cached here, only read */
		hc_uefi_map_pa = uefi_pa & ~(uint64_t)PAGE_MASK;
		hc_uefi_map_size = PAGE_SIZE;
		hc_uefi_map_va = ml_io_map_unmappable((vm_offset_t)hc_uefi_map_pa, PAGE_SIZE, VM_WIMG_WCOMB);
		hc_uefi_list = (volatile uint32_t *)(hc_uefi_map_va + (uefi_pa - hc_uefi_map_pa));
		hc_say("ufs: native: UEFI's slot 0: %08x %08x %08x %08x %08x %08x %08x %08x\n", hc_uefi_list[0], hc_uefi_list[1],
		    hc_uefi_list[2], hc_uefi_list[3], hc_uefi_list[4], hc_uefi_list[5], hc_uefi_list[6], hc_uefi_list[7]);
		no = hc_uefi_slot0(uefi_upiu, &uefi_dw0);
		hc_say("ufs: native: UEFI's last command: UPIU %02x %02x %02x %02x, CDB %02x %02x %02x %02x %02x %02x %02x %02x "
		    "%02x %02x\n", uefi_upiu[0], uefi_upiu[1], uefi_upiu[2], uefi_upiu[3], uefi_upiu[16], uefi_upiu[17],
		    uefi_upiu[18], uefi_upiu[19], uefi_upiu[20], uefi_upiu[21], uefi_upiu[22], uefi_upiu[23], uefi_upiu[24],
		    uefi_upiu[25]);
	}
	if (no != NULL) {
		hc_say("ufs: native: not used: %s; the storage is read through the loader\n", no);
		return false;
	}
	if (only) {
		hc_say("ufs: native: as expected; ufs_native=2 asks for no more than this look\n");
		return false;
	}

	/* this kernel's list and command descriptors, in the loader's area; every slot TEST UNIT READY to begin with */
	area = ml_io_map_unmappable((vm_offset_t)(loader->area_pa & ~(uint64_t)PAGE_MASK),
	    (vm_size_t)round_page((loader->area_pa & PAGE_MASK) + loader->area_size), VM_WIMG_WCOMB) +
	    (vm_offset_t)(loader->area_pa & PAGE_MASK);
	hc_list_lo = (uint32_t)loader->area_pa;
	hc_list_hi = (uint32_t)(loader->area_pa >> 32);
	for (uint32_t i = 0; i < SLOTS; i++) {
		struct hc_slot *s = &hc_slots[i];
		struct hc_cmd c;

		s->number = i;
		s->utrd = (volatile uint32_t *)(area + 32 * i);
		s->ucd = (volatile uint32_t *)(area + loader->ucd_offset + i * loader->ucd_size);
		s->ucd_pa = loader->area_pa + loader->ucd_offset + i * loader->ucd_size;
		if (i >= 1 && i <= slots) {
			vm_offset_t data = 0;

			if (kmem_alloc_contig(kernel_map, &data, round_page(hc_slot_buffer), PAGE_MASK, 0, 0,
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				hc_say("ufs: native: not used: no memory for the slots' buffers\n");
				return false;
			}
			s->data = (uint8_t *)data;
			s->data_pa = kvtophys(data);
			FlushPoC_DcacheRegion(data, hc_slot_buffer);
		}
		hc_make_tur(&c, 0, (uint8_t)i);
		if (hc_place(s, &c, 0) != 0) {
			hc_say("ufs: native: not used: slot %u would not take its TEST UNIT READY\n", i);
			return false;
		}
	}
	/* boot-arg ufs_native_spin=US: how long a waiter looks at its slot before it sleeps, at most 5000 (default 40) */
	PE_parse_boot_argn("ufs_native_spin", &hc_spin_us, sizeof(hc_spin_us));
	if (hc_spin_us > 5000) {
		hc_spin_us = 5000;
	}
	{
		thread_t th;

		if (kernel_thread_start(hc_poller, NULL, &th) != KERN_SUCCESS) {
			hc_say("ufs: native: not used: no poller thread\n");
			return false;
		}
		thread_deallocate(th);
	}
	hc_nslots = slots;
	hc_free = (uint32_t)(((1ULL << (slots + 1)) - 1) & ~1ULL);       /* slots 1..n */
	hc_usable = true;
	hc_say("ufs: native: usable: a list of %u slots at %llx (the loader's), reads in %u of them, %u KB each (the logical units reads may go to are set by board/ufs.c)%s\n",
	    SLOTS, loader->area_pa, slots, hc_slot_buffer >> 10, hc_leave ? "; ufs_native_leave=1: the list is left in "
	    "at the end, for the loader to take back" : "");
	return true;
}

/*
 * Standalone strictly-read-only UFSHC probe when UEFI omitted Block I/O handles (no ufs_shared_pa=).
 * Uses the board's platform.ufs controller as UEFI left it in legacy UTRL mode, carves a 384 KB
 * read-only UTRL/UCD/buffer region from lowdma= [2.5 MB .. 2.875 MB) (or kmem_alloc_contig fallback),
 * enforces the identical read-only SCSI whitelist, and restores UEFI's UTRLBA/UTRLBAU on quiesce.
 */
#define UFSHC_LOWDMA_AREA_OFF   0x280000u       /* 128 KB UTRL (1 KB) + 32 * 2 KB UCD */
#define UFSHC_LOWDMA_DATA_OFF   0x2a0000u       /* 4 * 64 KB slot data buffers = 256 KB */
#define UFSHC_STANDALONE_SLOTS  4u
#define UFSHC_STANDALONE_BUFSZ  (64u << 10)
#define UFSHC_STANDALONE_UCD_OFF 1024u
#define UFSHC_STANDALONE_UCD_SZ  2048u
#define UFSHC_STANDALONE_AREA_SZ (UFSHC_STANDALONE_UCD_OFF + SLOTS * UFSHC_STANDALONE_UCD_SZ)

/* SM8850 (pudding/canoe) GCC UFS_PHY GDSC & CBCR offsets (verified from gcc-canoe.ko) and APPS SMMU SID 0x60 */
#define UFSHC_SM8850_PHYS               0x01d84000ULL
#define UFSHC_SM8850_GCC_PHYS           0x00100000ULL
#define UFSHC_SM8850_GCC_SIZE           0x00100000ULL
#define UFSHC_SM8850_UFS_PHY_GDSC       0x77004u        /* gcc_ufs_phy_gdsc */
#define UFSHC_SM8850_UFS_PHY_CFG_GDSCR  0x77008u        /* gcc_ufs_phy_gdsc cfg_gdscr */
#define UFSHC_SM8850_UFS_MEM_PHY_GDSC   0x9e000u        /* gcc_ufs_mem_phy_gdsc */
#define UFSHC_SM8850_UFS_AXI_CBCR       0x77018u        /* gcc_ufs_phy_axi_clk */
#define UFSHC_SM8850_UFS_AHB_CBCR       0x77028u        /* gcc_ufs_phy_ahb_clk (iface_clk) */
#define UFSHC_SM8850_UFS_AXI_RCG        0x77034u        /* gcc_ufs_phy_axi_clk_src */
#define UFSHC_SM8850_UFS_UNIPRO_CBCR    0x7706cu        /* gcc_ufs_phy_unipro_core_clk */
#define UFSHC_SM8850_UFS_ICE_CBCR       0x7707cu        /* gcc_ufs_phy_ice_core_clk */
#define UFSHC_SM8850_UFS_ICE_RCG        0x7708cu        /* gcc_ufs_phy_ice_core_clk_src */
#define UFSHC_SM8850_UFS_UNIPRO_RCG     0x770a4u        /* gcc_ufs_phy_unipro_core_clk_src */
#define UFSHC_SM8850_UFS_PHY_AUX_CBCR   0x770bcu        /* gcc_ufs_phy_phy_aux_clk */
#define UFSHC_SM8850_AGGRE_UFS_AXI_CBCR 0x770f0u        /* gcc_aggre_ufs_phy_axi_clk */
#define UFSHC_GCC_GDSC_SW_COLLAPSE      (1u << 0)
#define UFSHC_GCC_GDSC_PWR_ON           (1u << 31)
#define UFSHC_GCC_CBCR_ENABLE           (1u << 0)
#define UFSHC_GCC_CBCR_CLK_OFF          (1u << 31)

#define UFSHC_SM8850_SMMU_PHYS          0x15000000ULL
#define UFSHC_SM8850_SMMU_SIZE          0x00100000ULL
#define UFSHC_SM8850_UFS_SID            0x60u

static const uint32_t hc_sm8850_cbcrs[6] = {
	UFSHC_SM8850_UFS_AHB_CBCR,      /* 0: iface_clk (required for MMIO) */
	UFSHC_SM8850_UFS_AXI_CBCR,      /* 1: core_clk */
	UFSHC_SM8850_AGGRE_UFS_AXI_CBCR,/* 2: bus_aggr_clk */
	UFSHC_SM8850_UFS_UNIPRO_CBCR,   /* 3: core_clk_unipro */
	UFSHC_SM8850_UFS_ICE_CBCR,      /* 4: core_clk_ice */
	UFSHC_SM8850_UFS_PHY_AUX_CBCR,  /* 5: phy_aux */
};

static void
hc_sm8850_standalone_cleanup(void)
{
	if (hc_smmu_installed && hc_smmu != 0) {
		wr(hc_smmu + SMMU_SMR(hc_smmu_slot), 0u);
		wr(hc_smmu + SMMU_S2CR(hc_smmu_slot), 0u);
		hakios_barrier();
		hc_smmu_installed = false;
	}
	if (hc_gcc != 0) {
		for (int i = 5; i >= 0; i--) {
			if (hc_gcc_cbcr_added & (1u << i)) {
				uint32_t v = rd(hc_gcc + hc_sm8850_cbcrs[i]);

				wr(hc_gcc + hc_sm8850_cbcrs[i], v & ~UFSHC_GCC_CBCR_ENABLE);
			}
		}
		hc_gcc_cbcr_added = 0;
		if (hc_gcc_uncollapsed) {
			uint32_t v = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC);

			wr(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC, v | UFSHC_GCC_GDSC_SW_COLLAPSE);
			hc_gcc_uncollapsed = false;
		}
		hakios_barrier();
	}
}

/*
 * Check (and when allow_enable is true, safely bring up) SM8850 GCC UFS_PHY GDSC + CBCR clocks
 * BEFORE touching 0x01d84000 so a gated UFS bus can never stall AHB and trip TZ WDT.
 */
static bool
hc_sm8850_gcc_ready(bool allow_enable)
{
	uint32_t gdsc, cfg, mem_gdsc, c[6];
	bool pwr_on, changed = false;

	if (hc_gcc == 0) {
		hc_gcc = ml_io_map((vm_offset_t)UFSHC_SM8850_GCC_PHYS, (vm_size_t)UFSHC_SM8850_GCC_SIZE);
		if (hc_gcc == 0) {
			hc_say("ufs: native standalone: could not map SM8850 GCC at %llx\n", UFSHC_SM8850_GCC_PHYS);
			return false;
		}
	}
	gdsc = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC);
	cfg = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_CFG_GDSCR);
	mem_gdsc = rd(hc_gcc + UFSHC_SM8850_UFS_MEM_PHY_GDSC);
	for (unsigned i = 0; i < 6; i++) {
		c[i] = rd(hc_gcc + hc_sm8850_cbcrs[i]);
	}
	hc_say("ufs: native standalone: GCC pre: gdsc=%08x cfg=%08x mem_gdsc=%08x ahb=%08x axi=%08x aggre=%08x "
	    "unipro=%08x ice=%08x aux=%08x\n", gdsc, cfg, mem_gdsc, c[0], c[1], c[2], c[3], c[4], c[5]);
	hc_say("ufs: native standalone: GCC RCGs: axi=%08x/%08x unipro=%08x/%08x ice=%08x/%08x\n",
	    rd(hc_gcc + UFSHC_SM8850_UFS_AXI_RCG), rd(hc_gcc + UFSHC_SM8850_UFS_AXI_RCG + 4u),
	    rd(hc_gcc + UFSHC_SM8850_UFS_UNIPRO_RCG), rd(hc_gcc + UFSHC_SM8850_UFS_UNIPRO_RCG + 4u),
	    rd(hc_gcc + UFSHC_SM8850_UFS_ICE_RCG), rd(hc_gcc + UFSHC_SM8850_UFS_ICE_RCG + 4u));

	pwr_on = ((gdsc | cfg) & UFSHC_GCC_GDSC_PWR_ON) != 0u;
	if (!allow_enable) {
		if (!pwr_on || (c[0] & UFSHC_GCC_CBCR_CLK_OFF) != 0u || (c[1] & UFSHC_GCC_CBCR_CLK_OFF) != 0u) {
			hc_say("ufs: native standalone: GCC UFS_PHY GDSC/clocks halted — skipping 0x01d84000 MMIO to prevent bus hang\n");
			return false;
		}
		return true;
	}

	if (!pwr_on || (gdsc & UFSHC_GCC_GDSC_SW_COLLAPSE) != 0u) {
		uint64_t t = mach_absolute_time();

		if ((gdsc & UFSHC_GCC_GDSC_SW_COLLAPSE) != 0u) {
			wr(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC, gdsc & ~UFSHC_GCC_GDSC_SW_COLLAPSE);
			hakios_barrier();
			hc_gcc_uncollapsed = true;
			changed = true;
		}
		while ((((gdsc = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC)) |
		    (cfg = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_CFG_GDSCR))) & UFSHC_GCC_GDSC_PWR_ON) == 0u &&
		    hc_us_since(t) < 10000u) {
			__builtin_arm_yield();
		}
	}
	for (unsigned i = 0; i < 6; i++) {
		if ((c[i] & UFSHC_GCC_CBCR_CLK_OFF) != 0u) {
			uint64_t t = mach_absolute_time();

			if ((c[i] & UFSHC_GCC_CBCR_ENABLE) == 0u) {
				wr(hc_gcc + hc_sm8850_cbcrs[i], c[i] | UFSHC_GCC_CBCR_ENABLE);
				hakios_barrier();
				hc_gcc_cbcr_added |= (1u << i);
				changed = true;
			}
			while (((c[i] = rd(hc_gcc + hc_sm8850_cbcrs[i])) & UFSHC_GCC_CBCR_CLK_OFF) != 0u &&
			    hc_us_since(t) < 10000u) {
				__builtin_arm_yield();
			}
		}
	}
	if (changed) {
		gdsc = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_GDSC);
		cfg = rd(hc_gcc + UFSHC_SM8850_UFS_PHY_CFG_GDSCR);
		for (unsigned i = 0; i < 6; i++) {
			c[i] = rd(hc_gcc + hc_sm8850_cbcrs[i]);
		}
		hc_say("ufs: native standalone: GCC post: gdsc=%08x cfg=%08x ahb=%08x axi=%08x aggre=%08x "
		    "unipro=%08x ice=%08x aux=%08x\n", gdsc, cfg, c[0], c[1], c[2], c[3], c[4], c[5]);
	}
	pwr_on = ((gdsc | cfg) & UFSHC_GCC_GDSC_PWR_ON) != 0u;
	if (!pwr_on || (c[0] & UFSHC_GCC_CBCR_CLK_OFF) != 0u || (c[1] & UFSHC_GCC_CBCR_CLK_OFF) != 0u ||
	    (c[2] & UFSHC_GCC_CBCR_CLK_OFF) != 0u) {
		hc_say("ufs: native standalone: GCC UFS prerequisites still OFF (pwr_on=%u ahb=%08x axi=%08x aggre=%08x) — "
		    "aborting before 0x01d84000 MMIO\n", pwr_on ? 1u : 0u, c[0], c[1], c[2]);
		hc_sm8850_standalone_cleanup();
		return false;
	}
	return true;
}

static bool
hc_sm8850_smmu_check(bool allow_install)
{
	uint32_t scr0, idr0, idr1, sgfsr, sgfsynr1, count, banks, pages;
	int match_slot = -1;
	uint32_t match_s2cr = 0, match_cb_sctlr = 0;
	uint32_t free_slot = ~0u;

	if (hc_smmu == 0) {
		hc_smmu = ml_io_map((vm_offset_t)UFSHC_SM8850_SMMU_PHYS, (vm_size_t)UFSHC_SM8850_SMMU_SIZE);
		if (hc_smmu == 0) {
			hc_say("ufs: native standalone: could not map APPS SMMU at %llx\n", UFSHC_SM8850_SMMU_PHYS);
			return !allow_install;
		}
	}
	scr0 = rd(hc_smmu + SMMU_SCR0);
	idr0 = rd(hc_smmu + SMMU_IDR0);
	idr1 = rd(hc_smmu + SMMU_IDR1);
	sgfsr = rd(hc_smmu + SMMU_SGFSR);
	sgfsynr1 = rd(hc_smmu + SMMU_SGFSYNR1);
	count = (idr0 & 0xffu) < 128u ? (idr0 & 0xffu) : 128u;
	banks = idr1 & 0xffu;
	pages = 1u << (((idr1 >> 28) & 7u) + 1u);

	for (uint32_t i = 0; i < count; i++) {
		uint32_t smr = rd(hc_smmu + SMMU_SMR(i));

		if ((smr & (1u << 31)) == 0u) {
			if (free_slot == ~0u) {
				free_slot = i;
			}
			continue;
		}
		uint32_t mask = (smr >> 16) & 0x7fffu;

		if (((smr ^ UFSHC_SM8850_UFS_SID) & 0x7fffu & ~mask) == 0u) {
			match_slot = (int)i;
			match_s2cr = rd(hc_smmu + SMMU_S2CR(i));
			if (((match_s2cr >> 16) & 3u) == 0u && (idr1 >> 31) == 0u && pages <= 128u &&
			    (match_s2cr & 0xffu) < banks) {
				uint32_t cb = (pages + (match_s2cr & 0xffu)) * 0x1000u;

				match_cb_sctlr = rd(hc_smmu + cb + SMMU_CB_SCTLR);
			}
			break;
		}
	}
	hc_say("ufs: native standalone: SMMU SCR0=%08x IDR0=%08x IDR1=%08x SGFSR=%08x(%08x) SID 0x%x slot=%d s2cr=%08x cb_sctlr=%08x\n",
	    scr0, idr0, idr1, sgfsr, sgfsynr1, UFSHC_SM8850_UFS_SID, match_slot, match_s2cr, match_cb_sctlr);
	if (!allow_install) {
		return true;
	}
	if ((scr0 & 1u) != 0u) {
		return true;    /* CLIENTPD=1: whole SMMU bypassed */
	}
	if (match_slot >= 0) {
		uint32_t type = (match_s2cr >> 16) & 3u;

		if (type == 1u || (type == 0u && (match_cb_sctlr & 1u) == 0u)) {
			return true;
		}
		hc_say("ufs: native standalone: SMMU SID 0x%x is translating/faulting (slot=%d s2cr=%08x cb_sctlr=%08x) — refusing DMA\n",
		    UFSHC_SM8850_UFS_SID, match_slot, match_s2cr, match_cb_sctlr);
		return false;
	}
	if ((scr0 & (1u << 10)) == 0u) {
		return true;    /* USFCFG=0: unmatched streams bypass */
	}
	if (free_slot == ~0u || (idr1 >> 31) != 0u || banks < 2u || pages > 128u) {
		hc_say("ufs: native standalone: SMMU USFCFG=1 and no free SMR slot for SID 0x%x\n", UFSHC_SM8850_UFS_SID);
		return false;
	}
	{
		uint32_t bank = banks - 1u;
		uint32_t cb = (pages + bank) * 0x1000u;

		if ((rd(hc_smmu + cb + SMMU_CB_SCTLR) & 1u) != 0u) {
			hc_say("ufs: native standalone: SMMU last bank %u is busy (sctlr=%08x)\n", bank, rd(hc_smmu + cb + SMMU_CB_SCTLR));
			return false;
		}
		if (rd(hc_smmu + 0x1000u + SMMU_CBAR(bank)) != 0x10000u ||
		    rd(hc_smmu + 0x1000u + SMMU_CBA2R(bank)) != SMMU_CBA2R_64_BIT) {
			wr(hc_smmu + cb + SMMU_CB_SCTLR, 0u);
			wr(hc_smmu + 0x1000u + SMMU_CBA2R(bank), SMMU_CBA2R_64_BIT);
			wr(hc_smmu + 0x1000u + SMMU_CBAR(bank), 0x10000u);
		}
		wr(hc_smmu + SMMU_S2CR(free_slot), bank);
		wr(hc_smmu + SMMU_SMR(free_slot), (1u << 31) | UFSHC_SM8850_UFS_SID);
		hakios_barrier();
		if (rd(hc_smmu + SMMU_SMR(free_slot)) != ((1u << 31) | UFSHC_SM8850_UFS_SID)) {
			hc_say("ufs: native standalone: SMMU rejected SMR write for SID 0x%x\n", UFSHC_SM8850_UFS_SID);
			return false;
		}
		hc_smmu_installed = true;
		hc_smmu_slot = free_slot;
		hc_say("ufs: native standalone: SMMU SID 0x%x pass-through installed (slot=%u bank=%u)\n",
		    UFSHC_SM8850_UFS_SID, free_slot, bank);
	}
	return true;
}

static bool
ufshc_probe_standalone(uint64_t hc_pa, bool only)
{
	uint32_t cap, ver, hcs, hce, is, ie, iacr, ahit, base, baseu, db, rsr, cnr, tm_base, tm_baseu, tm_db, tm_rsr;
	uint32_t mcq_cfg = 0;
	const char *no = NULL;
	uint64_t low_pa = 0, low_mb = 0, area_pa = 0;
	vm_offset_t area = 0, data_va = 0;
	uint64_t data_pa_base = 0;

	if (!hc_whitelist_selftest()) {
		return false;
	}
	if (hc_pa == 0 || (hc_pa & 0xfff)) {
		hc_say("ufs: native standalone: invalid controller address %llx\n", hc_pa);
		return false;
	}
	if (hc_pa == UFSHC_SM8850_PHYS) {
		bool gcc_ok = hc_sm8850_gcc_ready(!only);

		if (only) {
			(void)hc_sm8850_smmu_check(false);
		}
		if (!gcc_ok) {
			return false;
		}
		if (!only && !hc_sm8850_smmu_check(true)) {
			hc_sm8850_standalone_cleanup();
			return false;
		}
	}
	hc_at = hc_pa;
	hc = ml_io_map(UFSHC_PHYS, UFSHC_SIZE);
	if (hc == 0) {
		hc_say("ufs: native standalone: could not map controller at %llx\n", UFSHC_PHYS);
		hc_sm8850_standalone_cleanup();
		return false;
	}
	cap = hc_read(UFSHC_CAP);
	ver = hc_read(UFSHC_VER);
	hcs = hc_read(UFSHC_HCS);
	hce = hc_read(UFSHC_HCE);
	is = hc_read(UFSHC_IS);
	ie = hc_read(UFSHC_IE);
	iacr = hc_read(UFSHC_UTRIACR);
	ahit = hc_read(UFSHC_AHIT);
	base = hc_read(UFSHC_UTRLBA);
	baseu = hc_read(UFSHC_UTRLBAU);
	db = hc_read(UFSHC_UTRLDBR);
	rsr = hc_read(UFSHC_UTRLRSR);
	cnr = hc_read(UFSHC_UTRLCNR);
	tm_base = hc_read(UFSHC_UTMRLBA);
	tm_baseu = hc_read(UFSHC_UTMRLBAU);
	tm_db = hc_read(UFSHC_UTMRLDBR);
	tm_rsr = hc_read(UFSHC_UTMRLRSR);
	if (ver >= 0x400 && (cap & CAP_MCQS)) {
		mcq_cfg = hc_read(UFSHC_MCQ_CFG);
	}
	hc_say("ufs: native standalone: controller at %llx: CAP %08x (%u slots, 64-bit %s, MCQS %u), VER %08x, HCDDID %08x, HCPMID %08x\n",
	    UFSHC_PHYS, cap, CAP_NUTRS(cap), (cap & CAP_64AS) ? "yes" : "no", (cap & CAP_MCQS) ? 1u : 0u, ver,
	    hc_read(UFSHC_HCDDID), hc_read(UFSHC_HCPMID));
	hc_say("ufs: native standalone: HCE %08x, HCS %08x, IS %08x, IE %08x, UTRIACR %08x, AHIT %08x, MCQ_CFG %08x\n",
	    hce, hcs, is, ie, iacr, ahit, mcq_cfg);
	hc_say("ufs: native standalone: UEFI transfer list %08x:%08x, doorbell %08x, run %08x, completion %08x; task list %08x:%08x, doorbell %08x, run %08x\n",
	    baseu, base, db, rsr, cnr, tm_baseu, tm_base, tm_db, tm_rsr);

	if (cap == 0 || cap == 0xffffffffu) {
		no = "invalid CAP register";
	} else if ((hce & 1) == 0) {
		no = "the controller is not enabled";
	} else if ((hcs & (HCS_DP | HCS_UTRLRDY)) != (HCS_DP | HCS_UTRLRDY)) {
		no = "no device present or the transfer list not ready";
	} else if ((mcq_cfg & 1) != 0) {
		no = "controller is in MCQ mode (not legacy UTRL)";
	} else if ((rsr & 1) == 0) {
		no = "the transfer list is not running";
	} else if (ver < 0x200 || ver >= 0x500) {
		no = "a controller version other than 2.x, 3.x or 4.x";
	} else if (CAP_NUTRS(cap) < SLOTS) {
		no = "fewer than 32 slots";
	} else if ((cap & CAP_64AS) == 0) {
		no = "no 64-bit addressing";
	} else if (is & IS_FATAL) {
		no = "an error status";
	} else if (db != 0) {
		no = "a request in flight";
	}
	if (no != NULL) {
		hc_say("ufs: native standalone: not used: %s\n", no);
		hc_sm8850_standalone_cleanup();
		return false;
	}
	if (only) {
		hc_say("ufs: native standalone: as expected; ufs_native=2 asks for no more than this look\n");
		return false;
	}

	bzero(&hc_loader, sizeof(hc_loader));
	hc_loader.hc_pa = hc_pa;
	hc_loader.slots = SLOTS;
	hc_loader.ucd_offset = UFSHC_STANDALONE_UCD_OFF;
	hc_loader.ucd_size = UFSHC_STANDALONE_UCD_SZ;
	hc_loader.area_size = UFSHC_STANDALONE_AREA_SZ;
	hc_loader.uefi_lo = base;
	hc_loader.uefi_hi = baseu;
	hc_standalone_take_back = 0;
	hc_standalone_list_in = 0;
	hc_standalone_sw_in = 0;
	hc_standalone_sw_out = 0;
	hc_standalone_cnr = 0;
	hc_loader.take_back = &hc_standalone_take_back;
	hc_loader.list_in = &hc_standalone_list_in;
	hc_loader.switched_in = &hc_standalone_sw_in;
	hc_loader.switched_out = &hc_standalone_sw_out;
	hc_loader.cnr_at_switch = &hc_standalone_cnr;

	hc_slot_buffer = UFSHC_STANDALONE_BUFSZ;
	if (PE_parse_boot_argn("lowdma", &low_pa, sizeof(low_pa)) &&
	    PE_parse_boot_argn("lowdma_mb", &low_mb, sizeof(low_mb)) &&
	    low_pa != 0 && low_mb >= 4 && low_pa + (low_mb << 20) <= 0x100000000ULL) {
		area_pa = low_pa + UFSHC_LOWDMA_AREA_OFF;
		data_pa_base = low_pa + UFSHC_LOWDMA_DATA_OFF;
		area = ml_io_map_unmappable((vm_offset_t)area_pa, round_page(UFSHC_STANDALONE_AREA_SZ), VM_WIMG_WCOMB);
		data_va = ml_io_map_unmappable((vm_offset_t)data_pa_base,
		    UFSHC_STANDALONE_SLOTS * UFSHC_STANDALONE_BUFSZ, VM_WIMG_WCOMB);
		if (area == 0 || data_va == 0) {
			hc_say("ufs: native standalone: could not map lowdma region at %llx\n", area_pa);
			hc_sm8850_standalone_cleanup();
			return false;
		}
		hc_standalone_lowdma = true;
	} else {
		vm_offset_t mem = 0;

		if (kmem_alloc_contig(kernel_map, &mem, round_page(UFSHC_STANDALONE_AREA_SZ), PAGE_MASK, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			hc_say("ufs: native standalone: no memory for transfer list\n");
			hc_sm8850_standalone_cleanup();
			return false;
		}
		area = mem;
		area_pa = kvtophys(mem);
		hc_standalone_lowdma = false;
	}
	hc_loader.area_pa = area_pa;
	hc_list_lo = (uint32_t)area_pa;
	hc_list_hi = (uint32_t)(area_pa >> 32);

	for (uint32_t i = 0; i < SLOTS; i++) {
		struct hc_slot *s = &hc_slots[i];
		struct hc_cmd c;

		s->number = i;
		s->utrd = (volatile uint32_t *)(area + 32 * i);
		s->ucd = (volatile uint32_t *)(area + UFSHC_STANDALONE_UCD_OFF + i * UFSHC_STANDALONE_UCD_SZ);
		s->ucd_pa = area_pa + UFSHC_STANDALONE_UCD_OFF + i * UFSHC_STANDALONE_UCD_SZ;
		if (i >= 1 && i <= UFSHC_STANDALONE_SLOTS) {
			if (hc_standalone_lowdma) {
				uint32_t idx = i - 1;

				s->data = (uint8_t *)(data_va + (vm_size_t)idx * UFSHC_STANDALONE_BUFSZ);
				s->data_pa = data_pa_base + (uint64_t)idx * UFSHC_STANDALONE_BUFSZ;
			} else {
				vm_offset_t data = 0;

				if (kmem_alloc_contig(kernel_map, &data, round_page(hc_slot_buffer), PAGE_MASK, 0, 0,
				    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
					hc_say("ufs: native standalone: no memory for slot %u buffer\n", i);
					hc_sm8850_standalone_cleanup();
					return false;
				}
				s->data = (uint8_t *)data;
				s->data_pa = kvtophys(data);
				FlushPoC_DcacheRegion(data, hc_slot_buffer);
			}
		}
		hc_make_tur(&c, 0, (uint8_t)i);
		if (hc_place(s, &c, 0) != 0) {
			hc_say("ufs: native standalone: slot %u would not take its TEST UNIT READY\n", i);
			hc_sm8850_standalone_cleanup();
			return false;
		}
	}
	{
		thread_t th;

		if (kernel_thread_start(hc_poller, NULL, &th) != KERN_SUCCESS) {
			hc_say("ufs: native standalone: no poller thread\n");
			hc_sm8850_standalone_cleanup();
			return false;
		}
		thread_deallocate(th);
	}
	hc_standalone = true;
	hc_nslots = UFSHC_STANDALONE_SLOTS;
	hc_free = (uint32_t)(((1ULL << (UFSHC_STANDALONE_SLOTS + 1)) - 1) & ~1ULL);
	hc_usable = true;
	hc_say("ufs: native standalone: usable (STRICT READ-ONLY): %u slots at %llx (%s), %u read slots of %u KB each\n",
	    SLOTS, area_pa, hc_standalone_lowdma ? "lowdma <4GB" : "kmem", UFSHC_STANDALONE_SLOTS, hc_slot_buffer >> 10);
	return true;
}

/*
 * Before the kernel gives the phone back to the loader (loader_return, the other processors
 * already stopped): nothing more is sent, what is in flight is waited for, UEFI's list put back.
 * No locks (a stopped processor may hold one).
 */
void
hakios_ufs_quiesce(void)
{
	struct hc_put_back_result r;

	if (hc_kept_count != 0) {
		hc_say_late("ufs: native: what happened in this run, again:\n");
		for (uint32_t i = hc_kept_count > KEPT_LINES ? hc_kept_count - KEPT_LINES : 0; i < hc_kept_count; i++) {
			const char *line = hc_kept[i % KEPT_LINES];

			hc_say_late("> %s%s", line, line[0] != 0 && line[strlen(line) - 1] == '\n' ? "" : "...\n");
		}
	}
	if (!hc_usable) {
		return;
	}
	hc_closed = true;
	hakios_barrier();
	hc_say_late("ufs: native: at the end: entered with doorbell %08x, %u reads of this kernel's in flight, its list %s\n",
	    hc_read(UFSHC_UTRLDBR), hc_in_flight, hc_in ? "in" : "out");
	if (!hc_in && hc_read(UFSHC_UTRLBA) == hc_loader.uefi_lo && hc_read(UFSHC_UTRLBAU) == hc_loader.uefi_hi &&
	    (hc_read(UFSHC_UTRLRSR) & 1)) {
		hc_say_late("ufs: native: at the end: UEFI's list is in (doorbell %08x)\n", hc_read(UFSHC_UTRLDBR));
		hc_report("at the end", true);
		hc_sm8850_standalone_cleanup();
		return;
	}
	hc_in = false;
	if (hc_leave) {
		hc_say_late("ufs: native: at the end: this kernel's list LEFT IN for the loader to take back "
		    "(ufs_native_leave=1; doorbell %08x)\n", hc_read(UFSHC_UTRLDBR));
		hc_report("at the end", true);
		hc_sm8850_standalone_cleanup();
		return;
	}
	hc_put_back(&r);
	hc_put_back_print("at the end", &r, true);
	hc_report("at the end", true);
	hc_sm8850_standalone_cleanup();
}
