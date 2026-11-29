/*
 * Qualcomm MHI MMIO + BHI / BHIE firmware loader + IPCR/QMI polling transport + GICv3 ITS scaffolding.
 *
 * Implements Milestone M5.2 for Xiaomi 17 (pudding / SM8850) WCN786x (Peach, 17cb:110e):
 *   - Safe MHI/BHI/BHIE register layout discovery & validation over BAR0
 *   - Non-blocking + bounded-timeout MHI boot state machine (PBL -> BHI SBL -> READY -> M0 -> BHIE -> MISSION_MODE)
 *   - Little-endian packed MHI context & ring element helpers (zero unaligned memory UB)
 *   - Polling-mode event ring processing + MHI IPCR/QMI channel 20 (TX) / 21 (RX) send/recv primitives
 *   - ARM GICv3 ITS read-only probe and MAPC/MAPD/MAPTI/INVALL/SYNC command packet encoders for SID 0x1401
 */
#include <string.h>
#include <sys/board/mhi_bhi.h>

/* ---- Internal Safe Helpers --------------------------------------------------------------------- */

static inline uint32_t
mhi_rd32(const struct hakios_mhi_ctx *m, uint32_t reg)
{
	return m->io.read32(m->io.ctx, reg);
}

static inline void
mhi_wr32(const struct hakios_mhi_ctx *m, uint32_t reg, uint32_t val)
{
	m->io.write32(m->io.ctx, reg, val);
}

/*
 * MHI 64-bit doorbell write ordering (verified from Xiaomi 17 mhi.ko mhi_write_db):
 * MUST write UPPER 32 bits (reg_lo + 4) FIRST, then LOWER 32 bits (reg_lo) SECOND.
 * Writing the lower 32 bits commits the 64-bit pointer and triggers the device doorbell.
 */
static inline void
mhi_write_db64(const struct hakios_mhi_ctx *m, uint32_t reg_lo, uint64_t val)
{
	mhi_wr32(m, reg_lo + 4u, (uint32_t)(val >> 32));
	mhi_wr32(m, reg_lo, (uint32_t)val);
}

static inline void
mhi_sleep_us(const struct hakios_mhi_ctx *m, uint32_t us)
{
	if (m->io.sleep_us != NULL) {
		m->io.sleep_us(m->io.ctx, us);
	}
}

static inline void
mhi_barrier(void)
{
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#else
	__asm__ volatile ("" ::: "memory");
#endif
}

/*
 * Device-GRE / write-combined DMA-safe zero & copy helpers: never invoke XNU bzero/memset/memcpy
 * (which emit arm64 `dc zva` or unaligned SIMD stores and fault with ESR 0x96000061 on Device-GRE).
 */
static void
mhi_dma_zero(void *dst, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)dst;

	while (len != 0u && (((uintptr_t)p) & 7u) != 0u) {
		*p++ = 0u;
		len--;
	}
	{
		volatile uint64_t *p64 = (volatile uint64_t *)(uintptr_t)p;

		while (len >= 8u) {
			*p64++ = 0ULL;
			len -= 8u;
		}
		p = (volatile uint8_t *)(uintptr_t)p64;
	}
	while (len != 0u) {
		*p++ = 0u;
		len--;
	}
	mhi_barrier();
}

static void
mhi_dma_copy_to(void *dst, const void *src, size_t len)
{
	volatile uint8_t *d = (volatile uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (len != 0u && (((uintptr_t)d) & 3u) != 0u) {
		*d++ = *s++;
		len--;
	}
	if ((((uintptr_t)s) & 3u) == 0u) {
		volatile uint32_t *d32 = (volatile uint32_t *)(uintptr_t)d;
		const uint32_t *s32 = (const uint32_t *)(uintptr_t)s;

		while (len >= 4u) {
			*d32++ = *s32++;
			len -= 4u;
		}
		d = (volatile uint8_t *)(uintptr_t)d32;
		s = (const uint8_t *)(uintptr_t)s32;
	}
	while (len != 0u) {
		*d++ = *s++;
		len--;
	}
	mhi_barrier();
}

static void
mhi_dma_copy_from(void *dst, const void *src, size_t len)
{
	uint8_t *d = (uint8_t *)dst;
	const volatile uint8_t *s = (const volatile uint8_t *)src;

	while (len != 0u && (((uintptr_t)s) & 3u) != 0u) {
		*d++ = *s++;
		len--;
	}
	if ((((uintptr_t)d) & 3u) == 0u) {
		uint32_t *d32 = (uint32_t *)(uintptr_t)d;
		const volatile uint32_t *s32 = (const volatile uint32_t *)(uintptr_t)s;

		while (len >= 4u) {
			*d32++ = *s32++;
			len -= 4u;
		}
		d = (uint8_t *)(uintptr_t)d32;
		s = (const volatile uint8_t *)(uintptr_t)s32;
	}
	while (len != 0u) {
		*d++ = *s++;
		len--;
	}
}

static inline void
put_le32(uint8_t *p, uint32_t v)
{
	volatile uint8_t *vp = (volatile uint8_t *)p;

	if ((((uintptr_t)vp) & 3u) == 0u) {
		*(volatile uint32_t *)(uintptr_t)vp = v;
		return;
	}
	vp[0] = (uint8_t)(v & 0xffu);
	vp[1] = (uint8_t)((v >> 8) & 0xffu);
	vp[2] = (uint8_t)((v >> 16) & 0xffu);
	vp[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline void
put_le64(uint8_t *p, uint64_t v)
{
	put_le32(p, (uint32_t)v);
	put_le32(p + 4, (uint32_t)(v >> 32));
}

static inline uint32_t
get_le32(const uint8_t *p)
{
	const volatile uint8_t *vp = (const volatile uint8_t *)p;

	if ((((uintptr_t)vp) & 3u) == 0u) {
		return *(const volatile uint32_t *)(uintptr_t)vp;
	}
	return (uint32_t)vp[0] | ((uint32_t)vp[1] << 8) |
	       ((uint32_t)vp[2] << 16) | ((uint32_t)vp[3] << 24);
}

static inline uint64_t
get_le64(const uint8_t *p)
{
	return (uint64_t)get_le32(p) | ((uint64_t)get_le32(p + 4) << 32);
}

static inline uint32_t
align_up_u32(uint32_t v, uint32_t align)
{
	return (v + align - 1u) & ~(align - 1u);
}

static void
write_tre(uint8_t *ring_va, uint32_t idx, const struct hakios_mhi_tre *tre)
{
	uint8_t *slot = ring_va + (size_t)idx * MHI_TRE_BYTES;

	put_le64(slot + 0, tre->ptr);
	put_le32(slot + 8, tre->dword2);
	put_le32(slot + 12, tre->dword3);
}

static void
read_tre(const uint8_t *ring_va, uint32_t idx, struct hakios_mhi_tre *tre)
{
	const uint8_t *slot = ring_va + (size_t)idx * MHI_TRE_BYTES;

	tre->ptr = get_le64(slot + 0);
	tre->dword2 = get_le32(slot + 8);
	tre->dword3 = get_le32(slot + 12);
}

static enum hakios_mhi_phase
mhi_fail(struct hakios_mhi_ctx *m, enum hakios_mhi_err err)
{
	m->failed_phase = m->phase;
	m->error = err;
	m->phase = MHI_PHASE_FAILED;
	return m->phase;
}

/* ---- Firmware Naming & Register Open ----------------------------------------------------------- */

void
hakios_mhi_fw_names(uint32_t soc_hw_ver, struct hakios_mhi_fw_names *out)
{
	if (out == NULL) {
		return;
	}
	if (MHI_SOC_HW_VER_MAJOR(soc_hw_ver) >= 2u || soc_hw_ver == 0u) {
		/* Xiaomi 17 (pudding) carries WCN786x Peach v2 (amss20.bin / tmel_peach_20.elf). */
		out->sbl_tmel = "tmel_peach_20.elf";
		out->amss = "amss20.bin";
		out->phy_ucode = "phy_ucode20.elf";
		out->aux_ucode = "aux_ucode20.elf";
	} else {
		out->sbl_tmel = "tmel_peach_10.elf";
		out->amss = "amss.bin";
		out->phy_ucode = "phy_ucode.elf";
		out->aux_ucode = "aux_ucode.elf";
	}
}

int
hakios_mhi_open(struct hakios_mhi_ctx *m, const struct hakios_mhi_io *io)
{
	uint32_t reglen, bhi, bhie, chdb, erdb;

	if (m == NULL || io == NULL || io->read32 == NULL || io->write32 == NULL) {
		return -1;
	}
	memset(m, 0, sizeof(*m));
	m->io = *io;

	reglen = io->bar_size != 0u ? io->bar_size : mhi_rd32(m, MHI_REG_REGLEN);
	bhi = mhi_rd32(m, MHI_REG_BHIOFF);
	bhie = mhi_rd32(m, MHI_REG_BHIEOFF);
	chdb = mhi_rd32(m, MHI_REG_CHDBOFF);
	erdb = mhi_rd32(m, MHI_REG_ERDBOFF);

	/* Reject unmapped / 0xffffffff reads or out-of-bounds sub-blocks before touching them. */
	if (reglen < 0x100u || reglen > 0x00400000u ||
	    bhi < 0x100u || (bhi & 3u) != 0u || bhi > reglen - (BHI_REG_ERRDBG3 + 4u) ||
	    bhie < 0x100u || (bhie & 3u) != 0u || bhie > reglen - (BHIE_REG_TXVECSTATUS + 4u)) {
		m->phase = MHI_PHASE_FAILED;
		m->error = MHI_ERR_LAYOUT;
		return -1;
	}

	m->reglen = reglen;
	m->version = mhi_rd32(m, MHI_REG_VER);
	m->bhi_off = bhi;
	m->bhie_off = bhie;
	m->chdb_off = chdb;
	m->erdb_off = erdb;
	m->soc_hw_ver = (reglen >= MHI_TCSR_SOC_HW_VERSION + 4u) ? mhi_rd32(m, MHI_TCSR_SOC_HW_VERSION) : 0u;
	m->ee = mhi_rd32(m, m->bhi_off + BHI_REG_EXECENV);
	m->state = (mhi_rd32(m, MHI_REG_STATUS) >> MHI_STATE_SHIFT) & MHI_STATE_MASK;
	m->phase = MHI_PHASE_IDLE;
	m->error = MHI_ERR_NONE;
	return 0;
}

uint32_t
hakios_mhi_read_ee(struct hakios_mhi_ctx *m)
{
	if (m == NULL || m->io.read32 == NULL || m->bhi_off == 0u) {
		return 0xffffffffu;
	}
	m->ee = mhi_rd32(m, m->bhi_off + BHI_REG_EXECENV);
	return m->ee;
}

uint32_t
hakios_mhi_read_state(struct hakios_mhi_ctx *m)
{
	if (m == NULL || m->io.read32 == NULL) {
		return 0xffffffffu;
	}
	m->state = (mhi_rd32(m, MHI_REG_STATUS) >> MHI_STATE_SHIFT) & MHI_STATE_MASK;
	return m->state;
}

uint32_t
hakios_mhi_read_soc_hw_ver(struct hakios_mhi_ctx *m)
{
	if (m == NULL || m->io.read32 == NULL || m->reglen < MHI_TCSR_SOC_HW_VERSION + 4u) {
		return 0u;
	}
	m->soc_hw_ver = mhi_rd32(m, MHI_TCSR_SOC_HW_VERSION);
	return m->soc_hw_ver;
}

/* ---- BHIE Scatter-Gather Vector Table Construction --------------------------------------------- */

uint32_t
hakios_mhi_bhie_build_table(struct hakios_bhie_vec_entry *table, uint32_t max_entries,
    const uint64_t *seg_pas, uint32_t seg_count, uint32_t image_size, uint32_t segment_size)
{
	uint32_t needed;

	if (table == NULL || seg_pas == NULL || image_size == 0u || segment_size == 0u) {
		return 0u;
	}
	/* Overflow-safe ceil division. */
	needed = (image_size - 1u) / segment_size + 1u;
	if (needed > max_entries || needed > seg_count) {
		return 0u;
	}
	for (uint32_t i = 0; i < needed; i++) {
		uint32_t remaining = image_size - i * segment_size;
		uint32_t chunk = remaining < segment_size ? remaining : segment_size;
		uint8_t *slot = (uint8_t *)&table[i];

		if (seg_pas[i] == 0u) {
			return 0u;
		}
		put_le64(slot + 0, seg_pas[i]);
		put_le64(slot + 8, (uint64_t)chunk);
	}
	mhi_barrier();
	return needed;
}

/* ---- MHI Context Array & Ring Setup ------------------------------------------------------------ */

uint32_t
hakios_mhi_context_area_size(void)
{
	uint32_t ev_off = MHI_MAX_CHANNELS * MHI_CTX_BYTES;
	uint32_t cmd_off = ev_off + MHI_EVENT_RINGS * MHI_CTX_BYTES;
	uint32_t cur = align_up_u32(cmd_off + MHI_CTX_BYTES, 4096u);

	/* Each MHI ring MUST be naturally aligned to its ring length (page-align each ring). */
	cur += align_up_u32(MHI_EV0_ELEMENTS * MHI_TRE_BYTES, 4096u);
	cur += align_up_u32(MHI_EV1_ELEMENTS * MHI_TRE_BYTES, 4096u);
	cur += align_up_u32(MHI_CMD_RING_ELEMENTS * MHI_TRE_BYTES, 4096u);
	return align_up_u32(cur, 4096u);
}

bool
hakios_mhi_init_contexts(struct hakios_mhi_ctx *m, void *ctx_va, uint64_t ctx_pa, uint32_t ctx_bytes)
{
	static const uint32_t ev_elems[MHI_EVENT_RINGS] = { MHI_EV0_ELEMENTS, MHI_EV1_ELEMENTS };
	uint32_t need = hakios_mhi_context_area_size();
	uint32_t ev_off, cmd_off, cur;
	uint64_t ev_base[MHI_EVENT_RINGS];
	uint64_t cmd_base;
	uint32_t erdb;

	if (m == NULL || ctx_va == NULL || ctx_pa == 0u || ctx_bytes < need) {
		return false;
	}
	mhi_dma_zero(ctx_va, need);

	ev_off = MHI_MAX_CHANNELS * MHI_CTX_BYTES;
	cmd_off = ev_off + MHI_EVENT_RINGS * MHI_CTX_BYTES;
	cur = align_up_u32(cmd_off + MHI_CTX_BYTES, 4096u);

	m->ctx_va = (uint8_t *)ctx_va;
	m->ctx_pa = ctx_pa;
	m->ctx_bytes = ctx_bytes;
	m->ev_ctx_off = ev_off;
	m->cmd_ctx_off = cmd_off;

	/* Event Ring 0: primary control/command/state events (intmod=0, msivec=1); Ring 1: transfer events (msivec=2). */
	for (uint32_t i = 0; i < MHI_EVENT_RINGS; i++) {
		uint8_t *ec = m->ctx_va + ev_off + i * MHI_CTX_BYTES;
		uint32_t ring_bytes = ev_elems[i] * MHI_TRE_BYTES;
		uint64_t init_wp;

		ev_base[i] = ctx_pa + cur;
		init_wp = ev_base[i] + ring_bytes - MHI_TRE_BYTES;

		put_le32(ec + 0, i == 0u ? 0u : (1u << 16));    /* intmod / flags */
		put_le32(ec + 4, MHI_ERSTYPE_VALID);            /* ertype = valid */
		put_le32(ec + 8, i + 1u);                       /* msivec */
		put_le64(ec + 12, ev_base[i]);                  /* rbase */
		put_le64(ec + 20, (uint64_t)ring_bytes);        /* rlen */
		put_le64(ec + 28, ev_base[i]);                  /* rp */
		put_le64(ec + 36, init_wp);                     /* wp */

		m->ev_ring[i].va = m->ctx_va + cur;
		m->ev_ring[i].pa = ev_base[i];
		m->ev_ring[i].elements = ev_elems[i];
		m->ev_ring[i].rp_idx = 0u;
		m->ev_ring[i].wp_idx = ev_elems[i] - 1u;
		m->ev_acked_rp[i] = ev_base[i];

		cur += align_up_u32(ring_bytes, 4096u);
	}

	/* Command Ring context (8 elements). */
	cmd_base = ctx_pa + cur;
	{
		uint8_t *cc = m->ctx_va + cmd_off;
		uint32_t cmd_bytes = MHI_CMD_RING_ELEMENTS * MHI_TRE_BYTES;

		put_le64(cc + 12, cmd_base);                    /* rbase */
		put_le64(cc + 20, (uint64_t)cmd_bytes);         /* rlen */
		put_le64(cc + 28, cmd_base);                    /* rp */
		put_le64(cc + 36, cmd_base);                    /* wp */

		m->cmd_ring.va = m->ctx_va + cur;
		m->cmd_ring.pa = cmd_base;
		m->cmd_ring.elements = MHI_CMD_RING_ELEMENTS;
		m->cmd_ring.rp_idx = 0u;
		m->cmd_ring.wp_idx = 0u;
	}
	mhi_barrier();

	/* Publish context base addresses and 32-bit DMA control/data windows to MHI MMIO. */
	mhi_wr32(m, MHI_REG_CCABAP_LOWER, (uint32_t)ctx_pa);
	mhi_wr32(m, MHI_REG_CCABAP_HIGHER, (uint32_t)(ctx_pa >> 32));
	mhi_wr32(m, MHI_REG_ECABAP_LOWER, (uint32_t)(ctx_pa + ev_off));
	mhi_wr32(m, MHI_REG_ECABAP_HIGHER, (uint32_t)((ctx_pa + ev_off) >> 32));
	mhi_wr32(m, MHI_REG_CRCBAP_LOWER, (uint32_t)(ctx_pa + cmd_off));
	mhi_wr32(m, MHI_REG_CRCBAP_HIGHER, (uint32_t)((ctx_pa + cmd_off) >> 32));

	mhi_wr32(m, MHI_REG_CTRLBASE_LOWER, 0u);
	mhi_wr32(m, MHI_REG_CTRLBASE_HIGHER, 0u);
	mhi_wr32(m, MHI_REG_CTRLLIMIT_LOWER, 0xffffffffu);
	mhi_wr32(m, MHI_REG_CTRLLIMIT_HIGHER, 0u);
	mhi_wr32(m, MHI_REG_DATABASE_LOWER, 0u);
	mhi_wr32(m, MHI_REG_DATABASE_HIGHER, 0u);
	mhi_wr32(m, MHI_REG_DATALIMIT_LOWER, 0xffffffffu);
	mhi_wr32(m, MHI_REG_DATALIMIT_HIGHER, 0u);

	/* Advertise event ring count in MHICFG bits [23:16] (NHWER [31:24] = 0). */
	mhi_wr32(m, MHI_REG_CFG, (mhi_rd32(m, MHI_REG_CFG) & 0x0000ffffu) | (MHI_EVENT_RINGS << 16));

	/*
	 * Refresh MHIVER / CHDBOFF / ERDBOFF after SBL/AMSS initializes MHI MMIO (matching
	 * mhi.ko mhi_init_mmio): during PBL (ee=0) these registers can read 0xdeadbeef/stale.
	 */
	{
		uint32_t ver = mhi_rd32(m, MHI_REG_VER);
		uint32_t chdb = mhi_rd32(m, MHI_REG_CHDBOFF);

		erdb = mhi_rd32(m, MHI_REG_ERDBOFF);
		if (ver != 0xffffffffu && ver != 0xdeadbeefu) {
			m->version = ver;
		}
		if (chdb >= 0x100u && chdb < m->reglen) {
			m->chdb_off = chdb;
		}
		if (erdb >= 0x100u && erdb < m->reglen) {
			m->erdb_off = erdb;
		}
	}

	/* Ring initial Event Ring doorbells (HIGH then LOW) so device can post events immediately on M0. */
	erdb = m->erdb_off;
	if (erdb >= 0x100u && erdb + 8u * MHI_EVENT_RINGS <= m->reglen) {
		for (uint32_t i = 0; i < MHI_EVENT_RINGS; i++) {
			uint64_t wp = ev_base[i] + (uint64_t)(ev_elems[i] - 1u) * MHI_TRE_BYTES;

			mhi_write_db64(m, erdb + 8u * i, wp);
		}
	}
	return true;
}

/* ---- MHI / BHI / BHIE Boot State Machine ------------------------------------------------------- */

static enum hakios_mhi_phase
start_bhi_sbl(struct hakios_mhi_ctx *m)
{
	mhi_wr32(m, m->bhi_off + BHI_REG_INTVEC, m->msi_vector);
	mhi_wr32(m, m->bhi_off + BHI_REG_IMGADDR_HIGH, (uint32_t)(m->sbl_pa >> 32));
	mhi_wr32(m, m->bhi_off + BHI_REG_IMGADDR_LOW, (uint32_t)m->sbl_pa);
	mhi_wr32(m, m->bhi_off + BHI_REG_IMGSIZE, m->sbl_size);
	mhi_wr32(m, m->bhi_off + BHI_REG_IMGTXDB, m->seq);
	m->phase = MHI_PHASE_SBL_LOADING;
	return m->phase;
}

static enum hakios_mhi_phase
start_bhie_image(struct hakios_mhi_ctx *m)
{
	m->seq = (m->seq + 1u) & MHI_BHI_SEQ_MASK;
	if (m->seq == 0u) {
		m->seq = 1u;
	}
	mhi_wr32(m, m->bhie_off + BHIE_REG_TXVECADDR_HIGH, (uint32_t)(m->table_pa >> 32));
	mhi_wr32(m, m->bhie_off + BHIE_REG_TXVECADDR_LOW, (uint32_t)m->table_pa);
	mhi_wr32(m, m->bhie_off + BHIE_REG_TXVECSIZE, m->table_size);
	mhi_wr32(m, m->bhie_off + BHIE_REG_TXVECDB, m->seq);
	m->phase = MHI_PHASE_IMAGE_LOADING;
	return m->phase;
}

enum hakios_mhi_phase
hakios_mhi_boot_begin(struct hakios_mhi_ctx *m, uint32_t msi_vector,
    uint64_t sbl_pa, uint32_t sbl_size, uint64_t table_pa, uint32_t table_size, uint32_t seq)
{
	uint32_t ee, status;

	if (m == NULL || sbl_pa == 0u || sbl_size == 0u || table_pa == 0u || table_size == 0u) {
		return m != NULL ? mhi_fail(m, MHI_ERR_BAD_ARG) : MHI_PHASE_FAILED;
	}
	if (m->phase != MHI_PHASE_IDLE) {
		return mhi_fail(m, MHI_ERR_BAD_STATE);
	}
	m->msi_vector = msi_vector;
	m->sbl_pa = sbl_pa;
	m->sbl_size = sbl_size;
	m->table_pa = table_pa;
	m->table_size = table_size;
	m->seq = seq & MHI_BHI_SEQ_MASK;
	if (m->seq == 0u) {
		m->seq = 1u;
	}

	ee = hakios_mhi_read_ee(m);
	if (ee == MHI_EE_AMSS || ee == MHI_EE_WFW) {
		m->phase = MHI_PHASE_MISSION_MODE;
		return m->phase;
	}
	if (ee != MHI_EE_PBL && ee != MHI_EE_EDL) {
		return mhi_fail(m, MHI_ERR_NOT_PBL);
	}

	status = mhi_rd32(m, MHI_REG_STATUS);
	m->state = (status >> MHI_STATE_SHIFT) & MHI_STATE_MASK;
	mhi_wr32(m, m->bhi_off + BHI_REG_INTVEC, msi_vector);
	if ((status & MHI_STATUS_SYSERR) != 0u || m->state == MHI_STATE_SYSERR) {
		mhi_wr32(m, MHI_REG_CTRL, MHI_CTRL_RESET);
		m->phase = MHI_PHASE_RESETTING;
		return m->phase;
	}
	return start_bhi_sbl(m);
}

enum hakios_mhi_phase
hakios_mhi_boot_step(struct hakios_mhi_ctx *m)
{
	uint32_t status, ee;

	if (m == NULL) {
		return MHI_PHASE_FAILED;
	}
	if (m->phase == MHI_PHASE_IDLE || m->phase == MHI_PHASE_MISSION_MODE ||
	    m->phase == MHI_PHASE_FAILED || m->phase == MHI_PHASE_NEED_CONTEXTS) {
		return m->phase;
	}

	status = mhi_rd32(m, MHI_REG_STATUS);
	if (status == 0xffffffffu) {
		/* Link may transiently retrain while SBL starts; wait for next poll. */
		return m->phase;
	}
	m->state = (status >> MHI_STATE_SHIFT) & MHI_STATE_MASK;

	if (m->phase == MHI_PHASE_RESETTING) {
		if ((mhi_rd32(m, MHI_REG_CTRL) & MHI_CTRL_RESET) != 0u) {
			return m->phase;
		}
		return start_bhi_sbl(m);
	}

	ee = hakios_mhi_read_ee(m);
	if (ee == MHI_EE_RDDM) {
		return mhi_fail(m, MHI_ERR_RDDM);
	}
	if ((status & MHI_STATUS_SYSERR) != 0u || m->state == MHI_STATE_SYSERR) {
		return mhi_fail(m, MHI_ERR_SYSERR);
	}

	switch (m->phase) {
	case MHI_PHASE_SBL_LOADING: {
		uint32_t bhi_st = mhi_rd32(m, m->bhi_off + BHI_REG_STATUS);
		uint32_t xfer;

		m->last_status = bhi_st;
		if (bhi_st == 0xffffffffu) {
			return m->phase;
		}
		xfer = bhi_st >> MHI_BHI_STATUS_SHIFT;
		if (xfer == MHI_BHI_XFER_ERROR) {
			m->errcode = mhi_rd32(m, m->bhi_off + BHI_REG_ERRCODE);
			return mhi_fail(m, MHI_ERR_BHI_XFER);
		}
		if (xfer != MHI_BHI_XFER_SUCCESS) {
			return m->phase;
		}
		m->phase = MHI_PHASE_WAIT_READY;
		return hakios_mhi_boot_step(m);
	}
	case MHI_PHASE_WAIT_READY:
		if ((mhi_rd32(m, MHI_REG_CTRL) & MHI_CTRL_RESET) != 0u ||
		    (status & MHI_STATUS_READY) == 0u) {
			return m->phase;
		}
		m->phase = MHI_PHASE_NEED_CONTEXTS;
		return m->phase;
	case MHI_PHASE_WAIT_SBL:
		if (ee == MHI_EE_AMSS || ee == MHI_EE_WFW) {
			m->phase = MHI_PHASE_MISSION_MODE;
			return m->phase;
		}
		if (ee != MHI_EE_SBL) {
			return m->phase;
		}
		return start_bhie_image(m);
	case MHI_PHASE_IMAGE_LOADING: {
		uint32_t tx_st = mhi_rd32(m, m->bhie_off + BHIE_REG_TXVECSTATUS);
		uint32_t xfer;

		m->last_status = tx_st;
		if (tx_st == 0xffffffffu) {
			return m->phase;
		}
		if ((tx_st & MHI_BHI_SEQ_MASK) != m->seq) {
			return m->phase;
		}
		xfer = tx_st >> MHI_BHI_STATUS_SHIFT;
		if (xfer == MHI_BHI_XFER_ERROR) {
			return mhi_fail(m, MHI_ERR_BHIE_XFER);
		}
		if (xfer != MHI_BHI_XFER_SUCCESS) {
			return m->phase;
		}
		m->phase = MHI_PHASE_WAIT_MISSION;
		return hakios_mhi_boot_step(m);
	}
	case MHI_PHASE_WAIT_MISSION:
		if (ee == MHI_EE_AMSS || ee == MHI_EE_WFW) {
			m->phase = MHI_PHASE_MISSION_MODE;
		}
		return m->phase;
	default:
		return m->phase;
	}
}

enum hakios_mhi_phase
hakios_mhi_boot_contexts_done(struct hakios_mhi_ctx *m)
{
	uint32_t ctrl;

	if (m == NULL) {
		return MHI_PHASE_FAILED;
	}
	if (m->phase != MHI_PHASE_NEED_CONTEXTS) {
		return mhi_fail(m, MHI_ERR_BAD_STATE);
	}
	ctrl = mhi_rd32(m, MHI_REG_CTRL);
	ctrl &= ~((uint32_t)MHI_STATE_MASK << MHI_STATE_SHIFT);
	ctrl &= ~MHI_CTRL_RESET;
	ctrl |= ((uint32_t)MHI_STATE_M0 << MHI_STATE_SHIFT);
	mhi_wr32(m, MHI_REG_CTRL, ctrl);
	m->phase = MHI_PHASE_WAIT_SBL;
	return hakios_mhi_boot_step(m);
}

enum hakios_mhi_phase
hakios_mhi_boot_timeout(struct hakios_mhi_ctx *m)
{
	if (m == NULL) {
		return MHI_PHASE_FAILED;
	}
	if (m->phase == MHI_PHASE_IDLE || m->phase == MHI_PHASE_MISSION_MODE || m->phase == MHI_PHASE_FAILED) {
		return m->phase;
	}
	if (m->bhi_off != 0u) {
		m->errcode = mhi_rd32(m, m->bhi_off + BHI_REG_ERRCODE);
	}
	if (m->bhie_off != 0u) {
		m->last_status = mhi_rd32(m, m->bhie_off + BHIE_REG_TXVECSTATUS);
	}
	return mhi_fail(m, MHI_ERR_TIMEOUT);
}

/* ---- Polling Event Ring Processor -------------------------------------------------------------- */

static void
dispatch_event(struct hakios_mhi_ctx *m, const struct hakios_mhi_tre *ev)
{
	uint32_t type = MHI_TRE_GET_TYPE(ev->dword3);
	uint32_t chid = MHI_TRE_GET_CHID(ev->dword3);
	uint32_t code = MHI_EV_GET_CODE(ev->dword2);

	m->last_ev_dw2 = ev->dword2;
	m->last_ev_dw3 = ev->dword3;
	if (type == MHI_PKT_TYPE_CMD_COMP_EVENT) {
		m->cmd_completions++;
		m->last_cmd_cc = code;
	} else if (type == MHI_PKT_TYPE_STATE_CHANGE_EVENT) {
		uint32_t new_st = (ev->dword2 >> 24) & 0xffu;

		/* If target auto-enters M1 while we are polling in Mission Mode, bring it back to M0. */
		if (new_st == MHI_STATE_M1) {
			uint32_t ctrl = mhi_rd32(m, MHI_REG_CTRL);

			ctrl &= ~((uint32_t)MHI_STATE_MASK << MHI_STATE_SHIFT);
			ctrl &= ~MHI_CTRL_RESET;
			ctrl |= ((uint32_t)MHI_STATE_M0 << MHI_STATE_SHIFT);
			mhi_wr32(m, MHI_REG_CTRL, ctrl);
		}
	} else if (type == MHI_PKT_TYPE_TX_EVENT && m->ipcr.opened) {
		if (chid == MHI_CHAN_IPCR_OUT) {
			m->ipcr.tx_completions++;
		} else if (chid == MHI_CHAN_IPCR_IN) {
			uint32_t len = MHI_EV_GET_LEN(ev->dword2);
			uint64_t tre_pa = ev->ptr;
			uint64_t base = m->ipcr.rx_ring.pa;
			uint64_t end = base + (uint64_t)m->ipcr.rx_ring.elements * MHI_TRE_BYTES;

			if (tre_pa >= base && tre_pa < end && ((tre_pa - base) % MHI_TRE_BYTES) == 0u &&
			    m->ipcr.rx_ready_count < MHI_IPCR_RING_ELEMENTS) {
				uint32_t slot = (uint32_t)((tre_pa - base) / MHI_TRE_BYTES);
				uint32_t tail = m->ipcr.rx_tail;

				m->ipcr.rx_ready_slot[tail] = slot;
				m->ipcr.rx_ready_len[tail] = len;
				m->ipcr.rx_tail = (tail + 1u) % MHI_IPCR_RING_ELEMENTS;
				m->ipcr.rx_ready_count++;
			}
		}
	}
}

uint32_t
hakios_mhi_events_poll(struct hakios_mhi_ctx *m)
{
	uint32_t total = 0u;

	if (m == NULL || m->ctx_va == NULL) {
		return 0u;
	}
	for (uint32_t r = 0; r < MHI_EVENT_RINGS; r++) {
		uint8_t *ec = m->ctx_va + m->ev_ctx_off + r * MHI_CTX_BYTES;
		uint64_t base = get_le64(ec + 12);
		uint64_t len = get_le64(ec + 20);
		uint64_t dev_rp = get_le64(ec + 28);
		uint64_t prev_rp = m->ev_acked_rp[r];
		uint64_t cur, new_wp;
		uint32_t guard = 0u;

		if (len == 0u || dev_rp < base || dev_rp >= base + len || ((dev_rp - base) % MHI_TRE_BYTES) != 0u) {
			continue;
		}
		if (dev_rp == prev_rp) {
			continue;
		}
		cur = prev_rp;
		while (cur != dev_rp && guard < m->ev_ring[r].elements) {
			uint32_t idx = (uint32_t)((cur - base) / MHI_TRE_BYTES);
			struct hakios_mhi_tre ev;

			read_tre(m->ev_ring[r].va, idx, &ev);
			dispatch_event(m, &ev);
			cur += MHI_TRE_BYTES;
			if (cur >= base + len) {
				cur = base;
			}
			guard++;
			total++;
			m->total_events++;
		}
		m->ev_acked_rp[r] = dev_rp;
		new_wp = (dev_rp == base) ? (base + len - MHI_TRE_BYTES) : (dev_rp - MHI_TRE_BYTES);
		put_le64(ec + 36, new_wp);
		mhi_barrier();
		if (m->erdb_off >= 0x100u && m->erdb_off + 8u * (r + 1u) <= m->reglen) {
			mhi_write_db64(m, m->erdb_off + 8u * r, new_wp);
		}
	}
	return total;
}

bool
hakios_mhi_boot_run(struct hakios_mhi_ctx *m, uint32_t msi_vector,
    uint64_t sbl_pa, uint32_t sbl_size, uint64_t table_pa, uint32_t table_size,
    uint32_t seq, uint32_t timeout_ms)
{
	enum hakios_mhi_phase phase;
	uint32_t max_iters;

	if (m == NULL || m->ctx_va == NULL || m->ctx_pa == 0u) {
		return false;
	}
	max_iters = timeout_ms == 0u ? 1u : timeout_ms;
	phase = hakios_mhi_boot_begin(m, msi_vector, sbl_pa, sbl_size, table_pa, table_size, seq);
	for (uint32_t iter = 0; iter < max_iters && phase != MHI_PHASE_MISSION_MODE && phase != MHI_PHASE_FAILED; iter++) {
		if (phase == MHI_PHASE_NEED_CONTEXTS) {
			/* SBL resets MHI context registers on entry; re-program cleanly before requesting M0. */
			if (!hakios_mhi_init_contexts(m, m->ctx_va, m->ctx_pa, m->ctx_bytes)) {
				mhi_fail(m, MHI_ERR_NO_SPACE);
				return false;
			}
			phase = hakios_mhi_boot_contexts_done(m);
		} else {
			phase = hakios_mhi_boot_step(m);
		}
		if (phase != MHI_PHASE_NEED_CONTEXTS && phase != MHI_PHASE_MISSION_MODE && phase != MHI_PHASE_FAILED) {
			(void)hakios_mhi_events_poll(m);
			mhi_sleep_us(m, 1000u);
		}
	}
	if (phase != MHI_PHASE_MISSION_MODE && phase != MHI_PHASE_FAILED) {
		(void)hakios_mhi_boot_timeout(m);
		return false;
	}
	return phase == MHI_PHASE_MISSION_MODE;
}

bool
hakios_mhi_reset(struct hakios_mhi_ctx *m, uint32_t timeout_ms)
{
	uint32_t tries = timeout_ms == 0u ? 1u : timeout_ms;

	if (m == NULL || m->io.read32 == NULL || m->io.write32 == NULL) {
		return false;
	}
	mhi_wr32(m, MHI_REG_CTRL, MHI_CTRL_RESET);
	for (uint32_t i = 0; i < tries; i++) {
		uint32_t ctrl = mhi_rd32(m, MHI_REG_CTRL);

		if (ctrl != 0xffffffffu && (ctrl & MHI_CTRL_RESET) == 0u) {
			m->phase = MHI_PHASE_IDLE;
			return true;
		}
		mhi_sleep_us(m, 1000u);
	}
	return false;
}

/* ---- MHI IPCR / QMI Channel Primitives (Channels 20 TX & 21 RX) -------------------------------- */

uint32_t
hakios_mhi_ipcr_area_size(void)
{
	uint32_t ring_bytes = align_up_u32(MHI_IPCR_RING_ELEMENTS * MHI_TRE_BYTES, 4096u);
	uint32_t tx_bufs = MHI_IPCR_RING_ELEMENTS * MHI_IPCR_BUF_SIZE;
	uint32_t rx_bufs = MHI_IPCR_RING_ELEMENTS * MHI_IPCR_BUF_SIZE;

	return ring_bytes * 2u + tx_bufs + rx_bufs;
}

static bool
mhi_send_channel_cmd(struct hakios_mhi_ctx *m, uint32_t chid, uint32_t pkt_type, uint32_t timeout_ms)
{
	struct hakios_mhi_tre cmd;
	uint32_t idx, before_comp;
	uint64_t next_wp;
	uint32_t tries = timeout_ms == 0u ? 1u : timeout_ms;

	if (m->cmd_ring.va == NULL || m->cmd_ring.elements == 0u) {
		return false;
	}
	before_comp = m->cmd_completions;
	idx = m->cmd_ring.wp_idx;
	memset(&cmd, 0, sizeof(cmd));
	cmd.dword3 = MHI_TRE_TYPE(pkt_type) | ((chid & 0xffu) << 24);
	write_tre(m->cmd_ring.va, idx, &cmd);

	m->cmd_ring.wp_idx = (idx + 1u) % m->cmd_ring.elements;
	next_wp = m->cmd_ring.pa + (uint64_t)m->cmd_ring.wp_idx * MHI_TRE_BYTES;
	put_le64(m->ctx_va + m->cmd_ctx_off + 36u, next_wp);
	mhi_barrier();

	mhi_write_db64(m, MHI_REG_CRDB_LOWER, next_wp);

	for (uint32_t i = 0; i < tries; i++) {
		(void)hakios_mhi_events_poll(m);
		if (m->cmd_completions != before_comp) {
			return m->last_cmd_cc == MHI_EV_CC_SUCCESS;
		}
		mhi_sleep_us(m, 1000u);
	}
	m->failed_ch = chid;
	return false;
}

static void
mhi_ring_chdb(const struct hakios_mhi_ctx *m, uint32_t chid, uint64_t wp_pa)
{
	uint32_t off = m->chdb_off + 8u * chid;

	if (m->chdb_off >= 0x100u && off + 8u <= m->reglen) {
		mhi_write_db64(m, off, wp_pa);
	}
}

static void
mhi_init_chan_ctx(struct hakios_mhi_ctx *m, uint32_t chid, uint32_t chtype, uint32_t erindex,
    uint64_t ring_pa, uint32_t ring_bytes)
{
	uint8_t *cc = m->ctx_va + chid * MHI_CTX_BYTES;

	/*
	 * MHI Channel Context (44 bytes, verified against Xiaomi 17 mhi.ko mhi_init_dev_ctxt):
	 *   +0: chcfg   = chstate [7:0] | brstmode [9:8] (2 = DB mode) | pollcfg [15:10]
	 *   +4: chtype  = 1 (OUTBOUND / UL) or 2 (INBOUND / DL)
	 *   +8: erindex = target event ring index
	 *  +12: rbase, +20: rlen, +28: rp, +36: wp
	 */
	put_le32(cc + 0, MHI_CHSTATE_ENABLED | (2u << 8));
	put_le32(cc + 4, chtype);
	put_le32(cc + 8, erindex);
	put_le64(cc + 12, ring_pa);
	put_le64(cc + 20, (uint64_t)ring_bytes);
	put_le64(cc + 28, ring_pa);
	put_le64(cc + 36, ring_pa);
}

bool
hakios_mhi_ipcr_open(struct hakios_mhi_ctx *m, void *dma_va, uint64_t dma_pa,
    uint32_t dma_bytes, uint32_t timeout_ms)
{
	uint32_t need = hakios_mhi_ipcr_area_size();
	uint32_t ring_stride = align_up_u32(MHI_IPCR_RING_ELEMENTS * MHI_TRE_BYTES, 4096u);
	uint32_t ring_bytes = MHI_IPCR_RING_ELEMENTS * MHI_TRE_BYTES;
	uint8_t *base_va;
	uint32_t off = 0u;

	if (m == NULL || m->ctx_va == NULL || dma_va == NULL || dma_pa == 0u || dma_bytes < need) {
		return false;
	}
	if (m->phase != MHI_PHASE_MISSION_MODE) {
		return false;
	}
	/* Refresh CHDBOFF / ERDBOFF in Mission Mode in case AMSS moved doorbell bases from SBL. */
	{
		uint32_t chdb = mhi_rd32(m, MHI_REG_CHDBOFF);
		uint32_t erdb = mhi_rd32(m, MHI_REG_ERDBOFF);

		if (chdb >= 0x100u && chdb < m->reglen) {
			m->chdb_off = chdb;
		}
		if (erdb >= 0x100u && erdb < m->reglen) {
			m->erdb_off = erdb;
		}
	}
	/* Drain any pending Mission Mode / state-change events before issuing START_CHAN commands. */
	(void)hakios_mhi_events_poll(m);
	mhi_dma_zero(dma_va, need);
	memset(&m->ipcr, 0, sizeof(m->ipcr));
	base_va = (uint8_t *)dma_va;

	m->ipcr.tx_ring.va = base_va + off;
	m->ipcr.tx_ring.pa = dma_pa + off;
	m->ipcr.tx_ring.elements = MHI_IPCR_RING_ELEMENTS;
	off += ring_stride;

	m->ipcr.rx_ring.va = base_va + off;
	m->ipcr.rx_ring.pa = dma_pa + off;
	m->ipcr.rx_ring.elements = MHI_IPCR_RING_ELEMENTS;
	off += ring_stride;

	m->ipcr.tx_buf_va = base_va + off;
	m->ipcr.tx_buf_pa = dma_pa + off;
	off += MHI_IPCR_RING_ELEMENTS * MHI_IPCR_BUF_SIZE;

	m->ipcr.rx_buf_va = base_va + off;
	m->ipcr.rx_buf_pa = dma_pa + off;
	m->ipcr.buf_size = MHI_IPCR_BUF_SIZE;

	mhi_init_chan_ctx(m, MHI_CHAN_IPCR_OUT, MHI_CHTYPE_OUTBOUND, 1u, m->ipcr.tx_ring.pa, ring_bytes);
	mhi_init_chan_ctx(m, MHI_CHAN_IPCR_IN, MHI_CHTYPE_INBOUND, 1u, m->ipcr.rx_ring.pa, ring_bytes);
	mhi_barrier();

	if (!mhi_send_channel_cmd(m, MHI_CHAN_IPCR_OUT, MHI_PKT_TYPE_START_CHAN_CMD, timeout_ms)) {
		return false;
	}
	if (!mhi_send_channel_cmd(m, MHI_CHAN_IPCR_IN, MHI_PKT_TYPE_START_CHAN_CMD, timeout_ms)) {
		return false;
	}

	/* Pre-post (N - 1) inbound RX buffers on channel 21 so target QMI/QRTR responses can land immediately. */
	for (uint32_t i = 0; i < MHI_IPCR_RING_ELEMENTS - 1u; i++) {
		struct hakios_mhi_tre tre;

		tre.ptr = m->ipcr.rx_buf_pa + (uint64_t)i * MHI_IPCR_BUF_SIZE;
		tre.dword2 = MHI_IPCR_BUF_SIZE;
		tre.dword3 = MHI_TRE_TYPE(MHI_PKT_TYPE_TRANSFER) | MHI_TRE_FLAG_IEOT;
		write_tre(m->ipcr.rx_ring.va, i, &tre);
	}
	m->ipcr.rx_ring.wp_idx = MHI_IPCR_RING_ELEMENTS - 1u;
	{
		uint64_t rx_wp = m->ipcr.rx_ring.pa + (uint64_t)m->ipcr.rx_ring.wp_idx * MHI_TRE_BYTES;

		put_le64(m->ctx_va + MHI_CHAN_IPCR_IN * MHI_CTX_BYTES + 36u, rx_wp);
		mhi_barrier();
		mhi_ring_chdb(m, MHI_CHAN_IPCR_IN, rx_wp);
	}

	m->ipcr.opened = true;
	return true;
}

int
hakios_mhi_ipcr_send(struct hakios_mhi_ctx *m, const void *data, uint32_t len, uint32_t timeout_ms)
{
	uint32_t slot, before_comp;
	uint64_t next_wp;
	struct hakios_mhi_tre tre;
	uint32_t tries = timeout_ms == 0u ? 1u : timeout_ms;

	if (m == NULL || !m->ipcr.opened || data == NULL || len == 0u || len > m->ipcr.buf_size) {
		return -1;
	}
	slot = m->ipcr.tx_ring.wp_idx;
	mhi_dma_copy_to(m->ipcr.tx_buf_va + (size_t)slot * m->ipcr.buf_size, data, len);

	tre.ptr = m->ipcr.tx_buf_pa + (uint64_t)slot * m->ipcr.buf_size;
	tre.dword2 = len;
	tre.dword3 = MHI_TRE_TYPE(MHI_PKT_TYPE_TRANSFER) | MHI_TRE_FLAG_IEOT;
	write_tre(m->ipcr.tx_ring.va, slot, &tre);

	before_comp = m->ipcr.tx_completions;
	m->ipcr.tx_ring.wp_idx = (slot + 1u) % m->ipcr.tx_ring.elements;
	next_wp = m->ipcr.tx_ring.pa + (uint64_t)m->ipcr.tx_ring.wp_idx * MHI_TRE_BYTES;
	put_le64(m->ctx_va + MHI_CHAN_IPCR_OUT * MHI_CTX_BYTES + 36u, next_wp);
	mhi_barrier();
	mhi_ring_chdb(m, MHI_CHAN_IPCR_OUT, next_wp);

	for (uint32_t i = 0; i < tries; i++) {
		(void)hakios_mhi_events_poll(m);
		if (m->ipcr.tx_completions != before_comp) {
			return (int)len;
		}
		mhi_sleep_us(m, 1000u);
	}
	return -1;
}

int
hakios_mhi_ipcr_recv(struct hakios_mhi_ctx *m, void *buf, uint32_t max_len, uint32_t timeout_ms)
{
	uint32_t tries = timeout_ms == 0u ? 1u : timeout_ms;

	if (m == NULL || !m->ipcr.opened || buf == NULL || max_len == 0u) {
		return -1;
	}
	for (uint32_t i = 0; i < tries; i++) {
		(void)hakios_mhi_events_poll(m);
		if (m->ipcr.rx_ready_count > 0u) {
			uint32_t head = m->ipcr.rx_head;
			uint32_t slot = m->ipcr.rx_ready_slot[head];
			uint32_t pkt_len = m->ipcr.rx_ready_len[head];
			uint32_t copy_len = pkt_len < max_len ? pkt_len : max_len;
			uint32_t repost_idx;
			struct hakios_mhi_tre tre;
			uint64_t next_wp;

			m->ipcr.rx_head = (head + 1u) % MHI_IPCR_RING_ELEMENTS;
			m->ipcr.rx_ready_count--;

			if (slot < m->ipcr.rx_ring.elements && copy_len <= m->ipcr.buf_size) {
				mhi_dma_copy_from(buf, m->ipcr.rx_buf_va + (size_t)slot * m->ipcr.buf_size, copy_len);
			} else {
				return -1;
			}

			/* Repost recycled RX buffer slot and advance CHDB for channel 21. */
			repost_idx = m->ipcr.rx_ring.wp_idx;
			tre.ptr = m->ipcr.rx_buf_pa + (uint64_t)slot * m->ipcr.buf_size;
			tre.dword2 = m->ipcr.buf_size;
			tre.dword3 = MHI_TRE_TYPE(MHI_PKT_TYPE_TRANSFER) | MHI_TRE_FLAG_IEOT;
			write_tre(m->ipcr.rx_ring.va, repost_idx, &tre);

			m->ipcr.rx_ring.wp_idx = (repost_idx + 1u) % m->ipcr.rx_ring.elements;
			next_wp = m->ipcr.rx_ring.pa + (uint64_t)m->ipcr.rx_ring.wp_idx * MHI_TRE_BYTES;
			put_le64(m->ctx_va + MHI_CHAN_IPCR_IN * MHI_CTX_BYTES + 36u, next_wp);
			mhi_barrier();
			mhi_ring_chdb(m, MHI_CHAN_IPCR_IN, next_wp);
			return (int)copy_len;
		}
		mhi_sleep_us(m, 1000u);
	}
	return 0;
}

/* ---- ARM GICv3 ITS MSI Scaffolding ------------------------------------------------------------- */

bool
hakios_gic_its_probe(uint32_t (*rd32)(void *ctx, uint32_t off), void *ctx,
    struct hakios_gic_its_info *out)
{
	uint32_t ctlr, iidr, typer_lo, typer_hi;
	uint64_t typer;

	if (rd32 == NULL || out == NULL) {
		return false;
	}
	ctlr = rd32(ctx, GITS_REG_CTLR);
	iidr = rd32(ctx, GITS_REG_IIDR);
	typer_lo = rd32(ctx, GITS_REG_TYPER);
	typer_hi = rd32(ctx, GITS_REG_TYPER + 4u);
	if (iidr == 0u || iidr == 0xffffffffu) {
		return false;
	}
	typer = (uint64_t)typer_lo | ((uint64_t)typer_hi << 32);
	out->ctlr = ctlr;
	out->iidr = iidr;
	out->typer = typer;
	out->itt_entry_bytes = (uint8_t)(((typer >> 4) & 0xfu) + 1u);
	out->idbits = (uint8_t)(((typer >> 8) & 0x1fu) + 1u);
	out->devbits = (uint8_t)(((typer >> 13) & 0x1fu) + 1u);
	out->pta = ((typer >> 19) & 1u) != 0u;
	out->enabled = (ctlr & GITS_CTLR_ENABLED) != 0u;
	return true;
}

void
hakios_gic_its_cmd_mapc(struct hakios_gic_its_cmd *cmd, uint16_t icid, uint64_t rd_target, bool valid)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->dw[0] = (uint64_t)GITS_CMD_MAPC;
	cmd->dw[2] = (uint64_t)icid | (rd_target & 0x0007ffffffff0000ULL) | (valid ? (1ULL << 63) : 0ULL);
}

void
hakios_gic_its_cmd_mapd(struct hakios_gic_its_cmd *cmd, uint32_t device_id, uint64_t itt_pa,
    uint8_t size_bits, bool valid)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->dw[0] = (uint64_t)GITS_CMD_MAPD | ((uint64_t)device_id << 32);
	cmd->dw[1] = (uint64_t)(size_bits & 0x1fu);
	cmd->dw[2] = (itt_pa & 0x000fffffffffff00ULL) | (valid ? (1ULL << 63) : 0ULL);
}

void
hakios_gic_its_cmd_mapti(struct hakios_gic_its_cmd *cmd, uint32_t device_id, uint32_t event_id,
    uint32_t intid, uint16_t icid)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->dw[0] = (uint64_t)GITS_CMD_MAPTI | ((uint64_t)device_id << 32);
	cmd->dw[1] = (uint64_t)event_id | ((uint64_t)intid << 32);
	cmd->dw[2] = (uint64_t)icid;
}

void
hakios_gic_its_cmd_invall(struct hakios_gic_its_cmd *cmd, uint16_t icid)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->dw[0] = (uint64_t)GITS_CMD_INVALL;
	cmd->dw[2] = (uint64_t)icid;
}

void
hakios_gic_its_cmd_sync(struct hakios_gic_its_cmd *cmd, uint64_t rd_target)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->dw[0] = (uint64_t)GITS_CMD_SYNC;
	cmd->dw[2] = rd_target & 0x0007ffffffff0000ULL;
}

bool
hakios_gic_its_build_msi_plan(uint64_t its_phys, uint32_t device_id, uint64_t itt_pa,
    uint64_t rd_target, uint16_t icid, uint32_t lpi_base, uint32_t vector_count,
    struct hakios_gic_its_msi_plan *out)
{
	uint8_t size_bits = 0u;
	uint32_t n = 0u;

	if (out == NULL || its_phys == 0u || itt_pa == 0u || (itt_pa & 0xffu) != 0u ||
	    lpi_base < GITS_LPI_BASE_DEFAULT || vector_count == 0u || vector_count > GITS_MSI_VECTORS_MAX) {
		return false;
	}
	/* vector_count must be a power of two (1, 2, 4, 8, 16, 32). */
	if ((vector_count & (vector_count - 1u)) != 0u) {
		return false;
	}
	while ((1u << (size_bits + 1u)) < vector_count) {
		size_bits++;
	}

	memset(out, 0, sizeof(*out));
	out->translater_pa = its_phys + GITS_REG_TRANSLATER;
	out->device_id = device_id;
	out->lpi_base = lpi_base;
	out->vector_count = vector_count;
	out->collection_id = icid;

	hakios_gic_its_cmd_mapc(&out->cmds[n++], icid, rd_target, true);
	hakios_gic_its_cmd_mapd(&out->cmds[n++], device_id, itt_pa, size_bits, true);
	for (uint32_t ev = 0; ev < vector_count; ev++) {
		hakios_gic_its_cmd_mapti(&out->cmds[n++], device_id, ev, lpi_base + ev, icid);
	}
	hakios_gic_its_cmd_invall(&out->cmds[n++], icid);
	hakios_gic_its_cmd_sync(&out->cmds[n++], rd_target);
	out->cmd_count = n;
	return true;
}

/* ---- Diagnostic String Helpers ----------------------------------------------------------------- */

const char *
hakios_mhi_phase_name(enum hakios_mhi_phase phase)
{
	static const char *const names[] = {
		[MHI_PHASE_IDLE]          = "idle",
		[MHI_PHASE_RESETTING]     = "resetting",
		[MHI_PHASE_SBL_LOADING]   = "sbl-loading",
		[MHI_PHASE_WAIT_READY]    = "wait-ready",
		[MHI_PHASE_NEED_CONTEXTS] = "need-contexts",
		[MHI_PHASE_WAIT_SBL]      = "wait-sbl",
		[MHI_PHASE_IMAGE_LOADING] = "image-loading",
		[MHI_PHASE_WAIT_MISSION]  = "wait-mission",
		[MHI_PHASE_MISSION_MODE]  = "mission-mode",
		[MHI_PHASE_FAILED]        = "failed",
	};

	if ((unsigned)phase < sizeof(names) / sizeof(names[0]) && names[phase] != NULL) {
		return names[phase];
	}
	return "unknown";
}

const char *
hakios_mhi_err_name(enum hakios_mhi_err err)
{
	static const char *const names[] = {
		[MHI_ERR_NONE]      = "none",
		[MHI_ERR_LAYOUT]    = "invalid-register-layout",
		[MHI_ERR_NOT_PBL]   = "not-in-pbl",
		[MHI_ERR_BHI_XFER]  = "bhi-transfer-error",
		[MHI_ERR_BHIE_XFER] = "bhie-transfer-error",
		[MHI_ERR_SYSERR]    = "syserr",
		[MHI_ERR_TIMEOUT]   = "timeout",
		[MHI_ERR_BAD_STATE] = "bad-state",
		[MHI_ERR_RDDM]      = "rddm-crash",
		[MHI_ERR_NO_SPACE]  = "no-dma-space",
		[MHI_ERR_BAD_ARG]   = "bad-arg",
	};

	if ((unsigned)err < sizeof(names) / sizeof(names[0]) && names[err] != NULL) {
		return names[err];
	}
	return "unknown";
}
