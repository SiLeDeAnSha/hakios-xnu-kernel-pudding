/*
 * A processor's firmware as Qualcomm splits it (Linux: drivers/soc/qcom/mdt_loader.c): a 32-bit ELF whose
 * header, table of segments and block of hashes and certificates are the file NAME.mdt, and whose loadable
 * segments are a file each, NAME.bNN for segment NN. The checks that a header is one, that a segment lies
 * in the memory reserved for the processor, and that the header file is nothing but those three parts:
 * once, for the drivers that hand an image to TrustZone (the audio DSP's, the Wi-Fi DSP's). The files come
 * from a RAM disk: nothing here trusts a count, an address or a size in them.
 */
#ifndef HAKIOS_MDT_H
#define HAKIOS_MDT_H

#include <libkern/libkern.h>
#include <mach/mach_types.h>

struct elf_segment {
	uint32_t type, offset, vaddr, paddr, file_size, memory_size, flags, align;
};
#define MDT_ELF_HEADER          52                              /* the ELF header; the table of segments follows it */
#define MDT_SEGMENT             32                              /* one entry of the table */
#define MDT_LOAD                1                               /* a segment's type: one that is loaded */
#define MDT_HASH(flags)         (((flags) >> 24 & 7) == 2)      /* the segment that is the block of hashes */
#define MDT_RELOCATABLE(flags)  (((flags) & (1u << 27)) != 0)   /* QCOM_MDT_RELOCATABLE: addresses shift to region base */

/*
 * How many segments the header file describes, when it is one: a 32-bit little-endian ELF whose table of
 * segments is where this file reads it (right after the ELF header, entries of 32 bytes: what TrustZone
 * reads is then what was checked here), at least three segments (the header, the hashes, something to load)
 * and at most `most', its table inside the file, the file no larger than `largest' (what the driver hands
 * TrustZone in one piece). 0 when it is not.
 */
static inline uint32_t
mdt_segment_count(const uint8_t *header, uint64_t size, uint32_t most, uint64_t largest)
{
	uint32_t count;

	if (header == NULL || size < MDT_ELF_HEADER + 3 * MDT_SEGMENT || size > largest ||
	    memcmp(header, "\177ELF\1\1", 6) != 0) {
		return 0;
	}
	if ((header[28] | header[29] << 8 | header[30] << 16 | (uint32_t)header[31] << 24) != MDT_ELF_HEADER ||
	    (header[42] | header[43] << 8) != MDT_SEGMENT) {
		return 0;                       /* (e_phoff, e_phentsize: a table elsewhere, or of other entries) */
	}
	count = header[44] | header[45] << 8;
	if (count < 3 || count > most || MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count > size) {
		return 0;
	}
	return count;
}

/* Segment i of the table (i below the count above). */
static inline void
mdt_segment(const uint8_t *header, uint32_t i, struct elf_segment *segment)
{
	memcpy(segment, header + MDT_ELF_HEADER + MDT_SEGMENT * i, sizeof(*segment));
}

/* Is this a segment that is loaded (and not the block of hashes)? */
static inline bool
mdt_loaded(const struct elf_segment *segment)
{
	return segment->type == MDT_LOAD && !MDT_HASH(segment->flags) && segment->memory_size != 0;
}

/* Does a loaded segment lie wholly in the memory [base, base + size), with no more in its file than in memory? */
static inline bool
mdt_within(const struct elf_segment *segment, uint64_t base, uint64_t size)
{
	return segment->paddr >= base && segment->file_size <= segment->memory_size &&
	       (uint64_t)segment->paddr - base <= size && segment->memory_size <= size - ((uint64_t)segment->paddr - base);
}

/* Do two stretches of memory [a, a + a_size) and [b, b + b_size) not overlap? (one segment not loaded over another) */
static inline bool
mdt_apart(uint32_t a, uint32_t a_size, uint32_t b, uint32_t b_size)
{
	return (uint64_t)a + a_size <= b || (uint64_t)b + b_size <= a;
}

/*
 * Is the header file the ELF header, the table and the block of hashes, and nothing else: one segment of hashes
 * and only one, of some bytes, whose place in the file is right after the table, and the file ending with it?
 * `hashes': its size, or 0.
 */
static inline bool
mdt_header_whole(const uint8_t *header, uint32_t count, uint64_t size, uint32_t *hashes)
{
	struct elf_segment segment, found = { 0 };
	uint32_t seen = 0;

	for (uint32_t i = 0; i < count; i++) {
		mdt_segment(header, i, &segment);
		if (MDT_HASH(segment.flags)) {
			found = segment;
			seen++;
		}
	}
	*hashes = seen == 1 ? found.file_size : 0;
	return seen == 1 && found.file_size != 0 && found.offset == MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count &&
	       MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count + found.file_size == size;
}

/*
 * Split-MDT header check supporting both legacy Qualcomm PIL (hash segment at index 1 with offset == table_end)
 * and SM8550..SM8850 PIL (hash segment at the last index whose phdr offset is its original unsplit ELF offset,
 * while its bytes in the .mdt file still follow the program header table directly).
 */
static inline bool
mdt_header_split(const uint8_t *header, uint32_t count, uint64_t size, uint32_t *hashes)
{
	struct elf_segment segment, found = { 0 };
	uint64_t table_end = MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count;
	uint32_t seen = 0;

	for (uint32_t i = 0; i < count; i++) {
		mdt_segment(header, i, &segment);
		if (MDT_HASH(segment.flags)) {
			found = segment;
			seen++;
		}
	}
	*hashes = seen == 1 ? found.file_size : 0;
	return seen == 1 && found.file_size != 0 && found.offset >= table_end &&
	       table_end + (uint64_t)found.file_size == size;
}

/*
 * Unified single-file ELF/MBN check (e.g. fw_ipa_gsi_5.5_p.elf): header + PHDR table + loadable segments +
 * hash segment all inside one file. Returns true if valid and writes the hash segment to *hash_out.
 */
static inline bool
mdt_is_unified_elf(const uint8_t *elf, uint32_t count, uint64_t size, struct elf_segment *hash_out)
{
	struct elf_segment segment, found = { 0 };
	uint64_t table_end = MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count;
	uint32_t seen = 0, loaded = 0;

	for (uint32_t i = 0; i < count; i++) {
		mdt_segment(elf, i, &segment);
		if (MDT_HASH(segment.flags)) {
			found = segment;
			seen++;
		} else if (mdt_loaded(&segment)) {
			loaded++;
			if (segment.file_size != 0 &&
			    ((uint64_t)segment.offset < table_end || (uint64_t)segment.offset > size ||
			     (uint64_t)segment.file_size > size - segment.offset)) {
				return false;
			}
		}
	}
	if (seen != 1 || loaded == 0 || found.file_size == 0 ||
	    (uint64_t)found.offset < table_end || (uint64_t)found.offset > size ||
	    (uint64_t)found.file_size > size - found.offset) {
		return false;
	}
	if (hash_out != NULL) {
		*hash_out = found;
	}
	return true;
}

/*
 * Build the TrustZone PAS metadata blob (ELF header + PHDR table + hash segment) from a unified .elf/.mbn.
 */
static inline bool
mdt_extract_metadata(const uint8_t *elf, uint32_t count, uint64_t elf_size, uint8_t *out, uint64_t out_cap,
    uint64_t *out_size)
{
	struct elf_segment hash;
	uint64_t table_end = MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count;
	uint64_t total;

	if (!mdt_is_unified_elf(elf, count, elf_size, &hash)) {
		return false;
	}
	total = table_end + hash.file_size;
	if (total > out_cap) {
		return false;
	}
	memcpy(out, elf, (size_t)table_end);
	memcpy(out + table_end, elf + hash.offset, hash.file_size);
	*out_size = total;
	return true;
}

/*
 * Inspect all loaded segments of a 32-bit MDT/ELF header: detects PF_QCOM_RELOCATABLE (bit 27), computes the
 * lowest and highest paddr, and verifies that after optional relocation to `base`, every segment lies inside
 * [base, base + mem_size) with file_size <= memory_size and no overlap. Outputs 4 KiB-aligned span in *load_size.
 */
static inline bool
mdt_validate_layout(const uint8_t *header, uint32_t count, uint64_t base, uint64_t mem_size, bool *relocatable_out,
    uint32_t *min_paddr_out, uint32_t *load_size_out)
{
	struct elf_segment s;
	bool relocatable = false;
	uint64_t lowest = UINT64_MAX, highest = 0;
	uint32_t loaded = 0;

	for (uint32_t i = 0; i < count; i++) {
		mdt_segment(header, i, &s);
		if (!mdt_loaded(&s)) {
			continue;
		}
		if (s.file_size > s.memory_size) {
			return false;
		}
		relocatable |= MDT_RELOCATABLE(s.flags);
		if (s.paddr < lowest) {
			lowest = s.paddr;
		}
		if ((uint64_t)s.paddr + s.memory_size > highest) {
			highest = (uint64_t)s.paddr + s.memory_size;
		}
		loaded++;
	}
	if (loaded == 0 || lowest == UINT64_MAX) {
		return false;
	}
	if (relocatable) {
		uint64_t span = highest - lowest;
		uint64_t aligned = (span + 0xfffu) & ~0xfffu;

		if (span > mem_size || aligned > mem_size || aligned > UINT32_MAX) {
			return false;
		}
		*load_size_out = (uint32_t)aligned;
	} else {
		uint64_t span;
		uint64_t aligned;

		if (lowest < base || highest < base || highest - base > mem_size) {
			return false;
		}
		span = highest - base;
		aligned = (span + 0xfffu) & ~0xfffu;
		if (aligned > mem_size || aligned > UINT32_MAX) {
			return false;
		}
		*load_size_out = (uint32_t)aligned;
	}
	*relocatable_out = relocatable;
	*min_paddr_out = (uint32_t)lowest;
	return true;
}

#endif /* HAKIOS_MDT_H */
