#ifndef __LZ4DEFS_H__
#define __LZ4DEFS_H__

/*
 * lz4defs.h -- common and architecture specific defines for the kernel usage

 * LZ4 - Fast LZ compression algorithm
 * Copyright (C) 2011-2016, Yann Collet.
 * Copyright (c) Yann Collet. All rights reserved.
 * BSD 2-Clause License (http://www.opensource.org/licenses/bsd-license.php)
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *	* Redistributions of source code must retain the above copyright
 *	  notice, this list of conditions and the following disclaimer.
 *	* Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following disclaimer
 * in the documentation and/or other materials provided with the
 * distribution.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * You can contact the author at :
 *	- LZ4 homepage : http://www.lz4.org
 *	- LZ4 source repository : https://github.com/lz4/lz4
 *
 *	Changed for kernel usage by:
 *	Sven Schmidt <4sschmid@informatik.uni-hamburg.de>
 */

#include <linux/lz4.h>
#include <linux/limits.h>
#ifndef STATIC
#include <linux/module.h>
#endif
#define LZ4_memcpy __builtin_memcpy
#define LZ4_memmove __builtin_memmove
#define LZ4_memset __builtin_memset
#define LZ4_DISTANCE_MAX 65535
#define LZ4_ACCELERATION_MAX 65537
#define LZ4_FORCE_MEMORY_ACCESS 0
#define LZ4_FORCE_INLINE static inline __attribute__((always_inline))
#define LZ4_ALIGN_TEST 1
/* LZ4_FORCE_NOINLINE : keeps a rarely used function out of its callers' hot loops */
#ifndef LZ4_FORCE_NOINLINE
#if defined(__GNUC__) || defined(__clang__)
#define LZ4_FORCE_NOINLINE static __attribute__((__noinline__))
#else
#define LZ4_FORCE_NOINLINE static
#endif
#endif

/* LZ4_SEPARATE_FUNCTION : not inlined, and compiled as if called from elsewhere :
 * interprocedural optimizations don't change its code (calling convention, arguments).
 * `used` would keep it even when its public caller is discarded : not with a custom LZ4LIB_VISIBILITY,
 * which may make public functions static (such as an import into the Linux kernel) */
#ifndef LZ4_SEPARATE_FUNCTION
#if (defined(__GNUC__) || defined(__clang__)) && !defined(LZ4_CUSTOM_VISIBILITY)
#define LZ4_SEPARATE_FUNCTION static __attribute__((__noinline__, used))
#else
#define LZ4_SEPARATE_FUNCTION LZ4_FORCE_NOINLINE
#endif
#endif

/* LZ4_FORCE_O2 and LZ4_FORCE_INLINE
 * gcc on ppc64le generates an unrolled SIMDized loop for LZ4_wildCopy8,
 * together with a simple 8-byte copy loop as a fall-back path.
 * However, this optimization hurts the decompression speed by >30%,
 * because the execution does not go to the optimized loop
 * for typical compressible data, and all of the preamble checks
 * before going to the fall-back path become useless overhead.
 * This optimization happens only with the -O3 flag, and -O2 generates
 * a simple 8-byte copy loop.
 * With gcc on ppc64le, all of the LZ4_decompress_* and LZ4_wildCopy8
 * functions are annotated with __attribute__((optimize("O2"))),
 * and also LZ4_wildCopy8 is forcibly inlined, so that the O2 attribute
 * of LZ4_wildCopy8 does not affect the compression speed.
 */
#if defined(__PPC64__) && defined(__LITTLE_ENDIAN__) && defined(__GNUC__) &&   \
	!defined(__clang__)
#define LZ4_FORCE_O2 __attribute__((optimize("O2")))
#undef LZ4_FORCE_INLINE
#define LZ4_FORCE_INLINE                                                       \
	static __inline __attribute__((optimize("O2"), always_inline))
#else
#define LZ4_FORCE_O2
#endif

#if (defined(__GNUC__) && (__GNUC__ >= 3)) ||                                  \
	(defined(__INTEL_COMPILER) && (__INTEL_COMPILER >= 800)) ||            \
	defined(__clang__)
#define expect(expr, value) (__builtin_expect((expr), (value)))
#else
#define expect(expr, value) (expr)
#endif

#ifndef likely
#define likely(expr) expect((expr) != 0, 1)
#endif
#ifndef unlikely
#define unlikely(expr) expect((expr) != 0, 0)
#endif

#define MEM_INIT(p, v, s) LZ4_memset((p), (v), (s))

/*-************************************
*  Common Constants
**************************************/
#define MINMATCH 4

#define WILDCOPYLENGTH 8
#define LASTLITERALS 5 /* see ../doc/lz4_Block_format.md#parsing-restrictions */
#define MFLIMIT 12 /* see ../doc/lz4_Block_format.md#parsing-restrictions */
#define MATCH_SAFEGUARD_DISTANCE                                               \
	((2 * WILDCOPYLENGTH) -                                                \
	 MINMATCH) /* ensure it's possible to write 2 x wildcopyLength without overflowing output buffer */
#define FASTLOOP_SAFE_DISTANCE 64
static const int LZ4_minLength = (MFLIMIT + 1);

#define LZ4_DISTANCE_ABSOLUTE_MAX 65535
#if (LZ4_DISTANCE_MAX >                                                        \
     LZ4_DISTANCE_ABSOLUTE_MAX) /* max supported by LZ4 format */
#error "LZ4_DISTANCE_MAX is too big : must be <= 65535"
#endif

#define ML_BITS 4
#define ML_MASK ((1U << ML_BITS) - 1)
#define RUN_BITS (8 - ML_BITS)
#define RUN_MASK ((1U << RUN_BITS) - 1)
#ifndef assert
#define assert(condition) ((void)0)
#endif
#define LZ4_STATIC_ASSERT(c)                                                   \
	{                                                                      \
		enum { LZ4_static_assert = 1 / (int)(!!(c)) };                 \
	} /* use after variable declarations */
#define DEBUGLOG(l, ...)                                                       \
	{                                                                      \
	} /* disabled */
static inline int LZ4_isAligned(const void *ptr, size_t alignment)
{
	return ((size_t)ptr & (alignment - 1)) == 0;
}
typedef unsigned char
	BYTE; /*uint8_t not necessarily blessed to alias arbitrary type*/
typedef uint16_t U16;
typedef uint32_t U32;
typedef int32_t S32;
typedef uint64_t U64;
typedef uintptr_t uptrval;
#if defined(__x86_64__)
typedef U64 reg_t; /* 64-bits in x32 mode */
#else
typedef size_t reg_t; /* 32-bits in x32 mode */
#endif

typedef enum {
	notLimited = 0,
	limitedOutput = 1,
	fillOutput = 2
} limitedOutput_directive;

/*-************************************
*  Reading and writing into memory
**************************************/

/**
 * LZ4 relies on memcpy with a constant size being inlined. In freestanding
 * environments, the compiler can't assume the implementation of memcpy() is
 * standard compliant, so it can't apply its specialized memcpy() inlining
 * logic. When possible, use __builtin_memcpy() to tell the compiler to analyze
 * memcpy() as if it were standard compliant, so it can inline it in freestanding
 * environments. This is needed when decompressing the Linux Kernel, for example.
 */
#if !defined(LZ4_memcpy)
#if defined(__GNUC__) && (__GNUC__ >= 4)
#define LZ4_memcpy(dst, src, size) __builtin_memcpy(dst, src, size)
#else
#define LZ4_memcpy(dst, src, size) memcpy(dst, src, size)
#endif
#endif

#if !defined(LZ4_memmove)
#if defined(__GNUC__) && (__GNUC__ >= 4)
#define LZ4_memmove __builtin_memmove
#else
#define LZ4_memmove memmove
#endif
#endif

static inline unsigned LZ4_isLittleEndian(void)
{
	const union {
		U32 u;
		BYTE c[4];
	} one = { 1 }; /* don't use static : performance detrimental */
	return one.c[0];
}

#if defined(__GNUC__) || defined(__INTEL_COMPILER)
#define LZ4_PACK(__Declaration__) __Declaration__ __attribute__((__packed__))
#endif

static inline U16 LZ4_read16(const void *memPtr)
{
	U16 val;
	LZ4_memcpy(&val, memPtr, sizeof(val));
	return val;
}

static inline U32 LZ4_read32(const void *memPtr)
{
	U32 val;
	LZ4_memcpy(&val, memPtr, sizeof(val));
	return val;
}

static inline reg_t LZ4_read_ARCH(const void *memPtr)
{
	reg_t val;
	LZ4_memcpy(&val, memPtr, sizeof(val));
	return val;
}

static inline void LZ4_write16(void *memPtr, U16 value)
{
	LZ4_memcpy(memPtr, &value, sizeof(value));
}

static inline void LZ4_write32(void *memPtr, U32 value)
{
	LZ4_memcpy(memPtr, &value, sizeof(value));
}

static inline U16 LZ4_readLE16(const void *memPtr)
{
	if (LZ4_isLittleEndian()) {
		return LZ4_read16(memPtr);
	} else {
		const BYTE *p = (const BYTE *)memPtr;
		return (U16)((U16)p[0] | (p[1] << 8));
	}
}

#ifdef LZ4_STATIC_LINKING_ONLY_ENDIANNESS_INDEPENDENT_OUTPUT
static inline U32 LZ4_readLE32(const void *memPtr)
{
	if (LZ4_isLittleEndian()) {
		return LZ4_read32(memPtr);
	} else {
		const BYTE *p = (const BYTE *)memPtr;
		return (U32)p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24);
	}
}
#endif

static inline void LZ4_writeLE16(void *memPtr, U16 value)
{
	if (LZ4_isLittleEndian()) {
		LZ4_write16(memPtr, value);
	} else {
		BYTE *p = (BYTE *)memPtr;
		p[0] = (BYTE)value;
		p[1] = (BYTE)(value >> 8);
	}
}

/* customized variant of memcpy, which can overwrite up to 8 bytes beyond dstEnd */
LZ4_FORCE_INLINE
void LZ4_wildCopy8(void *dstPtr, const void *srcPtr, void *dstEnd)
{
	BYTE *d = (BYTE *)dstPtr;
	const BYTE *s = (const BYTE *)srcPtr;
	BYTE *const e = (BYTE *)dstEnd;

	do {
		LZ4_memcpy(d, s, 8);
		d += 8;
		s += 8;
	} while (d < e);
}

static const unsigned inc32table[8] = { 0, 1, 2, 1, 0, 4, 4, 4 };
static const int dec64table[8] = { 0, 0, 0, -1, -4, 1, 2, 3 };

#ifdef LZ4_DECODER
#ifndef LZ4_FAST_DEC_LOOP
#if defined __i386__ || defined _M_IX86 || defined __x86_64__ || defined _M_X64
#define LZ4_FAST_DEC_LOOP 1
#elif defined(__aarch64__)
#define LZ4_FAST_DEC_LOOP 1
#elif defined(__PPC64__)
#define LZ4_FAST_DEC_LOOP 1
#elif defined(__riscv) && (__riscv_xlen == 64) &&                              \
	defined(__riscv_misaligned_fast)
#define LZ4_FAST_DEC_LOOP                                                      \
	1 /* otherwise, unaligned memcpy() become byte copies, defeating the fast loop */
#else
#define LZ4_FAST_DEC_LOOP 0
#endif
#endif

/* LZ4_memcpy_using_offset_base() :
 * copy a match of length >= MINMATCH (srcPtr + offset == dstPtr, overlap allowed),
 * can overwrite up to 12 bytes beyond dstEnd */
LZ4_FORCE_INLINE void LZ4_memcpy_using_offset_base(BYTE *dstPtr,
						   const BYTE *srcPtr,
						   BYTE *dstEnd,
						   const size_t offset)
{
	assert(srcPtr + offset == dstPtr);
	if (unlikely(offset < 8)) {
		LZ4_write32(dstPtr,
			    0); /* silence an msan warning when offset==0 */
		dstPtr[0] = srcPtr[0];
		dstPtr[1] = srcPtr[1];
		dstPtr[2] = srcPtr[2];
		dstPtr[3] = srcPtr[3];
		srcPtr += inc32table[offset];
		LZ4_memcpy(dstPtr + 4, srcPtr, 4);
		srcPtr -= dec64table[offset];
	} else {
		LZ4_memcpy(dstPtr, srcPtr, 8);
		srcPtr += 8;
	}
	dstPtr += 8;

	/* srcPtr is now at least 8 bytes behind dstPtr */
	LZ4_memcpy(dstPtr, srcPtr, 8);
	if (dstEnd > dstPtr + 8) {
		LZ4_wildCopy8(dstPtr + 8, srcPtr + 8, dstEnd);
	}
}

#if LZ4_FAST_DEC_LOOP

/* LZ4_wildCopy64 is faster on aarch64, x86-64 and ppc64, but not on 32-bit x86.
 * On wasm, it depends on the host cpu (faster on Apple silicon, slower on x86-64) :
 * it's not enabled by default, but can be, with LZ4_FAST_DEC_LOOP, from the build command */
#ifndef LZ4_WILDCOPY64
#if defined(__aarch64__) || defined(__x86_64__) || defined(_M_X64) ||          \
	defined(__PPC64__)
#define LZ4_WILDCOPY64 1
#else
#define LZ4_WILDCOPY64 0
#endif
#endif

#if LZ4_WILDCOPY64
/* customized variant of memcpy, which can overwrite up to 64 bytes beyond dstEnd */
LZ4_FORCE_INLINE void LZ4_wildCopy64(void *dstPtr, const void *srcPtr,
				     void *dstEnd)
{
	BYTE *d = (BYTE *)dstPtr;
	const BYTE *s = (const BYTE *)srcPtr;
	BYTE *const e = (BYTE *)dstEnd;

	do {
		LZ4_memcpy(d, s, 64);
		d += 64;
		s += 64;
	} while (d < e);
}
#endif

/* customized variant of memcpy, which can overwrite up to 32 bytes beyond dstEnd
 * this version copies two times 16 bytes (instead of one time 32 bytes)
 * because it must be compatible with offsets >= 16. */
LZ4_FORCE_INLINE void LZ4_wildCopy32(void *dstPtr, const void *srcPtr,
				     void *dstEnd)
{
	BYTE *d = (BYTE *)dstPtr;
	const BYTE *s = (const BYTE *)srcPtr;
	BYTE *const e = (BYTE *)dstEnd;

	do {
		LZ4_memcpy(d, s, 16);
		LZ4_memcpy(d + 16, s + 16, 16);
		d += 32;
		s += 32;
	} while (d < e);
}

/* customized variant of memcpy, which can overwrite up to 16 bytes beyond dstEnd,
 * for non-overlapping buffers */
LZ4_FORCE_INLINE void LZ4_wildCopy16(void *dstPtr, const void *srcPtr,
				     void *dstEnd)
{
	BYTE *d = (BYTE *)dstPtr;
	const BYTE *s = (const BYTE *)srcPtr;
	BYTE *const e = (BYTE *)dstEnd;

	do {
		LZ4_memcpy(d, s, 16);
		d += 16;
		s += 16;
	} while (d < e);
}

/* LZ4_memcpy_using_offset()  presumes :
 * - dstEnd >= dstPtr + MINMATCH
 * - there is at least 12 bytes available to write after dstEnd */
LZ4_FORCE_INLINE void LZ4_memcpy_using_offset(BYTE *dstPtr, const BYTE *srcPtr,
					      BYTE *dstEnd, const size_t offset)
{
	BYTE v[8];

	assert(dstEnd >= dstPtr + MINMATCH);

	switch (offset) {
	case 1:
		MEM_INIT(v, *srcPtr, 8);
		break;
	case 2:
		LZ4_memcpy(v, srcPtr, 2);
		LZ4_memcpy(&v[2], srcPtr, 2);
		LZ4_memcpy(&v[4], v, 4);
		break;
	case 4:
		LZ4_memcpy(v, srcPtr, 4);
		LZ4_memcpy(&v[4], srcPtr, 4);
		break;
	default:
		LZ4_memcpy_using_offset_base(dstPtr, srcPtr, dstEnd, offset);
		return;
	}

	LZ4_memcpy(dstPtr, v, 8);
	dstPtr += 8;
	while (dstPtr < dstEnd) {
		LZ4_memcpy(dstPtr, v, 8);
		dstPtr += 8;
	}
}
#endif

#endif
/*-************************************
*  Common functions
**************************************/
static inline unsigned LZ4_NbCommonBytes(reg_t val)
{
	assert(val != 0);
	if (LZ4_isLittleEndian()) {
		if (sizeof(val) == 8) {
#if (defined(__clang__) ||                                                     \
     (defined(__GNUC__) &&                                                     \
      ((__GNUC__ > 3) || ((__GNUC__ == 3) && (__GNUC_MINOR__ >= 4))))) &&      \
	!defined(LZ4_FORCE_SW_BITCOUNT)
			return (unsigned)__builtin_ctzll((U64)val) >> 3;
#else
			const U64 m = 0x0101010101010101ULL;
			val ^= val - 1;
			return (unsigned)(((U64)((val & (m - 1)) * m)) >> 56);
#endif
		} else /* 32 bits */ {
#if (defined(__clang__) ||                                                     \
     (defined(__GNUC__) &&                                                     \
      ((__GNUC__ > 3) || ((__GNUC__ == 3) && (__GNUC_MINOR__ >= 4))))) &&      \
	!defined(__TINYC__) && !defined(LZ4_FORCE_SW_BITCOUNT)
			return (unsigned)__builtin_ctz((U32)val) >> 3;
#else
			const U32 m = 0x01010101;
			return (unsigned)((((val - 1) ^ val) & (m - 1)) * m) >>
			       24;
#endif
		}
	} else /* Big Endian CPU */ {
		if (sizeof(val) == 8) {
#if (defined(__clang__) ||                                                     \
     (defined(__GNUC__) &&                                                     \
      ((__GNUC__ > 3) || ((__GNUC__ == 3) && (__GNUC_MINOR__ >= 4))))) &&      \
	!defined(__TINYC__) && !defined(LZ4_FORCE_SW_BITCOUNT)
			return (unsigned)__builtin_clzll((U64)val) >> 3;
#else
#if 1
			/* this method is probably faster,
	     * but adds a 128 bytes lookup table */
			static const unsigned char ctz7_tab[128] = {
				7, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				4, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				5, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				4, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				6, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				4, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				5, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
				4, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0,
			};
			U64 const mask = 0x0101010101010101ULL;
			U64 const t = (((val >> 8) - mask) | val) & mask;
			return ctz7_tab[(t * 0x0080402010080402ULL) >> 57];
#else
			/* this method doesn't consume memory space like the previous one,
	     * but it contains several branches,
	     * that may end up slowing execution */
			static const U32 by32 =
				sizeof(val) *
				4; /* 32 on 64 bits (goal), 16 on 32 bits.
	    Just to avoid some static analyzer complaining about shift by 32 on 32-bits target.
	    Note that this code path is never triggered in 32-bits mode. */
			unsigned r;
			if (!(val >> by32)) {
				r = 4;
			} else {
				r = 0;
				val >>= by32;
			}
			if (!(val >> 16)) {
				r += 2;
				val >>= 8;
			} else {
				val >>= 24;
			}
			r += (!val);
			return r;
#endif
#endif
		} else /* 32 bits */ {
#if (defined(__clang__) ||                                                     \
     (defined(__GNUC__) &&                                                     \
      ((__GNUC__ > 3) || ((__GNUC__ == 3) && (__GNUC_MINOR__ >= 4))))) &&      \
	!defined(LZ4_FORCE_SW_BITCOUNT)
			return (unsigned)__builtin_clz((U32)val) >> 3;
#else
			val >>= 8;
			val = ((((val + 0x00FFFF00) | 0x00FFFFFF) + val) |
			       (val + 0x00FF0000)) >>
			      24;
			return (unsigned)val ^ 3;
#endif
		}
	}
}

#define STEPSIZE sizeof(reg_t)
LZ4_FORCE_INLINE
unsigned LZ4_count(const BYTE *pIn, const BYTE *pMatch, const BYTE *pInLimit)
{
	const BYTE *const pStart = pIn;

	if (likely(pIn < pInLimit - (STEPSIZE - 1))) {
		reg_t const diff = LZ4_read_ARCH(pMatch) ^ LZ4_read_ARCH(pIn);
		if (!diff) {
			pIn += STEPSIZE;
			pMatch += STEPSIZE;
		} else {
			return LZ4_NbCommonBytes(diff);
		}
	}

	/* no `continue` : gcc predicts it unlikely, and moves the loop body out of line (#2145) */
	while (likely(pIn < pInLimit - (STEPSIZE - 1))) {
		reg_t const diff = LZ4_read_ARCH(pMatch) ^ LZ4_read_ARCH(pIn);
		if (diff) {
			pIn += LZ4_NbCommonBytes(diff);
			return (unsigned)(pIn - pStart);
		}
		pIn += STEPSIZE;
		pMatch += STEPSIZE;
	}

	if ((STEPSIZE == 8) && (pIn < (pInLimit - 3)) &&
	    (LZ4_read32(pMatch) == LZ4_read32(pIn))) {
		pIn += 4;
		pMatch += 4;
	}
	if ((pIn < (pInLimit - 1)) && (LZ4_read16(pMatch) == LZ4_read16(pIn))) {
		pIn += 2;
		pMatch += 2;
	}
	if ((pIn < pInLimit) && (*pMatch == *pIn))
		pIn++;
	return (unsigned)(pIn - pStart);
}

/**
 * This enum distinguishes several different modes of accessing previous
 * content in the stream.
 *
 * - noDict        : There is no preceding content.
 * - withPrefix64k : Table entries up to ctx->dictSize before the current blob
 *                   blob being compressed are valid and refer to the preceding
 *                   content (of length ctx->dictSize), which is available
 *                   contiguously preceding in memory the content currently
 *                   being compressed.
 * - usingExtDict  : Like withPrefix64k, but the preceding content is somewhere
 *                   else in memory, starting at ctx->dictionary with length
 *                   ctx->dictSize.
 * - usingDictCtx  : Everything concerning the preceding content is
 *                   in a separate context, pointed to by ctx->dictCtx.
 *                   ctx->dictionary, ctx->dictSize, and table entries
 *                   in the current context that refer to positions
 *                   preceding the beginning of the current compression are
 *                   ignored. Instead, ctx->dictCtx->dictionary and ctx->dictCtx
 *                   ->dictSize describe the location and size of the preceding
 *                   content, and matches are found by looking in the ctx
 *                   ->dictCtx->hashTable.
 */
typedef enum {
	noDict = 0,
	withPrefix64k,
	usingExtDict,
	usingDictCtx
} dict_directive;
/* dictSmall : the table may contain entries before the history : they are rejected first.
 * clampedTable (withPrefix64k) : entries are raised within the history (LZ4_clampTable()) : every candidate is readable. */
typedef enum { noDictIssue = 0, dictSmall, clampedTable } dictIssue_directive;

#endif
