// SPDX-License-Identifier: BSD-2-Clause-Patent
// External linear scanout uses one 32-bit word per pixel in either color mode.
#pragma once
#include "BaldurDpDisplayContract.h"

namespace baldurdp {

// tools/pack-baldur-esp.py excludes this range from both LOW_2G_OUTSIDE_SPANS
// profiles. firmware/baldur/validate_memory_map.py bounds the ABL display area.
constexpr uint64_t kReservedBase = 0xee000000, kReservedBytes = 32ull << 20;
constexpr uint64_t kSplashBase = 0xfc800000, kSplashEnd = 0xff300000;
constexpr uint64_t kWindowAlignment = 1u << 16;

constexpr uint32_t alignedStride(uint32_t width)
{
    // The REC0 plane-0 stride is a 16-bit field, with 64-byte-aligned rows.
    return width <= 0xffffu / 4u ? (width * 4u + 63u) & ~63u : 0;
}

constexpr bool validWindow(const Registration &r)
{
    const uint64_t limit = 1ull << 32;
    if (!r.bytes || r.base < 0x80000000 || (r.base & (kWindowAlignment - 1)) ||
        r.base >= limit || r.bytes > limit - r.base || !r.primaryBase || !r.primaryBytes ||
        r.primaryBytes > UINT64_MAX - r.primaryBase)
        return false;
    const uint64_t end = r.base + r.bytes;
    if (r.base < r.primaryBase + r.primaryBytes && end > r.primaryBase) return false;
    if (r.kind == kReservedWindow) return r.base == kReservedBase && r.bytes == kReservedBytes;
    if (r.kind == kSplashWindow) return r.base >= kSplashBase && end <= kSplashEnd;
    // Only a prepared, contiguous allocation can use this kind. The payload,
    // firmware, splash, LLCC and fixed external reservation start above it.
    return r.kind == kDynamicWindow && end <= kReservedBase;
}

constexpr bool validFrame(const Registration &r, uint32_t width, uint32_t height, uint32_t stride)
{
    return validWindow(r) && width && height && stride && stride <= 0xffffu &&
           stride == alignedStride(width) && uint64_t(stride) * height <= r.bytes;
}

// Verify the actual crop, including the 64-byte envelope at a split boundary.
constexpr bool validSourceRect(uint64_t bytes, uint32_t stride, uint32_t x, uint32_t y,
                               uint32_t width, uint32_t height)
{
    if (!width || !height || !stride || stride > 0xffffu || (stride & 63u)) return false;
    const uint64_t right = ((uint64_t(x) + width) * 4u + 63u) & ~63ull;
    return right <= stride && (uint64_t(y) + height - 1u) * stride + right <= bytes;
}

}  // namespace baldurdp
