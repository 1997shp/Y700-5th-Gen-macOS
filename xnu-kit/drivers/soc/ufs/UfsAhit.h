// SPDX-License-Identifier: BSD-2-Clause-Patent
// UFSHCI AHIT (Auto-Hibernate Idle Timer, offset 0x18) encoder/decoder per JEDEC JESD223.
// Header-only so both NativeUfs (RootPower.h) and host unit tests share the exact implementation.
#pragma once

#include <stdint.h>

// JEDEC JESD223 UFSHCI AHIT register (0x18):
//   bits [9:0]   AHITV (1..1023, 0 disables auto-hibernate)
//   bits [12:10] TS (timer scale: 0=1us, 1=10us, 2=100us, 3=1ms, 4=10ms, 5=100ms)
// Linux ufshcd / ufs-qcom uses 5 ms (0x0c05) on Qualcomm UFS controllers; allow 1..100000 ms
// so native-ufs-ahit=5 (Issue #17: 1.67 W -> 1.01 W on TB-323FU) encodes cleanly on the 1 ms scale.
static constexpr uint32_t kAhitMinMs = 1, kAhitMaxMs = 100000;

static constexpr uint32_t ufsAhitEncode (uint32_t ms)
{
  return ms < kAhitMinMs || ms > kAhitMaxMs ? 0U :
         ms <= 1023 ? (3U << 10) | ms :
         ms <= 10230 ? (4U << 10) | ((ms + 9) / 10) :
         (5U << 10) | ((ms + 99) / 100);
}

// The idle time an AHIT value stands for, in microseconds (0 for 0 or a reserved scale).
static constexpr uint64_t ufsAhitMicros (uint32_t ahit)
{
  return ((ahit >> 10) & 7) > 5 ? 0 :
         uint64_t (ahit & 0x3ff) * (((ahit >> 10) & 7) == 0 ? 1 : ((ahit >> 10) & 7) == 1 ? 10 : ((ahit >> 10) & 7) == 2 ? 100 :
                                    ((ahit >> 10) & 7) == 3 ? 1000 : ((ahit >> 10) & 7) == 4 ? 10000 : 100000);
}

static_assert (ufsAhitEncode (0) == 0 && ufsAhitEncode (1) == 0xc01 && ufsAhitEncode (5) == 0xc05 &&
               ufsAhitEncode (10) == 0xc0a && ufsAhitEncode (1023) == 0xfff, "1 ms scale");
static_assert (ufsAhitEncode (1024) == 0x1067 && ufsAhitEncode (10230) == 0x13ff, "10 ms scale, rounded up");
static_assert (ufsAhitEncode (10231) == 0x1467 && ufsAhitEncode (100000) == 0x17e8 && ufsAhitEncode (100001) == 0, "100 ms scale");
static_assert (ufsAhitMicros (ufsAhitEncode (5)) == 5000 && ufsAhitMicros (ufsAhitEncode (150)) == 150000 &&
               ufsAhitMicros (ufsAhitEncode (1500)) == 1500000, "round trip");
