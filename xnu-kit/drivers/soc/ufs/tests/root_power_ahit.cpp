// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests for UFSHCI AHIT encoding (UfsAhit.h / RootPower.h), including
// native-ufs-ahit=5 (Issue #17: 5 ms auto-hibernate on TB-323FU).
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "UfsAhit.h"

int main ()
{
  // Bounds enforcement
  assert (ufsAhitEncode (0) == 0U);
  assert (ufsAhitEncode (kAhitMaxMs + 1) == 0U);
  assert (ufsAhitEncode (UINT32_MAX) == 0U);

  // 1 ms scale (TS=3): 1..1023 ms, specifically covering 5 ms for Issue #17
  assert (ufsAhitEncode (1) == 0x0c01U && ufsAhitMicros (ufsAhitEncode (1)) == 1000ULL);
  assert (ufsAhitEncode (5) == 0x0c05U && ufsAhitMicros (ufsAhitEncode (5)) == 5000ULL);
  assert (ufsAhitEncode (9) == 0x0c09U && ufsAhitMicros (ufsAhitEncode (9)) == 9000ULL);
  assert (ufsAhitEncode (10) == 0x0c0aU && ufsAhitMicros (ufsAhitEncode (10)) == 10000ULL);
  assert (ufsAhitEncode (1023) == 0x0fffU && ufsAhitMicros (ufsAhitEncode (1023)) == 1023000ULL);

  // 10 ms scale (TS=4), rounded up so link never sleeps earlier than requested
  assert (ufsAhitEncode (1024) == 0x1067U && ufsAhitMicros (ufsAhitEncode (1024)) == 1030000ULL);
  assert (ufsAhitEncode (10230) == 0x13ffU && ufsAhitMicros (ufsAhitEncode (10230)) == 10230000ULL);

  // 100 ms scale (TS=5), rounded up
  assert (ufsAhitEncode (10231) == 0x1467U && ufsAhitMicros (ufsAhitEncode (10231)) == 10300000ULL);
  assert (ufsAhitEncode (100000) == 0x17e8U && ufsAhitMicros (ufsAhitEncode (100000)) == 100000000ULL);

  // Monotonic non-decreasing and never shorter than requested across all valid values
  uint64_t prevUs = 0;
  for (uint32_t ms : {1U, 2U, 5U, 10U, 50U, 500U, 1023U, 1024U, 1030U, 5000U, 10230U, 10231U, 50000U, 100000U}) {
    const uint32_t reg = ufsAhitEncode (ms);
    assert (reg != 0U);
    const uint64_t us = ufsAhitMicros (reg);
    assert (us >= uint64_t (ms) * 1000ULL);
    assert (us >= prevUs);
    prevUs = us;
  }

  // Reserved scale values (6, 7) and 0 decode to 0 us
  assert (ufsAhitMicros (0U) == 0ULL);
  assert (ufsAhitMicros ((6U << 10) | 1U) == 0ULL);
  assert (ufsAhitMicros ((7U << 10) | 1U) == 0ULL);

  std::puts ("PASS: ufs-root-power-ahit (1..100000 ms AHIT encoding, 5 ms = 0x0c05, round-up & bounds)");
  return 0;
}
