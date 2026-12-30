// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurHostPollPolicy.h: portable idle polling backoff and IORegistry scan gating
// for SM8850 (baldur) standalone USB host watch loop.
#pragma once
#include <stdint.h>

namespace sm8750usbhost {

constexpr uint32_t kHostIdleSettleMs = 5000u;
constexpr uint32_t kHostIdlePollCapMs = 5000u;

struct HostPollPolicyInput {
  uint32_t basePeriodMs = 1000u;
  bool anyConnected = false;      // any root port PORTSC.CCS == 1
  unsigned devices = 0u;          // last enumerated IOUSBHostDevice count
  bool autoPortSwitch = false;    // baldur-usb-port=auto (needs 15-tick cadence)
  uint64_t elapsedSinceStartMs = 0u;
};

// Keep basePeriodMs while devices are attached, during auto-port probing, or during the initial
// boot/wake settle window. Once settled empty on a fixed port, relax polling to 5 s (5x fewer
// idle thread wakeups and xHCI MMIO polls; sleep/wake notifications still wake immediately).
inline uint32_t computeHostPollPeriodMs(const HostPollPolicyInput &in)
{
  const uint32_t base = in.basePeriodMs < 100u ? 100u : in.basePeriodMs;
  if (in.anyConnected || in.devices > 0u || in.autoPortSwitch || in.elapsedSinceStartMs < kHostIdleSettleMs) {
    return base;
  }
  return base > kHostIdlePollCapMs ? base : kHostIdlePollCapMs;
}

// Avoid walking the global IORegistry ("IOUSBHostDevice") on every watch tick when no root port
// is connected and no device was previously enumerated.
inline bool shouldScanUsbDevices(bool anyConnected, unsigned prevDevices)
{
  return anyConnected || prevDevices != 0u;
}

}  // namespace sm8750usbhost
