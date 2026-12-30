// SPDX-License-Identifier: BSD-2-Clause-Patent
// Kernel-side SM8850 (baldur / kaanapali) USB30 cold-boot GDSC, BCR, branch-clock, and RCG
// bring-up for Sm8750UsbHost. Fixes cold boots unplugged from a host PC where ABL leaves
// GCC_USB30_PRIM_GDSC (0x00139004) collapsed (0x0222f801) without requiring BaldurBootGui.efi.
//
// Register offsets: Sm8750UsbHw.h (kBaldurHw, gcc-kaanapali.c).
// Bring-up sequence and timeouts verified on TB-323FU in tools/baldur-boot-gui/src/baldur_boot_gui.c
// (baldur_power_on_usb30) and drivers/soc/usb/Sm8750Dwc3/UsbCold.h.
#pragma once

#include <stdint.h>
#include "Sm8750UsbHw.h"

namespace sm8750usbhost {

inline bool usb30GdscOn(uint32_t v)
{
  return (v & sm8750hw::kGdscPwrOn) != 0u && (v & sm8750hw::kGdscSwCollapse) == 0u;
}

inline bool usb30BranchOn(uint32_t v)
{
  return (v & sm8750hw::kCbcrClkOff) == 0u && (v & sm8750hw::kCbcrClkEnable) != 0u;
}

enum class Usb30ColdStatus : uint8_t {
  alreadyOn = 0,
  poweredOn = 1,
  gdscTimeout = 2,
  branchTimeout = 3,
  rcgTimeout = 4,
  notClocked = 5,
};

inline const char *usb30ColdStatusName(Usb30ColdStatus s)
{
  switch (s) {
    case Usb30ColdStatus::alreadyOn:     return "already-on";
    case Usb30ColdStatus::poweredOn:     return "powered-on";
    case Usb30ColdStatus::gdscTimeout:   return "gdsc-timeout";
    case Usb30ColdStatus::branchTimeout: return "branch-timeout";
    case Usb30ColdStatus::rcgTimeout:    return "rcg-timeout";
    case Usb30ColdStatus::notClocked:    return "not-clocked";
  }
  return "unknown";
}

struct Usb30ColdResult {
  Usb30ColdStatus status = Usb30ColdStatus::notClocked;
  uint32_t gdscBefore = 0;
  uint32_t gdscAfter = 0;
  bool pulsedBcr = false;

  bool ready() const
  {
    return status == Usb30ColdStatus::alreadyOn || status == Usb30ColdStatus::poweredOn;
  }
};

// Ensures SM8850 (baldur) USB30_PRIM GDSC, 5 branch clocks (CfgNoc, Aggre, Master, Sleep,
// MockUtmi), and Master/MockUtmi RCGs are up before Sm8750UsbHost touches DWC3/QSCRATCH.
// Does zero GCC writes if the controller is already powered and clocked.
template <class Hal>
Usb30ColdResult ensureBaldurUsb30Power(Hal &h)
{
  using namespace sm8750hw;
  constexpr BoardHw bh = kBaldurHw;
  constexpr uint32_t kCbcrHwCtl = 1u << 1;       // Linux clk-branch2.c BRANCH_HW_CONTROL
  constexpr uint32_t kRcgDivSrcMask = 0x71fu;    // SRC_SEL[10:8] | SRC_DIV[4:0] (baldur_boot_gui.c)
  constexpr uint32_t kBcrAssert = 1u << 0;

  Usb30ColdResult r{};
  const uint64_t gdscAddr = kGcc + kGccUsb30Gdsc;
  const uint64_t gdscCfgAddr = gdscAddr + kGdscCfgOff;
  r.gdscBefore = h.rd(gdscAddr);
  r.gdscAfter = r.gdscBefore;

  if (h.glueClocked()) {
    r.status = Usb30ColdStatus::alreadyOn;
    return r;
  }

  // 1. Un-collapse USB30_PRIM GDSC if collapsed (SW_COLLAPSE=1 or PWR_ON=0).
  const bool wasCollapsed = !usb30GdscOn(r.gdscBefore);
  if (wasCollapsed) {
    h.wr(gdscAddr, r.gdscBefore & ~kGdscSwCollapse);
    bool gdscReady = false;
    // Bounded 5 ms poll matching baldur_boot_gui.c baldur_power_on_usb30() (500 x 10 us).
    for (unsigned i = 0; i < 500u; ++i) {
      const uint32_t cur = h.rd(gdscAddr);
      const uint32_t cfg = h.rd(gdscCfgAddr);
      if (usb30GdscOn(cur) || ((cfg & kGdscPowerUpComplete) != 0u && (cur & kGdscSwCollapse) == 0u)) {
        gdscReady = true;
        break;
      }
      h.delayUs(10u);
    }
    r.gdscAfter = h.rd(gdscAddr);
    if (!gdscReady || !usb30GdscOn(r.gdscAfter)) {
      r.status = Usb30ColdStatus::gdscTimeout;
      return r;
    }

    // 2. Pulse USB30_PRIM_BCR reset (20 us assert / 20 us deassert, baldur_boot_gui.c) after
    //    coming out of collapse so retention flops reset cleanly before enabling clocks.
    const uint64_t bcrAddr = kGcc + kGccUsb30Bcr;
    h.wr(bcrAddr, h.rd(bcrAddr) | kBcrAssert);
    h.delayUs(20u);
    h.wr(bcrAddr, h.rd(bcrAddr) & ~kBcrAssert);
    h.delayUs(20u);
    r.pulsedBcr = true;
  }

  // 3. Enable all 5 SM8850 USB30 branch clocks (gcc-kaanapali.c / baldur_boot_gui.c).
  const uint32_t branches[5] = {
    bh.gccCfgNocUsb3Axi, bh.gccAggreUsb3Axi, kGccUsb30Master, kGccUsb30Sleep, kGccUsb30MockUtmi,
  };
  for (uint32_t off : branches) {
    const uint64_t addr = kGcc + off;
    const uint32_t cur = h.rd(addr);
    if ((cur & kCbcrClkEnable) == 0u) {
      h.wr(addr, cur | kCbcrClkEnable);
    }
    if ((h.rd(addr) & kCbcrHwCtl) == 0u) {
      bool on = false;
      // Bounded 10 ms poll matching baldur_boot_gui.c baldur_power_on_usb30() (1000 x 10 us).
      for (unsigned w = 0; w < 1000u; ++w) {
        if ((h.rd(addr) & kCbcrClkOff) == 0u) {
          on = true;
          break;
        }
        h.delayUs(10u);
      }
      if (!on) {
        r.gdscAfter = h.rd(gdscAddr);
        r.status = Usb30ColdStatus::branchTimeout;
        return r;
      }
    }
  }

  // 4. Configure SM8850 Master RCG (0x39034 -> 200 MHz, 0x105) and Mock UTMI RCG (0x3904c -> TCXO 0/1).
  auto updateRcg = [&](uint32_t cmdOff, uint32_t target, bool allowOne) -> bool {
    const uint64_t cmdAddr = kGcc + cmdOff;
    const uint64_t cfgAddr = cmdAddr + 4u;
    const uint32_t cfg = h.rd(cfgAddr);
    const uint32_t curSel = cfg & kRcgDivSrcMask;
    if (curSel == target || (allowOne && curSel == 1u)) return true;
    h.wr(cfgAddr, (cfg & ~kRcgDivSrcMask) | target);
    h.wr(cmdAddr, h.rd(cmdAddr) | kRcgUpdate);
    // Bounded 500 us poll matching baldur_boot_gui.c baldur_power_on_usb30() (100 x 5 us).
    for (unsigned w = 0; w < 100u; ++w) {
      if ((h.rd(cmdAddr) & kRcgUpdate) == 0u) return true;
      h.delayUs(5u);
    }
    return false;
  };
  if (!updateRcg(bh.gccUsb30MasterRcg, kRcgMasterCfg, false) ||
      !updateRcg(bh.gccUsb30MockUtmiRcg, 0u, true)) {
    r.gdscAfter = h.rd(gdscAddr);
    r.status = Usb30ColdStatus::rcgTimeout;
    return r;
  }

  r.gdscAfter = h.rd(gdscAddr);
  r.status = h.glueClocked() ? Usb30ColdStatus::poweredOn : Usb30ColdStatus::notClocked;
  return r;
}

}  // namespace sm8750usbhost
