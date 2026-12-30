// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests for BaldurUsb30Cold.h (SM8850 baldur USB30 cold-boot GDSC,
// BCR, 5 branch clocks, and Master/MockUtmi RCG bring-up in Sm8750UsbHost).
#include "BaldurUsb30Cold.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>

using namespace sm8750hw;
using namespace sm8750usbhost;

namespace {

struct BaldurColdHal {
  std::map<uint32_t, uint32_t> gcc;
  unsigned writes = 0;
  unsigned bcrAsserts = 0, bcrDeasserts = 0;
  bool gdscStuck = false;
  uint32_t stuckBranchOff = 0;
  uint32_t stuckRcgOff = 0;

  explicit BaldurColdHal(bool collapsed)
  {
    gcc[kGccUsb30Bcr] = 0u;
    gcc[kGccUsb30Gdsc] = collapsed ? 0x0222f801u : 0xfa22f800u;
    gcc[kGccUsb30Gdsc + kGdscCfgOff] = collapsed ? 0u : kGdscPowerUpComplete;
    const uint32_t clkInit = collapsed ? kCbcrClkOff : kCbcrClkEnable;
    gcc[kBaldurGccCfgNocUsb3Axi] = clkInit;
    gcc[kBaldurGccAggreUsb3Axi] = clkInit;
    gcc[kGccUsb30Master] = clkInit;
    gcc[kGccUsb30Sleep] = clkInit;
    gcc[kGccUsb30MockUtmi] = clkInit;
    gcc[kBaldurGccUsb30MasterRcg] = 0u;
    gcc[kBaldurGccUsb30MasterRcg + 4u] = collapsed ? 0x00100000u : 0x00100105u;
    gcc[kBaldurGccUsb30MockUtmiRcg] = 0u;
    gcc[kBaldurGccUsb30MockUtmiRcg + 4u] = collapsed ? 0x00000105u : 0x00000000u;
  }

  uint32_t rd(uint64_t pa) const
  {
    if (pa >= kGcc && pa < kGcc + 0x100000u) {
      const auto it = gcc.find(static_cast<uint32_t>(pa - kGcc));
      return it != gcc.end() ? it->second : 0u;
    }
    return 0u;
  }

  void wr(uint64_t pa, uint32_t v)
  {
    if (pa < kGcc || pa >= kGcc + 0x100000u) return;
    const uint32_t off = static_cast<uint32_t>(pa - kGcc);
    ++writes;
    if (off == kGccUsb30Gdsc) {
      gcc[off] = v;
      if (!gdscStuck && (v & kGdscSwCollapse) == 0u) {
        gcc[off] |= kGdscPwrOn;
        gcc[off + kGdscCfgOff] |= kGdscPowerUpComplete;
      }
      return;
    }
    if (off == kGccUsb30Bcr) {
      if (v & 1u) ++bcrAsserts;
      else ++bcrDeasserts;
      gcc[off] = v;
      return;
    }
    if (off == kBaldurGccCfgNocUsb3Axi || off == kBaldurGccAggreUsb3Axi ||
        off == kGccUsb30Master || off == kGccUsb30Sleep || off == kGccUsb30MockUtmi) {
      gcc[off] = v;
      if ((v & kCbcrClkEnable) != 0u && off != stuckBranchOff) {
        gcc[off] &= ~kCbcrClkOff;
      }
      return;
    }
    if (off == kBaldurGccUsb30MasterRcg || off == kBaldurGccUsb30MockUtmiRcg) {
      gcc[off] = (off == stuckRcgOff) ? v : (v & ~kRcgUpdate);
      return;
    }
    gcc[off] = v;
  }

  void delayUs(uint32_t) {}

  bool glueClocked() const
  {
    return usb30GdscOn(rd(kGcc + kGccUsb30Gdsc)) &&
           usb30BranchOn(rd(kGcc + kGccUsb30Master)) &&
           usb30BranchOn(rd(kGcc + kGccUsb30Sleep)) &&
           usb30BranchOn(rd(kGcc + kBaldurGccCfgNocUsb3Axi)) &&
           usb30BranchOn(rd(kGcc + kBaldurGccAggreUsb3Axi));
  }
};

}  // namespace

int main()
{
  // 1. Warm boot (already powered): zero GCC writes.
  {
    BaldurColdHal h(/*collapsed=*/false);
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::alreadyOn && r.ready());
    assert(h.writes == 0u && !r.pulsedBcr);
  }

  // 2. Cold boot from TB-323FU collapsed GDSC (0x0222f801): un-collapses GDSC, pulses BCR,
  //    enables all 5 SM8850 branches, programs Master (0x105) & MockUtmi (0x0) RCGs.
  {
    BaldurColdHal h(/*collapsed=*/true);
    assert(!h.glueClocked());
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::poweredOn && r.ready());
    assert(r.gdscBefore == 0x0222f801u && usb30GdscOn(r.gdscAfter));
    assert(r.pulsedBcr && h.bcrAsserts == 1u && h.bcrDeasserts == 1u);
    assert(h.glueClocked());
    assert(usb30BranchOn(h.rd(kGcc + kGccUsb30MockUtmi)));
    assert((h.rd(kGcc + kBaldurGccUsb30MasterRcg + 4u) & 0x71fu) == kRcgMasterCfg);
    assert((h.rd(kGcc + kBaldurGccUsb30MockUtmiRcg + 4u) & 0x71fu) == 0u);
  }

  // 3. GDSC already on but branch clocks gated: enables branches without pulsing BCR.
  {
    BaldurColdHal h(/*collapsed=*/false);
    h.gcc[kBaldurGccCfgNocUsb3Axi] = kCbcrClkOff;
    assert(!h.glueClocked());
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::poweredOn && r.ready());
    assert(!r.pulsedBcr && h.bcrAsserts == 0u && h.glueClocked());
  }

  // 4. Stuck GDSC: returns gdscTimeout without touching BCR or clocks.
  {
    BaldurColdHal h(/*collapsed=*/true);
    h.gdscStuck = true;
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::gdscTimeout && !r.ready());
    assert(h.bcrAsserts == 0u && !h.glueClocked());
  }

  // 5. Stuck SM8850 Aggre AXI branch clock (0x39094): returns branchTimeout cleanly.
  {
    BaldurColdHal h(/*collapsed=*/true);
    h.stuckBranchOff = kBaldurGccAggreUsb3Axi;
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::branchTimeout && !r.ready());
    assert(!h.glueClocked());
  }

  // 6. Stuck Master RCG update bit: returns rcgTimeout cleanly.
  {
    BaldurColdHal h(/*collapsed=*/true);
    h.stuckRcgOff = kBaldurGccUsb30MasterRcg;
    const Usb30ColdResult r = ensureBaldurUsb30Power(h);
    assert(r.status == Usb30ColdStatus::rcgTimeout && !r.ready());
  }

  std::puts("PASS: baldur-usb30-cold-boot (warm no-op, 0x0222f801 cold bring-up, BCR/5-branch/RCG, timeouts)");
  return 0;
}
