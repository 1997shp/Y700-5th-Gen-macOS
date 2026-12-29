// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for QmpUsb3Phy.h (SM8850/SM8750 QMP Combo PHY v8) and USB 3.0 SuperSpeed descriptors/gadget.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unordered_map>

#include "../QmpUsb3Phy.h"
#include "../Dwc3Gadget.h"

using namespace sm8750usb;

struct MockQmpHal {
  std::unordered_map<uint32_t, uint32_t> gcc;
  std::unordered_map<uint32_t, uint32_t> qmp;
  std::unordered_map<uint32_t, uint32_t> qs;
  uint32_t tcsr3 = 0;
  uint32_t bcrPulses = 0;
  int lockAfterPolls = 2;
  int statusPolls = 0;

  uint32_t rdGcc(uint32_t off) { return gcc[off]; }
  void wrGcc(uint32_t off, uint32_t v) {
    if (off == qmp::kSm8850Clocks.gdsc && (v & sm8750hw::kGdscSwCollapse) == 0u) {
      v |= sm8750hw::kGdscPwrOn;
    }
    if ((off == qmp::kSm8850Clocks.auxCbcr || off == qmp::kSm8850Clocks.comAuxCbcr) &&
        (v & sm8750hw::kCbcrClkEnable) != 0u) {
      v &= ~sm8750hw::kCbcrClkOff;
    }
    if ((off == qmp::kSm8850Clocks.phyBcr || off == qmp::kSm8850Clocks.dpPhyBcr) && v == 1u) {
      ++bcrPulses;
    }
    gcc[off] = v;
  }
  uint32_t rdTcsr3() { return tcsr3; }
  void wrTcsr3(uint32_t v) { tcsr3 = v; }
  uint32_t rdQmp(uint32_t off) {
    if (off == qmp::kPcs + qmp::kPcsStatus1) {
      ++statusPolls;
      if (lockAfterPolls >= 0 && statusPolls > lockAfterPolls) {
        qmp[off] &= ~qmp::kPcsPhyStatusBit;
      }
    }
    return qmp[off];
  }
  void wrQmp(uint32_t off, uint32_t v) { qmp[off] = v; }
  uint32_t rdQs(uint32_t off) { return qs[off]; }
  void wrQs(uint32_t off, uint32_t v) { qs[off] = v; }
  void udelay(uint32_t) {}
};

static void testQmpNormalBringup() {
  MockQmpHal h;
  h.gcc[qmp::kSm8850Clocks.gdsc] = sm8750hw::kGdscSwCollapse;
  h.gcc[qmp::kSm8850Clocks.auxCbcr] = sm8750hw::kCbcrClkOff;
  h.gcc[qmp::kSm8850Clocks.comAuxCbcr] = sm8750hw::kCbcrClkOff;
  h.qmp[qmp::kPcs + qmp::kPcsStatus1] = qmp::kPcsPhyStatusBit;
  h.qs[sm8750hw::kQsGeneralCfg] = sm8750hw::kQsPipeUtmiClkSel | sm8750hw::kQsPipe3PhystatusSw;

  qmp::InitResult r = qmp::powerOnUsb3(h, qmp::kSm8850Clocks, /*reverseOrientation=*/true);
  assert(r.ok);
  assert(!r.dpActive);
  assert(h.bcrPulses == 2u);
  assert((h.tcsr3 & 1u) == 1u);
  assert(h.qmp[qmp::kDpCom + qmp::kDpComPhyMode] == qmp::kPhyModeUsb3);
  assert(h.qmp[qmp::kDpCom + qmp::kDpComTypecCtrl] == (qmp::kTypecPortMux | qmp::kTypecPortVal));
  // Verify lane-specific TX_PI_QEC_CTRL (0x00e4)
  assert(h.qmp[qmp::kTxA + 0x00e4u] == 0x21u);
  assert(h.qmp[qmp::kTxB + 0x00e4u] == 0x05u);
  assert(h.qmp[qmp::kPcs + qmp::kPcsSwReset] == 0x00u);
  assert(h.qmp[qmp::kPcs + qmp::kPcsStartCtrl] == qmp::kPcsStartSerdesPcs);
  assert(h.gcc[qmp::kSm8850Clocks.pipeMux] == 0u);
  assert((h.gcc[qmp::kSm8850Clocks.pipeCbcr] & sm8750hw::kCbcrClkEnable) != 0u);
  assert((h.qs[sm8750hw::kQsGeneralCfg] & (sm8750hw::kQsPipeUtmiClkSel | sm8750hw::kQsPipe3PhystatusSw)) == 0u);
  assert((h.qs[sm8750hw::kQsSsPhyCtrl] & sm8750hw::kQsLane0PwrPresent) != 0u);
}

static void testQmpPreservesDisplayPort() {
  MockQmpHal h;
  h.gcc[qmp::kSm8850Clocks.gdsc] = sm8750hw::kGdscPwrOn;
  h.qmp[qmp::kDpCom + qmp::kDpComPhyMode] = qmp::kPhyModeDp;
  h.qmp[qmp::kPcs + qmp::kPcsStatus1] = 0u;

  qmp::InitResult r = qmp::powerOnUsb3(h, qmp::kSm8850Clocks, /*reverseOrientation=*/false);
  assert(r.ok);
  assert(r.dpActive);
  assert(h.bcrPulses == 0u);  // must NOT reset DP_COM while DP is active
  assert(h.qmp[qmp::kDpCom + qmp::kDpComPhyMode] == (qmp::kPhyModeUsb3 | qmp::kPhyModeDp));
  assert(h.qmp[qmp::kDpCom + qmp::kDpComTypecCtrl] == qmp::kTypecPortMux);
}

static void testQmpFallbackOnTimeout() {
  MockQmpHal h;
  h.gcc[qmp::kSm8850Clocks.gdsc] = sm8750hw::kGdscPwrOn;
  h.qmp[qmp::kPcs + qmp::kPcsStatus1] = qmp::kPcsPhyStatusBit;
  h.lockAfterPolls = -1;  // never locks

  qmp::InitResult r = qmp::powerOnUsb3(h, qmp::kSm8850Clocks, false);
  assert(!r.ok);
  assert(r.failStage != nullptr && strcmp(r.failStage, "pcs_phystatus") == 0);
  // QSCRATCH must be restored to UTMI-as-PIPE fallback
  assert((h.qs[sm8750hw::kQsGeneralCfg] & sm8750hw::kQsPipeUtmiClkSel) != 0u);
  assert((h.qs[sm8750hw::kQsGeneralCfg] & sm8750hw::kQsPipe3PhystatusSw) != 0u);
}

static void testSuperSpeedDescriptors() {
  uint8_t buf[512] = {};
  unsigned devLen = deviceDescriptor(buf, sizeof buf, kProduct, /*superSpeed=*/true);
  assert(devLen == 18u);
  assert(buf[2] == 0x00u && buf[3] == 0x03u);  // bcdUSB = 0x0300
  assert(buf[7] == 9u);                        // bMaxPacketSize0 = 2^9 = 512

  unsigned bosLen = bosDescriptor(buf, sizeof buf);
  assert(bosLen == 22u);
  assert(buf[0] == 5u && buf[1] == 0x0fu && buf[2] == 22u && buf[4] == 2u);

  unsigned cfgLen = configDescriptor(buf, sizeof buf, 2, false, 2, true, /*superSpeed=*/true);
  assert(cfgLen > 0 && cfgLen <= sizeof buf);
  assert(unsigned(uint16_t(buf[2]) | uint16_t(buf[3]) << 8) == cfgLen);
  // Count SuperSpeed Endpoint Companion descriptors (type 0x30): 2 ACM * 3 EPs + NCM * 3 EPs = 9
  unsigned companions = 0, ncmBurst15 = 0, bulk1024 = 0;
  for (unsigned pos = 0; pos < cfgLen; ) {
    uint8_t len = buf[pos], type = buf[pos + 1];
    assert(len >= 2 && pos + len <= cfgLen);
    if (type == 0x05u && (buf[pos + 3] & 0x03u) == 0x02u) {
      uint16_t mps = uint16_t(buf[pos + 4]) | uint16_t(buf[pos + 5]) << 8;
      if (mps == 1024u) ++bulk1024;
    }
    if (type == 0x30u) {
      ++companions;
      if (buf[pos + 2] == 15u) ++ncmBurst15;
    }
    pos += len;
  }
  assert(companions == 9u);
  assert(bulk1024 == 6u);    // 2 ACM * 2 + 1 NCM * 2
  assert(ncmBurst15 == 2u);  // NCM bulk IN + OUT
}

int main() {
  testQmpNormalBringup();
  testQmpPreservesDisplayPort();
  testQmpFallbackOnTimeout();
  testSuperSpeedDescriptors();
  printf("qmp_usb3_phy_host: PASS\n");
  return 0;
}
