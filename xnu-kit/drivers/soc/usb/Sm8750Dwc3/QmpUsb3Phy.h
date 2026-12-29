// SPDX-License-Identifier: BSD-2-Clause-Patent
// Qualcomm QMP USB3/DP Combo PHY v8 bring-up for SM8850 (kaanapali / baldur) and SM8750 (pakala / piano).
// Register offsets and init sequences match mainline Linux drivers/phy/qualcomm/phy-qcom-qmp-combo.c
// (qmp_combo_offsets_v8, sm8750_usb3dpphy_cfg, which kaanapali.dtsi binds as qcom,kaanapali-qmp-usb3-dp-phy),
// drivers/clk/qcom/gcc-kaanapali.c, and drivers/clk/qcom/tcsrcc-kaanapali.c.
//
// Portable and header-only: built into Sm8750Dwc3.cpp and tests/qmp_usb3_phy_host.cpp.
#pragma once
#include <stdint.h>
#include "Sm8750UsbHw.h"

namespace sm8750usb {
namespace qmp {

// QMP Combo PHY v8 MMIO region (phy@88e8000, 16 KiB)
constexpr uint64_t kQmpBase = 0x088e8000ull;
constexpr uint32_t kQmpBytes = 0x4000u;

// Block offsets inside QMP Combo PHY v8 (qmp_combo_offsets_v8)
constexpr uint32_t kDpCom     = 0x0000u;
constexpr uint32_t kSerdes    = 0x1000u;
constexpr uint32_t kTxA       = 0x1400u;
constexpr uint32_t kRxA       = 0x1600u;
constexpr uint32_t kTxB       = 0x1800u;
constexpr uint32_t kRxB       = 0x1a00u;
constexpr uint32_t kPcsMisc   = 0x1c00u;
constexpr uint32_t kPcs       = 0x1e00u;
constexpr uint32_t kPcsUsb    = 0x2100u;

// DP_COM registers (+0x0000)
constexpr uint32_t kDpComPhyMode     = 0x00u;
constexpr uint32_t kDpComSwReset     = 0x04u;
constexpr uint32_t kDpComPowerDown   = 0x08u;
constexpr uint32_t kDpComSwiCtrl     = 0x0cu;
constexpr uint32_t kDpComTypecCtrl   = 0x10u;
constexpr uint32_t kDpComResetOvrd   = 0x1cu;

constexpr uint32_t kPhyModeUsb3      = 1u << 0;
constexpr uint32_t kPhyModeDp        = 1u << 1;
constexpr uint32_t kTypecPortVal     = 1u << 0;  // 0 = normal (CC1), 1 = reverse (CC2)
constexpr uint32_t kTypecPortMux     = 1u << 1;  // software port-select override

// USB3 PCS registers (+0x1e00)
constexpr uint32_t kPcsSwReset       = 0x00u;
constexpr uint32_t kPcsStatus1       = 0x14u;
constexpr uint32_t kPcsPowerDownCtrl = 0x40u;
constexpr uint32_t kPcsStartCtrl     = 0x44u;
constexpr uint32_t kPcsPhyStatusBit  = 1u << 6;  // 1 while PHY is not ready; clears to 0 when locked
constexpr uint32_t kPcsStartSerdesPcs = 0x03u;   // SERDES_START (b0) | PCS_START (b1)

struct BoardClocks {
  uint32_t gdsc;       // GCC_USB3_PHY_GDSC
  uint32_t phyBcr;     // GCC_USB3_PHY_PRIM_BCR
  uint32_t dpPhyBcr;   // GCC_USB3_DP_PHY_PRIM_BCR
  uint32_t auxCbcr;    // GCC_USB3_PRIM_PHY_AUX_CLK
  uint32_t comAuxCbcr; // GCC_USB3_PRIM_PHY_COM_AUX_CLK
  uint32_t pipeCbcr;   // GCC_USB3_PRIM_PHY_PIPE_CLK
  uint32_t pipeMux;    // GCC_USB3_PRIM_PHY_PIPE_CLK_SRC (0 = QMP PIPE)
  uint64_t tcsrUsb3;   // TCSR_USB3_CLKREF_EN physical address
};

// SM8850 (kaanapali / Lenovo Legion Tab Y700 5th Gen): verified from gcc-kaanapali.c & tcsrcc-kaanapali.c
constexpr BoardClocks kSm8850Clocks = {
  0x50018u, 0x50000u, 0x50008u, 0x39068u, 0x3906cu, 0x39070u, 0x39074u, 0x01fc0000ull + 0x1504cull
};

// SM8750 (pakala / Xiaomi Pad 8 Pro): verified from gcc-sm8750.c & tcsrcc-sm8750.c
constexpr BoardClocks kSm8750Clocks = {
  0x50018u, 0x50000u, 0x50008u, 0x39064u, 0x39068u, 0x3906cu, 0x39070u, 0x0f204008ull + 0x3000ull
};

struct RegInit {
  uint16_t off;
  uint8_t  val;
  uint8_t  laneMask;   // 0 = both lanes (or non-lane block), 1 = lane A only, 2 = lane B only
};

// QSERDES_V8_COM (USB3 SerDes, +0x1000)
constexpr RegInit kSerdesTbl[] = {
  {0x0000u, 0xc0u, 0u}, {0x0004u, 0x01u, 0u}, {0x0010u, 0x02u, 0u}, {0x0014u, 0x16u, 0u},
  {0x0018u, 0x36u, 0u}, {0x001cu, 0x04u, 0u}, {0x0020u, 0x16u, 0u}, {0x0024u, 0x41u, 0u},
  {0x0028u, 0x41u, 0u}, {0x002cu, 0x00u, 0u}, {0x0030u, 0x55u, 0u}, {0x0034u, 0x75u, 0u},
  {0x0038u, 0x01u, 0u}, {0x003cu, 0x01u, 0u}, {0x0048u, 0x25u, 0u}, {0x004cu, 0x02u, 0u},
  {0x0050u, 0x5cu, 0u}, {0x0054u, 0x0fu, 0u}, {0x0058u, 0x5cu, 0u}, {0x005cu, 0x0fu, 0u},
  {0x0060u, 0xc0u, 0u}, {0x0064u, 0x01u, 0u}, {0x0070u, 0x02u, 0u}, {0x0074u, 0x16u, 0u},
  {0x0078u, 0x36u, 0u}, {0x0080u, 0x08u, 0u}, {0x0084u, 0x1au, 0u}, {0x0088u, 0x41u, 0u},
  {0x008cu, 0x00u, 0u}, {0x0090u, 0x55u, 0u}, {0x0094u, 0x75u, 0u}, {0x0098u, 0x01u, 0u},
  {0x00a8u, 0x25u, 0u}, {0x00acu, 0x02u, 0u}, {0x00bcu, 0x0au, 0u}, {0x00c0u, 0x01u, 0u},
  {0x00ccu, 0x62u, 0u}, {0x00d0u, 0x02u, 0u}, {0x00e8u, 0x0cu, 0u}, {0x0110u, 0x1au, 0u},
  {0x0124u, 0x14u, 0u}, {0x0140u, 0x04u, 0u}, {0x0170u, 0x20u, 0u}, {0x0174u, 0x16u, 0u},
  {0x01a4u, 0xb6u, 0u}, {0x01a8u, 0x4au, 0u}, {0x01acu, 0x36u, 0u}, {0x01b4u, 0x0cu, 0u},
};

// QSERDES_V8_TX (+0x1400 lane A / +0x1800 lane B)
constexpr RegInit kTxTbl[] = {
  {0x0034u, 0x00u, 0u}, {0x0038u, 0x00u, 0u}, {0x003cu, 0x1fu, 0u}, {0x0040u, 0x09u, 0u},
  {0x0084u, 0xf5u, 0u}, {0x008cu, 0x11u, 0u}, {0x0090u, 0x31u, 0u}, {0x0094u, 0x5fu, 0u},
  {0x00a4u, 0x12u, 0u}, {0x00e4u, 0x21u, 1u}, {0x00e4u, 0x05u, 2u},
};

// QSERDES_V8_RX (+0x1600 lane A / +0x1a00 lane B)
constexpr RegInit kRxTbl[] = {
  {0x0008u, 0x0au, 0u}, {0x0014u, 0x06u, 0u}, {0x0030u, 0x2fu, 0u}, {0x0034u, 0x7fu, 0u},
  {0x003cu, 0xffu, 0u}, {0x0040u, 0x0fu, 0u}, {0x0044u, 0x99u, 0u}, {0x004cu, 0x08u, 0u},
  {0x0050u, 0x08u, 0u}, {0x0054u, 0x00u, 0u}, {0x0058u, 0x0au, 0u}, {0x0060u, 0x20u, 0u},
  {0x00d4u, 0x54u, 0u}, {0x00d8u, 0x0fu, 0u}, {0x00dcu, 0x13u, 0u}, {0x00ecu, 0x0eu, 0u},
  {0x00f0u, 0x4au, 0u}, {0x00f4u, 0x0au, 0u}, {0x00f8u, 0x07u, 0u}, {0x00fcu, 0x00u, 0u},
  {0x0110u, 0x27u, 0u}, {0x0118u, 0x0cu, 0u}, {0x011cu, 0x04u, 0u}, {0x0124u, 0x0eu, 0u},
  {0x015cu, 0x3fu, 0u}, {0x0160u, 0xbfu, 0u}, {0x0164u, 0xffu, 0u}, {0x0168u, 0xdfu, 0u},
  {0x016cu, 0xedu, 0u}, {0x0170u, 0x19u, 0u}, {0x0174u, 0x09u, 0u}, {0x0178u, 0x91u, 0u},
  {0x017cu, 0xb7u, 0u}, {0x0180u, 0xaau, 0u}, {0x01a0u, 0x04u, 0u}, {0x01a4u, 0x38u, 0u},
  {0x01a8u, 0x0cu, 0u}, {0x01b0u, 0x10u, 0u}, {0x01e4u, 0x14u, 0u}, {0x01f8u, 0x08u, 0u},
};

// QPHY_V8_PCS (+0x1e00)
constexpr RegInit kPcsTbl[] = {
  {0x00c4u, 0xc4u, 0u}, {0x00c8u, 0x89u, 0u}, {0x00ccu, 0x20u, 0u}, {0x00d8u, 0x13u, 0u},
  {0x00dcu, 0x21u, 0u}, {0x0188u, 0x55u, 0u}, {0x0190u, 0xe7u, 0u}, {0x0194u, 0x03u, 0u},
  {0x01b0u, 0x0au, 0u}, {0x01c0u, 0x88u, 0u}, {0x01c4u, 0x13u, 0u}, {0x01d0u, 0x0cu, 0u},
  {0x01dcu, 0x4bu, 0u}, {0x01ecu, 0x10u, 0u},
};

// QPHY_V8_PCS_USB (+0x2100)
constexpr RegInit kPcsUsbTbl[] = {
  {0x0018u, 0xf8u, 0u}, {0x003cu, 0x07u, 0u}, {0x0040u, 0x40u, 0u}, {0x0044u, 0x00u, 0u},
};

struct InitResult {
  bool ok = false;
  bool dpActive = false;
  uint32_t gdsc = 0;
  uint32_t pcsStatus = 0;
  uint32_t pollUs = 0;
  const char *failStage = nullptr;
};

template <class Hal, unsigned N>
inline void writeTable(Hal &h, uint32_t blockOff, const RegInit (&tbl)[N], uint8_t lane = 0u)
{
  for (unsigned i = 0; i < N; ++i) {
    if (tbl[i].laneMask != 0u && lane != 0u && tbl[i].laneMask != lane) continue;
    h.wrQmp(blockOff + tbl[i].off, tbl[i].val);
  }
}

template <class Hal>
inline bool waitBitClear(Hal &h, uint32_t off, uint32_t mask, uint32_t maxUs, uint32_t stepUs, uint32_t *elapsedUs = nullptr)
{
  for (uint32_t t = 0; t <= maxUs; t += stepUs) {
    if ((h.rdQmp(off) & mask) == 0u) {
      if (elapsedUs) *elapsedUs = t;
      return true;
    }
    h.udelay(stepUs);
  }
  if (elapsedUs) *elapsedUs = maxUs;
  return false;
}

template <class Hal>
inline bool waitGccMask(Hal &h, uint32_t off, uint32_t mask, uint32_t want, uint32_t maxUs)
{
  for (uint32_t t = 0; t <= maxUs; t += 10u) {
    if ((h.rdGcc(off) & mask) == want) return true;
    h.udelay(10u);
  }
  return false;
}

// Switch QSCRATCH between QMP SuperSpeed PIPE clock and UTMI-as-PIPE fallback.
template <class Hal>
inline void selectPipeClock(Hal &h, bool useQmpPipe)
{
  uint32_t g = h.rdQs(sm8750hw::kQsGeneralCfg);
  if (useQmpPipe) {
    g &= ~(sm8750hw::kQsPipeUtmiClkSel | sm8750hw::kQsPipe3PhystatusSw | sm8750hw::kQsPipeUtmiClkDis);
    h.wrQs(sm8750hw::kQsGeneralCfg, g);
    h.wrQs(sm8750hw::kQsSsPhyCtrl, h.rdQs(sm8750hw::kQsSsPhyCtrl) | sm8750hw::kQsLane0PwrPresent);
  } else {
    g |= sm8750hw::kQsPipeUtmiClkDis;
    h.wrQs(sm8750hw::kQsGeneralCfg, g);
    h.udelay(10u);
    g |= sm8750hw::kQsPipeUtmiClkSel | sm8750hw::kQsPipe3PhystatusSw;
    h.wrQs(sm8750hw::kQsGeneralCfg, g);
    h.udelay(10u);
    g &= ~sm8750hw::kQsPipeUtmiClkDis;
    h.wrQs(sm8750hw::kQsGeneralCfg, g);
  }
}

// Bring up QMP USB3/DP Combo PHY v8 in USB 3.0 SuperSpeed mode.
// Preserves DisplayPort mode if DP_COM_PHY_MODE already has kPhyModeDp set.
// On any failure, restores QSCRATCH UTMI-as-PIPE fallback so USB 2.0 High-Speed keeps working.
template <class Hal>
inline InitResult powerOnUsb3(Hal &h, const BoardClocks &clk, bool reverseOrientation)
{
  InitResult r{};

  // 1. Power on GCC_USB3_PHY_GDSC
  uint32_t gdsc = h.rdGcc(clk.gdsc);
  if ((gdsc & sm8750hw::kGdscPwrOn) == 0u || (gdsc & sm8750hw::kGdscSwCollapse) != 0u) {
    h.wrGcc(clk.gdsc, (gdsc & ~sm8750hw::kGdscSwCollapse) | sm8750hw::kGdscRetainFf);
    if (!waitGccMask(h, clk.gdsc, sm8750hw::kGdscPwrOn, sm8750hw::kGdscPwrOn, 50000u)) {
      r.gdsc = h.rdGcc(clk.gdsc);
      r.failStage = "usb3_phy_gdsc";
      selectPipeClock(h, false);
      return r;
    }
  }
  r.gdsc = h.rdGcc(clk.gdsc);

  // 2. Enable TCSR USB3 refclk + GCC aux / com_aux clocks
  h.wrTcsr3(h.rdTcsr3() | 1u);
  h.wrGcc(clk.auxCbcr, h.rdGcc(clk.auxCbcr) | sm8750hw::kCbcrClkEnable);
  h.wrGcc(clk.comAuxCbcr, h.rdGcc(clk.comAuxCbcr) | sm8750hw::kCbcrClkEnable);
  if (!waitGccMask(h, clk.auxCbcr, sm8750hw::kCbcrClkOff, 0u, 10000u) ||
      !waitGccMask(h, clk.comAuxCbcr, sm8750hw::kCbcrClkOff, 0u, 10000u)) {
    r.failStage = "usb3_phy_aux_clks";
    selectPipeClock(h, false);
    return r;
  }

  // 3. Check whether DisplayPort currently owns DP_COM; avoid resetting DP if active
  const uint32_t prevMode = h.rdQmp(kDpCom + kDpComPhyMode);
  r.dpActive = (prevMode & kPhyModeDp) != 0u;
  if (!r.dpActive) {
    h.wrGcc(clk.phyBcr, 1u);
    h.wrGcc(clk.dpPhyBcr, 1u);
    h.udelay(20u);
    h.wrGcc(clk.dpPhyBcr, 0u);
    h.wrGcc(clk.phyBcr, 0u);
    h.udelay(20u);
  }

  // 4. Configure DP_COM power, mode (USB3 or combo), and Type-C lane orientation
  h.wrQmp(kDpCom + kDpComPowerDown, 0x01u);
  h.wrQmp(kDpCom + kDpComPhyMode, r.dpActive ? (kPhyModeUsb3 | kPhyModeDp) : kPhyModeUsb3);
  h.wrQmp(kDpCom + kDpComTypecCtrl, kTypecPortMux | (reverseOrientation ? kTypecPortVal : 0u));
  h.wrQmp(kDpCom + kDpComResetOvrd, 0x00u);
  if (!r.dpActive) {
    h.wrQmp(kDpCom + kDpComSwReset, 0x00u);
    h.wrQmp(kDpCom + kDpComSwiCtrl, 0x00u);
  }

  // 5. Hold USB3 PCS in SW_RESET while programming SerDes / TX / RX / PCS tables
  h.wrQmp(kPcs + kPcsSwReset, 0x01u);
  h.wrQmp(kPcs + kPcsPowerDownCtrl, 0x01u);

  writeTable(h, kSerdes, kSerdesTbl);
  writeTable(h, kTxA, kTxTbl, 1u);
  writeTable(h, kTxB, kTxTbl, 2u);
  writeTable(h, kRxA, kRxTbl, 1u);
  writeTable(h, kRxB, kRxTbl, 2u);
  writeTable(h, kPcs, kPcsTbl);
  writeTable(h, kPcsUsb, kPcsUsbTbl);
  h.udelay(20u);

  // 6. Release SW_RESET, start SerDes + PCS, and wait for PCS_STATUS1.PHYSTATUS == 0
  h.wrQmp(kPcs + kPcsSwReset, 0x00u);
  h.wrQmp(kPcs + kPcsStartCtrl, kPcsStartSerdesPcs);
  const bool locked = waitBitClear(h, kPcs + kPcsStatus1, kPcsPhyStatusBit, 10000u, 50u, &r.pollUs);
  r.pcsStatus = h.rdQmp(kPcs + kPcsStatus1);
  if (!locked) {
    r.failStage = "pcs_phystatus";
    selectPipeClock(h, false);
    return r;
  }

  // 7. Route QMP PIPE clock to DWC3
  h.wrGcc(clk.pipeMux, 0u);  // select QMP PHY PIPE clock
  h.wrGcc(clk.pipeCbcr, h.rdGcc(clk.pipeCbcr) | sm8750hw::kCbcrClkEnable);
  h.udelay(20u);
  selectPipeClock(h, true);
  r.ok = true;
  return r;
}

}  // namespace qmp
}  // namespace sm8750usb
