// SPDX-License-Identifier: BSD-2-Clause-Patent
// The PCIe link to the radio may rest between two packets: L1 (the lanes idle) and its substate L1.2 (both ends' transmitters and
// the reference clock off, woken by the CLKREQ# line). Pure over WifiBringup.h's Hw; host-tested by tests/link_rest_host.cpp.
//
// References:
//   SPEC = PCI Express Base Specification 5.0: 7.5.3.7 (L1 is enabled at the upstream component first and disabled at the
//          downstream component first), 5.5.4 (the substates change only while ASPM L1 is off), 7.8.3 (L1 PM Substates)
//   ASPM = Linux drivers/pci/pcie/aspm.c: calc_l12_pwron, encode_l12_threshold, aspm_calc_l12_info (T_POWER_OFF 2 us, T_L1O_REFCLK_ON 4 us)
//   A    = Android on this tablet (2026-12-28, read while Wi-Fi was awake): L1SS control 1 is 0x40df460f at the port and 0x40df000f
//          at the radio, control 2 is 0x28 at both
#ifndef SM8750_WIFI_LINK_REST_H
#define SM8750_WIFI_LINK_REST_H

#include "WifiBringup.h"

namespace sm8750wifi {

enum LinkRestLevel : unsigned { kLinkAwake = 0, kLinkL1 = 1, kLinkL12 = 2 };

// Where the capabilities lie in each configuration space (0: absent). [0] the root port (DBI), [1] the endpoint.
struct LinkRestPlaces {
  uint32_t exp[2] = {0, 0}, l1ss[2] = {0, 0}, ltr = 0;   // ltr: the endpoint's Latency Tolerance Reporting capability
};

constexpr uint32_t kExtCapLtr = 0x0018, kExtCapL1ss = 0x001e;
constexpr uint32_t kExpDevCtl2 = 0x28, kExpDevCtl2Ltr = 1u << 10;                 // LTR mechanism enable
constexpr uint32_t kExpLinkCapL1 = 1u << 11, kExpLinkCtlAspm = 3u, kExpLinkCtlL1 = 2u;
constexpr uint32_t kL1ssCap = 0x04, kL1ssCtl1 = 0x08, kL1ssCtl2 = 0x0c;
constexpr uint32_t kL1ssCapNeeded = 1u << 4 | 1u << 3 | 1u << 2;                  // the capability itself, ASPM L1.1, ASPM L1.2
constexpr uint32_t kL1ssCtl1Enables = 0xfu, kL1ssCtl1Restore = 0xff00u, kL1ssCtl1Threshold = 0xe3ff0000u, kL1ssCtl2PowerOn = 0xfbu;
constexpr uint32_t kLtrMaxLatency = 0x04, kLtrMax3ms = 0x1003u;                   // 3 x 2^20 ns, snooped and not: "no limit" for a memory answer
constexpr uint32_t kL12DefaultPowerOnUs = 10;                                    // SPEC: control 2's T_POWER_ON after reset
// A Qualcomm root port names 0 us as its power-on time, so ASPM's sum (86 us here) says too little. A's threshold: 223 x 1024 ns.
constexpr uint64_t kL12LeastWaitNs = 223ull * 1024;

constexpr uint32_t l1ssRestoreUs(uint32_t cap) { return (cap >> 8) & 0xffu; }
constexpr uint32_t l1ssPowerOnUs(uint32_t cap)
{
  const uint32_t scale = (cap >> 16) & 3u;
  return ((cap >> 19) & 31u) * (scale == 0 ? 2u : scale == 1 ? 10u : 100u);
}
// The smallest encoding of at least `us`: value << 3 | scale (2, 10, 100 us).
constexpr uint32_t l1ssPowerOnField(uint32_t us)
{
  if (us <= 31 * 2) return ((us + 1) / 2) << 3;
  if (us <= 31 * 10) return ((us + 9) / 10) << 3 | 1u;
  return (us > 3100 ? 31u : (us + 99) / 100) << 3 | 2u;
}
// LTR_L1.2_THRESHOLD: value in bits 25:16, scale (32^scale ns) in 31:29, rounded up.
constexpr uint32_t l1ssThresholdField(uint64_t ns)
{
  uint32_t scale = 0;
  uint64_t unit = 1;
  while (scale < 5 && ns > 1023 * unit) { ++scale; unit *= 32; }
  const uint64_t value = (ns + unit - 1) / unit;
  return uint32_t(value > 1023 ? 1023 : value) << 16 | scale << 29;
}

inline uint32_t linkRestExtCap(const Hw &hw, unsigned win, uint32_t id)
{
  using namespace detail;
  uint32_t at = kExtCapStart;
  for (unsigned guard = 0; at >= kExtCapStart && at + 0x10 <= 0x1000 && guard < 48; ++guard) {
    const uint32_t h = rd(hw, win, at);
    if (!h || h == 0xffffffffu) return 0;
    if ((h & 0xffffu) == id) return at;
    at = (h >> 20) & 0xffcu;
  }
  return 0;
}

inline LinkRestPlaces linkRestPlaces(const Hw &hw, uint32_t rootExp, uint32_t endpointExp)
{
  LinkRestPlaces p;
  p.exp[0] = rootExp;
  p.exp[1] = endpointExp;
  p.l1ss[0] = linkRestExtCap(hw, kWinDbi, kExtCapL1ss);
  p.l1ss[1] = linkRestExtCap(hw, kWinCfg, kExtCapL1ss);
  p.ltr = linkRestExtCap(hw, kWinCfg, kExtCapLtr);
  return p;
}

// Sets the deepest of `level` and what both ends can do; the level in force afterwards. The link is up and the firmware runs (its
// loader does not stand a sleeping link: ath12k disables ASPM until the firmware is ready as well).
inline unsigned linkRest(const Hw &hw, const LinkRestPlaces &p, unsigned level)
{
  using namespace detail;
  const unsigned win[2] = {kWinDbi, kWinCfg};
  if (!p.exp[0] || !p.exp[1]) return kLinkAwake;
  const auto field = [&](unsigned end, uint32_t off, uint32_t bits, uint32_t value, const char *what) {
    wr(hw, win[end], off, (rd(hw, win[end], off) & ~bits) | value, what);
  };
  // Link status shares the word and is cleared by writing ones: zeros go there.
  const auto aspm = [&](unsigned end, uint32_t value) {
    const uint32_t off = p.exp[end] + kExpLinkCtlSta;
    wr(hw, win[end], off, (rd(hw, win[end], off) & 0xffffu & ~kExpLinkCtlAspm) | value, "ASPM control");
  };
  const auto both = [&](const uint32_t (&base)[2], uint32_t off) { return rd(hw, kWinDbi, base[0] + off) & rd(hw, kWinCfg, base[1] + off); };

  aspm(1, 0);
  aspm(0, 0);
  for (unsigned end = 2; end--;)
    if (p.l1ss[end]) field(end, p.l1ss[end] + kL1ssCtl1, kL1ssCtl1Enables, 0, "L1 substates off");

  if (level == kLinkAwake || !(both(p.exp, kExpLinkCap) & kExpLinkCapL1)) return kLinkAwake;
  if (level >= kLinkL12 && p.l1ss[0] && p.l1ss[1] && p.ltr && (both(p.l1ss, kL1ssCap) & kL1ssCapNeeded) == kL1ssCapNeeded &&
      (both(p.exp, kExpDevCtl2) & kExpDevCtl2Ltr)) {
    const uint32_t cap[2] = {rd(hw, kWinDbi, p.l1ss[0] + kL1ssCap), rd(hw, kWinCfg, p.l1ss[1] + kL1ssCap)};
    uint32_t restore = 0, powerOn = kL12DefaultPowerOnUs;
    for (const uint32_t c : cap) {
      if (l1ssRestoreUs(c) > restore) restore = l1ssRestoreUs(c);
      if (l1ssPowerOnUs(c) > powerOn) powerOn = l1ssPowerOnUs(c);
    }
    const uint64_t sum = 1000ull * (2 + 4 + restore + powerOn);
    const uint32_t threshold = l1ssThresholdField(sum > kL12LeastWaitNs ? sum : kL12LeastWaitNs);
    wr(hw, kWinCfg, p.ltr + kLtrMaxLatency, kLtrMax3ms << 16 | kLtrMax3ms, "LTR maximum latencies");
    for (unsigned end = 0; end < 2; ++end) {
      field(end, p.l1ss[end] + kL1ssCtl2, kL1ssCtl2PowerOn, l1ssPowerOnField(powerOn), "L1.2 power-on time");
      field(end, p.l1ss[end] + kL1ssCtl1, kL1ssCtl1Threshold, threshold, "L1.2 threshold");
    }
    field(0, p.l1ss[0] + kL1ssCtl1, kL1ssCtl1Restore, restore << 8, "common mode restore time");   // the port's alone
    for (unsigned end = 0; end < 2; ++end) field(end, p.l1ss[end] + kL1ssCtl1, kL1ssCtl1Enables, kL1ssCtl1Enables, "L1 substates on");
    level = kLinkL12;
  } else {
    level = kLinkL1;
  }
  aspm(0, kExpLinkCtlL1);
  aspm(1, kExpLinkCtlL1);
  return level;
}

}  // namespace sm8750wifi

#endif
