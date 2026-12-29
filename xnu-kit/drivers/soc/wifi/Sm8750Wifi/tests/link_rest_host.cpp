// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of the radio's resting PCIe link (WifiLinkRest.h): two configuration spaces with this tablet's values (read on
// 2026-12-28) that object to what the PCI Express specification forbids, and the words Android has there as the expected result.
#include <cstdio>
#include <map>
#include "WifiLinkRest.h"

using namespace sm8750wifi;

static int failures;
#define CHECK(x)                                                            \
  do {                                                                      \
    if (!(x)) {                                                             \
      ++failures;                                                           \
      std::printf("link_rest_host: FAILED %s (line %d)\n", #x, __LINE__);   \
    }                                                                       \
  } while (0)

// [0] the root port: PCI Express capability at 0x70, L1 substates at 0x1b0. [1] the radio: 0x70, LTR at 0x1f4, substates at 0x1fc.
struct Link {
  std::map<uint32_t, uint32_t> word[2];
  LinkRestPlaces at;
  Hw hw;
  Link()
  {
    word[0] = {{0x100, 0x14810001}, {0x148, 0x1b01000b}, {0x1b0, 0x0001001e},
               {0x7c, 0x0079ec24}, {0x80, 0xf0130048}, {0x98, 0x400}, {0x1b4, 0x461f}, {0x1b8, 0x4600}, {0x1bc, 0x28}};
    word[1] = {{0x100, 0x1f410001}, {0x1f4, 0x1fc10018}, {0x1fc, 0x0001001e},
               {0x7c, 0x00434c23}, {0x80, 0x10130040}, {0x98, 0x400}, {0x200, 0x461f}, {0x204, 0}, {0x208, 0x28}, {0x1f8, 0}};
    hw.ctx = this;
    hw.read = [](void *c, unsigned win, uint32_t off) { return static_cast<Link *>(c)->read(win == kWinDbi ? 0 : 1, off); };
    hw.write = [](void *c, unsigned win, uint32_t off, uint32_t v, const char *) { static_cast<Link *>(c)->write(win == kWinDbi ? 0 : 1, off, v); };
    at = linkRestPlaces(hw, 0x70, 0x70);
  }
  bool l1(unsigned end) { return word[end][0x80] & 2u; }
  uint32_t substates(unsigned end) { return word[end][end ? 0x204 : 0x1b8] & 15u; }
  uint32_t read(unsigned end, uint32_t off)
  {
    CHECK(word[end].count(off));
    return word[end][off];
  }
  void write(unsigned end, uint32_t off, uint32_t value)
  {
    const uint32_t ctl1 = end ? 0x204 : 0x1b8, ctl2 = ctl1 + 4;
    CHECK(word[end].count(off));
    if (off == 0x80) {
      CHECK(!(value >> 16));                                     // link status bits written back would be cleared
      CHECK((value & 0x48u) == (word[end][0x80] & 0x48u));       // common clock and the read completion boundary stay
      if (end == 1 && (value & 2u)) CHECK(l1(0));                // enabled at the port first
      if (end == 0 && !(value & 3u)) CHECK(!l1(1));              // disabled at the radio first
      value |= word[end][0x80] & 0xffff0000u;
    }
    if (off == ctl1 || off == ctl2) CHECK(!l1(0) && !l1(1));     // the substates change only while ASPM L1 is off
    if (off == ctl2) CHECK(!substates(0) && !substates(1));      // T_POWER_ON only while L1.2 is off at both ends
    word[end][off] = value;
  }
};

int main()
{
  CHECK(l1ssThresholdField(86000) == (84u << 16 | 2u << 29));
  CHECK(l1ssThresholdField(1023) == 1023u << 16 && l1ssThresholdField(1024) == (32u << 16 | 1u << 29));
  CHECK(l1ssPowerOnField(10) == 0x28 && l1ssPowerOnField(63) == (7u << 3 | 1u) && l1ssPowerOnField(9999) == (31u << 3 | 2u));
  for (uint32_t us = 1; us <= 3100; ++us) CHECK(l1ssPowerOnUs(l1ssPowerOnField(us) >> 3 << 19 | (l1ssPowerOnField(us) & 3u) << 16) >= us);

  Link s;
  CHECK(s.at.l1ss[0] == 0x1b0 && s.at.l1ss[1] == 0x1fc && s.at.ltr == 0x1f4);
  CHECK(linkRest(s.hw, s.at, kLinkL12) == kLinkL12 && s.l1(0) && s.l1(1));
  CHECK(s.word[0][0x1b8] == 0x40df460fu && s.word[1][0x204] == 0x40df000fu);     // word for word Android's
  CHECK(s.word[0][0x1bc] == 0x28 && s.word[1][0x208] == 0x28 && s.word[1][0x1f8] == 0x10031003u);
  CHECK(linkRest(s.hw, s.at, kLinkL12) == kLinkL12);                             // once more, from there
  CHECK(linkRest(s.hw, s.at, kLinkL1) == kLinkL1 && s.l1(1) && !s.substates(0) && !s.substates(1));
  CHECK(linkRest(s.hw, s.at, kLinkAwake) == kLinkAwake && !s.l1(0) && !s.l1(1));

  { Link t; t.word[1][0x98] = 0; CHECK(linkRest(t.hw, t.at, kLinkL12) == kLinkL1 && !t.substates(1)); }                 // LTR off
  { Link t; t.word[1][0x200] = 0x460f; CHECK(linkRest(t.hw, t.at, kLinkL12) == kLinkL1); }                             // no substates
  { Link t; t.word[1][0x7c] = 0x00434423; CHECK(linkRest(t.hw, t.at, kLinkL12) == kLinkAwake && !t.l1(0) && !t.l1(1)); } // no L1
  { Link t; t.at.l1ss[1] = 0; CHECK(linkRest(t.hw, t.at, kLinkL12) == kLinkL1); }
  {
    Link t;                                                      // an end that names 200 us: 2 + 4 + 70 + 200 is above Android's threshold
    t.word[1][0x200] |= 20u << 19 | 1u << 16;
    CHECK(linkRest(t.hw, t.at, kLinkL12) == kLinkL12 && (t.word[0][0x1b8] & kL1ssCtl1Threshold) == l1ssThresholdField(276000));
  }
  if (!failures) std::printf("link_rest_host: OK\n");
  return failures != 0;
}
