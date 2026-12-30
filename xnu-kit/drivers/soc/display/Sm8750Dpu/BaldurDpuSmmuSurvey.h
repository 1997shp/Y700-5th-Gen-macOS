// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace sm8750dpu {

constexpr uint64_t kSmmu = 0x15000000, kSmmuBytes = 0x100000;   // apps SMMU (qcom,sm8750-smmu-500), 1 MiB
// The DPU's SMMU streams: DT iommus = <&apps_smmu 0x800 0x2> (so 0x800 and 0x802); the stock overlay adds 0x801 (secure bank).
constexpr uint16_t kStreamDpu = 0x800, kStreamDpuMask = 0x2, kStreamDpuSecure = 0x801;

// --------------------------------------------------------------------------------------------------- apps SMMU, read only
// ARM SMMUv2 registers and fields as in Linux drivers/iommu/arm/arm-smmu/arm-smmu.h.
// Level 1 reads the global pages. Level 2 also reads translating context banks.
struct SmmuBank {
  uint32_t cbar = 0, cba2r = 0, sctlr = 0, tcr2 = 0, ttbr0lo = 0, ttbr0hi = 0, tcr = 0, mair0 = 0, mair1 = 0, fsr = 0;
  bool read = false;
};
struct SmmuEntry {
  unsigned group = 0;
  uint32_t smr = 0, s2cr = 0;
  SmmuBank bank;
};
struct SmmuSurvey {
  uint32_t scr0 = 0, idr0 = 0, idr1 = 0, idr2 = 0, groups = 0, banks = 0, pages = 0;
  const char *error = nullptr;
  SmmuEntry found[6];
  uint32_t otherStreams[4] = {};
  unsigned count = 0, more = 0;
  unsigned loads = 0;

  bool exclusiveDisplayBank(unsigned bank) const
  {
    return !error && !more && bank < banks && !(otherStreams[bank / 32] & (1u << (bank % 32)));
  }
};
inline bool smrCovers(uint32_t smr, uint16_t sid)
{
  const uint32_t mask = (smr >> 16) & 0x7fffu;
  return ((smr ^ sid) & 0x7fffu & ~mask) == 0;
}
template <class Read>
SmmuSurvey surveySmmuChecked(unsigned level, Read rd)   // rd(offset from kSmmu, output)
{
  SmmuSurvey r;
  auto ld = [&](uint32_t off, uint32_t &word) {
    ++r.loads;
    if (rd(off, word)) return true;
    r.error = "a required SMMU register could not be read";
    return false;
  };
  if (!ld(0x0, r.scr0) || !ld(0x20, r.idr0) || !ld(0x24, r.idr1) || !ld(0x28, r.idr2)) return r;
  r.groups = r.idr0 & 0xffu;
  r.banks = r.idr1 & 0xffu;
  r.pages = 1u << (((r.idr1 >> 28) & 7u) + 1);
  // The Qualcomm bank aperture only implements the first 128 stream groups.
  constexpr uint32_t kClientPd = 1u << 0, kExidEnable = 1u << 3;
  if ((r.scr0 & (kClientPd | kExidEnable)) || (r.idr1 >> 31) ||
      !r.groups || r.groups > 128 || !r.banks || r.banks > 128 || r.pages > 128 ||
      uint64_t(r.pages + r.banks) * 4096 > kSmmuBytes) {
    r.error = "unsupported SMMU stream mode or geometry";
    return r;
  }
  for (unsigned i = 0; i < r.groups; ++i) {
    uint32_t smr = 0;
    if (!ld(0x800 + 4 * i, smr)) return r;
    if (!(smr & 0x80000000u)) continue;
    bool hit = false;
    for (uint16_t sid = kStreamDpu; sid <= kStreamDpu + 3; ++sid) hit |= smrCovers(smr, sid);
    uint32_t s2cr = 0;
    if (!ld(0xc00 + 4 * i, s2cr)) return r;
    const unsigned type = (s2cr >> 16) & 3u, bank = s2cr & 0xffu, mask = (smr >> 16) & 0x7fffu;
    if (type == 0 && bank < r.banks && (!hit || (mask & ~kStreamDpuMask) || (smr & 1u)))
      r.otherStreams[bank / 32] |= 1u << (bank % 32);
    if (!hit) continue;
    if (r.count >= sizeof r.found / sizeof r.found[0]) {
      ++r.more;
      continue;
    }
    SmmuEntry &e = r.found[r.count++];
    e.group = i;
    e.smr = smr;
    e.s2cr = s2cr;
    if (type != 0 || bank >= r.banks) continue;
    if (!ld(0x1000 + 4 * bank, e.bank.cbar) || !ld(0x1800 + 4 * bank, e.bank.cba2r)) return r;
    if (level < 2) continue;
    const uint32_t cb = (r.pages + bank) * 4096;
    if (!ld(cb + 0x00, e.bank.sctlr) || !ld(cb + 0x10, e.bank.tcr2) ||
        !ld(cb + 0x20, e.bank.ttbr0lo) || !ld(cb + 0x24, e.bank.ttbr0hi) ||
        !ld(cb + 0x30, e.bank.tcr) || !ld(cb + 0x38, e.bank.mair0) ||
        !ld(cb + 0x3c, e.bank.mair1) || !ld(cb + 0x58, e.bank.fsr)) return r;
    e.bank.read = true;
  }
  return r;
}

template <class Read>
SmmuSurvey surveySmmu(unsigned level, Read rd)
{
  return surveySmmuChecked(level, [&](uint32_t off, uint32_t &word) {
    word = rd(off);
    return true;
  });
}

inline const SmmuEntry *uniqueSmmuRoute(const SmmuSurvey &s, uint16_t sid)
{
  if (s.error || s.more) return nullptr;
  const SmmuEntry *match = nullptr;
  for (unsigned i = 0; i < s.count; ++i) {
    if (!smrCovers(s.found[i].smr, sid)) continue;
    if (match) return nullptr;
    match = &s.found[i];
  }
  return match;
}

inline bool sameSmmuEntry(const SmmuEntry &a, const SmmuEntry &b)
{
  const auto &x = a.bank, &y = b.bank;
  return a.group == b.group && a.smr == b.smr && a.s2cr == b.s2cr && x.read == y.read &&
         x.cbar == y.cbar && x.cba2r == y.cba2r && x.sctlr == y.sctlr && x.tcr2 == y.tcr2 &&
         x.ttbr0lo == y.ttbr0lo && x.ttbr0hi == y.ttbr0hi && x.tcr == y.tcr && x.mair0 == y.mair0 && x.mair1 == y.mair1;
}

inline bool sameSmmuSurvey(const SmmuSurvey &a, const SmmuSurvey &b)
{
  if (a.error || b.error || a.more || b.more || a.scr0 != b.scr0 || a.idr0 != b.idr0 ||
      a.idr1 != b.idr1 || a.idr2 != b.idr2 || a.count != b.count) return false;
  for (unsigned i = 0; i < 4; ++i)
    if (a.otherStreams[i] != b.otherStreams[i]) return false;
  for (unsigned i = 0; i < a.count; ++i)
    if (!sameSmmuEntry(a.found[i], b.found[i])) return false;
  return true;
}

}  // namespace sm8750dpu
