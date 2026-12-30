// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "DpHw.h"
#include "DpLinkTrain.h"

namespace sm8750dp::baldur {

// Exact 16-bit MND RCG programming parameters for DISP_CC_MDSS_DPTX0_PIXEL0_CLK_SRC (0x8218).
struct Pixel0Mnd {
  bool valid = false;
  uint16_t m = 0, n = 0;
  uint32_t regM = 0, regN = 0, regD = 0;
  uint32_t actualKhz = 0;
  uint32_t mvid = 0, nvid = 0;
};

// Exact Qualcomm Transfer Unit register values matching Linux drm/msm/dp/dp_ctrl.c (_dp_ctrl_calc_tu).
struct DpTuRegs {
  bool valid = false;
  uint8_t tuSizeMinus1 = 63;
  uint8_t validBoundary = 0;
  uint8_t validLowerBoundary = 0;
  uint8_t upperBoundaryCount = 0;
  uint8_t lowerBoundaryCount = 0;
  uint16_t delayStartLink = 0;
  bool boundaryModerationEn = false;

  uint32_t regValidBoundary() const { return uint32_t(validBoundary) | (uint32_t(delayStartLink) << 16); }
  uint32_t regTu() const { return uint32_t(tuSizeMinus1); }
  uint32_t regValidBoundary2() const
  {
    return (boundaryModerationEn ? 1u : 0u) | (uint32_t(validLowerBoundary & 0x7fu) << 1) |
           (uint32_t(upperBoundaryCount & 0xfu) << 16) | (uint32_t(lowerBoundaryCount & 0xfu) << 20);
  }
};

// Exact 32.32 fixed-point arithmetic (matching Linux drm_fixp_* without libgcc __divti3 calls in XNU).
namespace fixp {
inline uint64_t u128DivU64(uint64_t hi, uint64_t lo, uint64_t den)
{
  if (!den) return 0;
  if (!hi) return lo / den;
  uint64_t rem = hi % den;
  uint64_t q = 0;
  for (int i = 63; i >= 0; --i) {
    const uint64_t carry = rem >> 63;
    rem = (rem << 1) | ((lo >> i) & 1ULL);
    if (carry || rem >= den) {
      rem -= den;
      q |= (1ULL << i);
    }
  }
  return q;
}

inline int64_t fromFrac(int64_t a, int64_t b)
{
  if (!b) return 0;
  const bool neg = (a < 0) != (b < 0);
  const uint64_t ua = a < 0 ? uint64_t(-a) : uint64_t(a);
  const uint64_t ub = b < 0 ? uint64_t(-b) : uint64_t(b);
  const uint64_t q = u128DivU64(ua >> 32, ua << 32, ub);
  return neg ? -int64_t(q) : int64_t(q);
}

inline int64_t mul(int64_t a, int64_t b)
{
  const bool neg = (a < 0) != (b < 0);
  const uint64_t ua = a < 0 ? uint64_t(-a) : uint64_t(a);
  const uint64_t ub = b < 0 ? uint64_t(-b) : uint64_t(b);
  const unsigned __int128 prod = (unsigned __int128)(ua) * (unsigned __int128)(ub);
  const uint64_t res = uint64_t(prod >> 32);
  return neg ? -int64_t(res) : int64_t(res);
}

inline int64_t div(int64_t a, int64_t b)
{
  if (!b) return 0;
  const bool neg = (a < 0) != (b < 0);
  const uint64_t ua = a < 0 ? uint64_t(-a) : uint64_t(a);
  const uint64_t ub = b < 0 ? uint64_t(-b) : uint64_t(b);
  const uint64_t q = u128DivU64(ua >> 32, ua << 32, ub);
  return neg ? -int64_t(q) : int64_t(q);
}

inline int64_t toInt(int64_t fp) { return fp >= 0 ? (fp >> 32) : -((-fp) >> 32); }

inline int64_t toIntCeil(int64_t fp)
{
  if (fp <= 0) return toInt(fp);
  const uint64_t u = uint64_t(fp);
  return int64_t((u >> 32) + ((u & 0xffffffffULL) ? 1ULL : 0ULL));
}
}  // namespace fixp

// Port of Linux drm/msm/dp/dp_ctrl.c _dp_ctrl_calc_tu() for RGB SST.
inline DpTuRegs computeQualcommDpTu(const DpTiming &timing, DpLink link, unsigned bpp = kDpRgb8BitsPerPixel)
{
  DpTuRegs out{};
  if (!timing.pixelKhz || !timing.hActive || timing.hBlank <= 4 || !validDpLink(link) ||
      (bpp != kDpRgb8BitsPerPixel && bpp != kDpRgb10BitsPerPixel)) return out;

  const int nlanes = int(link.lanes);
  const int64_t lclkFp = fixp::fromFrac(int64_t(link.rateKhz), 1000);
  const int64_t pclkFp = fixp::fromFrac(int64_t(timing.pixelKhz), 1000);
  const int64_t lwidthFp = fixp::fromFrac(int64_t(timing.hActive), 1);
  const int64_t bppOver8Fp = fixp::fromFrac(bpp, 8);
  const int64_t eightOverBppFp = fixp::fromFrac(8, bpp);
  const int64_t lclkOverPclkFp = fixp::div(lclkFp, pclkFp);
  const unsigned blankAfterMargin = timing.hBlank - 4u;
  const unsigned availablePixels = blankAfterMargin < timing.hActive ? blankAfterMargin : timing.hActive;
  constexpr int maxDelay = 1023;
  const auto delayFits = [&](int delay) {
    return delay >= 0 && delay <= maxDelay &&
           uint64_t(delay) * timing.pixelKhz <= uint64_t(availablePixels) * link.rateKhz;
  };
  const auto pixelsToLinkClocks = [&](uint64_t pixels) {
    // Delays beyond the register range are already invalid. Keep the
    // multiplication wide so very low pixel clocks cannot wrap into range.
    const unsigned __int128 clocks = static_cast<unsigned __int128>(pixels) * uint64_t(lclkOverPclkFp);
    if (clocks > (uint64_t(maxDelay) << 32)) return maxDelay + 1;
    return int(fixp::toIntCeil(int64_t(clocks)));
  };

  int64_t ratioFp = fixp::div(fixp::div(fixp::mul(pclkFp, bppOver8Fp), fixp::fromFrac(nlanes, 1)), lclkFp);
  const int64_t origRatioFp = ratioFp;
  if (ratioFp <= 0 || ratioFp > fixp::fromFrac(1, 1)) return out;

  const int64_t ratioInt = fixp::toInt(ratioFp);
  if ((timing.hActive % link.lanes) != 0 && !ratioInt) {
    ratioFp = fixp::mul(ratioFp, fixp::fromFrac(1001, 1000));
    if (fixp::toInt(ratioFp) >= 1) ratioFp = fixp::fromFrac(1, 1);
  }

  // Legacy TU size selection (32..64) minimizing ceiling error.
  int64_t bestLegacyErr = fixp::fromFrac(1000, 1);
  int tuDesired = 64;
  for (int ts = 32; ts <= 64; ++ts) {
    const int64_t t2 = fixp::mul(ratioFp, fixp::fromFrac(ts, 1));
    const int64_t nErr = fixp::fromFrac(fixp::toIntCeil(t2), 1) - t2;
    if (nErr < bestLegacyErr) {
      bestLegacyErr = nErr;
      tuDesired = ts;
    }
  }

  int validBoundary = int(fixp::toIntCeil(fixp::mul(ratioFp, fixp::fromFrac(tuDesired, 1))));
  if (validBoundary <= 0 || validBoundary > tuDesired) return out;

  const int64_t nTusFp = fixp::div(fixp::mul(lwidthFp, bppOver8Fp), fixp::fromFrac(validBoundary, 1));
  int nTus = int(fixp::toInt(nTusFp));
  if ((uint64_t(nTusFp) & 0xffffffffULL) > 0xfffff000ULL) ++nTus;
  const bool evenLegacy = (nTus % nlanes) == 0;

  const int64_t extraBytesFp =
      fixp::mul(fixp::fromFrac(nTus + 1, 1),
                fixp::fromFrac(validBoundary, 1) - fixp::mul(origRatioFp, fixp::fromFrac(tuDesired, 1)));
  const int64_t extraBytes = fixp::toInt(extraBytesFp) ? fixp::toIntCeil(extraBytesFp) : 0;
  const int64_t extraPclkFp = fixp::mul(fixp::fromFrac(extraBytes, 1), eightOverBppFp);
  const int64_t extraPclk = (extraBytes && extraPclkFp) ? fixp::toIntCeil(extraPclkFp) : fixp::toInt(extraPclkFp);
  const int extraLclk = pixelsToLinkClocks(extraPclk);
  const int extraBufMargin = pixelsToLinkClocks(4);
  int delayStart = extraLclk + (tuDesired - validBoundary) + extraBufMargin;
  const bool legacyValid = delayFits(delayStart);

  const int64_t ratioByTuFp = fixp::mul(ratioFp, fixp::fromFrac(tuDesired, 1));
  int64_t diffAbsFp = fixp::fromFrac(validBoundary, 1) - ratioByTuFp;
  if (diffAbsFp < 0) diffAbsFp = -diffAbsFp;
  if (!fixp::toInt(diffAbsFp) && diffAbsFp <= 0xffffLL) diffAbsFp = 0;

  bool bmEn = false;
  int upperCnt = 0, lowerCnt = 0;
  bool evenBf = false;
  const int nSymbols = int(fixp::toIntCeil(fixp::mul(lwidthFp, bppOver8Fp)));

  // Brute-force boundary moderation search matching Linux DP_BRUTE_FORCE == 1.
  if (diffAbsFp != 0 || !legacyValid) {
    for (int extraDelay = 4; extraDelay >= 1 && !bmEn; --extraDelay) {
      const int eb = pixelsToLinkClocks(extraDelay);
      int64_t bestErr = fixp::fromFrac(1000, 1);
      for (int ts = 32; ts <= 64; ++ts) {
        const int64_t rByTsFp = fixp::mul(ratioFp, fixp::fromFrac(ts, 1));
        const int64_t origRByTsFp = fixp::mul(origRatioFp, fixp::fromFrac(ts, 1));
        const int nvb = int(fixp::toIntCeil(rByTsFp));
        if (nvb <= 1 || nvb > ts) continue;
        for (int u = 1; u <= 15; ++u) {
          for (int l = 1; l <= 15; ++l) {
            const int64_t avgFp = fixp::fromFrac(int64_t(u * nvb + l * (nvb - 1)), int64_t(u + l));
            const int64_t nErrFp = avgFp - rByTsFp;
            if (nErrFp < 0) continue;

            const int64_t ntFp = fixp::div(fixp::mul(lwidthFp, bppOver8Fp), avgFp);
            int nt = int(fixp::toInt(ntFp));
            if ((uint64_t(ntFp) & 0xffffffffULL) > 0xfffff000ULL) ++nt;
            const int ntPerLane = nt / nlanes;
            if (ntPerLane <= 0) continue;

            const int64_t remSymPlFp =
                fixp::div(fixp::fromFrac(nSymbols, 1) - fixp::mul(fixp::fromFrac(nt, 1), avgFp),
                          fixp::fromFrac(nlanes, 1));
            const int paired = ntPerLane / (u + l);
            const int remT = ntPerLane - paired * (u + l);
            const int remU = remT > u ? u : remT;
            const int remL = remT > u ? (remT - u) : 0;
            const int64_t totValidFp =
                fixp::fromFrac(int64_t(paired * (u * nvb + l * (nvb - 1)) + remU * nvb + remL * (nvb - 1)), 1);
            int64_t effValidFp = 0;
            if (remSymPlFp != 0) {
              const int64_t lastPartialFp = fixp::div(remSymPlFp, fixp::fromFrac(ts, 1));
              effValidFp = fixp::div(totValidFp + remSymPlFp, fixp::fromFrac(ntPerLane, 1) + lastPartialFp);
            } else {
              effValidFp = fixp::div(totValidFp, fixp::fromFrac(ntPerLane, 1));
            }
            const int64_t nnErrFp = effValidFp - rByTsFp;
            if (nnErrFp < 0) continue;

            const int ntIncl = int(fixp::toIntCeil(ntFp));
            const int64_t t1Fp = fixp::mul(fixp::fromFrac(ntIncl, 1), avgFp - origRByTsFp);
            const int64_t t1 = t1Fp > 0 ? fixp::toIntCeil(t1Fp) : 0;
            const int64_t t2Fp = fixp::mul(fixp::fromFrac(u * nlanes, 1), fixp::fromFrac(nvb, 1) - origRByTsFp);
            const int64_t t2 = t2Fp > 0 ? fixp::toIntCeil(t2Fp) : 0;
            const int64_t epFp = fixp::mul(fixp::fromFrac(t1 + t2, 1), eightOverBppFp);
            const int64_t ep = epFp > 0 ? fixp::toIntCeil(epFp) : 0;
            const int el = pixelsToLinkClocks(ep);
            const int dsTmp = el + (ts - nvb + 1) + eb;
            const bool even = (nt % nlanes) == 0;
            const bool lanePreferred = even || (!evenBf && !evenLegacy);
            if (lanePreferred && (nnErrFp < bestErr || (even && !evenBf)) &&
                (nnErrFp < diffAbsFp || !legacyValid) && delayFits(dsTmp)) {
              bestErr = nnErrFp;
              bmEn = true;
              tuDesired = ts;
              validBoundary = nvb;
              upperCnt = u;
              lowerCnt = l;
              delayStart = dsTmp;
              evenBf = even;
            }
          }
        }
      }
    }
  }

  if (!delayFits(delayStart)) return out;
  out.valid = true;
  out.tuSizeMinus1 = uint8_t(tuDesired - 1);
  out.validBoundary = uint8_t(validBoundary);
  out.validLowerBoundary = bmEn ? uint8_t(validBoundary - 1) : 0u;
  out.upperBoundaryCount = bmEn ? uint8_t(upperCnt) : 0u;
  out.lowerBoundaryCount = bmEn ? uint8_t(lowerCnt) : 0u;
  out.delayStartLink = uint16_t(delayStart);
  out.boundaryModerationEn = bmEn;
  return out;
}

// Continued-fraction best rational approximation num/den ~= target/parent with num,den <= maxDen.
inline void bestRational16(uint64_t target, uint64_t parent, uint32_t maxDen, uint32_t &outNum, uint32_t &outDen)
{
  outNum = 0;
  outDen = 1;
  if (!target || !parent || !maxDen) return;
  if (target >= parent) {
    outNum = 1;
    outDen = 1;
    return;
  }
  uint64_t n0 = 0, d0 = 1, n1 = 1, d1 = 0;
  uint64_t x = target, y = parent;
  while (y) {
    const uint64_t a = x / y;
    const uint64_t n2 = a * n1 + n0;
    const uint64_t d2 = a * d1 + d0;
    if (n2 > maxDen || d2 > maxDen) {
      uint64_t k = maxDen;
      if (n1) {
        const uint64_t kn = (maxDen - n0) / n1;
        if (kn < k) k = kn;
      }
      if (d1) {
        const uint64_t kd = (maxDen - d0) / d1;
        if (kd < k) k = kd;
      }
      if (k) {
        const uint64_t semiN = k * n1 + n0;
        const uint64_t semiD = k * d1 + d0;
        const uint64_t err1 = (n1 * parent > target * d1) ? (n1 * parent - target * d1) : (target * d1 - n1 * parent);
        const uint64_t err2 = (semiN * parent > target * semiD) ? (semiN * parent - target * semiD)
                                                                : (target * semiD - semiN * parent);
        if (err2 * d1 < err1 * semiD) {
          outNum = uint32_t(semiN);
          outDen = uint32_t(semiD);
          return;
        }
      }
      break;
    }
    n0 = n1;
    d0 = d1;
    n1 = n2;
    d1 = d2;
    const uint64_t rem = x - a * y;
    x = y;
    y = rem;
  }
  outNum = uint32_t(n1);
  outDen = uint32_t(d1 ? d1 : 1);
}

// Compute DISPCC PIXEL0 16-bit MND registers and DP MSA MVID/NVID (matching msm_dp_ctrl_config_msa).
inline Pixel0Mnd computePixel0Mnd(uint32_t linkRateKhz, uint32_t modePixelKhz, bool wideBus)
{
  Pixel0Mnd out{};
  constexpr uint32_t maxPixel0Khz = 675000; // Linux MSM_DP_MAX_PIXEL_CLK_KHZ
  const uint32_t pixelsPerClock = wideBus ? 2 : 1;
  if (!modePixelKhz || modePixelKhz > maxPixel0Khz * pixelsPerClock) return out;

  uint32_t vcoDivisor = 0;
  switch (linkRateKhz) {
    case kDpRbrKhz: vcoDivisor = 2; break;
    case kDpHbrKhz: vcoDivisor = 2; break;
    case kDpHbr2Khz: vcoDivisor = 4; break;
    case kDpHbr3Khz: vcoDivisor = 6; break;
    default: return out;
  }
  const uint32_t parentKhz = uint32_t((uint64_t(linkRateKhz) * 10u) / vcoDivisor);
  const uint64_t parentPixelKhz = uint64_t(parentKhz) * pixelsPerClock;
  if (modePixelKhz > parentPixelKhz) return out;

  // Preserve the half-kHz target when a wide-bus EDID has an odd clock.
  uint32_t pNum = 0, pDen = 1;
  bestRational16(modePixelKhz, parentPixelKhz, 0xffffu, pNum, pDen);
  if (!pNum || !pDen || uint64_t(parentKhz) * pNum > uint64_t(maxPixel0Khz) * pDen) return out;

  out.m = uint16_t(pNum);
  out.n = uint16_t(pDen);
  out.regM = uint32_t(pNum) & 0xffffu;
  out.regN = uint32_t(~(pDen - pNum)) & 0xffffu;
  out.regD = uint32_t(~pDen) & 0xffffu;
  out.actualKhz = uint32_t((uint64_t(parentKhz) * pNum) / pDen);

  // Derive DP MSA MVID / NVID directly from the actual DISPCC PIXEL0 MND fraction (pNum/pDen) so
  // MVID/NVID matches the live hardware pixel clock / link clock ratio with 0 ppm quantization drift.
  uint32_t mNum = pNum;
  uint32_t mDen = pDen;
  if (wideBus) {
    if ((mDen & 1u) == 0u) mDen >>= 1;
    else mNum *= 2u;
  }
  uint32_t mvid = mNum * 5u;
  uint32_t nvid = mDen;
  if (nvid < kDpNvid) {
    const uint32_t mult = kDpNvid / nvid;
    mvid *= mult;
    nvid *= mult;
  }
  if (linkRateKhz == kDpHbr2Khz) nvid *= 2u;
  if (linkRateKhz == kDpHbr3Khz) nvid *= 3u;
  out.mvid = mvid;
  out.nvid = nvid;
  out.valid = true;
  return out;
}

enum class DpStreamFailure : uint8_t { None, TimingOrBandwidth, PixelClock, Mixer, TransferUnit };

struct DpStreamParameters {
  DpMsaTu msa{};
  DpTuRegs tu{};
  Pixel0Mnd mnd{};
  bool wideBus = false, dualLm = false;
  DpStreamFailure failure = DpStreamFailure::None;
};

inline bool computeDpStream(const DpTiming &timing, DpLink link, DpPixelFormat format, bool useTpg,
                            uint32_t mdpClkKhz, DpStreamParameters &out, const DpTuRegs *cachedTu = nullptr)
{
  out = {};
  if ((useTpg && format != DpPixelFormat::Rgb8) || !computeDpMsaTu(timing, link, out.msa, format)) {
    out.failure = DpStreamFailure::TimingOrBandwidth;
    return false;
  }

  const unsigned backPorch = timing.hBlank - timing.hSyncOffset - timing.hSyncWidth;
  out.wideBus = !useTpg && !((timing.hActive | timing.hSyncOffset | timing.hSyncWidth | backPorch) & 1u);
  out.mnd = computePixel0Mnd(link.rateKhz, timing.pixelKhz, out.wideBus);
  if (!out.mnd.valid) {
    out.failure = DpStreamFailure::PixelClock;
    return false;
  }

  if (!useTpg) {
    const uint64_t singleLmLimit = mdpClkKhz ? uint64_t(mdpClkKhz) * 9u / 10u : 450000u;
    out.dualLm = timing.hActive > kDpuMaxSingleLmWidth || timing.pixelKhz > singleLmLimit;
    if (out.dualLm && ((timing.hActive & 1u) || timing.hActive / 2u > kDpuMaxSingleLmWidth)) {
      out.failure = DpStreamFailure::Mixer;
      return false;
    }
  }

  out.tu = cachedTu ? *cachedTu : computeQualcommDpTu(timing, link, dpPixelFormatInfo(format).bpp);
  if (!out.tu.valid) {
    out.failure = DpStreamFailure::TransferUnit;
    return false;
  }
  return true;
}

} // namespace sm8750dp::baldur
