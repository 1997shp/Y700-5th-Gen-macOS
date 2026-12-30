// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// D6 timings for the IOAV/WindowServer publisher. No allocation or I/O.
#pragma once
#include "DpStream.h"

namespace sm8750dp {

enum class DpRgb10Fallback : uint8_t { None, Disabled, SinkDepth, Topology, Bandwidth, TransferUnit };

struct DpStreamPolicy {
  bool allowRgb10 = false;
  bool useTpg = false;
  uint32_t mdpClkKhz = 0;
  uint32_t maxWidth = 0;
  bool rgb10Topology = true;
};

struct DpExternalAxis {
  uint16_t total, active, syncWidth, backPorch, frontPorch;
  bool positiveSync;
  constexpr bool operator==(const DpExternalAxis &) const = default;
};

struct DpExternalTiming {
  DpExternalAxis horizontal, vertical;
  uint32_t pixelHz, refresh16_16;
  uint8_t formatMask = 0;
  DpPixelFormat preferredFormat = DpPixelFormat::Rgb8;
  DpRgb10Fallback rgb10Fallback = DpRgb10Fallback::Disabled;
  // Stored with the timing for this table's trained link. Link changes build a
  // new table. PIXEL0 and mixer admission still run at mode application time.
  DpLink trainedLink{};
  baldur::DpTuRegs tu[2]{};

  constexpr bool operator==(const DpExternalTiming &other) const
  {
    return horizontal == other.horizontal && vertical == other.vertical && pixelHz == other.pixelHz;
  }
};

struct DpExternalModes {
  static constexpr size_t kMaxModes = 16;
  static constexpr uint32_t kFirstTimingId = 1000;
  size_t count = 0;
  DpExternalTiming modes[kMaxModes]{};

  constexpr uint32_t timingId(size_t index) const { return index < count ? kFirstTimingId + uint32_t(index) : 0; }

  constexpr size_t preferredModeIndex(uint32_t maxWidth) const
  {
    if (maxWidth) {
      for (size_t i = 0; i < count; ++i)
        if (modes[i].horizontal.active <= maxWidth) return i;
    }
    return 0;
  }
};

namespace baldur {

inline DpTiming externalToTiming(const DpExternalTiming &ext)
{
  return {
    ext.pixelHz / 1000u,
    ext.horizontal.active, uint16_t(ext.horizontal.total - ext.horizontal.active),
    ext.horizontal.frontPorch, ext.horizontal.syncWidth,
    ext.vertical.active, uint16_t(ext.vertical.total - ext.vertical.active),
    ext.vertical.frontPorch, ext.vertical.syncWidth,
    ext.horizontal.positiveSync, ext.vertical.positiveSync,
  };
}

inline bool computeDpStream(const DpExternalTiming &mode, DpLink link, DpPixelFormat format, bool useTpg,
                            uint32_t mdpClkKhz, DpStreamParameters &out)
{
  const DpTuRegs *cachedTu = nullptr;
  if (mode.trainedLink == link && (mode.formatMask & dpFormatMask(format)))
    cachedTu = &mode.tu[unsigned(format)];
  return computeDpStream(externalToTiming(mode), link, format, useTpg, mdpClkKhz, out, cachedTu);
}

} // namespace baldur

// Keep detailed timings (including the base preferred timing) before VICs, in EDID
// order within each group. Identical rasters, clocks and syncs share an ID.
inline DpExternalModes buildDpExternalModes(const EdidInfo &edid, DpLink link, DpStreamPolicy policy)
{
  DpExternalModes table;
  if (!validDpLink(link) || link.rateKhz > kSm8750DpMaxRateKhz ||
      edid.modeCount > EdidInfo::kMaxModes || edid.tile.multiTile()) return table;

  DpRgb10Fallback depthFallback = DpRgb10Fallback::None;
  if (!policy.allowRgb10 || policy.useTpg) depthFallback = DpRgb10Fallback::Disabled;
  else if (!edid.supportsRgb10()) depthFallback = DpRgb10Fallback::SinkDepth;
  else if (!policy.rgb10Topology) depthFallback = DpRgb10Fallback::Topology;

  for (unsigned source = 0; source < 2; ++source) {
    for (size_t i = 0; i < edid.modeCount; ++i) {
      const EdidMode &mode = edid.modes[i];
      const DpTiming &t = mode.timing;
      if (unsigned(mode.vic != 0) != source || !mode.rgb) continue;
      baldur::DpStreamParameters rgb8, rgb10;
      const bool fits8 = computeDpStream(t, link, DpPixelFormat::Rgb8, policy.useTpg, policy.mdpClkKhz, rgb8);
      const bool fits10 = depthFallback == DpRgb10Fallback::None &&
                         computeDpStream(t, link, DpPixelFormat::Rgb10, policy.useTpg, policy.mdpClkKhz, rgb10);
      if (!fits8 && !fits10) continue;

      const DpMsaTu &stream = fits8 ? rgb8.msa : rgb10.msa;
      const uint32_t pixelHz = t.pixelKhz * 1000;
      const uint32_t framePixels = uint32_t(stream.hTotal) * stream.vTotal;
      const uint64_t refresh = ((uint64_t(pixelHz) << 16) + framePixels / 2) / framePixels;
      if (refresh > UINT32_MAX) continue;  // not representable in 16.16
      DpExternalTiming timing{
        {stream.hTotal, t.hActive, t.hSyncWidth, uint16_t(stream.hStart - t.hSyncWidth), t.hSyncOffset, t.hSyncPositive},
        {stream.vTotal, t.vActive, t.vSyncWidth, uint16_t(stream.vStart - t.vSyncWidth), t.vSyncOffset, t.vSyncPositive},
        pixelHz, uint32_t(refresh),
      };
      if (fits8) timing.formatMask |= dpFormatMask(DpPixelFormat::Rgb8);
      if (fits10) timing.formatMask |= dpFormatMask(DpPixelFormat::Rgb10);
      timing.preferredFormat = fits10 ? DpPixelFormat::Rgb10 : DpPixelFormat::Rgb8;
      timing.rgb10Fallback = depthFallback;
      if (!fits10 && depthFallback == DpRgb10Fallback::None)
        timing.rgb10Fallback = rgb10.failure == baldur::DpStreamFailure::TransferUnit ?
            DpRgb10Fallback::TransferUnit : DpRgb10Fallback::Bandwidth;
      timing.trainedLink = link;
      timing.tu[0] = rgb8.tu;
      timing.tu[1] = rgb10.tu;
      size_t index = 0;
      while (index < table.count && table.modes[index] != timing) ++index;
      if (index != table.count) continue;
      table.modes[table.count++] = timing;
      if (table.count == DpExternalModes::kMaxModes) return table;
    }
  }
  return table;
}

inline DpExternalModes buildDpExternalModes(const EdidInfo &edid, DpLink link, DpPixelFormat preferred)
{
  if (!dpFormatMask(preferred)) return DpExternalModes{};
  return buildDpExternalModes(edid, link, DpStreamPolicy{.allowRgb10 = preferred == DpPixelFormat::Rgb10});
}

} // namespace sm8750dp
