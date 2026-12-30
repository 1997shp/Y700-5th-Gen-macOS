// SPDX-License-Identifier: BSD-2-Clause-Patent
// Translate the trained DP table and EDID into the shared display wire format.
#pragma once
#include <BaldurDpDisplayContract.h>
#include <string.h>
#include "DpExternalModes.h"

namespace sm8750dp::baldur {

static_assert(baldurdp::kMaxModes == DpExternalModes::kMaxModes);
static_assert(baldurdp::kRgb8 == uint8_t(DpPixelFormat::Rgb8));
static_assert(baldurdp::kRgb10 == uint8_t(DpPixelFormat::Rgb10));

// Extract NUL-terminated display product name from EDID base block descriptor 0xfc (fallback "Baldur DP").
inline void extractEdidProductName(const uint8_t *edidRaw, size_t edidLen, char out[32])
{
  static constexpr char kFallback[] = "Baldur DP";
  memset(out, 0, 32u);
  if (edidRaw && edidLen >= kEdidBlockBytes) {
    for (size_t off = 54u; off <= 108u; off += 18u) {
      const uint8_t *d = edidRaw + off;
      if (d[0] == 0u && d[1] == 0u && d[2] == 0u && d[3] == 0xfcu && d[4] == 0u) {
        size_t len = 0;
        for (size_t i = 0; i < 13u; ++i) {
          const uint8_t ch = d[5u + i];
          if (ch == 0x0au || ch == 0x00u) break;
          if (ch >= 0x20u && ch < 0x7fu) out[len++] = char(ch);
        }
        while (len > 0u && out[len - 1u] == ' ') --len;
        out[len] = '\0';
        if (len > 0u) return;
      }
    }
  }
  memcpy(out, kFallback, sizeof(kFallback));
}

inline void fillDisplayInfo(baldurdp::BaldurDpDisplayInfo &out, uint32_t generation, uint8_t state, uint8_t format,
                            uint32_t activeModeIdx, const DpExternalModes &modes,
                            const EdidInfo &edid, const uint8_t *edidRaw, size_t edidLen)
{
  using namespace baldurdp;
  out = {};
  out.size = sizeof(out);
  out.version = kContractVersion;
  out.generation = generation;
  out.state = state;
  out.connected = state == kActive;
  out.activeModeIdx = kKeepActiveMode;
  out.activeFormat = kInvalidFormat;
  if (state != kActive && state != kPending) return;
  out.modeCount = uint32_t(modes.count);
  if (out.connected) {
    out.activeModeIdx = activeModeIdx;
    out.activeFormat = format;
  }
  out.widthMm = edid.widthMm;
  out.heightMm = edid.heightMm;
  memcpy(out.mfgCode, edid.manufacturer, sizeof(out.mfgCode));
  out.mfgCode[3] = '\0';

  if (edidRaw && edidLen >= kEdidBlockBytes) {
    out.mfgId = uint16_t((uint16_t(edidRaw[8]) << 8) | edidRaw[9]);
    out.productId = uint16_t(uint16_t(edidRaw[10]) | (uint16_t(edidRaw[11]) << 8));
    out.serialNumber = uint32_t(edidRaw[12]) | (uint32_t(edidRaw[13]) << 8) |
                       (uint32_t(edidRaw[14]) << 16) | (uint32_t(edidRaw[15]) << 24);
    out.mfgWeek = edidRaw[16];
    out.mfgYear = edidRaw[17];
  } else {
    out.productId = edid.productCode;
  }
  extractEdidProductName(edidRaw, edidLen, out.productName);

  for (uint32_t i = 0; i < out.modeCount; ++i) {
    const DpExternalTiming &src = modes.modes[i];
    BaldurDpModeDesc &dst = out.modes[i];
    dst.hTotal = src.horizontal.total;
    dst.hActive = src.horizontal.active;
    dst.hSyncWidth = src.horizontal.syncWidth;
    dst.hBackPorch = src.horizontal.backPorch;
    dst.hFrontPorch = src.horizontal.frontPorch;
    dst.vTotal = src.vertical.total;
    dst.vActive = src.vertical.active;
    dst.vSyncWidth = src.vertical.syncWidth;
    dst.vBackPorch = src.vertical.backPorch;
    dst.vFrontPorch = src.vertical.frontPorch;
    dst.hSyncPos = src.horizontal.positiveSync ? 1u : 0u;
    dst.vSyncPos = src.vertical.positiveSync ? 1u : 0u;
    dst.formatMask = src.formatMask;
    dst.preferredFormat = uint8_t(src.preferredFormat);
    dst.pixelHz = src.pixelHz;
    dst.refresh16_16 = src.refresh16_16;
  }
}

}  // namespace sm8750dp::baldur
