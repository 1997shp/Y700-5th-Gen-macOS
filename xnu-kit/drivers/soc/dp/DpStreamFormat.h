// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace sm8750dp {

enum class DpPixelFormat : uint8_t { Rgb8 = 0, Rgb10 = 1, Ycbcr420 = 2 };

constexpr uint8_t dpFormatMask(DpPixelFormat format)
{
  switch (format) {
    case DpPixelFormat::Rgb8: return 1u;
    case DpPixelFormat::Rgb10: return 2u;
    default: return 0u;
  }
}

struct DpPixelFormatInfo {
  uint8_t bpp, bpc, cfgBpc, misc0, bytesPerPixel;
  uint32_t srcFormat, unpack, panelFormat;
};

constexpr DpPixelFormatInfo dpPixelFormatInfo(DpPixelFormat format)
{
  // CFG and MISC0 encode the DP stream depth. DPU 13 selects ten-bit
  // components via SSPP SRC_FORMAT.DX, with the same RGB INTF value.
  switch (format) {
    case DpPixelFormat::Rgb8: return {24, 8, 1, 0x20, 4, 0x000237ff, 0x03020001, 0x213f};
    case DpPixelFormat::Rgb10: return {30, 10, 2, 0x40, 4, 0x000277ff, 0x03020001, 0x213f};
    default: return {};
  }
}

} // namespace sm8750dp
