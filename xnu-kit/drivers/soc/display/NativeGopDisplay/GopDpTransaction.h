// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <BaldurDpDisplayContract.h>
#include "GopCompose.h"

namespace gopdp {

enum class Pixels : uint8_t { Untouched, Modified };
enum class Outcome : uint8_t { Committed, Rejected, Restored, Disconnected };

template <unsigned N>
struct PropertyJournal {
  unsigned attempted = 0;

  template <class Install>
  bool install(Install install)
  {
    while (attempted < N)
      if (!install(attempted++)) return false;
    return true;
  }
  template <class Restore>
  bool restore(Restore restore)
  {
    bool ok = true;
    while (attempted)
      if (!restore(--attempted)) ok = false;
    return ok;
  }
};

// call dispatches one operation with the same transaction token. Before committing, the
// caller may modify the window only while quiesced and publish properties only with permission.
template <class Call, class Drain, class Write, class Install, class RestoreProperties, class RestorePixels>
Outcome runTransaction(Call call, Drain drain, Write write, Install install, RestoreProperties restoreProperties,
                       RestorePixels restorePixels)
{
  if (!call(baldurdp::kPrepare)) return Outcome::Rejected;
  drain();
  Pixels pixels = Pixels::Untouched;
  bool propertiesRestored = true;
  if (call(baldurdp::kQuiesce)) {
    pixels = write();
    if (call(baldurdp::kApply) && call(baldurdp::kPublish)) {
      if (install() && call(baldurdp::kCommit)) return Outcome::Committed;
      propertiesRestored = restoreProperties();
    }
  }
  // Abort may resume the previous stream. A modified window first needs a successful
  // second quiesce, since Apply may already have issued DMA if publication failed.
  const bool restored = propertiesRestored &&
                        (pixels == Pixels::Untouched || (call(baldurdp::kQuiesce) && restorePixels()));
  const bool stopped = call(restored ? baldurdp::kAbort : baldurdp::kDiscard);
  return restored && stopped ? Outcome::Restored : Outcome::Disconnected;
}

// In-place conversion of an already-composited frame preserves borders and cursor pixels.
// The caller validates and owns the entire window and orders its WC writes before DMA.
inline void replaceFrame(volatile uint8_t *window, uint32_t stride, uint32_t height, gopcompose::ScanoutFormat target,
                         bool preserve)
{
  const size_t words = size_t(stride) * height / sizeof(uint32_t);
  auto *pixels = reinterpret_cast<volatile uint32_t *>(window);
  for (size_t i = 0; i < words; ++i) {
    const uint32_t pixel = preserve ? pixels[i] : 0;
    pixels[i] = preserve ? (target == gopcompose::ScanoutFormat::Rgb10 ? gopcompose::expandRgb8(pixel)
                                                                        : gopcompose::reduceRgb10(pixel))
                         : gopcompose::black(target);
  }
}

} // namespace gopdp
