// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace baldur_display_smmu {

enum class Context : uint8_t { boot, dpu, unknown };

// Keep a read permit for the entire DMA lifetime, including an unverified stop.
// A writer may update context before release or downgrade publishes its changes.
struct Permit {
  enum class Kind : uint8_t { none, read, write };
  Kind kind = Kind::none;
  Context context = Context::boot;
  uint64_t generation = 0;

  constexpr Permit() = default;
  Permit(const Permit &) = delete;
  Permit &operator=(const Permit &) = delete;
};

extern "C" bool baldur_display_smmu_acquire_read(Permit &permit);
extern "C" bool baldur_display_smmu_acquire_write(Permit &permit);
extern "C" bool baldur_display_smmu_upgrade(Permit &permit);
extern "C" void baldur_display_smmu_downgrade(Permit &permit);
extern "C" void baldur_display_smmu_release(Permit &permit);
extern "C" bool baldur_display_smmu_current(const Permit &permit);

inline bool acquireRead(Permit &permit) { return baldur_display_smmu_acquire_read(permit); }
inline bool acquireWrite(Permit &permit) { return baldur_display_smmu_acquire_write(permit); }
inline bool upgrade(Permit &permit) { return baldur_display_smmu_upgrade(permit); }
inline void downgrade(Permit &permit) { baldur_display_smmu_downgrade(permit); }
inline void release(Permit &permit) { baldur_display_smmu_release(permit); }
inline bool current(const Permit &permit) { return baldur_display_smmu_current(permit); }

struct WriteGuard {
  Permit permit;
  WriteGuard() { acquireWrite(permit); }
  ~WriteGuard() { release(permit); }
  explicit operator bool() const { return permit.kind == Permit::Kind::write; }
};

}  // namespace baldur_display_smmu
