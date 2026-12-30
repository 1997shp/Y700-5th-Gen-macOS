// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <BaldurDisplaySmmu.h>

extern "C" {
volatile uint32_t sm8750_apps_smmu_owner = 0;
}

namespace baldur_display_smmu {
namespace {

// Pack the reader count, writer bit, context owner and generation in one CAS
// word so a sole reader can upgrade without leaving the context unprotected.
constexpr uint64_t kReaders = 0xffff;
constexpr uint64_t kWriter = kReaders + 1;
constexpr unsigned kContextShift = 17;
constexpr unsigned kGenerationShift = 19;
uint64_t state = 0;

uint64_t readState() { return __atomic_load_n(&state, __ATOMIC_ACQUIRE); }

bool exchange(uint64_t &found, uint64_t next)
{
  return __atomic_compare_exchange_n(&state, &found, next, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

bool acquire(Permit &permit, Permit::Kind kind)
{
  if (permit.kind != Permit::Kind::none) return false;
  uint64_t found = readState();
  for (;;) {
    const uint64_t users = found & (kWriter | kReaders);
    const bool write = kind == Permit::Kind::write;
    if ((write && users) || users >= kReaders) return false;
    const uint64_t next = found + (write ? kWriter : 1);
    if (!exchange(found, next)) continue;
    permit.kind = kind;
    permit.context = Context((found >> kContextShift) & 3);
    permit.generation = found >> kGenerationShift;
    return true;
  }
}

void finishWrite(Permit &permit, bool keepRead)
{
  const uint64_t next = ((permit.generation + 1) << kGenerationShift) |
                        (uint64_t(permit.context) << kContextShift) | uint64_t(keepRead);
  __atomic_store_n(&state, next, __ATOMIC_RELEASE);
  permit.generation = next >> kGenerationShift;
  permit.kind = keepRead ? Permit::Kind::read : Permit::Kind::none;
}

}  // namespace

bool baldur_display_smmu_acquire_read(Permit &permit)
{
  return acquire(permit, Permit::Kind::read);
}

bool baldur_display_smmu_acquire_write(Permit &permit)
{
  return acquire(permit, Permit::Kind::write);
}

bool baldur_display_smmu_upgrade(Permit &permit)
{
  if (permit.kind != Permit::Kind::read) return false;
  uint64_t found = readState();
  if (found >> kGenerationShift != permit.generation || (found & (kWriter | kReaders)) != 1 ||
      !exchange(found, found - 1 + kWriter))
    return false;
  permit.kind = Permit::Kind::write;
  return true;
}

void baldur_display_smmu_downgrade(Permit &permit)
{
  if (permit.kind == Permit::Kind::write) finishWrite(permit, true);
}

void baldur_display_smmu_release(Permit &permit)
{
  if (permit.kind == Permit::Kind::write) {
    finishWrite(permit, false);
  } else if (permit.kind == Permit::Kind::read) {
    __atomic_fetch_sub(&state, 1, __ATOMIC_RELEASE);
    permit.kind = Permit::Kind::none;
  }
}

bool baldur_display_smmu_current(const Permit &permit)
{
  const uint64_t found = readState();
  if (found >> kGenerationShift != permit.generation) return false;
  return permit.kind == Permit::Kind::write ? (found & kWriter) != 0
       : permit.kind == Permit::Kind::read && (found & kReaders) != 0;
}

}  // namespace baldur_display_smmu
