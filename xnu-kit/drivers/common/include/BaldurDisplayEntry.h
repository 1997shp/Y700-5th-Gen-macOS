// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace baldurdp {

// Embedded in the service: a caller acquires permission before loading any
// pointer that can be freed during teardown.
class EntryGate {
  static constexpr uint32_t kClosed = 1u << 31;
  uint32_t state = 0;

public:
  bool enter()
  {
    uint32_t observed = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
    while (!(observed & kClosed)) {
      if (__atomic_compare_exchange_n(&state, &observed, observed + 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
        return true;
    }
    return false;
  }
  void leave() { __atomic_fetch_sub(&state, 1u, __ATOMIC_RELEASE); }
  void close() { __atomic_fetch_or(&state, kClosed, __ATOMIC_ACQ_REL); }
  bool closed() const { return (__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kClosed) != 0; }
  bool busy() const { return (__atomic_load_n(&state, __ATOMIC_ACQUIRE) & ~kClosed) != 0; }
};

class Entry {
  EntryGate *gate;

public:
  explicit Entry(EntryGate &g) : gate(g.enter() ? &g : nullptr) {}
  ~Entry() { if (gate) gate->leave(); }
  Entry(const Entry &) = delete;
  Entry &operator=(const Entry &) = delete;
  explicit operator bool() const { return gate != nullptr; }
};

}  // namespace baldurdp
