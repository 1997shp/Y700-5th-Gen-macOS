// SPDX-License-Identifier: BSD-2-Clause-Patent
// State shared by the DP worker and the IOAV platform functions. The worker
// serializes hardware. The port callback only updates the bounded event queue.
#pragma once
#include <BaldurDpWindow.h>
#include "DpPort.h"

namespace sm8750dp::baldur {

inline bool usableReport(const PortEvent &ev)
{
  if (!ev.valid || ev.port != 0) return false;
  if (!ev.dp || ev.mux == kMuxNone || !ev.hpd) return true;
  const PinInfo pin = pinInfo(ev.pin);
  return ev.orientation <= 1 && pin.supported && ev.mux == (pin.lanes == 4 ? kMuxDp4 : kMuxUsb3Dp);
}

inline bool sameRoute(const PortEvent &a, const PortEvent &b)
{
  return a.dp == b.dp && a.mux == b.mux && a.orientation == b.orientation && a.pin == b.pin && a.hpd == b.hpd;
}

// Accessed under queueLock, except the acquire load in permits(). The load
// orders publication with a concurrently enqueued disconnect. Once granted,
// the worker defers the queued event until Commit/Abort has finished.
class PortQueue {
  static constexpr unsigned kSlots = 8;
  PortEvent slots_[kSlots]{}, trusted_{};
  unsigned head_ = 0, count_ = 0;
  bool reprobe_ = false;
  uint32_t generation_ = 1, irqVersion_ = 0;
  uint64_t gate_ = 1;

  void freeze(bool invalidate)
  {
    if (invalidate) ++generation_;
    __atomic_store_n(&gate_, (1ull << 32) | generation_, __ATOMIC_RELEASE);
  }

 public:
  uint32_t dropped = 0, received = 0;

  bool push(const PortEvent &ev)
  {
    if (!usableReport(ev)) return false;
    const bool irq = ev.dp && ev.hpd && ev.irq && ev.mux != kMuxNone;
    if (irq && (!trusted_.valid || !sameRoute(ev, trusted_))) return false;
    ++received;
    const bool changed = !irq && (!trusted_.valid || !sameRoute(ev, trusted_) || !ev.dp || !ev.hpd);
    if (!irq) trusted_ = ev;
    if (count_ == kSlots) {
      dropped += count_;
      head_ = count_ = 0;
      reprobe_ = true;
      freeze(true);
      slots_[count_++] = trusted_;
      return true;
    }
    if (changed || irq) {
      freeze(changed);
      if (irq) ++irqVersion_;
    }
    slots_[(head_ + count_) % kSlots] = ev;
    ++count_;
    return true;
  }

  bool pop(PortEvent &ev, bool &reprobe)
  {
    if (!count_) return false;
    reprobe = reprobe_;
    reprobe_ = false;
    ev = slots_[head_];
    head_ = (head_ + 1u) % kSlots;
    --count_;
    return true;
  }
  void processed()
  {
    if (!count_) __atomic_store_n(&gate_, uint64_t(generation_), __ATOMIC_RELEASE);
  }
  void invalidate() { freeze(true); }
  bool pending() const { return count_ != 0; }
  uint32_t sequence() const { return uint32_t(__atomic_load_n(&gate_, __ATOMIC_ACQUIRE)); }
  bool permits(uint32_t seq) const { return __atomic_load_n(&gate_, __ATOMIC_ACQUIRE) == seq; }

  // An IRQ received during the CPU write may be checked from SetMode under
  // the worker lock. Never unfreeze a newer IRQ or a newer physical route.
  uint32_t irqVersion() const { return irqVersion_; }
  bool canCheckIrq(uint32_t seq) const { return seq == generation_ && !permits(seq) && count_ && !reprobe_; }
  void checkedIrq(uint32_t seq, uint32_t version, bool healthy)
  {
    if (!canCheckIrq(seq) || version != irqVersion_) return;
    if (!healthy) {
      freeze(true);
      return;
    }
    // No physical changes since Prepare, only duplicates and healthy IRQs.
    count_ = head_ = 0;
    processed();
  }
};

// A callback pointer may outlive its registration only while it is pinned.
// Snapshot acquisition and detach run under the same service lock. Release and
// the unregister drain run without the hardware or queue lock held.
struct DisplaySubscription {
  baldurdp::HotplugCallback callback = nullptr;
  void *context = nullptr;
  uint32_t inFlight = 0, generation = 0;
  uint8_t state = baldurdp::kDisconnected;

  struct Notice {
    baldurdp::HotplugCallback callback = nullptr;
    void *context = nullptr;
    uint32_t generation = 0;
    uint8_t state = baldurdp::kDisconnected;
  };
  Notice capture(uint32_t gen, uint8_t next, bool catchup = false)
  {
    if (!callback || (!catchup && generation == gen && state == next)) return {};
    generation = gen;
    state = next;
    __atomic_add_fetch(&inFlight, 1u, __ATOMIC_ACQUIRE);
    return {callback, context, gen, next};
  }
  void deliver(const Notice &notice)
  {
    if (!notice.callback) return;
    notice.callback(notice.context, notice.generation, notice.state);
    __atomic_sub_fetch(&inFlight, 1u, __ATOMIC_RELEASE);
  }
  void detach() { callback = nullptr; context = nullptr; }
  bool drained() const { return !__atomic_load_n(&inFlight, __ATOMIC_ACQUIRE); }
};

template <class T>
bool validMessage(const T *message, uintptr_t length)
{
  return message && length == sizeof(T) && message->size == sizeof(T) && message->version == baldurdp::kContractVersion;
}

struct ModeTransaction {
  enum class Stage { Idle, Prepared, Quiesced, Applied, Publishing };
  Stage stage = Stage::Idle;
  baldurdp::Transaction ticket{};
  uint32_t index = 0, format = 0;

  bool active() const { return stage != Stage::Idle; }
  bool publishing() const { return stage == Stage::Publishing; }
  bool matches(const baldurdp::BaldurDpModeRequest &r, const baldurdp::Transaction &t) const
  {
    return active() && index == r.modeIndex && format == r.format && ticket.ownerId == r.ownerId &&
           ticket.generation == r.generation && t.serviceId == ticket.serviceId && t.ownerId == ticket.ownerId &&
           t.generation == ticket.generation && t.eventSequence == ticket.eventSequence &&
           t.serial == ticket.serial && t.flags == ticket.flags;
  }
};

}  // namespace sm8750dp::baldur
