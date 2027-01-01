// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests for UfsAsyncQueue.h, UfsCpuQos.h, and RootTransportLayout.h:
//   1. Slot allocation, atomic batch allocation, reclamation, and panic slot (slot 31) isolation
//   2. Non-blocking 31-slot async submission, out-of-order IRQ completion, lazy one-shot watchdog, and timing counters
//   3. Direct primary-IRQ wakeup (zero thread_call hop); a timeout or fatal IRQ takes mixed direct/callback commands back for the
//      error handler, which rings them again (recovered) or fails them (not recovered)
//   4. Transient OCS=0x0F after a barrier vs a still-owned slot at a shared transfer interrupt
//   5. Timeout: no UTRLCLR, nothing completed or reused before the error handler's reset; the commands requeued after it and
//      completed; the requeue bound; commands submitted during the recovery held, then rung
//   6. Fatal controller interrupt handling (IE masked, fatal IS preserved, finished commands completed, the rest requeued)
//   7. CPU exit-latency QoS hold/linger/quiesce/resume state machine
#include "../UfsAsyncQueue.h"
#include "../UfsCpuQos.h"
#include "../TransferPoll.h"
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace {
#include "../RootTransportLayout.h"

struct FakeMmio {
  std::atomic<uint32_t> is {0};
  std::atomic<uint32_t> ie {0};
  std::atomic<uint32_t> db {0};
  std::atomic<uint32_t> ahit {0};
  mutable std::atomic<uint32_t> hcs {0xf}, hcsOnIs {0};
  mutable std::atomic<uint32_t> uecdl {0};
  mutable std::atomic<unsigned> uecdlReads {0};
  mutable std::atomic<unsigned> hcsReads {0};
  std::atomic<unsigned> clearCalls {0}, timerClears {0};
  bool timerSticks = false;
  std::atomic<unsigned> acks {0}, nonzeroIeWrites {0}, doorbellWrites {0};
  std::atomic<uint32_t> lastAck {0}, lastDoorbell {0};
  uint32_t faultAfterDoorbell = 0;

  uint32_t read32 (unsigned offset) const
  {
    switch (offset) {
      case 0x18: return ahit.load (std::memory_order_acquire);
      case 0x20: {
        const uint32_t status = is.load (std::memory_order_acquire);
        if (const uint32_t after = hcsOnIs.exchange (0, std::memory_order_acq_rel)) hcs = after;
        return status;
      }
      case 0x24: return ie.load (std::memory_order_acquire);
      case 0x30:
        ++hcsReads;
        return hcs.load (std::memory_order_acquire);
      case kUfsUecdlOffset:
        ++uecdlReads;
        return uecdl.exchange (0, std::memory_order_acq_rel);
      case 0x58: return db.load (std::memory_order_acquire);
      default: return 0;
    }
  }
  void write32 (unsigned offset, uint32_t value)
  {
    switch (offset) {
      case 0x18:
        assert (!value);
        ++timerClears;
        if (!timerSticks) ahit = 0;
        break;
      case 0x20:
        ++acks;
        lastAck = value;
        is.fetch_and (~value, std::memory_order_acq_rel); // W1C
        break;
      case 0x24:
        if (value) ++nonzeroIeWrites;
        ie.store (value, std::memory_order_release);
        break;
      case 0x58:
        ++doorbellWrites;
        lastDoorbell = value;
        db.fetch_or (value, std::memory_order_acq_rel); // W1S
        is.fetch_or (faultAfterDoorbell, std::memory_order_acq_rel);
        break;
      case 0x5C:                                                         // UTRLCLR: must not be used without device-side ABORT TASK
        clearCalls.fetch_add (1, std::memory_order_relaxed);
        db.fetch_and (value, std::memory_order_acq_rel);
        break;
      default: break;
    }
  }
};

struct DirectWakeRecord {
  unsigned slot = 0;
  int status = 99;
  uint32_t ocs = 99;
  bool live = false;
  bool woken = false;
};

struct FakePort {
  FakeMmio &mmio;
  explicit FakePort (FakeMmio &m) : mmio (m) {}
  uint64_t clockTick = 100;
  uint32_t ocs[kUfsMaxSlots] = {};
  uint32_t ocsSecond[kUfsMaxSlots] = {};
  bool useOcsSecond[kUfsMaxSlots] = {};
  unsigned ocsReads[kUfsMaxSlots] = {};
  unsigned deliveryScheduled = 0;
  unsigned lastDeliveryCount = 0;
  std::atomic<uint64_t> armedDeadline {0};
  std::atomic<unsigned> armCalls {0};
  std::atomic<unsigned> cancelCalls {0};
  std::mutex irqMu;
  std::mutex timeoutMu;
  std::atomic<std::thread::id> irqOwner {};
  std::atomic<std::thread::id> timeoutOwner {};
  std::function<void ()> onBeforeCancel;
  std::function<void ()> onAfterUnlockIrq;
  std::function<void ()> onPrepareRequeue;
  DirectWakeRecord directWakes[kUfsMaxSlots] = {};
  unsigned recoveriesScheduled = 0;
  unsigned prepared[kUfsMaxSlots] = {};
  void scheduleRecovery () { assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ()); ++recoveriesScheduled; }
  void prepareRequeue (unsigned slot)
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    ++prepared[slot];
    if (onPrepareRequeue) onPrepareRequeue ();
  }

  void lockIrq ()
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    irqMu.lock ();
    irqOwner.store (std::this_thread::get_id (), std::memory_order_release);
  }
  void unlockIrq ()
  {
    assert (irqOwner.load (std::memory_order_acquire) == std::this_thread::get_id ());
    irqOwner.store (std::thread::id {}, std::memory_order_release);
    auto hook = std::move (onAfterUnlockIrq);
    onAfterUnlockIrq = nullptr;
    irqMu.unlock ();
    if (hook) hook ();
  }
  void lockTimeout ()
  {
    assert (timeoutOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    timeoutMu.lock ();
    timeoutOwner.store (std::this_thread::get_id (), std::memory_order_release);
  }
  void unlockTimeout ()
  {
    assert (timeoutOwner.load (std::memory_order_acquire) == std::this_thread::get_id ());
    timeoutOwner.store (std::thread::id {}, std::memory_order_release);
    timeoutMu.unlock ();
  }
  uint64_t now () const { return clockTick; }
  uint32_t readOcs (unsigned slot)
  {
    const unsigned n = ocsReads[slot]++;
    if (n > 0 && useOcsSecond[slot]) return ocsSecond[slot];
    return ocs[slot];
  }
  void wakeDirect (unsigned slot, int status, uint32_t ocsVal, bool live)
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    assert (slot < kUfsMaxSlots && !directWakes[slot].woken);
    directWakes[slot] = { slot, status, ocsVal, live, true };
  }
  void scheduleDelivery (unsigned count)
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    ++deliveryScheduled;
    lastDeliveryCount = count;
  }
  void armTimeout (uint64_t deadline)
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    armedDeadline.store (deadline, std::memory_order_release);
    armCalls.fetch_add (1, std::memory_order_acq_rel);
  }
  void cancelTimeout ()
  {
    assert (irqOwner.load (std::memory_order_acquire) != std::this_thread::get_id ());
    auto hook = std::move (onBeforeCancel);
    onBeforeCancel = nullptr;
    if (hook) hook ();
    armedDeadline.store (0, std::memory_order_release);
    cancelCalls.fetch_add (1, std::memory_order_acq_rel);
  }
};

static bool startIrq (UfsSdbQueue<FakeMmio> &queue, FakePort &port)
{
  return queue.startInterrupts ([] { return true; }, [] { return true; }, [&] (auto commit) {
    port.lockIrq ();
    commit ();
    port.unlockIrq ();
  });
}

struct CompletionRecord {
  unsigned id = 0;
  int status = 99;
  uint32_t ocs = 99;
  bool live = false;
  bool called = false;
};

static std::mutex gOrderMu;
static std::vector<unsigned> gOrder;

static void recordCb (void *ctx, int status, uint32_t ocs, bool live)
{
  auto *r = static_cast<CompletionRecord *> (ctx);
  assert (!r->called);
  r->called = true;
  r->status = status;
  r->ocs = ocs;
  r->live = live;
  std::lock_guard<std::mutex> hold (gOrderMu);
  gOrder.push_back (r->id);
}

static void testTransportLayoutPrdCapacity ()
{
  // 256 PRDs per command fits a full 1 MiB transfer of completely scattered 4 KiB pages in one UFS command.
  static_assert ((kUcdStride - kPrdtOffset) / 16 == 256, "need 256 PRDs per UCD");
  static_assert (kRegionBDataOffset >= kRegionSlots * kUcdStride, "Region B overlap");
  static_assert ((kRegionBDataOffset & 4095) == 0, "Region B data not page aligned");
}

static void testRead10RangeBounds ()
{
  assert (!ufsRangeFitsRead10 (0, 0));
  assert (!ufsRangeFitsRead10 (10, 0));
  assert (ufsRangeFitsRead10 (0, 1));
  assert (ufsRangeFitsRead10 (0xffffffffULL, 1));
  assert (!ufsRangeFitsRead10 (0xffffffffULL, 2));
  assert (!ufsRangeFitsRead10 (0x100000000ULL, 1));
  assert (!ufsRangeFitsRead10 (UINT64_MAX, 1));
  assert (ufsRangeFitsRead10 (0, 0x100000000ULL));
  assert (!ufsRangeFitsRead10 (0, 0x100000001ULL));
  assert (!ufsRangeFitsRead10 (1, 0x100000000ULL));
  assert (ufsRangeFitsRead10 (0xfffffff0ULL, 16));
  assert (!ufsRangeFitsRead10 (0xfffffff1ULL, 16));
}

static void testSlotPoolAndRecoverySlot ()
{
  UfsSlotPool pool;
  pool.init (32);
  assert (pool.count == 32);
  assert (pool.poolCount () == 31);
  assert (pool.freeCount () == 31);
  assert (pool.recoverySlot == 31);
  assert (pool.poolMask == 0x7fffffffU);
  assert (pool.isIdle ());

  bool seen[32] = {};
  for (unsigned i = 0; i < 31; ++i) {
    const int s = pool.tryAlloc (false);
    assert (s >= 0 && s < 31);
    assert (!seen[s]);
    seen[s] = true;
  }
  // Recovery slot 31 must never be handed out by normal allocation.
  assert (!seen[31]);
  assert (pool.tryAlloc (false) == -1);
  assert (pool.freeCount () == 0);
  assert (pool.busy == 31 && pool.peak == 31);
  assert (!pool.isIdle ());

  // Freeing recovery slot 31 through normal pool must be refused.
  assert (!pool.free (31));

  // Free out of order and re-allocate.
  assert (pool.free (17));
  assert (!pool.free (17)); // double-free rejected
  assert (pool.free (0));
  assert (pool.tryAlloc (true) == -1); // held refuses allocation
  assert (pool.tryAlloc (false) == 0);
  assert (pool.tryAlloc (false) == 17);
  assert (pool.tryAlloc (false) == -1);

  for (unsigned i = 0; i < 31; ++i) assert (pool.free (i));
  assert (pool.isIdle ());
  assert (pool.recoverySlot == 31);

  // Atomic all-or-nothing batch allocation.
  unsigned batch[8] = {};
  assert (!pool.tryAllocBatch (0, batch, false));
  assert (!pool.tryAllocBatch (4, batch, true)); // held refuses
  assert (pool.freeCount () == 31);
  assert (pool.tryAllocBatch (4, batch, false));
  assert (pool.freeCount () == 27 && pool.busy == 4);
  for (unsigned i = 0; i < 4; ++i) assert (batch[i] < 31);
  // Requesting more than free must fail atomically without leaking slots.
  unsigned big[31] = {};
  assert (!pool.tryAllocBatch (28, big, false));
  assert (pool.freeCount () == 27 && pool.busy == 4);
  assert (pool.tryAllocBatch (27, big, false));
  assert (pool.freeCount () == 0 && pool.busy == 31);
  // Ensure recovery slot 31 was never returned in any batch.
  for (unsigned i = 0; i < 27; ++i) assert (big[i] < 31);
  for (unsigned i = 0; i < 4; ++i) assert (pool.free (batch[i]));
  for (unsigned i = 0; i < 27; ++i) assert (pool.free (big[i]));
  assert (pool.isIdle ());
}

static void testOutOfOrderAsyncCompletion ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  engine.reset (32);
  assert (startIrq (queue, port));
  assert (mmio.ie == kUfsIrqEnableMask);

  UfsSlotPool pool;
  pool.init (32);

  CompletionRecord recs[31];
  unsigned slots[31];
  port.clockTick = 100;
  for (unsigned i = 0; i < 31; ++i) {
    const int s = pool.tryAlloc ();
    assert (s >= 0 && s < 31);
    slots[i] = static_cast<unsigned> (s);
    recs[i].id = i;
    port.ocs[s] = 0;
    assert (engine.submit (slots[i], slots[i], 1000 + i, recordCb, &recs[i]));
  }
  assert (mmio.db == 0x7fffffffU);
  assert (engine.outstandingMask () == 0x7fffffffU);
  // Lazy one-shot watchdog armed once on the earliest deadline (1000), not re-armed on later deadlines.
  assert (port.armedDeadline == 1000 && port.armCalls == 1);

  // Complete out of order in batches: {30, 5, 0}, then {17}, then all remaining.
  gOrder.clear ();
  port.clockTick = 150;
  mmio.db.fetch_and (~((1U << 30) | (1U << 5) | (1U << 0)));
  mmio.is |= kUfsIrqUtrcs;
  const unsigned r1 = engine.handleInterrupt ();
  assert (r1 == 3);
  assert ((mmio.is & kUfsIrqUtrcs) == 0);
  // Callbacks must NOT have run inside handleInterrupt().
  assert (gOrder.empty ());
  assert (port.deliveryScheduled == 1 && port.lastDeliveryCount == 3);
  port.clockTick = 165;
  assert (engine.drainCompletions () == 3);
  assert (gOrder.size () == 3);
  assert (recs[0].called && recs[5].called && recs[30].called);
  assert (recs[0].status == kUfsAsyncOk && !recs[0].live);
  assert (pool.free (0) && pool.free (5) && pool.free (30));

  // Complete slot 17 with non-zero OCS (device transfer error).
  port.clockTick = 200;
  port.ocs[17] = 3;
  mmio.db.fetch_and (~(1U << 17));
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 1);
  assert (port.lastDeliveryCount == 1);
  port.clockTick = 210;
  assert (engine.drainCompletions () == 1);
  assert (recs[17].called && recs[17].status == kUfsAsyncIoError && recs[17].ocs == 3 && !recs[17].live);
  assert (pool.free (17));

  // Complete all remaining 27 slots in one interrupt.
  port.clockTick = 250;
  mmio.db = 0;
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 27);
  assert (port.lastDeliveryCount == 27);
  port.clockTick = 260;
  assert (engine.drainCompletions () == 27);
  assert (engine.outstandingMask () == 0);
  // Hot completion path must NOT call cancelTimeout(); lazy timer disarms cleanly if it fires idle.
  assert (port.cancelCalls == 0);
  assert (engine.checkTimeouts (1000) == 0);
  assert (!engine.isDown ());
  assert (engine.completions == 31);
  assert (engine.devTicks > 0 && engine.irq2cbCount == 31 && engine.irq2cbTicks > 0);
  for (unsigned i = 0; i < 31; ++i) assert (recs[i].called);

  // Explicit disarmTimeout() cancels an armed watchdog (suspend / stop).
  CompletionRecord rAfter { 99 };
  assert (engine.submit (0, 0, 5000, recordCb, &rAfter));
  assert (port.armedDeadline == 5000);
  mmio.db = 0;
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 1);
  assert (engine.drainCompletions () == 1);
  engine.disarmTimeout ();
  assert (port.armedDeadline == 0 && port.cancelCalls == 1);
}

static void testDirectWaitWakeAndRecovery ()
{
  // Case 1: Direct-wait slot wakes directly from handleInterrupt() with zero scheduleDelivery().
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    port.clockTick = 100;
    port.ocs[2] = 0;
    assert (engine.submitDirect (2, 2, 1000));
    port.clockTick = 140;
    mmio.db.fetch_and (~(1U << 2));
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 1);
    assert (port.deliveryScheduled == 0);
    assert (port.directWakes[2].woken && port.directWakes[2].status == kUfsAsyncOk &&
            port.directWakes[2].ocs == 0 && !port.directWakes[2].live);
    assert (engine.devTicks == 40 && engine.completions == 1 && engine.irq2cbCount == 0);
  }

  // Case 2: a timeout with mixed direct-wait and callback slots in flight: nothing completes, the error handler is scheduled; after
  // its reset both are rung again (prepared first) and complete normally.
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord cbRec { 1 };
    port.clockTick = 100;
    assert (engine.submitDirect (0, 0, 200));
    assert (engine.submit (1, 1, 800, recordCb, &cbRec));
    assert (engine.checkTimeouts (250) == 0);
    assert (engine.isRecovering () && !engine.isDown () && mmio.ie == 0 && mmio.clearCalls == 0);
    assert (port.recoveriesScheduled == 1 && engine.outstandingMask () == 0x3U);
    assert (!port.directWakes[0].woken && !cbRec.called);
    mmio.db = 0;   // the host reset cleared the doorbells
    port.clockTick = 300;
    assert (engine.finishRecovery (true, true) == 2);
    assert (!engine.isRecovering () && mmio.ie == kUfsIrqEnableMask && mmio.db == 0x3U);
    assert (port.prepared[0] == 1 && port.prepared[1] == 1 && engine.requeued == 2);
    assert (port.armedDeadline == 400);   // slot 0's own 100 ticks from the second ring
    port.ocs[0] = port.ocs[1] = 0;
    mmio.db = 0;
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 2);
    assert (engine.drainCompletions () == 1);
    assert (port.directWakes[0].woken && port.directWakes[0].status == kUfsAsyncOk && !port.directWakes[0].live);
    assert (cbRec.called && cbRec.status == kUfsAsyncOk && !cbRec.live);
  }

  // Case 3: a fatal IRQ: the command the controller finished completes, the other is held; the recovery fails: it fails (not live:
  // the reset stopped the controller) and the transport stays down.
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord cbRec { 3 };
    assert (engine.submitDirect (2, 2, 1000));
    assert (engine.submit (3, 3, 1000, recordCb, &cbRec));
    port.ocs[2] = 0;
    mmio.db.fetch_and (~(1U << 2));
    mmio.is |= 0x10000U;
    assert (engine.handleInterrupt () == 0);
    assert (engine.isRecovering () && mmio.ie == 0 && port.recoveriesScheduled == 1);
    assert (port.directWakes[2].woken && port.directWakes[2].status == kUfsAsyncOk && !port.directWakes[2].live);
    assert (!cbRec.called);
    assert (engine.finishRecovery (false, true) == 0);
    assert (engine.isDown () && !engine.isRecovering ());
    assert (cbRec.called && cbRec.status == kUfsAsyncFatal && !cbRec.live);
    CompletionRecord after { 4 };
    assert (!engine.submit (4, 4, 2000, recordCb, &after));
  }
}

static void testOcsInvalidReread ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  engine.reset (32);
  assert (startIrq (queue, port));

  // Slot 4: first OCS read sees stale 0x0F, re-read after barrier sees 0x00 -> must succeed.
  // The shared UTRCS is accounted for by slot 4. Nothing proves slot 5 finished.
  CompletionRecord r4 { 4 }, r5 { 5 };
  port.ocs[4] = kUfsOcsInvalid;
  port.ocsSecond[4] = 0;
  port.useOcsSecond[4] = true;
  port.ocs[5] = kUfsOcsInvalid;
  port.ocsSecond[5] = kUfsOcsInvalid;
  port.useOcsSecond[5] = true;

  assert (engine.submit (4, 4, 1000, recordCb, &r4));
  assert (engine.submit (5, 5, 1000, recordCb, &r5));
  mmio.db.fetch_and (~((1U << 4) | (1U << 5)));
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 1);
  assert (engine.drainCompletions () == 1);
  assert (port.ocsReads[4] == 2 && port.ocsReads[5] == 2);
  assert (r4.called && r4.status == kUfsAsyncOk && r4.ocs == 0 && !r4.live);
  assert (!r5.called && engine.outstandingMask () == (1U << 5) && !engine.isRecovering ());
  assert (!engine.submitDirect (5, 5, 1100));
  port.ocsSecond[5] = 0;
  mmio.is = kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 1 && engine.drainCompletions () == 1);
  assert (r5.called && r5.status == kUfsAsyncOk && !r5.live && !engine.outstandingMask ());

  for (bool automatic : { false, true }) {
    queue.ahit.publish (automatic ? ufsAhitEncode (5) : 0);
    queue.enableInterrupts ();
    port.ocsSecond[5] = kUfsOcsInvalid;
    assert (engine.submitDirect (5, 5, 1000));
    mmio.db = 0;
    mmio.is = kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 0 && !port.directWakes[5].woken);
    if (automatic) {
      mmio.is = 0x40;
      assert (engine.handleInterrupt () == 0);
    } else {
      assert (engine.checkTimeouts (1000) == 0);
    }
    assert (engine.isRecovering () && !port.directWakes[5].woken && engine.outstandingMask () == (1U << 5));
    assert (!engine.finishRecovery (false, false));
    assert (port.directWakes[5].woken && port.directWakes[5].live && engine.isDown ());
    engine.reset (32);
    port.directWakes[5] = {};
  }
}

static void testTimeoutRecoveryAndRequeue ()
{
  // Case 1: Early watchdog firing after the earliest slot already completed must not start a recovery
  // and must re-arm the timeout to the next active slot's deadline.
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord r0 { 0 }, r1 { 1 };
    assert (engine.submit (0, 0, 100, recordCb, &r0));
    assert (engine.submit (1, 1, 500, recordCb, &r1));
    assert (port.armedDeadline == 100);

    // Slot 0 finishes before its deadline; watchdog still fires at t=100.
    port.ocs[0] = 0;
    mmio.db.fetch_and (~(1U << 0));
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 1);
    assert (engine.drainCompletions () == 1);
    assert (r0.called && r0.status == kUfsAsyncOk && !r0.live);

    assert (engine.checkTimeouts (100) == 0);
    assert (!engine.isDown ());
    assert (mmio.ie == kUfsIrqEnableMask);
    assert (port.armedDeadline == 500);
    assert (!r1.called);

    // Slot 1 completes normally.
    port.ocs[1] = 0;
    mmio.db.fetch_and (~(1U << 1));
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 1);
    assert (engine.drainCompletions () == 1);
    assert (r1.called && r1.status == kUfsAsyncOk && !r1.live);
  }

  // Case 2: a real timeout on tag 0 while tags 1 and 2 are in flight. No UTRLCLR and no completion: the device may still hold the
  // tasks until the error handler's reset. A stale completion meanwhile is ignored; a command submitted meanwhile is held, not rung.
  // After the reset all four are rung (only the three taken back are prepared) and complete.
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord r0 { 0 }, r1 { 1 }, r2 { 2 }, r3 { 3 };
    assert (engine.submit (0, 0, 100, recordCb, &r0));
    assert (engine.submit (1, 1, 500, recordCb, &r1));
    assert (engine.submit (2, 2, 900, recordCb, &r2));
    assert (port.armedDeadline == 100);

    assert (engine.checkTimeouts (150) == 0);
    assert (mmio.clearCalls == 0 && engine.isRecovering () && mmio.ie == 0 && engine.outstandingMask () == 0x7U);
    assert (port.armedDeadline == 0 && engine.timeouts == 1 && port.recoveriesScheduled == 1);
    assert (!r0.called && !r1.called && !r2.called);

    mmio.db.fetch_and (~(1U << 0));
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 0 && engine.drainCompletions () == 0);
    assert (engine.checkTimeouts (5000) == 0 && port.recoveriesScheduled == 1);

    const uint32_t before = mmio.db;
    assert (engine.submit (3, 3, 1000, recordCb, &r3));
    assert (mmio.db == before && engine.heldSubmits == 1);

    mmio.db = 0;
    mmio.is = 0;
    assert (engine.finishRecovery (true, true) == 4);
    assert (mmio.db == 0xfU && engine.outstandingMask () == 0xfU && mmio.ie == kUfsIrqEnableMask);
    assert (port.prepared[0] == 1 && port.prepared[1] == 1 && port.prepared[2] == 1 && port.prepared[3] == 0);
    for (unsigned i = 0; i < 4; ++i) port.ocs[i] = 0;
    mmio.db = 0;
    mmio.is |= kUfsIrqUtrcs;
    assert (engine.handleInterrupt () == 4 && engine.drainCompletions () == 4);
    assert (r0.status == kUfsAsyncOk && r1.status == kUfsAsyncOk && r2.status == kUfsAsyncOk && r3.status == kUfsAsyncOk);
    assert (engine.recoveries == 1 && engine.recovered == 1 && engine.requeued == 3);
  }

  // Case 3: a command that times out after every recovery is rung kUfsRequeueMax times more, then fails (not live: the last reset
  // stopped the controller); the transport stays up.
  {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord r0 { 0 };
    port.clockTick = 0;
    assert (engine.submit (0, 0, 100, recordCb, &r0));
    for (unsigned round = 0; round <= kUfsRequeueMax; ++round) {
      port.clockTick += 1000;
      assert (engine.checkTimeouts (port.clockTick) == 0 && engine.isRecovering ());
      mmio.db = 0;
      assert (engine.finishRecovery (true, true) == (round < kUfsRequeueMax ? 1U : 0U));
    }
    assert (r0.called && r0.status == kUfsAsyncTimeout && !r0.live);
    assert (port.prepared[0] == kUfsRequeueMax && !engine.isDown ());
    CompletionRecord again { 1 };
    assert (engine.submit (0, 0, port.clockTick + 100, recordCb, &again) && mmio.db == 1U);
  }
}

static void testFatalInterrupt ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  engine.reset (32);
  assert (startIrq (queue, port));

  CompletionRecord recs[4];
  for (unsigned i = 0; i < 4; ++i) {
    recs[i].id = i;
    assert (engine.submit (i, i, 1000, recordCb, &recs[i]));
  }
  mmio.is |= 0x10000U; // CONTROLLER_FATAL_ERROR
  assert (engine.handleInterrupt () == 0);
  assert (mmio.ie == 0);
  assert ((mmio.is & 0x10000U) != 0); // fatal evidence preserved for the error handler
  assert (engine.isRecovering () && !engine.isDown () && engine.fatalCount == 1);
  assert (engine.drainCompletions () == 0);
  // A second interrupt during the recovery changes nothing.
  assert (engine.handleInterrupt () == 0 && port.recoveriesScheduled == 1);
  mmio.db = 0;
  mmio.is = 0;
  assert (engine.finishRecovery (true, true) == 4 && mmio.db == 0xfU);
  for (unsigned i = 0; i < 4; ++i) port.ocs[i] = 0;
  mmio.db = 0;
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 4 && engine.drainCompletions () == 4);
  for (unsigned i = 0; i < 4; ++i) assert (recs[i].called && recs[i].status == kUfsAsyncOk && !recs[i].live);
  // An externally started recovery (a register state before a command): the caller runs the handler itself.
  assert (engine.startRecovery () && !engine.startRecovery ());
  assert (port.recoveriesScheduled == 1 && engine.isRecovering ());
  assert (engine.finishRecovery (true, true) == 0 && !engine.isRecovering ());
}

static void testIrqSetup ()
{
  for (unsigned successes = 0; successes < 3; ++successes) {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    const uint32_t pending = kUfsFatalStatus | kUfsHibern8;
    mmio.is = pending | kUfsIrqUtrcs;
    mmio.ie = kUfsIrqEnableMask;
    unsigned attachCalls = 0, enableCalls = 0, publishCalls = 0;
    const bool ready = queue.startInterrupts ([&] {
      assert (mmio.ie == 0 && !queue.irqReady);
      ++attachCalls;
      return successes >= 1;
    }, [&] {
      assert (mmio.ie == 0 && !queue.irqReady && mmio.acks == 0);
      ++enableCalls;
      return successes == 2;
    }, [&] (auto commit) {
      ++publishCalls;
      port.lockIrq ();
      commit ();
      port.unlockIrq ();
    });
    assert (ready == (successes == 2) && queue.irqReady == ready);
    assert (attachCalls == 1 && enableCalls == (successes >= 1) && publishCalls == ready);
    if (ready) {
      assert (mmio.ie == kUfsIrqEnableMask && mmio.nonzeroIeWrites == 1);
      assert (mmio.is == pending && mmio.acks == 1 && mmio.lastAck == kUfsIrqUtrcs);
    } else {
      queue.ahit.publish (ufsAhitEncode (5));
      queue.enableInterrupts ();
      assert (!engine.submitDirect (0, 0, 1000) && !engine.startRecovery ());
      assert (engine.handleInterrupt () == 0 && !engine.isRecovering () && port.recoveriesScheduled == 0);
      assert (mmio.ie == 0 && mmio.nonzeroIeWrites == 0 && mmio.acks == 0 && mmio.doorbellWrites == 0);
      assert (mmio.is == (pending | kUfsIrqUtrcs));
    }
  }
}

struct PollPort {
  uint32_t db = 0, is = 0, ocs = 0, lateIs = 0;
  unsigned ocsReads = 0;
  uint32_t doorbell () const { return db; }
  uint32_t interrupt () const { return is; }
  uint32_t completedOcs () { ++ocsReads; is |= lateIs; return ocs; }
  bool expired () const { return true; }
  void delay () { assert (false); }
};

static void testHibern8Status ()
{
  for (uint32_t is : { 0x20U, 0x40U, 0x60U, 0x10000U }) {
    for (bool armed : { false, true }) {
      FakeMmio mmio;
      FakePort port { mmio };
      UfsSdbQueue<FakeMmio> queue { mmio };
      UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
      queue.ahit.publish (armed ? ufsAhitEncode (5) : 0);
      const bool fault = armed || is == 0x10000U;
      assert (startIrq (queue, port));
      assert (mmio.ie == (kUfsIrqEnableMask | (armed ? kUfsHibern8 : 0)));
      CompletionRecord uncertain { 2 };
      assert (engine.submitDirect (0, 2, 1000));
      if (fault) {
        port.ocs[2] = kUfsOcsInvalid;
        assert (engine.submit (2, 9, 1000, recordCb, &uncertain));
      }
      mmio.db = 0;
      mmio.is = is | kUfsIrqUtrcs;
      assert (engine.handleInterrupt () == (fault ? 0U : 1U));
      assert (port.directWakes[0].woken && port.directWakes[0].status == kUfsAsyncOk && !port.directWakes[0].live);
      assert (engine.isRecovering () == fault && port.recoveriesScheduled == fault);
      if (fault) {
        assert (mmio.ie == 0 && mmio.is == (is | kUfsIrqUtrcs) && !uncertain.called);
        assert (engine.drainCompletions () == 0 && engine.finishRecovery (false, false) == 0);
        assert (uncertain.called && uncertain.status == kUfsAsyncFatal && uncertain.live);
      } else {
        assert (mmio.ie == kUfsIrqEnableMask && mmio.is == is && mmio.lastAck == kUfsIrqUtrcs);
      }

      PollPort poll { 0, is | kUfsIrqUtrcs };
      UfsTransferPoll state;
      assert (pollUfsTransfer (poll, state, queue.ahit.fatalMask ()) ==
              (fault ? UfsTransferEnd::Fatal : UfsTransferEnd::Completed));
      assert (state.ocs == 0 && state.interruptSeen == (is | kUfsIrqUtrcs));
      if (fault) {
        PollPort stillBusy { 1, is };
        UfsTransferPoll live;
        assert (pollUfsTransfer (stillBusy, live, queue.ahit.fatalMask ()) == UfsTransferEnd::Fatal);
        assert (live.ocs == kUfsOcsInvalid && live.doorbellSeen == 1 && stillBusy.ocsReads == 0);
        PollPort dbClearNoOcs { 0, is, kUfsOcsInvalid };
        UfsTransferPoll uncertainDma;
        assert (pollUfsTransfer (dbClearNoOcs, uncertainDma, queue.ahit.fatalMask ()) == UfsTransferEnd::Fatal);
        assert (uncertainDma.ocs == kUfsOcsInvalid && uncertainDma.doorbellSeen == 0);
      }
    }
  }
  UfsAhit ahit;
  ahit.publish (~0U);
  PollPort lateFault { 0, kUfsIrqUtrcs, 0, 0x40U };
  UfsTransferPoll state;
  assert (pollUfsTransfer (lateFault, state, ahit.fatalMask ()) == UfsTransferEnd::Fatal);
  assert (state.ocs == 0 && state.interruptSeen == (kUfsIrqUtrcs | 0x40U));
}

static void testPreSubmitRecoveryOwner ()
{
  for (bool unsafe : { false, true }) {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    queue.ahit.publish (ufsAhitEncode (150));
    assert (startIrq (queue, port));
    const uint32_t staleBit = 1U << 7;
    assert (!engine.startRecovery (staleBit) && engine.recoveries == 0);
    const uint32_t pending = unsafe ? 0U : 0x20U;
    mmio.is = pending;
    if (unsafe) queue.ahit.publish (~0U);
    port.onAfterUnlockIrq = [&] {
      assert (engine.handleInterrupt () == 0 && !engine.startRecovery (staleBit));
    };
    CompletionRecord held { 0 };
    assert (engine.submit (0, 7, 1000, recordCb, &held));
    assert (mmio.doorbellWrites == 0 && mmio.is == pending && mmio.ie == 0);
    assert (engine.recoveries == 1 && engine.fatalCount == 1 && port.recoveriesScheduled == 1);
    assert (engine.finishRecovery (false, false) == 0 && held.called && held.status == kUfsAsyncFatal && !held.live);
  }
}

static void testSubmissionReadiness ()
{
  for (const uint32_t timer : { 0U, ufsAhitEncode (5) }) {
    for (const uint32_t hcs : { 0x10dU, 0x10eU, timer ? 0x307U : 0x10fU }) {
      const bool ready = hcs == 0x307 || hcs == 0x10f;
      for (const bool recovered : { false, true }) {
        if (ready && recovered) continue;
        FakeMmio mmio;
        FakePort port { mmio };
        UfsSdbQueue<FakeMmio> queue { mmio };
        UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
        queue.ahit.publish (timer);
        mmio.ahit = timer;
        assert (startIrq (queue, port));
        mmio.hcs = hcs;
        assert (!engine.startRecovery (~0U));  // A status-only check can run with the list stopped.
        assert (engine.submitDirect (0, 7, 1000));
        assert (mmio.doorbellWrites == unsigned (ready) && mmio.is == 0);
        assert (engine.isRecovering () == !ready && port.recoveriesScheduled == unsigned (!ready));
        assert (!port.directWakes[0].woken && port.prepared[0] == 0);
        if (!ready) {
          assert (!mmio.db && !mmio.ie && !engine.outstandingMask () && !port.armedDeadline);
          // The reset owner can see HCS recover and a UH arrive after admission sampled the list loss.
          mmio.hcs = 0x10f;
          mmio.is = 0x20;
          assert (queue.ahit.listLostAtSubmit && queue.ahit.fault == UfsFault::None);
          const unsigned hcsReads = mmio.hcsReads;
          assert (engine.submitDirect (1, 9, 1100));
          assert (mmio.hcsReads == hcsReads && !mmio.doorbellWrites && port.recoveriesScheduled == 1);
          if (recovered) {
            // Model the reset owner's consumption, exercised in root_power_ahit.cpp.
            queue.ahit.listLostAtSubmit = false;
            mmio.is = 0;
          }
          assert (engine.finishRecovery (recovered, recovered) == (recovered ? 2U : 0U));
          assert (mmio.doorbellWrites == unsigned (recovered) && engine.isDown () == !recovered);
        }
        if (ready || recovered) {
          const uint32_t doorbells = (1U << 7) | (recovered ? 1U << 9 : 0U);
          assert (mmio.db == doorbells && port.armedDeadline && mmio.ahit == timer && !mmio.timerClears);
          mmio.db = 0;
          mmio.is = kUfsIrqUtrcs;
          assert (engine.handleInterrupt () == (recovered ? 2U : 1U));
        }
        const DirectWakeRecord &wake = port.directWakes[0];
        assert (wake.woken && !wake.live && wake.status == (ready || recovered ? kUfsAsyncOk : kUfsAsyncFatal));
        const DirectWakeRecord &joined = port.directWakes[1];
        if (!ready) assert (joined.woken && !joined.live && joined.status == wake.status);
      }
    }
  }
}

static void testReadinessOnFinalInterruptRead ()
{
  for (const uint32_t hcs : { 0x10dU, 0x10eU }) {
    for (const uint32_t is : { 0U, 0x20U }) {
      FakeMmio mmio;
      FakePort port { mmio };
      UfsSdbQueue<FakeMmio> queue { mmio };
      UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
      queue.ahit.publish (ufsAhitEncode (5));
      mmio.ahit = queue.ahit.active ();
      assert (startIrq (queue, port));
      mmio.is = is;
      mmio.hcsOnIs = hcs;
      assert (engine.submitDirect (0, 7, 1000));
      assert (!mmio.doorbellWrites && !mmio.ie && mmio.is == is && port.recoveriesScheduled == 1);
      assert (!mmio.hcsOnIs && mmio.hcs == hcs && queue.ahit.listLostAtSubmit);
      assert (engine.finishRecovery (false, false) == 0 && !port.directWakes[0].live);
    }
  }
}

static void testReplayCommit ()
{
  // Late events before the write leave every entry unrung. A fault after the write owns a fresh DMA generation.
  enum class Mode { Check, Unsafe, Readback, Sticky, AfterRing, NoStop, EarlierUe, LostAtIs };
  constexpr uint32_t ready = 0xf, local = 0x100, busy = 0x300, error = 0x400, fatalError = 0x500, ucrdy = 8;
  constexpr uint32_t noUtrl = (ready | local) & ~2U, noDevice = (ready | local) & ~1U;
  constexpr uint32_t timer = ufsAhitEncode (5), uh = 0x40, ue = kUfsUicError, mixed = uh | ue;
  constexpr uint32_t valid = 1U << 31, paInit = 1U << 13, generic = valid | 1U;
  const struct ReplayCase {
    UfsFault fault;
    uint32_t hcs = ready, is = 0, active = 0, uecdl = 0;
    Mode mode = Mode::Check;
  } cases[] = {
    { UfsFault::Timer, ready, uh },
    { UfsFault::None, ready, 0, 0, 0, Mode::Unsafe },
    { UfsFault::Timer, ready, 0, 0, 0, Mode::Readback },
    { UfsFault::Timer, ready, 0, 0, 0, Mode::Sticky },
    { UfsFault::None, ready, 0, timer, 0, Mode::AfterRing },
    { UfsFault::None, ready, 0, 0, 0, Mode::NoStop },
    { UfsFault::None, noUtrl, 0, 0, 0, Mode::NoStop },
    { UfsFault::Link, noUtrl },
    { UfsFault::Link, noDevice },
    { UfsFault::Link, noUtrl, 0, timer },
    { UfsFault::Link, noDevice, 0, timer },
    { UfsFault::Link, noUtrl, 0, timer, 0, Mode::LostAtIs },
    { UfsFault::Link, noDevice, uh, timer, 0, Mode::LostAtIs },
    { UfsFault::Link, noDevice, mixed, timer, generic },
    { UfsFault::Timer, ready | busy, 0, timer },
    { UfsFault::Link, ready | busy },
    { UfsFault::Link, ready | error, uh, timer },
    { UfsFault::Link, ready | fatalError, 0, timer },
    { UfsFault::Link, ready & ~ucrdy, 0, timer },
    { UfsFault::Timer, ready & ~ucrdy, uh, timer },
    { UfsFault::Link, ready | busy, mixed, timer, valid | paInit },
    { UfsFault::Timer, ready | busy, mixed, timer, paInit },
    { UfsFault::Link, ready, ue, 0, valid | paInit },
    { UfsFault::Link, ready, ue, timer, valid | paInit },
    { UfsFault::Link, ready, ue, timer, valid | paInit, Mode::EarlierUe },
    { UfsFault::None, ready, ue, 0, 0 },
    { UfsFault::None, ready, ue, 0, generic },
    { UfsFault::None, ready, ue, 0, paInit },
    { UfsFault::None, ready, ue, 0, ~0U },
    { UfsFault::None, ready, ue, timer, 0 },
    { UfsFault::None, ready, ue, timer, generic },
    { UfsFault::None, ready, ue, timer, paInit },
    { UfsFault::None, ready, ue, timer, ~0U },
    { UfsFault::None },
    { UfsFault::None, ready | local },
    { UfsFault::None, ready | local, 0, timer },
  };
  for (const auto &scenario : cases) {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    assert (startIrq (queue, port));
    CompletionRecord takenBack { 0 }, held { 2 };
    assert (engine.submit (0, 1, 1000, recordCb, &takenBack));
    assert (engine.submitDirect (1, 7, 1000));
    assert (!engine.startRecovery (~0U));  // no remaining timer fault, unrelated doorbells still live
    assert (engine.startRecovery (1U << 1) && engine.submit (2, 25, 1000, recordCb, &held));
    const bool stopped = scenario.mode != Mode::NoStop;
    const bool succeeds = stopped && scenario.mode != Mode::Unsafe && scenario.fault == UfsFault::None;
    if (stopped) mmio.db = 0;
    else mmio.hcs = scenario.hcs;
    queue.ahit.publish (scenario.active);
    mmio.ahit = scenario.active;
    mmio.timerSticks = scenario.mode == Mode::Sticky;
    if (scenario.mode == Mode::AfterRing) mmio.faultAfterDoorbell = 0x20U;
    if (scenario.mode == Mode::EarlierUe) {
      mmio.is = ue;
      mmio.uecdl = generic;
      port.lockIrq ();
      assert (!queue.ahit.captureUecdl (queue.readInterruptStatus (), [&] { return mmio.read32 (kUfsUecdlOffset); }));
      port.unlockIrq ();
    }
    port.onPrepareRequeue = [&] {
      if (scenario.mode == Mode::LostAtIs) mmio.hcsOnIs = scenario.hcs;
      else mmio.hcs = scenario.hcs;
      mmio.is = scenario.is;
      mmio.uecdl = scenario.uecdl;
      if (scenario.mode == Mode::Unsafe) queue.ahit.publish (~0U);
      if (scenario.mode == Mode::Readback || scenario.mode == Mode::Sticky)
        mmio.ahit = mmio.timerSticks ? ufsAhitEncode (150) : ~0U;
    };
    unsigned published = 0;
    const unsigned replayed = engine.finishRecovery (true, stopped, [&] (bool ok) {
      assert (port.irqOwner.load () != std::this_thread::get_id ());
      assert (ok == succeeds && !takenBack.called && !held.called && !port.directWakes[1].woken);
      ++published;
    });
    assert (published == 1 && port.prepared[0] == stopped && port.prepared[1] == stopped && port.prepared[2] == 0);
    assert (queue.ahit.fault == scenario.fault);
    assert (mmio.uecdlReads == unsigned ((scenario.is & ue) != 0) + unsigned (scenario.mode == Mode::EarlierUe));
    if (!succeeds) {
      assert (replayed == 0 && mmio.doorbellWrites == 2 && mmio.ie == 0);
      assert (mmio.db == (stopped ? 0U : (1U << 1) | (1U << 7)));
      assert (engine.outstandingMask () == mmio.db);
      assert (mmio.is == scenario.is && queue.ahit.pending == scenario.is);
      assert (queue.ahit.uecdl () == scenario.uecdl);
      assert (queue.ahit.unsafe () == stopped && queue.ahit.timerOnly (0) == (scenario.fault == UfsFault::Timer));
      if (scenario.mode == Mode::Readback || scenario.mode == Mode::Sticky) {
        assert (queue.ahit.unsafe () && mmio.timerClears == 1);
        assert (queue.ahit.observed == (mmio.timerSticks ? ufsAhitEncode (150) : ~0U));
        assert (queue.ahit.cleared == mmio.ahit && mmio.ahit == (mmio.timerSticks ? ufsAhitEncode (150) : 0));
      }
      assert (engine.isDown () && engine.recovered == 0 && engine.requeued == 0);
      assert (takenBack.called && held.called && takenBack.live == !stopped && !held.live);
      assert (port.directWakes[1].woken && port.directWakes[1].live == !stopped);
      assert (takenBack.status == kUfsAsyncFatal && held.status == kUfsAsyncFatal && port.directWakes[1].status == kUfsAsyncFatal);
    } else {
      const uint32_t mask = (1U << 1) | (1U << 7) | (1U << 25);
      assert (replayed == 3 && mmio.doorbellWrites == 3 && mmio.lastDoorbell == mask);
      assert (mmio.db == mask && engine.outstandingMask () == mask && engine.requeued == 2);
      if (scenario.mode != Mode::AfterRing) {
        assert (engine.recovered == 1 && !engine.isDown () && mmio.ie == (kUfsIrqUtrcs | queue.ahit.fatalMask ()));
        assert (mmio.is == scenario.is && !queue.ahit.uecdlSnapshot () && !queue.ahit.pending);
        mmio.db = 0;
        mmio.is |= kUfsIrqUtrcs;
        assert (engine.handleInterrupt () == 3 && engine.drainCompletions () == 2);
        assert (takenBack.called && held.called && port.directWakes[1].woken);
        assert (takenBack.status == kUfsAsyncOk && held.status == kUfsAsyncOk && port.directWakes[1].status == kUfsAsyncOk);
        assert (mmio.is == scenario.is);
        if (scenario.is & ue) {
          CompletionRecord next { 3 };
          assert (engine.submit (3, 3, 1000, recordCb, &next) && engine.startRecovery (1U << 3));
          mmio.db = 0;
          port.onPrepareRequeue = [&] { mmio.uecdl = valid | paInit; };
          assert (engine.finishRecovery (true, true, [&] (bool ok) { assert (!ok && !next.called); }) == 0);
          assert (next.called && next.status == kUfsAsyncFatal && !next.live && engine.isDown ());
          assert (mmio.doorbellWrites == 4 && mmio.ie == 0 && mmio.is == ue && !engine.outstandingMask ());
          assert (mmio.uecdlReads == 2 && queue.ahit.fault == UfsFault::Link && queue.ahit.uecdl () == (valid | paInit));
        }
        continue;
      }
      assert (engine.handleInterrupt () == 0 && engine.recoveries == 2 && port.recoveriesScheduled == 1);
      assert (engine.finishRecovery (false, false) == 0 && engine.isDown ());
      assert (engine.outstandingMask () == mask);
      assert (takenBack.called && held.called && takenBack.live && held.live);
      assert (port.directWakes[1].woken && port.directWakes[1].live);
    }
    assert (!engine.submitDirect (3, 3, 1000));
  }
}

static void testRetryVerdict ()
{
  assert (ufsRetryVerdict (true, false, false, 0, 0) == UfsRetry::Busy);
  assert (ufsRetryVerdict (true, false, false, 0, kUfsBusyWindowUs - 1) == UfsRetry::Busy);
  assert (ufsRetryVerdict (true, false, false, 0, kUfsBusyWindowUs) == UfsRetry::Final);
  assert (ufsRetryVerdict (false, true, false, 0, 0) == UfsRetry::Again);
  assert (ufsRetryVerdict (false, true, false, kUfsRequeueMax, 0) == UfsRetry::Final);
  assert (ufsRetryVerdict (false, true, true, 0, 0) == UfsRetry::Final);
  assert (ufsRetryVerdict (false, false, false, 0, 0) == UfsRetry::Final);
}

struct FakeQosPort {
  uint64_t nowUs = 1000;
  bool active = true;
  bool locked = false;
  int nextHandle = 1;
  int activeHandle = -1;
  uint32_t lastLimit = 0;
  unsigned holdCalls = 0;
  unsigned releaseCalls = 0;
  unsigned lockCalls = 0;
  unsigned armCalls = 0;
  unsigned cancelCalls = 0;
  uint64_t lastDelayUs = 0;

  uint64_t now () const { return nowUs; }
  uint64_t ticks (uint32_t us) const { return us; }
  int hold (uint32_t limitUs)
  {
    assert (locked && activeHandle < 0);
    lastLimit = limitUs;
    ++holdCalls;
    activeHandle = nextHandle++;
    return activeHandle;
  }
  void release (int handle)
  {
    assert (locked && handle == activeHandle);
    ++releaseCalls;
    activeHandle = -1;
  }
  bool wanted () const { return active; }
  void arm (uint64_t delayTicks)
  {
    assert (!locked);
    ++armCalls;
    lastDelayUs = delayTicks;
  }
  void cancel ()
  {
    assert (!locked);
    ++cancelCalls;
  }
  void lock () { assert (!locked); locked = true; ++lockCalls; }
  void unlock () { assert (locked); locked = false; }
};

static void testDisarmSubmitRace ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  engine.reset (32);
  assert (startIrq (queue, port));

  CompletionRecord r0 { 0 }, r1 { 1 }, r2 { 2 };
  assert (engine.submit (0, 0, 1000, recordCb, &r0));
  mmio.db.store (0);
  mmio.is |= kUfsIrqUtrcs;
  assert (engine.handleInterrupt () == 1);
  assert (engine.drainCompletions () == 1);
  assert (port.armedDeadline.load () == 1000);

  std::thread t2;
  const unsigned callsBefore = port.armCalls.load (std::memory_order_acquire);
  port.onBeforeCancel = [&] () {
    t2 = std::thread ([&] () {
      assert (engine.submit (1, 1, 500, recordCb, &r1));
    });
    while ((mmio.db.load (std::memory_order_acquire) & (1U << 1)) == 0) {
      std::this_thread::yield ();
    }
    for (int i = 0; i < 200; ++i) {
      if (port.armCalls.load (std::memory_order_acquire) > callsBefore) break;
      std::this_thread::sleep_for (std::chrono::microseconds (100));
    }
  };

  engine.disarmTimeout ();
  t2.join ();

  // A subsequent later command must not leave the queue un-armed if slot 1's timer was lost.
  assert (engine.submit (2, 2, 600, recordCb, &r2));
  assert (port.armedDeadline.load () != 0 && port.armedDeadline.load () <= 500);
  assert (engine.checkTimeouts (500) == 0 && engine.isRecovering () && port.recoveriesScheduled == 1);
  assert (engine.finishRecovery (false, false) == 0);
  assert (r1.called && r1.status == kUfsAsyncTimeout && r1.live);
  assert (r2.called && r2.status == kUfsAsyncTimeout && r2.live);
}

static void testMixedDeadlineNoLaterOverwrite ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  engine.reset (32);
  assert (startIrq (queue, port));

  CompletionRecord r0 { 0 };
  std::thread t2;
  port.onAfterUnlockIrq = [&] () {
    t2 = std::thread ([&] () {
      assert (engine.submitDirect (1, 1, 200));
    });
    t2.join ();
  };

  assert (engine.submit (0, 0, 30000, recordCb, &r0));
  assert (port.armedDeadline.load () == 200);
  assert (engine.checkTimeouts (200) == 0 && engine.isRecovering ());
  assert (engine.finishRecovery (false, false) == 0);
  assert (port.directWakes[1].woken && port.directWakes[1].status == kUfsAsyncTimeout && port.directWakes[1].live);
  assert (r0.called && r0.status == kUfsAsyncTimeout && r0.live);
}

static void testRecoveryCancelKeepsReplayDeadline ()
{
  FakeMmio mmio;
  FakePort port { mmio };
  UfsSdbQueue<FakeMmio> queue { mmio };
  UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
  assert (startIrq (queue, port));
  assert (engine.submitDirect (0, 0, 1000) && port.armedDeadline == 1000);
  port.clockTick = 300;

  std::thread joining;
  std::atomic<bool> published { false };
  port.onAfterUnlockIrq = [&] {
    joining = std::thread ([&] {
      mmio.db = 0;
      assert (engine.finishRecovery (true, true, [&] (bool ok) {
        assert (ok);
        published.store (true, std::memory_order_release);
      }) == 1);
    });
    // The worker can publish before cancellation, but rearming must wait for the timeout lock.
    if (port.timeoutOwner.load () == std::this_thread::get_id ()) {
      while (!published.load (std::memory_order_acquire)) std::this_thread::yield ();
    } else {
      joining.join ();
    }
  };

  assert (engine.startRecovery ());
  if (joining.joinable ()) joining.join ();
  assert (port.cancelCalls == 1 && port.armCalls == 2 && port.armedDeadline == 1200);
}

static void testTimeoutStressConcurrency ()
{
  for (unsigned round = 0; round < 200; ++round) {
    FakeMmio mmio;
    FakePort port { mmio };
    UfsSdbQueue<FakeMmio> queue { mmio };
    UfsAsyncEngine<UfsSdbQueue<FakeMmio>, FakePort> engine (queue, port);
    engine.reset (32);
    assert (startIrq (queue, port));

    CompletionRecord r0 { 0 }, r1 { 1 }, r2 { 2 };
    std::thread tDisarm ([&] () { engine.disarmTimeout (); });
    std::thread tSlow ([&] () { (void) engine.submit (0, 0, 30000, recordCb, &r0); });
    std::thread tFast ([&] () { (void) engine.submit (1, 1, 200, recordCb, &r1); });
    std::thread tMid ([&] () { (void) engine.submit (2, 2, 1500, recordCb, &r2); });
    tDisarm.join ();
    tSlow.join ();
    tFast.join ();
    tMid.join ();

    assert (engine.outstandingMask () == 0x7U);
    assert (port.armedDeadline.load () == 200);
    assert (engine.checkTimeouts (200) == 0 && engine.isRecovering ());
    assert (engine.finishRecovery (false, true) == 0);
    assert (r1.called && r1.status == kUfsAsyncTimeout && !r1.live);
    assert (r0.called && r2.called);
  }
}

static void testCpuQosLifecycle ()
{
  FakeQosPort port;
  UfsCpuQos q;

  // First command acquires latency hold; second concurrent command takes lockless fast path.
  ufsCpuQosBegin (port, q);
  assert (port.holdCalls == 1 && port.lastLimit == kUfsCpuQosLimitUs && port.activeHandle >= 0);
  const unsigned locksAfterFirst = port.lockCalls;
  ufsCpuQosBegin (port, q);
  assert (port.holdCalls == 1 && port.lockCalls == locksAfterFirst);

  // First command completes while second is still in flight -> no linger timer armed yet.
  port.nowUs += 50;
  ufsCpuQosEnd (port, q);
  assert (port.armCalls == 0 && port.activeHandle >= 0);

  // Last command completes -> arms one-shot 10 ms linger timer.
  port.nowUs += 50;
  ufsCpuQosEnd (port, q);
  assert (port.armCalls == 1 && port.lastDelayUs == kUfsCpuQosLingerUs && port.activeHandle >= 0);

  // New command runs within linger window -> fast path, no re-hold; early timer firing re-arms remaining window.
  port.nowUs += 4000;
  ufsCpuQosBegin (port, q);
  port.nowUs += 100;
  ufsCpuQosEnd (port, q);
  assert (port.holdCalls == 1 && port.armCalls == 1);
  port.nowUs += 2000; // only 2 ms idle since lastIdle, need 8 ms more
  ufsCpuQosTimer (port, q);
  assert (port.releaseCalls == 0 && port.activeHandle >= 0);
  assert (port.armCalls == 2 && port.lastDelayUs == kUfsCpuQosLingerUs - 2000);

  // Timer fires after full linger idle -> releases hold and accounts heldTicks.
  port.nowUs += kUfsCpuQosLingerUs;
  ufsCpuQosTimer (port, q);
  assert (port.releaseCalls == 1 && port.activeHandle < 0 && q.heldTicks > 0);

  // Re-acquires on next burst, then quiesce immediately releases and suppresses holds during sleep.
  port.nowUs += 50000;
  ufsCpuQosBegin (port, q);
  assert (port.holdCalls == 2 && port.activeHandle >= 0);
  ufsCpuQosEnd (port, q);
  ufsCpuQosQuiesce (port, q);
  assert (port.releaseCalls == 2 && port.activeHandle < 0 && port.cancelCalls == 1);

  ufsCpuQosBegin (port, q);
  assert (port.holdCalls == 2 && port.activeHandle < 0); // suppressed while quiesced
  ufsCpuQosEnd (port, q);

  // Resume re-enables holds.
  ufsCpuQosResume (port, q);
  ufsCpuQosBegin (port, q);
  assert (port.holdCalls == 3 && port.activeHandle >= 0);
  ufsCpuQosEnd (port, q);
  ufsCpuQosQuiesce (port, q);
  assert (port.activeHandle < 0);
}

} // namespace

#include "command_faults.h"

int main ()
{
  testTransportLayoutPrdCapacity ();
  testRead10RangeBounds ();
  testSlotPoolAndRecoverySlot ();
  testOutOfOrderAsyncCompletion ();
  testDirectWaitWakeAndRecovery ();
  testOcsInvalidReread ();
  testTimeoutRecoveryAndRequeue ();
  testFatalInterrupt ();
  testIrqSetup ();
  testHibern8Status ();
  testPreSubmitRecoveryOwner ();
  testSubmissionReadiness ();
  testReadinessOnFinalInterruptRead ();
  testReplayCommit ();
  testDisarmSubmitRace ();
  testMixedDeadlineNoLaterOverwrite ();
  testRecoveryCancelKeepsReplayDeadline ();
  testTimeoutStressConcurrency ();
  testRetryVerdict ();
  testCpuQosLifecycle ();
  testCommandFaults ();
  std::printf ("ufs-async-queue: all tests passed\n");
  return 0;
}
