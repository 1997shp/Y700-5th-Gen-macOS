// SPDX-License-Identifier: BSD-2-Clause-Patent
// Production command path with deterministic lock handoffs and a W1C controller.
#include "../BaldurSlotSwitch.h"
#include "../RootUnmap.h"
#include "../TransferPoll.h"
#include "../UfsAhit.h"

namespace command_faults {
#include "../RootDiagnostics.h"

#define NATIVE_UFS_DATA_WRITES 1

using IOReturn = int;
enum : IOReturn {
  kIOReturnSuccess, kIOReturnBadArgument, kIOReturnNotReady, kIOReturnBusy, kIOReturnIOError,
  kIOReturnTimeout, kIOReturnUnsupported, kIOReturnNotWritable, kIOReturnError
};
enum { kMicrosecondScale = 1, THREAD_UNINT = 0 };

struct IOLock {
  bool held = false;
  std::function<void (void *)> onSleep;
  std::vector<void *> wakes;
};

static void IOLockLock (IOLock *lock) { assert (!lock->held); lock->held = true; }
static void IOLockUnlock (IOLock *lock) { assert (lock->held); lock->held = false; }
static void IOLockSleep (IOLock *lock, void *channel, int)
{
  auto onSleep = std::move (lock->onSleep);
  assert (onSleep);
  IOLockUnlock (lock);
  onSleep (channel);
  IOLockLock (lock);
}
static void IOLockWakeup (IOLock *lock, void *channel, bool)
{
  assert (lock->held);
  lock->wakes.push_back (channel);
}

static IOLock gTestLock;
static uint64_t gTicks = 0;
static uint64_t mach_absolute_time () { return ++gTicks; }
static void clock_interval_to_deadline (uint32_t us, uint32_t, uint64_t *deadline) { *deadline = gTicks + us; }
static uint64_t hostMicros (uint64_t ticks) { return ticks; }
static void IODelay (unsigned us) { gTicks += us; }
static void IOSleep (unsigned ms) { gTicks += 1000U * ms; }
static const void *gWatchCache = nullptr;
static unsigned gWatchedCacheCalls = 0;
static void cacheCivac (const void *p, size_t) { if (p == gWatchCache) ++gWatchedCacheCalls; }
static void cacheClean (const void *p, size_t n) { cacheCivac (p, n); }
static void cacheInvalidate (const void *p, size_t n) { cacheCivac (p, n); }
static void ufsCoherentRelease () {}
static void ufsCoherentAcquire () {}

static constexpr uint64_t kDmaBase = 0x10000000U, kClientPhys = 0x20000000U;
alignas (4096) static uint8_t gMemory[kDmaBytes], gBorrowed[kDataMax + 4096], gProbe[4096];

struct Host {
  uintptr_t hc = 1;
  uint8_t *virt = gMemory;
  uint64_t phys = kDmaBase;
  bool ready = true, down = false;
};
static Host gHost;
static bool gOwner = false;
static UfsRootDiagnostics gRootDiagnostic;
static uint64_t gDmaLimit = 1ULL << 32;

struct UfsSlot;
struct CommandMmio {
  uint32_t timer = 0, is = 0, db = 0, ie = 0;
  uint32_t hcs = 0xf, hcsOnAck = 0, hcsOnFinalIs = 0;
  uint32_t faultOnAck = 0, faultOnRing = 0;
  uint32_t uecdl = 0;
  bool complete = false, dropDb = false, ackedCompletion = false;
  uint64_t lastDma = 0;
  unsigned rings = 0, uecdlReads = 0;

  uint32_t read32 (unsigned offset)
  {
    switch (offset) {
      case 0x18: return timer;
      case 0x20:
        if (ackedCompletion && hcsOnFinalIs) {
          hcs = hcsOnFinalIs;
          hcsOnFinalIs = 0;
        }
        return is;
      case 0x24: return ie;
      case 0x30: return hcs;
      case kUfsUecdlOffset: {
        ++uecdlReads;
        const uint32_t code = uecdl;
        uecdl = 0;
        return code;
      }
      case 0x58: return db;
      default: assert (false); return 0;
    }
  }
  void completeTransfer (const UfsSlot &slot);
  void write32 (unsigned offset, uint32_t value);
};
static CommandMmio gMmio;
static UfsSdbQueue<CommandMmio> gQueue { gMmio };

struct CommandPort {
  bool irqLocked = false, timeoutLocked = false;
  unsigned scheduledRecovery = 0;
  int directStatus = kUfsAsyncIoError;
  uint32_t directOcs = kUfsOcsInvalid;
  bool directLive = false;
  void lockIrq () { assert (!irqLocked); irqLocked = true; }
  void unlockIrq () { assert (irqLocked); irqLocked = false; }
  void lockTimeout () { assert (!timeoutLocked); timeoutLocked = true; }
  void unlockTimeout () { assert (timeoutLocked); timeoutLocked = false; }
  void armTimeout (uint64_t) {}
  void cancelTimeout () {}
  uint64_t now () { return mach_absolute_time (); }
  uint32_t readOcs (unsigned index);
  void scheduleDelivery (unsigned) { assert (!irqLocked); }
  void scheduleRecovery () { assert (!irqLocked); ++scheduledRecovery; }
  void prepareRequeue (unsigned index);
  void wakeDirect (unsigned, int status, uint32_t ocs, bool live)
  {
    assert (!irqLocked);
    directStatus = status;
    directOcs = ocs;
    directLive = live;
  }
};
static CommandPort gPort;
static UfsAsyncEngine<UfsSdbQueue<CommandMmio>, CommandPort> gEngine { gQueue, gPort };

struct UfsPrd;
static uint32_t read32 (uintptr_t, unsigned offset) { return gMmio.read32 (offset); }
static void hostWrite (unsigned offset, uint32_t value) { gMmio.write32 (offset, value); }
static UfsAhit &hostAhit () { return gQueue.ahit; }
static bool hostCaptureUecdl (uint32_t is, bool recheck)
{
  assert (gTestLock.held);
  return hostAhit ().captureUecdl (is, [] { return read32 (gHost.hc, kUfsUecdlOffset); }, recheck);
}
static void hostUicFault (uint32_t, uint32_t) { assert (false); } // Timer handoff is exercised by root_power_ahit.cpp.
static bool hostRecoverOwner () { return gOwner; }
static bool hostInterruptMode () { return gQueue.irqReady && !hostRecoverOwner (); }
static bool hostAsyncDown () { return gEngine.isDown (); }
static bool hostAsyncRecovering () { return gEngine.isRecovering (); }
static bool hostRecoverFault (const char *, uint32_t bit)
{
  (void) gEngine.startRecovery (bit);
  return !hostAsyncDown ();
}
static bool hostAsyncSubmit (const UfsSlot &, uint64_t, UfsAsyncCallback, void *);
static bool hostAsyncSubmitDirect (const UfsSlot &, uint64_t);
static void hostAsyncWaitDirect (unsigned, int *status, uint32_t *ocs, bool *live)
{
  gEngine.handleInterrupt ();
  *status = gPort.directStatus;
  *ocs = gPort.directOcs;
  *live = gPort.directLive;
}
static IOReturn recordTransport (IOReturn value, uint32_t ocs)
{
  gRootDiagnostic.result = static_cast<uint32_t> (value);
  gRootDiagnostic.ocs = ocs;
  return value;
}
static void hostRequeueLater (unsigned) { assert (false); }
static void hostCpuQosBegin () {}
static void hostCpuQosEnd () {}
static void hostAccountStoreOp (bool, uint64_t) {}
static void hostDmaCleanPhys (const UfsPrd *, unsigned) {}
static void hostDmaCivacPhys (const UfsPrd *, unsigned) {}
static void hostDmaInvalPhys (const UfsPrd *, unsigned) {}
static unsigned storeMode () { return 2; }

#include "../RootCommands.h"

#undef NATIVE_UFS_DATA_WRITES

static uint32_t descriptorOcs (const UfsSlot &slot)
{
  return reinterpret_cast<uint32_t *> (slot.utrd)[2] & 0xff;
}
uint32_t CommandPort::readOcs (unsigned index) { return descriptorOcs (ufsSlot (index)); }
void CommandPort::prepareRequeue (unsigned index) { hostPrepareRequeue (index); }

static bool hostAsyncSubmit (const UfsSlot &slot, uint64_t deadline, UfsAsyncCallback cb, void *ctx)
{
  return gEngine.submit (slot.index, slot.entry, deadline, cb, ctx);
}
static bool hostAsyncSubmitDirect (const UfsSlot &slot, uint64_t deadline)
{
  return gEngine.submitDirect (slot.index, slot.entry, deadline);
}

static const UfsSlot *gResetSlot = nullptr;

void CommandMmio::completeTransfer (const UfsSlot &slot)
{
  reinterpret_cast<uint32_t *> (slot.utrd)[2] = 0;
  uint8_t *rsp = slot.ucd + kRspOffset;
  rsp[0] = slot.ucd[0] ? 0x21 : 0x20;
  rsp[2] = slot.ucd[2];
  rsp[3] = slot.ucd[3];
  if (lastDma == slot.dataPhys) memset (slot.data, 0xa5, kDataMax);
  is |= kUfsIrqUtrcs;
  db &= ~slot.bit;
}

void CommandMmio::write32 (unsigned offset, uint32_t value)
{
  if (offset == 0x20) {
    is = (is & ~value) | faultOnAck;
    faultOnAck = 0;
    ackedCompletion = value & kUfsIrqUtrcs;
    if (hcsOnAck) hcs = hcsOnAck;
    hcsOnAck = 0;
  } else if (offset == 0x24) {
    if (value) assert (hostInterruptMode ());
    ie = value;
  } else {
    assert (offset == 0x58 && value && !(value & db));
    ++rings;
    db |= value;
    is |= faultOnRing;
    for (unsigned i = 0; i < gSlotPool.count; ++i) {
      const UfsSlot slot = gResetSlot ? *gResetSlot : ufsSlot (i);
      if (!(value & slot.bit)) continue;
      if (reinterpret_cast<uint32_t *> (slot.utrd)[7] & 0xffff) {
        const auto *prdt = reinterpret_cast<const uint32_t *> (slot.ucd + kPrdtOffset);
        lastDma = uint64_t (prdt[1]) << 32 | prdt[0];
      }
      if (complete) completeTransfer (slot);
    }
    if (dropDb) db &= ~value;
  }
}

static UfsPrd gPrds[kSlots][kMaxPrds];

static void reset (unsigned count = 1, bool irq = false, uint32_t ahit = 0)
{
  gTestLock = {};
  gHost = {};
  gOwner = false;
  gRootDiagnostic = {};
  gMmio = {};
  gMmio.timer = ahit;
  gPort = {};
  gQueue.irqReady = irq;
  gQueue.ahit = {};
  hostAhit ().publish (ahit);
  gEngine.reset (count);
  gPolledOutstanding = 0;
  gHostHeld = false;
  gHoldWaits = 0;
  gZeroCopy = true;
  gWatchCache = nullptr;
  gWatchedCacheCalls = 0;
  gResetSlot = nullptr;
  gSlotPrds = gPrds;
  hostSlotGeometryRegionA (count);
  hostSlotsInit (count, &gTestLock);
  gAllowedData = { 1, 2048 };
  gStoreRegionFirst = 1;
  gStoreRegionBlocks = 2048;
  gStoreUnmapFloor = 1;
  memset (gMemory, 0, kDmaBytes);
  memset (gBorrowed, 0x5a, sizeof (gBorrowed));
}

static void failLocked ()
{
  IOLockLock (&gTestLock);
  hostFailLocked ();
  IOLockUnlock (&gTestLock);
}

struct Segments {
  unsigned calls = 0;
  uint64_t operator() (uint64_t at, uint64_t *length)
  {
    ++calls;
    *length = 4096;
    return kClientPhys + at;
  }
};

struct StoreResult {
  unsigned calls = 0;
  int ok = -1;
  bool live = false;
  static void complete (void *ctx, int ok, bool live)
  {
    assert (!gTestLock.held);
    auto &r = *static_cast<StoreResult *> (ctx);
    ++r.calls;
    r.ok = ok;
    r.live = live;
  }
};

static void testAdmission ()
{
  reset ();
  UfsSlot held, first, second;
  assert (hostSlotTake (&held));
  void *firstWait = nullptr, *secondWait = nullptr;
  gTestLock.onSleep = [&] (void *channel) {
    firstWait = channel;
    gTestLock.onSleep = [&] (void *next) {
      secondWait = next;
      gHostHeld = true;
      gTestLock.onSleep = [&] (void *hold) {
        assert (hold == &gHostHeld && gSlotWaitHead && gSlotWaitTail);
        failLocked ();
        // A slot returns while both detached FIFO waiters and the hold
        // waiter still have their stack frames. No new grant is allowed.
        hostSlotGive (held);
        UfsSlot late;
        unsigned batch = 0;
        assert (!hostSlotTake (&late) && !hostSlotTryTakeBatch (1, &batch));
        assert (gSlotPool.isIdle () && !gSlotWaitHead && !gSlotWaitTail);
      };
      UfsSlot waiting;
      assert (!hostSlotTake (&waiting));
    };
    assert (!hostSlotTake (&second));
  };
  assert (!hostSlotTake (&first));
  unsigned index = 0;
  assert (hostSlotTryTakeBatch (1, &index) == 0);
  assert (firstWait != secondWait);
  const std::vector<void *> expected { &gHostHeld, firstWait, secondWait };
  assert (gTestLock.wakes == expected);
  assert (!gSlotWaitHead && !gSlotWaitTail && gSlotPool.isIdle () && gHoldWaits == 1 && !gMmio.rings);

  reset ();
  assert (hostSlotTake (&held));
  gTestLock.onSleep = [&] (void *channel) {
    hostSlotGive (held);
    assert (gSlotPool.busy == 1 && !gSlotPool.isIdle ());
    assert (gTestLock.wakes.back () == channel);
    failLocked ();
  };
  assert (!hostSlotTake (&first));
  assert (gSlotPool.isIdle () && !gSlotWaitHead && !gSlotWaitTail);

  reset (3, true);
  gHostHeld = true;
  Segments segments;
  StoreResult result;
  assert (hostStoreSubmitPagesBatchAsync (false, false, 1, 1, segments, 0, StoreResult::complete, &result) == -1);
  gTestLock.onSleep = [&] (void *channel) {
    assert (channel == &gHostHeld);
    failLocked ();
  };
  assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnNotReady);
  assert (gHoldWaits == 1 && gTestLock.wakes == std::vector<void *> { &gHostHeld });
  assert (!hostSlotTake (&first));
  assert (hostStoreSubmitAsync (false, false, 1, 1, gBorrowed, StoreResult::complete, &result) == kIOReturnNotReady);
  assert (hostStoreSubmitPagesBatchAsync (false, false, 1, 1, segments, 0, StoreResult::complete, &result) == 0);
  assert (!segments.calls && !result.calls && !gMmio.rings && gSlotPool.isIdle ());

  reset (3, true);
  gSlotLock = nullptr;
  assert (!hostSlotTake (&first));
  assert (hostStoreSubmitPagesBatchAsync (false, false, 1, 1, segments, 0, StoreResult::complete, &result) == 0);
  assert (!segments.calls && !result.calls && !gMmio.rings);
}

static void testPolling ()
{
  const uint32_t armed = ufsAhitEncode (5);
  for (const uint32_t fault : { 0x20U, 0x40U, 0x60U }) {
    reset (1, false, armed);
    gMmio.is = fault;
    const UfsSlot slot = ufsSlot (0);
    memset (slot.ucd, 0x33, kUcdStride);
    assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnNotReady);
    assert (slot.ucd[0] == 0x33 && !gMmio.rings && !gPolledOutstanding);
    assert (gHost.down && !gHost.ready && gHostHeld && gMmio.is == fault && !gEngine.recoveries);

    reset (1, false, armed);
    gMmio.faultOnAck = fault;
    assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnNotReady);
    assert (!gMmio.rings && !gPolledOutstanding && gHost.down && gMmio.is == fault);

    reset (1, false, armed);
    gMmio.faultOnRing = fault;
    gMmio.complete = true;
    assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnIOError);
    assert (gRootDiagnostic.ocs == 0 && !gPolledOutstanding && gSlotPool.isIdle ());
    assert (gHost.down && gMmio.is == (fault | kUfsIrqUtrcs) && gBorrowed[0] == 0x5a);
  }

  reset (1, false, ~0U);
  assert (hostNop () == kIOReturnNotReady);
  assert (gHost.down && !gMmio.rings && !gEngine.recoveries);

  reset (1, true);
  gOwner = true;
  IOLockLock (&gTestLock);
  const UfsSlot normal = ufsSlot (0);
  memset (normal.utrd, 0x69, 32);
  memset (normal.ucd, 0x96, kUcdStride);
  const auto normalUtrd = std::vector<uint8_t> (normal.utrd, normal.utrd + 32);
  const auto normalUcd = std::vector<uint8_t> (normal.ucd, normal.ucd + kUcdStride);
  UfsSlot recovery = hostRecoverySlot ();
  assert (ufsRecoveryList (recovery, 1) == kDmaBase + 1024);
  assert (recovery.utrd == gMemory + 1024 && recovery.ucd == gMemory + 2048 && recovery.ucdPhys == kDmaBase + 2048);
  gResetSlot = &recovery;
  gMmio.complete = true;
  assert (hostNopOn (recovery, 500) == kIOReturnSuccess && !gPolledOutstanding);
  assert (!memcmp (normal.utrd, normalUtrd.data (), normalUtrd.size ()));
  assert (!memcmp (normal.ucd, normalUcd.data (), normalUcd.size ()));

  gMmio.complete = false;
  gMmio.faultOnRing = 0x40;
  gMmio.dropDb = true;
  assert (hostNopOn (recovery, 500) == kIOReturnIOError);
  assert (!gHost.down && !gEngine.recoveries && hostSlotOwnedByPoll (recovery));
  const auto before = std::vector<uint8_t> (recovery.ucd, recovery.ucd + kPrdtOffset + 16);
  gMmio.is = 0;
  assert (hostNopOn (recovery, 500) == kIOReturnNotReady);
  assert (!gMmio.db && gMmio.rings == 2 && descriptorOcs (recovery) == 15);
  assert (!memcmp (recovery.ucd, before.data (), before.size ()));
  assert (!memcmp (normal.utrd, normalUtrd.data (), normalUtrd.size ()));
  assert (!memcmp (normal.ucd, normalUcd.data (), normalUcd.size ()));
  gResetSlot = nullptr;
  IOLockUnlock (&gTestLock);
}

static void testPollingPaInit ()
{
  constexpr uint32_t paInit = 0x80002000U;
  for (bool owner : { false, true }) {
    for (bool beforeRing : { false, true }) {
      for (uint32_t event : { kUfsUicError, kUfsUicError | 0x20U }) {
        for (uint32_t dl : { 0U, 0x80000001U, 0x00002000U, ~0U, paInit }) {
          reset (1, owner, owner ? 0 : ufsAhitEncode (5));
          gMmio.complete = true;
          gMmio.uecdl = dl;
          if (beforeRing) gMmio.faultOnAck = event;
          else gMmio.faultOnRing = event;
          const UfsSlot slot = owner ? hostRecoverySlot () : ufsSlot (0);
          if (owner) {
            IOLockLock (&gTestLock);
            gOwner = true;
            gResetSlot = &slot;
          }
          const IOReturn result = owner ? hostNopOn (slot, 500) : hostRead4k (0, 1, 1, gBorrowed);
          if (owner) {
            gResetSlot = nullptr;
            gOwner = false;
            IOLockUnlock (&gTestLock);
          }
          const bool physical = dl == paInit;
          const bool timerFault = event & kUfsHibern8;
          const bool failed = timerFault || physical;
          const bool blocked = beforeRing && failed;
          assert (result == (blocked ? kIOReturnNotReady : failed ? kIOReturnIOError : kIOReturnSuccess));
          assert (hostAhit ().paInit () == physical && hostAhit ().timerOnly (gMmio.is) == (timerFault && !physical));
          assert (gHost.down == (!owner && failed) && !gEngine.recoveries);
          assert (gMmio.rings == unsigned (!blocked) && !gPolledOutstanding);
          assert (gMmio.is == (event | (blocked ? 0U : kUfsIrqUtrcs)));
          assert (gMmio.uecdlReads == (beforeRing && !failed ? 2U : 1U));
          assert (gRootDiagnostic.ocs == (blocked ? kUfsOcsInvalid : 0U));
        }
      }
    }
  }
}

static void testPollingReadiness ()
{
  enum class Sample { BeforeCommand, OnAck, OnInterruptRead };
  for (const uint32_t timer : { 0U, ufsAhitEncode (5) }) {
    for (const uint32_t hcs : { 0x10dU, 0x10eU, timer ? 0x307U : 0x10fU }) {
      const bool ready = hcs == 0x307 || hcs == 0x10f;
      for (const Sample sample : { Sample::BeforeCommand, Sample::OnAck, Sample::OnInterruptRead }) {
        reset (1, false, timer);
        gMmio.complete = true;
        if (sample == Sample::BeforeCommand) gMmio.hcs = hcs;
        else if (sample == Sample::OnAck) gMmio.hcsOnAck = hcs;
        else gMmio.hcsOnFinalIs = hcs;
        const UfsSlot slot = ufsSlot (0);
        slot.ucd[0] = 0x33;
        assert (hostRead4k (0, 1, 1, gBorrowed) == (ready ? kIOReturnSuccess : kIOReturnNotReady));
        assert (!gTestLock.held && !gPort.irqLocked && !gEngine.recoveries);
        assert (gMmio.rings == unsigned (ready) && !gMmio.db && !gPolledOutstanding && gSlotPool.isIdle ());
        assert (gHost.down == !ready && gHost.ready == ready && gHostHeld == !ready);
        assert (!gMmio.hcsOnFinalIs && gMmio.is == (ready ? kUfsIrqUtrcs : 0U) && gMmio.timer == timer);
        if (!ready) {
          assert (hostAhit ().unsafe () && hostAhit ().fault == UfsFault::Link);
          if (sample == Sample::BeforeCommand) assert (slot.ucd[0] == 0x33);
        }
      }
      if (timer && !ready) {
        reset (1, false, timer);
        gMmio.hcsOnFinalIs = hcs;
        gMmio.faultOnAck = 0x20;
        assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnNotReady);
        assert (gHost.down && !gMmio.rings && gMmio.is == 0x20 && !hostAhit ().timerOnly (gMmio.is));
      }
    }
  }

  reset ();
  hostAhit ().awaitingList = true;
  gMmio.hcs = 0x10d;
  assert (hostNop () == kIOReturnNotReady && !gMmio.rings);
  assert (gHost.ready && !gHost.down && !hostAhit ().unsafe () && !gEngine.recoveries);
}

static void testBatchDuringResetNop ()
{
  enum class Outcome { Recovered, SameList, FailedStop };
  for (const auto outcome : { Outcome::Recovered, Outcome::SameList, Outcome::FailedStop }) {
    reset (1, true);
    const bool sameList = outcome == Outcome::SameList;
    const bool failedStop = outcome == Outcome::FailedStop;
    const UfsSlot normal = ufsSlot (0);
    UfsSlot nop = hostRecoverySlot ();
    if (!sameList) assert (ufsRecoveryList (nop, 1));
    assert (nop.bit == normal.bit && (nop.utrd == normal.utrd) == sameList);
    uint64_t deadline = 0;
    uint32_t ocs = kUfsOcsInvalid;
    std::vector<uint8_t> nopUtrd, nopUcd;
    auto segments = [&] (uint64_t at, uint64_t *length) {
      assert (gSlotPool.busy == 1 && !gSlotPool.freeMask && !gMmio.rings && !normal.ucd[0]);
      gMmio.is = 0x10000U;
      assert (!gEngine.handleInterrupt () && gEngine.isRecovering () && gPort.scheduledRecovery == 1);
      gMmio.is = 0; // The initial HCE stop and restart cleared the IRQ fault.

      // Hand off from the admitted batch to the recovery owner, then resume the batch while the NOP is live.
      IOLockLock (&gTestLock);
      gOwner = true;
      gResetSlot = &nop;
      gMmio.dropDb = failedStop;
      assert (hostClearUcd (nop));
      nop.ucd[3] = 1;
      assert (hostIssue (nop, 0, 0, 500, &deadline, &ocs) == kIOReturnSuccess);
      assert (gPolledOutstanding && descriptorOcs (nop) == kUfsOcsInvalid && gMmio.rings == 1);
      nopUtrd.assign (nop.utrd, nop.utrd + 32);
      nopUcd.assign (nop.ucd, nop.ucd + kPrdtOffset + 16);
      gOwner = false;
      IOLockUnlock (&gTestLock);
      *length = 4096;
      return kClientPhys + at;
    };
    StoreResult result;
    const int submitted = hostStoreSubmitPagesBatchAsync (true, true, 13, 1, segments, 4096, StoreResult::complete, &result);
    assert (submitted == (sameList ? 0 : 1));
    assert (hostPolledOutstandingMask () == nop.bit && hostSlotOwnedByPoll (nop));
    assert (hostSlotOwnedByPoll (normal) == sameList);
    assert (!result.calls && gMmio.rings == 1 && gEngine.heldSubmits == unsigned (!sameList));
    assert (!gEngine.outstandingMask () && gSlotPool.isIdle () == sameList);
    assert (!memcmp (nop.utrd, nopUtrd.data (), nopUtrd.size ()) && !memcmp (nop.ucd, nopUcd.data (), nopUcd.size ()));

    IOLockLock (&gTestLock);
    gOwner = true;
    if (failedStop) {
      gMmio.is = 0x10000U;
      assert (hostAwait (nop, 0, 0, deadline, &ocs) == kIOReturnIOError);
      assert (gPolledOutstanding && !gMmio.db && descriptorOcs (nop) == kUfsOcsInvalid);
    } else {
      gMmio.completeTransfer (nop);
      assert (hostAwait (nop, 0, 0, deadline, &ocs) == kIOReturnSuccess && !gPolledOutstanding);
      assert (hostResponseHeader (nop, 0x20, 0, 1) == kIOReturnSuccess);
    }
    gResetSlot = nullptr;
    gOwner = false;
    IOLockUnlock (&gTestLock);

    gMmio.complete = true;
    const unsigned rung = gEngine.finishRecovery (!failedStop, true, [&] (bool ok) {
      assert (ok == !failedStop);
      if (!ok) failLocked ();
    });
    assert (rung == unsigned (!sameList && !failedStop));
    if (failedStop) {
      assert (gHost.down && gPolledOutstanding && gMmio.rings == 1);
      assert (hostPolledOutstandingMask () == nop.bit && hostSlotOwnedByPoll (nop) && !hostSlotOwnedByPoll (normal));
      assert (result.calls == 1 && !result.ok && !result.live && gSlotPool.isIdle ());
    } else if (sameList) {
      assert (gMmio.rings == 1 && !result.calls && gSlotPool.isIdle ());
    } else {
      assert (gMmio.rings == 2 && !gMmio.db && gMmio.lastDma == kClientPhys + 4096 && !result.calls);
      assert (normal.ucd[0] == 1 && normal.ucd[1] == 0x20 && normal.ucd[16] == 0x2a && normal.ucd[17] == 0x08);
      assert (loadBe32 (normal.ucd + 18) == 13 && normal.ucd[24] == 1);
      assert (gEngine.handleInterrupt () == 1 && gEngine.drainCompletions () == 1);
      assert (result.calls == 1 && result.ok == 1 && !result.live && gSlotPool.isIdle () && gMmio.rings == 2);
    }
  }
}

static void testBorrowedDma ()
{
  for (uint32_t timer : { 0U, ufsAhitEncode (5) }) {
    const uint32_t fault = timer ? 0x20U : 0x10000U;
    for (const unsigned op : { 0U, 1U, 2U }) {
      reset (1, false, timer);
      gMmio.faultOnRing = fault;
      gMmio.dropDb = true;
      gWatchCache = gBorrowed;
      IOReturn result;
      if (op == 0) {
        result = hostRead4k (0, 1, 1, gBorrowed);
      } else if (op == 1) {
        result = hostWrite4k (0, 1, 1, gBorrowed);
      } else {
        assert (hostLun4GptWriteArm ({ 1, 2, 99, 100, 1 }));
        result = hostWriteLun4Gpt4k (1, 1, gBorrowed);
        hostLun4GptWriteDisarm ();
      }
      const UfsSlot slot = ufsSlot (0);
      assert (result == kIOReturnIOError && gMmio.rings == 1 && gMmio.lastDma == slot.dataPhys);
      assert (gPolledOutstanding == slot.bit && !gSlotPool.freeMask && gSlotPool.busy == 1);
      assert (!gMmio.db && gHost.down && !gHost.ready && gMmio.is == fault);
      assert (!gWatchedCacheCalls && gBorrowed[0] == 0x5a);
      if (op) assert (!memcmp (slot.data, gBorrowed, 4096));
      const auto before = std::vector<uint8_t> (slot.ucd, slot.ucd + kUcdStride);
      assert (hostRead4k (0, 1, 1, gBorrowed) == kIOReturnNotReady);
      assert (hostNop () == kIOReturnNotReady);
      assert (hostNopOn (hostRecoverySlot (), 500) == kIOReturnNotReady);
      assert (gMmio.rings == 1 && !memcmp (slot.ucd, before.data (), before.size ()));
    }
  }

  reset ();
  gMmio.complete = true;
  assert (hostRead4k (0, 1, kDataMax / 4096 + 1, gBorrowed) == kIOReturnSuccess);
  assert (gMmio.rings == 2 && gBorrowed[0] == 0xa5 && gBorrowed[kDataMax] == 0xa5);

  reset ();
  gMmio.faultOnRing = 0x10000U;
  gWatchCache = gProbe;
  assert (!hostProbeSnoop (gProbe, kClientPhys, gBorrowed, nullptr, [] { return false; }));
  assert (gHost.down && gPolledOutstanding == 1U && !gWatchedCacheCalls);
}

static void testOtherCallers ()
{
  uint32_t out = 0, scsi = 0;
  const uint8_t cdb[] = { 0x12 };
  Segments segments;
  for (int op = 0; op < 6; ++op) {
    reset ();
    gMmio.faultOnRing = 0x10000U;
    bool live = false;
    IOReturn status;
    switch (op) {
      case 0: status = hostQueryReadAttr (2, &out); break;
      case 1: status = hostSyncCache (); break;
      case 2: status = hostUnmap4k (2, 1, &scsi); break;
      case 3: status = hostScsiReadShort (0, cdb, sizeof (cdb), 4096, gBorrowed, &out, &scsi); break;
      case 4: status = hostReadSegments (0, 1, 1, segments, 0, gDmaLimit, &live); assert (live); break;
      default: status = hostQueryRead (3, 2, &out); break;
    }
    assert (status == kIOReturnIOError && gMmio.rings == 1 && gPolledOutstanding == 1U);
    if (op != 5) assert (!gSlotPool.freeMask && gSlotPool.busy == 1);
    assert (hostScsi (0, cdb, sizeof (cdb), false, 0, 500, &scsi) == kIOReturnNotReady);
    assert (gMmio.rings == 1);
  }
}

static void testAsyncDma ()
{
  reset (3, true, ufsAhitEncode (150));
  StoreResult staged;
  assert (hostStoreSubmitAsync (false, false, 1, kDataMax / 4096 + 1, gBorrowed, StoreResult::complete, &staged) ==
          kIOReturnUnsupported);
  gMmio.faultOnRing = 0x40;
  assert (hostStoreSubmitAsync (false, false, 1, 1, gBorrowed, StoreResult::complete, &staged) == kIOReturnSuccess);
  assert (gMmio.lastDma == ufsSlot (0).dataPhys);
  gEngine.handleInterrupt ();
  assert (gEngine.isRecovering () && gPort.scheduledRecovery == 1 && !staged.calls);
  assert (gEngine.outstandingMask () == ufsSlot (0).bit);
  gEngine.finishRecovery (false, false, [] (bool ok) { assert (!ok); failLocked (); });
  gEngine.drainCompletions ();
  assert (staged.calls == 1 && !staged.ok && staged.live && gBorrowed[0] == 0x5a);
  assert (gSlotPool.busy == 1 && !(gSlotPool.freeMask & 1U) && gMmio.rings == 1);
  assert (gEngine.outstandingMask () == ufsSlot (0).bit);

  reset (1, true, ufsAhitEncode (5));
  StoreResult direct;
  Segments segments;
  gZeroCopy = false;
  assert (hostStoreSubmitPagesBatchAsync (false, false, 1, 1, segments, 0, StoreResult::complete, &direct) == -1);
  assert (!segments.calls && !gMmio.rings);
  gZeroCopy = true;
  gMmio.dropDb = true;
  assert (hostStoreSubmitPagesBatchAsync (false, false, 1, 1, segments, 0, StoreResult::complete, &direct) == 1);
  assert (gMmio.lastDma == kClientPhys);
  // The completion ack races a new UH bit. DB=0 with OCS still invalid leaves the client pages owned.
  gMmio.is = kUfsIrqUtrcs;
  gMmio.faultOnAck = 0x20;
  assert (gEngine.handleInterrupt () == 0);
  assert (gEngine.isRecovering () && !gMmio.db && gMmio.is == 0x20 && gEngine.outstandingMask () == ufsSlot (0).bit);
  gEngine.finishRecovery (false, false, [] (bool ok) { assert (!ok); failLocked (); });
  gEngine.drainCompletions ();
  assert (direct.calls == 1 && !direct.ok && direct.live && gSlotPool.busy == 1);

  reset (3, true, ufsAhitEncode (5));
  StoreResult rejected;
  gMmio.is = 0x60;
  assert (hostStoreSubmitAsync (false, false, 1, 1, gBorrowed, StoreResult::complete, &rejected) == kIOReturnSuccess);
  assert (gEngine.recoveries == 1 && gEngine.isRecovering () && !gMmio.rings && !rejected.calls);
  gEngine.finishRecovery (false, false, [] (bool ok) { assert (!ok); failLocked (); });
  gEngine.drainCompletions ();
  assert (rejected.calls == 1 && !rejected.ok && !rejected.live && gSlotPool.isIdle ());

  // The delayed BUSY worker must finish without preparing or reissuing when a terminal failure intervenes.
  reset (3, true);
  UfsSlot slot;
  assert (hostSlotTake (&slot));
  StoreResult delayed;
  UfsAsyncStoreReq &req = gAsyncStoreReqs[slot.index];
  req = {};
  req.slot = slot;
  req.cb = StoreResult::complete;
  req.ctx = &delayed;
  failLocked ();
  hostStoreAsyncRetry (&req);
  assert (delayed.calls == 1 && !delayed.ok && !delayed.live && !gMmio.rings && gSlotPool.isIdle ());
}
} // namespace command_faults

static void testCommandFaults ()
{
  command_faults::testAdmission ();
  command_faults::testPolling ();
  command_faults::testPollingPaInit ();
  command_faults::testPollingReadiness ();
  command_faults::testBatchDuringResetNop ();
  command_faults::testBorrowedDma ();
  command_faults::testOtherCallers ();
  command_faults::testAsyncDma ();
}
