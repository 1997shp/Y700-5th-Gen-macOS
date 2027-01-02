// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests for UFSHCI AHIT encoding and the production timer, UIC and power paths.
#include <cassert>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <vector>

#include "BaldurSlotSwitch.h"
#include "RootDiagnostics.h"
#include "RootTransportLayout.h"
#include "RootUnmap.h"
#include "TransferPoll.h"
#include "UfsAhit.h"
#include "UfsAsyncQueue.h"
#include "UfsReset.h"

namespace {

constexpr unsigned kCap = 0x00, kAhit = 0x18, kIs = 0x20, kIe = 0x24, kHcs = 0x30, kHce = 0x34;
constexpr unsigned kUecdl = 0x3c;
constexpr unsigned kUtrlba = 0x50, kUtrlbau = 0x54, kDoorbell = 0x58, kUtrlrsr = 0x60;
constexpr unsigned kUic = 0x90, kArg1 = 0x94, kArg2 = 0x98, kArg3 = 0x9c;
constexpr uint32_t kUtrcs = 0x01, kExit = 0x20, kEnter = 0x40, kUccs = 0x400;
constexpr uint32_t kAuto = 1U << 23, kUcrdy = 8, kPwrLocal = 0x100, kPwrBusy = 0x300, kPwrError = 0x400;
constexpr uint32_t kPwrFatalError = 0x500;
constexpr uint32_t kUecdlValid = 1U << 31, kPaInitError = 1U << 13;
constexpr uint32_t kFiveMs = 0x0c05, k150Ms = 0x0c96;

struct IOLock { bool held = false; unsigned releases = 0; } hostLock, irqLock, timeoutLock;
std::function<void ()> beforeHostLock;
void IOLockLock (IOLock *lock)
{
  if (lock == &hostLock && beforeHostLock) {
    auto run = beforeHostLock;
    beforeHostLock = nullptr;
    run ();
  }
  assert (!lock->held);
  lock->held = true;
}
void IOLockUnlock (IOLock *lock) { assert (lock->held); lock->held = false; ++lock->releases; }
std::function<void (const void *)> duringSlotWait;
std::vector<const void *> slotWakes;
void IOLockSleep (IOLock *lock, void *event, int)
{
  assert (lock == &hostLock && lock->held && duringSlotWait);
  IOLockUnlock (lock);
  duringSlotWait (event);
  IOLockLock (lock);
}

using IOReturn = int;
enum : IOReturn {
  kIOReturnSuccess, kIOReturnError, kIOReturnNotReady, kIOReturnBusy, kIOReturnIOError, kIOReturnTimeout,
  kIOReturnBadArgument, kIOReturnUnsupported, kIOReturnNotWritable
};
enum { kMicrosecondScale = 1, THREAD_UNINT = 0 };

struct Controller {
  struct Write { unsigned offset; uint32_t value; };
  struct UicResponse {
    unsigned command = 0;
    uint32_t status = 0, result = 0, power = kPwrLocal, delayedStatus = 0, uecdl = 0;
  };

  uint32_t reg[0x2850 / 4] = {};
  std::vector<Write> writes;
  uint32_t lane = 5, wrongTimer = 0, pendingUic = 0, faultOnClear = 0, faultBeforeUic = 0, faultOnPowerCheck = 0;
  uint32_t faultAtRestart = 0, faultBeforeStartup = 0, faultAfterStartup = 0, faultAtSuspendSentinel = 0;
  uint32_t faultBeforeStartupRetry = 0, powerBeforeUic = 0;
  uint32_t faultAfterRefusal = 0, isOnFailedStop = 0, faultAtResetNop = 0;
  uint32_t uecdlBeforeUic = 0, uecdlAtNextRestart = 0, uecdlOnFailedStop = 0, powerOnFailedStop = 0;
  uint32_t isAfterLastStopLog = 0, uecdlAfterLastStopLog = 0, powerAfterLastStopLog = 0;
  uint32_t uecdlBeforeStartup = 0, uecdlAfterStartup = 0, eventAfterUccs = 0;
  uint32_t uecdlAtListWrite = 0, uecdlOnAck = 0;
  unsigned badRestarts = 0;
  uint32_t powerAfterProbe = 0, powerOnArm = 0, powerAfterHcsRead = 0, nextPower = 0;
  uint32_t afterWakeSample = 0, nextUecdl = 0;
  uint32_t isOnHcsRead = 0, isOnDoorbellRead = 0, hcsOnIsRead = 0;
  unsigned isReadsUntilHcs = 1;
  uint32_t eventAtArmCheck = 0, eventWithTimerOnIdleCheck = kExit, faultOnArm = 0;
  unsigned statusReads = 0, probeStatusReads = 0, argsBeforeFault = 0, uecdlReads = 0;
  unsigned statusReadsAfterArg3 = 0;
  bool clearSticks = false, ahitUnreadable = false, hceSticks = false, clocksUp = true;
  bool manualIssued = false, unreadableOnArm = false, listBaseSticks = false, timerOnIdleCheck = false;
  bool probeActive = false, probeAnswers = true, probeDropsDoorbell = false, irqOnProbe = false;
  bool refusePeer = false, resetPowerAtStartup = false, startupRefusalPending = false, answerRead = false;
  uint32_t probeFaultBeforeRing = 0, probeFaultOnRing = 0, probeFaultWhilePolling = 0;
  uint32_t probeTimerBeforeRing = 0, probeHcsBeforeRing = 0;
  uint32_t faultOnSync = 0;
  uint32_t setFlagFaultStatus = 0, setFlagFaultHcs = 0;
  bool transferResetSetFlag = false;
  uint32_t faultBeforeReplay = 0, powerBeforeReplay = 0;
  unsigned resetPowerFaults = 0;
  uint32_t resetPower = kPwrLocal, resetNextPower = 0, resetFollowingPower = 0;
  uint32_t resetPowerStatus = kUccs | ufs_reset::kIsUpms | kExit, resetPowerResult = 0;
  unsigned unparkReleases = 0;
  UicResponse reply;
  void (*interruptDuringUic) () = nullptr;
  std::function<void ()> duringPeerGet, duringAhitArm, afterFailedRecovery;
  void ring (uint32_t value);
  void completeRead (uint32_t value);
  void completeSetFlag (uint32_t value);

  uint32_t read32 (unsigned offset)
  {
    assert (clocksUp);
    if (offset == kUecdl) {
      ++uecdlReads;
      const uint32_t uecdl = reg[kUecdl / 4];
      reg[kUecdl / 4] = nextUecdl;
      nextUecdl = 0;
      return uecdl;
    }
    if (offset == kAhit && ahitUnreadable) return UINT32_MAX;
    if (offset == kHcs && eventAtArmCheck && (reg[kHcs / 4] & 0x700) == kPwrBusy) {
      reg[kIs / 4] |= eventAtArmCheck;
      eventAtArmCheck = 0;
    }
    if (offset == kHcs && isOnHcsRead) {
      reg[kIs / 4] |= isOnHcsRead;
      isOnHcsRead = 0;
    }
    if (offset == kDoorbell && isOnDoorbellRead) {
      reg[kIs / 4] |= isOnDoorbellRead;
      isOnDoorbellRead = 0;
    }
    if (offset == kIs && hcsOnIsRead && !--isReadsUntilHcs) {
      reg[kHcs / 4] = hcsOnIsRead;
      hcsOnIsRead = 0;
      isReadsUntilHcs = 1;
    }
    if (offset == kHcs && timerOnIdleCheck) {
      timerOnIdleCheck = false;
      reg[kAhit / 4] = k150Ms;
      reg[kIs / 4] |= eventWithTimerOnIdleCheck;
    }
    if (offset == kHcs && manualIssued && faultOnPowerCheck) {
      reg[kIs / 4] |= faultOnPowerCheck;
      faultOnPowerCheck = 0;
    }
    if (offset == kUtrlrsr && faultAtSuspendSentinel) {
      reg[kIs / 4] |= faultAtSuspendSentinel;
      faultAtSuspendSentinel = 0;
    }
    if (offset == kIs && pendingUic && !--statusReads) {
      reg[kIs / 4] |= pendingUic;
      pendingUic = 0;
    }
    if (offset == kIs && probeActive && probeStatusReads && !--probeStatusReads)
      reg[kIs / 4] |= probeFaultWhilePolling;
    const uint32_t value = reg[offset / 4];
    if (offset == kHcs && nextPower) {
      reg[kHcs / 4] = 0x0f | nextPower;
      nextPower = afterWakeSample;
      afterWakeSample = 0;
    }
    return value;
  }

  void write32 (unsigned offset, uint32_t value)
  {
    assert (clocksUp);
    writes.push_back ({ offset, value });
    if (offset == kIs) {
      if ((value & kUfsUicError) && uecdlOnAck) {
        assert ((reg[kIs / 4] & kUfsUicError) && !reg[kUecdl / 4]);
        reg[kUecdl / 4] = uecdlOnAck;
        uecdlOnAck = 0;
      }
      reg[kIs / 4] &= ~value;  // W1C
      if ((value == 0 || value == kUccs) && startupRefusalPending && faultBeforeStartupRetry) {
        reg[kIs / 4] |= faultBeforeStartupRetry;
        faultBeforeStartupRetry = 0;
        startupRefusalPending = false;
      }
      if (value == kUccs && reg[kUic / 4] == 0x16 && uecdlAfterStartup) {
        reg[kIs / 4] |= ufs_reset::kIsUe | eventAfterUccs;
        reg[kUecdl / 4] = uecdlAfterStartup;
        uecdlAfterStartup = 0;
      }
      if (probeActive && value == kUtrcs) {
        reg[kIs / 4] |= probeFaultBeforeRing;
        probeFaultBeforeRing = 0;
        if (probeTimerBeforeRing) reg[kAhit / 4] = probeTimerBeforeRing;
        if (probeHcsBeforeRing) {
          reg[kHcs / 4] = probeHcsBeforeRing;
          probeHcsBeforeRing = 0;
          nextPower = kPwrLocal;
        }
      }
      return;
    }
    if (offset == kDoorbell) {
      reg[kDoorbell / 4] |= value;  // Write one to ring.
      if (probeActive) ring (value);
      else if (transferResetSetFlag) completeSetFlag (value);
      else if (answerRead) completeRead (value);
      if (faultOnSync) {
        reg[kIs / 4] |= faultOnSync;
        faultOnSync = 0;
      }
      return;
    }
    if (offset == kUtrlba && listBaseSticks) return;
    if (offset == kUtrlbau && uecdlAtListWrite) {
      reg[kIs / 4] |= kUfsUicError;
      reg[kUecdl / 4] = uecdlAtListWrite;
      uecdlAtListWrite = 0;
    }
    if (offset == kAhit) {
      assert (hostLock.held);
      if (!value) {
        reg[kIs / 4] |= faultOnClear;
        faultOnClear = 0;
        if (clearSticks) return;
      } else {
        reg[kIs / 4] |= faultOnArm;
        faultOnArm = 0;
        if (unreadableOnArm) ahitUnreadable = true;
        if (wrongTimer) value = wrongTimer;
        if (powerOnArm) {
          reg[kHcs / 4] = 0x0f | powerOnArm;
          powerOnArm = 0;
          nextPower = powerAfterHcsRead;
        }
      }
    }
    if (offset == kHce) {
      if (!value && hceSticks) {
        reg[kIs / 4] |= isOnFailedStop;
        isOnFailedStop = 0;
        if (powerOnFailedStop) {
          reg[kHcs / 4] = (reg[kHcs / 4] & ~0x700U) | powerOnFailedStop;
          nextPower = kPwrLocal;
          powerOnFailedStop = 0;
        }
        if (uecdlOnFailedStop) {
          reg[kIs / 4] |= ufs_reset::kIsUe;
          reg[kUecdl / 4] = uecdlOnFailedStop;
          uecdlOnFailedStop = 0;
        }
        return;
      }
      reg[kHcs / 4] = value ? 0x0f : 0;
      if (value && badRestarts) { --badRestarts; reg[kHcs / 4] |= kPwrError; }
      reg[kDoorbell / 4] = 0;
      reg[kIs / 4] = value ? faultAtRestart : 0;
      reg[kUecdl / 4] = 0;
      if (value && uecdlAtNextRestart) {
        reg[kIs / 4] |= kExit | ufs_reset::kIsUe;
        reg[kUecdl / 4] = uecdlAtNextRestart;
        uecdlAtNextRestart = 0;
      }
      reg[kAhit / 4] = 0;
      nextPower = 0;
      pendingUic = 0;
      startupRefusalPending = false;
    }
    reg[offset / 4] = value;
    if (offset == kAhit && value && duringAhitArm) duringAhitArm ();
    // ARG3 is the last argument write before a manual UIC command can be issued.
    if (offset == kArg3 && (faultBeforeUic || powerBeforeUic)) {
      if (argsBeforeFault) --argsBeforeFault;
      else {
        reg[kIs / 4] |= faultBeforeUic;
        if (faultBeforeUic & ufs_reset::kIsUe) reg[kUecdl / 4] = uecdlBeforeUic;
        if (powerBeforeUic) {
          reg[kHcs / 4] = (reg[kHcs / 4] & ~0x700U) | powerBeforeUic;
          nextPower = kPwrLocal;
          startupRefusalPending = faultBeforeUic || !ufsUicIdle (reg[kHcs / 4]);
          powerBeforeUic = 0;
          if (faultAfterRefusal) {
            assert (statusReadsAfterArg3);
            pendingUic = faultAfterRefusal;
            statusReads = statusReadsAfterArg3;
            faultAfterRefusal = 0;
          }
        }
        faultBeforeUic = 0;
      }
    }
    if (offset != kUic) return;
    assert (hostLock.held);
    const uint32_t manualBit = value == 0x17 ? kEnter : value == 0x18 ? kExit : 0;
    const bool powerMode = value == 0x02 && reg[kArg1 / 4] == (uint32_t (ufs_reset::kAttrPwrMode) << 16);
    const uint32_t completion = kUccs | (powerMode ? ufs_reset::kIsUpms : manualBit);
    UicResponse result = reply.command == value ? reply : UicResponse { value, completion };
    const bool injectResetPower = resetPowerFaults && (resetPowerAtStartup ? value == 0x16 : powerMode);
    if (injectResetPower) {
      assert (!reg[kAhit / 4]);
      --resetPowerFaults;
      result.status = resetPowerStatus;
      result.power = resetPower;
      result.result = resetPowerResult;
      startupRefusalPending = resetPowerAtStartup && result.result;
      nextPower = resetNextPower;
      afterWakeSample = resetFollowingPower;
    }
    manualIssued = manualBit != 0;
    reg[kIs / 4] |= result.status;
    if (result.status & ufs_reset::kIsUe) reg[kUecdl / 4] = result.uecdl;
    reg[kArg2 / 4] = result.result;
    if (value == 0x03) {
      if (refusePeer || lane == 1) reg[kArg2 / 4] = 1;
      if (duringPeerGet) duringPeerGet ();
    }
    if (value == 0x01) reg[kArg3 / 4] = lane;
    if (manualBit || powerMode || injectResetPower) {
      reg[kHcs / 4] = (reg[kHcs / 4] & ~0x700U) | result.power;
      if (!result.result && ((result.status | result.delayedStatus) & manualBit)) lane = value == 0x17 ? 1 : 5;
    }
    if (result.delayedStatus) {
      pendingUic = result.delayedStatus;
      statusReads = 3;
    }
    if (value == 0x16) {
      lane = 5;
      reg[kIs / 4] |= faultAfterStartup;
    }
    if (manualBit && interruptDuringUic) interruptDuringUic ();
  }

  std::vector<uint32_t> written (unsigned offset) const
  {
    std::vector<uint32_t> values;
    for (const auto &write : writes) if (write.offset == offset) values.push_back (write.value);
    return values;
  }
} controller;

alignas (4096) uint8_t commandMemory[kDmaBytesEightSlots];
struct Host {
  Controller *hc = &controller;
  IOLock *lock = &hostLock;
  uint64_t phys = 0x12345678000ULL;
  uint8_t *virt = commandMemory;
  bool ready = true, down = false;
} gHost;
UfsRootDiagnostics gRootDiagnostic;
UfsSdbQueue<Controller> queue { controller };
UfsAhit &timer = queue.ahit;

constexpr uint64_t kMillisecondScale = 1000;
uint64_t ticks = 0;
unsigned holdWakes = 0, panics = 0, nops = 0, terminalFailures = 0, gateCalls = 0;
unsigned resetRuns = 0, stops = 0, resetNops = 0, lastRung = 0;
unsigned attaches = 0, irqEnables = 0;
uint32_t incident = 0, ownedAtReset = 0, ownedAtStop = 0, doorbellAtReset = 0, ocsAtReset = 0;
uint32_t uecdlAtReset = 0;
bool gateWorks = true, restoreWorks = true, smmuWorks = true, resetNopWorks = true;
bool irqMode = true, recoverOwner = false;
const char *lastPanic = nullptr;
std::function<void ()> duringGate;
std::function<void ()> duringDrainWait;
void (*beforeIrqPause) () = nullptr;

uint32_t read32 (Controller *hc, unsigned offset) { return hc->read32 (offset); }
void hostWrite (unsigned offset, uint32_t value) { controller.write32 (offset, value); }
UfsAhit &hostAhit () { return timer; }
bool hostAsyncRecovering ();
void hostAhitLock () { if (irqMode) IOLockLock (&irqLock); }
void hostAhitUnlock ()
{
  if (!irqMode) return;
  if (!hostAsyncRecovering () && !gHost.down) queue.enableInterrupts ();
  IOLockUnlock (&irqLock);
}
bool hostRecoverOwner () { return recoverOwner; }
bool hostInterruptMode () { return irqMode && !hostRecoverOwner (); }
void hostPolledOwner (bool on)
{
  assert (hostLock.held && recoverOwner != on);
  controller.probeActive = recoverOwner = on;
}

void IOLockWakeup (IOLock *lock, const void *event, bool);

uint64_t mach_absolute_time () { ticks += 100; return ticks; }
void clock_interval_to_deadline (uint64_t interval, uint64_t scale, uint64_t *deadline) { *deadline = ticks + interval * scale; }
void IOSleep (unsigned ms)
{
  assert (!irqLock.held);
  ticks += kMillisecondScale * ms;
  if (ms == 1 && duringDrainWait) {
    assert (!hostLock.held);
    auto run = duringDrainWait;
    duringDrainWait = nullptr;
    run ();
  }
}
void IODelay (unsigned us) { assert (!irqLock.held); ticks += us; }
uint64_t hostMicros (uint64_t us) { return us; }
void rootStage (const char *stage) { gRootDiagnostic.stage = stage; }
bool gRootDiagnosticEnabled = false;
static inline void hostReadUicErrors (uint32_t (&errors)[5]);
IOReturn recordTransport (IOReturn status, uint32_t ocs)
{
  gRootDiagnostic.result = status;
  gRootDiagnostic.ocs = ocs;
  if (status != kIOReturnSuccess && gRootDiagnosticEnabled) hostReadUicErrors (gRootDiagnostic.uic);
  return status;
}

struct AsyncPort {
  unsigned scheduled = 0;
  uint32_t ocs = kUfsOcsInvalid;
  bool directDone = false, directLive = false;
  int directStatus = kUfsAsyncIoError;
  uint32_t directOcs = kUfsOcsInvalid;
  void lockIrq () { IOLockLock (&irqLock); }
  void unlockIrq () { IOLockUnlock (&irqLock); }
  void lockTimeout () { IOLockLock (&timeoutLock); }
  void unlockTimeout () { IOLockUnlock (&timeoutLock); }
  uint64_t now () { return ticks; }
  uint32_t readOcs (unsigned) { return ocs; }
  void wakeDirect (unsigned index, int status, uint32_t actualOcs, bool live)
  {
    assert (index == 0 && !directDone && !hostLock.held && !irqLock.held);
    directStatus = status;
    directOcs = actualOcs;
    directLive = live;
    directDone = true;
  }
  void scheduleDelivery (unsigned) {}
  void armTimeout (uint64_t) {}
  void cancelTimeout () {}
  void prepareRequeue (unsigned index);
  void scheduleRecovery () { assert (!irqLock.held); ++scheduled; }
} port;
UfsAsyncEngine<UfsSdbQueue<Controller>, AsyncPort> engine (queue, port);

bool hostAsyncDown () { return irqMode && engine.isDown (); }
bool hostAsyncRecovering () { return irqMode && engine.isRecovering (); }
void hostAsyncDisarmTimeout () { if (irqMode) engine.disarmTimeout (); }
void hostFailDrainedIrqLocked (bool clocksUp)
{
  assert (hostLock.held && (!irqMode || irqLock.held));
  if (irqMode) engine.failDrainedLocked (clocksUp);
}
void hostPauseIrq (bool paused)
{
  if (!irqMode) return;
  if (paused && beforeIrqPause) beforeIrqPause ();
  if (!paused) controller.unparkReleases = hostLock.releases;
  engine.pauseInterrupts (paused);
}
void hostCpuQosQuiesce () {}
void hostCpuQosResume () {}

struct UfsSlot;
struct UfsPrd;
bool writableStore = false;
static unsigned storeMode () { return writableStore ? 2 : 0; }
uint64_t gDmaLimit = UINT64_MAX;
void cacheCivac (const void *, size_t) {}
void cacheClean (const void *, size_t) {}
void cacheInvalidate (const void *, size_t) {}
void ufsCoherentAcquire () {}
void ufsCoherentRelease () {}
void hostCpuQosBegin () {}
void hostCpuQosEnd () {}
void hostAccountStoreOp (bool, uint64_t) {}
void hostDmaCleanPhys (const UfsPrd *, unsigned) {}
void hostDmaCivacPhys (const UfsPrd *, unsigned) {}
void hostDmaInvalPhys (const UfsPrd *, unsigned) {}
void hostRequeueLater (unsigned) { assert (false); }
bool hostAsyncSubmit (const UfsSlot &, uint64_t, UfsAsyncCallback, void *);
bool hostAsyncSubmitDirect (const UfsSlot &, uint64_t);
void hostAsyncWaitDirect (unsigned, int *, uint32_t *, bool *);

void hostPowerLog (const char *, ...) {}
void hostPowerPanic (const char *);
bool hostPowerClocksUp () { return controller.clocksUp; }
bool hostPowerGateClocks (const char **why, uint32_t *gated)
{
  assert (hostLock.held);
  ++gateCalls;
  if (duringGate) duringGate ();
  if (!gateWorks) { *why = "clock veto"; return false; }
  *gated = 1;
  controller.clocksUp = false;
  return true;
}
bool hostPowerRestoreClocks (const char **why)
{
  assert (hostLock.held);
  if (!restoreWorks) { *why = "clock lost"; return false; }
  controller.clocksUp = true;
  return true;
}
bool hostPowerVerifySmmu (const char **why)
{
  assert (hostLock.held && controller.clocksUp);
  if (!smmuWorks) { *why = "SMMU lost"; return false; }
  return true;
}

static bool hostRecoverFault (const char *reason, uint32_t checkBit = 0);
bool hostStartRecovery (uint32_t checkBit) { return engine.startRecovery (checkBit); }
bool hostResetLocked (const char *reason);

#include "RootQueue.h"
#define NATIVE_UFS_DATA_WRITES 1
#include "RootCommands.h"
#undef NATIVE_UFS_DATA_WRITES

uint32_t hostOutstandingMask () { return (irqMode ? engine.outstandingMask () : 0) | hostPolledOutstandingMask (); }
#include "RootPower.h"

const char *volatile native_ufs_root_failure = nullptr;
unsigned diagnosticLogs = 0;
char diagnosticText[4096];
void IOLog (const char *format, ...)
{
  assert (!hostLock.held && !irqLock.held);
  va_list args;
  va_start (args, format);
  std::vsnprintf (diagnosticText, sizeof (diagnosticText), format, args);
  va_end (args);
  assert (native_ufs_root_failure && std::strstr (diagnosticText, native_ufs_root_failure));
  ++diagnosticLogs;
}
void panic (const char *, const char *text)
{
  assert (diagnosticLogs == 2 && std::strstr (diagnosticText, text));
  ++panics;
}
#include "RootFailure.h"

bool hostAsyncSubmit (const UfsSlot &slot, uint64_t deadline, UfsAsyncCallback cb, void *ctx)
{
  return engine.submit (slot.index, slot.entry, deadline, cb, ctx);
}

bool hostAsyncSubmitDirect (const UfsSlot &slot, uint64_t deadline)
{
  assert (!controller.probeActive);
  return engine.submitDirect (slot.index, slot.entry, deadline);
}

void hostAsyncWaitDirect (unsigned index, int *status, uint32_t *ocs, bool *live)
{
  assert (index == 0 && !port.directDone);
  if (controller.answerRead) {
    assert (gRootDiagnostic.opcode == 0x28 && engine.handleInterrupt () == 1 && !port.scheduled);
  } else {
    assert (gRootDiagnostic.opcode == 0x35 && !engine.handleInterrupt () && port.scheduled == 1);
    assert (!hostRecoverRun ("cache sync AHIT fault"));
  }
  assert (port.directDone);
  *status = port.directStatus;
  *ocs = port.directOcs;
  *live = port.directLive;
}

void AsyncPort::prepareRequeue (unsigned index)
{
  assert (hostLock.held && !irqLock.held);
  hostPrepareRequeue (index);
  controller.reg[kIs / 4] |= controller.faultBeforeReplay;
  if (controller.powerBeforeReplay) controller.reg[kHcs / 4] = 0x0f | controller.powerBeforeReplay;
}

// NativeUfs.cpp supplies callers for these static entry points in the kernel.
template <class... Symbols> void linkKernelCommandSymbols (Symbols...) {}

void IOLockWakeup (IOLock *lock, const void *event, bool one)
{
  assert (lock == &hostLock && lock->held);
  if (event != &gHostHeld) {
    assert (one && duringSlotWait && gHost.down && !gSlotWaitHead && !gSlotWaitTail);
    slotWakes.push_back (event);
    return;
  }
  assert (!one);
  if (gHost.down) ++terminalFailures;
  else ++holdWakes;
}

void Controller::ring (uint32_t value)
{
  assert (hostLock.held && hostRecoverOwner () && !hostInterruptMode ());
  if (irqMode) assert (hostLock.releases == unparkReleases);
  const UfsSlot slot = ufsSlot (0);
  assert (value == slot.bit && hostSlotOwnedByPoll (slot) && !slot.ucd[0] && slot.ucd[3] == 1);
  ++nops;
  if (probeAnswers) {
    reinterpret_cast<uint32_t *> (slot.utrd)[2] = 0;
    uint8_t *response = slot.ucd + kRspOffset;
    response[0] = 0x20;
    response[3] = slot.ucd[3];
    reg[kIs / 4] |= kUtrcs;
  }
  if (probeAnswers || probeDropsDoorbell) reg[kDoorbell / 4] &= ~value;
  if (powerAfterProbe) {
    reg[kHcs / 4] = 0x0f | powerAfterProbe;
    nextPower = powerAfterHcsRead;
  }
  reg[kIs / 4] |= probeFaultOnRing;
  if (probeFaultWhilePolling) probeStatusReads = 3;
  if (irqOnProbe) assert (!engine.handleInterrupt ());
}

void Controller::completeRead (uint32_t value)
{
  const UfsSlot slot = ufsSlot (0);
  assert (value == slot.bit && slot.ucd[0] == 0x01 && slot.ucd[16] == 0x28);
  reinterpret_cast<uint32_t *> (slot.utrd)[2] = 0;
  uint8_t *response = slot.ucd + kRspOffset;
  response[0] = 0x21;
  response[2] = slot.ucd[2];
  response[3] = slot.ucd[3];
  std::memset (slot.data, 0x5a, 4096);
  reg[kDoorbell / 4] &= ~value;
  reg[kIs / 4] |= kUtrcs;
  port.ocs = 0;
}

void Controller::completeSetFlag (uint32_t value)
{
  const UfsSlot slot = hostRecoverySlot ();
  assert (hostLock.held && hostRecoverOwner () && !hostInterruptMode ());
  assert (value == slot.bit && hostSlotOwnedByPoll (slot) && !timer.awaitingList);
  assert (slot.ucd[0] == 0x16 && slot.ucd[5] == 0x81 && slot.ucd[12] == 0x06 && slot.ucd[13] == 0x01);
  assert (reg[kUtrlrsr / 4] == 1 && resetNops == stops);
  if (setFlagFaultStatus) {
    reg[kIs / 4] |= setFlagFaultStatus;
    reg[kHcs / 4] = setFlagFaultHcs;
    setFlagFaultStatus = 0;
    return;
  }
  reinterpret_cast<uint32_t *> (slot.utrd)[2] = 0;
  uint8_t *response = slot.ucd + kRspOffset;
  response[0] = 0x36;
  response[3] = slot.ucd[3];
  response[12] = slot.ucd[12];
  response[13] = slot.ucd[13];
  reg[kDoorbell / 4] &= ~value;
  reg[kIs / 4] |= kUtrcs;
}

void hostPowerPanic (const char *) { ++panics; lastPanic = gPower.lastStep; }

struct ResetPort {
  bool timerFault = false;
  bool restarted = false;

  uint32_t read32 (unsigned offset) { return controller.read32 (offset); }
  void write32 (unsigned offset, uint32_t value) { controller.write32 (offset, value); }
  void delayUs (unsigned us) { ticks += us; }
  void sleepMs (unsigned ms) { IOSleep (ms); }
  void stopped ()
  {
    ++stops;
    hostAhit ().onHceStop ();
    ownedAtStop |= hostPolledOutstandingMask ();
    gPolledOutstanding = 0;
    restarted = false;
  }
  bool paInit (uint32_t is) const { return hostCaptureUecdl (is, true); }
  bool timerOnly (uint32_t is, uint32_t hcs) const { return restarted && hostResetTimerOnly (is, hcs); }
  bool independentPowerError (uint32_t hcs) const { return hostAhit ().independentPowerError (hcs); }
  bool beforeStopTimerOnly (uint32_t is, uint32_t hcs, bool priorTimerFault) const
  {
    return hostBeforeStopTimerOnly (is, hcs, priorTimerFault);
  }
  bool timerOff ()
  {
    restarted = true;
    const bool ok = hostSetAhit (0);
    timerFault = timer.fault == UfsFault::Timer;
    if (ok) controller.reg[kIs / 4] |= controller.faultBeforeStartup;
    if (ok && controller.uecdlBeforeStartup) {
      controller.reg[kIs / 4] |= ufs_reset::kIsUe;
      controller.reg[kUecdl / 4] = controller.uecdlBeforeStartup;
      controller.uecdlBeforeStartup = 0;
    }
    return ok;
  }
  bool waitRegister (unsigned offset, uint32_t mask, uint32_t value, unsigned ms)
  {
    return hostWaitRegister (offset, mask, value, ms);
  }
  bool uic (uint32_t command, uint32_t arg1, uint32_t arg3, uint32_t *value, uint32_t follow, const char **why)
  {
    return hostResetUic (command, arg1, arg3, value, follow, why);
  }
  bool startQueue (const char **why) { return hostStartQueue (why); }
  bool nop (uint32_t) {
    ++resetNops;
    controller.reg[kIs / 4] |= controller.faultAtResetNop;
    return resetNopWorks;
  }
  bool query (uint8_t op, uint8_t idn, uint32_t *value)
  {
    if (controller.transferResetSetFlag && op == 0x06)
      return hostQueryOn (hostRecoverySlot (), op, idn, value) == kIOReturnSuccess;
    *value = op == 0x03 ? 0x11 : 0;
    return true;
  }
  int scsi (uint8_t, const uint8_t *, unsigned, uint32_t *) { return 0; }
  void failed (unsigned attempt, const char *step, const char *why, uint32_t is, uint32_t hcs)
  {
    hostPowerLog ("recover: reset attempt %u at %s: %s (IS %08x HCS %08x HCE %08x)", attempt, step, why,
                  is, hcs, read32 (kHce));
    if (attempt == ufs_reset::kHostResets && controller.hceSticks) {
      controller.reg[kIs / 4] |= controller.isAfterLastStopLog;
      if (controller.isAfterLastStopLog & kUfsUicError) controller.reg[kUecdl / 4] = controller.uecdlAfterLastStopLog;
      if (controller.powerAfterLastStopLog) {
        controller.reg[kHcs / 4] = (controller.reg[kHcs / 4] & ~0x700U) | controller.powerAfterLastStopLog;
        controller.nextPower = kPwrLocal;
      }
    }
  }
};

bool hostResetLocked (const char *)
{
  assert (hostLock.held && hostPowerClocksUp ());
  ++resetRuns;
  const uint32_t is = controller.read32 (kIs), hcs = controller.read32 (kHcs), db = controller.read32 (kDoorbell);
  const bool initiatingTimerFault = hostResetEntryTimerOnly (is, hcs);
  uint32_t errors[5];
  hostReadUicErrors (errors);
  incident = is | timer.pending;
  ownedAtReset = hostPolledOutstandingMask ();
  doorbellAtReset = db;
  ocsAtReset = reinterpret_cast<uint32_t *> (ufsSlot (0).utrd)[2] & 0xff;
  recoverOwner = true;
  assert (hostRecoverySlot ().ucd != ufsSlot (0).ucd);
  ResetPort reset;
  ufs_reset::Snapshot snapshot;
  snapshot.taken = true;
  if (controller.resetPowerFaults && !controller.resetPowerAtStartup) {
    snapshot.localOk = 1U << ufs_reset::kPwrModeAt;
    snapshot.local[ufs_reset::kPwrModeAt] = 0x11;
    snapshot.local[ufs_reset::kTxGearAt] = snapshot.local[ufs_reset::kRxGearAt] = 5;
  }
  const char *step = "", *why = "";
  unsigned attempts = 0;
  bool stopped = false;
  const bool linkOk = ufs_reset::resetAndRestore (reset, snapshot, &step, &why, &stopped, &attempts, initiatingTimerFault);
  if (!stopped) hostCheckFailedStop (reset.timerFault, errors);
  if (!linkOk) { gPower.lastStep = step; gPower.lastWhy = why; }
  uecdlAtReset = errors[1];
  return hostFinishRecovery (engine, irqMode, linkOk, stopped, reset.timerFault, &lastRung, [] {
    recoverOwner = false;
    if (gHost.down && controller.afterFailedRecovery) {
      assert (!beforeHostLock);
      beforeHostLock = controller.afterFailedRecovery;
    }
    IOLockUnlock (&hostLock);
  });
}

bool startIrq (bool attach = true, bool enable = true)
{
  return queue.startInterrupts ([&] { ++attaches; return attach; }, [&] { ++irqEnables; return enable; }, [] (auto publish) {
    IOLockLock (&irqLock);
    irqMode = true;
    publish ();
    IOLockUnlock (&irqLock);
  });
}

void boot (bool interrupts = true, bool capable = true)
{
  assert (!hostLock.held && !irqLock.held && !timeoutLock.held);
  controller = Controller {};
  controller.reg[kCap / 4] = capable ? kAuto : 0;
  controller.reg[kHcs / 4] = 0x0f;
  controller.reg[kHce / 4] = 1;
  controller.reg[kUtrlrsr / 4] = 1;
  gHost = Host {};
  gPower = UfsPowerStatus {};
  gPowerVeto = nullptr;
  gRootDiagnostic = UfsRootDiagnostics {};
  std::memset (commandMemory, 0, sizeof (commandMemory));
  gUtrlPhys = 0;
  hostSlotsInit (4, &hostLock);
  hostSlotGeometryRegionA (4);
  gSlotWaitHead = gSlotWaitTail = nullptr;
  gPolledOutstanding = 0;
  gHostHeld = false;
  gHoldWaits = gStoreRegionBlocks = 0;
  writableStore = false;
  timer = UfsAhit {};
  queue.irqReady = queue.paused = irqMode = false;
  recoverOwner = false;
  port = AsyncPort {};
  engine.reset (4);
  ticks = 0;
  holdWakes = panics = nops = terminalFailures = gateCalls = resetRuns = stops = resetNops = lastRung = 0;
  attaches = irqEnables = 0;
  incident = ownedAtReset = ownedAtStop = doorbellAtReset = ocsAtReset = uecdlAtReset = 0;
  gRootDiagnosticEnabled = false;
  gateWorks = restoreWorks = smmuWorks = resetNopWorks = true;
  lastPanic = nullptr;
  duringGate = nullptr;
  duringDrainWait = nullptr;
  beforeIrqPause = nullptr;
  if (interrupts) assert (startIrq ());
  controller.writes.clear ();
}

bool manual (unsigned command)
{
  IOLockLock (&hostLock);
  const char *why = "";
  const bool ok = hostLinkCommand (command, 0, &why);
  IOLockUnlock (&hostLock);
  if (!ok) assert (*why);
  return ok;
}

void assertNoHibern8Ack ()
{
  for (uint32_t status : controller.written (kIs)) assert (!(status & (kEnter | kExit)));
}

void assertNoIo ()
{
  assert (!gHost.ready && gHost.down && terminalFailures);
  assert (controller.written (kDoorbell).empty ());
}

void assertOnlyProbe ()
{
  assert (nops == 1 && controller.written (kDoorbell) == std::vector<uint32_t> { ufsSlot (0).bit });
}

void assertReadRefused ()
{
  const auto doorbells = controller.written (kDoorbell);
  uint8_t block[4096];
  assert (hostRead4k (0, 1, 1, block) == kIOReturnNotReady);
  assert (controller.written (kDoorbell) == doorbells);
}

void testEncoding ()
{
  // Bounds enforcement
  assert (ufsAhitEncode (0) == 0U);
  assert (ufsAhitEncode (kAhitMaxMs + 1) == 0U);
  assert (ufsAhitEncode (UINT32_MAX) == 0U);

  // 1 ms scale (TS=3): 1..1023 ms, specifically covering 5 ms for Issue #17
  assert (ufsAhitEncode (1) == 0x0c01U && ufsAhitMicros (ufsAhitEncode (1)) == 1000ULL);
  assert (ufsAhitEncode (5) == 0x0c05U && ufsAhitMicros (ufsAhitEncode (5)) == 5000ULL);
  assert (ufsAhitEncode (9) == 0x0c09U && ufsAhitMicros (ufsAhitEncode (9)) == 9000ULL);
  assert (ufsAhitEncode (10) == 0x0c0aU && ufsAhitMicros (ufsAhitEncode (10)) == 10000ULL);
  assert (ufsAhitEncode (1023) == 0x0fffU && ufsAhitMicros (ufsAhitEncode (1023)) == 1023000ULL);

  // 10 ms scale (TS=4), rounded up so link never sleeps earlier than requested
  assert (ufsAhitEncode (1024) == 0x1067U && ufsAhitMicros (ufsAhitEncode (1024)) == 1030000ULL);
  assert (ufsAhitEncode (10230) == 0x13ffU && ufsAhitMicros (ufsAhitEncode (10230)) == 10230000ULL);

  // 100 ms scale (TS=5), rounded up
  assert (ufsAhitEncode (10231) == 0x1467U && ufsAhitMicros (ufsAhitEncode (10231)) == 10300000ULL);
  assert (ufsAhitEncode (100000) == 0x17e8U && ufsAhitMicros (ufsAhitEncode (100000)) == 100000000ULL);

  // Monotonic non-decreasing and never shorter than requested across all valid values
  uint64_t prevUs = 0;
  for (uint32_t ms : {1U, 2U, 5U, 10U, 50U, 500U, 1023U, 1024U, 1030U, 5000U, 10230U, 10231U, 50000U, 100000U}) {
    const uint32_t reg = ufsAhitEncode (ms);
    assert (reg != 0U);
    const uint64_t us = ufsAhitMicros (reg);
    assert (us >= uint64_t (ms) * 1000ULL);
    assert (us >= prevUs);
    prevUs = us;
  }

  // Reserved scale values (6, 7) and 0 decode to 0 us
  assert (ufsAhitMicros (0U) == 0ULL);
  assert (ufsAhitMicros ((6U << 10) | 1U) == 0ULL);
  assert (ufsAhitMicros ((7U << 10) | 1U) == 0ULL);

  assert (ufsAhitEncode (150) == k150Ms && ufsAhitMicros (k150Ms) == 150000ULL);
}

void testBootTimer ()
{
  boot ();
  assert (hostAutoHibernateStart (0));
  assert (!timer.active () && controller.written (kAhit).empty ());
  assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus));

  boot (false);
  controller.timerOnIdleCheck = true;
  assert (!hostAutoHibernateStart (0));
  assert (timer.unsafe () && !timer.before && timer.observed == k150Ms && !timer.cleared);
  assert (timer.pending == kExit && controller.read32 (kIs) == kExit && controller.written (kUic).empty ());
  assertNoIo ();

  // A residual timer can already have put the link to sleep even though
  // there is no boot argument. A clear alone cannot open this transport.
  boot (false);
  controller.reg[kAhit / 4] = kFiveMs;
  controller.reply = { 0x03, kUccs, 1 };
  assert (!hostAutoHibernateStart (0));
  assert (timer.before == kFiveMs && !timer.observed && timer.unsafe ());
  assert (!gPower.timerFailed && timer.fault == UfsFault::Link && !panics && !resetRuns && !controller.read32 (kIe));
  assertNoIo ();

  boot (true, false);
  assert (hostAutoHibernateStart (5));
  assert (!timer.active () && controller.written (kAhit).empty ());
  assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus));

  for (uint32_t ms : { 5U, 150U }) {
    boot ();
    const uint32_t encoded = ms == 5 ? kFiveMs : k150Ms;
    assert (hostAutoHibernateStart (ms));
    assert (timer.requested == encoded && timer.observed == encoded && timer.active () == encoded);
    assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus | kEnter | kExit));
  }

  for (bool attachSucceeds : { false, true }) {
    boot (false);
    controller.reg[kIe / 4] = UINT32_MAX;
    assert (!startIrq (attachSucceeds, false));
    assert (attaches == 1 && irqEnables == unsigned (attachSucceeds));
    assert (hostAutoHibernateStart (150) && timer.active () == k150Ms);
    assert (!queue.irqReady && !irqMode && !port.scheduled);
    assert (controller.written (kIe) == std::vector<uint32_t> { 0 });
    assert (hostSuspend () && !controller.clocksUp);
    assert (!engine.handleInterrupt () && !port.scheduled);
    assert (hostResume () && timer.active () == k150Ms && !controller.read32 (kIe));
  }

  boot ();
  controller.wrongTimer = k150Ms;
  assert (hostAutoHibernateStart (5));
  assert ((controller.written (kAhit) == std::vector<uint32_t> { kFiveMs, 0 }));
  assert (timer.requested == kFiveMs && timer.observed == k150Ms && !timer.cleared && !timer.active ());
  assert (controller.written (kUic) == std::vector<uint32_t> { 0x03 });
  assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus));

  for (bool unreadable : { false, true }) {
    for (bool interrupts : { false, true }) {
      boot (interrupts);
      controller.wrongTimer = unreadable ? 0 : k150Ms;
      controller.clearSticks = !unreadable;
      controller.unreadableOnArm = unreadable;
      assert (!hostAutoHibernateStart (5));
      assert (timer.unsafe () && gPower.timerFailed && !panics);
      assert (resetRuns == unsigned (interrupts) && !port.scheduled);
      assertNoIo ();
    }
  }
}

void testDisarmHandoff ()
{
  for (uint32_t event : { kExit, kEnter, kExit | kEnter, 0x80U }) {
    boot (false);
    assert (hostAutoHibernateStart (5));
    controller.faultOnClear = event;
    assert (!hostSuspend ());
    assert (gPower.state == UfsPower::Failed && !panics && !resetRuns);
    assert (timer.unsafe () && timer.pending == event);
    assert (controller.read32 (kIs) == event && controller.written (kUic).empty ());
    assertNoHibern8Ack ();
    assertNoIo ();
  }

  for (uint32_t hcs : { 0x0fU & ~kUcrdy, 0x0fU | kPwrBusy }) {
    boot (false);
    assert (hostAutoHibernateStart (5));
    controller.reg[kHcs / 4] = hcs;
    assert (!hostSuspend () && timer.unsafe ());
    assert (!panics && !resetRuns && controller.written (kUic).empty ());
    assertNoIo ();
  }

  boot ();
  assert (hostAutoHibernateStart (5));
  controller.reg[kIs / 4] = kEnter;
  assert (!hostSuspend ());
  assert (gHost.ready && !gHost.down && !gHostHeld && !panics);
  assert (incident & kEnter);
  assert (resetRuns == 1 && engine.recoveries == 1 && engine.recovered == 1);
  assert (!port.scheduled && timer.active () == kFiveMs);
  assertNoHibern8Ack ();

  boot (false);
  assert (hostAutoHibernateStart (5));
  controller.faultAtSuspendSentinel = kExit;
  assert (!hostSuspend ());
  assert (!gateCalls && controller.clocksUp && controller.read32 (kIs) == kExit && timer.unsafe ());
  assert (!panics && !resetRuns && gPower.timerFailed);
  for (uint32_t status : controller.written (kIs)) assert (!(status & kExit));
  assertNoIo ();
}

void testManualUic ()
{
  boot ();
  controller.reg[kIs / 4] = kUccs;
  controller.interruptDuringUic = [] {
    controller.reg[kIs / 4] |= kUtrcs;
    assert (!engine.handleInterrupt () && !engine.isRecovering ());
    assert (controller.read32 (kIs) == (kUccs | kEnter));
  };
  assert (manual (0x17) && controller.lane == 1);
  assert ((controller.written (kIs) == std::vector<uint32_t> { kUccs, kUtrcs, kUccs | kEnter }));
  controller.writes.clear ();
  controller.interruptDuringUic = nullptr;
  controller.reply = { 0x18, kUccs, 0, kPwrLocal, kExit };
  assert (manual (0x18) && controller.lane == 5);
  assert (controller.written (kIs) == std::vector<uint32_t> { kUccs | kExit });
  assert (!controller.read32 (kIs) && !port.scheduled);

  for (unsigned command : { 0x17U, 0x18U }) {
    const uint32_t match = command == 0x17 ? kEnter : kExit;
    const uint32_t wrong = command == 0x17 ? kExit : kEnter;
    for (const Controller::UicResponse &reply : {
           Controller::UicResponse { command, kUccs | match | wrong },
           Controller::UicResponse { command, kUccs | wrong },
           Controller::UicResponse { command, match },
           Controller::UicResponse { command, kUccs | match, 1 },
           Controller::UicResponse { command, kUccs | match, 0, 0 },
           Controller::UicResponse { command, kUccs | match | 0x80U } }) {
      boot ();
      controller.reply = reply;
      assert (!manual (command));
      assert (controller.read32 (kIs) == reply.status && gRootDiagnostic.linkStatus == reply.status);
      assertNoHibern8Ack ();
    }

    boot ();
    controller.faultBeforeUic = match;
    assert (!manual (command));
    assert (controller.written (kUic).empty () && controller.read32 (kIs) == match && timer.pending == match);
    assertNoHibern8Ack ();

    boot ();
    controller.faultOnPowerCheck = wrong;
    assert (!manual (command));
    assert (controller.read32 (kIs) == (kUccs | match | wrong));
    assertNoHibern8Ack ();

    // The timer changes ownership after issue, while the expected link
    // bit and PWR_LOCAL look exactly like a legitimate manual completion.
    boot ();
    controller.interruptDuringUic = [] { controller.reg[kAhit / 4] = k150Ms; };
    assert (!manual (command));
    assert (timer.unsafe () && timer.observed == k150Ms && timer.pending == match);
    assert (controller.read32 (kIs) == (kUccs | match));
    assertNoHibern8Ack ();

    for (bool interrupts : { false, true }) {
      // The UPMCRS error identifies a failed manual transition even without UCCS.
      for (uint32_t power : { kPwrError, kPwrFatalError }) {
        boot (interrupts);
        controller.reply = { command, match, 0, power };
        assert (!manual (command));
        assert (timer.fault == UfsFault::Link && timer.pending == match);
        assert (controller.read32 (kIs) == match && gRootDiagnostic.linkStatus == match);
        assert (!engine.isRecovering () && !port.scheduled);
        assertNoHibern8Ack ();
      }

      for (uint32_t events : { wrong, match | wrong }) {
        boot (interrupts);
        controller.reply = { command, events, 0, kPwrError };
        assert (!manual (command));
        assert (timer.fault == UfsFault::Timer && timer.pending == events);
        assert (controller.read32 (kIs) == events);
        assertNoHibern8Ack ();
      }

      for (bool unreadable : { false, true }) {
        boot (interrupts);
        controller.reply = { command, match, 0, kPwrError };
        controller.interruptDuringUic = unreadable ? +[] { controller.ahitUnreadable = true; }
                                                 : +[] { controller.reg[kAhit / 4] = k150Ms; };
        assert (!manual (command));
        assert (timer.fault == UfsFault::Timer && timer.pending == match);
        assert (timer.observed == (unreadable ? UINT32_MAX : k150Ms));
        assert (controller.read32 (kIs) == match);
        assertNoHibern8Ack ();
      }
    }
  }
}

void testLateUicCompletion ()
{
  boot ();
  controller.reg[kHcs / 4] &= ~kUcrdy;
  controller.reg[kIs / 4] = kUccs;
  assert (!manual (0x17) && controller.written (kUic).empty () && controller.written (kIs).empty ());
  assert (controller.read32 (kIs) == kUccs);

  for (uint32_t command : { 0x17U, 0x18U, 0x03U }) {
    for (uint32_t fatal : { 0U, 0x80U }) {
      boot ();
      controller.reg[kIs / 4] = kUccs;
      controller.faultBeforeUic = kUccs | fatal;
      controller.reply = { command, command == 0x17 ? kEnter : command == 0x18 ? kExit : 0 };
      const char *why = "";
      IOLockLock (&hostLock);
      assert (!(command == 0x03 ? hostPeerReady (&why) : hostLinkCommand (command, 0, &why)));
      IOLockUnlock (&hostLock);
      assert (!std::strcmp (why, "UIC handoff not quiescent") && gRootDiagnostic.result == kIOReturnIOError);
      assert (gRootDiagnostic.linkCommand == command && gRootDiagnostic.linkResult == UINT32_MAX);
      assert (controller.read32 (kIs) == (kUccs | fatal) && gRootDiagnostic.linkStatus == (kUccs | fatal));
      assert (controller.written (kUic).empty () && controller.written (kIs) == std::vector<uint32_t> { kUccs });
      assert (timer.pending == (kUccs | fatal) && timer.fault == (fatal ? UfsFault::Link : UfsFault::Timer));
    }
  }
}

void testDiagnosticDmeGet ()
{
  for (bool armed : { false, true }) {
    for (uint32_t event : { 0U, kUccs, kEnter, kExit, kEnter | kExit, 0x10000U }) {
      if (!armed && (event & (kEnter | kExit))) continue;
      boot ();
      if (armed) {
        IOLockLock (&hostLock);
        assert (hostSetAhit (kFiveMs));
        IOLockUnlock (&hostLock);
      }
      controller.writes.clear ();
      controller.reg[kIs / 4] = kUccs;
      controller.faultBeforeUic = event;
      uint32_t value = UINT32_MAX;
      IOLockLock (&hostLock);
      assert (hostDmeGetLocked (0x0041, 0xABCD2345, &value) == !event);
      IOLockUnlock (&hostLock);
      assert (controller.written (0x94) == std::vector<uint32_t> { 0x00412345 });
      assert (controller.read32 (kIs) == event);
      assert (controller.read32 (kAhit) == (armed ? kFiveMs : 0U) && controller.written (kAhit).empty ());
      assert (timer.active () == (armed ? kFiveMs : 0U) && !timer.pending && timer.fault == UfsFault::None);
      assert (!resetRuns && !engine.isRecovering ());
      if (event) {
        assert (value == UINT32_MAX && gRootDiagnostic.linkStatus == event);
        assert (gRootDiagnostic.linkCommand == 0x01 && gRootDiagnostic.linkResult == UINT32_MAX);
        assert (controller.written (kUic).empty () && controller.written (kIs) == std::vector<uint32_t> { kUccs });
      } else {
        assert (value == controller.lane && controller.written (kUic) == std::vector<uint32_t> { 0x01 });
        assert ((controller.written (kIs) == std::vector<uint32_t> { kUccs, kUccs }));
      }
    }
  }

  boot ();
  controller.reply = { 0x01, kUccs, 0x07 };
  uint32_t value = UINT32_MAX;
  IOLockLock (&hostLock);
  assert (!hostDmeGetLocked (0x0041, 0, &value) && value == 0xffff0007U);
  IOLockUnlock (&hostLock);
  assert ((controller.written (kIs) == std::vector<uint32_t> { kUccs, kUccs }));
}

void testResetUicHandoff ()
{
  constexpr uint32_t upms = ufs_reset::kIsUpms;
  constexpr uint32_t completion = kUccs | upms;
  const char *why = "";
  for (uint32_t late : { 0U, kUccs, upms }) {
    boot ();
    controller.reg[kIs / 4] = completion;
    controller.reg[kHcs / 4] |= kPwrLocal;
    controller.faultBeforeUic = late;
    controller.reply = { 0x02, completion & ~late };
    ResetPort reset;
    IOLockLock (&hostLock);
    assert (ufs_reset::dmeSet (reset, ufs_reset::kAttrPwrMode, 0x11, &why, false, upms) == !late);
    IOLockUnlock (&hostLock);
    if (late) {
      assert (!std::strcmp (why, "UIC handoff not quiescent") && gRootDiagnostic.result == kIOReturnIOError);
      assert (controller.read32 (kIs) == late && gRootDiagnostic.linkStatus == late);
      assert (controller.written (kUic).empty () && controller.written (kIs) == std::vector<uint32_t> { completion });
      assert (timer.pending == late && timer.fault == UfsFault::Timer);
    } else {
      assert (!controller.read32 (kIs) && controller.written (kUic) == std::vector<uint32_t> { 0x02 });
      assert ((controller.written (kIs) == std::vector<uint32_t> { completion, completion }));
    }
  }

  boot ();
  assert (hostAutoHibernateStart (5));
  controller.writes.clear ();
  controller.faultBeforeUic = kUccs;
  controller.reply = { 0x16, 0 };
  controller.reg[kIs / 4] = kExit;
  assert (!hostRecoverFault ("late link startup completion", ~0U));
  assert (stops == 1 && !resetNops && !panics && gPower.timerFailed);
  assert (controller.read32 (kIs) == kUccs && gRootDiagnostic.linkStatus == kUccs && timer.pending == kUccs);
  assert (controller.written (kUic).empty () && (controller.written (kIs) == std::vector<uint32_t> { 0, kUccs }));
  assertNoIo ();
}

void testResetPowerFailure ()
{
  struct Fault {
    uint32_t completion, next, following;
    bool physical;
    uint32_t status = kUccs | ufs_reset::kIsUpms | kExit;
  };
  auto check = [] (bool irq, unsigned failures, const Fault &fault, bool startup = false) {
    boot (irq);
    assert (hostSuspend ());
    controller.writes.clear ();
    controller.reply = { 0x18, kUccs | kExit, 1 };
    controller.resetPowerAtStartup = startup;
    controller.resetPowerFaults = failures;
    controller.resetPower = fault.completion;
    controller.resetNextPower = fault.next;
    controller.resetFollowingPower = fault.following;
    controller.resetPowerStatus = fault.status;
    const bool restored = fault.physical && failures < ufs_reset::kHostResets;
    const unsigned attempts = fault.physical ? failures + unsigned (restored) : 1;
    assert (hostResume () == restored);
    assert (gPower.timerFailed == !fault.physical && panics == unsigned (fault.physical && !restored));
    assert (resetRuns == 1 && stops == attempts && resetNops == unsigned (restored) && !nops && !lastRung);
    assert (engine.recoveries == unsigned (irq) && engine.recovered == unsigned (irq && restored) && !port.scheduled);
    assert (gHost.ready == restored && gHostHeld != restored && controller.written (kDoorbell).empty ());
    assert (controller.read32 (kIs) == (restored ? 0U : fault.status));
    assertNoHibern8Ack ();
    if (!restored && !startup && ufsUicPowerError (ufsUicPower (fault.completion))) {
      const char *why = fault.completion == kPwrError ? "PA_PWRMODE PWR_ERROR_CAP" : "PA_PWRMODE PWR_FATAL_ERROR";
      assert (!std::strcmp (gPower.lastWhy, why));
    }

    unsigned commands = 0;
    uint32_t attribute = 0;
    bool pending = false;
    for (const auto &write : controller.writes) {
      if (write.offset == kHce && !write.value) pending = false;
      if (pending && write.offset == kIs) assert (!(write.value & fault.status));
      if (write.offset == kArg1) attribute = write.value >> 16;
      if (write.offset == kUic && (startup ? write.value == 0x16 : write.value == 0x02 && attribute == ufs_reset::kAttrPwrMode))
        pending = ++commands <= failures;
    }
    assert (commands == attempts);
  };
  for (bool irq : { false, true }) {
    for (unsigned failures : { 1U, ufs_reset::kHostResets }) {
      for (const Fault &fault : { Fault { kPwrError, 0, 0, true }, { kPwrFatalError, 0, 0, true },
                                 { kPwrError, kPwrLocal, 0, true }, { kPwrFatalError, kPwrLocal, 0, true },
                                 { kPwrLocal, kPwrError, kPwrLocal, true }, { kPwrLocal, kPwrFatalError, kPwrLocal, true },
                                 { kPwrError, kPwrLocal, 0, true, kUccs | kExit }, { kPwrLocal, 0, 0, false } })
        check (irq, failures, fault);
      for (uint32_t uh : { kExit, kEnter, kExit | kEnter }) {
        for (uint32_t power : { kPwrLocal, kPwrError, kPwrFatalError })
          check (irq, failures, { power, kPwrLocal, 0, power != kPwrLocal, kUccs | uh }, true);
      }
    }
  }
}

void testResetStartupPowerRefusal ()
{
  enum class FaultSite { Issued, PendingCompletion, PowerOnly };
  for (bool irq : { false, true }) for (FaultSite site : { FaultSite::Issued, FaultSite::PendingCompletion, FaultSite::PowerOnly }) {
    for (uint32_t power : { kPwrLocal, kPwrBusy, kPwrError, kPwrFatalError }) {
      for (uint32_t uh : { kExit, kEnter, kExit | kEnter }) {
        boot (irq);
        assert (hostSuspend ());
        controller.writes.clear ();
        controller.reg[kUtrlrsr / 4] = 0;  // The wake needs a reset for a lost request list.
        controller.faultBeforeStartupRetry = uh;
        const bool preIssue = site != FaultSite::Issued;
        if (preIssue) {
          if (site == FaultSite::PendingCompletion) controller.faultBeforeUic = kUccs;
          controller.powerBeforeUic = power;
        } else {
          controller.resetPowerAtStartup = true;
          controller.resetPowerFaults = 1;
          controller.resetPowerStatus = kUccs;
          controller.resetPowerResult = 1;
          controller.resetPower = power;
          controller.resetNextPower = kPwrLocal;
        }
        const bool physical = ufsUicPowerError (ufsUicPower (power));
        const bool restored = physical || (site == FaultSite::PowerOnly && power == kPwrLocal);
        assert (hostResume () == restored);
        assert (resetRuns == 1 && stops == 1U + unsigned (physical) && resetNops == unsigned (restored));
        assert (gPower.timerFailed != restored && !panics && !nops && !lastRung && controller.written (kDoorbell).empty ());
        const bool retriedStartup = site == FaultSite::PowerOnly ? power != kPwrLocal : preIssue == physical;
        assert (controller.faultBeforeStartupRetry == (retriedStartup ? 0U : uh) && !controller.powerBeforeUic);
        unsigned startups = 0, attempts = 0;
        for (const auto &write : controller.writes) {
          if (write.offset == kUic && write.value == 0x16) ++startups;
          if (write.offset == kHce && write.value) ++attempts;
          if (write.offset == kUtrlrsr && write.value) assert (restored && attempts == stops);
        }
        assert (startups == unsigned (!preIssue) + unsigned (restored));
        assertNoHibern8Ack ();
      }
    }
  }
}

void testAmbiguousPowerEvent ()
{
  for (bool lateUccs : { false, true }) {
    for (bool waking : { false, true }) {
      for (bool interrupts : { false, true }) {
        boot (interrupts);
        if (waking) assert (hostSuspend ());
        controller.writes.clear ();
        const uint32_t command = waking ? 0x18U : 0x17U;
        const uint32_t event = lateUccs ? kUccs : kEnter | kExit;
        if (lateUccs) {
          controller.argsBeforeFault = 1; // Skip the TX-state query.
          controller.faultBeforeUic = kUccs;
          controller.reply = { command, waking ? kExit : kEnter };
        } else {
          controller.reply = { command, kUccs | event };
        }
        assert (!timer.active ());
        if (waking) assert (hostResume () == interrupts);
        else assert (!hostSuspend ());
        assert (!panics && resetRuns == unsigned (interrupts));
        if (lateUccs) {
          for (uint32_t submitted : controller.written (kUic)) assert (submitted != command);
        }
        if (interrupts) {
          assert ((incident & event) == event);
          assert (engine.recoveries == 1 && engine.recovered == 1 && !port.scheduled);
          assert (gHost.ready && !gHostHeld && !timer.active ());
        } else {
          assert ((controller.read32 (kIs) & event) == event);
          assert ((timer.pending & event) == event);
          assert (gPower.timerFailed && timer.unsafe () && gHostHeld);
          assertNoIo ();
        }
        assertNoHibern8Ack ();
      }
    }
  }
}

enum class TimerFailure { CleanClear, StickyClear, NoReadback };

void injectRearmFailure (TimerFailure failure)
{
  controller.wrongTimer = failure == TimerFailure::NoReadback ? 0 : k150Ms;
  controller.clearSticks = failure == TimerFailure::StickyClear;
  controller.unreadableOnArm = failure == TimerFailure::NoReadback;
}

void checkStartupFailure (const char *reason, bool timerOnly, bool transportFailure = true)
{
  assert (!panics);
  for (bool enabled : { false, true }) {
    gRootDiagnosticEnabled = enabled;
    native_ufs_root_failure = nullptr;
    diagnosticLogs = 0;
    const uint64_t before = ticks;
    rootDiagnosticFailure (reason, hostStartupFault (transportFailure));
    assert (native_ufs_root_failure == reason && diagnosticLogs == (enabled ? 2U : 1U));
    assert (std::strstr (diagnosticText, enabled ? "UFS ROOT FAILURE" : "NativeUfs: FAILED"));
    if (enabled) assert (std::strstr (diagnosticText, "QUEUE rsr=") && std::strstr (diagnosticText, "LINK tx="));
    assert (panics == unsigned (enabled && !timerOnly));
    if (!panics) assert (ticks == before);
  }
  gRootDiagnosticEnabled = false;
}

void testStartupDiagnostics ()
{
  for (bool interrupts : { false, true }) {
    for (auto fault : { TimerFailure::StickyClear, TimerFailure::NoReadback }) {
      boot (interrupts);
      injectRearmFailure (fault);
      assert (!hostAutoHibernateStart (5));
      assertNoIo ();
      checkStartupFailure ("auto-hibernate not verified", true);
    }

    // A transport failure during the first GPT read inherits the cause
    // from polling or the final IRQ recovery, including a failed HCE stop.
    for (uint32_t fatal : { 0U, 0x80U }) {
      boot (interrupts);
      assert (hostAutoHibernateStart (5));
      controller.reg[kIs / 4] = kExit | fatal;
      controller.hceSticks = true;
      uint8_t block[4096];
      const IOReturn readStatus = hostRead4k (0, 1, 1, block);
      assert (readStatus == kIOReturnNotReady);
      assertNoIo ();
      checkStartupFailure ("GPT header read", !fatal, readStatus != kIOReturnSuccess);
    }

    // A concurrent UH must not hide loss of the running list before the first GPT read.
    for (uint32_t hcs : { 0x10dU, 0x10eU }) {
      boot (interrupts);
      assert (hostAutoHibernateStart (5));
      controller.reg[kHcs / 4] = hcs;
      controller.reg[kIs / 4] = kExit;
      controller.hceSticks = true;
      uint8_t block[4096];
      assert (hostRead4k (0, 1, 1, block) == kIOReturnNotReady);
      assert (resetRuns == unsigned (interrupts) && !stops && !gPower.timerFailed);
      assertNoIo ();
      assertNoHibern8Ack ();
      checkStartupFailure ("GPT header read", false);
    }
  }

  // The rejected IRQ submit is the only witness if HCS recovers before the worker.
  for (uint32_t hcs : { 0x10dU, 0x10eU }) for (uint32_t event : { kExit, kEnter, kExit | kEnter }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.reg[kHcs / 4] = hcs;
    controller.hceSticks = true;
    assert (engine.submitDirect (0, 0, ticks + 5000));
    assert (engine.isRecovering () && port.scheduled == 1 && !port.directDone);
    controller.reg[kHcs / 4] = 0x10f;
    controller.reg[kIs / 4] = event;
    assert (!hostRecoverRun ("list lost before first submit"));
    assert (!timer.listLostAtSubmit && resetRuns == 1 && !stops && !gPower.timerFailed && timer.fault == UfsFault::Link);
    assert (port.directDone && !port.directLive && port.directStatus == kUfsAsyncFatal);
    assert (controller.read32 (kIs) == event && !engine.outstandingMask ());
    assertNoIo ();
    assertNoHibern8Ack ();
    checkStartupFailure ("GPT header read", false);
  }

  const char *why = "";
  boot (false);
  controller.reg[kAhit / 4] = kFiveMs;
  controller.clearSticks = true;
  IOLockLock (&hostLock);
  assert (!hostStartQueue (&why));
  IOLockUnlock (&hostLock);
  checkStartupFailure (why, true);

  for (uint32_t fatal : { 0U, 0x80U }) {
    boot (false);
    controller.reg[kAhit / 4] = kFiveMs;
    controller.reg[kIs / 4] = kEnter | fatal;
    assert (!hostStopQueue (&why) && controller.writes.empty ());
    checkStartupFailure (why, !fatal);
  }

  // Once reset stopped the original interval, an independent failed
  // link restart must still trigger the requested diagnostic panic.
  boot ();
  controller.badRestarts = ufs_reset::kHostResets;
  injectRearmFailure (TimerFailure::StickyClear);
  assert (!hostAutoHibernateStart (5) && stops == ufs_reset::kHostResets);
  checkStartupFailure ("auto-hibernate not verified", false);

  // A timer IRQ can take the transport down after successful DMA but
  // before the CPU has finished checking the bytes returned by that read.
  for (const char *reason : { "GPT header CRC/revision", "GPT entries CRC" }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.reg[kIs / 4] = kExit;
    controller.hceSticks = true;
    assert (!engine.handleInterrupt () && !hostRecoverRun ("IRQ after successful read"));
    assert (engine.isDown () && gPower.timerFailed && hostStartupFault () == UfsFault::Timer);
    checkStartupFailure (reason, false, false);
  }
}

void triggerDeferredRecovery ()
{
  controller.reg[kIs / 4] |= 0x80;
  assert (queue.paused && !controller.reg[kIe / 4]);
  assert (!engine.handleInterrupt () && !engine.isRecovering () && !port.scheduled);
  assert (controller.reg[kIs / 4] & 0x80);
}

void testPowerTimer ()
{
  boot ();
  assert (hostAutoHibernateStart (150) && hostSuspend ());
  assert (gHostHeld && !controller.clocksUp && controller.lane == 1 && !timer.active ());
  assert (hostResume ());
  assert (gPower.state == UfsPower::On && gPower.resumes == 1 && holdWakes == 1);
  assert (!gHostHeld && controller.clocksUp && controller.lane == 5 && timer.active () == k150Ms);
  assert ((controller.written (kAhit) == std::vector<uint32_t> { k150Ms, 0, k150Ms }));

  boot ();
  assert (hostAutoHibernateStart (5));
  beforeIrqPause = [] {
    assert (hostLock.held && !queue.paused);
    controller.reg[kIs / 4] |= 0x80;
    assert (!engine.handleInterrupt () && engine.isRecovering () && port.scheduled == 1);
  };
  assert (!hostSuspend () && !queue.paused && !gateCalls && !gHostHeld && !nops);
  assert (gHost.ready && !gHost.down && !panics);
  assert (resetRuns == 1 && engine.recoveries == 1 && engine.recovered == 1 && port.scheduled == 1);
  assert (hostRecoverRun ("stale scheduled worker") && resetRuns == 1);

  for (TimerFailure fault : { TimerFailure::CleanClear, TimerFailure::StickyClear, TimerFailure::NoReadback }) {
    const bool safe = fault == TimerFailure::CleanClear;
    boot ();
    assert (hostAutoHibernateStart (5));
    gateWorks = false;
    duringGate = [fault] { injectRearmFailure (fault); };
    assert (!hostSuspend () && !panics && nops == 1);
    assert (resetRuns == unsigned (!safe) && stops == unsigned (!safe));
    if (safe) {
      assert (gHost.ready && !gHostHeld && !timer.active () && gPower.state == UfsPower::On);
    } else {
      assert (gPower.timerFailed && gHostHeld && !holdWakes && !engine.recovered);
      assertOnlyProbe ();
    }

    for (bool deferred : { false, true }) {
      boot ();
      assert (hostAutoHibernateStart (5));
      if (deferred) duringGate = triggerDeferredRecovery;
      assert (hostSuspend ());
      assert (!port.scheduled);
      if (deferred) triggerDeferredRecovery ();
      injectRearmFailure (fault);
      assert (hostResume () == safe);
      assert (!panics && nops == unsigned (!deferred));
      assert (resetRuns == unsigned (deferred || !safe) && stops == resetRuns);
      if (safe) {
        assert (gHost.ready && !gHostHeld && holdWakes == 1 && !timer.active () && gPower.resumes == 1);
      } else {
        assert (gPower.timerFailed && gHostHeld && !holdWakes && !engine.recovered);
        if (deferred) assertNoIo ();
        else assertOnlyProbe ();
      }
      assert (hostRecoverRun ("stale scheduled callback") == safe);
      assert (resetRuns == unsigned (deferred || !safe));
    }
  }
}

void testTransferReadinessAfterAhitClear ()
{
  enum class Path { Wake, ResetWake, SuspendRollback };
  struct Sample { uint32_t hcs = 0x10f, is = 0, ahit = 0; bool atIs = false; };
  auto check = [] (bool irq, Path path, const Sample &sample, bool atRelease) {
    const bool timerFault = sample.is || sample.ahit;
    const bool ready = (sample.hcs == 0x10f || sample.hcs == 0x10b) && !timerFault;
    const bool resetting = path == Path::ResetWake, rollback = path == Path::SuspendRollback;
    boot (irq);
    assert (hostAutoHibernateStart (5));
    if (!rollback) assert (hostSuspend ());
    controller.writes.clear ();
    if (resetting) controller.reg[kUtrlba / 4] ^= 0x1000;
    gateWorks = !rollback;
    controller.hceSticks = !atRelease && !ready && !resetting;
    controller.answerRead = true;
    injectRearmFailure (TimerFailure::CleanClear);
    unsigned injections = 0;
    uint32_t priorIs = 0;
    auto inject = [&] {
      assert (hostLock.held != atRelease && gHostHeld && !holdWakes);
      priorIs = controller.reg[kIs / 4];
      if (sample.atIs) controller.hcsOnIsRead = sample.hcs;
      else controller.reg[kHcs / 4] = sample.hcs;
      controller.reg[kIs / 4] |= sample.is;
      controller.reg[kAhit / 4] = sample.ahit;
      ++injections;
    };
    controller.duringPeerGet = [&] {
      if (timer.observed != k150Ms) return;  // Skip the reset's initial link setup.
      assert (hostLock.held && gHostHeld && !holdWakes);
      assert (!controller.read32 (kAhit) && !timer.active () && !controller.read32 (kArg2));
      assert (resetNops == unsigned (resetting) && nops == unsigned (!resetting));
      if (atRelease) beforeHostLock = inject;
      else inject ();
    };

    const bool powerTransitioned = rollback ? hostSuspend () : hostResume ();
    assert (injections == 1 && !beforeHostLock);
    auto expected = resetting ? std::vector<uint32_t> {} : std::vector<uint32_t> { ufsSlot (0).bit };
    assert (controller.written (kDoorbell) == expected);
    if (!ready) {
      assertReadRefused ();
      assert (!powerTransitioned && gPower.state == UfsPower::Failed && gHostHeld && gHost.down && !gHost.ready);
      assert (!holdWakes && terminalFailures == 1 && controller.read32 (kHcs) == sample.hcs);
      assert (gPower.timerFailed == timerFault && timer.fault == (timerFault ? UfsFault::Timer : UfsFault::Link));
      assert (!controller.read32 (kAhit));
      if (atRelease) assert (panics == unsigned (!timerFault));
      if (timerFault) {
        assert (controller.read32 (kIs) == (priorIs | sample.is) && (timer.pending & kUfsHibern8) == sample.is);
      }
    } else {
      assert (powerTransitioned == !rollback && gPower.state == UfsPower::On && !gHostHeld && !gHost.down && gHost.ready);
      assert (holdWakes == 1 && !terminalFailures && !panics && !controller.read32 (kAhit));
      uint8_t block[4096];
      assert (hostRead4k (0, 1, 1, block) == kIOReturnSuccess);
      expected.push_back (ufsSlot (0).bit);
      assert (controller.written (kDoorbell) == expected);
      for (uint8_t byte : block) assert (byte == 0x5a);
    }
    if (atRelease || ready) assert (resetRuns == unsigned (resetting) && stops == resetRuns);
  };

  for (bool irq : { false, true }) {
    for (Path path : { Path::Wake, Path::ResetWake, Path::SuspendRollback }) {
      for (Sample sample : { Sample {}, Sample { 0x10d }, Sample { 0x10e },
                             Sample { 0x10d, 0, 0, true }, Sample { 0x10e, 0, 0, true },
                             Sample { 0x10f, kExit | kEnter }, Sample { 0x10f, 0, kFiveMs } })
        check (irq, path, sample, true);
    }
    for (Path path : { Path::Wake, Path::ResetWake }) {
      // UCRDY is required here. UTMRLRDY is not needed for a data transfer.
      for (uint32_t hcs : { 0x10dU, 0x10eU, 0x107U, 0x10fU, 0x10bU }) check (irq, path, { hcs }, false);
    }
  }
}

void testSuspendInFlightAbort ()
{
  for (bool irq : { false, true }) for (bool doorbell : { false, true }) {
    boot (irq);
    assert (hostAutoHibernateStart (5));
    controller.writes.clear ();
    UfsSlot admitted;
    if (doorbell) controller.reg[kDoorbell / 4] = ufsSlot (0).bit;
    else assert (hostSlotTake (&admitted));
    controller.reg[kHcs / 4] = 0x10d;

    UfsSuspendAbort abort;
    assert (!hostSuspend (&abort) && abort.kind == UfsAbort::InFlight);
    assert (!std::strcmp (abort.why, doorbell ? "a doorbell is set with the queue drained" : "the queue did not drain"));
    assert (gPower.state == UfsPower::On && gHost.ready && !gHost.down && !gHostHeld && holdWakes == 1);
    assert (timer.active () == kFiveMs && !resetRuns && !nops && !panics && !gateCalls && controller.writes.empty ());
    if (!doorbell) hostSlotGive (admitted);
  }
}

void testReleaseFailureStopsIrqAdmission ()
{
  enum class Delivery { BeforeRelease, AfterRelease, ClocksDown };
  auto check = [] (bool rollback, uint32_t event, Delivery delivery) {
    const bool clocksUp = delivery != Delivery::ClocksDown;
    const bool interruptFirst = delivery == Delivery::BeforeRelease;
    boot ();
    assert (hostAutoHibernateStart (5));
    if (!rollback) assert (hostSuspend ());
    gateWorks = !rollback;
    controller.writes.clear ();
    uint32_t priorIs = 0, priorIe = 0;
    std::vector<uint32_t> priorAcks;
    controller.duringAhitArm = [&] {
      if (recoverOwner) return;  // Do not re-inject the event while the recovery resets the controller.
      assert (hostLock.held && !beforeHostLock);
      beforeHostLock = [&] {
        assert (!hostLock.held && gHostHeld && !holdWakes);
        assert (timer.active () == kFiveMs && controller.read32 (kAhit) == kFiveMs);
        priorIe = controller.read32 (kIe);
        assert ((priorIe & event) == event);
        priorIs = controller.read32 (kIs);
        priorAcks = controller.written (kIs);
        controller.reg[kIs / 4] |= event;
        controller.clocksUp = clocksUp;
        if (interruptFirst) {
          controller.hceSticks = true;  // Make the in-progress recovery fail at the controller stop.
          assert (!engine.handleInterrupt () && engine.isRecovering () && port.scheduled == 1);
        }
      };
    };

    assert (!(rollback ? hostSuspend () : hostResume ()) && !beforeHostLock);
    assert (gPower.state == UfsPower::Failed && gHostHeld && gHost.down && !gHost.ready && !holdWakes);
    assert (terminalFailures == 1 && gPower.timerFailed == clocksUp && panics == unsigned (!clocksUp));
    assert (controller.reg[kIe / 4] == (clocksUp ? 0 : priorIe));
    assert (engine.isDown () && !engine.isRecovering () && !engine.outstandingMask ());
    assert (queue.paused == !interruptFirst);

    const auto ieWrites = controller.written (kIe);
    assert (!engine.handleInterrupt () && !hostRecoverRun ("delayed release IRQ"));
    assert (resetRuns == unsigned (interruptFirst) && !stops && !resetNops && !lastRung);
    assert (engine.recoveries == unsigned (interruptFirst) && !engine.recovered);
    assert (port.scheduled == unsigned (interruptFirst));
    assert (controller.written (kIs) == priorAcks);
    if (interruptFirst) {
      // hostRecoverRun ran before the sleep hold release and failed. The transport is
      // down and IRQ admission stays stopped: a late handler only re-masks IE.
      assert (!controller.read32 (kIe));
      const auto ieAfter = controller.written (kIe);
      assert (ieAfter.size () == ieWrites.size () + 1 && ieAfter.back () == 0);
      assert (!timer.pending);
    } else {
      assert (controller.written (kIe) == ieWrites);
      if (clocksUp) assert (timer.fault == UfsFault::Timer && (timer.pending & kUfsHibern8) == event);
    }
    assert (controller.reg[kIs / 4] == (priorIs | event));
    assertOnlyProbe ();
    assertReadRefused ();
  };

  for (bool rollback : { false, true }) {
    for (Delivery delivery : { Delivery::BeforeRelease, Delivery::AfterRelease }) {
      for (uint32_t event : { kExit, kEnter, kExit | kEnter }) check (rollback, event, delivery);
    }
    check (rollback, kExit, Delivery::ClocksDown);
  }
}

enum class ReleaseRecovery { Physical, Timer, Unissued };
struct ReleaseStatus { uint32_t is = 0, uecdl = 0, isAtHcs = 0, hcsAtIs = 0; };

void checkCompletedReleaseRecovery (bool rollback, ReleaseRecovery recovery, bool timerOnly, ReleaseStatus late = {})
{
  boot ();
  assert (hostAutoHibernateStart (5));
  if (!rollback) assert (hostSuspend ());
  gateWorks = !rollback;
  controller.writes.clear ();

  const bool unissued = recovery == ReleaseRecovery::Unissued;
  const uint32_t irq = recovery == ReleaseRecovery::Physical ? 0x80 : kExit;
  size_t writesAtFailure = 0;
  uint32_t isAtFailure = 0;
  controller.duringAhitArm = [&] {
    if (recoverOwner) return;
    assert (hostLock.held && !beforeHostLock);
    beforeHostLock = [&] {
      assert (!hostLock.held && gHostHeld && !holdWakes && timer.active () == kFiveMs);
      assert (controller.read32 (kIe) & irq);
      if (unissued) {
        injectRearmFailure (TimerFailure::CleanClear);
        controller.argsBeforeFault = 2;  // Skip link startup and the peer query before the list starts.
        controller.powerBeforeUic = kPwrBusy;
      } else controller.hceSticks = true;
      const uint32_t priorIs = controller.read32 (kIs);
      controller.reg[kIs / 4] |= irq;
      const size_t priorUic = controller.written (kUic).size ();
      assert (!engine.handleInterrupt () && engine.isRecovering () && port.scheduled == 1);
      assert (!hostRecoverRun ("IRQ after link restore"));
      assert (!hostLock.held && gHostHeld && gHost.down && !gHost.ready && !holdWakes);
      assert (gPower.holdOwner == UfsHoldOwner::Sleep && gPower.timerFailed == (recovery == ReleaseRecovery::Timer));
      assert (engine.isDown () && !engine.isRecovering () && !controller.read32 (kIe));
      isAtFailure = controller.read32 (kIs);
      assert (isAtFailure == (unissued ? 0 : priorIs | irq));
      if (unissued) {
        assert (timer.fault == UfsFault::Busy && !controller.read32 (kAhit));
        assert (controller.read32 (kHcs) == (kPwrLocal | 0x0f));
        const auto commands = controller.written (kUic);
        assert (commands.size () == priorUic + 2 && commands.back () == 0x03);
      }
      writesAtFailure = controller.writes.size ();
      controller.reg[kIs / 4] |= late.is;
      controller.reg[kUecdl / 4] = late.uecdl;
      controller.isOnHcsRead = late.isAtHcs;
      controller.hcsOnIsRead = late.hcsAtIs;
    };
  };

  UfsSuspendAbort abort;
  assert (!(rollback ? hostSuspend (&abort) : hostResume ()) && !beforeHostLock && writesAtFailure);
  if (rollback) assert (abort.kind == UfsAbort::Link && abort.number == 1 && gPower.aborts == 1);
  assert (gPower.state == UfsPower::Failed && gPower.holdOwner == UfsHoldOwner::None);
  assert (gPower.timerFailed == timerOnly && panics == unsigned (!timerOnly));
  assert (gHost.down && gHostHeld && !gHost.ready && !holdWakes && terminalFailures == 1);
  assert (engine.isDown () && !engine.isRecovering () && !controller.read32 (kIe));
  assert (!controller.isOnHcsRead && !controller.hcsOnIsRead);
  const uint32_t lateIs = late.is | late.isAtHcs;
  assert (controller.read32 (kIs) == (isAtFailure | lateIs));
  if (unissued && timerOnly) assert ((timer.pending & kUfsHibern8) == (lateIs & kUfsHibern8));
  if (late.uecdl) assert (timer.uecdl () == late.uecdl && gRootDiagnostic.uic[1] == late.uecdl);
  assert (controller.writes.size () == writesAtFailure);
  assert (!hostRecoverRun ("delayed IRQ after failed release") && !lastRung);
  assert (resetRuns == 1 && stops == unsigned (unissued) && resetNops == stops);
  assertOnlyProbe ();
  assertReadRefused ();
}

void testCompletedReleaseRecovery ()
{
  for (bool rollback : { false, true }) {
    checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Physical, false);
    checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Timer, true);
    checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, false);
    for (uint32_t event : { kExit, kEnter, kExit | kEnter }) {
      checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, true, { event });
      checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, true, { 0, 0, event });
    }
    checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, false, { kExit | 0x80 });
    checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, false, { kExit | kUfsUicError, kUecdlValid | kPaInitError });
    for (uint32_t hcs : { 0x10dU, 0x10eU, 0x40fU, 0x50fU })
      checkCompletedReleaseRecovery (rollback, ReleaseRecovery::Unissued, false, { kExit, 0, 0, hcs });
  }
}

void testSuspendTimerRollback ()
{
  for (bool interrupts : { false, true }) {
    for (bool appearsDuringDisarm : { false, true }) {
      for (bool silent : { false, true }) {
        boot (interrupts);
        assert (hostAutoHibernateStart (0));
        controller.lane = kTxHibern8;
        if (appearsDuringDisarm) {
          controller.timerOnIdleCheck = true;
          controller.eventWithTimerOnIdleCheck = 0;
        } else {
          controller.reg[kAhit / 4] = kFiveMs;
        }
        controller.reply = { 0x01, kUccs, 1 }; // The first local DME_GET fails.
        controller.refusePeer = silent;
        controller.duringPeerGet = [] {
          assert (hostLock.held && gHostHeld && !holdWakes);
          assert (controller.written (kDoorbell).empty ());
        };

        assert (!hostSuspend ());
        const auto commands = controller.written (kUic);
        assert (commands.size () >= 4);
        assert (commands[0] == 0x01 && commands[1] == 0x03 && commands[2] == 0x18 && commands[3] == 0x03);
        assert (gPower.ahitSaved == (appearsDuringDisarm ? k150Ms : kFiveMs));
        assert (gPower.abortKind == UfsAbort::Link && !gPower.ahitRuntime && !controller.read32 (kAhit));
        assert (!gateCalls && !nops && !panics && !gPower.timerFailed);
        assert (controller.written (kDoorbell).empty ());

        unsigned slot;
        if (silent) {
          assert (gPower.state == UfsPower::Failed && gHostHeld && !holdWakes);
          assert (hostSlotTryTakeBatch (1, &slot) == 0);
          assert (resetRuns == unsigned (interrupts) && !resetNops && !lastRung);
          assertNoIo ();
        } else {
          assert (commands.size () == 4 && !resetRuns && !timer.active () && controller.lane == 5);
          assert (gPower.state == UfsPower::On && !gHostHeld && holdWakes == 1);
          assert (hostSlotTryTakeBatch (1, &slot) == 1);
          hostSlotGive (ufsSlot (slot));

          // A later suspend with AHIT already off has no residual evidence.
          controller.writes.clear ();
          controller.refusePeer = true;
          assert (!hostSuspend ());
          assert (controller.written (kUic) == std::vector<uint32_t> { 0x01 });
          assert (!gPower.ahitSaved && !gHostHeld && holdWakes == 2 && gHost.ready);
          assert (controller.written (kDoorbell).empty ());
        }
      }
    }
  }
}

void testPhysicalLoss ()
{
  // A correct nonzero timer readback is not evidence of an automatic
  // fault. PWR_ERROR_CAP or PWR_FATAL_ERROR belongs to the physical link.
  for (bool beforeWrite : { false, true }) {
    boot (false);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    if (beforeWrite) controller.powerAfterProbe = kPwrError;
    else controller.powerOnArm = kPwrError;
    assert (hostResume () && !panics && !gPower.timerFailed && resetRuns == 1);
    assert (stops == 1 && nops == 1 && resetNops == 1 && timer.active () == kFiveMs);
    unsigned armed = 0;
    for (uint32_t value : controller.written (kAhit)) armed += value == kFiveMs;
    assert (armed == (beforeWrite ? 1U : 2U));
  }
  for (bool deferred : { false, true }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    if (deferred) { assert (hostSuspend ()); triggerDeferredRecovery (); }
    else controller.reg[kIs / 4] = kExit;
    controller.powerOnArm = 0x500;
    assert (!(deferred ? hostResume () : hostRecoverFault ("power failure at rearm", ~0U)));
    assert (timer.observed == kFiveMs && timer.fault == UfsFault::Link && !gPower.timerFailed);
    assert (panics == unsigned (deferred) && resetRuns == 1 && !engine.recovered && !lastRung);
    assert (!std::strcmp (gPower.lastStep, "link check"));
    assertNoIo ();
  }

  // A peer refusing access makes reset try a manual exit. A matching
  // failed exit belongs to the command even at the outer retry decision.
  boot ();
  assert (hostAutoHibernateStart (5));
  controller.refusePeer = true;
  controller.reply = { 0x18, kUccs | kExit, 1 };
  controller.reg[kIs / 4] = kExit;
  assert (!hostRecoverFault ("reset peer failure", ~0U));
  assert (!panics && !gPower.timerFailed && stops == ufs_reset::kHostResets && !resetNops);
  assert ((controller.read32 (kIs) & (kUccs | kExit)) == (kUccs | kExit));
  assertNoHibern8Ack ();
  assertNoIo ();

  // The timer is off and no UH event is pending. UPMCRS errors and a
  // missing UCRDY require the physical reset even in polling mode.
  for (uint32_t hcs : { 0x0fU | kPwrError, 0x0fU & ~kUcrdy }) {
    boot (false);
    assert (hostSuspend ());
    controller.reg[kHcs / 4] = hcs;
    assert (hostResume () && resetRuns == 1 && stops == 1 && !nops);
    assert (!gPower.timerFailed && !panics && gHost.ready && !gHostHeld);
  }

  // A failed manual enter still owns the matching event. A second UIC
  // command must not consume it as an unexpected automatic event.
  for (bool resultError : { false, true }) {
    for (bool restoreWorks : { false, true }) {
      boot (false);
      controller.reply = { 0x17, kUccs | kEnter, resultError ? 1U : 0U, resultError ? kPwrLocal : kPwrError };
      controller.badRestarts = restoreWorks ? 0 : ufs_reset::kHostResets;
      assert (!hostSuspend () && resetRuns == 1 && !gPower.timerFailed && !nops);
      assert (stops == (restoreWorks ? 1U : ufs_reset::kHostResets));
      assert (panics == unsigned (!restoreWorks) && gHostHeld != restoreWorks && gHost.ready == restoreWorks);
      assert ((incident & (kUccs | kEnter)) == (kUccs | kEnter));
      assertNoHibern8Ack ();
    }
  }

  // Missing UCCS cannot turn an explicit manual power error into a timer failure.
  for (bool interrupts : { false, true }) {
    for (bool waking : { false, true }) {
      for (bool restoreWorks : { false, true }) {
        for (uint32_t power : { kPwrError, kPwrFatalError }) {
          boot (interrupts);
          if (waking) assert (hostSuspend ());
          controller.writes.clear ();
          const uint32_t event = waking ? kExit : kEnter;
          controller.reply = { waking ? 0x18U : 0x17U, event, 0, power };
          controller.badRestarts = restoreWorks ? 0 : ufs_reset::kHostResets;
          if (waking) assert (hostResume () == restoreWorks);
          else assert (!hostSuspend ());
          assert ((incident & (kUccs | kEnter | kExit)) == event);
          assert (resetRuns == 1 && stops == (restoreWorks ? 1U : ufs_reset::kHostResets));
          assert (engine.recoveries == unsigned (interrupts) && engine.recovered == unsigned (interrupts && restoreWorks));
          assert (!gPower.timerFailed && !port.scheduled && !nops && resetNops == unsigned (restoreWorks));
          assert (panics == unsigned (!restoreWorks) && gHost.ready == restoreWorks && gHostHeld != restoreWorks);
          assert (controller.written (kDoorbell).empty ());
          assertNoHibern8Ack ();
        }
      }
    }
  }

  for (bool deferred : { false, true }) {
    for (bool persistent : { false, true }) {
      boot ();
      assert (hostAutoHibernateStart (5));
      if (deferred) { assert (hostSuspend ()); triggerDeferredRecovery (); }
      else controller.reg[kIs / 4] = kExit;
      controller.badRestarts = persistent ? ufs_reset::kHostResets : 1;
      const bool ok = deferred ? hostResume () : hostRecoverFault ("ordinary recovery", ~0U);
      assert (ok != persistent && !gPower.timerFailed && resetRuns == 1);
      assert (stops == (persistent ? ufs_reset::kHostResets : 2U));
      assert (panics == unsigned (deferred && persistent) && !lastRung && !nops);
      assert (controller.written (kDoorbell).empty () && gHost.down == persistent && gHostHeld == persistent);
    }
  }

  for (bool exitFails : { false, true }) {
    boot (false);
    assert (!startIrq (true, false));
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    if (exitFails) controller.reply = { 0x18, kUccs | kExit, 0, 0 };
    else controller.probeAnswers = false;
    assert (hostResume () && gHost.ready && !gHostHeld);
    assert (!panics && resetRuns == 1 && stops == 1 && resetNops == 1 && !port.scheduled);
    assert (nops == unsigned (!exitFails));
    if (exitFails) {
      assert ((incident & (kUccs | kExit)) == (kUccs | kExit));
      assertNoHibern8Ack ();
    }
    for (uint32_t ie : controller.written (kIe)) assert (!ie);
  }

  for (bool clockLost : { false, true }) {
    boot ();
    duringGate = triggerDeferredRecovery;
    assert (hostSuspend () && !port.scheduled);
    restoreWorks = !clockLost;
    smmuWorks = false;
    assert (!hostResume () && panics == 1 && !gPower.timerFailed && !holdWakes);
    assert (!std::strcmp (lastPanic, clockLost ? "clock restore" : "SMMU restore"));
    assertNoIo ();
    assert (!hostRecoverRun ("worker after failed restore") && !resetRuns);
  }

  boot ();
  assert (hostSuspend ());
  controller.probeAnswers = resetNopWorks = false;
  assert (!hostResume () && panics == 1 && !gPower.timerFailed);
  assert (resetRuns == 1 && nops == 1 && resetNops == ufs_reset::kHostResets * ufs_reset::kNops);
  assertOnlyProbe ();

  boot ();
  assert (hostSuspend ());
  controller.writes.clear ();
  controller.reply = { 0x18, kUccs | kExit, 0, 0 };
  resetNopWorks = false;
  assert (!hostResume () && panics == 1 && !gPower.timerFailed);
  assert ((incident & (kUccs | kExit)) == (kUccs | kExit));
  assert (resetRuns == 1 && !nops && resetNops == ufs_reset::kHostResets * ufs_reset::kNops);
  assertNoHibern8Ack ();
  assertNoIo ();

  for (bool undo : { false, true }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.hceSticks = true;
    if (undo) {
      gateWorks = false;
      duringGate = [] { injectRearmFailure (TimerFailure::StickyClear); };
      assert (!hostSuspend ());
    } else {
      assert (hostSuspend ());
      injectRearmFailure (TimerFailure::StickyClear);
      assert (!hostResume ());
    }
    assert (!panics && gPower.timerFailed && gPower.state == UfsPower::Failed);
    assert (gHost.down && gHostHeld && !holdWakes && resetRuns == 1 && !stops && !resetNops);
    assert (controller.written (kHce) == std::vector<uint32_t> (ufs_reset::kHostResets, 0));
    assertOnlyProbe ();
  }

  boot ();
  assert (hostAutoHibernateStart (5) && hostSuspend ());
  controller.reply = { 0x18, kUccs | kExit, 1 };
  controller.hceSticks = true;
  assert (!hostResume () && panics == 1 && !gPower.timerFailed && !stops);
  assert ((incident & (kUccs | kExit)) == (kUccs | kExit));
  assert (controller.written (kHce) == std::vector<uint32_t> (ufs_reset::kHostResets, 0));
  assertNoIo ();
}

void testManualExitPaInitError ()
{
  constexpr uint32_t status = kExit | ufs_reset::kIsUe;
  for (bool interrupts : { false, true }) {
    for (uint32_t uecdl : { kUecdlValid | kPaInitError, kPaInitError, kUecdlValid | 1, UINT32_MAX }) {
      boot (interrupts, false);
      controller.reply = { 0x18, status, 0, kPwrLocal, 0, uecdl };
      assert (!manual (0x18));
      assert (gRootDiagnostic.linkStatus == status && controller.read32 (kIs) == status);
      assert (timer.fault == (uecdl == (kUecdlValid | kPaInitError) ? UfsFault::Link : UfsFault::Timer));
      assert (timer.pending == status && gRootDiagnostic.uic[1] == uecdl);
      assert (controller.uecdlReads == 1 && !controller.reg[kUecdl / 4] && !controller.read32 (kAhit));
      assert (!controller.read32 (kCap) && controller.written (kIs).empty ());
    }

    for (bool hceStops : { true, false }) {
      boot (interrupts, false);
      assert (hostSuspend () && !timer.active ());
      controller.writes.clear ();
      controller.reply = { 0x18, status, 0, kPwrLocal, 0, kUecdlValid | kPaInitError };
      gRootDiagnosticEnabled = !hceStops;
      controller.hceSticks = !hceStops;
      assert (hostResume () == hceStops);
      assert (incident == status && resetRuns == 1 && gPower.resets == 1 && !gPower.timerFailed);
      assert (uecdlAtReset == (kUecdlValid | kPaInitError) && controller.uecdlReads == 1);
      assert (stops == unsigned (hceStops) && resetNops == stops && !nops && !lastRung);
      assert (engine.recoveries == unsigned (interrupts) && engine.recovered == unsigned (interrupts && hceStops));
      assert (panics == unsigned (!hceStops) && gHost.ready == hceStops && gHostHeld != hceStops);
      assert (controller.written (kDoorbell).empty () && !controller.read32 (kAhit));
      assertNoHibern8Ack ();
      for (const auto &write : controller.writes) {
        if (write.offset == kHce && !write.value) break;
        if (write.offset == kIs) assert (!(write.value & status));
      }
      if (!hceStops) {
        assert (controller.read32 (kIs) == status && timer.pending == status);
        assert (gRootDiagnostic.uic[1] == (kUecdlValid | kPaInitError));
        assert (controller.written (kHce) == std::vector<uint32_t> (ufs_reset::kHostResets, 0));
      } else {
        IOLockLock (&hostLock);
        uint32_t errors[5];
        hostReadUicErrors (errors);
        assert (!errors[1] && !timer.pending && !timer.uecdlSnapshot () && controller.uecdlReads == 1);
        // A fresh error with a zero DL code must not inherit the retired PA_INIT.
        controller.reg[kIs / 4] = status;
        assert (hostUicTimerOnly (controller.read32 (kIs)));
        hostReadUicErrors (errors);
        IOLockUnlock (&hostLock);
        assert (!errors[1] && controller.uecdlReads == 2 && timer.uecdlSnapshot () && !timer.paInit ());
      }
    }
  }

  // The TX state query fails before any manual Hibern8 exit is issued.
  boot (false, false);
  assert (hostSuspend ());
  controller.writes.clear ();
  controller.reply = { 0x01, ufs_reset::kIsUe, 0, kPwrLocal, 0, kUecdlValid | 1 };
  assert (hostResume () && gHost.ready && !gHostHeld);
  assert (incident == ufs_reset::kIsUe && uecdlAtReset == (kUecdlValid | 1));
  assert (!gPower.timerFailed && !panics && resetRuns == 1 && stops == 1 && resetNops == 1);
  assert (!nops && controller.written (kDoorbell).empty () && !controller.read32 (kAhit));
}

void testPaInitAtUicHandoff ()
{
  constexpr uint32_t status = kExit | ufs_reset::kIsUe, uecdl = kUecdlValid | kPaInitError;
  for (bool irq : { false, true }) for (bool debug : { false, true }) for (bool late : { false, true }) {
    boot (irq, false);
    assert (hostSuspend ());
    controller.writes.clear ();
    gRootDiagnosticEnabled = debug;
    if (late) {
      controller.argsBeforeFault = 1; // The preceding TX state query finishes normally.
      controller.faultBeforeUic = status;
      controller.uecdlBeforeUic = uecdl;
    } else {
      controller.reg[kIs / 4] = status;
      controller.reg[kUecdl / 4] = uecdl;
    }
    assert (hostResume () && gHost.ready && !gHostHeld);
    assert (incident == status && uecdlAtReset == uecdl && gRootDiagnostic.uic[1] == uecdl);
    assert (controller.uecdlReads == 1 && !controller.reg[kUecdl / 4]);
    assert (!panics && !gPower.timerFailed && gPower.resets == 1 && !nops && !lastRung);
    assert (resetRuns == 1 && stops == 1 && resetNops == 1 && engine.recoveries == unsigned (irq));
    assert (controller.written (kDoorbell).empty () && !controller.read32 (kAhit));
    for (const auto &write : controller.writes) {
      if (write.offset == kHce && !write.value) break;
      if (write.offset == kIs) assert (!(write.value & status));
      if (write.offset == kUic) assert (write.value == 0x01);
    }
  }

  for (bool debug : { false, true }) for (bool duringStop : { false, true }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.writes.clear ();
    gRootDiagnosticEnabled = debug;
    controller.hceSticks = true;
    controller.reg[kIs / 4] = duringStop ? kExit : status;
    if (duringStop) controller.uecdlOnFailedStop = uecdl;
    else controller.reg[kUecdl / 4] = uecdl;
    // An earlier diagnostic snapshot must not consume the reset owner's evidence.
    recordTransport (kIOReturnIOError, 15);
    assert (!controller.uecdlReads);
    assert (!engine.handleInterrupt () && !hostRecoverRun ("pending PA_INIT"));
    assert (!panics && !gPower.timerFailed && gHost.down && gHostHeld && engine.isDown ());
    assert (resetRuns == 1 && !stops && !resetNops && !lastRung && !engine.recovered);
    assert (incident == (duringStop ? kExit : status) && controller.read32 (kIs) == status);
    assert ((timer.pending & ufs_reset::kIsUe) && !timer.timerOnly (status));
    assert (uecdlAtReset == uecdl && controller.uecdlReads == 1 && gRootDiagnostic.uic[1] == uecdl);
    assertNoHibern8Ack ();
    assertNoIo ();
  }

  // The first post-stop interval is independent of the initiating UH event.
  // Only a confirmed PA_INIT permits the existing bounded physical retry.
  for (uint32_t code : { uecdl, kPaInitError, kUecdlValid | 1, UINT32_MAX }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.writes.clear ();
    controller.reg[kIs / 4] = kExit;
    controller.uecdlAtNextRestart = code;
    const bool physical = code == uecdl;
    assert (hostRecoverFault ("restart PA_INIT", ~0U) == physical);
    assert (!panics && gPower.timerFailed != physical && gHost.ready == physical);
    assert (resetRuns == 1 && stops == (physical ? 2U : 1U) && resetNops == unsigned (physical));
    assert (engine.recoveries == 1 && engine.recovered == unsigned (physical) && !lastRung);
    assert (controller.written (kDoorbell).empty ());
    assert (controller.read32 (kIs) == (physical ? 0U : status));
    assertNoHibern8Ack ();
  }
}

void testIndependentUe ()
{
  constexpr uint32_t ue = ufs_reset::kIsUe, paInit = kUecdlValid | kPaInitError;
  for (bool irq : { false, true }) for (bool late : { false, true }) {
    for (uint32_t code : { paInit, kUecdlValid | 1, kPaInitError, UINT32_MAX, 0U }) {
      const bool physical = code == paInit;
      auto pending = [&] {
        boot (irq, false);
        if (late) {
          controller.faultBeforeUic = ue;
          controller.uecdlBeforeUic = code;
        } else {
          controller.reg[kIs / 4] = ue;
          controller.reg[kUecdl / 4] = code;
        }
      };
      pending ();
      // Only a valid PA_INIT blocks issue. A UE still present after issue
      // retains the manual command's existing error semantics.
      assert (!manual (0x18));
      assert (controller.written (kUic).size () == unsigned (!physical));
      assert (controller.read32 (kIs) & ue);
      if (physical) assert (timer.fault == UfsFault::Link && controller.uecdlReads == 1);
      for (uint32_t ack : controller.written (kIs)) assert (!(ack & ue));

      pending ();
      uint32_t value = UINT32_MAX;
      IOLockLock (&hostLock);
      assert (!hostDmeGetLocked (0x0041, 0, &value));
      IOLockUnlock (&hostLock);
      assert (value == UINT32_MAX && controller.written (kUic).empty () && !controller.uecdlReads);
      assert (controller.read32 (kIs) == ue && controller.reg[kUecdl / 4] == code);

      boot (irq);
      controller.reg[kUecdl / 4] = code;
      if (late) controller.faultOnArm = ue;
      else controller.reg[kIs / 4] = ue;
      IOLockLock (&hostLock);
      assert (hostSetAhit (kFiveMs) == !physical);
      IOLockUnlock (&hostLock);
      assert (controller.read32 (kIs) == ue && controller.written (kIs).empty ());
      if (physical) {
        assert (timer.fault == UfsFault::Link && timer.unsafe () && timer.pending == ue);
        assert (controller.uecdlReads == 1 && gRootDiagnostic.uic[1] == paInit);
        if (!late) for (uint32_t write : controller.written (kAhit)) assert (!write);
      } else {
        assert (!timer.pending && !timer.uecdlSnapshot () && timer.active () == kFiveMs);
        assert (controller.read32 (kAhit) == kFiveMs);
      }
    }
  }

  // UE must survive the broad startup W1C until its owner can read UECDL.
  for (bool after : { false, true }) for (uint32_t code : { paInit, kUecdlValid | 1 }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.writes.clear ();
    controller.reg[kIs / 4] = kExit;
    if (after) controller.uecdlAfterStartup = code;
    else controller.uecdlBeforeStartup = code;
    assert (hostRecoverFault ("startup UE", ~0U));
    const bool physical = code == paInit;
    assert (resetRuns == 1 && stops == (physical ? 2U : 1U) && resetNops == 1 && engine.recovered == 1);
    assert (!gPower.timerFailed && !panics && !lastRung && controller.written (kDoorbell).empty ());
    unsigned startups = 0, ueAcks = 0;
    for (const auto &write : controller.writes) {
      if (write.offset == kUic && write.value == 0x16) ++startups;
      if (write.offset == kIs && (write.value & ue)) { assert (startups); ++ueAcks; }
    }
    assert (startups == (physical && after ? 2U : 1U) && ueAcks == unsigned (!physical));
    assert (controller.uecdlReads && !timer.uecdlSnapshot () && !controller.read32 (kIs));
  }

  // A generic pre-startup sample cannot hide a new PA_INIT alongside UH.
  boot ();
  assert (hostAutoHibernateStart (5));
  controller.reg[kIs / 4] = kExit;
  controller.uecdlBeforeStartup = kUecdlValid | 1;
  controller.uecdlAfterStartup = paInit;
  controller.eventAfterUccs = kExit;
  assert (hostRecoverFault ("mixed startup error", ~0U));
  assert (!gPower.timerFailed && resetRuns == 1 && stops == 2 && resetNops == 1 && engine.recovered == 1);
  for (uint32_t ack : controller.written (kIs)) assert (!(ack & (ue | kUfsHibern8)));
}

void testUecdlAtAcknowledgement ()
{
  constexpr uint32_t generic = kUecdlValid | 1, paInit = kUecdlValid | kPaInitError;
  for (bool irq : { false, true }) for (bool queueStart : { false, true }) {
    for (uint32_t late : { 0U, kUecdlValid | 2, paInit }) {
      boot (irq);
      assert (hostSuspend ());
      controller.writes.clear ();
      controller.reg[kUtrlrsr / 4] = 0;
      if (queueStart) controller.uecdlAtListWrite = generic;
      else controller.uecdlAfterStartup = generic;
      controller.uecdlOnAck = late;
      const bool physical = late == paInit;
      assert (hostResume ());
      assert (resetRuns == 1 && stops == 1U + unsigned (physical) && resetNops == 1);
      assert (!gPower.timerFailed && !panics && !nops && !lastRung && controller.written (kDoorbell).empty ());
      assert (gRootDiagnostic.uic[1] == (physical ? paInit : generic) && controller.uecdlReads >= 2);
      assert (!controller.uecdlOnAck && !controller.read32 (kIs) && !timer.uecdlSnapshot ());
      unsigned acknowledgements = 0, listStarts = 0;
      bool waitingForReset = false;
      for (const auto &write : controller.writes) {
        if (write.offset == kIs && (write.value & kUfsUicError)) {
          ++acknowledgements;
          waitingForReset = physical;
        }
        if (write.offset == kHce && !write.value) waitingForReset = false;
        if (waitingForReset) assert (write.offset != kUic && (write.offset != kUtrlrsr || !write.value));
        if (write.offset == kUtrlrsr && write.value) ++listStarts;
      }
      assert (acknowledgements == 1 && listStarts == 1 && !waitingForReset);
    }
  }
}

void testWakeProbe ()
{
  boot (false);
  assert (hostAutoHibernateStart (5) && hostSuspend ());
  controller.powerAfterProbe = kPwrBusy;
  controller.eventAtArmCheck = kExit;
  controller.writes.clear ();
  assert (!hostResume () && !panics && !resetRuns && gPower.timerFailed);
  assert (timer.requested == kFiveMs && !timer.observed && timer.pending == kExit);
  assert (controller.written (kAhit).empty () && (controller.read32 (kIs) & kExit));
  assertOnlyProbe ();

  for (uint32_t changed : { k150Ms, UINT32_MAX }) {
    boot (false);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.probeTimerBeforeRing = changed;
    assert (!hostResume () && !panics && !resetRuns && !nops);
    assert (timer.unsafe () && timer.observed == changed && gPower.timerFailed);
    assert (gHost.down && gHostHeld && !gPolledOutstanding);
    assertNoIo ();
  }

  for (bool doorbellClears : { false, true }) {
    for (bool stopsController : { false, true }) {
      boot (false);
      assert (hostAutoHibernateStart (5) && hostSuspend ());
      controller.probeAnswers = false;
      controller.probeDropsDoorbell = doorbellClears;
      controller.hceSticks = !stopsController;
      const uint32_t probeBit = ufsSlot (0).bit;
      assert (hostResume () == stopsController);
      assert (resetRuns == 1 && !port.scheduled && !gPower.timerFailed);
      assert (ownedAtReset == probeBit && ocsAtReset == kUfsOcsInvalid);
      assert (doorbellAtReset == (doorbellClears ? 0 : probeBit));
      if (stopsController) {
        assert (stops == 1 && ownedAtStop == probeBit && !gPolledOutstanding);
        assert (gHost.ready && !gHostHeld && !panics);
      } else {
        assert (!stops && gPolledOutstanding == probeBit && gHost.down && gHostHeld && panics == 1);
      }
      assertOnlyProbe ();
    }
  }

  for (uint32_t event : { kEnter, kExit, kEnter | kExit }) {
    for (bool rung : { false, true }) {
      boot (false);
      assert (hostAutoHibernateStart (5) && hostSuspend ());
      controller.writes.clear ();
      controller.probeAnswers = false;
      if (rung) controller.probeFaultWhilePolling = event;
      else controller.probeFaultBeforeRing = event;
      assert (!hostResume () && !panics && !resetRuns && !port.scheduled);
      assert (gPower.timerFailed && gHost.down && gHostHeld && timer.unsafe ());
      assert ((timer.pending & event) == event && (controller.read32 (kIs) & event) == event);
      assert (gPolledOutstanding == (rung ? ufsSlot (0).bit : 0));
      if (rung) {
        assert (gRootDiagnostic.polls >= 3);
        assertOnlyProbe ();
      }
      else assertNoIo ();
    }
  }

  boot ();
  assert (hostAutoHibernateStart (5) && hostSuspend ());
  controller.probeAnswers = false;
  controller.probeFaultOnRing = 0x80;
  controller.irqOnProbe = true;
  assert (hostResume () && !panics);
  assert (resetRuns == 1 && port.scheduled == 1 && engine.recoveries == 1 && engine.recovered == 1);
  assert (ownedAtReset == ufsSlot (0).bit && ownedAtStop == ownedAtReset && !gPolledOutstanding);
  assert (!lastRung && hostRecoverRun ("stale wake recovery") && resetRuns == 1);
  assertOnlyProbe ();
}

void testWakeProbeTransientListLoss ()
{
  for (bool irq : { false, true }) for (bool rollback : { false, true }) {
    for (uint32_t event : { kExit, kEnter, kExit | kEnter }) for (uint32_t hcs : { 0x10dU, 0x10eU }) {
      boot (irq);
      assert (hostAutoHibernateStart (5));
      if (rollback) {
        gateWorks = false;
        duringGate = [] { controller.writes.clear (); };
      } else {
        assert (hostSuspend ());
        controller.writes.clear ();
      }
      controller.probeFaultBeforeRing = event;
      controller.probeHcsBeforeRing = hcs;
      controller.hceSticks = true;

      assert (!(rollback ? hostSuspend () : hostResume ()));
      assert (!controller.probeHcsBeforeRing && !controller.nextPower && controller.read32 (kHcs) == 0x10f);
      assert (gPower.state == UfsPower::Failed && !gPower.timerFailed && timer.fault == UfsFault::Link && panics == 1);
      assert (gHostHeld && !holdWakes && resetRuns == 1 && !stops && !resetNops && !nops && !ownedAtReset && !lastRung);
      assert ((timer.pending & kUfsHibern8) == event && controller.read32 (kIs) == event);
      const auto acknowledgements = controller.written (kIs);
      assert (!acknowledgements.empty () && acknowledgements.back () == kUtrcs);
      assertNoIo ();
      assertReadRefused ();
    }
  }
}

void testPollingWakeUicListLoss ()
{
  enum class ListLoss { Persistent, Transient, DuringStatusRead };
  for (uint32_t hcs : { 0x10dU, 0x10eU }) {
    for (ListLoss loss : { ListLoss::Persistent, ListLoss::Transient, ListLoss::DuringStatusRead }) {
      boot (false);
      assert (hostSuspend ());
      controller.writes.clear ();
      controller.reg[kIs / 4] = kExit;
      controller.reg[kHcs / 4] = loss == ListLoss::DuringStatusRead ? 0x10f : hcs;
      if (loss != ListLoss::Persistent) {
        // The first pending-status read follows the first DME_GET handoff's HCS sample.
        controller.isReadsUntilHcs = 2;
        controller.hcsOnIsRead = loss == ListLoss::Transient ? 0x10f : hcs;
      }

      assert (hostResume () && !panics);
      assert (!controller.hcsOnIsRead && incident == kExit && !gPower.timerFailed);
      assert (resetRuns == 1 && stops == 1 && resetNops == 1 && !nops && !lastRung);
      assert (gPower.state == UfsPower::On && gHost.ready && !gHost.down && !gHostHeld && holdWakes == 1 && !terminalFailures);
      assert (controller.written (kDoorbell).empty ());
      for (const auto &write : controller.writes) {
        if (write.offset == kHce) break;
        assert (write.offset != kUic && (write.offset != kIs || !(write.value & kExit)));
      }
    }
  }
}

void testResetSetFlagListLoss ()
{
  for (bool irq : { false, true }) for (uint32_t hcs : { 0x10dU, 0x10eU }) {
    boot (irq);
    assert (hostSuspend ());
    controller.writes.clear ();
    controller.reg[kUtrlrsr / 4] = 0;  // Force recovery of the lost request list.
    controller.transferResetSetFlag = true;
    controller.setFlagFaultStatus = kExit;
    controller.setFlagFaultHcs = hcs;
    const UfsSlot resetSlot = hostRecoverySlot ();

    assert (hostResume () && !panics);
    assert (!controller.setFlagFaultStatus && !gPower.timerFailed);
    assert (resetRuns == 1 && stops == 2 && resetNops == 2 && !nops && !lastRung);
    assert (ownedAtStop == hostPolledSlotBit (resetSlot) && !hostPolledOutstandingMask ());
    assert (engine.recoveries == unsigned (irq) && engine.recovered == unsigned (irq) && !port.scheduled);
    assert (gPower.state == UfsPower::On && gHost.ready && !gHost.down && !gHostHeld && holdWakes == 1 && !terminalFailures);
    assert ((controller.written (kDoorbell) == std::vector<uint32_t> { resetSlot.bit, resetSlot.bit }));
    assertNoHibern8Ack ();

    controller.transferResetSetFlag = false;
    controller.answerRead = true;
    uint8_t block[4096];
    assert (hostRead4k (0, 1, 1, block) == kIOReturnSuccess);
    for (uint8_t byte : block) assert (byte == 0x5a);
  }
}

void testLostContext ()
{
  for (bool interrupts : { false, true }) {
    boot (interrupts);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.reg[kUtrlba / 4] ^= 0x400;
    assert (hostResume () && gHost.ready && !gHostHeld);
    assert (!panics && resetRuns == 1 && stops == 1 && !port.scheduled && !nops);
    assert (controller.written (kDoorbell).empty () && controller.read32 (kUtrlba) == uint32_t (gHost.phys));
  }
}

void testQueueAndResetStatus ()
{
  boot (false);
  controller.reg[kAhit / 4] = kFiveMs;
  controller.reg[kIs / 4] = kEnter;
  const char *why = "";
  assert (!hostStopQueue (&why) && *why);
  assert (controller.read32 (kIs) == kEnter && controller.read32 (kUtrlrsr) == 1);
  controller.reg[kIs / 4] = 0;
  IOLockLock (&hostLock);
  assert (hostStopQueue (&why) && hostStartQueue (&why));
  IOLockUnlock (&hostLock);
  assert (!timer.active () && controller.read32 (kUtrlrsr) == 1);
  assert (controller.read32 (kUtrlba) == uint32_t (gHost.phys));

  for (uint32_t Controller::*when : { &Controller::faultAtRestart, &Controller::faultBeforeStartup, &Controller::faultAfterStartup }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    controller.*when = kEnter | kExit;
    controller.reg[kIs / 4] = kExit;
    assert (!hostRecoverFault ("automatic event", ~0U));
    assert (incident == kExit && (controller.read32 (kIs) & kEnter));
    assert (resetRuns == 1 && stops == 1 && !resetNops && engine.isDown ());
    assert (!panics && gPower.timerFailed);
    assertNoHibern8Ack ();
    assertNoIo ();
  }
}

void testResetListRebind ()
{
  enum class Rebind { Works, LivePolledSlot, BusyController, BaseDoesNotChange };
  for (Rebind result : { Rebind::Works, Rebind::LivePolledSlot, Rebind::BusyController, Rebind::BaseDoesNotChange }) {
    boot (false);
    const uint64_t resetList = gHost.phys + 1024;
    const char *why = "";
    IOLockLock (&hostLock);
    assert (hostStartQueue (&why, resetList));
    assert (controller.read32 (kUtrlba) == uint32_t (resetList));
    assert (controller.read32 (kUtrlbau) == uint32_t (resetList >> 32));
    controller.writes.clear ();
    if (result == Rebind::LivePolledSlot) gPolledOutstanding = 1;
    if (result == Rebind::BusyController) controller.reg[kDoorbell / 4] = 1;
    if (result == Rebind::BaseDoesNotChange) controller.listBaseSticks = true;
    assert (hostResetListDone (resetList, &why) == (result == Rebind::Works));
    IOLockUnlock (&hostLock);
    assert (controller.written (kDoorbell).empty ());
    if (result == Rebind::Works) {
      assert (controller.read32 (kUtrlba) == uint32_t (gHost.phys));
      assert (controller.read32 (kUtrlrsr) == 1);
      assert ((controller.written (kUtrlrsr) == std::vector<uint32_t> { 0, 1 }));
    } else {
      assert (*why && controller.read32 (kUtrlba) == uint32_t (resetList));
      if (result == Rebind::BaseDoesNotChange) {
        assert (!controller.read32 (kUtrlrsr) && gRootDiagnostic.result == kIOReturnIOError);
      } else {
        assert (controller.writes.empty () && controller.read32 (kUtrlrsr) == 1);
        assert (gPolledOutstanding == unsigned (result == Rebind::LivePolledSlot));
      }
    }
  }
}

void testTerminalCacheSyncCancel ()
{
  for (bool interrupts : { false, true }) for (bool cancelEnabled : { false, true }) {
    boot (interrupts);
    assert (hostAutoHibernateStart (5));
    writableStore = true;
    gStoreRegionBlocks = 1;
    controller.faultOnSync = kExit;
    controller.unreadableOnArm = true;

    unsigned cancels = 0;
    auto suspended = [] { assert (false); };
    auto cancel = [&] (const UfsSuspendAbort &abort) {
      assert (cancelEnabled && !hostLock.held && !irqLock.held);
      assert (gPower.state == UfsPower::Failed && gHost.down && gHostHeld);
      assert (abort.kind == UfsAbort::Sync && abort.number == 1);
      assert (abort.step == gPower.lastStep && abort.why == gPower.lastWhy);
      ++cancels;
    };
    hostPowerOff (0, cancelEnabled, suspended, cancel);
    assert (cancels == unsigned (cancelEnabled));
    assert (gPower.state == UfsPower::Failed && gPower.abortKind == UfsAbort::Sync);
    assert (!std::strcmp (gPower.lastStep, "cache sync") && !std::strcmp (gPower.lastWhy, "SYNCHRONIZE CACHE failed"));
    assert (gRootDiagnostic.opcode == 0x35 && gRootDiagnostic.result == kIOReturnIOError);
    assert (gHost.down && gHostHeld && !holdWakes && terminalFailures == 1 && !gateCalls && !panics && !lastRung);
    assert (controller.written (kDoorbell) == std::vector<uint32_t> { ufsSlot (0).bit });
    if (interrupts) assert (resetRuns == 1 && incident == kExit && gPower.timerFailed && timer.unsafe ());
    else assert (!resetRuns && (gRootDiagnostic.isSeen & kExit) && (timer.pending & kExit));

    hostPowerOff (0, cancelEnabled, suspended, cancel);
    assert (cancels == unsigned (cancelEnabled));
    assert (gPower.suspends == 1 && gPower.aborts == 1 && gPower.abortKind == UfsAbort::Sync);
    assert (!hostResume () && hostFaultTest () == EIO && gHostHeld && !holdWakes);
    assert (controller.written (kDoorbell) == std::vector<uint32_t> { ufsSlot (0).bit });
  }
}

void testExclusivePowerHolds ()
{
  boot ();
  gPower.txBefore = 5;
  unsigned injectedCancels = 0;
  hostPowerOff (1, true, [] { assert (false); }, [&] (const UfsSuspendAbort &injected) {
    assert (!hostLock.held && !irqLock.held && injected.kind == UfsAbort::InFlight && injected.number == 1);
    assert (!std::strcmp (injected.step, "test") && !std::strcmp (injected.why, "native-ufs-suspend-abort-test"));
    ++injectedCancels;
  });
  assert (injectedCancels == 1);
  assert (gPower.txBefore == 5 && !gHostHeld && !holdWakes && controller.writes.empty ());

  // Sleep wins the lock after the sysctl entered, before it can claim the queue.
  beforeHostLock = [] {
    assert (hostSuspend () && !controller.clocksUp);
    controller.writes.clear ();
  };
  assert (hostFaultTest () == EIO && !beforeHostLock);
  assert (gPower.holdOwner == UfsHoldOwner::Sleep && gHostHeld && !holdWakes && !resetRuns);
  unsigned slot = UINT32_MAX;
  assert (hostSlotTryTakeBatch (1, &slot) == -1 && slot == UINT32_MAX && controller.writes.empty ());

  for (bool interrupts : { false, true }) {
    boot (interrupts);
    UfsSlot admitted;
    assert (hostSlotTake (&admitted));
    duringDrainWait = [&] {
      assert (gHostHeld && gPower.holdOwner == UfsHoldOwner::Sleep);
      assert (hostFaultTest () == (interrupts ? EBUSY : EIO));
      assert (gHostHeld && !holdWakes && !resetRuns && controller.writes.empty ());
      hostSlotGive (admitted);
    };
    assert (hostSuspend () && !duringDrainWait && !controller.clocksUp);
    const size_t writes = controller.writes.size ();
    assert (hostFaultTest () == EIO && gHostHeld && gPower.holdOwner == UfsHoldOwner::Sleep);
    assert (!holdWakes && !resetRuns && !nops && gateCalls == 1 && controller.writes.size () == writes);
    assert (controller.written (kDoorbell).empty ());
  }

  for (bool drain : { false, true }) {
    boot ();
    UfsSlot admitted;
    assert (hostSlotTake (&admitted));
    duringDrainWait = [&] {
      UfsSuspendAbort abort;
      assert (!hostSuspend (&abort) && abort.kind == UfsAbort::InFlight);
      assert (!std::strcmp (abort.step, "queue hold"));
      assert (hostFaultTest () == EBUSY && gHostHeld && gPower.holdOwner == UfsHoldOwner::FaultTest);
      assert (!holdWakes && !resetRuns && !gateCalls && controller.writes.empty ());
      if (drain) hostSlotGive (admitted);
    };
    assert (hostFaultTest () == (drain ? 0 : EBUSY) && !duringDrainWait);
    assert (!gHostHeld && gPower.holdOwner == UfsHoldOwner::None && holdWakes == 1);
    assert (resetRuns == unsigned (drain) && !gateCalls && !panics && controller.clocksUp);
    assert (controller.written (kDoorbell).empty ());
    if (!drain) hostSlotGive (admitted);
  }

  boot ();
  UfsSlot admitted;
  assert (hostSlotTake (&admitted));
  duringDrainWait = [] {
    assert (gHostHeld && gPower.holdOwner == UfsHoldOwner::FaultTest);
    IOLockLock (&hostLock);
    hostFailLocked ();
    IOLockUnlock (&hostLock);
  };
  assert (hostFaultTest () == EIO && !duringDrainWait);
  assert (gHostHeld && gPower.holdOwner == UfsHoldOwner::None && !holdWakes);
  assert (gHost.down && terminalFailures == 1 && !resetRuns && controller.writes.empty ());
  hostSlotGive (admitted);
}

struct Completion {
  unsigned calls = 0;
  int status = kUfsAsyncOk;
  bool live = false;
};

void recordCompletion (void *context, int status, uint32_t, bool live)
{
  assert (!hostLock.held && !irqLock.held);
  assert (status == kUfsAsyncOk ? gHost.ready && !gHost.down : gHost.down);
  auto &completion = *static_cast<Completion *> (context);
  ++completion.calls;
  completion.status = status;
  completion.live = live;
}

void testFailedStopUecdl ()
{
  constexpr uint32_t status = kExit | ufs_reset::kIsUe, paInit = kUecdlValid | kPaInitError;
  for (bool waking : { false, true }) for (bool debug : { false, true }) {
    for (uint32_t before : { 0U, kUecdlValid | 1, kPaInitError, UINT32_MAX }) {
      for (uint32_t late : { paInit, 0U, kPaInitError, kUecdlValid | 1 }) {
        boot ();
        assert (hostAutoHibernateStart (5));
        Completion completion;
        if (waking) assert (hostSuspend ());
        else assert (engine.submit (0, 2, ticks + 5000, recordCompletion, &completion));
        controller.writes.clear ();
        controller.reg[kIs / 4] = status;
        controller.reg[kUecdl / 4] = before;
        controller.hceSticks = true;
        controller.uecdlOnFailedStop = late;
        gRootDiagnosticEnabled = debug;
        if (waking) assert (!hostResume ());
        else {
          assert (!engine.handleInterrupt () && !hostRecoverRun ("late UE on failed stop"));
          assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && completion.live);
          assert (engine.outstandingMask () == 4 && controller.read32 (kDoorbell) == 4);
        }
        // Separate invalid samples cannot be combined to manufacture PA_INIT.
        const bool physical = late == paInit;
        const uint32_t selected = physical ? late : before;
        assert (uecdlAtReset == selected && gRootDiagnostic.uic[1] == selected);
        // Wake checks at the failed stop and, for a provisional timer fault, at the final handoff.
        assert (controller.uecdlReads == (waking ? 3U + unsigned (!physical) : 2U));
        assert (timer.paInit () == physical && gPower.timerFailed != physical && panics == unsigned (waking && physical));
        assert (resetRuns == 1 && !stops && !resetNops && !lastRung && !engine.recovered);
        assert (gHost.down && gHostHeld && engine.isDown () && controller.read32 (kIs) == status);
        assertNoHibern8Ack ();
        assertNoIo ();
      }
    }
  }
}

void testBusyRearmAfterUnexpectedHibern8 ()
{
  uint8_t data[4096] = {};
  struct ArmFault { uint32_t power, status, wrongTimer, afterClear = 0; };
  for (const auto fault : { ArmFault { kPwrBusy, 0, 0 }, ArmFault { kPwrFatalError, 0, 0 },
                            ArmFault { kPwrBusy, kExit, 0 }, ArmFault { kPwrError, kExit, 0 },
                            ArmFault { kPwrFatalError, kEnter, 0 }, ArmFault { kPwrError, 0, k150Ms },
                            ArmFault { kPwrFatalError, 0, k150Ms }, ArmFault { kPwrBusy, 0, k150Ms, kPwrError } }) {
    const bool timerOnly = fault.power == kPwrBusy && !fault.afterClear;
    for (bool waking : { true, false }) {
      boot ();
      assert (hostAutoHibernateStart (5));
      Completion completion;
      if (waking) {
        assert (hostSuspend () && !controller.clocksUp && !timer.active ());
      } else {
        assert (engine.submit (0, 2, ticks + 5000, recordCompletion, &completion));
      }
      controller.writes.clear ();
      controller.reg[kIs / 4] = kExit;
      controller.powerOnArm = fault.power;
      controller.powerAfterHcsRead = fault.afterClear;
      controller.faultOnArm = fault.status;
      controller.wrongTimer = fault.wrongTimer;
      if (waking) {
        assert (!hostResume () && gPower.state == UfsPower::Failed && !gPower.resumes);
      } else {
        assert (!engine.handleInterrupt () && port.scheduled == 1 && !completion.calls);
        assert (!hostRecoverRun ("automatic event") && !engine.drainCompletions ());
        assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && !completion.live);
      }
      assert (incident == kExit && resetRuns == 1 && stops == 1 && resetNops == 1 && !nops);
      assert (timer.observed == (fault.wrongTimer ? fault.wrongTimer : kFiveMs) && timer.unsafe ());
      assert ((controller.read32 (kHcs) & 0x700) == (fault.afterClear ? fault.afterClear : fault.power));
      assert (timer.pending == fault.status && controller.read32 (kIs) == fault.status);
      assert (panics == unsigned (waking && !timerOnly) && gPower.timerFailed == timerOnly);
      assert (timer.fault == (timerOnly ? UfsFault::Timer : UfsFault::Link));
      assert (gHost.down && !gHost.ready && gHostHeld && !holdWakes && engine.isDown ());
      assert (engine.recoveries == 1 && !engine.recovered && !engine.requeued && !lastRung);
      assert (hostFaultTest () == EIO && hostRead4k (0, 1, 1, data) == kIOReturnNotReady);
      assert (!hostRecoverRun ("stale recovery"));
      assert (resetRuns == 1 && controller.written (kDoorbell).empty () && !controller.read32 (kIe));
      assertNoHibern8Ack ();
    }
  }
}

void testPollingBusyWakeArm ()
{
  uint8_t data[4096] = {};
  for (bool beforeArm : { true, false }) {
    boot (false);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    if (beforeArm) controller.powerAfterProbe = kPwrBusy;
    else controller.powerOnArm = kPwrBusy;
    controller.powerAfterHcsRead = kPwrLocal; // Only one HCS sample is busy.
    assert (!hostResume () && gPower.state == UfsPower::Failed && !gPower.resumes);
    assert (!panics && !resetRuns && !resetNops && !lastRung && !holdWakes);
    assert (gHost.down && !gHost.ready && gHostHeld && gPower.timerFailed);
    assert (timer.fault == UfsFault::Timer && timer.observed == (beforeArm ? 0 : kFiveMs) && !timer.pending);
    assert (controller.read32 (kIs) == kUtrcs && (controller.read32 (kHcs) & 0x700) == kPwrLocal);
    assert (hostFaultTest () == EIO && hostRead4k (0, 1, 1, data) == kIOReturnNotReady);
    assertOnlyProbe ();
  }

  struct PowerSamples { uint32_t before, after, status; };
  for (const auto &samples : { PowerSamples { kPwrBusy, kPwrError, 0 }, PowerSamples { kPwrError, kPwrBusy, 0 },
                               PowerSamples { kPwrBusy, kPwrLocal, 0x80 } }) {
    boot (false);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    controller.powerAfterProbe = samples.before;
    controller.powerAfterHcsRead = samples.after;
    controller.eventAtArmCheck = samples.status;
    assert (hostResume () && gHost.ready && !gHost.down && !gHostHeld);
    assert (!panics && !gPower.timerFailed && resetRuns == 1 && gPower.resets == 1);
    assert (stops == 1 && resetNops == 1 && incident == (kUtrcs | samples.status) && timer.active () == kFiveMs);
    assertOnlyProbe ();
  }
}

void testFailedStopAdmission ()
{
  boot ();
  hostAutoHibernateStart (0);
  assert (!timer.active () && controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus));
  IOLockLock (&hostLock);
  assert (hostSetAhit (kFiveMs));
  IOLockUnlock (&hostLock);
  assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus | kEnter | kExit));
  uint8_t data[4096] = {};
  unsigned calls = 0;
  auto complete = [] (void *context, int ok, bool live) {
    assert (!hostLock.held && !irqLock.held && gHost.down && !ok && live);
    assert (terminalFailures == 1 && slotWakes.size () == 2 && !gSlotWaitHead && !gSlotWaitTail);
    ++*static_cast<unsigned *> (context);
  };
  assert (hostStoreSubmitAsync (false, false, 1, 1, data, complete, &calls) == kIOReturnSuccess);
  UfsSlot spare, other, blocked;
  assert (hostSlotTake (&spare) && hostSlotTake (&other) && !gSlotPool.freeMask);

  // Exhaust the pool, queue two stack waiters, then start a sleep hold.
  // A failed HCE stop leaves the submitted slot unable to wake anyone.
  std::vector<const void *> fifo;
  duringSlotWait = [&] (const void *event) {
    if (event != &gHostHeld) {
      assert (!gHostHeld && fifo.size () < 2);
      fifo.push_back (event);
      if (fifo.size () == 2) {
        IOLockLock (&hostLock);
        gHostHeld = true;
        IOLockUnlock (&hostLock);
      }
      UfsSlot next;
      assert (!hostSlotTake (&next));
      return;
    }
    assert (fifo.size () == 2 && fifo[0] == gSlotWaitHead && fifo[1] == gSlotWaitTail);
    controller.hceSticks = true;
    controller.reg[kIs / 4] = kExit;
    assert (!engine.handleInterrupt () && port.scheduled == 1);
    assert (!hostRecoverRun ("stop failed with waiters") && !stops && calls == 1);
    assert (slotWakes == fifo && gHostHeld && !gHost.ready && engine.isDown () && gPower.timerFailed);
    hostSlotGive (spare);
    hostSlotGive (other);
    UfsSlot late;
    unsigned batch;
    assert (!hostSlotTake (&late) && !hostSlotTryTakeBatch (1, &batch));
  };
  assert (!hostSlotTake (&blocked));
  duringSlotWait = nullptr;
  slotWakes.clear ();
  assert (!hostSuspend ());
  hostResume ();
  assert (!panics && !lastRung && gHostHeld && gHost.down && !controller.read32 (kIe));
  assert (gSlotPool.waits == 2 && gHoldWaits == 1 && !gSlotWaitHead && !gSlotWaitTail);
  assert (gSlotPool.busy == 1 && !(gSlotPool.freeMask & 1) && engine.outstandingMask () == 1);
  assert (controller.written (kDoorbell) == std::vector<uint32_t> { 1 } && !engine.drainCompletions () && calls == 1);
}

void testRecoveryTimer ()
{
  // A responsive link and an HCE stop cannot override a failed timer proof.
  boot ();
  assert (engine.startRecovery ());
  IOLockLock (&hostLock);
  assert (!hostFinishRecovery (engine, true, true, true, true, &lastRung, [] { IOLockUnlock (&hostLock); }));
  assert (!engine.recovered && engine.isDown () && gPower.timerFailed && !panics && !lastRung);
  assertNoIo ();

  struct LateFault { uint32_t status, power; bool timerOnly; };
  for (const auto late : { LateFault { kExit, 0, true }, LateFault { 0x80, 0, false }, LateFault { 0x80 | kEnter, 0, false },
                           LateFault { 0, kPwrError, false },
                           LateFault { 0, kPwrFatalError, false }, LateFault { kExit, kPwrError, false } }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    Completion completion;
    assert (engine.submit (0, 2, ticks + 5000, recordCompletion, &completion));
    controller.reg[kIs / 4] = kEnter;
    controller.faultBeforeReplay = late.status;
    controller.powerBeforeReplay = late.power;
    assert (!engine.handleInterrupt () && !hostRecoverRun ("pre-ring fault"));
    assert (gPower.timerFailed == late.timerOnly && timer.pending == late.status && !panics);
    assert (timer.fault == (late.timerOnly ? UfsFault::Timer : UfsFault::Link));
    assert (gHost.down && gHostHeld && engine.isDown () && !engine.recovered && !lastRung && stops == 1);
    assert (controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
    assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && !completion.live);
  }

  for (TimerFailure fault : { TimerFailure::CleanClear, TimerFailure::StickyClear, TimerFailure::NoReadback }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    Completion completion;
    assert (engine.submit (0, 2, mach_absolute_time () + 5000, recordCompletion, &completion));
    controller.reg[kIs / 4] = kEnter;
    assert (!engine.handleInterrupt () && port.scheduled == 1 && !completion.calls);
    injectRearmFailure (fault);
    const bool safe = fault == TimerFailure::CleanClear;
    assert (hostRecoverRun ("automatic event") == safe);
    assert (!panics && resetRuns == 1 && stops == 1 && engine.recoveries == 1);
    assert (hostRecoverRun ("duplicate worker") == safe);
    assert (resetRuns == 1 && port.scheduled == 1);
    if (safe) {
      assert (gHost.ready && !timer.active () && engine.recovered == 1 && lastRung == 1 && !completion.calls);
      assert ((controller.written (kDoorbell) == std::vector<uint32_t> { 4, 4 }));
      assert (controller.read32 (kIe) == (kUtrcs | kUfsFatalStatus));
      port.ocs = 0;
      controller.reg[kDoorbell / 4] = 0;
      controller.reg[kIs / 4] = kUtrcs;
      assert (engine.handleInterrupt () == 1 && engine.drainCompletions () == 1 && !engine.drainCompletions ());
      assert (completion.calls == 1 && completion.status == kUfsAsyncOk && !completion.live);
    } else {
      assert (gHost.down && timer.unsafe () && !engine.recovered && !lastRung);
      assert (controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
      assert (!engine.drainCompletions ());
      assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && !completion.live);
      assert (!engine.submit (1, 1, ticks + 5000, recordCompletion, &completion));
      assert (controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
    }
  }

  struct StopFault { uint32_t initialFatal, lateFatal; };
  for (const auto fault : { StopFault { 0, 0 }, StopFault { 0x80, 0 }, StopFault { 0, 0x80 } }) {
    boot ();
    assert (hostAutoHibernateStart (5));
    Completion completion;
    assert (engine.submit (0, 2, mach_absolute_time () + 5000, recordCompletion, &completion));
    controller.reg[kIs / 4] = kExit | fault.initialFatal;
    controller.hceSticks = true;
    controller.faultOnClear = fault.lateFatal;
    assert (!engine.handleInterrupt () && !hostRecoverRun ("stop failed"));
    assert (gPower.timerFailed == !(fault.initialFatal || fault.lateFatal));
    assert (gHost.down && engine.isDown () && !stops && !lastRung && !panics);
    assert (controller.read32 (kDoorbell) == 4 && engine.outstandingMask () == 4);
    assert (controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
    assert (controller.written (kHce) == std::vector<uint32_t> (ufs_reset::kHostResets, 0));
    assert (!engine.drainCompletions ());
    assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && completion.live);
  }
}

// A GPT read can fail before the doorbell or with its DMA still outstanding.
// Only a confirmed data-link fault restores the physical diagnostic policy.
void testPollingStartupUe ()
{
  constexpr uint32_t paInit = kUecdlValid | kPaInitError;
  for (bool rung : { false, true }) {
    for (uint32_t event : { kExit, kEnter, kExit | kEnter }) {
      for (uint32_t code : { paInit, kUecdlValid | 1, kPaInitError, UINT32_MAX, 0U }) {
        boot (false);
        assert (hostAutoHibernateStart (5));
        const uint32_t status = event | ufs_reset::kIsUe;
        controller.reg[kUecdl / 4] = code;
        if (rung) controller.faultOnSync = status;
        else controller.reg[kIs / 4] = status;
        uint8_t block[4096];
        assert (hostRead4k (0, 1, 1, block) == (rung ? kIOReturnIOError : kIOReturnNotReady));
        assert (gHost.down && gHostHeld && !gHost.ready && !resetRuns && !stops);
        assert (controller.read32 (kIs) == status && gRootDiagnostic.isSeen == status);
        assert (controller.uecdlReads == 1 && gRootDiagnostic.uic[1] == code && timer.uecdl () == code);
        assert ((timer.pending & status) == status && timer.paInit () == (code == paInit));
        assert (hostRead4k (0, 1, 1, block) == kIOReturnNotReady);
        assert (controller.written (kDoorbell).size () == unsigned (rung));
        assert (hostPolledOutstandingMask () == (rung ? ufsSlot (0).bit : 0) && gSlotPool.busy == unsigned (rung));
        checkStartupFailure ("GPT header read", code != paInit);
      }
    }
  }
}

void testFirmwareTimerDisarm ()
{
  // Firmware left AHIT running. A power error can appear on the first
  // disarm sample or only when checking the bounded clear.
  enum class Clear { Zero, Stuck, LatePower };
  for (Clear clear : { Clear::Zero, Clear::Stuck, Clear::LatePower }) {
    for (uint32_t power : { kPwrBusy, kPwrError, kPwrFatalError }) {
      for (uint32_t event : { 0U, kExit }) {
        boot (false);
        const char *why = "";
        controller.reg[kAhit / 4] = kFiveMs;
        IOLockLock (&hostLock);
        assert (hostStopQueue (&why));
        controller.writes.clear ();
        const bool stuck = clear != Clear::Zero;
        controller.clearSticks = stuck;
        controller.reg[kHcs / 4] = 0x0f | (clear == Clear::LatePower ? kPwrBusy : power);
        controller.nextPower = clear == Clear::LatePower ? power : kPwrLocal;
        controller.faultOnClear = event;
        assert (!hostStartQueue (&why));
        IOLockUnlock (&hostLock);
        assert (!std::strcmp (why, "auto hibernation disable") && !resetRuns);
        assert (timer.unsafe () && timer.before == kFiveMs && timer.observed == (stuck ? kFiveMs : 0U));
        assert (timer.cleared == (stuck ? kFiveMs : 0U) && timer.pending == event && controller.read32 (kIs) == event);
        assert (controller.written (kAhit) == std::vector<uint32_t> (stuck ? 2 : 1, 0));
        assert (controller.written (kUic).empty () && controller.written (kDoorbell).empty ());
        assertNoHibern8Ack ();
        assert (timer.fault == (power == kPwrBusy ? UfsFault::Timer : UfsFault::Link));
        checkStartupFailure (why, power == kPwrBusy);
      }
    }
  }
}

void testEarlyPowerStatus ()
{
  for (uint32_t power : { kPwrLocal, kPwrBusy, kPwrError, kPwrFatalError }) {
    const bool physical = power == kPwrError || power == kPwrFatalError;
    for (uint32_t event : { kExit, kEnter, kExit | kEnter }) {
      // The first takeover check precedes both timer disarm and SMMU setup.
      for (uint32_t firmware : { 0U, kFiveMs }) {
        boot (false);
        controller.reg[kAhit / 4] = firmware;
        controller.reg[kHcs / 4] = 0x0f | power;
        controller.nextPower = kPwrLocal;
        controller.reg[kIs / 4] = event;
        const char *why = "";
        const bool stopped = hostStopQueue (&why);
        assert (stopped == (!firmware && !physical));
        assert (controller.read32 (kAhit) == firmware && controller.read32 (kIs) == event);
        assert (controller.read32 (kUtrlrsr) == unsigned (!stopped) && !resetRuns);
        if (!stopped) {
          assert (!std::strcmp (why, "firmware controller error") && controller.writes.empty ());
          assert (timer.pending == event && (timer.fault == UfsFault::Link) == physical);
          checkStartupFailure (why, !physical);
        }
      }

      // Before UICCMD there is no manual command to own the power error.
      boot (false);
      controller.reg[kIs / 4] = event;
      controller.reg[kHcs / 4] = 0x0f | power;
      assert (!manual (0x18) && controller.written (kUic).empty ());
      assert (timer.pending == event && timer.fault == (physical ? UfsFault::Link : UfsFault::Timer));
      assertNoHibern8Ack ();

      for (bool stuck : { false, true }) {
        boot (false);
        assert (hostAutoHibernateStart (5) && hostSuspend ());
        controller.writes.clear ();
        controller.reg[kIs / 4] = event;
        controller.reg[kHcs / 4] = 0x0f | power;
        controller.hceSticks = stuck;
        const bool restored = physical && !stuck;
        assert (hostResume () == restored && resetRuns == unsigned (physical));
        assert (gPower.timerFailed == !physical && panics == unsigned (physical && stuck));
        assert (gHost.ready == restored && gHostHeld != restored && !nops && !lastRung);
        assert (stops == unsigned (restored) && resetNops == stops && controller.written (kDoorbell).empty ());
        if (!restored) assert (controller.written (kUic).empty () && controller.read32 (kIs) == event);
      }

      // An unsuccessful HCE stop keeps DMA live regardless of the cause.
      boot ();
      assert (hostAutoHibernateStart (5));
      Completion completion;
      assert (engine.submit (0, 2, ticks + 5000, recordCompletion, &completion));
      controller.reg[kIs / 4] = event;
      controller.reg[kHcs / 4] = 0x0f | power;
      controller.hceSticks = true;
      assert (!engine.handleInterrupt () && !hostRecoverRun ("power status at first reset"));
      assert (gPower.timerFailed == !physical && resetRuns == 1 && !stops && !panics);
      assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && completion.live);
      assert (engine.outstandingMask () == 4 && controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
      assert (controller.read32 (kIs) == event && !lastRung && !engine.drainCompletions ());
    }
  }

  // After issue, a nonmatching UH bit cannot identify a failed manual exit.
  for (uint32_t power : { kPwrError, kPwrFatalError }) {
    boot ();
    controller.reply = { 0x18, kEnter, 0, power };
    assert (!manual (0x18) && timer.fault == UfsFault::Timer && timer.ambiguousManual);
    const char *why = "";
    IOLockLock (&hostLock);
    assert (hostUicPending (&why) && timer.fault == UfsFault::Timer && timer.ambiguousManual);
    IOLockUnlock (&hostLock);
    assert (controller.written (kUic) == std::vector<uint32_t> { 0x18 });
    controller.hceSticks = true;
    assert (!hostRecoverFault ("ambiguous manual exit", ~0U) && gPower.timerFailed);
    assert (resetRuns == 1 && !stops && !panics && controller.read32 (kIs) == kEnter);
  }
}

void testWakeFaultHandoff ()
{
  // The first HCS was BUSY. The next sample belongs to the failed wake,
  // and its physical evidence must survive a return to LOCAL before reset.
  for (bool irq : { false, true }) for (bool stuck : { false, true }) {
    for (uint32_t late : { kPwrLocal, kPwrBusy, kPwrError, kPwrFatalError }) {
      boot (irq);
      assert (hostAutoHibernateStart (5) && hostSuspend ());
      controller.writes.clear ();
      controller.powerOnArm = kPwrBusy;
      controller.powerAfterHcsRead = late;
      controller.afterWakeSample = kPwrLocal;
      controller.hceSticks = stuck;
      const bool physical = late == kPwrError || late == kPwrFatalError;
      const bool attempt = irq || physical;
      const bool restored = attempt && !stuck;
      assert (hostResume () == restored && resetRuns == unsigned (attempt));
      assert (panics == unsigned (physical && stuck) && gPower.timerFailed == (!restored && !physical));
      assert (gHost.ready == restored && gHostHeld != restored && stops == unsigned (restored));
      assert (resetNops == stops && !lastRung && !hostPolledOutstandingMask ());
      assertOnlyProbe ();
    }
  }

  // A later UPMCRS value alone cannot make a wrong or double UH bit
  // identify the manual command. An independent PA_INIT or fatal IS can.
  constexpr uint32_t ue = ufs_reset::kIsUe, generic = kUecdlValid | 1, paInit = kUecdlValid | kPaInitError;
  for (bool irq : { false, true }) for (bool issued : { false, true }) {
    for (uint32_t laterCode : { 0U, generic, paInit }) {
      boot (irq);
      assert (hostAutoHibernateStart (5) && hostSuspend ());
      controller.writes.clear ();
      controller.hceSticks = true;
      controller.nextUecdl = laterCode;
      if (issued) {
        controller.reply = { 0x18, kEnter | ue, 0, kPwrError, 0, generic };
        controller.interruptDuringUic = [] { controller.nextPower = kPwrFatalError; };
      } else {
        controller.reg[kUecdl / 4] = generic;
        controller.faultOnArm = ue;
        controller.powerOnArm = kPwrBusy;
        controller.powerAfterHcsRead = kPwrLocal;
      }
      const bool physical = laterCode == paInit;
      assert (!hostResume () && panics == unsigned (physical) && gPower.timerFailed == !physical);
      assert (resetRuns == unsigned (irq || physical) && !stops && !lastRung && !resetNops);
      assert (gRootDiagnostic.uic[1] == (physical ? paInit : generic));
      assert (controller.uecdlReads == 2U + unsigned (irq && !physical) + unsigned (!physical));
      assert (controller.read32 (kIs) & ue);
      // Only the arm fault comes after a successful manual exit and wake NOP.
      if (issued) {
        assert (controller.written (kIs) == std::vector<uint32_t> { kUccs });
        assertNoIo ();
      } else {
        const std::vector<uint32_t> expected { kUccs, kUccs | kExit, kUccs, kUtrcs };
        assert (controller.written (kIs) == expected);
        assertOnlyProbe ();
      }
    }
  }

  for (uint32_t first : { kPwrLocal, kPwrBusy, kPwrError, kPwrFatalError }) {
    for (uint32_t flag : { 0U, 0x80U }) {
      boot ();
      controller.reply = { 0x17, kEnter | kExit, 0, first };
      assert (!manual (0x17) && timer.fault == UfsFault::Timer);
      controller.reg[kHcs / 4] = 0x0f | (first == kPwrError ? kPwrFatalError : kPwrError);
      controller.reg[kIs / 4] |= flag;
      controller.hceSticks = true;
      assert (!hostRecoverFault ("ambiguous manual completion", ~0U) && gPower.timerFailed == !flag);
      assert (!stops && !panics && resetRuns == 1);
    }
  }

  boot ();
  controller.reply = { 0x18, kEnter, 0, kPwrError };
  assert (!manual (0x18));
  controller.reply = {};
  assert (hostRecoverFault ("retire ambiguous completion", ~0U) && stops == 1);
  assert (hostAutoHibernateStart (5));
  controller.reg[kIs / 4] = kExit;
  controller.reg[kHcs / 4] = 0x0f | kPwrError;
  controller.hceSticks = true;
  assert (!hostRecoverFault ("independent power error", ~0U) && !gPower.timerFailed && resetRuns == 2);
}

void testUnissuedWakeBusyHibern8Event ()
{
  enum class Arrival { Refusal, Handoff, ResetEntry, FailedStop, FinalStop };
  for (bool irq : { false, true }) {
    for (Arrival arrival : { Arrival::Refusal, Arrival::Handoff, Arrival::ResetEntry, Arrival::FailedStop, Arrival::FinalStop }) {
      for (uint32_t event : { kExit, kEnter, kExit | kEnter }) for (unsigned preceding : { 0U, 1U }) {
        boot (irq);
        assert (hostAutoHibernateStart (5) && hostSuspend ());
        controller.writes.clear ();
        controller.hceSticks = true;
        controller.argsBeforeFault = preceding;  // DME_GET, then DME_HIBERNATE_EXIT.
        controller.powerBeforeUic = kPwrBusy;
        if (arrival == Arrival::Refusal) controller.faultBeforeUic = event;
        if (arrival == Arrival::Handoff || arrival == Arrival::ResetEntry) {
          controller.faultAfterRefusal = event;
          controller.statusReadsAfterArg3 = arrival == Arrival::Handoff ? 2 : 3;
        }
        if (arrival == Arrival::FailedStop) controller.isOnFailedStop = event;
        if (arrival == Arrival::FinalStop) controller.isAfterLastStopLog = event;

        assert (!hostResume ());
        assert (gPower.state == UfsPower::Failed && gPower.timerFailed && !panics && !holdWakes && gHostHeld);
        assertNoIo ();
        assertReadRefused ();
        const bool duringWake = arrival == Arrival::Refusal || arrival == Arrival::Handoff;
        const bool attempted = irq || !duringWake;
        assert (resetRuns == unsigned (attempted) && !stops && !resetNops && !nops && !lastRung);
        assert (controller.written (kHce) == std::vector<uint32_t> (attempted ? ufs_reset::kHostResets : 0, 0));
        assert (controller.read32 (kHce) == 1 && controller.read32 (kHcs) == (kPwrLocal | 0x0f));
        assert (controller.read32 (kIs) == event && (timer.pending & (kExit | kEnter)) == event);
        assert ((incident & (kExit | kEnter)) == (attempted && (duringWake || arrival == Arrival::ResetEntry) ? event : 0));
        assert (controller.written (kUic) == std::vector<uint32_t> (preceding, 0x01));
        assertNoHibern8Ack ();
      }
    }

    for (uint32_t power : { kPwrBusy, kPwrError, kPwrFatalError }) {
      boot (irq);
      assert (hostAutoHibernateStart (5) && hostSuspend ());
      controller.writes.clear ();
      controller.hceSticks = true;
      controller.argsBeforeFault = 1;
      controller.powerBeforeUic = power;
      // A later UH cannot override already sampled physical evidence.
      const uint32_t event = power == kPwrBusy ? 0 : kExit;
      controller.isAfterLastStopLog = event;
      assert (!hostResume () && !gPower.timerFailed && panics == 1);
      assert (gHostHeld && !holdWakes && resetRuns == 1 && !stops && controller.read32 (kIs) == event);
      assert (controller.written (kUic) == std::vector<uint32_t> { 0x01 });
      assertNoHibern8Ack ();
      assertNoIo ();
      assertReadRefused ();
    }

    boot (irq);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    controller.hceSticks = true;
    controller.reply = { 0x18, kUccs };  // Issued exit times out awaiting UHXS.
    controller.isOnFailedStop = kExit;
    assert (!hostResume () && !gPower.timerFailed && panics == 1);
    assert (resetRuns == 1 && !stops && !holdWakes && gHostHeld && incident == kUccs);
    assert ((controller.written (kUic) == std::vector<uint32_t> { 0x01, 0x18 }));
    assert (controller.read32 (kIs) == (kUccs | kExit));
    assertNoHibern8Ack ();
    assertNoIo ();
    assertReadRefused ();
  }
}

void testUnissuedPeerRefusalAfterReset ()
{
  auto check = [] (bool irq, uint32_t power, uint32_t event, bool late) {
    boot (irq);
    assert (hostAutoHibernateStart (5) && hostSuspend ());
    controller.writes.clear ();
    controller.reg[kUtrlba / 4] ^= 0x1000;
    injectRearmFailure (TimerFailure::CleanClear);
    controller.argsBeforeFault = 2;  // Skip DME_LINKSTARTUP and the peer query during list setup.
    controller.powerBeforeUic = power;
    if (late) {
      controller.faultAfterRefusal = event;
      controller.statusReadsAfterArg3 = 2;
    } else controller.faultBeforeUic = event;

    const bool timerFault = power == kPwrBusy && event;
    assert (!hostResume ());
    assert (gPower.state == UfsPower::Failed && gPower.timerFailed == timerFault && panics == unsigned (!timerFault));
    assert (gHostHeld && !holdWakes && resetRuns == 1 && stops == 1 && resetNops == 1 && !nops && !lastRung);
    assert ((controller.written (kUic) == std::vector<uint32_t> { 0x16, 0x03 }));
    assert (timer.observed == k150Ms && !timer.cleared && !controller.read32 (kAhit));
    assert (!controller.pendingUic && controller.read32 (kIs) == event);
    assert ((timer.pending & kUfsHibern8) == event);
    if (timerFault) assert (timer.fault == UfsFault::Timer);
    if (power != kPwrBusy) assert (timer.fault == UfsFault::Link);
    assertNoHibern8Ack ();
    assertNoIo ();
    assertReadRefused ();
  };

  for (bool irq : { false, true }) {
    check (irq, kPwrBusy, 0, false);
    for (bool late : { false, true }) {
      for (uint32_t event : { kExit, kEnter, kExit | kEnter }) check (irq, kPwrBusy, event, late);
      for (uint32_t power : { kPwrError, kPwrFatalError }) check (irq, power, kExit, late);
    }
  }
}

void testBusyAtFinalWakeDecision ()
{
  enum class Path { Wake, RestartedWake, Rollback };
  enum class Arrival { Handoff, Hcs, Doorbell };
  // IS changes after recovery has closed admission but before the sleep owner decides whether to panic.
  auto check = [] (bool irq, Path path, uint32_t event, bool timerOnly, uint32_t hcs = 0x10f,
                   uint32_t dl = 0, bool issued = false, Arrival arrival = Arrival::Handoff) {
    const bool restarted = path == Path::RestartedWake, rollback = path == Path::Rollback;
    boot (irq);
    assert (hostAutoHibernateStart (5));
    if (!rollback) assert (hostSuspend ());
    controller.writes.clear ();
    if (restarted) {
      controller.reg[kUtrlba / 4] ^= 0x1000;
      injectRearmFailure (TimerFailure::CleanClear);
      controller.argsBeforeFault = 2;  // Final DME_PEER_GET after restart.
    } else controller.hceSticks = true;
    if (rollback) {
      gateWorks = false;
      duringGate = [] {
        controller.writes.clear ();
        controller.powerBeforeUic = kPwrBusy;
      };
    }
    if (issued) controller.reply = { 0x18, kUccs };
    else if (!rollback) controller.powerBeforeUic = kPwrBusy;

    unsigned injections = 0;
    controller.afterFailedRecovery = [&] {
      assert (!hostLock.held && gHostHeld && gHost.down && !gHost.ready && !holdWakes);
      assert ((timer.fault == UfsFault::Busy) == !issued);
      assert (controller.read32 (kHcs) == (kPwrLocal | 0x0f) && !(controller.read32 (kIs) & kUfsHibern8));
      if (arrival == Arrival::Hcs) controller.isOnHcsRead = event;
      else if (arrival == Arrival::Doorbell) controller.isOnDoorbellRead = event;
      else controller.reg[kIs / 4] |= event;
      controller.reg[kHcs / 4] = hcs;
      controller.reg[kUecdl / 4] = dl;
      ++injections;
    };
    assert (!(rollback ? hostSuspend () : hostResume ()) && injections == 1 && !beforeHostLock);
    assert (gPower.state == UfsPower::Failed && gPower.timerFailed == timerOnly && panics == unsigned (!timerOnly));
    assert (gHostHeld && !holdWakes && resetRuns == 1 && stops == unsigned (restarted) && !lastRung);
    assert (!controller.isOnHcsRead && !controller.isOnDoorbellRead);
    assert (controller.read32 (kIs) == (event | (issued ? kUccs : 0)));
    if (timerOnly) assert (timer.fault == UfsFault::Timer && (timer.pending & kUfsHibern8) == (event & kUfsHibern8));
    if (dl) assert (timer.uecdl () == dl);
    assertNoHibern8Ack ();
    assertNoIo ();
    assertReadRefused ();
  };

  for (bool irq : { false, true }) for (Path path : { Path::Wake, Path::RestartedWake, Path::Rollback }) {
    for (uint32_t event : { kExit, kEnter, kExit | kEnter })
      for (Arrival arrival : { Arrival::Handoff, Arrival::Hcs, Arrival::Doorbell })
        check (irq, path, event, true, 0x10f, 0, false, arrival);
    check (irq, path, 0, false);
    check (irq, path, kExit | 0x80, false);
    check (irq, path, kExit | kUfsUicError, false, 0x10f, kUecdlValid | kPaInitError);
    check (irq, path, kExit | kUfsUicError, true, 0x10f, kUecdlValid | 1);
    for (uint32_t hcs : { 0x10dU, 0x10eU, 0x40fU, 0x50fU }) check (irq, path, kExit, false, hcs);
    if (path == Path::Wake) check (irq, path, kExit, false, 0x10f, 0, true);
  }
}

void testPhysicalAfterTimerAtWake ()
{
  enum class Stage { FailedStop, Restart, ResetNop, FinalPeer, Rollback };
  auto check = [] (bool irq, Stage stage, uint32_t hcs, uint32_t is, uint32_t dl, bool physical, bool clocksUp = true) {
    const bool rollback = stage == Stage::Rollback;
    const bool stopped = stage != Stage::FailedStop && !rollback;
    boot (irq);
    assert (hostAutoHibernateStart (5));
    if (!rollback) assert (hostSuspend ());
    controller.writes.clear ();
    if (stopped) controller.reg[kUtrlba / 4] ^= 0x1000;
    if (stage == Stage::Restart) controller.faultAtRestart = kExit;
    else if (stage == Stage::ResetNop) {
      resetNopWorks = false;
      controller.faultAtResetNop = kExit;
    } else if (stage == Stage::FinalPeer) {
      injectRearmFailure (TimerFailure::CleanClear);
      controller.argsBeforeFault = 2;
      controller.powerBeforeUic = kPwrBusy;
      controller.faultBeforeUic = kExit;
    } else {
      gateWorks = !rollback;
      controller.hceSticks = true;
      controller.argsBeforeFault = rollback ? 3 : 0;  // Skip the manual enter and its TX queries.
      controller.powerBeforeUic = kPwrBusy;
      controller.isOnFailedStop = kExit;
    }

    std::vector<uint32_t> acks;
    unsigned injections = 0;
    controller.afterFailedRecovery = [&] {
      assert (!hostLock.held && gHostHeld && gHost.down && gPower.timerFailed);
      assert (gPower.holdOwner == UfsHoldOwner::Sleep && controller.read32 (kIs) == kExit);
      acks = controller.written (kIs);
      controller.reg[kHcs / 4] = hcs;
      controller.reg[kIs / 4] |= is;
      controller.reg[kUecdl / 4] = dl;
      controller.clocksUp = clocksUp;
      ++injections;
    };
    assert (!(rollback ? hostSuspend () : hostResume ()) && injections == 1 && !beforeHostLock);
    assert (gPower.state == UfsPower::Failed && gPower.timerFailed != physical && panics == unsigned (physical));
    assert (resetRuns == 1 && stops == unsigned (stopped) && !lastRung && gHostHeld && !holdWakes);
    if (stage == Stage::ResetNop) assert (resetNops == ufs_reset::kNops);
    if (dl) assert (timer.uecdl () == dl && gRootDiagnostic.uic[1] == dl);
    assert (controller.reg[kIs / 4] == (kExit | is) && controller.written (kIs) == acks);
    assertNoIo ();
    assertReadRefused ();
  };

  for (bool irq : { false, true }) {
    for (Stage stage : { Stage::FailedStop, Stage::Restart, Stage::ResetNop, Stage::FinalPeer, Stage::Rollback }) {
      check (irq, stage, 0x10f, 0, 0, false);
      check (irq, stage, 0x10f, 0, 0, true, false);
      check (irq, stage, 0x10f, 0x80, 0, true);
      check (irq, stage, 0x10f, kUfsUicError, kUecdlValid | kPaInitError, true);
      check (irq, stage, 0x10f, kUfsUicError, kUecdlValid | 1, false);
      for (uint32_t hcs : { 0x40fU, 0x50fU }) check (irq, stage, hcs, 0, 0, true);
      // Before link startup the transfer list has yet to be installed.
      for (uint32_t hcs : { 0x10dU, 0x10eU, 0x108U }) check (irq, stage, hcs, 0, 0, stage != Stage::Restart);
    }
  }
}

void testFailedStopPowerStatus ()
{
  enum class Path { Wake, InFlight, ManualWake };
  auto check = [] (Path path, uint32_t power, bool final, uint32_t is = 0, uint32_t uecdl = 0) {
    boot ();
    assert (hostAutoHibernateStart (5));
    const bool waking = path != Path::InFlight, ambiguous = path == Path::ManualWake;
    if (waking) assert (hostSuspend ());
    controller.writes.clear ();
    Completion completion;
    if (!waking) assert (engine.submit (0, 2, ticks + 5000, recordCompletion, &completion));
    if (ambiguous) controller.reply = { 0x18, kEnter };
    else controller.reg[kIs / 4] = kExit;
    controller.hceSticks = true;
    if (final) {
      controller.isAfterLastStopLog = is;
      controller.uecdlAfterLastStopLog = uecdl;
      controller.powerAfterLastStopLog = power;
    } else controller.powerOnFailedStop = power;

    if (waking) assert (!hostResume ());
    else assert (!engine.handleInterrupt () && !hostRecoverRun ("power status during failed stop"));

    const bool physicalPower = !ambiguous && ufsUicPowerError (ufsUicPower (power));
    const bool physical = physicalPower || (is & kUfsFatalStatus) || UfsAhit::validPaInit (uecdl);
    assert (gPower.timerFailed == !physical && panics == unsigned (physical && waking));
    assert (gHost.down && gHostHeld && !gHost.ready && resetRuns == 1 && !stops && !resetNops && !nops && !lastRung);
    assert (controller.written (kHce) == std::vector<uint32_t> (ufs_reset::kHostResets, 0));
    assert (controller.read32 (kHce) == 1 && uecdlAtReset == uecdl);
    if (power) assert (ufsUicPower (controller.read32 (kHcs)) == ufsUicPower (kPwrLocal));
    assert (controller.read32 (kIs) == ((ambiguous ? kEnter : kExit) | is));
    assertNoHibern8Ack ();
    for (uint32_t ack : controller.written (kIs)) assert (!(ack & (is | kUfsUicError)));
    if (waking) {
      assert (!engine.outstandingMask () && controller.written (kDoorbell).empty ());
    } else {
      assert (completion.calls == 1 && completion.status == kUfsAsyncFatal && completion.live && !engine.drainCompletions ());
      assert (engine.outstandingMask () == 4 && controller.read32 (kDoorbell) == 4);
      assert (controller.written (kDoorbell) == std::vector<uint32_t> { 4 });
    }
  };

  for (Path path : { Path::Wake, Path::InFlight, Path::ManualWake }) {
    for (uint32_t power : { kPwrLocal, kPwrBusy, kPwrError, kPwrFatalError }) {
      check (path, power, false);
      check (path, power, true);
    }
    constexpr uint32_t fatal = 0x80, generic = kUecdlValid | 1, paInit = kUecdlValid | kPaInitError;
    check (path, 0, true, fatal);
    check (path, 0, true, fatal | kUfsUicError, generic);
    check (path, 0, true, fatal | kUfsUicError, paInit);
    check (path, 0, true, kUfsUicError, generic);
    check (path, 0, true, kUfsUicError, paInit);
  }
}

}  // namespace

int main ()
{
  linkKernelCommandSymbols (&hostLun4GptWriteArm, &hostLun4GptWriteDisarm, &hostScsi, &hostQueryRead,
                            &hostSlotTryTakeBatch, &hostQueryReadAttr, &hostWriteLun4Gpt4k, &hostSyncCache,
                            &hostStoreAsyncRetry, &hostStoreSubmitAsync, &hostUnmap4k, &hostScsiReadShort,
                            &hostDmaCleanPhys, &gDmaLimit);
  testEncoding ();
  testBootTimer ();
  testStartupDiagnostics ();
  testPollingStartupUe ();
  testFirmwareTimerDisarm ();
  testEarlyPowerStatus ();
  testWakeFaultHandoff ();
  testUnissuedWakeBusyHibern8Event ();
  testUnissuedPeerRefusalAfterReset ();
  testBusyAtFinalWakeDecision ();
  testPhysicalAfterTimerAtWake ();
  testFailedStopPowerStatus ();
  testDisarmHandoff ();
  testManualUic ();
  testLateUicCompletion ();
  testDiagnosticDmeGet ();
  testResetUicHandoff ();
  testResetPowerFailure ();
  testResetStartupPowerRefusal ();
  testAmbiguousPowerEvent ();
  testPowerTimer ();
  testTransferReadinessAfterAhitClear ();
  testSuspendInFlightAbort ();
  testReleaseFailureStopsIrqAdmission ();
  testCompletedReleaseRecovery ();
  testSuspendTimerRollback ();
  testPhysicalLoss ();
  testManualExitPaInitError ();
  testPaInitAtUicHandoff ();
  testIndependentUe ();
  testUecdlAtAcknowledgement ();
  testWakeProbe ();
  testWakeProbeTransientListLoss ();
  testPollingWakeUicListLoss ();
  testResetSetFlagListLoss ();
  testLostContext ();
  testQueueAndResetStatus ();
  testResetListRebind ();
  testTerminalCacheSyncCancel ();
  testExclusivePowerHolds ();
  testFailedStopAdmission ();
  testRecoveryTimer ();
  testFailedStopUecdl ();
  testBusyRearmAfterUnexpectedHibern8 ();
  testPollingBusyWakeArm ();
  std::puts ("PASS: ufs-root-power-ahit");
  return 0;
}
