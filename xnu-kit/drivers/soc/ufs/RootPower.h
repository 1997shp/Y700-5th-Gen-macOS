// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro @ 2438556c77c90c22c7b76e57eb8b40c44b35f1af, package/NativeUfs/RootPower.h
// leozhang, 2026-11-18: video: dispose output surface references without stopping the task client
// The UFS side of the power contract (Sm8750PowerContract.h). Included after RootQueue.h and RootCommands.h.
//
//   native-ufs-suspend=1  a system sleep (setPowerState off): hold the queue, drain it, SYNCHRONIZE CACHE when a window takes
//                         writes, auto-hibernate off, the link into Hibern8; a wake (on): Hibern8 exit, a NOP OUT, auto-hibernate
//                         as before, the queue released. A failed suspend tries to restore the link before releasing the queue.
//                         Uncertain timer ownership keeps the transport down. A lost root link after a failed physical restore
//                         keeps the existing panic policy.
//   native-ufs-ahit=MS    runtime auto-hibernate: the controller puts the link into Hibern8 after MS ms without a command and
//                         brings it back by itself at the next doorbell. Without it AHIT stays 0 (hostWakeLink's bring-up value).
//
// Facts (UFSHCI as JEDEC JESD223 describes it; Linux ufshcd.c / ufs-qcom.c read as the specification only, nothing copied):
//   AHIT 0x18: bits 9:0 the idle timer, bits 12:10 its scale (0 1 us, 1 10 us, 2 100 us, 3 1 ms, 4 10 ms, 5 100 ms); 0 disables
//   auto-hibernate. CAP 0x00 bit 23 (AUTOH8): the controller has it. The controller enters Hibern8 only with no transfer, task or
//   UIC command outstanding, and leaves it for a doorbell; with AHIT 0 a link in Hibern8 stays there until DME_HIBERNATE_EXIT.
//   UIC 0x17 DME_HIBERNATE_ENTER / 0x18 DME_HIBERNATE_EXIT: UCCS (IS bit 10) with UCMDARG2[7:0] = 0, then UHES (IS bit 6) / UHXS
//   (bit 5), and HCS.UPMCRS (bits 10:8) = 1 PWR_LOCAL (what ufshcd_uic_pwr_ctrl requires of both); entered with the doorbells clear.
//   MPHY TX_FSM_STATE (attribute 0x41, TX lane 0) = 1: the lane is in HIBERN8 (ufs-qcom's check of a hibernated link).
// NativeUfs holds no clock, GDSC, regulator, RPMh or interconnect vote: UEFI's UFS driver left the controller, the PHY and their
// clocks on, and nothing here writes GCC, TCSR, the PHY or the PMIC (Baldur.h). In Hibern8 they stay as UEFI left them.

enum class UfsPower : uint32_t { On = 0, Suspended = 1, Failed = 2, Resuming = 3 };
// Why the last suspend was aborted: native-ufs-suspend-cancel=1 asks the kernel (k27 0064,
// sm8750-sleep-cancel=1) to cancel the whole system sleep for the kinds a sleep must not happen in: a power child's veto (the Data
// store not synced: data not yet safe), I/O still in flight, the cache not synced, a link that could not go into Hibern8 (or whose
// state could not be read). A precondition (the transport not up or down for good) is no reason: the disk is no worse asleep.
enum class UfsAbort : uint8_t { None = 0, Precondition, Veto, InFlight, Sync, Link };
static inline bool ufsCancelWanted (UfsAbort kind)
{
  return kind == UfsAbort::Veto || kind == UfsAbort::InFlight || kind == UfsAbort::Sync || kind == UfsAbort::Link;
}
static inline const char *ufsAbortName (UfsAbort kind)
{
  return kind == UfsAbort::Veto ? "the Data store is not synced" : kind == UfsAbort::InFlight ? "I/O in flight" :
         kind == UfsAbort::Sync ? "the cache is not synced" : kind == UfsAbort::Link ? "the link cannot enter Hibern8" :
         kind == UfsAbort::Precondition ? "the transport is not usable" : "none";
}
struct UfsSuspendAbort {
  UfsAbort kind = UfsAbort::None;
  unsigned number = 0;
  const char *step = "", *why = "";
};
enum class UfsHoldOwner { None, Sleep, FaultTest };
struct UfsPowerStatus {
  UfsPower state = UfsPower::On;
  UfsHoldOwner holdOwner = UfsHoldOwner::None;
  UfsAbort abortKind = UfsAbort::None;   // the last suspend's abort (None after a suspend that went down)
  uint32_t suspends = 0, aborts = 0, resumes = 0, resets = 0, vetoes = 0;
  bool timerFailed = false;
  uint32_t ahitRuntime = 0;          // AHIT while the system runs: 0 (auto-hibernate off, today's) or native-ufs-ahit's
  uint32_t ahitSaved = 0;            // AHIT as the last suspend found it (restored by the wake)
  uint32_t txBefore = 0xffffffff, txAfter = 0xffffffff;
  bool entered = false;              // the last suspend sent DME_HIBERNATE_ENTER (false: auto-hibernate had the link there)
  const char *lastStep = "", *lastWhy = "";
  uint64_t drainUs = 0, syncUs = 0, enterUs = 0, exitUs = 0, held = 0;
  uint32_t clocksGated = 0;
  uint32_t hceSaved = 0, utrlbaSaved = 0, utrlbauSaved = 0, utrlrsrSaved = 0;
};
static UfsPowerStatus gPower;
// A power child's refusal (NativeRamBlock: its store did not sync): the next suspend leaves the link up and logs it.
static const char *gPowerVeto = nullptr;

static constexpr uint32_t kDrainMs = 1000;           // commands admitted before the hold: they finish, or the suspend is aborted
static constexpr uint32_t kTxLane0Fsm = 0x00410000U, kTxHibern8 = 1;

// ---- Auto-hibernate timer -----------------------------------------------------------------------------------------
// AHIT for MS milliseconds without a command (UfsAhit.h): 1..1023 ms at 1 ms scale, up to 100000 ms.
#include "UfsAhit.h"

static bool hostTransferReadyIrqLocked ()
{
  return ufsTransferReady (hostAhit (), [] (unsigned offset) { return read32 (gHost.hc, offset); }, hostWrite,
    [] (uint32_t is) { return hostCaptureUecdl (is, true); });
}

// A rejected arm or a failed TX query after disarm can leave the timer off
// with the link still asleep. Check the peer before the final transfer proof.
static bool hostRestoreAhitLocked (bool disarmSawTimer = false)
{
  if (!hostSetAhit (gPower.ahitRuntime)) return false;
  if (!hostAhit ().active () && (disarmSawTimer || gPower.ahitRuntime || hostAhit ().before || hostAhit ().observed)) {
    const char *why = "";
    if (!hostPeerReady (&why, true)) {
      gPower.lastWhy = why;
      const uint32_t is = read32 (gHost.hc, 0x20), hcs = read32 (gHost.hc, 0x30);
      const UfsFault fault = hostAhit ().fault;
      const bool linkFault = fault == UfsFault::None || fault == UfsFault::Link || !ufsTransferListReady (hcs);
      hostBeforeStopTimerOnly (is, hcs, fault == UfsFault::Timer, true, linkFault);
      return false;
    }
    gPower.ahitRuntime = 0;
  }
  hostAhitLock ();
  const bool ready = hostTransferReadyIrqLocked ();
  hostAhitUnlock ();
  return ready;
}

// Retire the single-slot reset list only after all no-data commands
// completed. Check UTRLRSR stopped and the original list's address again.
static bool hostResetListDone (uint64_t resetList, const char **why)
{
  if (!resetList) return true;
  if (hostPolledOutstandingMask ()) { *why = "reset command outstanding"; return false; }
  return hostStopQueue (why) && hostStartQueue (why);
}

// A reset owns the host lock until its actual outcome is visible. Delivery
// can return slots through that same lock, so release it before callbacks.
template <class Engine, class Release>
static bool hostFinishRecovery (Engine &engine, bool irq, bool linkOk, bool stopped, bool timerFault, unsigned *rung, Release release)
{
  bool success = false;
  const bool usable = linkOk && !timerFault && stopped && !hostPolledOutstandingMask () && hostRestoreAhitLocked ();
  auto publish = [&] (bool ok) {
    success = ok;
    gPower.timerFailed = !ok && (timerFault ||
      (linkOk && stopped && !hostPolledOutstandingMask () && hostAhit ().fault == UfsFault::Timer));
    if (!ok) {
      if (gPower.timerFailed || linkOk) {
        const UfsAhit &a = hostAhit ();
        gPower.lastStep = gPower.timerFailed ? "auto-hibernate" : "link check";
        gPower.lastWhy = gPower.timerFailed ? "timer or event ownership unverified after reset" : "controller fault before replay";
        hostPowerLog ("recover: AHIT requested %08x observed %08x clear %08x pending %08x",
                      a.requested, a.observed, a.cleared, a.pending);
      }
      recordTransport (kIOReturnIOError, 15);
      hostFailLocked ();
    }
    release ();
  };
  if (irq) *rung = engine.finishRecovery (usable, stopped, publish);
  else publish (usable);
  return success;
}

// The IRQ worker, wake and synchronous callers can all observe the same
// incident. Only the first one through the host lock may reset it.
static bool hostRecoverRun (const char *reason)
{
  IOLockLock (gHost.lock);
  if (gHost.down || (hostInterruptMode () && !hostAsyncRecovering ())) {
    const bool usable = !gHost.down && !hostAsyncDown ();
    IOLockUnlock (gHost.lock);
    return usable;
  }
  if (gPower.state == UfsPower::Suspended || !hostPowerClocksUp ()) {
    IOLockUnlock (gHost.lock);
    hostPowerLog ("recover: %s: the controller sleeps; the wake resets it", reason);
    return false;
  }
  return hostResetLocked (reason);  // Reset releases the host lock before delivery.
}

static bool hostRecoverFault (const char *reason, uint32_t checkBit)
{
  if (hostRecoverOwner () || gHost.down) return false;
  // Polling has no IRQ engine. Only a drained physical wake failure uses
  // the original link reset, never a polled command or a timer fault.
  if (!hostInterruptMode ())
    return !checkBit && gHostHeld && !(hostPolledOutstandingMask () & ~ufsSlot (0).bit) && hostRecoverRun (reason);
  if (hostStartRecovery (checkBit) || hostAsyncRecovering ()) return hostRecoverRun (reason);
  return !gHost.down && !hostAsyncDown ();
}

static bool hostPowerFault (const char *why, uint32_t pending = 0)
{
  if (hostInterruptMode () && hostRecoverFault (why, ~0U)) return true;
  IOLockLock (gHost.lock);
  if (!gHost.down) {
    hostAhit ().pending |= pending;
    gPower.timerFailed = hostUicTimerOnly (pending);
    gPower.lastStep = gPower.timerFailed ? "auto-hibernate" : "link state";
    gPower.lastWhy = why;
    hostFailLocked ();
  }
  IOLockUnlock (gHost.lock);
  return false;
}

static bool hostAutoHibernateStart (uint32_t ms)
{
  IOLockLock (gHost.lock);
  gPower.ahitRuntime = ufsAhitEncode (ms);
  const bool ok = hostRestoreAhitLocked ();
  IOLockUnlock (gHost.lock);
  if (!ok) return hostPowerFault ("AHIT at bring-up");
  if (ms) hostPowerLog ("native-ufs-ahit=%u, runtime AHIT %08x", ms, gPower.ahitRuntime);
  return true;
}

// ---- The queue hold (gHost.lock is also gSlotLock) -------------------------------------------------------------------
static bool hostPowerUsableLocked ()
{
  return gPower.state == UfsPower::On && gHost.ready && !gHost.down && !hostAsyncDown () && hostPowerClocksUp ();
}

static void hostClaimHoldLocked (UfsHoldOwner owner)
{
  gPower.holdOwner = owner;
  gHostHeld = true;
  gPower.held = gHoldWaits;
}

static void hostReleaseHoldLocked (UfsHoldOwner owner)
{
  if (gPower.holdOwner != owner) return;
  gPower.holdOwner = UfsHoldOwner::None;
  if (!hostPowerUsableLocked ()) return;
  gHostHeld = false;
  IOLockWakeup (gSlotLock, &gHostHeld, false);
}

// The restore or reset dropped the host lock with the queue still held.
// Recheck at publication while both the slot and IRQ owners are excluded.
static bool hostReleaseRestoredSleepHoldLocked ()
{
  // An IRQ worker may have finished first. Keep its terminal cause and never fail the queue twice.
  if (gHost.down || hostAsyncDown ()) return false;
  const bool clocksUp = hostPowerClocksUp ();
  hostAhitLock ();
  const bool ready = clocksUp && hostTransferReadyIrqLocked ();
  const bool recovering = hostAsyncRecovering ();
  if (ready && !recovering) {
    gPower.state = UfsPower::On;
    const bool releaseHold = gPower.holdOwner == UfsHoldOwner::Sleep;
    if (releaseHold) {
      gPower.holdOwner = UfsHoldOwner::None;
      if (hostPowerUsableLocked ()) gHostHeld = false;
    }
    hostAhitUnlock ();
    if (releaseHold && !gHostHeld) IOLockWakeup (gSlotLock, &gHostHeld, false);
    return true;
  }
  gPower.timerFailed = clocksUp && hostAhit ().fault == UfsFault::Timer;
  gPower.lastStep = gPower.timerFailed ? "auto-hibernate" : "link check";
  gPower.lastWhy = !clocksUp ? "controller clocks are gated" :
    !ready ? "controller fault before queue release" : "IRQ recovery owns the controller";
  gPower.state = UfsPower::Failed;
  UfsSlotWaiter *waiters = hostFailStateLocked ();
  hostFailDrainedIrqLocked (clocksUp);
  hostAhitUnlock ();
  hostFailWakeLocked (waiters);
  if (clocksUp) recordTransport (kIOReturnIOError, 15);
  hostPowerLog ("queue release: %s: %s", gPower.lastStep, gPower.lastWhy);
  return false;
}

// Under the hold: wait until every command admitted before it has given its slot back (no slot taken, nobody queued for one, no
// doorbell bit of ours outstanding). Bounded; *waitedMs the time it took.
static bool hostDrain (uint32_t timeoutMs, uint32_t *waitedMs)
{
  for (uint32_t ms = 0;; ++ms) {
    IOLockLock (gSlotLock);
    const bool down = gHost.down || hostAsyncDown ();
    const bool idle = gSlotPool.isIdle () && !gSlotWaitHead && !hostOutstandingMask ();
    IOLockUnlock (gSlotLock);
    if (down) { *waitedMs = ms; return false; }
    if (idle) { *waitedMs = ms; return true; }
    if (ms >= timeoutMs) { *waitedMs = ms; return false; }
    IOSleep (1);
  }
}

static int hostFaultTest ()
{
  IOLockLock (gHost.lock);
  const int unavailable = !hostPowerUsableLocked () || !hostInterruptMode () ? EIO : (gHostHeld ? EBUSY : 0);
  if (!unavailable) hostClaimHoldLocked (UfsHoldOwner::FaultTest);
  IOLockUnlock (gHost.lock);
  if (unavailable) return unavailable;

  uint32_t waited = 0;
  const bool drained = hostDrain (kDrainMs, &waited);
  bool ok = false;
  bool synced = true;
  if (drained) {
    if (storeMode () == 2 && gStoreRegionBlocks) {
      synced = hostSyncOn (ufsSlot (0)) == kIOReturnSuccess;
    }
    if (synced) {
      hostPowerLog ("fault test: queue drained in %u ms; host reset (machdep.native_ufs_fault_test, native-ufs-fault-test=1)", waited);
      ok = hostRecoverFault ("test");
    }
  }
  IOLockLock (gHost.lock);
  const bool usable = hostPowerUsableLocked ();
  hostReleaseHoldLocked (UfsHoldOwner::FaultTest);
  IOLockUnlock (gHost.lock);
  if (!usable || (drained && (!synced || !ok))) return EIO;
  return drained ? 0 : EBUSY;
}

// TX lane 0's FSM state through DME_GET; false (and *why) when the UIC command fails.
static bool hostTxState (uint32_t *tx, const char **why)
{
  *tx = 0xffffffff;
  if (!hostLinkCommand (0x01, kTxLane0Fsm, why)) return false;
  *tx = read32 (gHost.hc, 0x9c);
  return true;
}

// The queue is held and drained. Poll the wake NOP as a control command
// under the host lock so only the link owner can decide on a reset. A
// stalled probe keeps its slot until HCE stop, even with a clear doorbell.
static bool hostLinkUpLocked (const char **step, const char **why)
{
  uint32_t tx = 0;
  gPower.txBefore = gPower.txAfter = 0xffffffff;
  *step = "link state";
  // A failed manual command still owns its matching latched UH bit.
  // Preserve it for reset instead of handing it to another UIC command.
  bool ok = !hostAhit ().unsafe () && !hostAsyncRecovering ();
  if (ok) ok = hostTxState (&tx, why);
  else *why = "pending UIC status reserved for recovery";
  if (ok) {
    gPower.txBefore = tx;
    if (tx == kTxHibern8) {
      *step = "Hibern8 exit";
      ok = hostLinkCommand (0x18, 0, why);
      if (ok) {
        *step = "link state after the exit";
        ok = hostTxState (&tx, why);
      }
      if (ok) gPower.txAfter = tx;
      if (ok && tx == kTxHibern8) { *why = "TX lane 0 still in HIBERN8"; ok = false; }
    }
  }
  if (ok) {
    gPower.txAfter = tx;
    *step = "NOP OUT";
    hostPolledOwner (true);
    ok = hostNop () == kIOReturnSuccess;
    if (!ok) *why = "no NOP IN";
    // Keep the NOP's physical evidence through classification of a concurrent UH.
    const uint32_t timer = read32 (gHost.hc, 0x18);
    const uint32_t is = read32 (gHost.hc, 0x20) | hostAhit ().pending;
    if (timer || (is & kUfsHibern8)) {
      hostUicFault (is, timer);
      *why = "unexpected Hibern8 during NOP";
      ok = false;
    }
    hostPolledOwner (false);
  }
  if (ok) {
    *step = "auto-hibernate";
    ok = hostRestoreAhitLocked ();
    if (!ok) *why = "AHIT after link restore";
  }
  return ok;
}

// Consume the host lock taken before unmasking IRQs. An intervening reset
// could otherwise arm AHIT before this owner even begins its manual exit.
static bool hostLinkRestoreLocked (unsigned number, const char *what)
{
  struct Port {
    unsigned number;
    const char *what;
    bool uncertain = false;
    bool linkUp ()
    {
      const char *step = "", *why = "";
      const uint64_t t0 = mach_absolute_time ();
      if (hostLinkUpLocked (&step, &why)) {
        gPower.exitUs = hostMicros (mach_absolute_time () - t0);
        IOLockUnlock (gHost.lock);
        return true;
      }
      gPower.lastStep = step;
      gPower.lastWhy = why;
      const uint32_t is = read32 (gHost.hc, 0x20), hcs = read32 (gHost.hc, 0x30);
      const UfsAhit &ahit = hostAhit ();
      const UfsFault fault = ahit.fault;
      const bool listLost = !ahit.awaitingList && !ufsTransferListReady (hcs);
      uncertain = hostBeforeStopTimerOnly (is, hcs, fault == UfsFault::Timer,
                                          fault == UfsFault::Timer || fault == UfsFault::Busy, listLost);
      if (!uncertain && hostInterruptMode ()) hostStartRecovery (0);
      hostPowerLog ("%s %u: the link did not come back at %s: %s (IS %08x HCS %08x, TX lane 0 %x -> %x)", what, number,
                    step, why, is, hcs, gPower.txBefore, gPower.txAfter);
      IOLockUnlock (gHost.lock);
      return false;
    }
    bool recover ()
    {
      if (uncertain) return hostPowerFault ("ambiguous Hibern8 event");
      ++gPower.resets;
      const char *reason = "the link did not leave Hibern8";
      if (hostInterruptMode () ? hostRecoverRun (reason) : hostRecoverFault (reason)) return true;
      gPower.lastStep = "host reset";
      return false;
    }
  } port { number, what };
  return ufs_reset::linkRestore (port);
}

// Consume the host lock so the terminal cause is decided while the sleep hold is still owned.
static void hostLinkLostLocked (unsigned number, const char *what, bool restoreFailed = false)
{
  gPower.state = UfsPower::Failed;
  const bool hcReadable = hostPowerClocksUp ();
  const uint32_t doorbell = hcReadable ? read32 (gHost.hc, 0x58) : 0;
  uint32_t hcs = hcReadable ? read32 (gHost.hc, 0x30) : 0;
  const uint32_t is = hcReadable ? read32 (gHost.hc, 0x20) : 0;
  const UfsAhit &ahit = hostAhit ();
  // A late UH can resolve BUSY, or a physical error can supersede an earlier UH.
  // Lack of DP/UTRLRDY is expected between a confirmed stop and the next list start.
  bool timerFault = false;
  if (restoreFailed && gHostHeld && gHost.down && (gPower.timerFailed || ahit.fault == UfsFault::Busy)) {
    if (hcReadable) {
      // UH can latch while reading HCS, and physical evidence can arrive while reading IS.
      const bool linkFault = (!ahit.awaitingList && !ufsTransferListReady (hcs)) || ahit.independentPowerError (hcs);
      if (!linkFault && (gPower.timerFailed || (is & kUfsHibern8))) hcs = read32 (gHost.hc, 0x30);
      const bool listLost = !ahit.awaitingList && !ufsTransferListReady (hcs);
      timerFault = hostBeforeStopTimerOnly (is, hcs, gPower.timerFailed, true, linkFault || listLost);
    }
    if (timerFault != gPower.timerFailed) {
      gPower.timerFailed = timerFault;
      gPower.lastStep = timerFault ? "auto-hibernate" : "link check";
      gPower.lastWhy = timerFault ? "ambiguous Hibern8 event" : "physical fault at link restore handoff";
    }
  }
  static char text[300];
  snprintf (text, sizeof (text), "the UFS link did not come back (%s %u): %s: %s; IS %08x HCS %08x doorbell %08x; %u commands waited "
            "for it. Every write acknowledged before the sleep is on the medium.", what, number, gPower.lastStep, gPower.lastWhy, is, hcs,
            doorbell, unsigned (gHoldWaits - gPower.held));
  hostReleaseHoldLocked (UfsHoldOwner::Sleep);
  IOLockUnlock (gHost.lock);
  if (timerFault) hostPowerLog ("%s", text);
  else hostPowerPanic (text);
}

// ---- System sleep (setPowerState off / on) ---------------------------------------------------------------------------
// The return value describes the link. The optional abort is only for this off request.
static bool hostSuspend (UfsSuspendAbort *attempt = nullptr, unsigned abortTest = 0)
{
  if (attempt) *attempt = {};
  IOLockLock (gHost.lock);
  if (gPower.state != UfsPower::On || gPower.holdOwner == UfsHoldOwner::Sleep) {
    const bool suspended = gPower.state == UfsPower::Suspended;
    IOLockUnlock (gHost.lock);
    return suspended;
  }
  const unsigned number = ++gPower.suspends;
  if (abortTest && number == abortTest) {
    ++gPower.aborts;
    gPower.abortKind = UfsAbort::InFlight;
    gPower.lastStep = "test";
    gPower.lastWhy = "native-ufs-suspend-abort-test";
    if (attempt) *attempt = { gPower.abortKind, number, gPower.lastStep, gPower.lastWhy };
    IOLockUnlock (gHost.lock);
    hostPowerLog ("power: suspend %u ABORTED by native-ufs-suspend-abort-test=%u (as I/O in flight; nothing held or touched)",
                  number, abortTest);
    return false;
  }
  const uint64_t t0 = mach_absolute_time ();
  const char *step = "preconditions", *why = nullptr;
  bool linkTouched = false, restored = false;
  uint32_t drained = 0, tx = 0xffffffff;
  uint32_t pending = 0;
  UfsAbort kind = UfsAbort::Precondition;
  gPower.abortKind = UfsAbort::None;
  gPower.entered = false;
  gPower.txBefore = gPower.txAfter = 0xffffffff;
  if (const char *veto = __atomic_exchange_n (&gPowerVeto, static_cast<const char *> (nullptr), __ATOMIC_ACQ_REL)) {
    ++gPower.vetoes;
    why = veto;
    kind = UfsAbort::Veto;
  } else if (!hostPowerUsableLocked ()) {
    why = gHost.ready ? "the transport is down (a recovery failed)" : "the transport is not up";
  } else if (gHostHeld) {
    step = "queue hold";
    why = "the fault test holds the queue";
    kind = UfsAbort::InFlight;
  } else if (hostAsyncRecovering ()) {
    why = "the error handler is resetting the controller";
    kind = UfsAbort::InFlight;
  }
  if (why) goto aborted;
  hostClaimHoldLocked (UfsHoldOwner::Sleep);
  IOLockUnlock (gHost.lock);
  step = "drain";
  kind = UfsAbort::InFlight;
  if (!hostDrain (kDrainMs, &drained)) { why = "the queue did not drain"; goto release; }
  gPower.drainUs = drained * 1000ULL;
  IOLockLock (gHost.lock);
  if (gHost.down || hostAsyncDown ()) { why = "the transport went down during drain"; goto failedLocked; }
  if (read32 (gHost.hc, 0x58) || read32 (gHost.hc, 0x78)) { why = "a doorbell is set with the queue drained"; goto releaseLocked; }
  {
    const uint32_t is = read32 (gHost.hc, 0x20);
    pending = is & hostAhit ().fatalMask ();
    if (pending) pending |= is & kUfsUicError;
  }
  IOLockUnlock (gHost.lock);
  kind = UfsAbort::Link;
  if (pending) {
    why = "the controller reports a fatal error";
    if (!hostPowerFault (why, pending)) goto failed;
    restored = true;
    goto release;
  }
  // Flush the device write cache before entering Hibern8 when a writable store is open.
  if (storeMode () == 2 && gStoreRegionBlocks) {
    const uint64_t s0 = mach_absolute_time ();
    step = "cache sync";
    kind = UfsAbort::Sync;
    if (hostSyncOn (ufsSlot (0)) != kIOReturnSuccess) { why = "SYNCHRONIZE CACHE failed"; goto release; }
    gPower.syncUs = hostMicros (mach_absolute_time () - s0);
  }
  hostCpuQosQuiesce ();
  hostAsyncDisarmTimeout ();
  // gHost.lock from here to the clock gate: one UIC command at a time, and the error handler never resets a controller going to sleep.
  IOLockLock (gHost.lock);
  if (gHost.down || hostAsyncRecovering ()) {
    why = "the error handler is resetting the controller";
    goto releaseLocked;
  }
  kind = UfsAbort::Link;
  step = "auto-hibernate off";
  gPower.ahitSaved = hostAhit ().active ();
  if (!hostSetAhit (0)) {
    why = "AHIT disarm not verified";
    IOLockUnlock (gHost.lock);
    if (!hostPowerFault (why)) goto failed;
    restored = true;
    goto release;
  }
  {
    // Either disarm read can show the timer which put the link to sleep.
    // Preserve that evidence before the TX query and timer restore.
    const UfsAhit &ahit = hostAhit ();
    const uint32_t disarmedTimer = ahit.before ? ahit.before : ahit.observed;
    if (disarmedTimer) gPower.ahitSaved = disarmedTimer;
    step = "link state";
    if (!hostTxState (&tx, &why)) {
      const bool ahitRestored = hostRestoreAhitLocked (disarmedTimer != 0);
      IOLockUnlock (gHost.lock);
      if (!ahitRestored && !hostPowerFault (why)) goto failed;
      restored = true;
      goto release;
    }
  }
  gPower.txBefore = tx;
  if (tx != kTxHibern8) {
    const uint64_t e0 = mach_absolute_time ();
    step = "Hibern8 enter";
    linkTouched = true;
    gPower.entered = true;
    if (!hostLinkCommand (0x17, 0, &why)) goto relink;
    step = "link state after the enter";
    if (!hostTxState (&tx, &why)) goto relink;
    if (tx != kTxHibern8) { why = "TX lane 0 is not in HIBERN8 after the enter"; goto relink; }
    gPower.enterUs = hostMicros (mach_absolute_time () - e0);
  } else {
    gPower.enterUs = 0;
  }
  gPower.txAfter = tx;
  gPower.hceSaved = read32 (gHost.hc, 0x34); gPower.utrlbaSaved = read32 (gHost.hc, 0x50);
  gPower.utrlbauSaved = read32 (gHost.hc, 0x54); gPower.utrlrsrSaved = read32 (gHost.hc, 0x60);
  step = "clock gate";
  hostPauseIrq (true);
  if (hostUicPending (&why, 0, UfsUicHandoff::Runtime)) goto relink;
  if (!hostPowerGateClocks (&why, &gPower.clocksGated)) {
    if (!hostPowerClocksUp ()) {
      hostFailLocked ();
      gPower.lastStep = step; gPower.lastWhy = why;
      hostLinkLostLocked (number, "suspend clock rollback");
      goto failed;
    }
    linkTouched = true;
    goto relink;
  }
  gPower.state = UfsPower::Suspended;
  IOLockUnlock (gHost.lock);
  hostPowerLog ("suspend %u: queue held and drained in %u ms, auto-hibernate %s, link %s (TX lane 0 %x -> %x) in %llu us; "
                "%llu us in all", number, drained,
                gPower.ahitSaved ? "off for the sleep" : "was off",
                gPower.entered ? "into Hibern8" : "already in Hibern8 (auto-hibernate)", gPower.txBefore, gPower.txAfter,
                (unsigned long long) gPower.enterUs, (unsigned long long) hostMicros (mach_absolute_time () - t0));
  return true;

relink:
  hostPauseIrq (false);
  // The link may be in Hibern8 (or between): bring it back as a wake does before the queue is released.
  gPower.lastStep = step;
  gPower.lastWhy = why;
  hostPowerLog ("suspend %u: %s FAILED: %s (IS %08x HCS %08x TX %x): bringing the link back", number, step, why,
                read32 (gHost.hc, 0x20), read32 (gHost.hc, 0x30), tx);
  if (!hostLinkRestoreLocked (number, "suspend undo")) {
    IOLockLock (gHost.lock);
    goto lostLocked;
  }
  restored = true;
release:
  IOLockLock (gHost.lock);
releaseLocked:
  if (restored) {
    if (!gHost.down && !hostAsyncDown () && hostPowerClocksUp () && hostInterruptMode () &&
        hostAsyncRecovering ()) {
      IOLockUnlock (gHost.lock);
      (void) hostRecoverRun ("late fault before sleep hold release");
      IOLockLock (gHost.lock);
    }
    if (!hostReleaseRestoredSleepHoldLocked ()) goto lostLocked;
  } else if (gHost.down || hostAsyncDown ()) goto failedLocked;
  hostCpuQosResume ();
aborted: {
  ++gPower.aborts;
  gPower.abortKind = kind;
  gPower.lastStep = step;
  gPower.lastWhy = why;
  if (attempt) *attempt = { kind, number, step, why };
  if (!restored && gPower.holdOwner != UfsHoldOwner::Sleep) {
    IOLockUnlock (gHost.lock);
    hostPowerLog ("suspend %u ABORTED at %s: %s", number, step, why);
    return false;
  }
  const uint32_t is = read32 (gHost.hc, 0x20), hcs = read32 (gHost.hc, 0x30);
  const uint32_t doorbell = read32 (gHost.hc, 0x58), taskDoorbell = read32 (gHost.hc, 0x78);
  char link[64];
  if (linkTouched) snprintf (link, sizeof (link), "up again (TX lane 0 %x -> %x, NOP OUT answered)", gPower.txBefore, gPower.txAfter);
  else snprintf (link, sizeof (link), "untouched");
  if (!restored) hostReleaseHoldLocked (UfsHoldOwner::Sleep);
  IOLockUnlock (gHost.lock);
  hostPowerLog ("suspend %u ABORTED at %s: %s (IS %08x HCS %08x doorbells %x/%x): queue released, link %s; this sleep goes on with "
                "UFS up", number, step, why, is, hcs, doorbell, taskDoorbell, link);
  return false;
}

lostLocked:
  hostLinkLostLocked (number, "suspend undo", true);
  IOLockLock (gHost.lock);
  step = gPower.lastStep;
  why = gPower.lastWhy;
  goto failedLocked;
failed:
  IOLockLock (gHost.lock);
failedLocked:
  gPower.state = UfsPower::Failed;
  ++gPower.aborts;
  gPower.abortKind = kind;
  if (kind == UfsAbort::Sync) {
    gPower.lastStep = step;
    gPower.lastWhy = why;
  }
  if (attempt) *attempt = { kind, number, step, why };
  hostReleaseHoldLocked (UfsHoldOwner::Sleep);
  IOLockUnlock (gHost.lock);
  hostPowerLog ("suspend %u FAILED at %s: %s; the queue stays held", number, step, why);
  return false;
}

// IOKit's off callback can ask the root domain to cancel after hostSuspend
// releases the host lock. Only the abort from this request can cancel it.
template <class Suspended, class Cancel>
static void hostPowerOff (unsigned abortTest, bool cancelEnabled, Suspended suspended, Cancel cancel)
{
  UfsSuspendAbort abort;
  if (hostSuspend (&abort, abortTest)) {
    suspended ();
  } else if (ufsCancelWanted (abort.kind)) {
    if (cancelEnabled) cancel (abort);
    else hostPowerLog ("power: suspend %u aborted (%s): a sleep that should not happen; native-ufs-suspend-cancel=1 would ask the "
                       "kernel to cancel it", abort.number, ufsAbortName (abort.kind));
  }
}

// The wake: nothing to do unless the suspend left the link in Hibern8; else restore clocks/GDSCs first (before any HC MMIO),
// then bring the link back (attempts logged) and release the queue.
static bool hostResume (void)
{
  // Do not let a deferred worker start DMA between ungating and verifying
  // the storage stream's translation.
  IOLockLock (gHost.lock);
  if (gPower.state != UfsPower::Suspended) {
    const bool on = gPower.state == UfsPower::On;
    IOLockUnlock (gHost.lock);
    return on;
  }
  const unsigned number = gPower.suspends;
  const uint64_t t0 = mach_absolute_time ();
  const char *clockWhy = "";
  if (!hostPowerRestoreClocks (&clockWhy)) {
    gPower.lastStep = "clock restore"; gPower.lastWhy = clockWhy;
    hostFailLocked ();
    hostLinkLostLocked (number, "resume");
    return false;
  }
  gPower.clocksGated = 0;
  const char *smmuWhy = "";
  if (!hostPowerVerifySmmu (&smmuWhy)) {
    gPower.lastStep = "SMMU restore"; gPower.lastWhy = smmuWhy;
    hostFailLocked ();
    hostLinkLostLocked (number, "resume");
    return false;
  }
  const uint32_t hce = read32 (gHost.hc, 0x34), utrlba = read32 (gHost.hc, 0x50),
                 utrlbau = read32 (gHost.hc, 0x54), utrlrsr = read32 (gHost.hc, 0x60);
  const bool retained = hce == gPower.hceSaved && utrlba == gPower.utrlbaSaved &&
                        utrlbau == gPower.utrlbauSaved && utrlrsr == gPower.utrlrsrSaved;
  hostPowerLog ("resume %u: HC sentinel %s (HCE %08x->%08x UTRLBA %08x/%08x->%08x/%08x UTRLRSR %08x->%08x)", number,
                retained ? "retained" : "CHANGED", gPower.hceSaved, hce, gPower.utrlbauSaved, gPower.utrlbaSaved,
                utrlbau, utrlba, gPower.utrlrsrSaved, utrlrsr);
  // A latched interrupt or lost request-list context must be handled
  // before the first doorbell. The worker cannot enter until we unlock.
  gPower.state = UfsPower::Resuming;
  hostPauseIrq (false);
  const bool deferred = hostInterruptMode () && (hostStartRecovery (retained ? ~0U : 0) || hostAsyncRecovering ());
  bool restored;
  if (deferred || !retained) {
    IOLockUnlock (gHost.lock);
    restored = hostRecoverRun ("deferred to the wake or lost request list");
  } else {
    restored = hostLinkRestoreLocked (number, "resume");
  }
  IOLockLock (gHost.lock);
  if (restored && !gHost.down && !hostAsyncDown () && hostPowerClocksUp () && hostInterruptMode () &&
      hostAsyncRecovering ()) {
    IOLockUnlock (gHost.lock);
    restored = hostRecoverRun ("late fault before resume hold release");
    IOLockLock (gHost.lock);
  }
  if (!restored || !hostReleaseRestoredSleepHoldLocked ()) {
    hostLinkLostLocked (number, "resume", true);
    return false;
  }
  ++gPower.resumes;
  hostCpuQosResume ();
  const uint64_t waited = gHoldWaits - gPower.held;
  IOLockUnlock (gHost.lock);
  hostPowerLog ("resume %u: link out of Hibern8 (TX lane 0 %x -> %x), NOP OUT answered, auto-hibernate %s, queue released (%llu "
                "commands had waited) in %llu us", number, gPower.txBefore, gPower.txAfter, gPower.ahitRuntime ? "on again" : "off",
                (unsigned long long) waited, (unsigned long long) hostMicros (mach_absolute_time () - t0));
  return true;
}
