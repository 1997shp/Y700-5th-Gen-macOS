// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro @ 2438556c77c90c22c7b76e57eb8b40c44b35f1af, package/NativeUfs/RootQueue.h
// leozhang, 2026-11-18: video: dispose output surface references without stopping the task client
// Root queue takeover; shared with the host fault-injection harness.
// UniXNU-piano: the SM8750 link handling (MCQ guard, auto-hibernate off, Hibern8 exit, no interrupt aggregation) is UniXNU-Odin3's
// (modules/Pagani/drivers/NativeUfs, BSD-2, blu-sharky); the request list address keeps ShengUfs b11de87's gUtrlPhys.
#include "UfsReset.h"

static bool hostWaitRegister (unsigned offset, uint32_t mask, uint32_t value, unsigned timeoutMs = 100)
{
  uint64_t deadline;
  clock_interval_to_deadline (timeoutMs, kMillisecondScale, &deadline);
  do {
    if ((read32 (gHost.hc, offset) & mask) == value) return true;
    // Early boot has no scheduler wakeup guarantee for IODelay.
#if defined(__aarch64__)
    __asm__ volatile ("yield");
#endif
  } while (mach_absolute_time () < deadline);
  return false;
}

static constexpr unsigned kUecdlIndex = 1;

// A snapshot must not consume a new UECDL between the owner's IS sample
// and the final check for an error arriving during an unsuccessful stop.
static inline void hostReadUicErrors (uint32_t (&errors)[5])
{
  for (unsigned i = 0; i < 5; ++i)
    errors[i] = i == kUecdlIndex ? hostAhit ().uecdl () : read32 (gHost.hc, 0x38 + 4 * i);
}

static bool hostCaptureUecdl (uint32_t is, bool recheck = false)
{
  UfsAhit &a = hostAhit ();
  const bool paInit = a.captureUecdl (is, [] { return read32 (gHost.hc, kUfsUecdlOffset); }, recheck);
  const uint64_t captured = a.uecdlSnapshot ();
  if (captured) gRootDiagnostic.uic[kUecdlIndex] = uint32_t (captured);
  return paInit;
}

static inline bool hostUicTimerOnly (uint32_t is)
{
  hostCaptureUecdl (is);
  return hostAhit ().timerOnly (is);
}

// Before publication at boot, otherwise under gHost.lock. Keep the IRQ
// classifier and IE in step with the timer across the entire MMIO handoff.
static bool hostSetAhit (uint32_t requested)
{
  UfsAhit &a = hostAhit ();
  uint32_t disarmedBefore = 0;
  // Clearing our own active runtime AHIT stops future entries but does not
  // abort an in-flight Auto-Hibernate transition (JESD223 7.2.4). Settle
  // outside gIrqLock while keeping a.active() armed so any UHES/UHXS error
  // still routes to IRQ.
  if (!requested && a.active () && !a.awaitingList && !gHost.down && !hostAsyncRecovering () &&
      !a.unsafe () && !hostRecoverOwner ()) {
    const uint32_t cur = read32 (gHost.hc, 0x18);
    if (cur && cur != ~0U) {
      disarmedBefore = cur;
      hostWrite (0x18, 0);
      const uint32_t settleMask = a.fatalMask (true) | kUfsUicError;
      for (unsigned polls = 0; polls < 250; ++polls) {
        const uint32_t hcs = read32 (gHost.hc, 0x30);
        if (ufsUicIdle (hcs) || ufsUicPowerError (ufsUicPower (hcs)) || read32 (gHost.hc, 0x18) ||
            (read32 (gHost.hc, 0x20) & settleMask) || gHost.down || hostAsyncRecovering () || a.unsafe ()) break;
        IODelay (2);
      }
    }
  }
  hostAhitLock ();
  if (gHost.down || ((hostAsyncRecovering () || a.unsafe ()) && !hostRecoverOwner ())) { hostAhitUnlock (); return false; }
  const uint32_t cap = read32 (gHost.hc, 0);
  const uint32_t hwBefore = read32 (gHost.hc, 0x18);
  a.before = hwBefore ? hwBefore : disarmedBefore;
  const bool arm = requested && (cap & (1U << 23)) && cap != ~0U;
  const uint32_t beforeHcs = arm ? read32 (gHost.hc, 0x30) : 0;
  const bool ready = !arm || ufsUicIdle (beforeHcs);
  // An unready UIC vetoes the write, not ownership of a concurrent UH event.
  const uint32_t mask = a.fatalMask (a.before || arm || hostRecoverOwner ());
  a.requested = requested;
  const uint32_t priorUe = a.pending & kUfsUicError;
  const uint32_t firstIs = read32 (gHost.hc, 0x20);
  a.pending = firstIs & mask;
  const bool firstPaInit = hostCaptureUecdl (firstIs, true);
  const uint32_t target = arm && ready && !firstPaInit ? requested : 0;
  if (target || hwBefore) hostWrite (0x18, (a.pending & mask) || a.before == ~0U ? 0 : target);
  a.observed = read32 (gHost.hc, 0x18);
  a.cleared = 0;
  const uint32_t afterHcs = read32 (gHost.hc, 0x30);
  const uint32_t beforePower = ufsUicPower (beforeHcs), afterPower = ufsUicPower (afterHcs);
  uint32_t clearPower = 0;
  bool quiet = ufsUicIdle (afterHcs) && ready;
  if (a.observed == target) a.observed = read32 (gHost.hc, 0x18);
  const bool mismatch = a.observed != target;
  if (mismatch) {
    hostWrite (0x18, 0);
    a.cleared = read32 (gHost.hc, 0x18);
    const uint32_t clearHcs = read32 (gHost.hc, 0x30);
    clearPower = ufsUicPower (clearHcs);
    quiet = ufsUicIdle (clearHcs) && quiet && !read32 (gHost.hc, 0x18);
  }
  const uint32_t value = mismatch ? a.cleared : a.observed;
  // A timer can also appear between an initial zero and its verification.
  const uint32_t lastIs = read32 (gHost.hc, 0x20);
  a.pending |= lastIs & (mask | (a.observed ? kUfsHibern8 : 0));
  const bool paInit = hostCaptureUecdl (lastIs, true);
  const bool ok = quiet && !(a.pending & ~kUfsUicError) && !paInit && !a.cleared &&
                  cap != ~0U && a.observed != ~0U && a.before != ~0U;
  // HCE stop ends the previous interval. A successful timer write is
  // not evidence that an independent UIC power error was automatic.
  const bool disarming = !target && (a.before || (a.active () && !hostRecoverOwner ()));
  const bool automatic = mismatch || disarming || a.before == ~0U || cap == ~0U || (a.pending & kUfsHibern8);
  const bool busy = beforePower == 3 || afterPower == 3 || clearPower == 3;
  const bool powerError = ufsUicPowerError (beforePower) || ufsUicPowerError (afterPower) || ufsUicPowerError (clearPower);
  if (ok) {
    a.forgetUecdl ();
    a.publish (value);
  } else {
    a.pending |= priorUe;
    a.reject (!powerError && (automatic || (arm && busy)) ? UfsFault::Timer : UfsFault::Link);
  }
  hostAhitUnlock ();
  if (mismatch || !ok) {
    hostPowerLog ("AHIT requested %08x observed %08x clear %08x IS %08x, %s", requested, a.observed, a.cleared, a.pending,
                  ok ? "verified off" : "ownership uncertain");
    if (!ok) recordTransport (kIOReturnIOError, 15);
  }
  return ok;
}

static bool hostStopQueue (const char **why)
{
  // A legacy UTRL cannot take over an active UFS 4.x MCQ engine.
  if ((read32 (gHost.hc, 0x00) & 0x40000000U) && (read32 (gHost.hc, 0x300) & 1)) {
    *why = "MCQ active; legacy takeover refused";
    return false;
  }
  // Confirm the firmware has no active transfer/task before changing its
  // request list or the storage stream's SMMU routing.
  const uint32_t hcs = (read32 (gHost.hc, 0x34) & 1) ? read32 (gHost.hc, 0x30) : 0;
  if ((hcs & 0x0f) != 0x0f) {
    recordTransport (kIOReturnNotReady, 15);
    *why = "controller not ready for takeover";
    return false;
  }
  if (read32 (gHost.hc, 0x58) || read32 (gHost.hc, 0x78)) {
    recordTransport (kIOReturnBusy, 15);
    *why = "firmware request outstanding";
    return false;
  }
  const uint32_t is = read32 (gHost.hc, 0x20);
  const bool powerError = ufsUicPowerError (ufsUicPower (hcs));
  UfsAhit &a = hostAhit ();
  const uint32_t mask = a.fatalMask (read32 (gHost.hc, 0x18) != 0) | (powerError ? kUfsHibern8 : 0);
  const uint32_t pending = is & mask;
  if (pending) {
    a.pending |= pending;
    hostCaptureUecdl (is);
    if (powerError) a.reject (UfsFault::Link);
    recordTransport (kIOReturnIOError, 15);
    *why = "firmware controller error";
    return false;
  }
  hostWrite (0x24, 0);
  hostWrite (0x60, 0);
  if (!hostWaitRegister (0x60, 1, 0)) {
    recordTransport (kIOReturnTimeout, 15);
    *why = "request list stop";
    return false;
  }
  a.awaitingList = true;
  return true;
}

// The request list's physical address: its own page when the port gave it one (RootTransportLayout.h), else region A's offset 0.
static uint64_t gUtrlPhys = 0;

// A late UH bit after disarm must still reach the same owner even though
// the normal mask has gone back to UTRCS and the legacy fatal bits.
static void hostUicFault (uint32_t is, uint32_t timer, UfsFault cause = UfsFault::Timer, uint32_t completion = 0,
                          bool manualAmbiguous = false)
{
  hostAhitLock ();
  UfsAhit &a = hostAhit ();
  hostCaptureUecdl (is);
  if (timer && !a.unsafe ()) {
    a.observed = timer;
    hostWrite (0x18, 0);
    a.cleared = read32 (gHost.hc, 0x18);
    const uint32_t late = read32 (gHost.hc, 0x20);
    hostCaptureUecdl (late, true);
    is |= late;
  }
  a.pending |= is & (a.fatalMask (true) | completion);
  // A later unowned completion cannot replace physical evidence in this reset attempt.
  if (cause == UfsFault::Timer && a.fault == UfsFault::Link && hostRecoverOwner ()) cause = UfsFault::Link;
  if (a.paInit () || cause != UfsFault::None) a.reject (cause, manualAmbiguous);
  hostAhitUnlock ();
}

// Only a refused, unissued command can acquire ownership from a late UH with
// AHIT off. The owner can also have independent link evidence from this sample.
static inline bool hostBeforeStopTimerOnly (uint32_t is, uint32_t hcs, bool timerFault, bool recheck = false,
                                            bool linkFault = false)
{
  UfsAhit &a = hostAhit ();
  if (hostCaptureUecdl (is, recheck) || linkFault || ((is | a.pending) & kUfsFatalStatus) || a.independentPowerError (hcs)) {
    hostUicFault (is, 0, UfsFault::Link);
    return false;
  }
  if (a.fault == UfsFault::Busy && (is & kUfsHibern8)) {
    hostUicFault (is, 0, UfsFault::Timer);
    return a.fault == UfsFault::Timer;
  }
  return timerFault && a.fault != UfsFault::Link;
}

static inline bool hostResetEntryTimerOnly (uint32_t is, uint32_t hcs)
{
  UfsAhit &a = hostAhit ();
  // HCS can recover between the rejected doorbell and the worker taking the host lock.
  const bool listLost = a.listLostAtSubmit || (!a.awaitingList && !ufsTransferListReady (hcs));
  a.listLostAtSubmit = false;
  return hostBeforeStopTimerOnly (is, hcs, a.timerOnly (is & a.fatalMask ()), false, listLost);
}

static inline void hostCheckFailedStop (bool &timerFault, uint32_t (&errors)[5])
{
  const uint32_t is = read32 (gHost.hc, 0x20), hcs = read32 (gHost.hc, 0x30);
  const bool wasTimer = timerFault;
  timerFault = hostBeforeStopTimerOnly (is, hcs, timerFault, true);
  if (wasTimer && !timerFault)
    hostPowerLog ("recover: physical error after failed controller stop (IS %08x HCS %08x)", is, hcs);
  errors[kUecdlIndex] = hostAhit ().uecdl ();
}

static inline bool hostResetTimerOnly (uint32_t is, uint32_t hcs)
{
  hostCaptureUecdl (is, true);
  UfsAhit &a = hostAhit ();
  // A power error at link startup still owns the failure when the outer reset sees LOCAL.
  // Once the list has started, losing readiness also takes precedence over UH.
  if ((!a.awaitingList && !ufsTransferListReady (hcs)) || a.independentPowerError (hcs))
    hostUicFault (is, 0, UfsFault::Link);
  return a.timerOnly (is);
}

enum class UfsUicHandoff { Setup, Runtime, RestorePeer };

// Do not W1C a pending automatic event as a stale manual completion.
static bool hostUicPending (const char **why, uint32_t completion = 0, UfsUicHandoff handoff = UfsUicHandoff::Setup)
{
  const uint32_t timer = read32 (gHost.hc, 0x18);
  const uint32_t hcs = read32 (gHost.hc, 0x30);
  const UfsAhit &a = hostAhit ();
  const bool listLost = (handoff == UfsUicHandoff::RestorePeer || (handoff == UfsUicHandoff::Runtime && !a.awaitingList)) &&
                         !ufsTransferListReady (hcs);
  const bool quiet = ufsUicIdle (hcs) && !timer && !listLost;
  const uint32_t is = gRootDiagnostic.linkStatus = read32 (gHost.hc, 0x20);
  const bool paInit = hostCaptureUecdl (is, true);
  if (quiet && !paInit && !a.active () && !(is & (a.fatalMask (true) | completion)) &&
      (!hostAsyncRecovering () || hostRecoverOwner ())) return false;
  // Keep unowned completions ambiguous unless there is independent link evidence.
  const bool physical = listLost || paInit || ((is | a.pending) & kUfsFatalStatus) || a.independentPowerError (hcs);
  if (physical || timer || (is & (kUfsHibern8 | completion))) {
    hostUicFault (is, timer, physical ? UfsFault::Link : UfsFault::Timer, completion, a.ambiguousManual);
  } else if (handoff != UfsUicHandoff::Setup && a.fault == UfsFault::None && ufsUicPower (hcs) == 3) {
    hostUicFault (is, 0, UfsFault::Busy);
  } else if (is & kUfsUicError) hostUicFault (is, 0, UfsFault::None);
  recordTransport (kIOReturnIOError, 15);
  *why = "UIC handoff not quiescent";
  return true;
}

// UniXNU-piano: DME_HIBERNATE_ENTER (0x17, RootPower.h's system sleep) completes as DME_HIBERNATE_EXIT (0x18) does, with UHES (IS
// bit 6) where the exit has UHXS (bit 5), and the same HCS.UPMCRS = PWR_LOCAL check; 0x18 and DME_GET (0x01) are unchanged.
static bool hostLinkCommand (uint32_t command, uint32_t argument, const char **why, uint32_t *result = nullptr,
                             bool restoringPeer = false)
{
  gRootDiagnostic.linkCommand = command;
  gRootDiagnostic.linkResult = 0xffffffff;
  gRootDiagnostic.linkStatus = read32 (gHost.hc, 0x20);
  if (!hostWaitRegister (0x30, 8, 8)) {
    recordTransport (kIOReturnTimeout, 15);
    *why = "UIC command not ready";
    return false;
  }
  const uint32_t linkBit = command == 0x18 ? ufs_reset::kIsUhxs : command == 0x17 ? ufs_reset::kIsUhes : 0;
  const uint32_t completion = ufs_reset::kIsUccs | linkBit;
  const UfsUicHandoff handoff = restoringPeer ? UfsUicHandoff::RestorePeer :
    gHost.ready && !hostRecoverOwner () ? UfsUicHandoff::Runtime : UfsUicHandoff::Setup;
  if (hostUicPending (why, 0, handoff)) return false;
  if (gRootDiagnostic.linkStatus & 0x400) hostWrite (0x20, 0x400);
  hostWrite (0x94, argument);
  hostWrite (0x98, 0);
  hostWrite (0x9c, 0);
  if (hostUicPending (why, completion, handoff)) return false;
  hostWrite (0x90, command);
  bool done = hostWaitRegister (0x20, 0x400, 0x400);
  gRootDiagnostic.linkResult = read32 (gHost.hc, 0x98) & 0xff;
  // UHXS (UHES) may arrive after UCCS; allow the link transition its own bounded wait.
  if (done && !gRootDiagnostic.linkResult && linkBit &&
      !(read32 (gHost.hc, 0x20) & (kUfsFatalStatus | ufs_reset::kIsUe))) {
    done = hostWaitRegister (0x20, linkBit, linkBit, 500);
  }
  const uint32_t power = linkBit ? ufsUicPower (read32 (gHost.hc, 0x30)) : 0;
  const bool local = !linkBit || power == 1;
  const uint32_t timer = read32 (gHost.hc, 0x18);
  const uint32_t is = gRootDiagnostic.linkStatus = read32 (gHost.hc, 0x20);
  const bool match = (is & (ufs_reset::kIsUccs | kUfsHibern8)) == completion;
  const bool ue = is & ufs_reset::kIsUe;
  const bool commandFailed = !done || ((linkBit || !result) && gRootDiagnostic.linkResult) || !local;
  if (result) *result = gRootDiagnostic.linkResult;
  if (commandFailed || (is & kUfsFatalStatus) || ue || timer || !match) {
    hostCaptureUecdl (is, true);
    // UFSHCI HCS.UPMCRS PWR_ERROR_CAP (4) and PWR_FATAL_ERROR (5) identify
    // a failed manual transition with its matching UH event even without UCCS.
    const uint32_t events = is & kUfsHibern8;
    const bool powerError = ufsUicPowerError (power);
    const bool manualFailure = !timer && linkBit && (match || (events == linkBit && powerError));
    if (manualFailure) hostUicFault (is, timer, UfsFault::Link);
    else if (timer || (!match && events)) hostUicFault (is, timer, UfsFault::Timer, 0, linkBit != 0);
    else if (ue) hostUicFault (is, 0, UfsFault::None);
    recordTransport (done ? kIOReturnIOError : kIOReturnTimeout, 15);
    *why = "UIC link command failed";
    return false;
  }
  hostWrite (0x20, completion);
  hostAhit ().forgetUecdl ();
  return true;
}

// Read-only diagnostic DME_GET. AHIT stays under the power path's ownership.
static inline bool hostDmeGetLocked (uint32_t attribute, uint32_t selector, uint32_t *value)
{
  constexpr uint32_t completion = ufs_reset::kIsUccs;
  if (hostAsyncRecovering () || hostAhit ().unsafe () ||
      (read32 (gHost.hc, 0x20) & (hostAhit ().fatalMask () | kUfsUicError)) || !hostWaitRegister (0x30, 8, 8)) return false;
  hostWrite (0x20, completion);
  hostWrite (0x94, (attribute << 16) | (selector & 0xffff));
  hostWrite (0x98, 0);
  hostWrite (0x9c, 0);
  const uint32_t is = read32 (gHost.hc, 0x20);
  if ((is & (completion | hostAhit ().fatalMask () | kUfsUicError)) || hostAhit ().unsafe () || hostAsyncRecovering ()) {
    gRootDiagnostic.linkCommand = 0x01;
    gRootDiagnostic.linkResult = 0xffffffffU;
    gRootDiagnostic.linkStatus = is;
    return false;
  }
  hostWrite (0x90, 0x01);
  if (!hostWaitRegister (0x20, completion, completion)) return false;
  const uint32_t code = read32 (gHost.hc, 0x98) & 0xff;
  *value = code ? 0xffff0000U | code : read32 (gHost.hc, 0x9c);
  hostWrite (0x20, completion);
  return !code;
}

// UCCS with a zero result, then follow (UPMS for a power mode change) with HCS.UPMCRS = PWR_LOCAL.
// Linux UIC_CMD_TIMEOUT_DEFAULT: 500 ms per wait.
static inline bool hostResetUic (uint32_t command, uint32_t arg1, uint32_t arg3, uint32_t *value, uint32_t follow,
                                const char **why)
{
  gRootDiagnostic.linkCommand = command;
  gRootDiagnostic.linkResult = 0xffffffff;
  if (!hostWaitRegister (0x30, 8, 8, 500)) { *why = "UIC not ready"; return false; }
  if (hostUicPending (why)) return false;
  const uint32_t completion = ufs_reset::kIsUccs | follow;
  hostWrite (0x20, completion);
  hostWrite (0x94, arg1);
  hostWrite (0x98, 0);
  hostWrite (0x9c, arg3);
  if (hostUicPending (why, completion)) return false;
  hostWrite (0x90, command);
  bool done = hostWaitRegister (0x20, ufs_reset::kIsUccs, ufs_reset::kIsUccs, 500);
  const uint32_t result = gRootDiagnostic.linkResult = read32 (gHost.hc, 0x98) & 0xff;
  if (done && !result && follow && !(read32 (gHost.hc, 0x20) & hostAhit ().fatalMask (true)))
    done = hostWaitRegister (0x20, follow, follow, 500);
  const uint32_t is = read32 (gHost.hc, 0x20);
  const uint32_t hcs = follow ? read32 (gHost.hc, 0x30) : 0;
  if (value) *value = read32 (gHost.hc, 0x9c);
  // PA_PWRMODE can report a power error alongside UH before UPMS arrives.
  // Keep that evidence even if the next HCS sample has returned to LOCAL.
  if (follow && hostAhit ().independentPowerError (hcs)) {
    hostUicFault (is, 0, UfsFault::Link);
    *why = ufsUicPower (hcs) == 4 ? "PA_PWRMODE PWR_ERROR_CAP" : "PA_PWRMODE PWR_FATAL_ERROR";
    return false;
  }
  if (!done) { *why = "UIC command timed out"; return false; }
  if (result) { *why = "UIC command refused"; return false; }
  if (is & hostAhit ().fatalMask (true)) { *why = "fault during a UIC command"; return false; }
  if (follow && ufsUicPower (hcs) != 1) { *why = "power mode change not PWR_LOCAL"; return false; }
  if (hostUicPending (why)) return false;
  hostWrite (0x20, completion);
  return true;
}

static bool hostPeerReady (const char **why, bool restoring = false)
{
  // A local M-PHY state alone cannot establish that the peer is reachable.
  // Read PA_PWRMode at the peer before issuing the first NOP OUT.
  constexpr uint32_t peerAttribute = 0x1571U << 16;
  uint32_t result;
  if (!hostLinkCommand (0x03, peerAttribute, why, &result, restoring)) return false;
  if (!result) return true;
  rootStage ("Hibern8 exit");
  if (!hostLinkCommand (0x18, 0, why, nullptr, restoring) ||
      !hostLinkCommand (0x03, peerAttribute, why, &result, restoring)) return false;
  if (result) {
    *why = "peer silent after Hibern8 exit";
    return false;
  }
  return true;
}

static bool hostWakeLink (const char **why)
{
  gRootDiagnostic.stage = "link state";
  gRootDiagnostic.linkAhit = read32 (gHost.hc, 0x18);
  if (!hostSetAhit (0)) { *why = "auto hibernation disable"; return false; }
  return hostPeerReady (why);
}

static bool hostStartQueue (const char **why, uint64_t resetList = 0)
{
  if (!hostWakeLink (why)) return false;
  // Single-slot polling must not inherit firmware's completion aggregation policy.
  gRootDiagnostic.iacrBefore = read32 (gHost.hc, 0x4c);
  hostWrite (0x4c, 0);
  gRootDiagnostic.iacr = read32 (gHost.hc, 0x4c);
  if (gRootDiagnostic.iacr & 0x80000000U) {
    recordTransport (kIOReturnIOError, 15);
    *why = "interrupt aggregation disable";
    return false;
  }
  const uint64_t list = resetList ? resetList : gUtrlPhys ? gUtrlPhys : gHost.phys;
  hostWrite (0x50, static_cast<uint32_t> (list));
  hostWrite (0x54, static_cast<uint32_t> (list >> 32));
  if (read32 (gHost.hc, 0x50) != uint32_t (list) ||
      read32 (gHost.hc, 0x54) != uint32_t (list >> 32)) {
    recordTransport (kIOReturnIOError, 15);
    *why = "request list address";
    return false;
  }
  gRootDiagnostic.isBefore = read32 (gHost.hc, 0x20);
  if (hostUicPending (why)) return false;
  const uint32_t ack = gRootDiagnostic.isBefore & ~(kUfsHibern8 | kUfsFatalStatus);
  hostWrite (0x20, ack);
  // The acknowledgement can clear UE before its latest DL code was sampled.
  if ((ack & kUfsUicError) && hostCaptureUecdl (ack, true)) {
    hostUicFault (ack, 0, UfsFault::Link);
    recordTransport (kIOReturnIOError, 15);
    *why = "PA_INIT at request list start";
    return false;
  }
  hostWrite (0x60, 1);
  if (!hostWaitRegister (0x60, 1, 1) || !hostWaitRegister (0x30, 3, 3)) {
    recordTransport (kIOReturnTimeout, 15);
    *why = "request list ready";
    return false;
  }
  hostAhit ().awaitingList = false;
  return true;
}
