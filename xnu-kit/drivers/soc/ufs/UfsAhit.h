// SPDX-License-Identifier: BSD-2-Clause-Patent
// UFSHCI AHIT (Auto-Hibernate Idle Timer, offset 0x18) encoder/decoder per JEDEC JESD223.
// Header-only so both NativeUfs (RootPower.h) and host unit tests share the exact implementation.
#pragma once

#include <stdint.h>

// Linux ufshci.h INT_FATAL_ERRORS and UFSHCD_UIC_HIBERN8_MASK. During a
// verified manual interval the UIC command alone consumes UHXS and UHES.
static constexpr uint32_t kUfsFatalStatus = 0x71880U, kUfsHibern8 = 0x60U;
static constexpr uint32_t kUfsUicError = 1U << 2;
static constexpr unsigned kUfsUecdlOffset = 0x3c;

// UFSHCI HCS.UCRDY and UPMCRS (Linux ufshci.h).
static constexpr uint32_t ufsUicPower (uint32_t hcs) { return (hcs >> 8) & 7; }
static constexpr bool ufsUicIdle (uint32_t hcs) { return (hcs & 8) && ufsUicPower (hcs) < 3; }
static constexpr bool ufsUicPowerError (uint32_t power) { return power == 4 || power == 5; }

// HCS.DP and UTRLRDY gate transfers independently of UIC command readiness.
static constexpr bool ufsTransferListReady (uint32_t hcs) { return (hcs & 3U) == 3U; }

enum class UfsFault { None, Timer, Link, Busy };

struct UfsAhit {
  // Transitions and their evidence are serialized by the host lock. IS
  // consumers also run in the primary IRQ and on concurrent polling slots.
  uint32_t requested = 0, before = 0, observed = 0, cleared = 0, pending = 0;
  bool ambiguousManual = false;
  bool awaitingList = false;  // host owner only, between a proven stop and a verified start
  bool listLostAtSubmit = false;  // IRQ owner publishes with recovering, reset owner consumes before HCE stop
  uint64_t savedUecdl = 0;  // bit 32 marks a captured sample, including zero
  uint32_t interval = 0;
  UfsFault fault = UfsFault::None;

  uint32_t active () const { return __atomic_load_n (&interval, __ATOMIC_ACQUIRE); }
  uint64_t uecdlSnapshot () const { return __atomic_load_n (&savedUecdl, __ATOMIC_ACQUIRE); }
  uint32_t uecdl () const { return uint32_t (uecdlSnapshot ()); }
  static constexpr bool validPaInit (uint32_t dl) {
    // UFSHCI UECDL (Linux ufshci.h): error valid (31) and PA_INIT_ERROR (13).
    constexpr uint32_t bits = (1U << 31) | (1U << 13);
    return dl != ~0U && (dl & bits) == bits;
  }
  bool paInit () const { return validPaInit (uecdl ()); }
  // Only the serialized owner reads the clear-on-read register. Diagnostic
  // readers use its atomic snapshot. Recheck only at a distinct handoff;
  // preserve the first raw code unless the new code proves PA_INIT_ERROR.
  template <class Read> bool captureUecdl (uint32_t is, Read readUecdl, bool recheck = false) {
    const uint64_t prior = uecdlSnapshot ();
    const bool knownPaInit = validPaInit (uint32_t (prior));
    if (is == ~0U || !(is & kUfsUicError)) return knownPaInit;
    pending |= kUfsUicError;
    if (knownPaInit || (prior && !recheck)) return knownPaInit;
    const uint32_t dl = readUecdl ();
    const bool newPaInit = validPaInit (dl);
    if (!prior || newPaInit) __atomic_store_n (&savedUecdl, (1ULL << 32) | dl, __ATOMIC_RELEASE);
    return newPaInit;
  }
  void forgetUecdl () {
    __atomic_store_n (&savedUecdl, 0, __ATOMIC_RELEASE);
    pending &= ~kUfsUicError;
  }
  void onHceStop () {
    ambiguousManual = false;
    awaitingList = true;
    if (fault == UfsFault::Busy) fault = UfsFault::None;
    forgetUecdl ();
  }
  void publish (uint32_t value) {
    fault = UfsFault::None;
    ambiguousManual = false;
    __atomic_store_n (&interval, value, __ATOMIC_RELEASE);
  }
  // Rejected transitions fence admission. A pre-issue BUSY still needs
  // a UH event to establish a timer-only failure.
  void reject (UfsFault cause, bool manualAmbiguous = false) {
    fault = (pending & kUfsFatalStatus) || paInit () ? UfsFault::Link : cause;
    ambiguousManual = fault == UfsFault::Timer && manualAmbiguous;
    __atomic_store_n (&interval, ~0U, __ATOMIC_RELEASE);
  }
  // The issued manual command already owns its ambiguous power result.
  bool independentPowerError (uint32_t hcs) const {
    return !ambiguousManual && ufsUicPowerError (ufsUicPower (hcs));
  }
  bool timerOnly (uint32_t is) const {
    is |= pending;
    return fault != UfsFault::Link && !paInit () && !(is & kUfsFatalStatus) && (fault == UfsFault::Timer || (is & kUfsHibern8));
  }
  bool unsafe () const { return active () == ~0U; }
  uint32_t fatalMask (bool recovering = false) const { return kUfsFatalStatus | (active () || recovering ? kUfsHibern8 : 0); }
};

// The queue owner holds its IRQ lock, or the host lock for polled control.
template <class Read, class Write, class CaptureUecdl>
static bool ufsTransferReady (UfsAhit &ahit, Read read, Write write, CaptureUecdl captureUecdl)
{
  if (ahit.unsafe ()) return false;
  const uint32_t active = ahit.active ();
  const uint32_t observed = read (0x18);
  const bool mismatch = observed != active;
  // Even a verified clear of a changed timer needs a new peer proof.
  if (mismatch) {
    ahit.observed = observed;
    write (0x18, 0);
    ahit.cleared = read (0x18);
  }
  // A UH may latch during HCS, or the list may stop during IS. Require
  // readiness on both sides of the status read before release or replay.
  const uint32_t before = read (0x30);
  const uint32_t is = read (0x20);
  ahit.pending |= is & ahit.fatalMask (true);
  const bool paInit = captureUecdl (is);
  const uint32_t after = read (0x30);
  const bool busy = ufsUicPower (before) == 3 || ufsUicPower (after) == 3;
  // With AHIT active, transient PWR_BUSY or !UCRDY without IS/power errors
  // reflects normal autonomous Auto-Hibernate entry/exit (JESD223 7.2.4).
  const bool timer = mismatch || (ahit.pending & kUfsHibern8);
  const bool powerError = ufsUicPowerError (ufsUicPower (before)) || ufsUicPowerError (ufsUicPower (after));
  if (!ufsTransferListReady (before) || !ufsTransferListReady (after) || paInit || powerError ||
      (!active && !timer && (!ufsUicIdle (before) || !ufsUicIdle (after) || busy))) ahit.reject (UfsFault::Link);
  else if (timer || (ahit.pending & ~kUfsUicError)) ahit.reject (UfsFault::Timer);
  else ahit.forgetUecdl ();
  return !ahit.unsafe ();
}

// JEDEC JESD223 UFSHCI AHIT register (0x18):
//   bits [9:0]   AHITV (1..1023, 0 disables auto-hibernate)
//   bits [12:10] TS (timer scale: 0=1us, 1=10us, 2=100us, 3=1ms, 4=10ms, 5=100ms)
// Linux ufshcd / ufs-qcom uses 5 ms (0x0c05) on Qualcomm UFS controllers; allow 1..100000 ms
// so native-ufs-ahit=5 (Issue #17: 1.67 W -> 1.01 W on TB-323FU) encodes cleanly on the 1 ms scale.
static constexpr uint32_t kAhitMinMs = 1, kAhitMaxMs = 100000;

static constexpr uint32_t ufsAhitEncode (uint32_t ms)
{
  return ms < kAhitMinMs || ms > kAhitMaxMs ? 0U :
         ms <= 1023 ? (3U << 10) | ms :
         ms <= 10230 ? (4U << 10) | ((ms + 9) / 10) :
         (5U << 10) | ((ms + 99) / 100);
}

// The idle time an AHIT value stands for, in microseconds (0 for 0 or a reserved scale).
static constexpr uint64_t ufsAhitMicros (uint32_t ahit)
{
  return ((ahit >> 10) & 7) > 5 ? 0 :
         uint64_t (ahit & 0x3ff) * (((ahit >> 10) & 7) == 0 ? 1 : ((ahit >> 10) & 7) == 1 ? 10 : ((ahit >> 10) & 7) == 2 ? 100 :
                                    ((ahit >> 10) & 7) == 3 ? 1000 : ((ahit >> 10) & 7) == 4 ? 10000 : 100000);
}

static_assert (ufsAhitEncode (0) == 0 && ufsAhitEncode (1) == 0xc01 && ufsAhitEncode (5) == 0xc05 &&
               ufsAhitEncode (10) == 0xc0a && ufsAhitEncode (1023) == 0xfff, "1 ms scale");
static_assert (ufsAhitEncode (1024) == 0x1067 && ufsAhitEncode (10230) == 0x13ff, "10 ms scale, rounded up");
static_assert (ufsAhitEncode (10231) == 0x1467 && ufsAhitEncode (100000) == 0x17e8 && ufsAhitEncode (100001) == 0, "100 ms scale");
static_assert (ufsAhitMicros (ufsAhitEncode (5)) == 5000 && ufsAhitMicros (ufsAhitEncode (150)) == 150000 &&
               ufsAhitMicros (ufsAhitEncode (1500)) == 1500000, "round trip");
