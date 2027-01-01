// SPDX-License-Identifier: BSD-2-Clause-Patent
// Root start runs before publication. A failed IRQ recovery has a final
// cause of its own, even if AHIT still holds the pre-reset evidence.
static UfsFault hostStartupFault (bool transportFailure = true)
{
  if (!transportFailure || !gHost.lock) return UfsFault::None;
  IOLockLock (gHost.lock);
  const bool timerOnly = hostAsyncDown () ? gPower.timerFailed : hostAhit ().timerOnly (0);
  IOLockUnlock (gHost.lock);
  return timerOnly ? UfsFault::Timer : UfsFault::None;
}

static void rootDiagnosticFailure (const char *reason, UfsFault cause)
{
  // The boot page needs a reason even with detailed diagnostics disabled.
  native_ufs_root_failure = reason;
  IOLog ("NativeUfs: FAILED at %s: %s\n", gRootDiagnostic.stage ? gRootDiagnostic.stage : "?", reason ? reason : "?");
  if (!gRootDiagnosticEnabled) return;
  static char text[2500];
  formatUfsRootDiagnostics (text, sizeof (text), gRootDiagnostic, reason);
  IOLog ("%s\n", text);
  if (cause == UfsFault::Timer) return;
  // Allow the console mailbox to capture the dump before panic (NativeUfs.cpp at 11b7c9a).
  IOSleep (200);
  panic ("%s", text);
}
