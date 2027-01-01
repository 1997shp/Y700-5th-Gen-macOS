// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro @ 2438556c77c90c22c7b76e57eb8b40c44b35f1af, package/NativeUfs/TransferPoll.h
// leozhang, 2026-11-18: video: dispose output surface references without stopping the task client
// Single-slot completion policy. Port supplies ordered MMIO, invalidate-only
// descriptor reads, a monotonic deadline and bounded pacing. No resubmission.
#pragma once
#include <stdint.h>

enum class UfsTransferEnd { Completed, Fatal, Timeout };
struct UfsTransferPoll {
  uint32_t polls = 0, doorbellSeen = 0, interruptSeen = 0, ocs = 15;
};

template <class Port>
static UfsTransferEnd pollUfsTransfer(Port &port, UfsTransferPoll &state, uint32_t fatalMask)
{
  state.ocs = 15;
  for (;;) {
    ++state.polls;
    uint32_t doorbell = port.doorbell();
    state.doorbellSeen |= doorbell;
    state.interruptSeen |= port.interrupt();
    if (!(doorbell & 1)) {
      const uint32_t ocs = port.completedOcs();
      // A zero doorbell alone does not prove that this command was accepted.
      // Also allow a completion so fast that software never observes DB=1.
      if (ocs < 15) {
        state.ocs = ocs;
        state.interruptSeen |= port.interrupt();
      }
    }
    if (state.interruptSeen & fatalMask) return UfsTransferEnd::Fatal;
    if (state.ocs != 15) return UfsTransferEnd::Completed;
    if (port.expired()) return UfsTransferEnd::Timeout;
    port.delay();
  }
}
