// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>
#include "DisplayHold.h"
#include "GopCompose.h"

namespace {
using namespace gopcompose;

struct WaitModel {
  std::vector<uint32_t> rings;
  std::vector<uint32_t> holdFences;
  std::vector<uint32_t> waitedFences;
  bool forceTimeout = false;

  bool run(const Job &job, const DisplayHoldTracker &tracker)
  {
    bool covered = false;
    return readable(job, [&](const void *provider, uint64_t watermark) {
      assert(provider == &tracker);
      if (forceTimeout || !tracker.drained(watermark))
        return false;
      DisplayHoldFence fences[kDisplayHoldMaxRings]{};
      uint32_t count = 0;
      tracker.collectFences(watermark, fences, &count);
      for (uint32_t i = 0; i < count; ++i) {
        rings.push_back(fences[i].ring);
        holdFences.push_back(static_cast<uint32_t>(fences[i].seqno));
      }
      return true;
    }, [&](const void *provider, uint32_t fence) {
      assert(provider == &tracker);
      waitedFences.push_back(fence);
      return true;
    }, covered);
  }
};

Job select(Pipeline &pipe, unsigned layer, const void *surface, const GpuDependency &gpu)
{
  SwapLayers swap{};
  swap.mask = 1u << layer;
  swap.surface[layer] = surface;
  LayerChange change;
  return pipe.swapJob(swap, gpu.fenced, gpu.fence, false, &change, gpu);
}
} // namespace

int main()
{
  {
    DisplayHoldTracker tracker;
    Pipeline pipe;
    Slot slot;
    Job displaced;
    int base = 0, cursor = 0, nextBase = 0;
    assert(offer(slot, select(pipe, 0, &base, {&tracker, 9, 0, false, false}), &displaced) == Offer::Taken);
    assert(offer(slot, select(pipe, 1, &cursor, {&tracker, 4, 0, false, false}), &displaced) == Offer::Merged);
    assert(slot.job.reads[0].gpu.hold == 9 && slot.job.reads[1].gpu.hold == 4);
    assert(offer(slot, select(pipe, 0, &nextBase, {&tracker, 14, 0, false, false}), &displaced) == Offer::Merged);
    assert(slot.job.reads[0].gpu.hold == 14 && slot.job.reads[1].gpu.hold == 4);
  }

  {
    DisplayHoldTracker tracker;
    Pipeline pipe;
    int renderer = 0, surface = 0;
    const uint64_t t1 = tracker.take(&renderer, 88);
    tracker.noteSubmit(88, 0, 220);
    tracker.noteSubmit(88, 1, 7);
    assert(tracker.end(&renderer, 88, t1));
    const uint64_t t2 = tracker.take(&renderer, 88);
    const auto snap = tracker.snapshot();
    assert(snap.watermark == t2);
    const Job job = select(pipe, 0, &surface, {&tracker, snap.watermark, 221, true, false});

    WaitModel before;
    assert(!before.run(job, tracker));
    assert(before.holdFences.empty() && before.waitedFences == std::vector<uint32_t>{221});
    assert(tracker.end(&renderer, 88, t2) && tracker.drained(snap.watermark));
    WaitModel after;
    assert(after.run(job, tracker));
    assert((after.rings == std::vector<uint32_t>{0, 1}));
    assert((after.holdFences == std::vector<uint32_t>{220, 7}));
    assert(after.waitedFences == std::vector<uint32_t>{221});
  }

  {
    // The production accelerator exposes a fence without a display-hold endpoint.
    DisplayHoldTracker tracker;
    Pipeline pipe;
    int surface = 0;
    const auto snap = tracker.snapshot();
    assert(snap.watermark == 0);
    const auto job = select(pipe, 0, &surface, {&tracker, 0, 55, true, false});
    WaitModel model;
    assert(model.run(job, tracker));
    assert(model.holdFences.empty() && model.waitedFences == std::vector<uint32_t>{55});
  }

  {
    DisplayHoldTracker tracker;
    Pipeline pipe;
    int renderer = 0, surface = 0;
    for (uint32_t i = 0; i < kDisplayHoldCapacityPerClient; ++i)
      assert(tracker.take(&renderer, 88) != 0);
    assert(tracker.take(&renderer, 88) == 0);
    const auto snap = tracker.snapshot();
    assert(snap.watermark != 0);
    const auto job = select(pipe, 0, &surface, {&tracker, snap.watermark, 0, false, false});
    WaitModel model;
    model.forceTimeout = true;
    assert(!model.run(job, tracker));
    Job retry;
    assert(pipe.retryJob(true, &retry) && !model.run(retry, tracker));
    assert(pipe.forcedRefreshJob(&retry) && !model.run(retry, tracker));
  }

  std::printf("display-hold host tests passed (4 cases)\n");
  return 0;
}
