// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure integer Q8 1-Euro anti-jitter filter + stationary anchor stabilizer for
// BaldurTouch (Novatek NT36536). Zero floating-point, zero heap allocations,
// host-tested (tests/touch_filter_host.cpp).
//
// Design reference: OPPO Pad Mini v0.3.1 (de3989f) Q8 1-Euro + hover anchor
// stabilizer (minAlpha=72/256, alpha_d=64/256, adaptive speed-based cutoff).
#pragma once
#include <stdint.h>

namespace baldurtouch {

struct TouchFilterSlot {
    bool active = false;
    int32_t xQ8 = 0;      // filtered X in Q8.8 fixed-point
    int32_t yQ8 = 0;      // filtered Y in Q8.8 fixed-point
    int32_t dxQ8 = 0;     // smoothed velocity X in Q8.8 per frame
    int32_t dyQ8 = 0;     // smoothed velocity Y in Q8.8 per frame
    int32_t anchorX = 0;  // stationary hover anchor X (raw panel units)
    int32_t anchorY = 0;  // stationary hover anchor Y (raw panel units)
    bool anchored = false;
};

struct TouchFilter {
    static constexpr uint32_t kMaxSlots = 10u;
    // Q8.8 smoothing constants (out of 256):
    static constexpr int32_t kAlphaD = 64;          // 0.25 derivative smoothing
    static constexpr int32_t kMinAlpha = 72;        // ~0.28 at rest (suppresses 1-2px noise)
    static constexpr int32_t kMaxAlpha = 256;       // 1.00 during fast swipes (0 lag)
    static constexpr int32_t kBetaShift = 3;        // speed sensitivity scaling (0 lag on fast swipes)
    static constexpr int32_t kAnchorRadius = 3;     // deadband radius in panel px when stationary
    static constexpr int32_t kAnchorRelease = 5;    // break anchor once finger moves >= 5 px

    TouchFilterSlot slots[kMaxSlots]{};

    void resetAll() {
        for (uint32_t i = 0; i < kMaxSlots; ++i) slots[i] = TouchFilterSlot{};
    }

    void resetSlot(uint32_t id) {
        if (id < kMaxSlots) slots[id] = TouchFilterSlot{};
    }

    static int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

    // Filter raw (rawX, rawY) for finger slot `id`. On initial contact, snaps
    // immediately (0 latency) and establishes the stationary hover anchor.
    void filter(uint32_t id, int32_t rawX, int32_t rawY, int32_t &outX, int32_t &outY) {
        if (id >= kMaxSlots) {
            outX = rawX;
            outY = rawY;
            return;
        }
        TouchFilterSlot &s = slots[id];
        if (!s.active) {
            s.active = true;
            s.xQ8 = rawX << 8;
            s.yQ8 = rawY << 8;
            s.dxQ8 = 0;
            s.dyQ8 = 0;
            s.anchorX = rawX;
            s.anchorY = rawY;
            s.anchored = true;
            outX = rawX;
            outY = rawY;
            return;
        }

        const int32_t distAnchor = abs32(rawX - s.anchorX) + abs32(rawY - s.anchorY);
        if (s.anchored) {
            if (distAnchor <= kAnchorRadius) {
                outX = s.anchorX;
                outY = s.anchorY;
                return;
            }
            if (distAnchor >= kAnchorRelease) {
                s.anchored = false;
            }
        }

        const int32_t rawXQ8 = rawX << 8;
        const int32_t rawYQ8 = rawY << 8;
        const int32_t instDx = rawXQ8 - s.xQ8;
        const int32_t instDy = rawYQ8 - s.yQ8;

        s.dxQ8 += ((instDx - s.dxQ8) * kAlphaD) >> 8;
        s.dyQ8 += ((instDy - s.dyQ8) * kAlphaD) >> 8;

        const int32_t speedPx = (abs32(s.dxQ8) + abs32(s.dyQ8)) >> 8;
        int32_t alpha = kMinAlpha + (speedPx << kBetaShift);
        if (alpha > kMaxAlpha) alpha = kMaxAlpha;

        s.xQ8 += ((rawXQ8 - s.xQ8) * alpha) >> 8;
        s.yQ8 += ((rawYQ8 - s.yQ8) * alpha) >> 8;

        outX = (s.xQ8 + 128) >> 8;
        outY = (s.yQ8 + 128) >> 8;

        if (!s.anchored && speedPx == 0 && abs32(rawX - outX) <= 1 && abs32(rawY - outY) <= 1) {
            s.anchorX = outX;
            s.anchorY = outY;
            s.anchored = true;
        }
    }
};

}  // namespace baldurtouch
