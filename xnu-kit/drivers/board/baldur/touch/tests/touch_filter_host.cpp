// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "TouchFilter.h"
#include <assert.h>
#include <stdio.h>

int main() {
    baldurtouch::TouchFilter f;
    int32_t ox = 0, oy = 0;

    // 1. First touch snaps immediately with zero lag.
    f.filter(0, 500, 800, ox, oy);
    assert(ox == 500 && oy == 800);

    // 2. Stationary hover jitter (+/- 1..2 px) stays locked to anchor.
    for (int i = 0; i < 20; ++i) {
        const int32_t jx = 500 + ((i & 1) ? 1 : -1);
        const int32_t jy = 800 + ((i & 2) ? 1 : -1);
        f.filter(0, jx, jy, ox, oy);
        assert(ox == 500 && oy == 800);
    }

    // 3. Fast swipe releases anchor immediately and tracks with minimal lag.
    f.filter(0, 540, 800, ox, oy);
    assert(ox > 505);
    f.filter(0, 600, 800, ox, oy);
    assert(ox >= 580);
    f.filter(0, 660, 800, ox, oy);
    assert(ox >= 655);

    // 4. Lift & re-touch resets cleanly without ghosting from previous slot position.
    f.resetSlot(0);
    f.filter(0, 120, 240, ox, oy);
    assert(ox == 120 && oy == 240);

    printf("touch_filter_host: PASS\n");
    return 0;
}
