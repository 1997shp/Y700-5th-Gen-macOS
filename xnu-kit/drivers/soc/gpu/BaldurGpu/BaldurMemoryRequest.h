// SPDX-License-Identifier: BSD-2-Clause-Patent
// The processors' own request for memory speed on the buses MC0 (memory) and SH0 (last-level cache). The boot chain leaves 3187 MHz there and nothing
// after it names the two again. RPMh keeps the largest request of all masters: the GPU's, the panel's and the storage's are their own and stay.
#pragma once
#include <stdint.h>

namespace baldur_memory {

struct Request { uint32_t memory, cache; };                                     // BCM command words: commit, valid, average << 14, peak
constexpr Request kBoot = {0x6119e3b3u, 0x600029fbu};                           // the boot chain's word for MC0; SH0's is worked out from its 806 MHz
constexpr Request kDark = {3u << 29 | 1024u << 14 | 1024u, 3u << 29 | 1024u << 14 | 1024u};     // 1024 units each: 547 MHz

enum class Display : uint8_t { none, unknown, lit, off };                       // unknown: it has not been switched yet

// There is a display, and every one of them is off.
template <unsigned N> constexpr bool allOff(const Display (&displays)[N])
{
    bool any = false;
    for (const Display d : displays) {
        if (d == Display::lit || d == Display::unknown) return false;
        any |= d == Display::off;
    }
    return any;
}

}  // namespace baldur_memory
