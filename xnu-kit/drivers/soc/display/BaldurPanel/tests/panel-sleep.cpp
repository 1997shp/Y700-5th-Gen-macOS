// SPDX-License-Identifier: BSD-2-Clause-Patent
// PanelSleep.h against a small model of the glass, its two links and the controller's engines. The model says what a real panel would
// take amiss: a command while a link is off, a start in the wrong order, an engine that stops while the glass shows pictures.
#include "../PanelSleep.h"
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <vector>

namespace {

int bad;
void check(bool ok, const char *what)
{
    if (!ok) std::printf("BAD: %s\n", what), ++bad;
}

struct Model {
    uint32_t clock = 0, controller[0x190000 / 4] = {}, links[2][0x400 / 4] = {};
    uint8_t memory[64] = {};
    bool engine[2] = {true, true}, shows = true, awake = true, high = true, pictureSent = true;
    unsigned started = baldurpanel::kStartCount, resets = 0, sent = 0, mute = ~0u, muteFor = 0, lineWrites = 0, lineFails = ~0u;
    unsigned startsRefused = 0;   // the engines ignore so many starts
    bool stuck = false, sticks = false;   // sticks: a link that lost a command sends none until its reset
    bool heardAnyway = false;             // a command without an answer has reached the glass
    uint32_t outAt = 0, inAt = 0, flushed = 0;
    std::vector<const char *> amiss;

    Model()
    {
        controller[(0x1f000 + 0xf4) / 4] = 6;
        for (uint32_t link = 0; link < 2; ++link) {
            controller[(0x18e000 + link * 0x1000) / 4] = 1;
            links[link][0x04 / 4] = 0x1f3, links[link][0x3c / 4] = 0x80000000, links[link][0x11c / 4] = 0x23f, links[link][0xac / 4] = 0x10000000;
        }
    }
    void wrong(const char *what) { amiss.push_back(what); }
    static int engineOf(uint32_t at) { return at >= 0x18e000 && at < 0x190000 ? int(at - 0x18e000) / 0x1000 : -1; }

    uint32_t mdp(uint32_t at)
    {
        const int i = engineOf(at);
        if (i >= 0 && (at & 0xfff) == 0x26c) return engine[i];
        if (i >= 0 && (at & 0xfff) == 0xac) return clock / 8;
        return controller[at / 4];
    }
    void mdp(uint32_t at, uint32_t value)
    {
        controller[at / 4] = value;
        if (at == 0x1f000 + 0x18) flushed = value;
        const int i = engineOf(at);
        if (i < 0 || (at & 0xfff)) return;
        if (!value && !stuck && (shows || awake)) wrong("an engine stops under a glass that is awake");
        if (value && !engine[i]) {
            if (startsRefused) { --startsRefused; return; }
            if (!(flushed >> 31) || controller[(0x1f000 + 0x110) / 4] != 6) wrong("an engine starts without a flush");
            if ((links[i][1] & 7) != 3 && (links[i][1] & 3) != 3) wrong("an engine starts before its link sends video");
        }
        engine[i] = value;
    }
    uint32_t dsi(uint32_t link, uint32_t at) { return links[link][at / 4] | (at == 0x110 && pictureSent && engine[link] ? 1u << 16 : 0); }
    void dsi(uint32_t link, uint32_t at, uint32_t value)
    {
        uint32_t &here = links[link][at / 4];
        if (at == 0x110) { here = (value & 0x02220202) | (here & 1 & ~value); return; }
        here = value;
        if (at == 0x118 && value) stuck = false;
        if (at != 0x90 || value != 1) return;
        const uint32_t control = links[link][1], fetch = links[link][0x3c / 4];
        if (!(control & 1) || !(control & 4) || links[link][0x118 / 4]) wrong("a command on a link that cannot send it");
        if (!(fetch >> 28 & 1) || !(fetch >> 26 & 1) || fetch >> 31 || links[link][0x48 / 4] != 0x1000) wrong("a command from the wrong place");
        const unsigned number = link ? sent++ : sent - 1;   // the second link first
        if (stuck) return;
        if (number >= mute && number - mute < muteFor) {
            if (!link && heardAnyway) heard(links[link][0x4c / 4]);
            if (!link) stuck = sticks;
            return;
        }
        links[link][0x110 / 4] |= 1;
        if (!link) heard(links[link][0x4c / 4]);
    }
    void heard(uint32_t length)
    {
        if (!high) return wrong("a command while the glass is in reset");
        if (length > sizeof(memory) || length % 4) return wrong("a command of a wrong length");
        if (memory[2] == 0x39) {
            uint8_t want[baldurpanel::kMostBytes];
            if (awake) wrong("the start on a glass that is awake");
            if (started >= baldurpanel::kStartCount || baldurpanel::packLong(baldurpanel::kStart[started], want) != length || std::memcmp(want, memory, length))
                wrong("not the vendor's start");
            ++started;
            return;
        }
        switch (memory[0]) {
        case 0x28: shows = false; break;
        case 0x10:
            if (shows) wrong("sleep in while it shows");
            awake = false, inAt = clock;
            break;
        case 0x11:
            if (started != baldurpanel::kStartCount) wrong("sleep out before the whole start");
            awake = true, outAt = clock;
            break;
        case 0x29:
            if (!awake || clock - outAt < 105) wrong("display on too early");
            shows = true;
            break;
        default: wrong("an unknown command");
        }
    }
    void us(uint32_t) {}
    void ms(uint32_t n) { clock += n; }
    uint32_t command(const uint8_t *bytes, uint32_t length)
    {
        if (length > sizeof(memory)) wrong("a command that does not fit");
        else std::memcpy(memory, bytes, length);
        return 0x1000;
    }
    bool line(bool level)
    {
        if (lineWrites++ >= lineFails) return false;
        if (!level) shows = awake = false, started = 0, ++resets;
        high = level;
        return true;
    }
    bool lit() const { return shows && awake && engine[0] && engine[1] && started == baldurpanel::kStartCount; }
    bool asFound() const
    {
        for (uint32_t link = 0; link < 2; ++link)
            if (links[link][1] != 0x1f3 || links[link][0x3c / 4] != 0x80000000 || links[link][0x118 / 4]) return false;
        return true;
    }
    void done(const char *what)
    {
        for (const char *one : amiss) std::printf("BAD: %s: %s\n", what, one), ++bad;
        amiss.clear();
    }
};
using Panel = baldurpanel::PanelSleep<Model>;

void nights()
{
    static Model m;
    Panel p(m);
    for (unsigned i = 1; i <= 3; ++i) {
        check(p.down() && !m.shows && !m.awake && !m.engine[0] && !m.engine[1], "it sleeps and nothing is sent");
        check(p.down() && p.sleeps == i, "asked twice, it sleeps once");
        check(p.up() && m.lit() && m.asFound() && m.resets == 2 * i, "it is back from its reset, the links as they were");
        check(p.up(), "asked twice, it is awake");
    }
    check(!p.failures, "without a failed step");
    m.done("nights");
}

// Whichever command nobody answers, on the way down pictures go on, on the way up it comes back with another try.
void unanswered()
{
    for (unsigned lost = 0; lost < 2; ++lost) {
        static Model m;
        m = Model();
        Panel p(m);
        m.mute = lost, m.muteFor = 1;
        check(!p.down() && !p.asleep && m.engine[0] && m.engine[1] && m.shows && m.awake && m.asFound(), "a refused sleep leaves the picture");
        m.done("down");
        check(p.down() && p.up() && m.lit(), "and the next one works");
        m.done("after a refused sleep");
    }
    for (unsigned lost = 0; lost < 2; ++lost) {
        static Model m;
        m = Model();
        Panel p(m);
        m.mute = lost, m.muteFor = 1, m.heardAnyway = true;
        check(!p.down() && m.lit() && m.asFound(), "heard without an answer: it is woken up again");
        m.done("heard");

        m = Model();
        Panel q(m);
        m.mute = lost, m.muteFor = 1, m.heardAnyway = m.sticks = true;
        check(q.down() && q.failures == 1 && !m.engine[0] && !m.engine[1], "a link that stays silent: switched off");
        check(q.up() && m.lit() && m.asFound(), "and started from the reset");
        m.done("silent");
    }
    for (unsigned lost = 0; lost < baldurpanel::kStartCount + 2; ++lost) {
        static Model m;
        m = Model();
        Panel p(m);
        check(p.down(), "down");
        m.mute = m.sent + lost, m.muteFor = 1, m.sticks = true;
        check(p.up() && m.lit() && m.asFound() && p.failures == 1, "a lost command costs one more try");
        m.done("up");
    }
}

void stubborn()
{
    static Model m;
    Panel p(m);
    check(p.down(), "down");
    m.mute = m.sent, m.muteFor = ~0u;
    check(!p.up() && p.asleep && !m.engine[0], "a deaf glass stays off");
    m.muteFor = 0;
    check(p.up() && m.lit(), "and comes back when it hears again");
    m.done("deaf");

    check(p.down(), "down");
    m.lineFails = m.lineWrites;
    const unsigned before = m.sent;
    check(!p.up() && m.sent == before, "without the reset line nothing is sent");
    m.lineFails = ~0u;
    check(p.up() && m.lit(), "and it starts when the line is back");
    m.done("reset line");

    check(p.down(), "down");
    m.startsRefused = 2;
    check(p.up() && m.lit(), "the engines do not start at once");
}

void strange()
{
    const auto refused = [](void (*change)(Model &), const char *what) {
        static Model m;
        m = Model();
        change(m);
        const unsigned before = m.sent;
        Panel p(m);
        check(!p.recognize() && !p.down() && m.sent == before && m.engine[0] == m.engine[1], what);
        m.done(what);
    };
    refused([](Model &m) { m.controller[(0x1f000 + 0xf4) / 4] = 0; }, "no path");
    refused([](Model &m) { m.controller[(0x20000 + 0xf4) / 4] = 4; }, "two paths");
    refused([](Model &m) { m.links[1][1] = 0x1f1; }, "a link without video");
    refused([](Model &m) { m.links[0][1] = ~0u; }, "a link without a clock");
    refused([](Model &m) { m.controller[0x18f000 / 4] = 0; }, "an engine that stands");
}

}  // namespace

int main()
{
    nights();
    unanswered();
    stubborn();
    strange();
    std::printf(bad ? "%d BAD\n" : "panel sleep: ok\n", bad);
    return bad != 0;
}
