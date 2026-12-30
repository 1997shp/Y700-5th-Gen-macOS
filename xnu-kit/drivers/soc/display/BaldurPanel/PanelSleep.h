// SPDX-License-Identifier: BSD-2-Clause-Patent
// The sleep of baldur's panel (CSOT, Novatek NT36523, video mode on two DSI links) while macOS's display is off. With the backlight
// alone off, the controller goes on reading a picture from memory at every refresh and the glass goes on showing it to nobody.
//
// Down: display off, sleep in, both timing engines stopped at the end of a picture. Up: the glass from its reset with the vendor's whole
// start, then the engines. "Sleep out" alone brings the picture back but not the touch half of the same chip: its firmware never
// finishes its first scan.
//
// Sources: DSI registers, Linux drivers/gpu/drm/msm/registers/display/dsi.xml (+ 4, as every 6G host has them) and dsi_host.c; engines and
// paths, Linux dpu_hw_intf.c and dpu_hw_ctl.c; reset sequence, start and times, this tablet's device tree,
// mdss_dsi_baldur_nt36523_csot_3k_dsc_vid (qcom,mdss-dsi-reset-sequence, qcom,mdss-dsi-on-command).
//
// No register is touched here but through Io, so that tests/panel-sleep.cpp can take the place of the hardware:
//   uint32_t mdp(at), void mdp(at, value); uint32_t dsi(link, at), void dsi(link, at, value); void us(n), void ms(n)
//   uint32_t command(bytes, length): puts them where the links can read them, returns that address; bool line(high): the glass's reset
#pragma once
#include <stdint.h>

namespace baldurpanel {

struct LineStep { uint8_t high, ms; };
constexpr LineStep kLineSteps[] = {{0, 11}, {1, 1}, {0, 3}, {1, 10}};

struct StartCommand { uint8_t length, bytes[17]; };
constexpr StartCommand kStart[] = {
    {2, {0xff, 0x23}}, {2, {0xfb, 0x01}}, {2, {0x89, 0xa4}},   // 0xff: the page of registers; 0xfb 1: keep what is not written
    {2, {0xff, 0xe0}}, {2, {0xfb, 0x01}}, {2, {0xbb, 0x00}},
    {2, {0xff, 0xf0}}, {2, {0xfb, 0x01}}, {2, {0xe6, 0x02}},
    {2, {0xff, 0x27}}, {2, {0xfb, 0x01}}, {2, {0xd0, 0x33}}, {2, {0xd1, 0x05}}, {2, {0xde, 0x43}}, {2, {0xdf, 0x02}},
    {2, {0xff, 0x10}}, {2, {0xfb, 0x01}},
    {10, {0x3b, 0x03, 0x4e, 0x1a, 0x04, 0x04, 0x01, 0x80, 0x36, 0x36}},
    {2, {0x60, 0x00}}, {3, {0x90, 0x03, 0x00}},
    {17, {0x91, 0xab, 0xa8, 0x00, 0x14, 0xd2, 0x00, 0x00, 0x00, 0x01, 0xb9, 0x00, 0x06, 0x05, 0x7a, 0x05, 0xb8}},   // DSC
    {3, {0x92, 0x10, 0xe0}}, {3, {0xb2, 0x91, 0x80}}, {2, {0xb3, 0x40}},
};
constexpr unsigned kStartCount = sizeof(kStart) / sizeof(kStart[0]);

// A long write as the links read it from memory: length, type 0x39, "long and the last one", the bytes, filled up to whole words.
inline uint32_t packLong(const StartCommand &command, uint8_t *out)
{
    const uint32_t whole = (4u + command.length + 3u) & ~3u;
    out[0] = command.length, out[1] = 0, out[2] = 0x39, out[3] = 0xc0;
    for (uint32_t i = 4; i < whole; ++i) out[i] = i - 4 < command.length ? command.bytes[i - 4] : 0xff;
    return whole;
}
constexpr uint32_t kMostBytes = (4 + sizeof(StartCommand::bytes) + 3) & ~3u;

template <class Io> class PanelSleep {
public:
    explicit PanelSleep(Io &with) : io(with) {}
    bool asleep = false;
    const char *failed = nullptr;   // the last step that did not work out
    uint32_t failures = 0, sleeps = 0;

    // As the boot loader left it: one path feeds both engines, both run, both links send video. Up goes back to exactly this.
    bool recognize()
    {
        uint32_t paths = 0;
        for (uint32_t i = 0; i < kPaths; ++i)
            if (io.mdp(kPath + i * kPathStep + kPathEngines) & kBothEngines) path = kPath + i * kPathStep, ++paths;
        if (paths != 1) return fail("not one path feeds the panel");
        for (uint32_t link = 0; link < 2; ++link) {
            found[link] = {io.dsi(link, kControl), io.dsi(link, kClocks), io.dsi(link, kFetch), io.dsi(link, kLanes)};
            if (found[link].control == ~0u || (found[link].control & kVideoOn) != kVideoOn) return fail("a link does not send video");
            if (!(io.mdp(kEngine[link]) & 1)) return fail("an engine does not run");
        }
        return known = true;
    }

    // false: the panel shows pictures as before. true with a failed step: it had to be switched off, up() starts it anew.
    bool down()
    {
        if (asleep) return true;
        if (!known && !recognize()) return false;
        if (!send(kDisplayOff, true)) return back("display off", false);
        io.ms(kDisplayOffMs);
        if (!send(kSleepIn, true)) return back("sleep in", true);
        io.ms(kSleepMs);
        for (const uint32_t at : kEngine) io.mdp(at, 0);
        if (!settled(false)) {
            for (const uint32_t at : kEngine) io.mdp(at, 1);
            return back("an engine does not stop", true);
        }
        return stop();
    }

    // false: no pictures, and the next call starts the glass anew.
    bool up()
    {
        for (uint32_t tries = 0; asleep && tries < kWakeTries; ++tries) {
            if (tries) reset();
            for (uint32_t link = 0; link < 2; ++link) {
                io.dsi(link, kClocks, found[link].clocks);
                io.dsi(link, kLanes, found[link].lanes);
                io.dsi(link, kControl, (found[link].control & ~kVideoMode) | kEnabled | kCommandMode);
            }
            io.us(kLinkUs);
            if (const char *what = start()) {
                (void)fail(what);
                continue;
            }
            for (uint32_t link = 0; link < 2; ++link) io.dsi(link, kControl, found[link].control & ~kEnginesOn);
            io.us(kLinkUs);
            restore();
            io.mdp(path + kEngineFlush, kBothEngines);
            io.mdp(path + kFlush, io.mdp(path + kFlush) | kFlushEngines | kFlushPath);
            for (const uint32_t at : kEngine) io.mdp(at, 1);
            if (settled(true)) asleep = false;
            else {
                (void)fail("the engines do not start");
                for (const uint32_t at : kEngine) io.mdp(at, 0);
                (void)settled(false);
            }
        }
        return !asleep;
    }

private:
    struct Link { uint32_t control, clocks, fetch, lanes; };
    static constexpr uint32_t kEngine[2] = {0x18e000, 0x18f000}, kEngineStatus = 0x26c, kEngineFrames = 0xac, kBothEngines = 6;   // INTF 1, 2
    static constexpr uint32_t kPath = 0x1f000, kPathStep = 0x1000, kPaths = 6, kPathEngines = 0xf4, kFlush = 0x18, kEngineFlush = 0x110;   // CTL
    static constexpr uint32_t kFlushEngines = 1u << 31, kFlushPath = 1u << 17;
    static constexpr uint32_t kControl = 0x04, kFetch = 0x3c, kFetchFrom = 0x48, kFetchBytes = 0x4c, kTrigger = 0x90, kLanes = 0xac,
                              kEvents = 0x110, kReset = 0x118, kClocks = 0x11c;                                                  // DSI
    static constexpr uint32_t kEnabled = 1, kVideoMode = 2, kCommandMode = 4, kEnginesOn = 7, kVideoOn = 3;                      // kControl
    static constexpr uint32_t kLowPower = 1u << 26, kFromMemory = 1u << 28, kBroadcast = 1u << 31;                               // kFetch
    static constexpr uint32_t kSent = 1, kPictureSent = 1u << 16, kMasks = 0x02220202;   // kEvents: the masks stay, a 1 clears an event
    // MIPI DCS 1.3: set_display_off, set_display_on, enter_sleep_mode, exit_sleep_mode (Linux include/video/mipi_display.h).
    static constexpr uint32_t kDisplayOff = 0x28, kDisplayOn = 0x29, kSleepIn = 0x10, kSleepOut = 0x11;
    // 50 ms: three pictures at 60 Hz. 120 ms: the most MIPI DCS allows a panel for either way (exit_sleep_mode, enter_sleep_mode).
    static constexpr uint32_t kDisplayOffMs = 50, kSleepMs = 120;
    // The waits behind 0x11 and 0x29 in the device tree's qcom,mdss-dsi-on-command.
    static constexpr uint32_t kSleepOutMs = 105, kDisplayOnMs = 40;
    // Linux dsi_host.c: DSI_RESET_TOGGLE_DELAY_MS 20 (dsi_sw_reset). 200 us for a link after its settings: ours, msm_dsi_host_reset_phy gives 100.
    static constexpr uint32_t kResetMs = 20, kLinkUs = 200, kWakeTries = 3;
    // For the end of a picture: 40 ms, one lasts 17 at 60 Hz.
    static constexpr uint32_t kPictureTries = 400, kPictureUs = 100;
    // Linux dsi_host.c waits 200 ms for a command and 70 for the end of video (dsi_cmds2buf_tx, dsi_wait4video_done); 120 is in between.
    static constexpr uint32_t kSentTries = 120, kSentMs = 1, kSettleTries = 120, kSettleMs = 1;

    Io &io;
    Link found[2] = {};
    uint32_t path = 0;
    bool known = false;

    bool fail(const char *what) { failed = what; ++failures; return false; }

    const char *start()
    {
        for (const LineStep &step : kLineSteps) {
            if (!io.line(step.high)) return "reset line";
            io.ms(step.ms);
        }
        uint8_t bytes[kMostBytes];
        for (const StartCommand &command : kStart)
            if (!send(bytes, packLong(command, bytes), false)) return "start";
        if (!send(kSleepOut, false)) return "sleep out";
        io.ms(kSleepOutMs);
        if (!send(kDisplayOn, false)) return "display on";
        io.ms(kDisplayOnMs);
        return nullptr;
    }

    bool send(uint32_t what, bool whileVideo)
    {
        const uint8_t bytes[4] = {uint8_t(what), 0, 0x05, 0x80};   // command, no parameter, type, "the last one"
        return send(bytes, sizeof(bytes), whileVideo);
    }

    // To both halves of the glass, the second link first (Linux dsi_manager.c).
    bool send(const uint8_t *bytes, uint32_t length, bool whileVideo)
    {
        const uint32_t from = io.command(bytes, length);
        for (uint32_t link = 0; link < 2; ++link) {
            io.dsi(link, kFetch, (io.dsi(link, kFetch) & ~kBroadcast) | kFromMemory | kLowPower);
            io.dsi(link, kControl, io.dsi(link, kControl) | kEnabled | kCommandMode);
            io.dsi(link, kEvents, (io.dsi(link, kEvents) & kMasks) | kSent | kPictureSent);
        }
        for (uint32_t i = 0; whileVideo && i < kPictureTries && !(io.dsi(0, kEvents) & kPictureSent); ++i) io.us(kPictureUs);
        for (uint32_t link = 2; link-- > 0;) {
            io.dsi(link, kFetchFrom, from);
            io.dsi(link, kFetchBytes, length);
            io.dsi(link, kTrigger, 1);
        }
        uint32_t done = 0;
        for (uint32_t i = 0; i < kSentTries && done != 3; ++i) {
            for (uint32_t link = 0; link < 2; ++link)
                if (const uint32_t events = io.dsi(link, kEvents); !(done & 1u << link) && (events & kSent)) {
                    io.dsi(link, kEvents, (events & kMasks) | kSent);
                    done |= 1u << link;
                }
            if (done != 3) io.ms(kSentMs);
        }
        return done == 3;
    }

    bool settled(bool on)
    {
        const uint32_t first = io.mdp(kEngine[0] + kEngineFrames);
        for (uint32_t i = 0; i < kSettleTries; ++i) {
            const uint32_t one = io.mdp(kEngine[0] + kEngineStatus) & 1, two = io.mdp(kEngine[1] + kEngineStatus) & 1;
            if (on ? one && two && io.mdp(kEngine[0] + kEngineFrames) != first : !one && !two) return true;
            io.ms(kSettleMs);
        }
        return false;
    }

    void reset()
    {
        for (uint32_t link = 0; link < 2; ++link) io.dsi(link, kClocks, found[link].clocks), io.dsi(link, kReset, 1);
        io.ms(kResetMs);
        for (uint32_t link = 0; link < 2; ++link) io.dsi(link, kReset, 0);
    }

    void restore()
    {
        for (uint32_t link = 0; link < 2; ++link) io.dsi(link, kFetch, found[link].fetch), io.dsi(link, kControl, found[link].control);
    }

    // Nothing is sent any more, and the links' command engines forget what they were at.
    bool stop()
    {
        for (uint32_t link = 0; link < 2; ++link) io.dsi(link, kControl, found[link].control & ~kEnginesOn);
        reset();
        ++sleeps;
        return asleep = true;
    }

    // The glass may have heard some of it: it is told to wake up, and video goes on. If it does not answer to that either, nobody knows
    // what it shows, and only a start from its reset helps.
    bool back(const char *what, bool mayBeAsleep)
    {
        (void)fail(what);
        bool heard = true;
        if (mayBeAsleep) heard = send(kSleepOut, true), io.ms(kSleepMs);
        if (heard && send(kDisplayOn, true)) {
            restore();
            return false;
        }
        for (const uint32_t at : kEngine) io.mdp(at, 0);
        (void)settled(false);
        return stop();
    }
};

}  // namespace baldurpanel
