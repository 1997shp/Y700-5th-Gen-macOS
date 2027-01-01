// SPDX-License-Identifier: BSD-2-Clause-Patent
// This code is included only by the BALDUR_TEST_HARNESS entry point.
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <mach-o/dyld.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

extern char **environ;

enum {
    BaldurFixtureCommandFD = 170,
    BaldurFixtureReplyFD = 171,
    BaldurFixtureTrialCount = 30,
};

static const uint32_t BaldurFixturePipeMagic = 0x57533038;

typedef struct {
    uint32_t magic;
    pid_t supervisor;
    char role;
} BaldurFixtureHello;

typedef struct {
    uint32_t serial;
    char kind;
    pid_t peer;
    double deadline;
} BaldurFixtureCommand;

typedef struct {
    uint32_t serial;
    bool ok;
    unsigned int focusChanges;
    double eventTime;
    NSInteger windowNumber;
} BaldurFixtureReply;

typedef struct {
    pid_t pid;
    int commandFD;
    int replyFD;
    uint32_t serial;
    int waitStatus;
    int waitError;
    bool reaped;
} BaldurFixtureChild;

static volatile sig_atomic_t BaldurFixtureInterrupted;

static void BaldurFixtureInterrupt(int signalNumber) {
    BaldurFixtureInterrupted = signalNumber;
}

static double BaldurFixtureNow(void) {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000000000.0;
}

static void BaldurFixtureEmit(NSDictionary *row) {
    NSData *data = [NSJSONSerialization dataWithJSONObject:row options:NSJSONWritingSortedKeys error:NULL];
    if (data) {
        fwrite(data.bytes, 1, data.length, stdout);
        fputc('\n', stdout);
        fflush(stdout);
    }
}

static BOOL BaldurFixtureWrite(int fd, const void *bytes, size_t size) {
    ssize_t written;
    do {
        written = write(fd, bytes, size);
    } while (written < 0 && errno == EINTR && !BaldurFixtureInterrupted);
    return written == (ssize_t)size;
}

static void BaldurFixtureClose(int *fd) {
    if (*fd >= 0) close(*fd);
    *fd = -1;
}

static BOOL BaldurFixtureMakePipe(int fds[2]) {
    return pipe(fds) == 0 &&
           fcntl(fds[0], F_SETFD, FD_CLOEXEC) == 0 &&
           fcntl(fds[1], F_SETFD, FD_CLOEXEC) == 0 &&
           fcntl(fds[1], F_SETNOSIGPIPE, 1) == 0;
}

static BOOL BaldurFixtureIsPipeEnd(int fd, int accessMode) {
    struct stat status;
    int flags = fcntl(fd, F_GETFL);
    return flags >= 0 && (flags & O_ACCMODE) == accessMode &&
           fstat(fd, &status) == 0 && S_ISFIFO(status.st_mode);
}

@interface BaldurFixtureButton : NSButton
@end

@implementation BaldurFixtureButton
- (BOOL)acceptsFirstResponder { return YES; }
@end

static void BaldurFixturePump(double seconds) {
    if (CFRunLoopRunInMode(kCFRunLoopDefaultMode, seconds, false) == kCFRunLoopRunFinished) {
        usleep((useconds_t)(seconds * 1000000));
    }
    for (;;) {
        NSEvent *event = [NSApp nextEventMatchingMask:NSEventMaskAny
                                            untilDate:NSDate.distantPast
                                               inMode:NSDefaultRunLoopMode
                                              dequeue:YES];
        if (!event) break;
        [NSApp sendEvent:event];
    }
}

static BOOL BaldurFixtureTargetIsKey(NSWindow *window) {
    return NSApp.isActive && window.isKeyWindow && window.isVisible;
}

static BOOL BaldurFixtureSetResponder(NSWindow *window, NSTextField *text, BaldurFixtureButton *button,
                                      char kind, unsigned int *focusChanges) {
    BOOL wasFocused = kind == 't' ? text.currentEditor != nil : window.firstResponder == button;
    NSView *view = kind == 't' ? text : button;
    BOOL focused = BaldurFixtureTargetIsKey(window) && [window makeFirstResponder:view] &&
                   (kind == 't' ? text.currentEditor != nil : window.firstResponder == button);
    if (focused && !wasFocused) {
        ++*focusChanges;
        NSAccessibilityPostNotification(NSApp, NSAccessibilityFocusedUIElementChangedNotification);
    }
    return focused;
}

static BOOL BaldurFixtureEnsureActivationPolicy(NSApplication *application, NSApplicationActivationPolicy policy) {
    // AppKit can return NO when the application already has the requested policy.
    return application.activationPolicy == policy || [application setActivationPolicy:policy];
}

static int BaldurFixtureTarget(BaldurOskFixtureChildRole role) {
    [NSApplication sharedApplication];
    if (!BaldurFixtureEnsureActivationPolicy(NSApp, NSApplicationActivationPolicyRegular)) return 2;
    [NSApp finishLaunching];

    NSWindow *window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0, 0, 365, 174)
                                                  styleMask:NSWindowStyleMaskTitled
                                                    backing:NSBackingStoreBuffered
                                                      defer:NO];
    window.title = role == kBaldurOskFixtureChildOne ? @"Baldur WS08 Target A" : @"Baldur WS08 Target B";
    window.restorable = NO;
    window.releasedWhenClosed = NO;
    NSTextField *text = [[NSTextField alloc] initWithFrame:NSMakeRect(20, 105, 325, 30)];
    text.editable = YES;
    text.placeholderString = @"Baldur WS08 editable field";
    text.accessibilityIdentifier = @"BaldurFixtureText";
    BaldurFixtureButton *button = [[BaldurFixtureButton alloc] initWithFrame:NSMakeRect(20, 45, 160, 32)];
    button.title = @"Baldur WS08 button";
    button.bezelStyle = NSBezelStyleRounded;
    button.accessibilityIdentifier = @"BaldurFixtureButton";
    [window.contentView addSubview:text];
    [window.contentView addSubview:button];
    window.initialFirstResponder = button;
    [window center];
    NSPoint initialOrigin = window.frame.origin;
    BOOL moved = NO;

    BaldurFixtureReply reply = {.ok = true};
    if (!BaldurFixtureWrite(BaldurFixtureReplyFD, &reply, sizeof(reply))) return 2;
    const double deadline = BaldurFixtureNow() + 25 * 60;
    int status = 0;
    BOOL stopped = NO;
    while (!stopped && BaldurFixtureNow() < deadline) {
        @autoreleasepool {
            struct pollfd source = {.fd = BaldurFixtureCommandFD, .events = POLLIN};
            if (poll(&source, 1, 0) > 0) {
                BaldurFixtureCommand command;
                ssize_t length = read(source.fd, &command, sizeof(command));
                if (length == 0) break;
                if (length != sizeof(command)) {
                    status = 2;
                    break;
                }
                double now = BaldurFixtureNow();
                if (command.kind == 'q') break;
                reply = (BaldurFixtureReply){.serial = command.serial, .ok = true, .eventTime = now};
                if (now >= fmin(command.deadline, deadline)) {
                    reply.ok = false;
                    if (!BaldurFixtureWrite(BaldurFixtureReplyFD, &reply, sizeof(reply))) {
                        status = 2;
                        break;
                    }
                    continue;
                }
                switch (command.kind) {
                    case 'a': {
                        [window makeKeyAndOrderFront:nil];
                        if (command.peer > 0) {
                            NSRunningApplication *source =
                                [NSRunningApplication runningApplicationWithProcessIdentifier:command.peer];
                            if (!source || ![NSRunningApplication.currentApplication activateFromApplication:source options:0]) {
                                reply.ok = false;
                                break;
                            }
                        } else {
                            [NSApp activate];
                        }
                        double activationDeadline = fmin(command.deadline, deadline);
                        while (!BaldurFixtureTargetIsKey(window) && BaldurFixtureNow() < activationDeadline) {
                            BaldurFixturePump(0.010);
                        }
                        reply.ok = BaldurFixtureTargetIsKey(window);
                        reply.windowNumber = window.windowNumber;
                        break;
                    }
                    case 'y': {
                        NSRunningApplication *peer = [NSRunningApplication runningApplicationWithProcessIdentifier:command.peer];
                        reply.ok = peer != nil && command.peer != getpid();
                        if (reply.ok) [NSApp yieldActivationToApplication:peer];
                        break;
                    }
                    case 't':
                    case 'b':
                        reply.ok = BaldurFixtureSetResponder(window, text, button, command.kind, &reply.focusChanges);
                        break;
                    case 'f':
                        reply.ok = BaldurFixtureSetResponder(window, text, button, 't', &reply.focusChanges) &&
                                   BaldurFixtureSetResponder(window, text, button, 'b', &reply.focusChanges);
                        break;
                    case 'm': {
                        NSText *editor = text.currentEditor;
                        if (!BaldurFixtureTargetIsKey(window) || !editor) {
                            reply.ok = false;
                            break;
                        }
                        NSPoint oldOrigin = window.frame.origin;
                        moved = !moved;
                        [window setFrameOrigin:NSMakePoint(initialOrigin.x + (moved ? 36 : 0), initialOrigin.y)];
                        reply.ok = BaldurFixtureTargetIsKey(window) && text.currentEditor == editor &&
                                   !NSEqualPoints(oldOrigin, window.frame.origin);
                        break;
                    }
                    default:
                        reply.ok = false;
                        status = 2;
                        stopped = YES;
                        break;
                }
                if (stopped) break;
                if (!BaldurFixtureWrite(BaldurFixtureReplyFD, &reply, sizeof(reply))) {
                    status = 2;
                    break;
                }
            }
            BaldurFixturePump(0.010);
        }
    }
    [window close];
    return BaldurFixtureNow() >= deadline ? 124 : status;
}

static int BaldurFixtureReadChildHello(void) {
    if (!BaldurFixtureIsPipeEnd(BaldurFixtureCommandFD, O_RDONLY) ||
        !BaldurFixtureIsPipeEnd(BaldurFixtureReplyFD, O_WRONLY)) return 2;
    struct pollfd source = {.fd = BaldurFixtureCommandFD, .events = POLLIN};
    BaldurFixtureHello hello;
    if (poll(&source, 1, 2000) != 1 || !(source.revents & POLLIN) ||
        read(source.fd, &hello, sizeof(hello)) != sizeof(hello) ||
        hello.magic != BaldurFixturePipeMagic || hello.supervisor <= 1 || hello.supervisor != getppid()) return 2;
    BaldurOskFixtureChildRole role = baldur_osk_fixture_child_role(hello.role);
    return role == kBaldurOskFixtureNoChild ? 2 : BaldurFixtureTarget(role);
}

static BOOL BaldurFixtureSpawn(BaldurFixtureChild *child, char role) {
    char executable[PATH_MAX];
    uint32_t size = sizeof(executable);
    if (_NSGetExecutablePath(executable, &size) != 0) return NO;

    int input[2] = {-1, -1}, output[2] = {-1, -1};
    posix_spawn_file_actions_t actions = NULL;
    posix_spawnattr_t attributes = NULL;
    BOOL launched = NO;
    if (BaldurFixtureMakePipe(input) && BaldurFixtureMakePipe(output) &&
        posix_spawn_file_actions_init(&actions) == 0 && posix_spawnattr_init(&attributes) == 0 &&
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_CLOEXEC_DEFAULT) == 0 &&
        posix_spawn_file_actions_adddup2(&actions, input[0], BaldurFixtureCommandFD) == 0 &&
        posix_spawn_file_actions_adddup2(&actions, output[1], BaldurFixtureReplyFD) == 0 &&
        posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/dev/null", O_WRONLY, 0) == 0) {
        char *arguments[] = {executable, NULL};
        launched = posix_spawn(&child->pid, executable, &actions, &attributes, arguments, environ) == 0;
    }
    if (actions) posix_spawn_file_actions_destroy(&actions);
    if (attributes) posix_spawnattr_destroy(&attributes);
    BaldurFixtureClose(&input[0]);
    BaldurFixtureClose(&output[1]);
    if (!launched) {
        child->pid = 0;
        BaldurFixtureClose(&input[1]);
        BaldurFixtureClose(&output[0]);
        return NO;
    }
    child->commandFD = input[1];
    child->replyFD = output[0];
    BaldurFixtureHello hello = {.magic = BaldurFixturePipeMagic, .supervisor = getpid(), .role = role};
    return BaldurFixtureWrite(child->commandFD, &hello, sizeof(hello));
}

static pid_t BaldurFixtureFrontmost(void) {
    return NSWorkspace.sharedWorkspace.frontmostApplication.processIdentifier;
}

static BOOL BaldurFixtureAqua(void) {
    NSDictionary *session = CFBridgingRelease(CGSessionCopyCurrentDictionary());
    NSRunningApplication *frontmost = NSWorkspace.sharedWorkspace.frontmostApplication;
    return [session[(__bridge NSString *)kCGSessionOnConsoleKey] boolValue] &&
           [session[(__bridge NSString *)kCGSessionUserIDKey] unsignedIntValue] == getuid() &&
           ![session[@"CGSSessionScreenIsLocked"] boolValue] &&
           ![frontmost.bundleIdentifier isEqualToString:@"com.apple.loginwindow"] &&
           CGDisplayIsActive(CGMainDisplayID()) && !CGDisplayIsAsleep(CGMainDisplayID()) &&
           NSScreen.screens.count > 0 && frontmost.processIdentifier > 0;
}

@interface BaldurFixtureSession : NSObject
@property (nonatomic, strong) NSPanel *keyboard;
@property (nonatomic, strong) BaldurOskFocusController *controller;
@property (nonatomic) BaldurOskFocusPolicy policy;
@property (nonatomic) pid_t watchedPID;
@property (nonatomic) BOOL ownerLost;
@property (nonatomic) double deadline;
@property (nonatomic) double nextTick;
@property (nonatomic) NSUInteger tickCount;
@property (nonatomic) double pumpInterval;
@property (nonatomic) double lastShowRequest;
@property (nonatomic) NSUInteger showRequests;
@property (nonatomic) NSUInteger hideRequests;
- (void)applyPolicy:(BaldurOskFocusPolicy)policy;
- (void)watchPID:(pid_t)pid;
- (BOOL)waitUntil:(double)deadline condition:(BOOL (^)(void))condition;
@end

@implementation BaldurFixtureSession
- (instancetype)init {
    self = [super init];
    if (!self) return nil;
    _keyboard = [[NSPanel alloc] initWithContentRect:NSMakeRect(0, 0, 410, 84)
                                          styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskNonactivatingPanel
                                            backing:NSBackingStoreBuffered
                                              defer:NO];
    _keyboard.title = @"Baldur WS08 Keyboard";
    _keyboard.restorable = NO;
    _keyboard.releasedWhenClosed = NO;
    _keyboard.hidesOnDeactivate = NO;
    _keyboard.ignoresMouseEvents = YES;
    _keyboard.level = NSFloatingWindowLevel;
    [_keyboard center];
    NSRect frame = _keyboard.frame;
    NSRect screen = NSScreen.mainScreen.visibleFrame;
    [_keyboard setFrameOrigin:NSMakePoint(frame.origin.x, NSMaxY(screen) - NSHeight(frame) - 36)];
    NSTextField *keys = [NSTextField labelWithString:@"Q  W  E  R  T  Y  U  I  O  P"];
    keys.frame = NSMakeRect(22, 22, 365, 28);
    keys.alignment = NSTextAlignmentCenter;
    keys.font = [NSFont monospacedSystemFontOfSize:20 weight:NSFontWeightMedium];
    [_keyboard.contentView addSubview:keys];

    __weak BaldurFixtureSession *weakSelf = self;
    _controller = [[BaldurOskFocusController alloc] initWithActionHandler:^(BaldurOskAction action) {
        BaldurFixtureSession *session = weakSelf;
        if (action == kBaldurOskShow) {
            session.showRequests++;
            session.lastShowRequest = BaldurFixtureNow();
            [session.keyboard orderFrontRegardless];
        } else if (action == kBaldurOskHide) {
            session.hideRequests++;
            [session.keyboard orderOut:nil];
        }
    }];
    _controller.policyProvider = ^BaldurOskFocusPolicy {
        BaldurFixtureSession *session = weakSelf;
        BaldurOskFocusPolicy policy = session.policy;
        policy.visible = session.keyboard.isVisible;
        return policy;
    };
    [self applyPolicy:(BaldurOskFocusPolicy){.autoEnabled = YES}];
    _nextTick = BaldurFixtureNow() + 0.4;
    _pumpInterval = 0.010;
    return self;
}

- (void)applyPolicy:(BaldurOskFocusPolicy)policy {
    // WindowServer visibility is measured separately; the controller uses the ordered state.
    policy.visible = self.keyboard.isVisible;
    self.policy = policy;
    [self.controller updatePolicy:policy];
}

- (void)watchPID:(pid_t)pid {
    self.watchedPID = pid;
    [self.controller updateOwnerPID:pid];
}

- (BOOL)waitUntil:(double)deadline condition:(BOOL (^)(void))condition {
    deadline = fmin(deadline, self.deadline);
    for (;;) {
        if (BaldurFixtureInterrupted) return NO;
        @autoreleasepool {
            double now = BaldurFixtureNow();
            if (now >= deadline) return NO;
            BOOL tickDue = now >= self.nextTick;
            if (self.watchedPID && (self.watchedPID != BaldurFixtureFrontmost() || (tickDue && !BaldurFixtureAqua()))) {
                self.ownerLost = YES;
                [self watchPID:0];
                return NO;
            }
            if (tickDue) {
                self.tickCount++;
                [self.controller tick];
                self.nextTick = now + 0.4;
            }
            if (condition()) return !BaldurFixtureInterrupted && BaldurFixtureNow() < deadline;
            now = BaldurFixtureNow();
            double remaining = deadline - now;
            if (remaining <= 0) return NO;
            double untilTick = self.nextTick - now;
            if (untilTick > 0) BaldurFixturePump(fmin(self.pumpInterval, fmin(remaining, untilTick)));
        }
    }
}
@end

static BOOL BaldurFixtureReadWindowVisibility(NSInteger number, pid_t owner, BOOL *visible) {
    if (number <= 0) return NO;
    NSArray *windows = CFBridgingRelease(CGWindowListCopyWindowInfo(kCGWindowListOptionIncludingWindow,
                                                                   (CGWindowID)number));
    if (!windows) return NO;
    *visible = NO;
    for (NSDictionary *info in windows) {
        if ([info[(__bridge NSString *)kCGWindowNumber] integerValue] == number &&
            [info[(__bridge NSString *)kCGWindowOwnerPID] intValue] == owner) {
            *visible = [info[(__bridge NSString *)kCGWindowIsOnscreen] boolValue];
            break;
        }
    }
    return YES;
}

static BOOL BaldurFixtureOnScreen(NSWindow *window) {
    BOOL visible;
    return BaldurFixtureReadWindowVisibility(window.windowNumber, getpid(), &visible) && visible;
}

static BOOL BaldurFixtureReadReply(BaldurFixtureSession *session, BaldurFixtureChild *child,
                                  uint32_t serial, double deadline, BaldurFixtureReply *reply) {
    __block BaldurFixtureReply received;
    __block BOOL valid = NO;
    BOOL ready = [session waitUntil:deadline condition:^BOOL{
        struct pollfd result = {.fd = child->replyFD, .events = POLLIN};
        if (poll(&result, 1, 0) <= 0) return NO;
        if (result.revents & POLLIN) {
            if (read(child->replyFD, &received, sizeof(received)) != sizeof(received)) return YES;
            if (received.serial < serial) return NO;
            valid = received.serial == serial && received.ok;
        }
        return YES;
    }];
    if (ready && valid && reply) *reply = received;
    return ready && valid;
}

static BOOL BaldurFixtureSend(BaldurFixtureSession *session, BaldurFixtureChild *child, char kind, pid_t peer,
                              double deadline, BaldurFixtureReply *reply) {
    deadline = fmin(deadline, session.deadline);
    if (BaldurFixtureInterrupted || BaldurFixtureNow() >= deadline) return NO;
    BaldurFixtureCommand command = {.serial = ++child->serial, .kind = kind, .peer = peer, .deadline = deadline};
    return BaldurFixtureWrite(child->commandFD, &command, sizeof(command)) &&
           BaldurFixtureReadReply(session, child, command.serial, deadline, reply);
}

static BOOL BaldurFixtureActivate(BaldurFixtureSession *session, BaldurFixtureChild *child,
                                  BaldurFixtureChild *other, double deadline) {
    [session watchPID:0];
    session.ownerLost = NO;
    pid_t frontmost = BaldurFixtureFrontmost();
    pid_t yieldingPID = 0;
    if (other->pid > 0 && frontmost == other->pid) {
        if (!BaldurFixtureSend(session, other, 'y', child->pid, deadline, NULL)) return NO;
        yieldingPID = other->pid;
    }
    BaldurFixtureReply activated;
    if (!BaldurFixtureSend(session, child, 'a', yieldingPID, deadline, &activated)) return NO;
    const NSInteger number = activated.windowNumber;
    return [session waitUntil:deadline condition:^BOOL{
        BOOL visible;
        return BaldurFixtureFrontmost() == child->pid &&
               BaldurFixtureReadWindowVisibility(number, child->pid, &visible) && visible;
    }];
}

static BOOL BaldurFixtureQuiet(BaldurFixtureSession *session, double seconds, NSUInteger showRequests, double deadline) {
    double end = BaldurFixtureNow() + seconds;
    __block BOOL popup = NO;
    BOOL completed = [session waitUntil:deadline condition:^BOOL{
        popup = session.showRequests != showRequests || session.keyboard.isVisible;
        return popup || BaldurFixtureNow() >= end;
    }];
    BOOL visible;
    return completed && !popup &&
           BaldurFixtureReadWindowVisibility(session.keyboard.windowNumber, getpid(), &visible) && !visible;
}

static NSNumber *BaldurFixtureMilliseconds(double from, double to) {
    return @(fmax(0.0, (to - from) * 1000.0));
}

static BOOL BaldurFixtureVisible(BaldurFixtureSession *session, BOOL visible, double deadline) {
    return [session waitUntil:deadline condition:^BOOL{
        BOOL onScreen;
        return session.keyboard.isVisible == visible &&
               BaldurFixtureReadWindowVisibility(session.keyboard.windowNumber, getpid(), &onScreen) && onScreen == visible;
    }];
}

static BOOL BaldurFixtureNotify(BaldurFixtureSession *session, BOOL unavailable, double deadline) {
    BaldurOskFocusController *controller = session.controller;
    uint64_t before = unavailable ? controller.unavailableInspectionCount : controller.acceptedInspectionCount;
    [controller injectFocusNotificationForGeneration:controller.generation];
    return [session waitUntil:deadline condition:^BOOL{
        return unavailable ? controller.unavailableInspectionCount > before :
            controller.acceptedInspectionCount > before && [controller.lastClassifiedRole hasPrefix:@"AXText"];
    }];
}

static BOOL BaldurFixtureObserverMatches(BaldurOskObserverStats stats, pid_t pid) {
    return stats.pending == 0 && stats.removalFailures == 0 &&
           stats.active == (pid > 0 ? 1u : 0u) && stats.activePID == pid && stats.adds == stats.removals + stats.active;
}

static BOOL BaldurFixtureTrialOwner(BaldurFixtureSession *session, BaldurFixtureChild *target) {
    return !session.ownerLost && session.watchedPID == target->pid &&
           session.controller.observedPID == target->pid && BaldurFixtureFrontmost() == target->pid &&
           BaldurFixtureObserverMatches(session.controller.observerStats, target->pid);
}

static BOOL BaldurFixtureTargetFocus(BaldurFixtureSession *session, BaldurFixtureChild *target,
                                    char kind, double deadline, BaldurFixtureReply *reply) {
    BaldurOskFocusController *controller = session.controller;
    uint64_t notifications = controller.nativeNotificationCount, classifications = controller.acceptedInspectionCount;
    BaldurFixtureReply event;
    if (!BaldurFixtureTrialOwner(session, target) || !BaldurFixtureSend(session, target, kind, 0, deadline, &event) ||
        event.focusChanges != (kind == 'f' ? 2 : 1)) return NO;
    if (reply) *reply = event;
    return [session waitUntil:deadline condition:^BOOL{
        BOOL rightRole = kind == 't' ? [controller.lastClassifiedRole hasPrefix:@"AXText"] :
            [controller.lastClassifiedRole isEqualToString:@"AXButton"];
        return controller.nativeNotificationCount > notifications &&
               controller.acceptedInspectionCount > classifications && rightRole;
    }];
}

static BOOL BaldurFixtureWatchButton(BaldurFixtureSession *session, BaldurFixtureChild *target,
                                     pid_t observerPID, double deadline) {
    BaldurOskFocusController *controller = session.controller;
    if (!BaldurFixtureSend(session, target, 'b', 0, deadline, NULL)) return NO;
    uint64_t inspections = controller.acceptedInspectionCount;
    [session watchPID:target->pid];
    return [session waitUntil:deadline condition:^BOOL{
        return controller.observedPID == observerPID && controller.acceptedInspectionCount > inspections &&
               [controller.lastClassifiedRole isEqualToString:@"AXButton"] &&
               BaldurFixtureObserverMatches(controller.observerStats, observerPID);
    }] && BaldurFixtureVisible(session, NO, deadline);
}

typedef struct {
    double duration;
    uint64_t queries;
    NSUInteger ticks;
    uint64_t notifications;
    BOOL completed;
} BaldurFixtureIdleSample;

static BaldurFixtureIdleSample BaldurFixtureIdle(BaldurFixtureSession *session, BaldurFixtureChild *target,
                                                BaldurFixtureChild *other, BOOL observe) {
    BaldurOskFocusController *controller = session.controller;
    [session watchPID:0];
    controller.forcePolling = !observe;
    double deadline = BaldurFixtureNow() + 5;
    BaldurFixtureIdleSample sample = {0};
    pid_t wantedObserver = observe ? target->pid : 0;
    BOOL ready = BaldurFixtureActivate(session, target, other, deadline) &&
                 BaldurFixtureWatchButton(session, target, wantedObserver, deadline);
    uint64_t notifications = controller.nativeNotificationCount;
    if (ready && observe) {
        ready = BaldurFixtureTargetFocus(session, target, 't', deadline, NULL) &&
                BaldurFixtureVisible(session, YES, deadline) &&
                BaldurFixtureTargetFocus(session, target, 'b', deadline, NULL) &&
                BaldurFixtureVisible(session, NO, deadline) &&
                [session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }];
    }
    if (ready && BaldurFixtureObserverMatches(controller.observerStats, wantedObserver)) {
        sample.notifications = controller.nativeNotificationCount - notifications;
        uint64_t queries = controller.focusQueryCount;
        NSUInteger ticks = session.tickCount;
        double start = BaldurFixtureNow();
        const double end = start + 300;
        session.pumpInterval = 0.100;
        BOOL unchanged = [session waitUntil:end + 0.250 condition:^BOOL{
            return BaldurFixtureNow() >= end;
        }];
        session.pumpInterval = 0.010;
        sample.duration = BaldurFixtureNow() - start;
        sample.queries = controller.focusQueryCount - queries;
        sample.ticks = session.tickCount - ticks;
        // The last baseline tick may have just queued its inspection at the cutoff.
        BOOL polled = sample.queries > 0 && sample.queries + 1 >= sample.ticks;
        sample.completed = unchanged && !session.ownerLost && sample.duration >= 300 && sample.ticks > 0 &&
                          (observe || polled) && AXIsProcessTrusted() &&
                          BaldurFixtureObserverMatches(controller.observerStats, wantedObserver) &&
                          BaldurFixtureFrontmost() == target->pid;
    }
    BaldurFixtureEmit(@{@"type": @"idle", @"mode": observe ? @"observed" : @"baseline", @"pid": @(target->pid),
                        @"duration_s": @(sample.duration), @"focus_queries": @(sample.queries), @"ticks": @(sample.ticks),
                        @"native_notifications": @(sample.notifications), @"complete": @(sample.completed)});
    return sample;
}

typedef struct {
    NSUInteger textTrials;
    NSUInteger textOnTime;
    NSUInteger buttonTrials;
    NSUInteger buttonPopups;
    NSUInteger buttonConfirmed;
    NSUInteger dismissalTrials;
    NSUInteger dismissalsPreserved;
    NSUInteger moveTrials;
    NSUInteger movesPreserved;
    double visibility[BaldurFixtureTrialCount];
} BaldurFixtureTrials;

static void BaldurFixtureTrialRow(NSString *kind, NSUInteger index, pid_t pid, double start,
                                 BOOL passed, NSDictionary *observations) {
    NSMutableDictionary *row = [@{@"type": @"trial", @"kind": kind, @"index": @(index), @"pid": @(pid),
                                   @"pass": @(passed), @"elapsed_ms": BaldurFixtureMilliseconds(start, BaldurFixtureNow())}
                                 mutableCopy];
    [row addEntriesFromDictionary:observations];
    BaldurFixtureEmit(row);
}

static void BaldurFixtureTrial(BaldurFixtureSession *session, BaldurFixtureChild *target, BaldurFixtureChild *other,
                               NSUInteger index, BaldurFixtureTrials *stats) {
    double start = BaldurFixtureNow(), deadline = start + 5;
    BOOL ready = BaldurFixtureActivate(session, target, other, deadline) &&
                 BaldurFixtureWatchButton(session, target, target->pid, deadline);

    BaldurFixtureReply textEvent;
    NSUInteger showRequests = session.showRequests;
    BOOL textFocused = ready && BaldurFixtureTargetFocus(session, target, 't', deadline, &textEvent);
    BOOL visible = textFocused && BaldurFixtureVisible(session, YES, deadline);
    const double visibleAt = BaldurFixtureNow();
    BOOL requested = textFocused && session.showRequests > showRequests && session.lastShowRequest >= textEvent.eventTime;
    double requestMS = requested ? (session.lastShowRequest - textEvent.eventTime) * 1000 : INFINITY;
    double visibleMS = visible ? (visibleAt - textEvent.eventTime) * 1000 : INFINITY;
    BOOL measured = requested && visible && requestMS <= visibleMS && BaldurFixtureTrialOwner(session, target);
    BOOL pass = measured && visibleMS <= 500;
    stats->visibility[index - 1] = measured ? visibleMS : INFINITY;
    stats->textTrials++;
    stats->textOnTime += pass;
    BaldurFixtureTrialRow(@"text", index, target->pid, start, pass,
                         @{@"request_ms": isfinite(requestMS) ? @(requestMS) : NSNull.null,
                           @"visible_ms": isfinite(visibleMS) ? @(visibleMS) : NSNull.null,
                           @"on_screen_after": @(visible), @"show_requests": @(session.showRequests - showRequests)});

    start = BaldurFixtureNow();
    deadline = start + 5;
    showRequests = session.showRequests;
    NSUInteger hideRequests = session.hideRequests;
    BOOL wasVisible = BaldurFixtureOnScreen(session.keyboard);
    BOOL confirmed = wasVisible && BaldurFixtureTargetFocus(session, target, 'b', deadline, NULL);
    BOOL hidden = confirmed && BaldurFixtureVisible(session, NO, deadline);
    BOOL quiet = hidden && BaldurFixtureQuiet(session, 0.4, showRequests, deadline);
    BOOL popup = session.showRequests != showRequests || (confirmed && BaldurFixtureOnScreen(session.keyboard));
    BOOL hideRequested = session.hideRequests > hideRequests;
    pass = confirmed && quiet && !popup && hideRequested && BaldurFixtureTrialOwner(session, target);
    stats->buttonTrials++;
    stats->buttonConfirmed += pass;
    stats->buttonPopups += popup;
    BaldurFixtureTrialRow(@"button", index, target->pid, start, pass,
                         @{@"popup": @(popup), @"classified": @(confirmed),
                           @"role": confirmed ? @"AXButton" : NSNull.null,
                           @"hide_requested": @(hideRequested), @"was_visible": @(wasVisible),
                           @"on_screen_after": @(BaldurFixtureOnScreen(session.keyboard)),
                           @"show_requests": @(session.showRequests - showRequests)});

    start = BaldurFixtureNow();
    deadline = start + 5;
    BOOL showed = BaldurFixtureTargetFocus(session, target, 't', deadline, NULL) &&
                  BaldurFixtureVisible(session, YES, deadline);
    hideRequests = session.hideRequests;
    if (showed) [session.controller dismiss];
    hidden = showed && BaldurFixtureVisible(session, NO, deadline);
    showRequests = session.showRequests;
    // Exercise recovery past the old two-retry limit once on each PID. Keep
    // focus fixed so a fresh notification cannot rescue a stalled controller.
    BaldurOskFocusController *controller = session.controller;
    BOOL prolonged = index <= 2;
    uint64_t failures = controller.unavailableInspectionCount;
    uint64_t notifications = controller.nativeNotificationCount;
    controller.simulateAXUnavailable = YES;
    BOOL sawLoss = hidden && BaldurFixtureNotify(session, YES, deadline);
    if (sawLoss && prolonged) {
        sawLoss = [session waitUntil:deadline condition:^BOOL{
            return controller.unavailableInspectionCount - failures >= 3;
        }];
    }
    uint64_t failedInspections = controller.unavailableInspectionCount - failures;
    uint64_t queries = controller.focusQueryCount;
    controller.simulateAXUnavailable = NO;
    BOOL recovered = sawLoss && (prolonged ? [session waitUntil:deadline condition:^BOOL{
        return controller.focusQueryCount > queries && [controller.lastClassifiedRole hasPrefix:@"AXText"];
    }] : BaldurFixtureNotify(session, NO, deadline));
    BOOL silentRecovery = prolonged && recovered && controller.nativeNotificationCount == notifications;
    if (prolonged) recovered = silentRecovery;
    pass = recovered && session.hideRequests > hideRequests && session.showRequests == showRequests &&
           BaldurFixtureVisible(session, NO, deadline) && BaldurFixtureTrialOwner(session, target);
    stats->dismissalTrials++;
    stats->dismissalsPreserved += pass;
    BaldurFixtureTrialRow(@"dismissal", index, target->pid, start, pass,
                         @{@"dismissed": @(hidden), @"ax_unavailable": @(sawLoss), @"ax_recovered": @(recovered),
                           @"failed_inspections": @(failedInspections), @"recovered_without_event": @(silentRecovery),
                           @"hide_requested": @(session.hideRequests > hideRequests),
                           @"on_screen_after": @(BaldurFixtureOnScreen(session.keyboard)),
                           @"show_requests": @(session.showRequests - showRequests)});

    start = BaldurFixtureNow();
    deadline = start + 5;
    BOOL wasDismissed = pass;
    BOOL moved = BaldurFixtureSend(session, target, 'm', 0, deadline, NULL);
    BOOL reinspected = moved && BaldurFixtureNotify(session, NO, deadline);
    pass = wasDismissed && reinspected && session.showRequests == showRequests &&
           BaldurFixtureVisible(session, NO, deadline) && BaldurFixtureTrialOwner(session, target);
    stats->moveTrials++;
    stats->movesPreserved += pass;
    BaldurFixtureTrialRow(@"move", index, target->pid, start, pass,
                         @{@"position_changed": @(moved), @"focus_reinspected": @(reinspected),
                           @"on_screen_after": @(BaldurFixtureOnScreen(session.keyboard)),
                           @"show_requests": @(session.showRequests - showRequests)});
}

static int BaldurFixtureCompareLatency(const void *first, const void *second) {
    double a = *(const double *)first, b = *(const double *)second;
    return (a > b) - (a < b);
}

static BOOL BaldurFixtureReportTrials(BaldurFixtureTrials stats) {
    qsort(stats.visibility, stats.textTrials, sizeof(stats.visibility[0]), BaldurFixtureCompareLatency);
    // Nearest-rank p95 includes missed visibility, so missing trials cannot improve the percentile.
    double p95 = stats.textTrials == BaldurFixtureTrialCount ? stats.visibility[28] : INFINITY;
    BOOL pass = stats.textTrials == BaldurFixtureTrialCount && stats.textOnTime >= 29 && p95 <= 400 &&
                stats.buttonTrials == BaldurFixtureTrialCount && stats.buttonPopups == 0 &&
                stats.buttonConfirmed == BaldurFixtureTrialCount &&
                stats.dismissalTrials == BaldurFixtureTrialCount && stats.dismissalsPreserved == BaldurFixtureTrialCount &&
                stats.moveTrials == BaldurFixtureTrialCount && stats.movesPreserved == BaldurFixtureTrialCount;
    BaldurFixtureEmit(@{@"type": @"AC1", @"pass": @(pass),
                        @"text_trials": @(stats.textTrials), @"text_within_500ms": @(stats.textOnTime),
                        @"text_p95_ms": isfinite(p95) ? @(p95) : NSNull.null,
                        @"button_trials": @(stats.buttonTrials), @"button_popups": @(stats.buttonPopups),
                        @"button_confirmed": @(stats.buttonConfirmed),
                        @"dismissal_trials": @(stats.dismissalTrials), @"dismissals_preserved": @(stats.dismissalsPreserved),
                        @"move_trials": @(stats.moveTrials), @"moves_preserved": @(stats.movesPreserved)});
    return pass;
}

enum { BaldurFixtureObserverSwitchCount = 5 };

typedef struct {
    NSUInteger switches;
    pid_t switchPIDs[BaldurFixtureObserverSwitchCount];
    NSUInteger switchCounts[BaldurFixtureObserverSwitchCount];
    NSUInteger staleInjections;
    uint64_t staleClassifications;
    BOOL singleObserver;
    BOOL coalesced;
    BOOL unsupportedPolling;
    NSUInteger unsupportedActive;
    uint64_t unsupportedQueries;
    double unsupportedDuration;
    BOOL silentPolling;
    uint64_t silentQueries;
    double silentShowMS;
    double silentHideMS;
} BaldurFixtureObservation;

static BOOL BaldurFixtureWaitTime(BaldurFixtureSession *session, double end, double deadline) {
    return [session waitUntil:deadline condition:^BOOL{ return BaldurFixtureNow() >= end; }];
}

// Keep the real observer registered while withholding delivery to the controller.
// Neither transition may be rescued by an injected focus event.
static void BaldurFixtureSilentFocus(BaldurFixtureSession *session, BaldurFixtureChild *target,
                                     BaldurFixtureObservation *sample) {
    BaldurOskFocusController *controller = session.controller;
    double deadline = BaldurFixtureNow() + 5;
    if (![session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }] ||
        !BaldurFixtureTrialOwner(session, target) || controller.pollingAfterMiss ||
        ![controller.lastClassifiedRole isEqualToString:@"AXButton"]) return;
    uint64_t generation = controller.generation;
    uint64_t notifications = controller.nativeNotificationCount;
    uint64_t queries = controller.focusQueryCount;
    NSUInteger shows = session.showRequests, hides = session.hideRequests;
    controller.dropFocusNotifications = YES;
    BaldurFixtureReply event;
    BOOL shown = BaldurFixtureSend(session, target, 't', 0, deadline, &event) && event.focusChanges == 1 &&
                 BaldurFixtureVisible(session, YES, deadline) && session.showRequests == shows + 1 &&
                 [controller.lastClassifiedRole hasPrefix:@"AXText"];
    if (shown) sample->silentShowMS = (BaldurFixtureNow() - event.eventTime) * 1000;
    // Once a missed change is detected the next transition needs only a normal poll.
    double hideDeadline = fmin(deadline, BaldurFixtureNow() + 1.2);
    BOOL hidden = shown && BaldurFixtureSend(session, target, 'b', 0, hideDeadline, &event) &&
                  event.focusChanges == 1 && BaldurFixtureVisible(session, NO, hideDeadline) &&
                  session.hideRequests == hides + 1 && [controller.lastClassifiedRole isEqualToString:@"AXButton"];
    if (hidden) sample->silentHideMS = (BaldurFixtureNow() - event.eventTime) * 1000;
    controller.dropFocusNotifications = NO;
    sample->silentQueries = controller.focusQueryCount - queries;
    sample->silentPolling = hidden && sample->silentQueries >= 2 && controller.pollingAfterMiss &&
                            controller.generation == generation && controller.nativeNotificationCount == notifications &&
                            BaldurFixtureTrialOwner(session, target);
}

static BaldurFixtureObservation BaldurFixtureObserve(BaldurFixtureSession *session, BaldurFixtureChild children[2]) {
    BaldurFixtureObservation result = {.singleObserver = YES, .coalesced = YES};
    BaldurOskFocusController *controller = session.controller;
    [session watchPID:0];
    controller.forcePolling = NO;
    controller.forceUnsupportedNotifications = YES;
    double deadline = BaldurFixtureNow() + 5;
    BOOL prepared = BaldurFixtureActivate(session, &children[1], &children[0], deadline) &&
                    BaldurFixtureWatchButton(session, &children[1], 0, deadline);
    if (prepared) {
        uint64_t queries = controller.focusQueryCount;
        uint64_t notifications = controller.nativeNotificationCount;
        double start = BaldurFixtureNow();
        BOOL sent = BaldurFixtureSend(session, &children[1], 't', 0, deadline, NULL);
        BOOL visible = sent && BaldurFixtureVisible(session, YES, fmin(deadline, start + 1.2));
        BOOL sampled = BaldurFixtureWaitTime(session, start + 2.4, deadline);
        result.unsupportedDuration = BaldurFixtureNow() - start;
        result.unsupportedQueries = controller.focusQueryCount - queries;
        BaldurOskObserverStats stats = controller.observerStats;
        result.unsupportedActive = stats.active;
        result.unsupportedPolling = visible && sampled && !session.ownerLost && BaldurFixtureObserverMatches(stats, 0) &&
            BaldurFixtureFrontmost() == children[1].pid && [controller.lastClassifiedRole hasPrefix:@"AXText"] &&
            controller.nativeNotificationCount == notifications &&
            result.unsupportedQueries >= floor(result.unsupportedDuration / 0.4) - 1 &&
            result.unsupportedQueries <= ceil(result.unsupportedDuration / 0.4) + 1;
    }
    [session watchPID:0];
    controller.forceUnsupportedNotifications = NO;
    deadline = BaldurFixtureNow() + 5;
    BaldurFixtureChild *active = &children[1];
    if (!BaldurFixtureActivate(session, active, &children[0], deadline) ||
        !BaldurFixtureWatchButton(session, active, active->pid, deadline)) {
        result.singleObserver = NO;
        return result;
    }
    BaldurFixtureSilentFocus(session, active, &result);
    for (NSUInteger i = 0; i < BaldurFixtureObserverSwitchCount && !BaldurFixtureInterrupted; ++i) {
        BaldurFixtureChild *target = &children[i % 2];
        deadline = BaldurFixtureNow() + 5;
        BOOL settled = [session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }];
        if (!settled || !BaldurFixtureTrialOwner(session, active)) {
            result.singleObserver = NO;
            break;
        }

        uint64_t staleGeneration = controller.generation;
        uint64_t classifications = controller.classifierCount;
        [controller injectFocusNotificationForGeneration:staleGeneration];
        result.staleInjections++;
        // Displace the owner while its coalesced callback is still queued.
        if (!controller.focusWorkPending || !BaldurFixtureActivate(session, target, active, deadline) ||
            controller.observedPID != 0 || controller.generation == staleGeneration ||
            !BaldurFixtureWaitTime(session, BaldurFixtureNow() + 0.100, deadline) ||
            ![session waitUntil:deadline condition:^BOOL{ return controller.observerStats.pending == 0; }] ||
            !BaldurFixtureObserverMatches(controller.observerStats, 0)) {
            result.singleObserver = NO;
            break;
        }
        result.staleClassifications += controller.classifierCount - classifications;
        if (!BaldurFixtureWatchButton(session, target, target->pid, deadline) ||
            !BaldurFixtureTrialOwner(session, target)) {
            result.singleObserver = NO;
            break;
        }
        BaldurOskObserverStats stats = controller.observerStats;
        result.switchPIDs[result.switches] = stats.activePID;
        result.switchCounts[result.switches++] = stats.active;
        active = target;

        // Apply both focus changes in one AppKit event-loop turn.
        if (![session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }] ||
            !BaldurFixtureTargetFocus(session, target, 'f', deadline, NULL) ||
            !BaldurFixtureVisible(session, NO, deadline) ||
            ![session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }]) {
            result.coalesced = NO;
            break;
        }
        classifications = controller.classifierCount;
        for (NSUInteger event = 0; event < 4; ++event) {
            [controller injectFocusNotificationForGeneration:staleGeneration];
            result.staleInjections++;
        }
        BOOL completed = BaldurFixtureWaitTime(session, BaldurFixtureNow() + 0.100, deadline);
        result.staleClassifications += controller.classifierCount - classifications;

        classifications = controller.classifierCount;
        uint64_t inspections = controller.acceptedInspectionCount;
        for (NSUInteger event = 0; event < 4; ++event) {
            [controller injectFocusNotificationForGeneration:controller.generation];
        }
        completed = completed && [session waitUntil:deadline condition:^BOOL{
            return controller.acceptedInspectionCount > inspections && !controller.focusWorkPending;
        }];
        result.coalesced &= completed && controller.classifierCount - classifications == 1 &&
                            controller.acceptedInspectionCount - inspections == 1;
        result.singleObserver &= BaldurFixtureTrialOwner(session, target);
    }
    return result;
}

static BOOL BaldurFixtureReportObservation(BaldurFixtureIdleSample baseline, BaldurFixtureIdleSample observed,
                                           BaldurFixtureObservation observation, BaldurOskObserverStats stats) {
    double reduction = baseline.queries ? 100 * (1.0 - (double)observed.queries / baseline.queries) : 0;
    NSMutableArray *pids = [NSMutableArray array], *counts = [NSMutableArray array];
    for (NSUInteger i = 0; i < observation.switches; ++i) {
        [pids addObject:@(observation.switchPIDs[i])];
        [counts addObject:@(observation.switchCounts[i])];
    }
    BOOL singleObserver = observation.singleObserver && stats.addFailures == 0 &&
        observation.switches == BaldurFixtureObserverSwitchCount &&
        BaldurFixtureObserverMatches(stats, observation.switchPIDs[BaldurFixtureObserverSwitchCount - 1]) && stats.peak == 1;
    BOOL pass = baseline.completed && observed.completed && baseline.queries > 0 &&
                observed.notifications > 0 && reduction >= 80 && singleObserver &&
                observation.coalesced && observation.staleInjections > 0 &&
                observation.staleClassifications == 0 && observation.unsupportedPolling && observation.silentPolling;
    BaldurFixtureEmit(@{@"type": @"AC2", @"pass": @(pass),
                        @"baseline_queries": @(baseline.queries), @"observed_queries": @(observed.queries),
                        @"query_reduction_pct": @(reduction), @"native_notifications": @(observed.notifications),
                        @"observer_switches": @(observation.switches), @"single_observer": @(singleObserver),
                        @"observer_switch_pids": pids, @"observer_switch_counts": counts,
                        @"observer_active": @(stats.active), @"observer_active_pid": @(stats.activePID),
                        @"observer_peak": @(stats.peak), @"observer_pending": @(stats.pending),
                        @"observer_add_failures": @(stats.addFailures), @"observer_last_add_error": @(stats.lastAddError),
                        @"observer_removal_failures": @(stats.removalFailures),
                        @"observer_last_removal_error": @(stats.lastRemovalError),
                        @"observer_unsupported_active": @(observation.unsupportedActive),
                        @"coalesced": @(observation.coalesced), @"stale_injections": @(observation.staleInjections),
                        @"stale_classifier_delta": @(observation.staleClassifications),
                        @"unsupported_queries": @(observation.unsupportedQueries),
                        @"unsupported_duration_s": @(observation.unsupportedDuration),
                        @"unsupported_polling": @(observation.unsupportedPolling),
                        @"silent_polling": @(observation.silentPolling),
                        @"silent_queries": @(observation.silentQueries),
                        @"silent_show_ms": observation.silentShowMS > 0 ? @(observation.silentShowMS) : NSNull.null,
                        @"silent_hide_ms": observation.silentHideMS > 0 ? @(observation.silentHideMS) : NSNull.null});
    return pass;
}

typedef struct {
    const char *name;
    BaldurHidKeyboardInfo descriptor;
    BOOL keyboard;
    const uint8_t *report;
    size_t length;
} BaldurFixtureHID;

// Replay the same device reports on the host and in the isolated Aqua session.
static const BaldurFixtureHID *BaldurFixtureHIDCases(size_t *count) {
    static const uint8_t mouseReport[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01, 0x05, 0x07, 0x09, 0x04,
        0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
        0x75, 0x07, 0x95, 0x01, 0x81, 0x01, 0xc0, // One macro key plus padding
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x02, 0x09, 0x01, 0xa1, 0x00,
        0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
        0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0, // Relative X/Y
    };
    static const uint8_t mouseMacroWithLEDs[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01, // Keyboard application
        0x05, 0x07, 0x19, 0x3a, 0x29, 0x41, 0x15, 0x00, 0x25, 0x01,
        0x75, 0x01, 0x95, 0x08, 0x81, 0x02, // F1–F8 only
        0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x95, 0x05, 0x91, 0x02, // Writable LEDs
        0x95, 0x03, 0x91, 0x01, 0xc0,
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x02, // Mouse application
        0x09, 0x01, 0xa1, 0x00, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
        0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0,
    };
    // Identical receiver metadata, different keyboard interfaces. The mouse
    // sibling is a separate USB endpoint in both cases.
    static const uint8_t receiverKeyboard[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07,
        0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01,
        0x75, 0x01, 0x95, 0x08, 0x81, 0x02, // Modifiers
        0x75, 0x08, 0x95, 0x01, 0x81, 0x01,
        0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x75, 0x01, 0x95, 0x05, 0x91, 0x02, // LEDs
        0x95, 0x03, 0x91, 0x01, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65,
        0x25, 0x65, 0x75, 0x08, 0x95, 0x06, 0x81, 0x00, 0xc0, // Six-key array
    };
    static const uint8_t receiverMacro[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0x3a, 0x29, 0x41,
        0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0xc0, // F1–F8 only
    };
    static const uint8_t receiverArray[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07,
        0x19, 0x00, 0x29, 0xe7, 0x15, 0x00, 0x26, 0xe7, 0x00,
        0x75, 0x08, 0x95, 0x06, 0x81, 0x00, // Letters and modifiers share the six-key array.
        0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x25, 0x01,
        0x75, 0x01, 0x95, 0x05, 0x91, 0x02, // LEDs
        0x75, 0x03, 0x95, 0x01, 0x91, 0x01, 0xc0, // Padding
    };
    // Toucan-style LED-less NKRO keyboard with a separate mouse report.
    static const uint8_t keyboardPointerReport[] = {
        0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01, // Keyboard application
        0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01,
        0x75, 0x01, 0x95, 0x08, 0x81, 0x02, // Eight modifiers
        0x75, 0x08, 0x95, 0x01, 0x81, 0x01, // Reserved byte
        0x19, 0x00, 0x29, 0x73, 0x75, 0x01, 0x95, 0x74, 0x81, 0x02, 0xc0, // NKRO bitmap
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x02, // Mouse application
        0x09, 0x01, 0xa1, 0x00, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
        0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0, // Relative X/Y
    };
    static const BaldurFixtureHID fixtures[] = {
        {"usb_boot_keyboard", {0x3434, 0x0404, 1, 6, 1, false, "USB", "Keychron K2 Pro", NULL}, YES, NULL, 0},
        {"usb_mouse_macro", {0x3837, 0x100a, 1, 6, 0, true, "USB", "MCHOSE A7 V2 Pro", NULL}, NO, NULL, 0},
        {"usb_combo_receiver", {0x046d, 0xc52b, 1, 6, 0, true, "USB", "USB Receiver", NULL}, YES, NULL, 0},
        {"usb_generic_combo", {0, 0, 1, 6, 0, true, "USB", "USB Receiver", NULL},
            YES, receiverKeyboard, sizeof(receiverKeyboard)},
        {"usb_generic_macro", {0, 0, 1, 6, 0, true, "USB", "USB Receiver", NULL},
            NO, receiverMacro, sizeof(receiverMacro)},
        {"usb_combined_keys", {0, 0, 1, 6, 0, true, "USB", "USB Receiver", NULL},
            YES, receiverArray, sizeof(receiverArray)},
        {"usb_composite_macro", {0, 0, 1, 6, 0, false, "USB", "USB Receiver", NULL},
            NO, mouseReport, sizeof(mouseReport)},
        {"ble_keyboard", {0x05ac, 0x029c, 1, 6, -1, false, "Bluetooth Low Energy", "Magic Keyboard", NULL}, YES, NULL, 0},
        {"ble_keyboard_pointer", {0, 0, 1, 6, -1, false, "Bluetooth Low Energy", "Toucan", NULL},
            YES, keyboardPointerReport, sizeof(keyboardPointerReport)},
        {"ble_mouse_composite", {0, 0, 1, 6, -1, false, "Bluetooth Low Energy", NULL, NULL},
            NO, mouseReport, sizeof(mouseReport)},
        {"ble_mouse_macro_leds", {0, 0, 1, 6, -1, false, "Bluetooth Low Energy", NULL, NULL},
            NO, mouseMacroWithLEDs, sizeof(mouseMacroWithLEDs)},
    };
    *count = sizeof(fixtures) / sizeof(fixtures[0]);
    return fixtures;
}

static BOOL BaldurFixtureReportPolicy(BaldurFixtureSession *session, BaldurFixtureChild *target) {
    BaldurOskFocusController *controller = session.controller;
    BaldurOskFocusPolicy policy = {.autoEnabled = YES};
    [session applyPolicy:policy];
    [controller dismiss];
    controller.simulateAXUnavailable = YES;
    double deadline = BaldurFixtureNow() + 5;
    BOOL unavailable = BaldurFixtureNotify(session, YES, deadline);

    policy.secureInput = YES;
    [session applyPolicy:policy];
    BOOL secureRise = BaldurFixtureVisible(session, YES, deadline);
    [controller dismiss];
    BOOL secureDismissed = BaldurFixtureVisible(session, NO, deadline);
    uint64_t queries = controller.focusQueryCount;
    controller.simulateAXUnavailable = NO;
    [controller injectFocusNotificationForGeneration:controller.generation];
    [controller tick];
    BOOL secureHeld = BaldurFixtureQuiet(session, 0.450, session.showRequests, deadline);
    uint64_t secureReads = controller.focusQueryCount - queries;

    controller.simulateAXUnavailable = YES;
    policy.secureInput = NO;
    [session applyPolicy:policy];
    policy.secureInput = YES;
    [session applyPolicy:policy];
    BOOL secureAgain = BaldurFixtureVisible(session, YES, deadline);
    policy.secureInput = NO;
    [session applyPolicy:policy];
    BOOL secureFall = BaldurFixtureVisible(session, NO, deadline);

    policy.systemLocked = YES;
    [session applyPolicy:policy];
    BOOL lockNotification = BaldurFixtureVisible(session, YES, deadline);
    policy.displayAsleep = YES;
    [session applyPolicy:policy];
    BOOL sleep = BaldurFixtureVisible(session, NO, deadline);
    BOOL settled = [session waitUntil:deadline condition:^BOOL{ return !controller.focusWorkPending; }];
    policy.displayAsleep = NO;
    session.policy = policy;
    BOOL lockFallback = settled && BaldurFixtureVisible(session, YES, deadline);
    policy.systemLocked = NO;
    [session applyPolicy:policy];
    BOOL unlock = BaldurFixtureVisible(session, NO, deadline);

    controller.simulateAXUnavailable = NO;
    size_t fixtureCount;
    const BaldurFixtureHID *fixtures = BaldurFixtureHIDCases(&fixtureCount);
    NSMutableArray *hid = [NSMutableArray array];
    BOOL hidPass = YES;
    for (size_t i = 0; i < fixtureCount; ++i) {
        deadline = BaldurFixtureNow() + 5;
        BOOL keyboard = baldur_is_physical_external_keyboard_with_report(&fixtures[i].descriptor,
                                                                          fixtures[i].report, fixtures[i].length);
        [controller dismiss];
        [session watchPID:0];
        policy.externalKeyboard = NO;
        [session applyPolicy:policy];
        BOOL ready = !session.ownerLost && BaldurFixtureWatchButton(session, target, target->pid, deadline);
        policy.externalKeyboard = keyboard;
        [session applyPolicy:policy];
        NSUInteger showRequests = session.showRequests;
        BOOL automatic = ready && (keyboard ? BaldurFixtureSend(session, target, 't', 0, deadline, NULL) &&
                                               BaldurFixtureQuiet(session, 0.450, showRequests, deadline) :
                                               BaldurFixtureTargetFocus(session, target, 't', deadline, NULL) &&
                                               BaldurFixtureVisible(session, YES, deadline));
        BOOL manual = NO;
        if (keyboard) {
            [controller manualShow];
            manual = BaldurFixtureVisible(session, YES, deadline);
        }
        BOOL pass = keyboard == fixtures[i].keyboard && automatic && (!keyboard || manual);
        hidPass &= pass;
        [hid addObject:@{@"descriptor": @(fixtures[i].name), @"keyboard": @(keyboard),
                         @"automatic_behavior": @(automatic), @"manual_show": @(manual), @"pass": @(pass)}];
    }
    BOOL pass = unavailable && secureRise && secureDismissed && secureHeld && secureReads == 0 &&
                secureAgain && secureFall && lockNotification && sleep && lockFallback && unlock && hidPass;
    BaldurFixtureEmit(@{@"type": @"AC3", @"pass": @(pass), @"ax_unavailable": @(unavailable),
                        @"secure_rise": @(secureRise), @"secure_dismissed": @(secureDismissed),
                        @"secure_held": @(secureHeld), @"secure_focus_queries": @(secureReads),
                        @"secure_next_rise": @(secureAgain), @"secure_fall": @(secureFall),
                        @"lock_notification": @(lockNotification), @"lock_fallback": @(lockFallback),
                        @"sleep": @(sleep), @"unlock": @(unlock), @"hid": hid});
    return pass;
}

static BOOL BaldurFixtureReap(BaldurFixtureChild children[2], double deadline) {
    BOOL pending;
    do {
        pending = NO;
        for (size_t i = 0; i < 2; ++i) {
            BaldurFixtureChild *child = &children[i];
            if (!child->pid || child->reaped || child->waitError) continue;
            pid_t result = waitpid(child->pid, &child->waitStatus, WNOHANG);
            if (result == child->pid) child->reaped = true;
            else if (result < 0 && errno != EINTR) child->waitError = errno;
            else pending = YES;
        }
        if (pending) usleep(20000);
    } while (pending && BaldurFixtureNow() < deadline);
    return !pending;
}

static void BaldurFixtureSignalPending(BaldurFixtureChild children[2], int signalNumber) {
    for (size_t i = 0; i < 2; ++i) {
        BaldurFixtureChild *child = &children[i];
        if (child->pid > 1 && !child->reaped && !child->waitError) kill(child->pid, signalNumber);
    }
}

static BOOL BaldurFixtureCleanup(BaldurFixtureSession *session, BaldurFixtureChild children[2]) {
    BaldurOskFocusController *controller = session.controller;
    [controller stop];
    BaldurOskObserverStats stats = {0};
    if (controller) {
        double deadline = BaldurFixtureNow() + 2;
        // Drain AX retirement while the targets are alive, even after a timeout or interrupt.
        while ((stats = controller.observerStats).pending && BaldurFixtureNow() < deadline) {
            BaldurFixturePump(0.010);
        }
    }
    [session.keyboard close];
    for (size_t i = 0; i < 2; ++i) {
        BaldurFixtureChild *child = &children[i];
        if (child->commandFD >= 0) {
            BaldurFixtureCommand stop = {.serial = ++child->serial, .kind = 'q'};
            BaldurFixtureWrite(child->commandFD, &stop, sizeof(stop));
        }
        BaldurFixtureClose(&child->commandFD);
        BaldurFixtureClose(&child->replyFD);
    }
    BOOL forced = NO;
    if (!BaldurFixtureReap(children, BaldurFixtureNow() + 2)) {
        forced = YES;
        BaldurFixtureSignalPending(children, SIGTERM);
        if (!BaldurFixtureReap(children, BaldurFixtureNow() + 1)) {
            BaldurFixtureSignalPending(children, SIGKILL);
            BaldurFixtureReap(children, BaldurFixtureNow() + 1);
        }
    }

    BOOL clean = !forced && BaldurFixtureObserverMatches(stats, 0) && stats.peak <= 1;
    NSMutableArray *owned = [NSMutableArray array], *exited = [NSMutableArray array], *statuses = [NSMutableArray array];
    for (size_t i = 0; i < 2; ++i) {
        BaldurFixtureChild child = children[i];
        if (!child.pid) continue;
        [owned addObject:@(child.pid)];
        int exitStatus = -1;
        if (child.reaped) {
            [exited addObject:@(child.pid)];
            if (WIFEXITED(child.waitStatus)) exitStatus = WEXITSTATUS(child.waitStatus);
            if (WIFSIGNALED(child.waitStatus)) exitStatus = 128 + WTERMSIG(child.waitStatus);
        }
        clean &= child.reaped && exitStatus == 0;
        [statuses addObject:@{@"pid": @(child.pid), @"status": child.reaped ? @(exitStatus) : NSNull.null,
                              @"wait_status": child.reaped ? @(child.waitStatus) : NSNull.null,
                              @"wait_error": @(child.waitError)}];
    }
    BaldurFixtureEmit(@{@"type": @"cleanup", @"clean": @(clean), @"forced": @(forced),
                        @"observer_active": @(stats.active), @"observer_peak": @(stats.peak),
                        @"observer_pending": @(stats.pending), @"observer_adds": @(stats.adds),
                        @"observer_add_failures": @(stats.addFailures), @"observer_last_add_error": @(stats.lastAddError),
                        @"observer_removals": @(stats.removals), @"observer_removal_failures": @(stats.removalFailures),
                        @"observer_last_removal_error": @(stats.lastRemovalError),
                        @"owned_pids": owned, @"exited_pids": exited, @"target_exits": statuses});
    return clean;
}

static int BaldurFixtureSupervisor(void) {
    const double start = BaldurFixtureNow();
    const double deadline = start + 25 * 60 - 5;
    struct sigaction interrupt = {.sa_handler = BaldurFixtureInterrupt};
    sigemptyset(&interrupt.sa_mask);
    sigaction(SIGINT, &interrupt, NULL);
    sigaction(SIGTERM, &interrupt, NULL);
    BaldurFixtureChild children[2] = {{.commandFD = -1, .replyFD = -1}, {.commandFD = -1, .replyFD = -1}};
    BOOL aqua = BaldurFixtureAqua();
    BOOL trusted = AXIsProcessTrusted();
    BOOL eligible = aqua && trusted;
    BaldurFixtureSession *session = nil;
    NSMutableArray *targets = [NSMutableArray array], *frontmost = [NSMutableArray array];
    NSString *reason = !aqua ? @"inactive_aqua" : (!trusted ? @"fixture_ax_not_trusted" : @"target_launch_failed");
    if (eligible) {
        [NSApplication sharedApplication];
        if (BaldurFixtureEnsureActivationPolicy(NSApp, NSApplicationActivationPolicyAccessory)) {
            [NSApp finishLaunching];
            session = [[BaldurFixtureSession alloc] init];
            session.deadline = deadline;
            for (size_t i = 0; i < 2; ++i) {
                double launchDeadline = BaldurFixtureNow() + 15;
                BOOL spawned = BaldurFixtureSpawn(&children[i], (char)('1' + i));
                if (children[i].pid) [targets addObject:@(children[i].pid)];
                if (!spawned || !BaldurFixtureReadReply(session, &children[i], 0, launchDeadline, NULL)) break;
                if (!BaldurFixtureActivate(session, &children[i], &children[1 - i], launchDeadline)) {
                    reason = @"target_activation_failed";
                    break;
                }
                [frontmost addObject:@(children[i].pid)];
            }
        } else {
            reason = @"observer_activation_policy_failed";
        }
    }

    eligible = eligible && targets.count == 2 && frontmost.count == 2 &&
        children[0].pid != children[1].pid && children[0].pid != getpid() && children[1].pid != getpid();
    BaldurFixtureEmit(@{@"type": @"setup", @"aqua": @(aqua), @"trusted": @(trusted), @"eligible": @(eligible),
                        @"observer_pid": @(getpid()), @"targets": targets, @"frontmost": frontmost});

    BaldurFixtureIdleSample baseline = {0}, observed = {0};
    BaldurFixtureObservation observation = {0};
    BaldurOskObserverStats observerStats = {0};
    BaldurFixtureTrials trials = {0};
    BOOL policyPass = NO;
    if (eligible && !BaldurFixtureInterrupted) {
        baseline = BaldurFixtureIdle(session, &children[0], &children[1], NO);
        if (baseline.completed) observed = BaldurFixtureIdle(session, &children[0], &children[1], YES);
        if (observed.completed) {
            for (NSUInteger i = 0; i < BaldurFixtureTrialCount; ++i) {
                if (BaldurFixtureInterrupted || BaldurFixtureNow() + 20 >= deadline) break;
                @autoreleasepool {
                    BaldurFixtureTrial(session, &children[i % 2], &children[1 - i % 2], i + 1, &trials);
                }
            }
            observation = BaldurFixtureObserve(session, children);
            observerStats = session.controller.observerStats;
            BaldurFixtureChild *active = session.watchedPID == children[1].pid ? &children[1] : &children[0];
            if (BaldurFixtureTrialOwner(session, active)) policyPass = BaldurFixtureReportPolicy(session, active);
        }
    }
    BOOL focusPass = BaldurFixtureReportTrials(trials);
    BOOL observationPass = BaldurFixtureReportObservation(baseline, observed, observation, observerStats);
    if (eligible) reason = (focusPass && observationPass && policyPass) ? @"complete" : @"acceptance_failed";
    int status = eligible ? !(focusPass && observationPass && policyPass) : 2;
    if (BaldurFixtureNow() >= deadline) {
        reason = @"deadline";
        status = 124;
    }
    if (BaldurFixtureInterrupted) {
        reason = @"interrupted";
        status = 128 + BaldurFixtureInterrupted;
    }
    if (!BaldurFixtureCleanup(session, children)) {
        reason = @"cleanup_failed";
        status = 3;
    }
    BaldurFixtureEmit(@{@"type": @"exit", @"status": @(status), @"reason": reason,
                        @"duration_s": @(BaldurFixtureNow() - start)});
    return status;
}

static int BaldurFixtureDispatch(void) {
    if (fcntl(BaldurFixtureCommandFD, F_GETFD) >= 0 || fcntl(BaldurFixtureReplyFD, F_GETFD) >= 0) {
        return BaldurFixtureReadChildHello();
    }
    return BaldurFixtureSupervisor();
}

static int BaldurOskFocusFixtureMain(int argc, const char *const argv[]) {
    @autoreleasepool {
        return baldur_osk_fixture_child_entry(argc, argv, BaldurFixtureDispatch);
    }
}
