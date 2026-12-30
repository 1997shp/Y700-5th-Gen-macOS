// SPDX-License-Identifier: BSD-2-Clause-Patent
// NativeGopDisplay <-> Sm8750Dp. In-kernel callPlatformFunction ABI on arm64.
// RegisterDisplay and GetDisplayInfo take a struct pointer and actual byte length
// in p1/p2. GetDisplayInfo also requires the registered owner ID in p3.
// Its optional p4 points to the preferred raw table index (uint32_t).
// SetMode takes a request/length in p1/p2 and a transaction/length in p3/p4.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace baldurdp {

constexpr const char *kDpServiceClass = "Sm8750Dp";
constexpr const char *kFnRegisterDisplay = "BaldurDpRegisterDisplay";
constexpr const char *kFnGetDisplayInfo = "BaldurDpGetDisplayInfo";
constexpr const char *kFnSetMode = "BaldurDpSetMode";

constexpr uint32_t kContractVersion = 2u;
constexpr uint32_t kMaxModes = 16u;
constexpr uint32_t kKeepActiveMode = 0xffffffffu;

// Invoked from Sm8750Dp's serialized worker thread (outside workLock, never from PMIC-GLINK IRQ)
// when the display state or trained table changes. Consumers must only signal their own work loop.
using HotplugCallback = void (*)(void *context, uint32_t generation, uint32_t state);

enum : uint8_t { kRgb8 = 0, kRgb10 = 1, kInvalidFormat = 0xff };
enum : uint8_t { kDisconnected, kPending, kActive, kStopped };
enum : uint32_t { kReservedWindow = 1, kSplashWindow, kDynamicWindow };
enum : uint32_t { kMayRelease = 1, kMayPreserveFrame = 2 };
enum : uint32_t { kPrepare = 1, kQuiesce, kApply, kPublish, kCommit, kAbort, kDiscard };

// Registration returns a fresh ownerId. To unregister, pass that ID with a
// null callback. A dynamic allocation may be released only with kMayRelease.
struct Registration {
    uint32_t size, version, ownerId, kind;
    uint64_t base, bytes, primaryBase, primaryBytes;
    HotplugCallback callback;
    void *context;
    uint32_t flags, reserved;
};
static_assert(sizeof(Registration) == 72 && offsetof(Registration, callback) == 48);

// Zero on Prepare. Pass the returned lease unmodified throughout the transaction.
struct Transaction {
    uint32_t serviceId, ownerId, generation, eventSequence, serial, flags;
};
static_assert(sizeof(Transaction) == 24);

struct BaldurDpModeDesc {
    uint16_t hTotal;
    uint16_t hActive;
    uint16_t hSyncWidth;
    uint16_t hBackPorch;
    uint16_t hFrontPorch;
    uint16_t vTotal;
    uint16_t vActive;
    uint16_t vSyncWidth;
    uint16_t vBackPorch;
    uint16_t vFrontPorch;
    uint8_t hSyncPos;
    uint8_t vSyncPos;
    uint8_t formatMask;      // bit (1 << format) for every feasible wire format
    uint8_t preferredFormat;
    uint32_t pixelHz;
    uint32_t refresh16_16;
};
static_assert(sizeof(BaldurDpModeDesc) == 32, "BaldurDpModeDesc ABI size");
static_assert(offsetof(BaldurDpModeDesc, pixelHz) == 24, "BaldurDpModeDesc pixelHz offset");
static_assert(offsetof(BaldurDpModeDesc, refresh16_16) == 28, "BaldurDpModeDesc refresh16_16 offset");

struct BaldurDpDisplayInfo {
    uint32_t size;
    uint32_t version;
    uint32_t generation;
    uint32_t connected;
    uint32_t activeModeIdx;
    uint32_t modeCount;
    uint16_t widthMm;
    uint16_t heightMm;
    uint16_t mfgId;
    uint16_t productId;
    uint32_t serialNumber;
    uint8_t mfgWeek;
    uint8_t mfgYear;
    uint8_t state;
    uint8_t activeFormat;
    char mfgCode[4];
    char productName[32];
    BaldurDpModeDesc modes[kMaxModes];
};
static_assert(sizeof(BaldurDpDisplayInfo) == 588, "BaldurDpDisplayInfo ABI size");
static_assert(offsetof(BaldurDpDisplayInfo, widthMm) == 24, "BaldurDpDisplayInfo widthMm offset");
static_assert(offsetof(BaldurDpDisplayInfo, serialNumber) == 32, "BaldurDpDisplayInfo serialNumber offset");
static_assert(offsetof(BaldurDpDisplayInfo, mfgWeek) == 36, "BaldurDpDisplayInfo mfgWeek offset");
static_assert(offsetof(BaldurDpDisplayInfo, mfgCode) == 40, "BaldurDpDisplayInfo mfgCode offset");
static_assert(offsetof(BaldurDpDisplayInfo, productName) == 44, "BaldurDpDisplayInfo productName offset");
static_assert(offsetof(BaldurDpDisplayInfo, modes) == 76, "BaldurDpDisplayInfo modes offset");

struct BaldurDpModeRequest {
    uint32_t size;
    uint32_t version;
    uint32_t ownerId;
    uint32_t generation;
    uint32_t operation;
    uint32_t modeIndex;
    uint32_t format;
};
static_assert(sizeof(BaldurDpModeRequest) == 28);
static_assert(offsetof(BaldurDpModeRequest, format) == 24);
static_assert(offsetof(BaldurDpModeDesc, formatMask) == 22);
static_assert(offsetof(BaldurDpModeDesc, preferredFormat) == 23);
static_assert(offsetof(BaldurDpDisplayInfo, state) == 38);
static_assert(offsetof(BaldurDpDisplayInfo, activeFormat) == 39);

}  // namespace baldurdp
