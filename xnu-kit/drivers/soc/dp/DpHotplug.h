// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Offline hotplug model for one routed SST sink. Events are serialized.
#pragma once
#include "DpExternalModes.h"

namespace sm8750dp {

enum class DpHotplugStatus : uint8_t {
  Disconnected, Active, InvalidPinLanes, EdidAuxError, BadEdid, TrainFailed, NoMode, StreamFailed,
  NoSink, UnsupportedTopology, Pending,
};

constexpr uint32_t kDpSinkCount = 0x200;
constexpr uint32_t kDpDownstreamPort0 = 0x080;
constexpr size_t kDpHpdIrqBytes = 8; // DPCD 0x200–0x207
constexpr size_t kDpEdidAuxChunk = 16;
static_assert(kEdidBlockBytes % kDpEdidAuxChunk == 0);
constexpr unsigned kDpEdidAuxAttempts = 4, kDpEdidAuxRetryDelayUs = 400;

constexpr unsigned dpSinkCount(uint8_t byte, uint8_t revision)
{
  return (byte & 0x3f) | (revision >= 0x12 ? (byte & 0x80) >> 1 : 0);
}

struct DpHpdIrq {
  unsigned sinkCount = 0;
  uint8_t serviceVector = 0;
  bool contentProtectionReady = false, downstreamChanged = false, linkStatusUpdated = false, linkHealthy = false;
};

inline bool parseDpHpdIrq(const uint8_t *bytes, size_t length, uint8_t revision, unsigned lanes, DpHpdIrq &irq)
{
  irq = {};
  if (!bytes || length < kDpHpdIrqBytes || !validDpLaneCount(lanes)) return false;
  irq.sinkCount = dpSinkCount(bytes[0], revision);
  irq.serviceVector = bytes[1] & (revision >= 0x12 ? 0x7f : 0x4f);
  irq.contentProtectionReady = bytes[0] & 0x40;
  irq.downstreamChanged = bytes[4] & 0x40;
  irq.linkStatusUpdated = bytes[4] & 0x80;
  irq.linkHealthy = dp_train_detail::linkEqualized(bytes + 2, lanes);
  return true;
}

// Io supplies the trainDpLink callbacks plus readEdid(offset, bytes, size),
// startStream(link, timing) and teardown(). The engine's selectReceiverCaps()
// publishes the selected snapshot and returns the training policy copy;
// streamPolicy() controls mode admission. An ACK means a full AUX transfer.
// teardown clears adapter state even after a partial plug or stream start.
class DpHotplug {
 public:
  DpHotplug() = default;
  DpHotplug(const DpHotplug &) = delete;
  DpHotplug &operator=(const DpHotplug &) = delete;

  DpHotplugStatus status() const { return status_; }
  bool hasTrainedLink() const { return status_ == DpHotplugStatus::Active || status_ == DpHotplugStatus::Pending; }
  DpLink link() const { return link_; }
  const DpExternalModes &modes() const { return modes_; }
  const DpReceiverCaps &receiverCaps() const { return caps_; }
  size_t firstModeIndex() const { return firstModeIndex_; }
  // The service vector is diagnostic. This model handles topology and link status.
  const DpHpdIrq &lastIrq() const { return lastIrq_; }

  bool setStreamActive(bool active)
  {
    if (!hasTrainedLink()) return false;
    status_ = active ? DpHotplugStatus::Active : DpHotplugStatus::Pending;
    return true;
  }

  template <typename Io>
  bool healthyIrq(Io &io) const
  {
    DpHpdIrq irq;
    return hasTrainedLink() && readIrq(io, irq) && isHealthy(irq);
  }

  template <typename Io>
  DpHotplugStatus hpd(Io &io, bool high, bool irq, unsigned pinLanes)
  {
    if (!high) {
      disconnect(io);
      lastIrq_ = {};
      return status_;
    }
    if (pinLanes_ != pinLanes) lastIrq_ = {};
    if (status_ != DpHotplugStatus::Disconnected && pinLanes_ == pinLanes) {
      if (!irq) return status_;
      if (hasTrainedLink() && readIrq(io, lastIrq_)) {
        if (caps_.hasSinkCount() && lastIrq_.sinkCount != 1) {
          disconnect(io);
          pinLanes_ = pinLanes;
          return status_ = branchStatus(lastIrq_.sinkCount);
        }
        if (isHealthy(lastIrq_)) return status_;
      }
    }

    disconnect(io);
    pinLanes_ = pinLanes;
    if (!validDpLaneCount(pinLanes)) return status_ = DpHotplugStatus::InvalidPinLanes;

    status_ = activate(io);
    if (!hasTrainedLink()) io.teardown();
    return status_;
  }

 private:
  DpHotplugStatus status_ = DpHotplugStatus::Disconnected;
  unsigned pinLanes_ = 0;
  size_t firstModeIndex_ = 0;
  DpLink link_{};
  DpExternalModes modes_{};
  DpReceiverCaps caps_{};
  DpHpdIrq lastIrq_{};

  static constexpr DpHotplugStatus branchStatus(unsigned sinks)
  {
    if (!sinks) return DpHotplugStatus::NoSink;
    return sinks == 1 ? DpHotplugStatus::Active : DpHotplugStatus::UnsupportedTopology;
  }

  static DpHotplugStatus streamStatus(bool started)
  {
    return started ? DpHotplugStatus::Active : DpHotplugStatus::StreamFailed;
  }

  static DpHotplugStatus streamStatus(DpHotplugStatus status) { return status; }

  template <typename Io>
  void disconnect(Io &io)
  {
    const bool wasTrained = hasTrainedLink();
    link_ = {};
    modes_ = DpExternalModes{};
    caps_ = {};
    status_ = DpHotplugStatus::Disconnected;
    pinLanes_ = 0;
    firstModeIndex_ = 0;
    if (wasTrained) io.teardown();
  }

  template <typename Io>
  bool readIrq(Io &io, DpHpdIrq &irq) const
  {
    irq = {};
    uint8_t bytes[kDpHpdIrqBytes]{};
    return io.auxRead(kDpSinkCount, bytes, sizeof bytes) == DpAuxStatus::Ack &&
           parseDpHpdIrq(bytes, sizeof bytes, caps_.revision, link_.lanes, irq);
  }

  bool isHealthy(const DpHpdIrq &irq) const
  {
    return irq.linkHealthy && (!caps_.hasSinkCount() || (irq.sinkCount == 1 && !irq.downstreamChanged));
  }

  template <typename Io>
  static bool rgb10Topology(Io &io, const DpReceiverCaps &caps)
  {
    if (caps.formatConversion) return false;
    if (caps.downstream == DpDownstreamPort::None) return true;
    if (!caps.hasSinkCount() || caps.downstream != DpDownstreamPort::DisplayPort || caps.downstreamPorts != 1)
      return false;

    // A branch must report exactly one sink (checked before this read) and
    // confirm it as native DP in DPCD DOWNSTREAM_PORT_0 (Linux drm_dp.h:391–409).
    constexpr uint8_t typeMask = 7, nativeDp = 0;
    uint8_t descriptor[4]{};
    const size_t length = caps.detailedPortCaps ? sizeof descriptor : 1;
    return io.auxRead(kDpDownstreamPort0, descriptor, length) == DpAuxStatus::Ack &&
           (descriptor[0] & typeMask) == nativeDp;
  }

  template <typename Io>
  DpHotplugStatus activate(Io &io)
  {
    DpReceiverCaps caps;
    DpAuxStatus aux;
    if (!dp_train_detail::readReceiverCaps(io, caps, aux)) return DpHotplugStatus::TrainFailed;
    DpReceiverCaps trainCaps = caps;
    if constexpr (requires { io.selectReceiverCaps(caps); }) trainCaps = io.selectReceiverCaps(caps);

    if (caps.hasSinkCount()) {
      uint8_t count = 0;
      if (io.auxRead(kDpSinkCount, &count, 1) != DpAuxStatus::Ack) return DpHotplugStatus::TrainFailed;
      const DpHotplugStatus topology = branchStatus(dpSinkCount(count, caps.revision));
      if (topology != DpHotplugStatus::Active) return topology;
    }
    DpStreamPolicy policy;
    if constexpr (requires { io.streamPolicy(); }) policy = io.streamPolicy();
    if (policy.allowRgb10 && !policy.useTpg) policy.rgb10Topology &= rgb10Topology(io, caps);

    uint8_t bytes[kEdidMaxBytes]{};
    size_t length = kEdidBlockBytes;
    for (size_t offset = 0; offset < length; offset += kDpEdidAuxChunk) {
      for (unsigned attempt = 1;; ++attempt) {
        const DpAuxStatus reply = io.readEdid(offset, bytes + offset, kDpEdidAuxChunk);
        if (reply == DpAuxStatus::Ack) break;
        if (attempt == kDpEdidAuxAttempts || (reply != DpAuxStatus::Defer && reply != DpAuxStatus::Timeout))
          return DpHotplugStatus::EdidAuxError;
        io.delayUs(kDpEdidAuxRetryDelayUs);
      }
      if (offset + kDpEdidAuxChunk == kEdidBlockBytes) {
        if (!edid_detail::edidHeaderOk(bytes) || !edid_detail::edidChecksumOk(bytes) || bytes[126] >= kEdidMaxBlocks)
          return DpHotplugStatus::BadEdid;
        length = (size_t(bytes[126]) + 1) * kEdidBlockBytes;
      }
    }

    EdidInfo edid;
    if (parseEdid(bytes, length, edid) != EdidStatus::Ok) return DpHotplugStatus::BadEdid;
    const DpTrainResult training = dp_train_detail::trainWithCaps(io, pinLanes_, trainCaps);
    if (training.status != DpTrainStatus::Trained) return DpHotplugStatus::TrainFailed;

    const DpExternalModes modes = buildDpExternalModes(edid, training.link, policy);
    if (!modes.count) return DpHotplugStatus::NoMode;
    const size_t first = modes.preferredModeIndex(policy.maxWidth);
    const DpHotplugStatus started = streamStatus(io.startStream(training.link, modes.modes[first]));
    if (started != DpHotplugStatus::Active && started != DpHotplugStatus::Pending) return DpHotplugStatus::StreamFailed;
    link_ = training.link;
    modes_ = modes;
    caps_ = caps;
    firstModeIndex_ = first;
    return started;
  }
};

} // namespace sm8750dp
